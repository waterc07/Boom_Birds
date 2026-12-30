#include "hal/ros2/Ros2ImageBridge.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include "common/types/Time.hpp"

namespace boomBirds {

namespace {

struct StreamCounters {
    std::atomic<std::uint64_t> received{0};
    std::atomic<std::uint64_t> delivered{0};
    std::atomic<std::uint64_t> deliveredWithoutFrameId{0};
    std::atomic<std::uint64_t> droppedZeroTimestamp{0};
    std::atomic<std::uint64_t> droppedFutureTimestamp{0};
    std::atomic<std::uint64_t> droppedInvalidTimestamp{0};
    std::atomic<std::uint64_t> droppedUnsupportedEncoding{0};
    std::atomic<std::uint64_t> droppedInvalidFrame{0};
    std::atomic<std::uint64_t> handlerErrors{0};
};

ImageStreamBridgeStats snapshotOf(const StreamCounters& counters) {
    ImageStreamBridgeStats stats;
    stats.received = counters.received.load(std::memory_order_relaxed);
    stats.delivered = counters.delivered.load(std::memory_order_relaxed);
    stats.deliveredWithoutFrameId = counters.deliveredWithoutFrameId.load(std::memory_order_relaxed);
    stats.droppedZeroTimestamp = counters.droppedZeroTimestamp.load(std::memory_order_relaxed);
    stats.droppedFutureTimestamp = counters.droppedFutureTimestamp.load(std::memory_order_relaxed);
    stats.droppedInvalidTimestamp = counters.droppedInvalidTimestamp.load(std::memory_order_relaxed);
    stats.droppedUnsupportedEncoding = counters.droppedUnsupportedEncoding.load(std::memory_order_relaxed);
    stats.droppedInvalidFrame = counters.droppedInvalidFrame.load(std::memory_order_relaxed);
    stats.handlerErrors = counters.handlerErrors.load(std::memory_order_relaxed);
    return stats;
}

/// 仅接受 ImageFrame 定义的三种编码（ROS 相机/仿真常用小写名称）；其余一律丢弃并计数。
bool parseEncoding(const std::string& encoding, PixelEncoding& pixelEncoding) {
    if (encoding == "mono8") {
        pixelEncoding = PixelEncoding::Mono8;
        return true;
    }
    if (encoding == "rgb8") {
        pixelEncoding = PixelEncoding::Rgb8;
        return true;
    }
    if (encoding == "bgr8") {
        pixelEncoding = PixelEncoding::Bgr8;
        return true;
    }
    return false;
}

/// 用 64 位算术校验 ROS Image 的尺寸/step/数据长度，避免乘法溢出；不读取像素内容。
bool hasConsistentGeometry(const sensor_msgs::msg::Image& message, std::uint32_t bytesPerPixel) {
    if (message.width == 0 || message.height == 0) {
        return false;
    }
    constexpr std::uint64_t kMaxInt = static_cast<std::uint64_t>(std::numeric_limits<int>::max());
    if (static_cast<std::uint64_t>(message.width) > kMaxInt ||
        static_cast<std::uint64_t>(message.height) > kMaxInt) {
        return false;
    }
    const std::uint64_t minimumStride = static_cast<std::uint64_t>(message.width) * bytesPerPixel;
    if (static_cast<std::uint64_t>(message.step) < minimumStride) {
        return false;
    }
    const std::uint64_t requiredBytes =
        static_cast<std::uint64_t>(message.step) * static_cast<std::uint64_t>(message.height);
    if (requiredBytes > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        return false;
    }
    return message.data.size() >= static_cast<std::size_t>(requiredBytes);
}

}  // namespace

struct Ros2ImageBridge::Impl {
    Ros2ImageBridgeOptions options;
    ImageHandler frontHandler;
    ImageHandler downHandler;

    std::atomic<bool> running{false};
    bool ownsRclcpp{false};
    StreamCounters frontCounters;
    StreamCounters downCounters;

    std::shared_ptr<rclcpp::Node> node;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
    std::thread spinThread;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr frontSubscription;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr downSubscription;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr observationPublisher;
    std::mutex publisherMutex;  ///< 只保护 observationPublisher 的读取/重置；executor stop/join 不持此锁。

    Impl(Ros2ImageBridgeOptions sourceOptions, ImageHandler sourceFrontHandler, ImageHandler sourceDownHandler)
        : options(std::move(sourceOptions)),
          frontHandler(std::move(sourceFrontHandler)),
          downHandler(std::move(sourceDownHandler)) {}

    void spinExecutor() {
        try {
            executor->spin();
        } catch (const std::exception& error) {
            std::cerr << "[bb_vision] ROS 2 executor stopped with error: " << error.what() << '\n';
        } catch (...) {
            std::cerr << "[bb_vision] ROS 2 executor stopped with unknown error\n";
        }
    }

    void onImage(StreamCounters& counters, ImageHandler& handler, ImageSource source, const std::string& configuredFrameId,
                 const sensor_msgs::msg::Image::ConstSharedPtr& message) {
        counters.received.fetch_add(1, std::memory_order_relaxed);
        if (!message) {
            counters.droppedInvalidFrame.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        try {
            // 接收时刻的 ROS node clock 与 RealClock 读数：sampleTime = nowRuntime - (rosNow - stamp)。
            const std::int64_t rosNowNs = node->now().nanoseconds();
            const RuntimeTime receiveTime = options.clock->now();
            const ImageStampMapping mapping =
                mapImageTimestamp(message->header.stamp.sec, message->header.stamp.nanosec, rosNowNs,
                                  receiveTime.nanoseconds(), kMaxImageStampFutureNs);
            switch (mapping.status) {
                case ImageStampStatus::Ok: break;
                case ImageStampStatus::ZeroTimestamp:
                    counters.droppedZeroTimestamp.fetch_add(1, std::memory_order_relaxed);
                    return;
                case ImageStampStatus::InvalidTimestamp:
                    counters.droppedInvalidTimestamp.fetch_add(1, std::memory_order_relaxed);
                    return;
                case ImageStampStatus::FutureTimestamp:
                    counters.droppedFutureTimestamp.fetch_add(1, std::memory_order_relaxed);
                    return;
            }

            PixelEncoding encoding = PixelEncoding::Mono8;
            if (!parseEncoding(message->encoding, encoding)) {
                counters.droppedUnsupportedEncoding.fetch_add(1, std::memory_order_relaxed);
                return;
            }
            std::uint32_t bytesPerPixel = 1;
            if (encoding == PixelEncoding::Rgb8 || encoding == PixelEncoding::Bgr8) {
                bytesPerPixel = 3;
            }
            if (!hasConsistentGeometry(*message, bytesPerPixel)) {
                counters.droppedInvalidFrame.fetch_add(1, std::memory_order_relaxed);
                return;
            }

            ImageFrame frame;
            frame.width = message->width;
            frame.height = message->height;
            frame.stride = message->step;
            frame.encoding = encoding;
            // ROS 消息在回调返回后失效；复制一份独立缓冲交给有界队列，后续检测只读共享。
            frame.data = std::make_shared<const std::vector<std::uint8_t>>(message->data.begin(), message->data.end());
            frame.header.sampleTime = RuntimeTime::fromNanoseconds(mapping.sampleTimeNs);
            frame.header.receiveTime = receiveTime;
            frame.header.publishTime = options.clock->now();
            frame.header.sequence = 0;  // ROS 2 Image 无生产者序号；不伪造序号。
            frame.header.sourceId = 0;  // 当前尚无 sourceId 注册表。
            frame.header.epoch = options.clock->epoch();
            frame.header.sessionId = 0;
            frame.header.valid = true;

            // 原始 ROS stamp 仅作 CameraFrame.sourceStampNs 溯源；业务时间仍是映射后的 header.sampleTime。
            const std::int64_t sourceStampNs =
                static_cast<std::int64_t>(message->header.stamp.sec) * 1'000'000'000LL +
                static_cast<std::int64_t>(message->header.stamp.nanosec);
            // frame_id 语义：ROS header.frame_id 优先（trim）；为空用配置回退；均为空 → camera=nullopt 的 legacy
            // unframed 交付（不伪造 frame_id），仍按原逻辑处理像素/时间戳，并额外计入 deliveredWithoutFrameId。
            IncomingImage delivery = makeIncomingImage(std::move(frame), source, message->header.frame_id,
                                                         configuredFrameId, sourceStampNs);
            const bool withoutFrameId = !delivery.camera.has_value();
            handler(std::move(delivery));
            counters.delivered.fetch_add(1, std::memory_order_relaxed);
            if (withoutFrameId) {
                counters.deliveredWithoutFrameId.fetch_add(1, std::memory_order_relaxed);
            }
        } catch (...) {
            // 分配/复制/处理器异常只影响本帧，不让异常穿过 ROS executor 回调。
            counters.handlerErrors.fetch_add(1, std::memory_order_relaxed);
        }
    }

    /// 释放节点/执行器并视所有权 shutdown；不持有任何锁 join 自旋线程。
    void cleanup() {
        if (executor) {
            try {
                executor->cancel();
            } catch (...) {
            }
        }
        if (spinThread.joinable()) {
            try {
                spinThread.join();
            } catch (...) {
            }
        }
        {
            std::lock_guard<std::mutex> lock(publisherMutex);
            observationPublisher.reset();
        }
        frontSubscription.reset();
        downSubscription.reset();
        if (executor && node) {
            try {
                executor->remove_node(node);
            } catch (...) {
            }
        }
        node.reset();
        executor.reset();
        if (ownsRclcpp) {
            ownsRclcpp = false;
            try {
                if (rclcpp::ok()) {
                    rclcpp::shutdown();
                }
            } catch (...) {
            }
        }
    }
};

Ros2ImageBridge::Ros2ImageBridge(Ros2ImageBridgeOptions options, ImageHandler frontHandler, ImageHandler downHandler)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(frontHandler), std::move(downHandler))) {}

Ros2ImageBridge::~Ros2ImageBridge() { stop(); }

Status Ros2ImageBridge::start() {
    Impl& impl = *impl_;
    if (impl.running.load(std::memory_order_acquire)) {
        return Status::ok();
    }
    if (!impl.options.clock) {
        return Status::error("Ros2ImageBridge requires a RealClock");
    }
    if (impl.options.nodeName.empty()) {
        return Status::error("Ros2ImageBridge node name must not be empty");
    }
    if (impl.options.frontTopic.empty() || impl.options.downTopic.empty()) {
        return Status::error("Ros2ImageBridge front/down topics must not be empty");
    }
    try {
        if (!rclcpp::ok()) {
            int dummyArgc = 1;
            char dummyName[] = "bb_vision";
            char* dummyArgv[] = {dummyName, nullptr};
            int argc = impl.options.argc;
            const char* const* argv = impl.options.argv;
            if (argc <= 0 || argv == nullptr) {
                argc = dummyArgc;
                argv = dummyArgv;
            }
            // 信号处理器由 bb_vision_main 安装，这里不让 rclcpp 抢占 SIGINT/SIGTERM。
            rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
            impl.ownsRclcpp = true;
        }
        impl.node = std::make_shared<rclcpp::Node>(impl.options.nodeName);
        impl.frontSubscription = impl.node->create_subscription<sensor_msgs::msg::Image>(
            impl.options.frontTopic, rclcpp::SensorDataQoS(),
            [&impl](const sensor_msgs::msg::Image::ConstSharedPtr message) {
                impl.onImage(impl.frontCounters, impl.frontHandler, ImageSource::Front, impl.options.frontFrameId,
                             message);
            });
        impl.downSubscription = impl.node->create_subscription<sensor_msgs::msg::Image>(
            impl.options.downTopic, rclcpp::SensorDataQoS(),
            [&impl](const sensor_msgs::msg::Image::ConstSharedPtr message) {
                impl.onImage(impl.downCounters, impl.downHandler, ImageSource::Down, impl.options.downFrameId,
                             message);
            });
        if (!impl.options.observationsTopic.empty()) {
            impl.observationPublisher = impl.node->create_publisher<std_msgs::msg::String>(
                impl.options.observationsTopic, rclcpp::QoS(rclcpp::KeepLast(10)));
        }
        impl.executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        impl.executor->add_node(impl.node);
        impl.spinThread = std::thread([&impl]() { impl.spinExecutor(); });
        impl.running.store(true, std::memory_order_release);
        return Status::ok();
    } catch (const std::exception& error) {
        impl.cleanup();
        return Status::error(std::string("failed to start ROS 2 image bridge: ") + error.what());
    } catch (...) {
        impl.cleanup();
        return Status::error("failed to start ROS 2 image bridge: unknown error");
    }
}

void Ros2ImageBridge::stop() {
    // executor cancel + join 在 cleanup() 中完成，全程不持锁；callbacks 在 join 后不再运行。
    if (!impl_->running.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    impl_->cleanup();
}

bool Ros2ImageBridge::isRunning() const { return impl_->running.load(std::memory_order_acquire); }

bool Ros2ImageBridge::publishObservation(const std::string& json) {
    if (!impl_->running.load(std::memory_order_acquire)) {
        return false;
    }
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
    {
        std::lock_guard<std::mutex> lock(impl_->publisherMutex);
        publisher = impl_->observationPublisher;
    }
    if (!publisher) {
        return false;
    }
    try {
        std_msgs::msg::String message;
        message.data = json;
        publisher->publish(message);
        return true;
    } catch (...) {
        return false;
    }
}

Ros2ImageBridgeStats Ros2ImageBridge::stats() const {
    Ros2ImageBridgeStats stats;
    stats.front = snapshotOf(impl_->frontCounters);
    stats.down = snapshotOf(impl_->downCounters);
    return stats;
}

}  // namespace boomBirds