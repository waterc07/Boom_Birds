#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "common/types/Status.hpp"
#include "perception/camera/CameraFrame.hpp"
#include "perception/vision/ImageFrame.hpp"
#include "runtime/clock/RealClock.hpp"

namespace boomBirds {

/// 图像来源，与 detections.jsonl 的 source 字段一致。
enum class ImageSource : std::uint8_t {
    Front = 0,
    Down = 1,
};

/// ROS Image header.stamp 到 RealClock 业务时域的映射结果。
enum class ImageStampStatus : std::uint8_t {
    Ok = 0,
    ZeroTimestamp = 1,  ///< sec==0 && nanosec==0：没有采样时间，禁止用接收时间伪造。
    InvalidTimestamp = 2,  ///< 负秒、nanosec 越界或映射结果溢出。
    FutureTimestamp = 3,  ///< stamp 超前 ROS node clock 超过 maxFutureNs（默认 100 ms）。
};

struct ImageStampMapping {
    ImageStampStatus status{ImageStampStatus::Ok};
    std::int64_t sampleTimeNs{0};
};

/// 允许的图像时间戳超前量：超过 100 ms 视为未来时间戳并丢弃。
inline constexpr std::int64_t kMaxImageStampFutureNs = 100'000'000LL;

/// 在接收回调中把 ROS Image 的 header.stamp 映射到 RealClock 业务时域：
///   sampleTime = runtimeNow - (rosNow - stamp)
/// 其中 rosNow 为 ROS node clock 在接收时的读数，runtimeNow 为 RealClock::now() 在接收时的读数。
/// 只使用时间戳差值，不使用接收时间替代采样时间；返回 Ok 时 sampleTimeNs 可为负（早于 RealClock 锚点）。
/// 假设 rosNowNs/runtimeNowNs 非负（本应用使用的系统时钟/RealClock 实际如此）；不满足时按 InvalidTimestamp 处理。
/// 纯整数运算、无 ROS 类型依赖、不抛异常，可在非 ROS 单测中直接验证。
[[nodiscard]] inline ImageStampMapping mapImageTimestamp(std::int32_t stampSec, std::uint32_t stampNanosec,
                                                         std::int64_t rosNowNs, std::int64_t runtimeNowNs,
                                                         std::int64_t maxFutureNs = kMaxImageStampFutureNs) noexcept {
    constexpr std::int64_t kNsPerSecond = 1'000'000'000LL;
    if (stampSec < 0 || stampNanosec >= static_cast<std::uint32_t>(kNsPerSecond)) {
        return {ImageStampStatus::InvalidTimestamp, 0};
    }
    if (stampSec == 0 && stampNanosec == 0) {
        return {ImageStampStatus::ZeroTimestamp, 0};
    }
    if (rosNowNs < 0 || runtimeNowNs < 0) {
        return {ImageStampStatus::InvalidTimestamp, 0};
    }
    if (maxFutureNs < 0) {
        maxFutureNs = 0;
    }
    // stampSec <= INT32_MAX, stampNanosec < 1e9 => stampNs <= 2.148e18 < INT64_MAX。
    const std::int64_t stampNs =
        static_cast<std::int64_t>(stampSec) * kNsPerSecond + static_cast<std::int64_t>(stampNanosec);
    std::int64_t deltaNs = 0;  // rosNow - stamp
    if (stampNs > rosNowNs) {
        const std::int64_t futureNs = stampNs - rosNowNs;
        if (futureNs > maxFutureNs) {
            return {ImageStampStatus::FutureTimestamp, 0};
        }
        deltaNs = -futureNs;
    } else {
        deltaNs = rosNowNs - stampNs;
    }
    // sampleNs = runtimeNowNs - deltaNs，检查 64 位减法下溢；上溢不可能（deltaNs 可负但已被限制）。
    if (deltaNs > runtimeNowNs && (deltaNs - runtimeNowNs) > std::numeric_limits<std::int64_t>::max()) {
        return {ImageStampStatus::InvalidTimestamp, 0};
    }
    const std::int64_t sampleNs = runtimeNowNs - deltaNs;
    return {ImageStampStatus::Ok, sampleNs};
}

/// 回调交付对象：始终携带 ImageFrame（像素/业务时间，零拷贝）；光学帧可解析时附带 CameraFrame（与 image 共享
/// header/data，不复制像素）。frame_id 解析语义：ROS header.frame_id 优先（去首尾空白）；为空时用配置回退
/// frame_id；两者皆空时 camera=nullopt（legacy unframed 交付，计入 deliveredWithoutFrameId），不伪造 frame_id。
struct IncomingImage {
    ImageFrame image;
    std::optional<CameraFrame> camera;
    ImageSource source{ImageSource::Front};
};

/// 解析 CameraFrame 光学帧名：ROS header.frame_id 优先；空则用配置回退；均为空返回空串（不伪造）。
[[nodiscard]] inline std::string_view trimCameraFrameId(std::string_view value) noexcept {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

[[nodiscard]] inline std::string resolveCameraFrameId(std::string_view rosFrameId, std::string_view configuredFallback) {
    const std::string_view ros = trimCameraFrameId(rosFrameId);
    if (!ros.empty()) {
        return std::string(ros);
    }
    return std::string(trimCameraFrameId(configuredFallback));
}

/// 由已校验 ImageFrame 构造交付对象：frame_id 可解析且帧有效时附带 CameraFrame（零拷贝共享 header/data）；
/// 否则 camera=nullopt（保留 ImageFrame，不伪造 frame_id）。帧无效时也返回 camera=nullopt，调用方应在交付前拒绝。
[[nodiscard]] inline IncomingImage makeIncomingImage(ImageFrame image, ImageSource source, std::string_view rosFrameId,
                                                     std::string_view configuredFallback,
                                                     std::optional<std::int64_t> sourceStampNs) {
    IncomingImage delivery;
    delivery.image = std::move(image);
    delivery.source = source;
    const std::string frameId = resolveCameraFrameId(rosFrameId, configuredFallback);
    if (!frameId.empty() && delivery.image.isValid()) {
        CameraFrame camera;
        camera.header = delivery.image.header;
        camera.width = delivery.image.width;
        camera.height = delivery.image.height;
        camera.stride = delivery.image.stride;
        camera.encoding = delivery.image.encoding;
        camera.data = delivery.image.data;
        camera.cameraId = source == ImageSource::Front ? CameraId::Front : CameraId::Down;
        camera.frameId = frameId;
        camera.sourceStampNs = sourceStampNs;
        if (camera.isValid()) {
            delivery.camera = std::move(camera);
        }
    }
    return delivery;
}

/// 单路图像在 ROS 接收端（回调）的计数。received = 交付给回调处理器的帧 + 各类丢弃。
struct ImageStreamBridgeStats {
    std::uint64_t received{0};
    std::uint64_t delivered{0};
    std::uint64_t deliveredWithoutFrameId{0};  ///< delivered 中未能解析光学 frame_id 的 legacy unframed 帧（camera=nullopt）
    std::uint64_t droppedZeroTimestamp{0};
    std::uint64_t droppedFutureTimestamp{0};
    std::uint64_t droppedInvalidTimestamp{0};
    std::uint64_t droppedUnsupportedEncoding{0};
    std::uint64_t droppedInvalidFrame{0};
    std::uint64_t handlerErrors{0};  ///< 回调内分配/处理器抛异常（按丢弃计）。
};

struct Ros2ImageBridgeStats {
    ImageStreamBridgeStats front;
    ImageStreamBridgeStats down;
};

struct Ros2ImageBridgeOptions {
    int argc{0};
    const char* const* argv{nullptr};  ///< 传给 rclcpp::init；生命周期至少覆盖 start()。
    std::string nodeName{"bb_vision"};
    std::string frontTopic{"/boom_birds/front_rect"};
    std::string downTopic{"/boom_birds/down_rect"};
    /// 可选 std_msgs/String 观测话题；空串关闭发布。应用默认 "/boom_birds/vision/observations"。
    std::string observationsTopic{"/boom_birds/vision/observations"};
    /// 可选：ROS Image header.frame_id 为空时的回退光学帧名（来自 sensor.cameras.frame_id）；空串=不回退。
    /// front/down 分开传，便于未来按话题配置；当前应用把同一配置 frame_id 同时传给两者。
    std::string frontFrameId;
    std::string downFrameId;
    std::shared_ptr<RealClock> clock;  ///< 必填；与 ROS node clock 配合把 stamp 映射到业务时域。
};

/// bb_vision 进程的 ROS 2 图像输入桥：只负责 sensor_msgs/Image 订阅、时间映射、ImageFrame/CameraFrame 构造和可选观测发布。
/// - 订阅使用 rclcpp::SensorDataQoS()（best-effort、KeepLast，匹配相机/Bag 的 sensor_data QoS）。
/// - 处理器在 executor 线程同步调用，必须快速、线程安全且不抛异常；本类捕获异常并计入 handlerErrors。
/// - start() 幂等；仅当本对象把 rclcpp 从“未初始化”带到“已初始化”时才拥有 init 所有权并在 stop() 时 shutdown。
///   若同一进程已有外部 rclcpp 上下文，则复用且不 shutdown（bb_vision 独立进程由本对象拥有）。
/// - 本类不安装信号处理器（rclcpp::init 使用 SignalHandlerOptions::None）；由 bb_vision_main 安装 SIGINT/SIGTERM。
/// - stop() 先取消 executor，再在不持有任何锁的情况下 join 自旋线程，然后释放 node/publisher 并视所有权 shutdown；
///   不可从处理器/回调线程调用 stop()，也不可与 start()/stop() 并发调用。
/// - publishObservation() 线程安全；返回 true 仅表示进入 ROS publisher，不保证对端收到。
class Ros2ImageBridge {
public:
    /// 处理器接收 IncomingImage（含 ImageFrame 与可选的零拷贝 CameraFrame）；在 executor 线程同步调用。
    using ImageHandler = std::function<void(IncomingImage)>;

    Ros2ImageBridge(Ros2ImageBridgeOptions options, ImageHandler frontHandler, ImageHandler downHandler);
    ~Ros2ImageBridge();

    Ros2ImageBridge(const Ros2ImageBridge&) = delete;
    Ros2ImageBridge& operator=(const Ros2ImageBridge&) = delete;

    [[nodiscard]] Status start();
    void stop();
    [[nodiscard]] bool isRunning() const;

    /// 发布一条 JSON 观测到 observationsTopic（std_msgs/String）。未启动/关闭发布时返回 false。
    [[nodiscard]] bool publishObservation(const std::string& json);

    [[nodiscard]] Ros2ImageBridgeStats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds