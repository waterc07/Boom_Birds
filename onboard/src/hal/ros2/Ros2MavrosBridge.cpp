#include "hal/ros2/Ros2MavrosBridge.hpp"
#include "hal/common/OdometryAdapter.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "runtime/clock/SimulationClock.hpp"
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"
#include "hal/ros2/TmfRosInputBridge.hpp"

namespace boomBirds {
namespace {

using MavrosPublisher = rclcpp::Publisher<mavros_msgs::msg::PositionTarget>;

constexpr std::uint32_t kTelemetrySourceId = 1;
constexpr std::uint32_t kNavigationSourceId = 2;
constexpr std::uint32_t kTmfSourceId = 3;
constexpr std::int64_t kFutureStampToleranceNs = 100'000'000;  // 100 ms，按 lead 决策
constexpr double kImuQuaternionNormTolerance = 0.01;
constexpr std::int64_t kLogThrottlePeriodMs = 1000;

struct StateCache {
    bool connected{false};
    bool armed{false};
    bool offboard{false};
    RuntimeTime sampleTime{};
};

struct ExtendedStateCache {
    std::uint8_t landedState{0};
    RuntimeTime sampleTime{};
};

/// MAVROS velocity_local（线速度已由 MAVROS 从 NED 转 ENU）转回 NED 后的缓存。
/// valid=false 表示最近一帧线速度非有限；不保留更早的有效值，避免拿过期速度冒充当前估计。
struct VelocityCache {
    bool valid{false};
    Vec3 velocityNedMps{Vec3::Zero()};
    RuntimeTime sampleTime{};
};

/// 桥的共享状态。回调、输出 sink 与停止路径共享它；sink 可在 bridge 析构后继续存在并安全报错。
struct BridgeSharedState {
    std::mutex mutex;
    Ros2MavrosOptions options;
    std::shared_ptr<IClock> clock;
    Ros2MavrosBridge::TelemetryHandler telemetryHandler;
    Ros2MavrosBridge::NavigationHandler navigationHandler;
    Ros2MavrosBridge::TmfHandler tmfHandler;
    std::shared_ptr<TmfRosInputBridge> tmfInput;  ///< 真实 TMF 契约解析 + 逐源时序门；start/stop 重置
    std::string setpointLocalTopic;
    std::string setpointAttitudeTopic;

    std::atomic<bool> accepting{false};
    std::atomic<bool> stopRequested{false};  // stop() 置位后 spin 循环不再进入/尽快退出
    std::shared_ptr<rclcpp::Node> node;
    MavrosPublisher::SharedPtr publisher;
    std::optional<StateCache> state;
    std::optional<ExtendedStateCache> extendedState;
    std::optional<VelocityCache> velocity;

    // 每个 source 的回调入口递增；被丢弃/拒绝的回调也消耗序号，便于业务层观察输入缺口。
    std::uint64_t telemetrySequence{0};
    std::uint64_t navigationSequence{0};
    std::uint64_t tmfSequence{0};

    // 仅诊断/停止摘要使用，不通过公共头暴露。
    std::uint64_t telemetryFrames{0};
    std::uint64_t telemetryInvalidFrames{0};
    std::uint64_t navigationFrames{0};
    std::uint64_t navigationInvalidFrames{0};
    std::uint64_t velocityFrames{0};
    std::uint64_t velocityInvalidFrames{0};
    std::uint64_t tmfFrames{0};
    std::uint64_t droppedZeroStamp{0};
    std::uint64_t droppedFutureStamp{0};
    std::uint64_t droppedUnsupportedTmf{0};
    std::uint64_t droppedInvalidTmf{0};
    std::uint64_t droppedOutOfOrderTmf{0};
    std::uint64_t sentSetpoints{0};
};

std::string joinTopic(const std::string& nameSpace, const std::string& leaf) {
    if (nameSpace.empty()) {
        return "/" + leaf;
    }
    std::string base = nameSpace;
    while (base.size() > 1 && base.back() == '/') {
        base.pop_back();
    }
    if (base.front() != '/') {
        base.insert(base.begin(), '/');
    }
    if (base == "/") {
        return "/" + leaf;
    }
    return base + "/" + leaf;
}

struct MappedTime {
    bool valid{false};
    bool zeroOrNegative{false};
    bool future{false};
    RuntimeTime sampleTime{};
    RuntimeTime receiveTime{};
};

/// 每消息以 nowRuntime 与 node clock 的 rosNow 计算 offset；不做跨消息缓存，不钳制单调。
/// stamp<=0 或 stamp>rosNow+100ms 一律判无效，由调用方丢弃，绝不用 nowRuntime 假冒采样时刻。
MappedTime mapMessageTime(const Ros2MavrosOptions& options, const rclcpp::Node& node,
                          const builtin_interfaces::msg::Time& stamp) {
    MappedTime mapped;
    const RuntimeTime nowRuntime = options.clock->now();
    mapped.receiveTime = nowRuntime;
    const std::int64_t stampNs =
        static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL +
        static_cast<std::int64_t>(stamp.nanosec);
    if (stampNs <= 0) {
        mapped.zeroOrNegative = true;
        return mapped;
    }
    const std::int64_t rosNowNs = options.gazeboClock ? nowRuntime.nanoseconds() : node.now().nanoseconds();
    if (stampNs > rosNowNs + kFutureStampToleranceNs) {
        mapped.future = true;
        return mapped;
    }
    const std::int64_t offsetNs = nowRuntime.nanoseconds() - rosNowNs;
    mapped.sampleTime = RuntimeTime::fromNanoseconds(stampNs + offsetNs);
    mapped.valid = true;
    return mapped;
}

void recordStampDrop(const std::shared_ptr<BridgeSharedState>& shared, const rclcpp::Node& node,
                     const char* source, const MappedTime& mapped) {
    std::uint64_t dropped = 0;
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (mapped.zeroOrNegative) {
            dropped = ++shared->droppedZeroStamp;
        } else {
            dropped = ++shared->droppedFutureStamp;
        }
    }
    if (mapped.zeroOrNegative) {
        RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                             "Ros2MavrosBridge: dropped %s message with zero/negative header.stamp "
                             "(total=%llu); sampleTime is not fabricated",
                             source, static_cast<unsigned long long>(dropped));
    } else {
        RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                             "Ros2MavrosBridge: dropped %s message with future header.stamp > "
                             "ros_now+100ms (total=%llu)",
                             source, static_cast<unsigned long long>(dropped));
    }
}

void logCallbackFailure(const rclcpp::Node& node, const char* source, const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                          "Ros2MavrosBridge: %s callback failed: %s", source, error.what());
}

void logCallbackFailure(const rclcpp::Node& node, const char* source) {
    RCLCPP_ERROR_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                          "Ros2MavrosBridge: %s callback failed with unknown exception", source);
}

template <typename Handler, typename Value>
void invokeHandler(const Handler& handler, const Value& value, const rclcpp::Node& node,
                   const char* name) {
    if (!handler) {
        return;
    }
    try {
        handler(value);
    } catch (const std::exception& error) {
        RCLCPP_ERROR_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                              "Ros2MavrosBridge: %s handler threw: %s", name, error.what());
    } catch (...) {
        RCLCPP_ERROR_THROTTLE(node.get_logger(), *node.get_clock(), kLogThrottlePeriodMs,
                              "Ros2MavrosBridge: %s handler threw an unknown exception", name);
    }
}

void handleStateMessage(const std::shared_ptr<BridgeSharedState>& shared,
                        const std::weak_ptr<rclcpp::Node>& weakNode,
                        const mavros_msgs::msg::State::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
        ++shared->telemetrySequence;  // state 只缓存，但作为遥测源回调同样消耗 source sequence。
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "state", mapped);
            return;
        }
        std::lock_guard<std::mutex> lock(shared->mutex);
        StateCache cache;
        cache.connected = msg->connected;
        cache.armed = msg->armed;
        cache.offboard = msg->mode == "OFFBOARD";
        cache.sampleTime = mapped.sampleTime;
        shared->state = cache;
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "state", error);
    } catch (...) {
        logCallbackFailure(*node, "state");
    }
}

void handleExtendedStateMessage(const std::shared_ptr<BridgeSharedState>& shared,
                                const std::weak_ptr<rclcpp::Node>& weakNode,
                                const mavros_msgs::msg::ExtendedState::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
        ++shared->telemetrySequence;
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "extended_state", mapped);
            return;
        }
        std::lock_guard<std::mutex> lock(shared->mutex);
        ExtendedStateCache cache;
        cache.landedState = msg->landed_state;
        cache.sampleTime = mapped.sampleTime;
        shared->extendedState = cache;
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "extended_state", error);
    } catch (...) {
        logCallbackFailure(*node, "extended_state");
    }
}

/// MAVROS local_position/velocity_local（geometry_msgs/TwistStamped）。
/// 线速度数值是 local ENU（MAVROS local_position.cpp: transform_frame_ned_enu），转 NED:
/// (N, E, D) = (ENU.y, ENU.x, -ENU.z)；不根据 header.frame_id 做额外旋转。
void handleVelocityMessage(const std::shared_ptr<BridgeSharedState>& shared,
                           const std::weak_ptr<rclcpp::Node>& weakNode,
                           const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "velocity_local", mapped);
            return;
        }
        const Vec3 velocityEnu{msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z};
        VelocityCache cache;
        cache.sampleTime = mapped.sampleTime;
        if (velocityEnu.allFinite()) {
            cache.valid = true;
            cache.velocityNedMps = Vec3{velocityEnu.y(), velocityEnu.x(), -velocityEnu.z()};
        }
        {
            std::lock_guard<std::mutex> lock(shared->mutex);
            shared->velocity = cache;
            ++shared->velocityFrames;
            if (!cache.valid) {
                ++shared->velocityInvalidFrames;
            }
        }
        if (!cache.valid) {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), kLogThrottlePeriodMs,
                                 "Ros2MavrosBridge: velocity_local has non-finite linear velocity; "
                                 "px4VelocityEstimateValid will be false");
        }
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "velocity_local", error);
    } catch (...) {
        logCallbackFailure(*node, "velocity_local");
    }
}

void handleImuMessage(const std::shared_ptr<BridgeSharedState>& shared,
                      const std::weak_ptr<rclcpp::Node>& weakNode,
                      const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
        sequence = ++shared->telemetrySequence;
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "imu", mapped);
            return;
        }

        const geometry_msgs::msg::Quaternion& q = msg->orientation;
        Quaternion attitude = Quaternion::Identity();
        bool attitudeValid = false;
        if (std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z)) {
            const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
            if (std::isfinite(norm) && norm > 0.0 &&
                std::abs(norm - 1.0) <= kImuQuaternionNormTolerance) {
                attitude = Quaternion{q.w / norm, q.x / norm, q.y / norm, q.z / norm};
                attitudeValid = true;
            }
        }

        bool stateFresh = false;
        StateCache stateCache;
        bool extendedFresh = false;
        ExtendedStateCache extendedCache;
        bool velocityFresh = false;
        Vec3 velocityNed = Vec3::Zero();
        {
            std::lock_guard<std::mutex> lock(shared->mutex);
            if (shared->state.has_value()) {
                const Duration age = mapped.receiveTime - shared->state->sampleTime;
                if (age >= ZERO_DURATION && age <= shared->options.mavrosStateTimeout) {
                    stateFresh = true;
                    stateCache = *shared->state;
                }
            }
            if (shared->extendedState.has_value()) {
                const Duration age = mapped.receiveTime - shared->extendedState->sampleTime;
                if (age >= ZERO_DURATION && age <= shared->options.extendedStateTimeout) {
                    extendedFresh = true;
                    extendedCache = *shared->extendedState;
                }
            }
            if (shared->velocity.has_value() && shared->velocity->valid) {
                const Duration age = mapped.receiveTime - shared->velocity->sampleTime;
                if (age >= ZERO_DURATION && age <= shared->options.mavrosVelocityTimeout) {
                    velocityFresh = true;
                    velocityNed = shared->velocity->velocityNedMps;
                }
            }
            ++shared->telemetryFrames;
            if (!(stateFresh && attitudeValid)) {
                ++shared->telemetryInvalidFrames;
            }
        }

        VehicleTelemetry telemetry;
        telemetry.header.sampleTime = mapped.sampleTime;
        telemetry.header.receiveTime = mapped.receiveTime;
        telemetry.header.publishTime = mapped.receiveTime;
        telemetry.header.sequence = sequence;
        telemetry.header.sourceId = kTelemetrySourceId;
        telemetry.header.epoch = shared->clock->epoch();
        telemetry.header.sessionId = 0;
        telemetry.header.valid = stateFresh && attitudeValid;
        // 无效姿态一律回落单位四元数；valid=false 已表明本帧不可用于控制/对齐。
        telemetry.attitudeBodyFluToWorldEnu = attitudeValid ? attitude : Quaternion::Identity();
        // state 缺失/过期时控制回读字段 fail-closed；landed 单独由 extended_state 决定。
        telemetry.linkConnected = stateFresh ? stateCache.connected : false;
        telemetry.armed = stateFresh ? stateCache.armed : false;
        telemetry.offboard = stateFresh ? stateCache.offboard : false;
        telemetry.landedKnown = extendedFresh;
        telemetry.landed = extendedFresh && extendedCache.landedState == 1;
        // F-04 真实 ROS 路径：MAVROS velocity_local（ENU）→ NED 缓存；仅当样本有效且未超过
        // mavrosVelocityTimeout 时声明 estimateValid。无订阅/无数据/非有限/过期一律 false＋零向量。
        // PX4 重启与参考系重置代次仍不识别（恒 0，P1-5 保持开放）。
        telemetry.px4VelocityEstimateValid = velocityFresh;
        telemetry.px4VelocityNedMps = velocityFresh ? velocityNed : Vec3::Zero();
        telemetry.px4RestartEpoch = 0;
        telemetry.frameResetEpoch = 0;
        invokeHandler(shared->telemetryHandler, telemetry, *node, "telemetry");
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "imu", error);
    } catch (...) {
        logCallbackFailure(*node, "imu");
    }
}

void handleOdometryMessage(const std::shared_ptr<BridgeSharedState>& shared,
                           const std::weak_ptr<rclcpp::Node>& weakNode,
                           const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
        sequence = ++shared->navigationSequence;
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "odometry", mapped);
            return;
        }

        const geometry_msgs::msg::Pose& pose = msg->pose.pose;
        const geometry_msgs::msg::Twist& twist = msg->twist.twist;
        const auto& q = pose.orientation;
        const OdometrySample sample{msg->header.frame_id, msg->child_frame_id,
                                    Vec3{pose.position.x, pose.position.y, pose.position.z},
                                    Quaternion{q.w, q.x, q.y, q.z},
                                    Vec3{twist.linear.x, twist.linear.y, twist.linear.z},
                                    Vec3{twist.angular.x, twist.angular.y, twist.angular.z}};
        const auto converted = adaptOdometry(shared->options.odometry, sample);
        const bool valid = converted.has_value();
        NavigationState navigation = converted.value_or(NavigationState{});
        navigation.header.sampleTime = mapped.sampleTime;
        navigation.header.receiveTime = mapped.receiveTime;
        navigation.header.publishTime = mapped.receiveTime;
        navigation.header.sequence = sequence;
        navigation.header.sourceId = kNavigationSourceId;
        navigation.header.epoch = shared->clock->epoch();
        navigation.header.sessionId = 0;
        navigation.header.valid = valid;
        navigation.frameResetEpoch = 0;
        {
            std::lock_guard<std::mutex> lock(shared->mutex);
            ++shared->navigationFrames;
            if (!valid) {
                ++shared->navigationInvalidFrames;
            }
        }
        invokeHandler(shared->navigationHandler, navigation, *node, "navigation");
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "odometry", error);
    } catch (...) {
        logCallbackFailure(*node, "odometry");
    }
}

/// TMF 回调（旧 16UC1 话题与增强 tmf8829_v1 话题共用）：
/// 时间映射/丢弃规则与其它输入一致；随后交给 TmfRosInputBridge 按 Image.encoding 分派解析，
/// 并由逐源 TmfInputGate 拒绝重复/回退/旧 epoch；拒绝帧不调用 handler。
void handleImageMessage(const std::shared_ptr<BridgeSharedState>& shared,
                        const std::weak_ptr<rclcpp::Node>& weakNode,
                        const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    const std::shared_ptr<rclcpp::Node> node = weakNode.lock();
    if (!node) {
        return;
    }
    std::uint64_t sequence = 0;
    std::shared_ptr<TmfRosInputBridge> tmfInput;
    {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->accepting.load(std::memory_order_acquire)) {
            return;
        }
        sequence = ++shared->tmfSequence;
        tmfInput = shared->tmfInput;
    }
    try {
        const MappedTime mapped = mapMessageTime(shared->options, *node, msg->header.stamp);
        if (!mapped.valid) {
            recordStampDrop(shared, *node, "tmf", mapped);
            return;
        }
        if (!tmfInput) {
            RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), kLogThrottlePeriodMs,
                                  "Ros2MavrosBridge: TMF input bridge unavailable; frame dropped");
            return;
        }
        TmfWireContext context;
        context.sampleTime = mapped.sampleTime;
        context.receiveTime = mapped.receiveTime;
        context.epoch = shared->clock->epoch();
        context.sessionId = 0;
        context.sourceId = kTmfSourceId;
        const TmfContractResult result = tmfInput->acceptImage(*msg, context, sequence);
        if (!result.accepted) {
            std::uint64_t dropped = 0;
            const char* category = "invalid_packet";
            {
                std::lock_guard<std::mutex> lock(shared->mutex);
                switch (result.reject) {
                    case TmfContractReject::UnsupportedFormat:
                        dropped = ++shared->droppedUnsupportedTmf;
                        category = "unsupported_format";
                        break;
                    case TmfContractReject::InvalidPacket:
                        dropped = ++shared->droppedInvalidTmf;
                        category = "invalid_packet";
                        break;
                    case TmfContractReject::DuplicateOrRollback:
                        dropped = ++shared->droppedOutOfOrderTmf;
                        category = "out_of_order";
                        break;
                    case TmfContractReject::StaleEpoch:
                        dropped = ++shared->droppedOutOfOrderTmf;
                        category = "stale_epoch";
                        break;
                    case TmfContractReject::InvalidHeader:
                        dropped = ++shared->droppedOutOfOrderTmf;
                        category = "invalid_header";
                        break;
                    case TmfContractReject::None:
                        dropped = ++shared->droppedInvalidTmf;
                        break;
                }
            }
            RCLCPP_WARN_THROTTLE(
                node->get_logger(), *node->get_clock(), kLogThrottlePeriodMs,
                "Ros2MavrosBridge: dropped TMF image (%s: reason=%s encoding=%s width=%u height=%u "
                "step=%u bytes=%zu bigendian=%u total=%llu)",
                category, result.reason.c_str(), msg->encoding.c_str(),
                static_cast<unsigned>(msg->width), static_cast<unsigned>(msg->height),
                static_cast<unsigned>(msg->step), msg->data.size(),
                static_cast<unsigned>(msg->is_bigendian), static_cast<unsigned long long>(dropped));
            return;
        }
        {
            std::lock_guard<std::mutex> lock(shared->mutex);
            ++shared->tmfFrames;
        }
        invokeHandler(shared->tmfHandler, result.frame, *node, "tmf");
    } catch (const std::exception& error) {
        logCallbackFailure(*node, "tmf", error);
    } catch (...) {
        logCallbackFailure(*node, "tmf");
    }
}

/// 真实 MAVROS 输出 sink。只发布 PositionTarget 到 setpoint_raw/local；不切模式、不解锁、不写参数。
class Ros2MavrosSink final : public ICommandSink {
public:
    explicit Ros2MavrosSink(std::shared_ptr<BridgeSharedState> shared)
        : shared_(std::move(shared)) {}

    std::string name() const override { return "mavros"; }

    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Mavros, true, true, true};
    }

    Status send(const VelocityCommand& command) override;

    void close() override { closed_.store(true, std::memory_order_release); }

private:
    std::shared_ptr<BridgeSharedState> shared_;
    std::atomic<bool> closed_{false};
};

Status Ros2MavrosSink::send(const VelocityCommand& command) {
    if (closed_.load(std::memory_order_acquire)) {
        return Status::error("ros2_mavros_sink_closed");
    }
    // 整段发送在共享锁内串行化：校验、图状态检查与 publish 之间不会与 stop/另一 sink 交错；
    // 每次 send 至多 publish 一次，不重试、不重放历史命令。
    std::lock_guard<std::mutex> lock(shared_->mutex);
    if (!shared_->accepting.load(std::memory_order_acquire)) {
        return Status::error("ros2_bridge_not_running");
    }
    const std::shared_ptr<rclcpp::Node> node = shared_->node;
    const MavrosPublisher::SharedPtr publisher = shared_->publisher;
    if (!node || !publisher) {
        return Status::error("ros2_setpoint_publisher_missing");
    }
    if (!rclcpp::ok()) {
        return Status::error("ros2_context_not_running");
    }

    Ros2VelocityWireMessage wire;
    try {
        // 冻结的 VIO世界->PX4 ENU 偏航偏置随命令携带；prestream 为 0。
        wire = makeRos2VelocityWireMessage(command, command.vioToPx4YawOffsetRad);
    } catch (const std::exception& error) {
        return Status::error(std::string("ros2_velocity_command_invalid:") + error.what());
    }
    // 与 MavrosSetpointMapper 一致：零加速度 -> 2503（忽略加速度）；非零加速度前馈 ->
    // 2055（保留 velocity+acceleration+yaw，忽略 position/yaw_rate）。
    if (wire.typeMask != kVelocityYawTypeMask &&
        wire.typeMask != kVelocityAccelerationYawTypeMask) {
        return Status::error("ros2_type_mask_invalid");
    }
    if (!std::isfinite(wire.velocityEnuX) || !std::isfinite(wire.velocityEnuY) ||
        !std::isfinite(wire.velocityEnuZ) || !std::isfinite(wire.accelerationEnuX) ||
        !std::isfinite(wire.accelerationEnuY) || !std::isfinite(wire.accelerationEnuZ) ||
        !std::isfinite(wire.yawEnuRad) || !std::isfinite(wire.yawRateNedRadps)) {
        return Status::error("ros2_wire_non_finite");
    }

    try {
        const std::size_t localPublishers = node->count_publishers(shared_->setpointLocalTopic);
        const std::size_t attitudePublishers = node->count_publishers(shared_->setpointAttitudeTopic);
        const std::size_t subscribers = publisher->get_subscription_count();
        if (localPublishers != 1U) {
            return Status::error("ros2_setpoint_publisher_conflict:local=" +
                                 std::to_string(localPublishers));
        }
        if (attitudePublishers != 0U) {
            return Status::error("ros2_attitude_publisher_conflict:attitude=" +
                                 std::to_string(attitudePublishers));
        }
        if (subscribers == 0U) {
            return Status::error("ros2_setpoint_no_subscriber");
        }

        mavros_msgs::msg::PositionTarget message;
        message.header.stamp = node->now();
        message.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
        message.type_mask = static_cast<std::uint16_t>(wire.typeMask);
        message.position.x = 0.0;
        message.position.y = 0.0;
        message.position.z = 0.0;
        message.velocity.x = wire.velocityEnuX;
        message.velocity.y = wire.velocityEnuY;
        message.velocity.z = wire.velocityEnuZ;
        message.acceleration_or_force.x = wire.accelerationEnuX;
        message.acceleration_or_force.y = wire.accelerationEnuY;
        message.acceleration_or_force.z = wire.accelerationEnuZ;
        message.yaw = static_cast<float>(wire.yawEnuRad);
        // 旧 sendSetpoint 语义：MAVROS ROS 侧输入的 yaw_rate 为 ENU 符号，取 NED yaw_rate 的负值；
        // 当前 mapper 固定 yawRateNedRadps=0，因此实际发出 0。
        message.yaw_rate = static_cast<float>(-wire.yawRateNedRadps);
        publisher->publish(message);
        ++shared_->sentSetpoints;
    } catch (const std::exception& error) {
        return Status::error(std::string("ros2_setpoint_publish_failed:") + error.what());
    } catch (...) {
        return Status::error("ros2_setpoint_publish_failed");
    }
    return Status::ok();
}

}  // namespace

struct Ros2MavrosBridge::Impl {
    enum class Lifecycle : std::uint8_t { Idle, Running, Stopping };

    Impl(Ros2MavrosOptions options, Ros2MavrosBridge::TelemetryHandler telemetryHandler,
         Ros2MavrosBridge::NavigationHandler navigationHandler,
         Ros2MavrosBridge::TmfHandler tmfHandler)
        : shared(std::make_shared<BridgeSharedState>()) {
        shared->options = std::move(options);
        shared->clock = shared->options.clock;
        shared->telemetryHandler = std::move(telemetryHandler);
        shared->navigationHandler = std::move(navigationHandler);
        shared->tmfHandler = std::move(tmfHandler);
        shared->tmfInput = std::make_shared<TmfRosInputBridge>(shared->options.tmfConfig);
        shared->setpointLocalTopic = joinTopic(shared->options.mavrosNamespace, "setpoint_raw/local");
        shared->setpointAttitudeTopic =
            joinTopic(shared->options.mavrosNamespace, "setpoint_raw/attitude");
    }

    ~Impl() { stop(); }

    Status start();
    void stop();
    [[nodiscard]] bool isRunning() const;
    [[nodiscard]] std::unique_ptr<ICommandSink> createCommandSink();

    mutable std::mutex lifecycleMutex;
    mutable std::condition_variable lifecycleCv;
    Lifecycle lifecycle{Lifecycle::Idle};
    bool ownsRclcpp{false};
    // 一旦本对象执行过进程级 rclcpp::shutdown()，不再允许同实例重新 init（Jazzy/Fast DDS 下
    // 重建节点可能在 rclcpp::init 长时间阻塞）；需要重启时由外部重新 init 或重启进程。
    bool processShutdownCompleted{false};
    std::shared_ptr<BridgeSharedState> shared;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
    std::thread spinThread;
};

Status Ros2MavrosBridge::Impl::start() {
    std::unique_lock<std::mutex> lock(lifecycleMutex);
    if (lifecycle == Lifecycle::Running) {
        if (shared->accepting.load(std::memory_order_acquire) && rclcpp::ok()) {
            return Status::ok();
        }
        return Status::error("ros2_bridge_stopped_unexpectedly");
    }
    if (lifecycle == Lifecycle::Stopping) {
        return Status::error("ros2_bridge_stopping");
    }
    if (processShutdownCompleted) {
        return Status::error("ros2_bridge_process_shutdown_completed");
    }
    if (!shared->clock) {
        return Status::error("ros2_bridge_clock_required");
    }
    const auto simulationClock = std::dynamic_pointer_cast<SimulationClock>(shared->clock);
    if (shared->options.gazeboClock && !simulationClock) {
        return Status::error("gazebo_requires_simulation_clock");
    }
    if (shared->options.nodeName.empty()) {
        return Status::error("ros2_bridge_node_name_empty");
    }
    if (shared->options.mavrosNamespace.empty()) {
        return Status::error("ros2_bridge_mavros_namespace_empty");
    }
    if (shared->options.odometry.topic.empty()) {
        return Status::error("ros2_bridge_vio_odom_topic_empty");
    }
    if (shared->options.tmfTopic.empty()) {
        return Status::error("ros2_bridge_tmf_topic_empty");
    }
    if (!shared->options.tmfRawTopic.empty() && shared->options.tmfRawTopic == shared->options.tmfTopic) {
        return Status::error("ros2_bridge_tmf_topics_conflict");
    }
    if (shared->options.mavrosVelocityLocalTopic.empty()) {
        return Status::error("ros2_bridge_velocity_topic_empty");
    }
    if (shared->options.mavrosVelocityLocalTopic.front() == '/') {
        return Status::error("ros2_bridge_velocity_topic_must_be_relative");
    }
    if (shared->options.mavrosVelocityTimeout < ZERO_DURATION) {
        return Status::error("ros2_bridge_velocity_timeout_negative");
    }
    if (shared->options.mavrosVelocityTimeout == ZERO_DURATION) {
        return Status::error("ros2_bridge_velocity_timeout_zero");
    }

    // rclcpp::init 在已初始化上下文中会抛异常；仅在全局上下文未就绪时初始化，并记录所有权。
    static std::mutex initMutex;
    bool initializedHere = false;
    {
        std::lock_guard<std::mutex> initLock(initMutex);
        if (!rclcpp::ok()) {
            try {
                rclcpp::init(0, nullptr);
                initializedHere = true;
            } catch (const std::exception& error) {
                if (!rclcpp::ok()) {
                    return Status::error(std::string("ros2_rclcpp_init_failed:") + error.what());
                }
            }
        }
    }

    auto cleanupFailedStart = [&]() {
        executor.reset();
        subscriptions.clear();
        {
            std::lock_guard<std::mutex> coreLock(shared->mutex);
            shared->accepting.store(false, std::memory_order_release);
            shared->publisher.reset();
            shared->node.reset();
            shared->state.reset();
            shared->extendedState.reset();
            shared->velocity.reset();
        }
        if (initializedHere) {
            try {
                rclcpp::shutdown();
            } catch (...) {
            }
            processShutdownCompleted = true;
        }
    };

    std::shared_ptr<rclcpp::Node> node;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
    MavrosPublisher::SharedPtr publisher;
    try {
        node = std::make_shared<rclcpp::Node>(shared->options.nodeName);
        exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        exec->add_node(node);
        const std::weak_ptr<rclcpp::Node> weakNode = node;
        const rclcpp::SensorDataQoS sensorQos;
        if (shared->options.gazeboClock) {
            // 与所有输入共用单线程 executor。暂停不推进，回跳清除上一代飞控回读。
            subs.push_back(node->create_subscription<rosgraph_msgs::msg::Clock>(
                "/clock", rclcpp::ClockQoS(),
                [shared = shared, simulationClock](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
                    if (!shared->accepting.load() || msg->clock.sec < 0 || msg->clock.nanosec >= 1'000'000'000U) {
                        return;
                    }
                    const auto time = RuntimeTime::fromNanoseconds(
                        static_cast<std::int64_t>(msg->clock.sec) * 1'000'000'000LL + msg->clock.nanosec);
                    const auto delta = time - simulationClock->now();
                    if (delta < ZERO_DURATION) {
                        std::lock_guard<std::mutex> lock(shared->mutex);
                        shared->state.reset();
                        shared->extendedState.reset();
                        shared->velocity.reset();
                        shared->tmfInput->reset();
                        simulationClock->jumpTo(time);
                    } else if (delta > ZERO_DURATION) {
                        simulationClock->advance(delta);
                    }
                }));
        }
        const std::string stateTopic = joinTopic(shared->options.mavrosNamespace, "state");
        const std::string extendedStateTopic =
            joinTopic(shared->options.mavrosNamespace, "extended_state");
        const std::string imuTopic = joinTopic(shared->options.mavrosNamespace, "imu/data");
        subs.push_back(node->create_subscription<mavros_msgs::msg::State>(
            stateTopic, sensorQos,
            [shared = shared, weakNode](const mavros_msgs::msg::State::ConstSharedPtr msg) {
                handleStateMessage(shared, weakNode, msg);
            }));
        subs.push_back(node->create_subscription<mavros_msgs::msg::ExtendedState>(
            extendedStateTopic, sensorQos,
            [shared = shared, weakNode](
                const mavros_msgs::msg::ExtendedState::ConstSharedPtr msg) {
                handleExtendedStateMessage(shared, weakNode, msg);
            }));
        subs.push_back(node->create_subscription<sensor_msgs::msg::Imu>(
            imuTopic, sensorQos,
            [shared = shared, weakNode](const sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                handleImuMessage(shared, weakNode, msg);
            }));
        const std::string velocityTopic =
            joinTopic(shared->options.mavrosNamespace, shared->options.mavrosVelocityLocalTopic);
        subs.push_back(node->create_subscription<geometry_msgs::msg::TwistStamped>(
            velocityTopic, sensorQos,
            [shared = shared, weakNode](const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
                handleVelocityMessage(shared, weakNode, msg);
            }));
        subs.push_back(node->create_subscription<nav_msgs::msg::Odometry>(
            shared->options.odometry.topic, sensorQos,
            [shared = shared, weakNode](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                handleOdometryMessage(shared, weakNode, msg);
            }));
        subs.push_back(node->create_subscription<sensor_msgs::msg::Image>(
            shared->options.tmfTopic, sensorQos,
            [shared = shared, weakNode](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
                handleImageMessage(shared, weakNode, msg);
            }));
        // 增强真实 TMF 契约话题（Image encoding="tmf8829_v1"）；空串禁用订阅。
        // 两个话题共用 handleImageMessage，由 TmfRosInputBridge 按 encoding 分派并分别做时序门。
        if (!shared->options.tmfRawTopic.empty()) {
            subs.push_back(node->create_subscription<sensor_msgs::msg::Image>(
                shared->options.tmfRawTopic, sensorQos,
                [shared = shared, weakNode](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
                    handleImageMessage(shared, weakNode, msg);
                }));
        }
        if (!shared->options.gazeboClock) {
            publisher = node->create_publisher<mavros_msgs::msg::PositionTarget>(
                shared->setpointLocalTopic, sensorQos);
        }
    } catch (const std::exception& error) {
        cleanupFailedStart();
        return Status::error(std::string("ros2_bridge_start_failed:") + error.what());
    } catch (...) {
        cleanupFailedStart();
        return Status::error("ros2_bridge_start_failed");
    }

    {
        std::lock_guard<std::mutex> coreLock(shared->mutex);
        shared->state.reset();
        shared->extendedState.reset();
        shared->velocity.reset();
        shared->telemetrySequence = 0;
        shared->navigationSequence = 0;
        shared->tmfSequence = 0;
        if (shared->tmfInput) {
            shared->tmfInput->reset();
        }
        shared->telemetryFrames = 0;
        shared->telemetryInvalidFrames = 0;
        shared->navigationFrames = 0;
        shared->navigationInvalidFrames = 0;
        shared->velocityFrames = 0;
        shared->velocityInvalidFrames = 0;
        shared->tmfFrames = 0;
        shared->droppedZeroStamp = 0;
        shared->droppedFutureStamp = 0;
        shared->droppedUnsupportedTmf = 0;
        shared->droppedInvalidTmf = 0;
        shared->droppedOutOfOrderTmf = 0;
        shared->sentSetpoints = 0;
        shared->node = node;
        shared->publisher = publisher;
        shared->stopRequested.store(false, std::memory_order_release);
        shared->accepting.store(true, std::memory_order_release);
    }
    executor = exec;
    subscriptions = std::move(subs);
    ownsRclcpp = initializedHere;
    try {
        spinThread = std::thread([shared = shared, exec = exec]() {
            // 用有界 spin_all 循环代替裸 spin()：stopRequested 在进入循环前/等待中均被检查，
            // 避免 cancel() 早于 spin() 进入时丢失唤醒而让 stop() 永久 join。
            while (!shared->stopRequested.load(std::memory_order_acquire) && rclcpp::ok()) {
                try {
                    exec->spin_all(std::chrono::milliseconds(50));
                } catch (const std::exception& error) {
                    if (shared->stopRequested.load(std::memory_order_acquire)) {
                        break;
                    }
                    shared->accepting.store(false, std::memory_order_release);
                    std::shared_ptr<rclcpp::Node> spinNode;
                    {
                        std::lock_guard<std::mutex> coreLock(shared->mutex);
                        spinNode = shared->node;
                    }
                    if (spinNode) {
                        RCLCPP_ERROR(spinNode->get_logger(),
                                     "Ros2MavrosBridge: executor stopped with exception: %s",
                                     error.what());
                    }
                    break;
                } catch (...) {
                    shared->accepting.store(false, std::memory_order_release);
                    break;
                }
            }
            shared->accepting.store(false, std::memory_order_release);
        });
    } catch (const std::exception& error) {
        ownsRclcpp = false;
        cleanupFailedStart();
        return Status::error(std::string("ros2_bridge_spin_thread_failed:") + error.what());
    } catch (...) {
        ownsRclcpp = false;
        cleanupFailedStart();
        return Status::error("ros2_bridge_spin_thread_failed");
    }
    lifecycle = Lifecycle::Running;
    return Status::ok();
}

void Ros2MavrosBridge::Impl::stop() {
    std::unique_lock<std::mutex> lock(lifecycleMutex);
    if (lifecycle == Lifecycle::Idle) {
        return;
    }
    if (lifecycle == Lifecycle::Stopping) {
        lifecycleCv.wait(lock, [this]() { return lifecycle == Lifecycle::Idle; });
        return;
    }
    lifecycle = Lifecycle::Stopping;
    shared->accepting.store(false, std::memory_order_release);
    shared->stopRequested.store(true, std::memory_order_release);
    std::thread threadToJoin = std::move(spinThread);
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec = executor;
    std::shared_ptr<rclcpp::Node> node;
    {
        std::lock_guard<std::mutex> coreLock(shared->mutex);
        node = shared->node;
    }
    // 不持生命周期锁/共享锁 join，避免阻塞回调或其它调用方；仅支持从非 ROS 回调线程 stop/析构。
    lock.unlock();
    if (exec) {
        try {
            exec->cancel();
        } catch (...) {
        }
    }
    if (threadToJoin.joinable()) {
        threadToJoin.join();
    }

    std::uint64_t telemetryFrames = 0;
    std::uint64_t telemetryInvalidFrames = 0;
    std::uint64_t navigationFrames = 0;
    std::uint64_t navigationInvalidFrames = 0;
    std::uint64_t velocityFrames = 0;
    std::uint64_t velocityInvalidFrames = 0;
    std::uint64_t tmfFrames = 0;
    std::uint64_t droppedZeroStamp = 0;
    std::uint64_t droppedFutureStamp = 0;
    std::uint64_t droppedUnsupportedTmf = 0;
    std::uint64_t droppedInvalidTmf = 0;
    std::uint64_t droppedOutOfOrderTmf = 0;
    std::uint64_t sentSetpoints = 0;
    {
        std::lock_guard<std::mutex> coreLock(shared->mutex);
        shared->accepting.store(false, std::memory_order_release);
        shared->publisher.reset();
        shared->node.reset();
        shared->state.reset();
        shared->extendedState.reset();
        shared->velocity.reset();
        telemetryFrames = shared->telemetryFrames;
        telemetryInvalidFrames = shared->telemetryInvalidFrames;
        navigationFrames = shared->navigationFrames;
        navigationInvalidFrames = shared->navigationInvalidFrames;
        velocityFrames = shared->velocityFrames;
        velocityInvalidFrames = shared->velocityInvalidFrames;
        tmfFrames = shared->tmfFrames;
        droppedZeroStamp = shared->droppedZeroStamp;
        droppedFutureStamp = shared->droppedFutureStamp;
        droppedUnsupportedTmf = shared->droppedUnsupportedTmf;
        droppedInvalidTmf = shared->droppedInvalidTmf;
        droppedOutOfOrderTmf = shared->droppedOutOfOrderTmf;
        sentSetpoints = shared->sentSetpoints;
    }
    executor.reset();
    subscriptions.clear();
    if (shared->tmfInput) {
        shared->tmfInput->reset();
    }
    if (node && rclcpp::ok()) {
        RCLCPP_INFO(node->get_logger(),
                    "Ros2MavrosBridge stopped: telemetry=%llu (invalid=%llu) navigation=%llu "
                    "(invalid=%llu) velocity=%llu (invalid=%llu) tmf=%llu setpoints=%llu "
                    "dropped_zero_stamp=%llu dropped_future_stamp=%llu dropped_tmf_format=%llu "
                    "dropped_tmf_invalid=%llu dropped_tmf_order=%llu",
                    static_cast<unsigned long long>(telemetryFrames),
                    static_cast<unsigned long long>(telemetryInvalidFrames),
                    static_cast<unsigned long long>(navigationFrames),
                    static_cast<unsigned long long>(navigationInvalidFrames),
                    static_cast<unsigned long long>(velocityFrames),
                    static_cast<unsigned long long>(velocityInvalidFrames),
                    static_cast<unsigned long long>(tmfFrames),
                    static_cast<unsigned long long>(sentSetpoints),
                    static_cast<unsigned long long>(droppedZeroStamp),
                    static_cast<unsigned long long>(droppedFutureStamp),
                    static_cast<unsigned long long>(droppedUnsupportedTmf),
                    static_cast<unsigned long long>(droppedInvalidTmf),
                    static_cast<unsigned long long>(droppedOutOfOrderTmf));
    }
    const bool owned = ownsRclcpp;
    ownsRclcpp = false;
    if (owned) {
        try {
            rclcpp::shutdown();
        } catch (...) {
        }
        processShutdownCompleted = true;
    }
    lock.lock();
    lifecycle = Lifecycle::Idle;
    lifecycleCv.notify_all();
}

bool Ros2MavrosBridge::Impl::isRunning() const {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    return lifecycle == Lifecycle::Running && shared->accepting.load(std::memory_order_acquire) &&
           rclcpp::ok();
}

std::unique_ptr<ICommandSink> Ros2MavrosBridge::Impl::createCommandSink() {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (lifecycle != Lifecycle::Running) {
        return nullptr;
    }
    std::lock_guard<std::mutex> coreLock(shared->mutex);
    if (!shared->accepting.load(std::memory_order_acquire) || !shared->node || !shared->publisher) {
        return nullptr;
    }
    if (!rclcpp::ok()) {
        return nullptr;
    }
    return std::make_unique<Ros2MavrosSink>(shared);
}

Ros2MavrosBridge::Ros2MavrosBridge(Ros2MavrosOptions options, TelemetryHandler telemetryHandler,
                                   NavigationHandler navigationHandler, TmfHandler tmfHandler)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(telemetryHandler),
                                   std::move(navigationHandler), std::move(tmfHandler))) {}

Ros2MavrosBridge::~Ros2MavrosBridge() {
    if (impl_) {
        impl_->stop();
    }
}

Status Ros2MavrosBridge::start() { return impl_->start(); }

void Ros2MavrosBridge::stop() { impl_->stop(); }

bool Ros2MavrosBridge::isRunning() const { return impl_->isRunning(); }

Status Ros2MavrosBridge::waitForSetpointSubscriber(Duration timeout) const {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + timeout;
    while (isRunning()) {
        MavrosPublisher::SharedPtr publisher;
        {
            std::lock_guard<std::mutex> lock(impl_->shared->mutex);
            publisher = impl_->shared->publisher;
        }
        try {
            if (publisher && publisher->get_subscription_count() != 0U) {
                return Status::ok();
            }
        } catch (const std::exception& error) {
            return Status::error(std::string("ros2_discovery_error:") + error.what());
        }
        if (Clock::now() >= deadline) {
            return Status::error("ros2_setpoint_no_subscriber");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return Status::error("ros2_bridge_not_running");
}

std::unique_ptr<ICommandSink> Ros2MavrosBridge::createCommandSink() {
    return impl_->createCommandSink();
}

}  // namespace boomBirds
