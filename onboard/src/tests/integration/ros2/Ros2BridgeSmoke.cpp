// ROS 2 环回 smoke：不启动真实 MAVROS/PX4，只在独立 DDS domain 的本机环回内验证
// Ros2MavrosBridge 的输入映射、TMF 解码、sink 拒发/发送与 stop/init 所有权。
// 仅 BB_BUILD_ROS2 时手工构建；含自己的 main，不加入默认 GTest。

#include "hal/ros2/Ros2MavrosBridge.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"
#include "hal/common/mavros/Ros2MavrosWire.hpp"

namespace {

using namespace std::chrono_literals;

int gFailures = 0;

#define CHECK(condition)                                                                       \
    do {                                                                                       \
        if (!(condition)) {                                                                    \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: " #condition "\n";     \
            ++gFailures;                                                                       \
        }                                                                                      \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                                \
    do {                                                                                       \
        const double actualValue_ = static_cast<double>(actual);                               \
        const double expectedValue_ = static_cast<double>(expected);                           \
        if (!(std::abs(actualValue_ - expectedValue_) <= static_cast<double>(tolerance))) {    \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK_NEAR failed: " #actual         \
                      << "=" << actualValue_ << " expected " << expectedValue_ << "\n";      \
            ++gFailures;                                                                       \
        }                                                                                      \
    } while (false)

class SmokeClock final : public boomBirds::IClock {
public:
    SmokeClock() : anchor_(std::chrono::steady_clock::now()) {}

    boomBirds::RuntimeTime now() const override {
        const auto elapsed =
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - anchor_);
        return boomBirds::RuntimeTime::fromNanoseconds(elapsed.count());
    }
    std::uint64_t epoch() const override { return 1; }
    std::string name() const override { return "smoke"; }

private:
    std::chrono::steady_clock::time_point anchor_;
};

struct Collected {
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<boomBirds::VehicleTelemetry> telemetry;
    std::vector<boomBirds::NavigationState> navigation;
    std::vector<boomBirds::TmfRawFrame> tmf;
    std::vector<mavros_msgs::msg::PositionTarget> setpoints;
};

template <typename Predicate>
bool waitFor(Collected& collected, std::chrono::milliseconds timeout, Predicate predicate) {
    std::unique_lock<std::mutex> lock(collected.mutex);
    return collected.cv.wait_for(lock, timeout, predicate);
}

template <typename PublishFn, typename WaitFn>
bool publishUntil(PublishFn publish, WaitFn wait, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        publish();
        if (wait()) {
            return true;
        }
    }
    return false;
}

std::optional<boomBirds::VehicleTelemetry> latestTelemetry(Collected& collected) {
    std::lock_guard<std::mutex> lock(collected.mutex);
    if (collected.telemetry.empty()) {
        return std::nullopt;
    }
    return collected.telemetry.back();
}

std::optional<boomBirds::NavigationState> latestNavigation(Collected& collected) {
    std::lock_guard<std::mutex> lock(collected.mutex);
    if (collected.navigation.empty()) {
        return std::nullopt;
    }
    return collected.navigation.back();
}

std::optional<boomBirds::TmfRawFrame> latestTmf(Collected& collected) {
    std::lock_guard<std::mutex> lock(collected.mutex);
    if (collected.tmf.empty()) {
        return std::nullopt;
    }
    return collected.tmf.back();
}

std::optional<mavros_msgs::msg::PositionTarget> latestSetpoint(Collected& collected) {
    std::lock_guard<std::mutex> lock(collected.mutex);
    if (collected.setpoints.empty()) {
        return std::nullopt;
    }
    return collected.setpoints.back();
}

boomBirds::Vec3 rotateZ(const boomBirds::Vec3& value, double angleRad) {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    return boomBirds::Vec3{c * value.x() - s * value.y(), s * value.x() + c * value.y(), value.z()};
}

/// 本进程内 fake MAVROS/VIO/TMF 发布者与 setpoint 订阅者。
class FakePeer {
public:
    explicit FakePeer(const std::string& suffix) {
        node = std::make_shared<rclcpp::Node>("bb_ros2_smoke_fake_" + suffix);
        statePub = node->create_publisher<mavros_msgs::msg::State>("/mavros/state", rclcpp::SensorDataQoS());
        extendedPub = node->create_publisher<mavros_msgs::msg::ExtendedState>(
            "/mavros/extended_state", rclcpp::SensorDataQoS());
        imuPub = node->create_publisher<sensor_msgs::msg::Imu>("/mavros/imu/data", rclcpp::SensorDataQoS());
        odomPub = node->create_publisher<nav_msgs::msg::Odometry>(
            "/boom_birds/vio/odom_ego", rclcpp::SensorDataQoS());
        tmfPub = node->create_publisher<sensor_msgs::msg::Image>(
            "/boom_birds/tmf_slant_mm", rclcpp::SensorDataQoS());
        velocityPub = node->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/mavros/local_position/velocity_local", rclcpp::SensorDataQoS());
        executor.add_node(node);
        spinThread = std::thread([this]() {
            try {
                executor.spin();
            } catch (...) {
            }
        });
    }

    ~FakePeer() { stop(); }

    FakePeer(const FakePeer&) = delete;
    FakePeer& operator=(const FakePeer&) = delete;

    void stop() {
        if (!node) {
            return;
        }
        executor.cancel();
        if (spinThread.joinable()) {
            spinThread.join();
        }
        setpointSub.reset();
        extraLocalPub.reset();
        statePub.reset();
        extendedPub.reset();
        imuPub.reset();
        odomPub.reset();
        tmfPub.reset();
        velocityPub.reset();
        executor.remove_node(node);
        node.reset();
    }

    bool waitForSubscriptionsMatched(std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (statePub->get_subscription_count() > 0 && extendedPub->get_subscription_count() > 0 &&
                imuPub->get_subscription_count() > 0 && odomPub->get_subscription_count() > 0 &&
                velocityPub->get_subscription_count() > 0 && tmfPub->get_subscription_count() > 0) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    }

    bool waitForLocalPublisherState(std::size_t expectedLocal, std::size_t expectedAttitude,
                                    std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (node->count_publishers("/mavros/setpoint_raw/local") == expectedLocal &&
                node->count_publishers("/mavros/setpoint_raw/attitude") == expectedAttitude) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    }

    bool createSetpointSubscription(Collected& collected) {
        setpointSub = node->create_subscription<mavros_msgs::msg::PositionTarget>(
            "/mavros/setpoint_raw/local", rclcpp::SensorDataQoS(),
            [&collected](const mavros_msgs::msg::PositionTarget::ConstSharedPtr msg) {
                {
                    std::lock_guard<std::mutex> lock(collected.mutex);
                    collected.setpoints.push_back(*msg);
                }
                collected.cv.notify_all();
            });
        const auto deadline = std::chrono::steady_clock::now() + 5000ms;
        while (std::chrono::steady_clock::now() < deadline) {
            if (setpointSub->get_publisher_count() > 0) {
                return true;
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    }

    void publishState(bool connected, bool armed, const std::string& mode) {
        mavros_msgs::msg::State msg;
        msg.header.stamp = node->now();
        msg.connected = connected;
        msg.armed = armed;
        msg.mode = mode;
        statePub->publish(msg);
    }

    void publishExtended(std::uint8_t landedState) {
        mavros_msgs::msg::ExtendedState msg;
        msg.header.stamp = node->now();
        msg.landed_state = landedState;
        extendedPub->publish(msg);
    }

    void publishImu(double yawRad, double normScale = 1.0) {
        sensor_msgs::msg::Imu msg;
        msg.header.stamp = node->now();
        msg.orientation.w = std::cos(yawRad * 0.5) * normScale;
        msg.orientation.x = 0.0;
        msg.orientation.y = 0.0;
        msg.orientation.z = std::sin(yawRad * 0.5) * normScale;
        imuPub->publish(msg);
    }

    void publishImuZeroStamp(double yawRad) {
        sensor_msgs::msg::Imu msg;  // header.stamp 保持 0
        msg.orientation.w = std::cos(yawRad * 0.5);
        msg.orientation.z = std::sin(yawRad * 0.5);
        imuPub->publish(msg);
    }

    void publishImuFutureStamp(double yawRad, double futureSeconds) {
        sensor_msgs::msg::Imu msg;
        const builtin_interfaces::msg::Time future =
            node->now() + rclcpp::Duration::from_seconds(futureSeconds);
        msg.header.stamp = future;
        msg.orientation.w = std::cos(yawRad * 0.5);
        msg.orientation.z = std::sin(yawRad * 0.5);
        imuPub->publish(msg);
    }

    void publishOdomZeroStamp() {
        nav_msgs::msg::Odometry msg;
        msg.pose.pose.orientation.w = 1.0;
        odomPub->publish(msg);
    }

    void publishTmfZeroStamp(std::uint32_t side) {
        sensor_msgs::msg::Image msg;
        msg.width = side;
        msg.height = side;
        msg.encoding = "16UC1";
        msg.step = side * 2U;
        msg.data.assign(static_cast<std::size_t>(side) * side * 2U, 0U);
        tmfPub->publish(msg);
    }

    void publishOdom(const boomBirds::Vec3& position, const boomBirds::Vec3& velocity, double yawRad) {
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = node->now();
        msg.header.frame_id = "odom";
        msg.pose.pose.position.x = position.x();
        msg.pose.pose.position.y = position.y();
        msg.pose.pose.position.z = position.z();
        msg.pose.pose.orientation.w = std::cos(yawRad * 0.5);
        msg.pose.pose.orientation.z = std::sin(yawRad * 0.5);
        msg.twist.twist.linear.x = velocity.x();
        msg.twist.twist.linear.y = velocity.y();
        msg.twist.twist.linear.z = velocity.z();
        odomPub->publish(msg);
    }

    void publishOdomNaNs() {
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = node->now();
        msg.pose.pose.position.x = std::nan("");
        msg.pose.pose.orientation.w = 1.0;
        odomPub->publish(msg);
    }

    /// MAVROS 2.15.1 velocity_local：线速度数值为 local ENU（header.frame_id 可能标为 base_link）。
    void publishVelocityEnu(const boomBirds::Vec3& velocityEnu) {
        geometry_msgs::msg::TwistStamped msg;
        msg.header.stamp = node->now();
        msg.header.frame_id = "base_link";
        msg.twist.linear.x = velocityEnu.x();
        msg.twist.linear.y = velocityEnu.y();
        msg.twist.linear.z = velocityEnu.z();
        velocityPub->publish(msg);
    }

    void publishVelocityEnuNaNs() {
        geometry_msgs::msg::TwistStamped msg;
        msg.header.stamp = node->now();
        msg.twist.linear.x = std::nan("");
        msg.twist.linear.y = 0.0;
        msg.twist.linear.z = 0.0;
        velocityPub->publish(msg);
    }

    void publishTmf(std::uint32_t side, const std::string& encoding = "16UC1") {
        sensor_msgs::msg::Image msg;
        msg.header.stamp = node->now();
        msg.header.frame_id = "tmf8829";
        msg.width = side;
        msg.height = side;
        msg.encoding = encoding;
        msg.is_bigendian = 0;
        msg.step = side * 2U;
        msg.data.resize(static_cast<std::size_t>(side) * side * 2U);
        for (std::uint32_t row = 0; row < side; ++row) {
            for (std::uint32_t col = 0; col < side; ++col) {
                const std::size_t index = static_cast<std::size_t>(row) * side + col;
                const std::uint16_t raw = static_cast<std::uint16_t>((index * 7U + 3U) % 65536U);
                msg.data[index * 2U] = static_cast<std::uint8_t>(raw & 0xFFU);
                msg.data[index * 2U + 1U] = static_cast<std::uint8_t>((raw >> 8U) & 0xFFU);
            }
        }
        tmfPub->publish(msg);
    }

    std::shared_ptr<rclcpp::Node> node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<mavros_msgs::msg::State>::SharedPtr statePub;
    rclcpp::Publisher<mavros_msgs::msg::ExtendedState>::SharedPtr extendedPub;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuPub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr tmfPub;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocityPub;
    rclcpp::Subscription<mavros_msgs::msg::PositionTarget>::SharedPtr setpointSub;
    rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr extraLocalPub;
    std::thread spinThread;
};

int runSmoke() {
    const std::string suffix = std::to_string(static_cast<long long>(::getpid()));
    const std::string localTopic = "/mavros/setpoint_raw/local";
    const std::string attitudeTopic = "/mavros/setpoint_raw/attitude";

    // 1) 未配置 clock 时必须拒绝启动，且不创建 sink。
    {
        boomBirds::Ros2MavrosOptions badOptions;
        badOptions.clock = nullptr;
        boomBirds::Ros2MavrosBridge badBridge(badOptions, nullptr, nullptr, nullptr);
        const boomBirds::Status badStatus = badBridge.start();
        CHECK(!badStatus.isOk());
        CHECK(!badStatus.message().empty());
        CHECK(badBridge.createCommandSink() == nullptr);
    }

    // 1b) F-04 选项校验：空/绝对 topic 与负/零 timeout 必须在进入 rclcpp init 前拒绝。
    {
        auto clock = std::make_shared<SmokeClock>();
        const auto tryStart = [&clock](const std::function<void(boomBirds::Ros2MavrosOptions&)>& mutate) {
            boomBirds::Ros2MavrosOptions bad;
            bad.nodeName = "bb_ros2_smoke_bad_" + std::to_string(static_cast<long long>(::getpid()));
            bad.clock = clock;
            mutate(bad);
            boomBirds::Ros2MavrosBridge bridge(bad, nullptr, nullptr, nullptr);
            return bridge.start();
        };
        const boomBirds::Status emptyTopic = tryStart(
            [](boomBirds::Ros2MavrosOptions& o) { o.mavrosVelocityLocalTopic.clear(); });
        const boomBirds::Status absoluteTopic = tryStart(
            [](boomBirds::Ros2MavrosOptions& o) { o.mavrosVelocityLocalTopic = "/local_position/velocity_local"; });
        const boomBirds::Status negativeTimeout = tryStart(
            [](boomBirds::Ros2MavrosOptions& o) { o.mavrosVelocityTimeout = boomBirds::milliseconds(-1); });
        const boomBirds::Status zeroTimeout = tryStart(
            [](boomBirds::Ros2MavrosOptions& o) { o.mavrosVelocityTimeout = boomBirds::ZERO_DURATION; });
        const auto expectStartFailure = [](const boomBirds::Status& status, const char* needle) {
            if (status.isOk() || status.message().find(needle) == std::string::npos) {
                std::cerr << "expected start failure containing " << needle << ", got ok="
                          << (status.isOk() ? "true" : "false") << " message=" << status.message()
                          << "\n";
                ++gFailures;
            }
        };
        expectStartFailure(emptyTopic, "ros2_bridge_velocity_topic_empty");
        expectStartFailure(absoluteTopic, "ros2_bridge_velocity_topic_must_be_relative");
        expectStartFailure(negativeTimeout, "ros2_bridge_velocity_timeout_negative");
        expectStartFailure(zeroTimeout, "ros2_bridge_velocity_timeout_zero");
    }

    boomBirds::Ros2MavrosOptions options;
    options.nodeName = "bb_ros2_smoke_bridge_" + suffix;
    options.mavrosNamespace = "/mavros";
    options.odometry.topic = "/boom_birds/vio/odom_ego";
    options.tmfTopic = "/boom_birds/tmf_slant_mm";
    // 缩短超时以覆盖 state/extended 过期路径；正常 DDS 环回延迟远小于该窗口。
    options.mavrosStateTimeout = boomBirds::milliseconds(800);
    options.extendedStateTimeout = boomBirds::milliseconds(600);
    options.mavrosVelocityTimeout = boomBirds::milliseconds(500);
    options.clock = std::make_shared<SmokeClock>();

    Collected collected;
    auto telemetryHandler = [&collected](const boomBirds::VehicleTelemetry& value) {
        {
            std::lock_guard<std::mutex> lock(collected.mutex);
            collected.telemetry.push_back(value);
        }
        collected.cv.notify_all();
    };
    auto navigationHandler = [&collected](const boomBirds::NavigationState& value) {
        {
            std::lock_guard<std::mutex> lock(collected.mutex);
            collected.navigation.push_back(value);
        }
        collected.cv.notify_all();
    };
    auto tmfHandler = [&collected](const boomBirds::TmfRawFrame& value) {
        {
            std::lock_guard<std::mutex> lock(collected.mutex);
            collected.tmf.push_back(value);
        }
        collected.cv.notify_all();
    };

    auto countTelemetry = [&collected]() {
        std::lock_guard<std::mutex> lock(collected.mutex);
        return collected.telemetry.size();
    };
    auto countNavigation = [&collected]() {
        std::lock_guard<std::mutex> lock(collected.mutex);
        return collected.navigation.size();
    };
    auto countTmf = [&collected]() {
        std::lock_guard<std::mutex> lock(collected.mutex);
        return collected.tmf.size();
    };
    auto countSetpoints = [&collected]() {
        std::lock_guard<std::mutex> lock(collected.mutex);
        return collected.setpoints.size();
    };

    boomBirds::Ros2MavrosBridge bridge(options, telemetryHandler, navigationHandler, tmfHandler);
    CHECK(!bridge.waitForSetpointSubscriber(boomBirds::milliseconds(10)).isOk());
    CHECK(bridge.createCommandSink() == nullptr);  // 未 start 时无 sink
    const boomBirds::Status firstStart = bridge.start();
    CHECK(firstStart.isOk());
    if (!firstStart.isOk()) {
        std::cerr << "bridge.start failed: " << firstStart.message() << "\n";
        return 1;
    }
    CHECK(bridge.isRunning());
    CHECK(bridge.start().isOk());  // 重复 start 幂等
    CHECK(bridge.isRunning());

    std::unique_ptr<boomBirds::ICommandSink> sink;
    {
        FakePeer peer(suffix);
        const bool matched = peer.waitForSubscriptionsMatched(8000ms);
        CHECK(matched);
        if (!matched) {
            std::cerr << "fake publishers were not matched by bridge subscriptions\n";
            return 1;
        }

        // 2) stamp==0 或未来 > rosNow+100ms 的消息一律丢弃并计数，绝不用 nowRuntime 伪造采样时刻。
        const std::size_t dropTelemetryBefore = countTelemetry();
        const std::size_t dropNavigationBefore = countNavigation();
        const std::size_t dropTmfBefore = countTmf();
        for (int repeat = 0; repeat < 3; ++repeat) {
            peer.publishImuZeroStamp(0.5);
            std::this_thread::sleep_for(20ms);
        }
        for (int repeat = 0; repeat < 3; ++repeat) {
            peer.publishImuFutureStamp(0.5, 2.0);
            std::this_thread::sleep_for(20ms);
        }
        peer.publishOdomZeroStamp();
        peer.publishTmfZeroStamp(16);
        std::this_thread::sleep_for(300ms);
        CHECK(countTelemetry() == dropTelemetryBefore);
        CHECK(countNavigation() == dropNavigationBefore);
        CHECK(countTmf() == dropTmfBefore);

        // 3) 已收到 IMU 但 state 缺失：必须发布 valid=false，且所有控制回读字段 fail-closed。
        const bool gotInvalid = publishUntil(
            [&peer]() { peer.publishImu(0.5); },
            [&collected]() {
                return waitFor(collected, 400ms, [&collected]() {
                    return !collected.telemetry.empty() && !collected.telemetry.back().header.valid;
                });
            },
            4000ms);
        CHECK(gotInvalid);
        const auto invalidTelemetry = latestTelemetry(collected);
        if (invalidTelemetry) {
            const auto& t = *invalidTelemetry;
            CHECK(!t.header.valid);
            CHECK(t.header.sourceId == 1u);
            CHECK(t.header.epoch == 1u);
            CHECK(t.header.sequence >= 1u);
            CHECK(t.header.sampleTime.nanoseconds() > 0);
            CHECK(t.header.sampleTime <= t.header.receiveTime);
            CHECK(t.header.receiveTime == t.header.publishTime);
            CHECK(!t.linkConnected);
            CHECK(!t.armed);
            CHECK(!t.offboard);
            CHECK(!t.landedKnown);
            CHECK(!t.landed);
            CHECK(!t.px4VelocityEstimateValid);
            CHECK(t.px4RestartEpoch == 0u);
            CHECK(t.frameResetEpoch == 0u);
            // state 缺失只让整帧 valid=false；IMU 姿态本身有效时仍保留归一化值供诊断。
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.norm(), 1.0, 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.w(), std::cos(0.25), 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.z(), std::sin(0.25), 1e-9);
        }

        // 3) state/extended 新鲜 + IMU 单位四元数（1.004 在 0.01 容差内，应归一化）=> valid=true。
        const std::size_t beforeValid = countTelemetry();
        const bool gotValid = publishUntil(
            [&peer]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.5, 1.004);
            },
            [&collected, beforeValid]() {
                return waitFor(collected, 400ms, [&collected, beforeValid]() {
                    return collected.telemetry.size() > beforeValid && collected.telemetry.back().header.valid &&
                           collected.telemetry.back().landedKnown && collected.telemetry.back().landed;
                });
            },
            6000ms);
        CHECK(gotValid);
        const auto validTelemetry = latestTelemetry(collected);
        if (validTelemetry) {
            const auto& t = *validTelemetry;
            CHECK(t.header.valid);
            CHECK(t.header.sourceId == 1u);
            CHECK(t.header.epoch == 1u);
            CHECK(t.header.receiveTime == t.header.publishTime);
            CHECK(t.header.sampleTime.nanoseconds() > 0);
            CHECK(t.header.sampleTime <= t.header.receiveTime);
            CHECK((t.header.receiveTime - t.header.sampleTime) < boomBirds::seconds(1.0));
            CHECK(t.linkConnected);
            CHECK(!t.armed);
            CHECK(t.offboard);
            CHECK(t.landedKnown);
            CHECK(t.landed);
            CHECK(!t.px4VelocityEstimateValid);
            CHECK(t.px4RestartEpoch == 0u);
            CHECK(t.frameResetEpoch == 0u);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.norm(), 1.0, 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.w(), std::cos(0.25), 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.x(), 0.0, 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.y(), 0.0, 1e-9);
            CHECK_NEAR(t.attitudeBodyFluToWorldEnu.z(), std::sin(0.25), 1e-9);
            std::cout << "[smoke] valid telemetry seq=" << t.header.sequence << "\n";
        }

        // 3b) 姿态范数超出 0.01 容差：即使 state 新鲜也必须 valid=false，姿态回落单位四元数。
        const std::size_t beforeBadQuat = countTelemetry();
        const bool gotBadQuat = publishUntil(
            [&peer]() { peer.publishImu(0.5, 1.5); },
            [&collected, beforeBadQuat]() {
                return waitFor(collected, 400ms, [&collected, beforeBadQuat]() {
                    return collected.telemetry.size() > beforeBadQuat && !collected.telemetry.back().header.valid;
                });
            },
            3000ms);
        CHECK(gotBadQuat);
        const auto badQuatTelemetry = latestTelemetry(collected);
        if (badQuatTelemetry) {
            CHECK(!badQuatTelemetry->header.valid);
            CHECK_NEAR(badQuatTelemetry->attitudeBodyFluToWorldEnu.w(), 1.0, 1e-12);
            CHECK_NEAR(badQuatTelemetry->attitudeBodyFluToWorldEnu.z(), 0.0, 1e-12);
        }

        // 4) state/extended 过期：新 IMU 必须得到 valid=false，landedKnown/link 回读 fail-closed。
        std::this_thread::sleep_for(1000ms);
        const std::size_t beforeStale = countTelemetry();
        const bool gotStale = publishUntil(
            [&peer]() { peer.publishImu(0.5); },
            [&collected, beforeStale]() {
                return waitFor(collected, 400ms, [&collected, beforeStale]() {
                    return collected.telemetry.size() > beforeStale && !collected.telemetry.back().header.valid;
                });
            },
            4000ms);
        CHECK(gotStale);
        const auto staleTelemetry = latestTelemetry(collected);
        if (staleTelemetry) {
            const auto& t = *staleTelemetry;
            CHECK(!t.header.valid);
            CHECK(!t.linkConnected);
            CHECK(!t.armed);
            CHECK(!t.offboard);
            CHECK(!t.landedKnown);
            CHECK(!t.landed);
        }
        const std::size_t beforeRecover = countTelemetry();
        const bool recovered = publishUntil(
            [&peer]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.4);
            },
            [&collected, beforeRecover]() {
                return waitFor(collected, 400ms, [&collected, beforeRecover]() {
                    return collected.telemetry.size() > beforeRecover && collected.telemetry.back().header.valid;
                });
            },
            5000ms);
        CHECK(recovered);

        // 4b) F-04 MAVROS velocity_local：ENU -> NED 映射、非有限值不冒充有效、超时回落无效。
        const boomBirds::Vec3 velEnu{0.3, 0.2, 0.05};
        const std::size_t beforeVel = countTelemetry();
        const bool gotVel = publishUntil(
            [&peer, &velEnu]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.4);
                peer.publishVelocityEnu(velEnu);
            },
            [&collected, beforeVel]() {
                return waitFor(collected, 400ms, [&collected, beforeVel]() {
                    return collected.telemetry.size() > beforeVel &&
                           collected.telemetry.back().px4VelocityEstimateValid;
                });
            },
            5000ms);
        CHECK(gotVel);
        if (const auto t = latestTelemetry(collected); t && t->px4VelocityEstimateValid) {
            // ENU(E,N,U) -> NED(N,E,D) = (E.y, E.x, -E.z)；不按 frame_id 旋转。
            CHECK_NEAR(t->px4VelocityNedMps.x(), velEnu.y(), 1e-12);
            CHECK_NEAR(t->px4VelocityNedMps.y(), velEnu.x(), 1e-12);
            CHECK_NEAR(t->px4VelocityNedMps.z(), -velEnu.z(), 1e-12);
        }

        // 非有限线速度：缓存立即标为无效 → estimateValid=false、向量清零（不把 NaN 交给控制层）。
        // 必须在 500 ms 缓存超时之前观察到 false（否则“忽略 NaN 等旧缓存超时”也会通过，断言即空转）。
        const std::size_t beforeVelNaN = countTelemetry();
        const bool gotVelNaN = publishUntil(
            [&peer]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.4);
                peer.publishVelocityEnuNaNs();
            },
            [&collected, beforeVelNaN]() {
                return waitFor(collected, 150ms, [&collected, beforeVelNaN]() {
                    return collected.telemetry.size() > beforeVelNaN &&
                           collected.telemetry.back().header.valid &&
                           !collected.telemetry.back().px4VelocityEstimateValid;
                });
            },
            350ms);
        CHECK(gotVelNaN);  // must become false before the 500 ms cache timeout (not just via aging)
        if (const auto t = latestTelemetry(collected); t && !t->px4VelocityEstimateValid) {
            CHECK_NEAR(t->px4VelocityNedMps.norm(), 0.0, 0.0);
        }

        // 速度样本超过 mavrosVelocityTimeout(500 ms) 未更新：即使 IMU/state 新鲜也回落 false。
        const std::size_t beforeVelStale = countTelemetry();
        const bool gotVelAgain = publishUntil(
            [&peer, &velEnu]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.4);
                peer.publishVelocityEnu(velEnu);
            },
            [&collected, beforeVelStale]() {
                return waitFor(collected, 400ms, [&collected, beforeVelStale]() {
                    return collected.telemetry.size() > beforeVelStale &&
                           collected.telemetry.back().px4VelocityEstimateValid;
                });
            },
            5000ms);
        CHECK(gotVelAgain);
        std::this_thread::sleep_for(700ms);
        const std::size_t beforeVelStale2 = countTelemetry();
        const bool gotVelStale = publishUntil(
            [&peer]() {
                peer.publishState(true, false, "OFFBOARD");
                peer.publishExtended(1);
                peer.publishImu(0.4);
            },
            [&collected, beforeVelStale2]() {
                return waitFor(collected, 400ms, [&collected, beforeVelStale2]() {
                    return collected.telemetry.size() > beforeVelStale2 &&
                           collected.telemetry.back().header.valid &&
                           !collected.telemetry.back().px4VelocityEstimateValid;
                });
            },
            5000ms);
        CHECK(gotVelStale);

        // 5) 导航：世界系 ENU 位置/速度、四元数归一化与 yaw。
        const boomBirds::Vec3 navPosition{1.5, -2.0, 0.75};
        const boomBirds::Vec3 navVelocity{0.3, -0.2, 0.1};
        const std::size_t beforeNav = countNavigation();
        const bool gotNav = publishUntil(
            [&peer, &navPosition, &navVelocity]() { peer.publishOdom(navPosition, navVelocity, 0.4); },
            [&collected, beforeNav]() {
                return waitFor(collected, 400ms, [&collected, beforeNav]() {
                    return collected.navigation.size() > beforeNav && collected.navigation.back().header.valid;
                });
            },
            5000ms);
        CHECK(gotNav);
        const auto validNavigation = latestNavigation(collected);
        if (validNavigation) {
            const auto& n = *validNavigation;
            CHECK(n.header.valid);
            CHECK(n.header.sourceId == 2u);
            CHECK(n.header.epoch == 1u);
            CHECK(n.header.sequence >= 1u);
            CHECK(n.header.sampleTime.nanoseconds() > 0);
            CHECK(n.header.sampleTime <= n.header.receiveTime);
            CHECK(n.header.receiveTime == n.header.publishTime);
            CHECK_NEAR(n.positionEnuM.x(), navPosition.x(), 1e-12);
            CHECK_NEAR(n.positionEnuM.y(), navPosition.y(), 1e-12);
            CHECK_NEAR(n.positionEnuM.z(), navPosition.z(), 1e-12);
            // twist.linear 按契约直接作为全局 ENU 世界系速度，不做机体系旋转。
            CHECK_NEAR(n.velocityEnuMps.x(), navVelocity.x(), 1e-12);
            CHECK_NEAR(n.velocityEnuMps.y(), navVelocity.y(), 1e-12);
            CHECK_NEAR(n.velocityEnuMps.z(), navVelocity.z(), 1e-12);
            CHECK_NEAR(n.attitudeBodyFluToWorldEnu.norm(), 1.0, 1e-12);
            CHECK_NEAR(n.yawEnuRad, 0.4, 1e-12);
            CHECK(n.frameResetEpoch == 0u);
            std::cout << "[smoke] valid navigation seq=" << n.header.sequence << "\n";
        }

        const std::size_t beforeInvalidNav = countNavigation();
        const bool gotInvalidNav = publishUntil(
            [&peer]() { peer.publishOdomNaNs(); },
            [&collected, beforeInvalidNav]() {
                return waitFor(collected, 400ms, [&collected, beforeInvalidNav]() {
                    return collected.navigation.size() > beforeInvalidNav &&
                           !collected.navigation.back().header.valid;
                });
            },
            4000ms);
        CHECK(gotInvalidNav);
        const auto invalidNavigation = latestNavigation(collected);
        if (invalidNavigation && validNavigation) {
            const auto& n = *invalidNavigation;
            CHECK(!n.header.valid);
            CHECK(n.header.sourceId == 2u);
            CHECK(n.header.sequence > validNavigation->header.sequence);
            CHECK(n.header.sampleTime.nanoseconds() > 0);
            CHECK(n.header.sampleTime <= n.header.receiveTime);
            CHECK(n.header.receiveTime == n.header.publishTime);
            CHECK_NEAR(n.positionEnuM.norm(), 0.0, 0.0);
            CHECK_NEAR(n.velocityEnuMps.norm(), 0.0, 0.0);
            CHECK_NEAR(n.yawEnuRad, 0.0, 0.0);
            CHECK(n.frameResetEpoch == 0u);
        }

        // 6) TMF：16/32 原始 uint16 码值原样转 float；不支持格式丢弃且计数/日志。
        const std::size_t beforeTmf16 = countTmf();
        const bool gotTmf16 = publishUntil(
            [&peer]() { peer.publishTmf(16); },
            [&collected, beforeTmf16]() {
                return waitFor(collected, 400ms, [&collected, beforeTmf16]() {
                    return collected.tmf.size() > beforeTmf16;
                });
            },
            5000ms);
        CHECK(gotTmf16);
        const auto tmf16 = latestTmf(collected);
        if (tmf16) {
            const auto& f = *tmf16;
            CHECK(f.header.valid);
            CHECK(f.header.sourceId == 3u);
            CHECK(f.header.epoch == 1u);
            CHECK(f.header.sequence >= 1u);
            CHECK(f.header.sampleTime.nanoseconds() > 0);
            CHECK(f.header.sampleTime <= f.header.receiveTime);
            CHECK(f.header.receiveTime == f.header.publishTime);
            CHECK(f.zonesPerSide == 16u);
            CHECK(f.encoding == boomBirds::TmfEncoding::SlantMillimeters);
            CHECK(f.sourceKind == boomBirds::TmfSourceKind::RosTopic);
            CHECK(f.encodedValues.size() == 256u);
            CHECK(f.zoneValidMask.empty());
            CHECK(!f.noReturnConfirmed);
            CHECK(f.calibrationVersion.empty());
            for (std::size_t index : {std::size_t{0}, std::size_t{5}, std::size_t{255}}) {
                const float expected = static_cast<float>((index * 7U + 3U) % 65536U);
                CHECK_NEAR(f.encodedValues[index], expected, 0.0);
            }
            std::cout << "[smoke] valid tmf16 seq=" << f.header.sequence << "\n";
        }

        const std::size_t beforeTmf32 = countTmf();
        const bool gotTmf32 = publishUntil(
            [&peer]() { peer.publishTmf(32); },
            [&collected, beforeTmf32]() {
                return waitFor(collected, 400ms, [&collected, beforeTmf32]() {
                    return collected.tmf.size() > beforeTmf32;
                });
            },
            5000ms);
        CHECK(gotTmf32);
        const auto tmf32 = latestTmf(collected);
        if (tmf32) {
            const auto& f = *tmf32;
            CHECK(f.header.valid);
            CHECK(f.header.sourceId == 3u);
            CHECK(f.zonesPerSide == 32u);
            CHECK(f.encodedValues.size() == 1024u);
            CHECK_NEAR(f.encodedValues[0], 3.0, 0.0);
            CHECK_NEAR(f.encodedValues[1023], static_cast<float>((1023U * 7U + 3U) % 65536U), 0.0);
            if (tmf16) {
                CHECK(f.header.sequence > tmf16->header.sequence);
            }
        }

        const std::size_t beforeUnsupported = countTmf();
        for (int repeat = 0; repeat < 3; ++repeat) {
            peer.publishTmf(16, "mono8");  // 非 16UC1，应丢弃并计数/日志
            std::this_thread::sleep_for(30ms);
        }
        std::this_thread::sleep_for(300ms);
        CHECK(countTmf() == beforeUnsupported);

        // 7) 输出 sink：无订阅者/发布者冲突拒发，匹配后发送 PositionTarget；不重试、不重放。
        const bool publisherVisible = peer.waitForLocalPublisherState(1, 0, 6000ms);
        CHECK(publisherVisible);
        std::this_thread::sleep_for(150ms);
        sink = bridge.createCommandSink();
        CHECK(sink != nullptr);
        if (sink) {
            const boomBirds::SinkCapabilities caps = sink->capabilities();
            CHECK(sink->name() == "mavros");
            CHECK(caps.kind == boomBirds::SinkKind::Mavros);
            CHECK(caps.supportsYaw);
            CHECK(caps.isRealHardware);
            CHECK(caps.supportsPrestream);

            boomBirds::VelocityCommand command;
            command.header.valid = true;
            command.header.sequence = 77;
            command.header.sessionId = 11;
            command.velocityEnuMps = boomBirds::Vec3{0.25, -0.10, 0.05};
            command.accelerationEnuMps2 = boomBirds::Vec3{0.02, -0.01, 0.03};
            command.yawEnuRad = 0.7;
            command.yawRateRadps = 0.4;
            command.producerId = 1;
            command.yawRequired = true;
            command.purpose = boomBirds::CommandPurpose::Flight;
            command.vioToPx4YawOffsetRad = 0.25;

            const auto absent = bridge.waitForSetpointSubscriber(boomBirds::milliseconds(35));
            CHECK(!absent.isOk() && absent.message() == "ros2_setpoint_no_subscriber");
            bool rejectedNoSubscriber = false;
            std::string rejectReason;
            for (int attempt = 0; attempt < 40 && !rejectedNoSubscriber; ++attempt) {
                const boomBirds::Status status = sink->send(command);
                if (status.isOk()) {
                    CHECK(false);
                    std::cerr << "send() succeeded without any setpoint subscriber\n";
                    break;
                }
                rejectReason = status.message();
                if (rejectReason.find("no_subscriber") != std::string::npos) {
                    rejectedNoSubscriber = true;
                } else {
                    std::this_thread::sleep_for(50ms);
                }
            }
            CHECK(rejectedNoSubscriber);
            std::cout << "[smoke] no-subscriber reject: " << rejectReason << "\n";

            const bool subMatched = peer.createSetpointSubscription(collected);
            CHECK(subMatched);
            CHECK(bridge.waitForSetpointSubscriber(boomBirds::milliseconds(3000)).isOk());
            CHECK(peer.waitForLocalPublisherState(1, 0, 3000ms));
            std::this_thread::sleep_for(150ms);

            const std::size_t beforeSetpoint = countSetpoints();
            bool sentOk = false;
            std::string sendError;
            for (int attempt = 0; attempt < 40 && !sentOk; ++attempt) {
                const boomBirds::Status status = sink->send(command);
                if (status.isOk()) {
                    sentOk = true;
                    break;
                }
                sendError = status.message();
                if (sendError.find("no_subscriber") == std::string::npos) {
                    break;
                }
                std::this_thread::sleep_for(50ms);
            }
            CHECK(sentOk);
            if (!sentOk) {
                std::cerr << "send() failed with subscriber present: " << sendError << "\n";
            } else {
                const bool gotSetpoint = waitFor(collected, 3000ms, [&collected, beforeSetpoint]() {
                    return collected.setpoints.size() > beforeSetpoint;
                });
                CHECK(gotSetpoint);
                const auto setpoint = latestSetpoint(collected);
                if (setpoint) {
                    const auto& m = *setpoint;
                    const double offset = command.vioToPx4YawOffsetRad;
                    const boomBirds::Vec3 expectedVelocity = rotateZ(command.velocityEnuMps, offset);
                    const boomBirds::Vec3 expectedAcceleration =
                        rotateZ(command.accelerationEnuMps2, offset);
                    const double expectedYaw = boomBirds::wrapAngleRad(command.yawEnuRad + offset);
                    const boomBirds::Ros2VelocityWireMessage wire =
                        boomBirds::makeRos2VelocityWireMessage(command, offset);
                    CHECK(m.coordinate_frame == 1u);
                    // 该命令含非零加速度前馈 -> mapper 使用 2055（速度+加速度+yaw）。
                    CHECK(m.type_mask == boomBirds::kVelocityAccelerationYawTypeMask);
                    CHECK(m.type_mask == wire.typeMask);
                    CHECK_NEAR(m.position.x, 0.0, 0.0);
                    CHECK_NEAR(m.position.y, 0.0, 0.0);
                    CHECK_NEAR(m.position.z, 0.0, 0.0);
                    CHECK_NEAR(m.velocity.x, expectedVelocity.x(), 1e-9);
                    CHECK_NEAR(m.velocity.y, expectedVelocity.y(), 1e-9);
                    CHECK_NEAR(m.velocity.z, expectedVelocity.z(), 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.x, expectedAcceleration.x(), 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.y, expectedAcceleration.y(), 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.z, expectedAcceleration.z(), 1e-9);
                    CHECK_NEAR(m.velocity.x, wire.velocityEnuX, 1e-9);
                    CHECK_NEAR(m.velocity.y, wire.velocityEnuY, 1e-9);
                    CHECK_NEAR(m.velocity.z, wire.velocityEnuZ, 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.x, wire.accelerationEnuX, 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.y, wire.accelerationEnuY, 1e-9);
                    CHECK_NEAR(m.acceleration_or_force.z, wire.accelerationEnuZ, 1e-9);
                    CHECK_NEAR(m.yaw, expectedYaw, 1e-5);
                    CHECK_NEAR(m.yaw, wire.yawEnuRad, 1e-5);
                    CHECK_NEAR(m.yaw_rate, 0.0, 1e-6);
                    const std::int64_t stampNs =
                        static_cast<std::int64_t>(m.header.stamp.sec) * 1000000000LL +
                        static_cast<std::int64_t>(m.header.stamp.nanosec);
                    CHECK(stampNs > 0);
                    const std::int64_t nowNs = peer.node->now().nanoseconds();
                    CHECK(std::abs(nowNs - stampNs) < 2000000000LL);
                    std::cout << "[smoke] setpoint sent: type_mask=" << m.type_mask
                              << " yaw=" << m.yaw << " yaw_rate=" << m.yaw_rate << "\n";
                }
            }

            // 发布者冲突：额外 local 发布者使 count_publishers(local)!=1 -> 拒发。
            peer.extraLocalPub = peer.node->create_publisher<mavros_msgs::msg::PositionTarget>(
                localTopic, rclcpp::SensorDataQoS());
            const bool seesTwoPublishers = peer.waitForLocalPublisherState(2, 0, 4000ms);
            CHECK(seesTwoPublishers);
            std::this_thread::sleep_for(300ms);
            const boomBirds::Status conflictStatus = sink->send(command);
            CHECK(!conflictStatus.isOk());
            if (!conflictStatus.isOk()) {
                std::cout << "[smoke] publisher-conflict reject: " << conflictStatus.message() << "\n";
            } else {
                std::cerr << "send() did not reject local publisher conflict\n";
            }
            peer.extraLocalPub.reset();
            std::this_thread::sleep_for(100ms);  // 之后只验证 close()，无需等待图缓存回落到 1

            // close 幂等；close 后不得再发送。
            sink->close();
            sink->close();
            const boomBirds::Status afterClose = sink->send(command);
            CHECK(!afterClose.isOk());
            std::cout << "[smoke] closed-sink reject: " << afterClose.message() << "\n";
        }
    }  // FakePeer 停止并 join 自己的 executor

    std::cout << "[smoke] teardown: fake peer stopped, stopping bridge" << std::endl;
    // 8) 停止：bridge 拥有 rclcpp init/shutdown；sink 在停止后必须拒绝发送。
    if (sink) {
        sink->close();
        const boomBirds::Status stoppedStatus = sink->send(boomBirds::VelocityCommand{});
        CHECK(!stoppedStatus.isOk());
    }
    std::cout << "[smoke] calling bridge.stop() (owned rclcpp)" << std::endl;
    bridge.stop();
    std::cout << "[smoke] bridge.stop() returned" << std::endl;
    CHECK(!bridge.isRunning());
    CHECK(bridge.createCommandSink() == nullptr);
    bridge.stop();  // 幂等
    CHECK(!bridge.isRunning());
    CHECK(!rclcpp::ok());

    // 9) 本对象执行过进程级 shutdown 后，同实例 restart 必须确定性拒绝（避免重 init 阻塞）。
    std::cout << "[smoke] restart after owned shutdown (expect deterministic reject)" << std::endl;
    const boomBirds::Status restart = bridge.start();
    CHECK(!restart.isOk());
    CHECK(!restart.message().empty());
    CHECK(!bridge.isRunning());
    CHECK(bridge.createCommandSink() == nullptr);

    // 10) 外部已 rclcpp::init 时：bridge 不得 shutdown 外部上下文。
    std::cout << "[smoke] external-init ownership phase" << std::endl;
    rclcpp::init(0, nullptr);
    std::cout << "[smoke] external rclcpp::init returned" << std::endl;
    CHECK(rclcpp::ok());
    {
        boomBirds::Ros2MavrosOptions externalOptions;
        externalOptions.nodeName = "bb_ros2_smoke_external_" + suffix;
        externalOptions.clock = std::make_shared<SmokeClock>();
        boomBirds::Ros2MavrosBridge externalBridge(externalOptions, nullptr, nullptr, nullptr);
        std::cout << "[smoke] starting external bridge" << std::endl;
        const boomBirds::Status status = externalBridge.start();
        std::cout << "[smoke] external bridge start returned" << std::endl;
        CHECK(status.isOk());
        if (status.isOk()) {
            CHECK(externalBridge.isRunning());
            std::cout << "[smoke] stopping external bridge" << std::endl;
            externalBridge.stop();
            std::cout << "[smoke] external bridge stopped" << std::endl;
            CHECK(!externalBridge.isRunning());
            CHECK(rclcpp::ok());  // 外部上下文仍在
            externalBridge.stop();  // 幂等
            // 外部上下文未关闭时允许同实例再次 start/stop。
            const boomBirds::Status secondStart = externalBridge.start();
            CHECK(secondStart.isOk());
            CHECK(externalBridge.isRunning());
            externalBridge.stop();
            CHECK(!externalBridge.isRunning());
            CHECK(rclcpp::ok());
        } else {
            std::cerr << "external-init bridge start failed: " << status.message() << "\n";
        }
    }
    std::cout << "[smoke] shutdown external rclcpp" << std::endl;
    rclcpp::shutdown();
    std::cout << "[smoke] external rclcpp shutdown returned" << std::endl;
    CHECK(!rclcpp::ok());
    return gFailures == 0 ? 0 : 1;
}

}  // namespace

int main() {
    const int result = runSmoke();
    if (result == 0) {
        std::cout << "Ros2BridgeSmoke PASS\n";
    } else {
        std::cerr << "Ros2BridgeSmoke FAILED: " << gFailures << " checks\n";
    }
    return result;
}
