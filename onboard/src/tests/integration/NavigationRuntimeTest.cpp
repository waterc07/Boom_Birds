#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <unistd.h>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Status.hpp"
#include "config/ConfigLoader.hpp"
#include "hal/interface/ICommandSink.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionSources.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/SimulationClock.hpp"

namespace {

using namespace boomBirds;
using namespace std::chrono_literals;

class CountingSink final : public ICommandSink {
public:
    std::string name() const override { return "navigation_runtime_test_recording"; }
    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Recording, true, false, true};
    }
    Status send(const VelocityCommand& command) override {
        ++sent_;
        if (command.purpose == CommandPurpose::Prestream) {
            ++prestream_;
        } else {
            ++flight_;
        }
        return Status::ok();
    }
    void close() override { closed_ = true; }
    std::uint64_t sent() const { return sent_.load(); }
    std::uint64_t prestreamSent() const { return prestream_.load(); }
    std::uint64_t flightSent() const { return flight_.load(); }
    bool closed() const { return closed_; }

private:
    std::atomic<std::uint64_t> sent_{0};
    std::atomic<std::uint64_t> prestream_{0};
    std::atomic<std::uint64_t> flight_{0};
    bool closed_{false};
};

TmfRawFrame makeTmfFrame(RuntimeTime now, std::uint64_t epoch, std::uint64_t sequence, bool obstacle) {
    TmfRawFrame frame;
    frame.header.sampleTime = now;
    frame.header.receiveTime = now;
    frame.header.publishTime = now;
    frame.header.sequence = sequence;
    frame.header.epoch = epoch;
    frame.header.valid = true;
    frame.zonesPerSide = 32;
    frame.encoding = TmfEncoding::SlantMillimeters;
    frame.sourceKind = TmfSourceKind::Simulated;
    frame.encodedValues.assign(32 * 32, 0.0f);
    frame.zoneValidMask.assign(32 * 32, 1);
    if (obstacle) {
        // 全视场 0.6 m 斜距回波：覆盖走廊，ValidMeasurements（混合/遮挡语义由 Guard/Policy 判定）。
        frame.encodedValues.assign(32 * 32, 600.0f);
        frame.noReturnConfirmed = false;
    } else {
        frame.noReturnConfirmed = true;
    }
    return frame;
}

MissionDefinition makeHorizontalMission() {
    MissionDefinition mission;
    mission.name = "navigation_runtime_horizontal";
    mission.homePositionEnuM = Vec3::Zero();
    mission.homeYawEnuRad = 0.0;
    mission.positionToleranceM = 0.08;
    mission.speedToleranceMps = 0.12;
    mission.takeoffSpeedMps = 0.30;
    mission.transitSpeedMps = 0.30;
    mission.landingSpeedMps = 0.25;
    mission.landAtEnd = false;
    mission.waypoints = {Waypoint{Vec3{0.60, 0.0, 0.70}, 0.0, 0.0}};
    return mission;
}

class NavigationRuntimeHarness {
public:
    explicit NavigationRuntimeHarness(bool avoidanceEnabled) : mission_(makeHorizontalMission()) {
        const std::filesystem::path root = BB_ONBOARD_SOURCE_DIR;
        config::ApplicationConfig cfg =
            config::loadApplicationConfig(root / "config/runtime/onboard.yaml", config::ApplicationMode::Onboard);
        temp_ = std::filesystem::temp_directory_path() /
                ("bb_nav_runtime_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(reinterpret_cast<std::uintptr_t>(this)));
        std::error_code error;
        std::filesystem::remove_all(temp_, error);
        std::filesystem::create_directories(temp_, error);
        cfg.logging.directory = (temp_ / "logs").string();
        cfg.logging.console = false;
        cfg.algorithm.avoidance.enabled = avoidanceEnabled;
        clock_ = std::make_shared<SimulationClock>();
        sink_ = std::make_shared<CountingSink>();
        FlightRuntimeOptions options;
        options.config = cfg;
        options.mode = config::ApplicationMode::Onboard;
        options.manualMode = true;
        options.clock = clock_;
        options.sink = sink_;
        options.missionSource = std::make_unique<ConfigMissionSource>(mission_);
        options.logFileName = "navigation_runtime.jsonl";
        runtime_ = std::make_unique<FlightRuntime>(std::move(options));
    }
    ~NavigationRuntimeHarness() {
        if (runtime_) {
            runtime_->stop();
        }
        std::error_code error;
        std::filesystem::remove_all(temp_, error);
    }
    NavigationRuntimeHarness(const NavigationRuntimeHarness&) = delete;
    NavigationRuntimeHarness& operator=(const NavigationRuntimeHarness&) = delete;

    void tick(bool armed, bool obstacle, Duration navigationDelay = ZERO_DURATION, bool submitDepth = true) {
        const RuntimeTime now = clock_->now();
        VehicleTelemetry telemetry;
        telemetry.header.sampleTime = now;
        telemetry.header.receiveTime = now;
        telemetry.header.publishTime = now;
        telemetry.header.sequence = ++telemetrySequence_;
        telemetry.header.epoch = clock_->epoch();
        telemetry.header.valid = true;
        telemetry.attitudeBodyFluToWorldEnu = Quaternion::Identity();
        telemetry.linkConnected = true;
        telemetry.armed = armed;
        telemetry.offboard = armed;
        telemetry.landedKnown = true;
        telemetry.landed = !armed;
        telemetry.px4RestartEpoch = 1;
        runtime_->submitTelemetry(telemetry);
        NavigationState navigation;
        navigation.header = telemetry.header;
        navigation.header.sampleTime = now - navigationDelay;
        navigation.positionEnuM = mission_.homePositionEnuM;
        navigation.velocityEnuMps = Vec3::Zero();
        navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
        navigation.yawEnuRad = 0.0;
        runtime_->submitNavigation(navigation);
        if (submitDepth) {
            runtime_->submitTmf(makeTmfFrame(now, clock_->epoch(), ++tmfSequence_, obstacle));
        }
        runtime_->poll();
        clock_->advance(milliseconds(20));
    }

    std::shared_ptr<SimulationClock> clock() const { return clock_; }
    std::shared_ptr<CountingSink> sink() const { return sink_; }
    FlightRuntime& runtime() { return *runtime_; }

private:
    MissionDefinition mission_;
    std::filesystem::path temp_;
    std::shared_ptr<SimulationClock> clock_;
    std::shared_ptr<CountingSink> sink_;
    std::unique_ptr<FlightRuntime> runtime_;
    std::uint64_t telemetrySequence_{0};
    std::uint64_t tmfSequence_{0};
};

}  // namespace

// 导航避障运行时接入：默认关闭（既有配置/行为不变）；仿真配置显式开启后，TMF 回波经
// EchoProjector -> ObstacleMap -> ObstaclePolicy/AvoidanceSupervisor 参与控制参考。
TEST(NavigationRuntimeTest, ClearTmfKeepsFlightAndUpdatesObstacleMap) {
    NavigationRuntimeHarness harness(true);
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2), false);
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    EXPECT_EQ(harness.runtime().missionStatus().state, MissionState::Active);
    const StateSnapshot snapshot = harness.runtime().snapshot();
    EXPECT_TRUE(snapshot.avoidanceActive);
    EXPECT_EQ(snapshot.avoidanceMode, "clear");
    EXPECT_EQ(snapshot.obstacleCloudSize, 0u);  // 确认无目标帧无回波点
    EXPECT_GT(harness.runtime().counters().obstacleMapUpdates, 0u);
    EXPECT_EQ(harness.runtime().counters().avoidanceStops, 0u);
    EXPECT_EQ(harness.runtime().counters().avoidanceLatched, 0u);
    EXPECT_GT(harness.sink()->flightSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().invalidVelocityCommands, 0u);
}

TEST(NavigationRuntimeTest, ObstacleBrakesThenFailClosedWithoutDetourPlanner) {
    NavigationRuntimeHarness harness(true);
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2), false);
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);

    bool sawGuardObstacle = false;
    bool sawAvoidanceStop = false;
    bool sawRetryOrStop = false;
    bool latched = false;
    for (int i = 0; i < 500 && !latched; ++i) {
        harness.tick(true, true);
        const StateSnapshot snapshot = harness.runtime().snapshot();
        if (snapshot.guard.status == ForwardGuardStatus::Obstacle) {
            sawGuardObstacle = true;
        }
        if (snapshot.avoidanceMode == "stop") {
            sawAvoidanceStop = true;
        }
        if (snapshot.avoidanceMode == "retry" || snapshot.avoidanceMode == "stop") {
            sawRetryOrStop = true;
        }
        latched = harness.runtime().flightState() == FlightState::FaultLatched;
    }
    EXPECT_TRUE(sawGuardObstacle);
    EXPECT_TRUE(sawAvoidanceStop);
    EXPECT_TRUE(sawRetryOrStop);
    EXPECT_TRUE(latched) << "without an EGO detour planner, persistent obstacle must fail closed; state="
                          << toString(harness.runtime().flightState())
                          << " avoidanceMode=" << harness.runtime().snapshot().avoidanceMode
                          << " reason=" << harness.runtime().snapshot().avoidanceReason;
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    EXPECT_EQ(harness.runtime().missionStatus().state, MissionState::Failed);
    EXPECT_GE(harness.runtime().counters().avoidanceStops, 1u);
    EXPECT_GE(harness.runtime().counters().avoidanceLatched, 1u);
    EXPECT_NE(harness.runtime().lastError().find("avoidance_"), std::string::npos)
        << harness.runtime().lastError();
    const std::uint64_t flightAtFault = harness.sink()->flightSent();
    for (int i = 0; i < 20; ++i) {
        harness.tick(true, true);
    }
    EXPECT_EQ(harness.sink()->flightSent(), flightAtFault) << "faulted session must not send new flight commands";
}

TEST(NavigationRuntimeTest, ObstacleClearResumesFlight) {
    NavigationRuntimeHarness harness(true);
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2), false);
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    const std::uint64_t flightBeforeObstacle = harness.sink()->flightSent();
    for (int i = 0; i < 8; ++i) {
        harness.tick(true, true);
    }
    EXPECT_EQ(harness.runtime().snapshot().avoidanceMode, "stop");
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
    bool cleared = false;
    for (int i = 0; i < 200 && !cleared; ++i) {
        harness.tick(true, false);
        const StateSnapshot snapshot = harness.runtime().snapshot();
        cleared = snapshot.avoidanceMode == "clear" && harness.runtime().flightState() == FlightState::Executing;
    }
    EXPECT_TRUE(cleared) << "clear TMF must resume after obstacle recovery";
    EXPECT_FALSE(harness.runtime().sessionTerminal());
    EXPECT_GT(harness.runtime().counters().avoidanceStops, 0u);
    EXPECT_EQ(harness.runtime().counters().avoidanceLatched, 0u);
    // 恢复后仍可继续产生飞行指令（允许一周期制动后放行）。
    for (int i = 0; i < 20; ++i) {
        harness.tick(true, false);
    }
    EXPECT_GE(harness.sink()->flightSent(), flightBeforeObstacle);
    EXPECT_EQ(harness.runtime().counters().invalidVelocityCommands, 0u);
}

TEST(NavigationRuntimeTest, AvoidanceDisabledByDefaultLeavesExistingGuardBehavior) {
    NavigationRuntimeHarness harness(false);
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2), false);
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    for (int i = 0; i < 50; ++i) {
        harness.tick(true, true);
    }
    const StateSnapshot snapshot = harness.runtime().snapshot();
    EXPECT_FALSE(snapshot.avoidanceActive);
    EXPECT_TRUE(snapshot.avoidanceMode.empty());
    EXPECT_EQ(harness.runtime().counters().avoidanceStops, 0u);
    EXPECT_EQ(harness.runtime().counters().avoidanceLatched, 0u);
    EXPECT_EQ(harness.runtime().counters().obstacleMapUpdates, 0u);
    // Guard 仍按既有语义阻塞（保持目标），不会因缺少避障监督而放行。
    EXPECT_EQ(snapshot.guard.status, ForwardGuardStatus::Obstacle);
    EXPECT_TRUE(snapshot.guardBlocked);
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
}

TEST(NavigationRuntimeTest, LateNavigationPairsPendingTmfOnceAndStaleDataStaysBlocked) {
    NavigationRuntimeHarness harness(true);
    auto& runtime = harness.runtime();
    ASSERT_TRUE(runtime.initialize().isOk());
    ASSERT_TRUE(runtime.start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2), false);
    }
    ASSERT_EQ(runtime.flightState(), FlightState::Executing);
    const auto updates = runtime.counters().obstacleMapUpdates;
    const auto stamp = harness.clock()->now();
    harness.tick(true, true, milliseconds(10));
    auto snapshot = runtime.snapshot();
    EXPECT_TRUE(snapshot.tmfIsNew);
    EXPECT_FALSE(snapshot.tmfCapture);
    EXPECT_TRUE(snapshot.guardBlocked);
    EXPECT_EQ(snapshot.guard.reason, "missing_capture_pose");
    EXPECT_EQ(runtime.counters().obstacleMapUpdates, updates);

    // 下一周期只到导航，原来的 TMF 时刻现在有了两侧样本。
    harness.tick(true, false, milliseconds(10), false);
    snapshot = runtime.snapshot();
    EXPECT_FALSE(snapshot.tmfIsNew);
    ASSERT_TRUE(snapshot.tmfCapture);
    EXPECT_EQ(snapshot.tmfCapture->header.sampleTime, stamp);
    EXPECT_EQ(snapshot.guard.status, ForwardGuardStatus::Obstacle);
    EXPECT_GT(snapshot.obstacleCloudSize, 0u);
    EXPECT_EQ(runtime.counters().obstacleMapUpdates, updates + 1);

    for (int i = 0; i < 10; ++i) {
        harness.tick(true, false, milliseconds(10), false);
    }
    snapshot = runtime.snapshot();
    EXPECT_EQ(snapshot.guard.status, ForwardGuardStatus::Stale);
    EXPECT_TRUE(snapshot.guardBlocked);
    EXPECT_FALSE(snapshot.tmfCapture);
    EXPECT_EQ(snapshot.obstacleCloudSize, 0u);
    EXPECT_EQ(runtime.counters().obstacleMapUpdates, updates + 1);
}
