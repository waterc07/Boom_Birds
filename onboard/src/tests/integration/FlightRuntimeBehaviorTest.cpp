#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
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

class TestSink final : public ICommandSink {
public:
    explicit TestSink(SinkCapabilities capabilities = SinkCapabilities{SinkKind::Recording, true, false, true})
        : capabilities_(capabilities) {}
    std::string name() const override {
        return capabilities_.kind == SinkKind::Mavros ? "behavior_test_real_mavros" : "behavior_test_recording";
    }
    SinkCapabilities capabilities() const override { return capabilities_; }
    Status send(const VelocityCommand& command) override {
        ++sent_;
        if (command.purpose == CommandPurpose::Prestream) {
            ++prestreamSent_;
        } else {
            lastVerticalSpeed_ = command.velocityEnuMps.z();
            ++flightSent_;
        }
        return Status::ok();
    }
    void close() override { closed_ = true; }
    std::uint64_t sent() const { return sent_.load(); }
    std::uint64_t prestreamSent() const { return prestreamSent_.load(); }
    std::uint64_t flightSent() const { return flightSent_.load(); }
    double lastVerticalSpeed() const { return lastVerticalSpeed_.load(); }
    bool closed() const { return closed_; }

private:
    SinkCapabilities capabilities_;
    std::atomic<std::uint64_t> sent_{0};
    std::atomic<std::uint64_t> prestreamSent_{0};
    std::atomic<std::uint64_t> flightSent_{0};
    std::atomic<double> lastVerticalSpeed_{0.0};
    bool closed_{false};
};

TmfRawFrame makeNoTargetTmf(RuntimeTime now, std::uint64_t epoch, std::uint64_t sequence) {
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
    frame.noReturnConfirmed = true;
    return frame;
}

class RealHardwareSink final : public ICommandSink {
public:
    std::string name() const override { return "behavior_test_real_mavros"; }
    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Mavros, true, true, true};
    }
    Status send(const VelocityCommand&) override { return Status::ok(); }
    void close() override {}
};

class RuntimeHarness {
public:
    explicit RuntimeHarness(const MissionDefinition& mission,
                            const std::function<void(config::ApplicationConfig&)>& mutate = {})
        : mission_(mission) {
        const std::filesystem::path root = BB_ONBOARD_SOURCE_DIR;
        config::ApplicationConfig cfg =
            config::loadApplicationConfig(root / "config/runtime/onboard.yaml",
                                          config::ApplicationMode::Onboard);
        temp_ = std::filesystem::temp_directory_path() /
                ("bb_runtime_behavior_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(reinterpret_cast<std::uintptr_t>(this)));
        std::error_code ec;
        std::filesystem::remove_all(temp_, ec);
        std::filesystem::create_directories(temp_, ec);
        cfg.logging.directory = (temp_ / "logs").string();
        cfg.logging.console = false;
        if (mutate) {
            mutate(cfg);
        }
        clock_ = std::make_shared<SimulationClock>();
        // real_hardware 运行时要求 MAVROS 真实硬件 sink 能力；测试中用带计数的同能力假 sink。
        SinkCapabilities sinkCapabilities{SinkKind::Recording, true, false, true};
        if (cfg.output.authorization == config::OutputAuthorization::RealHardware) {
            sinkCapabilities = {SinkKind::Mavros, true, true, true};
        } else if (config::isTestOnlyAuthorization(cfg.output.authorization)) {
            sinkCapabilities = {SinkKind::TestOnlyMavros, true, false, true};
        }
        sink_ = std::make_shared<TestSink>(sinkCapabilities);
        FlightRuntimeOptions options;
        options.config = cfg;
        options.mode = config::ApplicationMode::Onboard;
        options.manualMode = true;
        options.clock = clock_;
        options.sink = sink_;
        options.missionSource = std::make_unique<ConfigMissionSource>(mission_);
        options.logFileName = "runtime_behavior.jsonl";
        runtime_ = std::make_unique<FlightRuntime>(std::move(options));
    }
    ~RuntimeHarness() {
        if (runtime_) {
            runtime_->stop();
        }
        std::error_code ec;
        std::filesystem::remove_all(temp_, ec);
    }
    RuntimeHarness(const RuntimeHarness&) = delete;
    RuntimeHarness& operator=(const RuntimeHarness&) = delete;

    void tick(bool armed, bool submitNav = true, bool submitTmf = true) {
        submitInputs(armed, submitNav, submitTmf);
        runtime_->poll();
        clock_->advance(milliseconds(20));
    }

    /// 只提交本周期输入、不 poll（用于构造“输入持续到达但控制任务暂停”的 G-04 断档注入）。
    void submitInputs(bool armed, bool submitNav = true, bool submitTmf = true,
                      std::optional<bool> offboard = std::nullopt) {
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
        telemetry.offboard = offboard.value_or(armed);
        telemetry.landedKnown = true;
        telemetry.landed = !armed || landed;
        telemetry.px4VelocityEstimateValid = px4VelocityEstimateValid_;
        telemetry.px4VelocityNedMps = px4VelocityNed_;
        telemetry.px4RestartEpoch = 1;
        telemetry.frameResetEpoch = 0;
        runtime_->submitTelemetry(telemetry);
        if (submitNav) {
            NavigationState navigation;
            navigation.header = telemetry.header;
            navigation.positionEnuM = mission_.homePositionEnuM;
            navigation.velocityEnuMps = Vec3::Zero();
            navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
            navigation.yawEnuRad = 0.0;
            runtime_->submitNavigation(navigation);
        }
        if (submitTmf) {
            const RuntimeTime sample = now;
            runtime_->submitTmf(makeNoTargetTmf(sample, clock_->epoch(), ++tmfSequence_));
            lastTmfSample_ = sample;
        }
    }

    bool landed{false};
    void submitTmfDirect(const TmfRawFrame& frame) { runtime_->submitTmf(frame); }
    void setPx4VelocityNed(const Vec3& velocityNed) { px4VelocityNed_ = velocityNed; }
    void setPx4VelocityEstimateValid(bool valid) { px4VelocityEstimateValid_ = valid; }
    void poll() { runtime_->poll(); }

    std::shared_ptr<SimulationClock> clock() const { return clock_; }
    std::shared_ptr<TestSink> sink() const { return sink_; }
    FlightRuntime& runtime() { return *runtime_; }
    const MissionDefinition& mission() const { return mission_; }
    RuntimeTime lastTmfSample() const { return lastTmfSample_; }
    std::uint64_t nextTmfSequence() { return ++tmfSequence_; }

private:
    MissionDefinition mission_;
    std::filesystem::path temp_;
    std::shared_ptr<SimulationClock> clock_;
    std::shared_ptr<TestSink> sink_;
    std::unique_ptr<FlightRuntime> runtime_;
    std::uint64_t telemetrySequence_{0};
    std::uint64_t tmfSequence_{0};
    Vec3 px4VelocityNed_{Vec3::Zero()};
    bool px4VelocityEstimateValid_{true};
    RuntimeTime lastTmfSample_{};
};

MissionDefinition loadHoverMission() {
    const std::filesystem::path root = BB_ONBOARD_SOURCE_DIR;
    return loadMissionDefinition(root / "config/missions/hover.yaml");
}

// F-10 / F-07 基础：仅有遥测、尚无导航样本时预流也必须实际发出。
TEST(FlightRuntimeBehaviorTest, NavigationBeforeTelemetryDoesNotFreezeSyntheticHeading) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (std::uint64_t i = 0; i < 20; ++i) {
        const auto now = harness.clock()->now();
        NavigationState early;
        early.header = {now, now, now, i + 1, 2, harness.clock()->epoch(), 0, true};
        early.attitudeBodyFluToWorldEnu = rotationFromYaw(0.7);
        early.yawEnuRad = 0.7;
        ASSERT_TRUE(harness.runtime().submitNavigation(early));
        harness.poll();
        harness.clock()->advance(milliseconds(20));
    }
    for (int i = 0; i < 150; ++i) {
        harness.tick(i >= 110);
    }
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
    EXPECT_GT(harness.sink()->flightSent(), 0u);
}

TEST(FlightRuntimeBehaviorTest, SimulatorOffboardBeforeArmStopsGroundPrestreamOnly) {
    for (const auto mode : {config::OutputAuthorization::TestOnlySih, config::OutputAuthorization::TestOnlySitl}) {
        RuntimeHarness harness(loadHoverMission(), [mode](auto& cfg) { cfg.output.authorization = mode; });
        ASSERT_TRUE(harness.runtime().initialize().isOk());
        ASSERT_TRUE(harness.runtime().start().isOk());
        for (int i = 0; i < 110; ++i) {
            harness.tick(false);
        }
        const auto before = harness.sink()->prestreamSent();
        ASSERT_GT(before, 0u);
        harness.submitInputs(false, true, true, true);
        harness.poll();
        harness.clock()->advance(milliseconds(20));
        EXPECT_EQ(harness.sink()->prestreamSent(), before);
        EXPECT_EQ(harness.runtime().flightState(), FlightState::Waiting);
        harness.tick(true);
        EXPECT_GT(harness.sink()->flightSent(), 0u);
        harness.submitInputs(true, true, true, false);
        harness.poll();
        EXPECT_EQ(harness.runtime().flightState(), FlightState::FaultLatched);
        EXPECT_EQ(harness.runtime().missionStatus().reason, "offboard_lost");
    }
}

TEST(FlightRuntimeBehaviorTest, Px4SimDescentEndsOnlyOnGroundReadback) {
    for (const auto mode : {config::OutputAuthorization::TestOnlySih, config::OutputAuthorization::TestOnlySitl,
                            config::OutputAuthorization::DryRun}) {
        auto mission = loadHoverMission();
        mission.waypoints.front().positionEnuM = mission.homePositionEnuM;
        mission.waypoints.front().holdTimeS = 0.1;
        RuntimeHarness harness(mission, [mode](auto& cfg) { cfg.output.authorization = mode; });
        ASSERT_TRUE(harness.runtime().initialize().isOk());
        ASSERT_TRUE(harness.runtime().start().isOk());
        for (int i = 0; i < 200; ++i) {
            harness.tick(i >= 110);
        }
        ASSERT_EQ(harness.runtime().flightState(), FlightState::Landing);
        const double expected = config::isTestOnlyAuthorization(mode) ? -0.30 : 0.0;
        EXPECT_NEAR(harness.sink()->lastVerticalSpeed(), expected, 1e-6);
        const auto count = harness.sink()->sent();
        harness.landed = true;
        harness.tick(true);
        EXPECT_EQ(harness.runtime().flightState(), FlightState::WaitDisarm);
        harness.tick(false);
        EXPECT_EQ(harness.runtime().flightState(), FlightState::Complete);
        EXPECT_EQ(harness.sink()->sent(), count);
    }
}

TEST(FlightRuntimeBehaviorTest, PrestreamStartsWithoutNavigationSamples) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 30; ++i) {
        harness.tick(false, /*submitNav=*/false, /*submitTmf=*/true);
    }
    EXPECT_GT(harness.runtime().acceptedCommandCount(), 0u);
    EXPECT_GT(harness.sink()->prestreamSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().outputFaults, 0u);
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Waiting);
    harness.runtime().stop();
    EXPECT_TRUE(harness.sink()->closed());
}

// hover 任务：2 s 预流后解锁/Offboard，控制环生成并被 Gate 放行真实飞行指令。
TEST(FlightRuntimeBehaviorTest, HoverMissionSendsFlightCommandsAfterPrestream) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 170; ++i) {
        const bool armed = harness.clock()->now() >= RuntimeTime::fromSeconds(2.2);
        harness.tick(armed);
    }
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
    EXPECT_EQ(harness.runtime().missionStatus().state, MissionState::Active);
    EXPECT_GT(harness.sink()->prestreamSent(), 0u);
    EXPECT_GT(harness.sink()->flightSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().outputFaults, 0u);
    EXPECT_EQ(harness.runtime().counters().invalidVelocityCommands, 0u);
    EXPECT_NE(harness.runtime().snapshot().guard.status, ForwardGuardStatus::Obstacle);
    harness.runtime().stop();
}

// F-01：目标超出 max_position_error_m 时不得静默忽略：计数、记录并 fail-closed 闭锁。
TEST(FlightRuntimeBehaviorTest, FarTargetFailsClosedWithVelocityCommandLimits) {
    MissionDefinition mission = loadHoverMission();
    ASSERT_FALSE(mission.waypoints.empty());
    mission.name = "far_target_test";
    mission.waypoints[0].positionEnuM = Vec3{2.0, 0.0, 0.8};
    RuntimeHarness harness(mission);
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    bool sawFault = false;
    for (int i = 0; i < 170 && !sawFault; ++i) {
        const bool armed = harness.clock()->now() >= RuntimeTime::fromSeconds(2.2);
        harness.tick(armed);
        sawFault = harness.runtime().flightState() == FlightState::FaultLatched;
    }
    EXPECT_TRUE(sawFault) << "far target must latch fault, state="
                          << toString(harness.runtime().flightState());
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    EXPECT_EQ(harness.runtime().missionStatus().state, MissionState::Failed);
    EXPECT_GT(harness.runtime().counters().invalidVelocityCommands, 0u);
    EXPECT_NE(harness.runtime().lastError().find("velocity_command_limits"), std::string::npos)
        << harness.runtime().lastError();
    bool transitionFound = false;
    for (const auto& transition : harness.runtime().sessionTransitions()) {
        if (transition.state == FlightState::FaultLatched &&
            transition.reason == "velocity_command_limits") {
            transitionFound = true;
        }
    }
    EXPECT_TRUE(transitionFound);
    EXPECT_EQ(harness.sink()->flightSent(), 0u) << "no flight command may be sent for an out-of-gate target";
    EXPECT_GT(harness.sink()->prestreamSent(), 0u);
    harness.runtime().stop();
}

// F-03：同 epoch 内重复 sampleTime 的 TMF 被拒绝；时钟 epoch 跳变后旧 epoch TMF 立即失效。
TEST(FlightRuntimeBehaviorTest, RejectsNonMonotonicTmfAndInvalidatesOldEpochTmf) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 20; ++i) {
        harness.tick(false);
    }
    EXPECT_EQ(harness.runtime().counters().rejectedOutOfOrderTmf, 0u);

    // 相同 sampleTime、递增 sequence：重复帧必须被拒绝，不刷新 Guard。
    const RuntimeTime duplicateSample = harness.lastTmfSample();
    TmfRawFrame duplicate = makeNoTargetTmf(duplicateSample, harness.clock()->epoch(),
                                            harness.nextTmfSequence());
    duplicate.header.sampleTime = duplicateSample;
    harness.submitTmfDirect(duplicate);
    harness.poll();
    EXPECT_EQ(harness.runtime().counters().rejectedOutOfOrderTmf, 1u);

    // 时钟跳变（epoch 1 -> 2）：总线里 epoch=1 的 TMF 不得继续被当作新鲜数据。
    const RuntimeTime jumped = harness.clock()->now() + milliseconds(20);
    harness.clock()->jumpTo(jumped);
    ASSERT_EQ(harness.clock()->epoch(), 2u);
    // F-16：epoch 变化后周期任务在本次 poll 重锚定（不执行、不计 miss），下一次 poll 才运行控制。
    harness.tick(false, /*submitNav=*/true, /*submitTmf=*/false);
    harness.tick(false, /*submitNav=*/true, /*submitTmf=*/false);
    const StateSnapshot snapshot = harness.runtime().snapshot();
    EXPECT_EQ(snapshot.guard.status, ForwardGuardStatus::Stale);
    EXPECT_EQ(snapshot.guard.inputState, TmfInputState::Stale);
    EXPECT_EQ(snapshot.guard.reason, "tmf_stale");

    // 旧 epoch 的迟到 TMF 在入口被拒绝并计数，不得覆盖当前 epoch 状态。
    TmfRawFrame staleEpoch = makeNoTargetTmf(harness.clock()->now(), 1, harness.nextTmfSequence());
    harness.submitTmfDirect(staleEpoch);
    harness.poll();
    EXPECT_EQ(harness.runtime().counters().rejectedEpochInputs, 1u);
    harness.runtime().stop();
}

// F-14：stop() 后再次 start() 必须明确失败，而不是“名义成功但永久失效”。
TEST(FlightRuntimeBehaviorTest, StopThenStartIsRejected) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    harness.tick(false);
    harness.runtime().stop();
    const Status restarted = harness.runtime().start();
    EXPECT_FALSE(restarted.isOk());
    EXPECT_NE(restarted.message().find("already stopped"), std::string::npos) << restarted.message();
}


// F-12：algorithm.timing.telemetry_stall_ms 已接入 FlightSession；超过配置值才判 telemetry_stall。
TEST(FlightRuntimeBehaviorTest, TelemetryStallUsesConfiguredValue) {
    RuntimeHarness harness(loadHoverMission(), [](config::ApplicationConfig& cfg) {
        cfg.algorithm.timing.telemetryStall = milliseconds(500);
        cfg.algorithm.timing.telemetryTimeout = milliseconds(1000);
        cfg.algorithm.timing.navigationTimeout = milliseconds(1000);
        cfg.output.maxTelemetryAge = milliseconds(1000);
        cfg.output.maxNavigationAge = milliseconds(1000);
    });
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 10; ++i) {
        harness.tick(false);
    }
    // 320 ms 断流：超过旧硬编码 150 ms，但小于配置的 500 ms -> 不应 telemetry_stall。
    for (int i = 0; i < 16; ++i) {
        harness.clock()->advance(milliseconds(20));
    }
    harness.tick(false);
    EXPECT_FALSE(harness.runtime().sessionTerminal());
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Waiting);
    for (const auto& transition : harness.runtime().sessionTransitions()) {
        EXPECT_NE(transition.reason, "telemetry_stall");
    }
    // 再断 720 ms（> 500 ms）-> telemetry_stall 闭锁。
    for (int i = 0; i < 36; ++i) {
        harness.clock()->advance(milliseconds(20));
    }
    harness.tick(false);
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    bool sawStall = false;
    for (const auto& transition : harness.runtime().sessionTransitions()) {
        if (transition.reason == "telemetry_stall") {
            sawStall = true;
        }
    }
    EXPECT_TRUE(sawStall) << harness.runtime().lastError();
    harness.runtime().stop();
}

// P1-8：real_hardware 除配置与 sink 门槛外，还需要运行时层可见的 CLI 显式授权。
TEST(FlightRuntimeBehaviorTest, RealHardwareRequiresExplicitCliAuthorization) {
    const std::filesystem::path root = BB_ONBOARD_SOURCE_DIR;
    config::ApplicationConfig cfg =
        config::loadApplicationConfig(root / "config/runtime/onboard.yaml", config::ApplicationMode::Onboard);
    cfg.output.authorization = config::OutputAuthorization::RealHardware;
    cfg.output.hardwareVerified = true;
    cfg.sensor.tofMount.provenance = "measured";
    const std::filesystem::path temp =
        std::filesystem::temp_directory_path() /
        ("bb_real_auth_" + std::to_string(static_cast<long long>(::getpid())));
    std::error_code ec;
    std::filesystem::remove_all(temp, ec);
    std::filesystem::create_directories(temp, ec);
    cfg.logging.directory = (temp / "logs").string();
    cfg.logging.console = false;

    const auto initializeWith = [&](bool allowRealOutput) {
        config::ApplicationConfig local = cfg;
        local.allowRealOutput = allowRealOutput;
        auto clock = std::make_shared<SimulationClock>();
        auto sink = std::make_shared<RealHardwareSink>();
        FlightRuntimeOptions options;
        options.config = local;
        options.mode = config::ApplicationMode::Onboard;
        options.manualMode = true;
        options.clock = clock;
        options.sink = sink;
        options.missionSource = std::make_unique<ConfigMissionSource>(loadHoverMission());
        options.logFileName = "real_auth.jsonl";
        FlightRuntime runtime(std::move(options));
        Status status = runtime.initialize();
        runtime.stop();
        return status;
    };

    const Status denied = initializeWith(false);
    EXPECT_FALSE(denied.isOk());
    EXPECT_NE(denied.message().find("allow-real-output"), std::string::npos) << denied.message();
    const Status permitted = initializeWith(true);
    EXPECT_TRUE(permitted.isOk()) << permitted.message();
    std::filesystem::remove_all(temp, ec);
}


// F-04（仿真/回放数据路径）：PX4 与 VIO 速度不一致时不发送新指令（旧 _velocityReady 语义），
// 恢复一致后继续；不闭锁会话（旧行为为 not ready，不是故障闭锁）。
TEST(FlightRuntimeBehaviorTest, HoldsCommandsOnPx4VioVelocityDisagreement) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2));
    }
    const std::uint64_t acceptedBefore = harness.runtime().acceptedCommandCount();
    EXPECT_GT(harness.sink()->flightSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().velocityFeedbackMismatches, 0u);

    // PX4 报告 1.0 m/s 而 VIO 为 0：误差 > max_feedback_velocity_error_mps(0.3) -> 暂停发新指令。
    // 持续 30 ticks（600 ms > maxStepGapS 0.5 s）以覆盖 R3-01 长时 hold 恢复路径。
    harness.setPx4VelocityNed(Vec3{1.0, 0.0, 0.0});
    for (int i = 0; i < 30; ++i) {
        harness.tick(true);
    }
    EXPECT_EQ(harness.runtime().acceptedCommandCount(), acceptedBefore)
        << "no new commands may be accepted while VIO/PX4 velocities disagree";
    EXPECT_GE(harness.runtime().counters().velocityFeedbackMismatches, 30u);
    EXPECT_NE(harness.runtime().lastError().find("velocity_disagreement"), std::string::npos)
        << harness.runtime().lastError();
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing) << "readiness gate must not latch a fault";
    EXPECT_FALSE(harness.runtime().sessionTerminal());

    // 恢复一致 -> 新指令恢复。
    harness.setPx4VelocityNed(Vec3::Zero());
    for (int i = 0; i < 10; ++i) {
        harness.tick(true);
    }
    EXPECT_GT(harness.runtime().acceptedCommandCount(), acceptedBefore);
    harness.runtime().stop();
}


// F-04 真实 ROS 路径：real_hardware 下缺失 PX4 速度估计（MAVROS velocity_local 未到）时
// 按旧 _velocityReady 未就绪语义暂停新指令（不闭锁会话），估计有效后恢复。
TEST(FlightRuntimeBehaviorTest, RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable) {
    RuntimeHarness harness(loadHoverMission(), [](config::ApplicationConfig& cfg) {
        cfg.output.authorization = config::OutputAuthorization::RealHardware;
        cfg.output.hardwareVerified = true;
        cfg.sensor.tofMount.provenance = "measured";
        cfg.allowRealOutput = true;
    });
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    harness.setPx4VelocityEstimateValid(false);
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2));
    }
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing)
        << "missing velocity estimate must hold, not latch";
    EXPECT_EQ(harness.sink()->flightSent(), 0u) << "no flight command without a valid PX4 velocity estimate";
    EXPECT_GT(harness.runtime().counters().velocityFeedbackUnavailable, 0u);
    EXPECT_NE(harness.runtime().lastError().find("px4_velocity_estimate_unavailable"), std::string::npos)
        << harness.runtime().lastError();
    EXPECT_FALSE(harness.runtime().sessionTerminal());

    // MAVROS velocity_local 到达（零速度、与 VIO 一致）后恢复发送。
    harness.setPx4VelocityEstimateValid(true);
    for (int i = 0; i < 12; ++i) {
        harness.tick(true);
    }
    EXPECT_GT(harness.sink()->flightSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().velocityFeedbackMismatches, 0u);
    harness.runtime().stop();
}

// G-04：控制断档（输入仍按 20 ms 到达，但控制任务连续 2 个周期 60 ms 未执行，>
// 测试收紧后的 maxStepGapS 30 ms）不得静默继续：velocity_output_gap_or_reset →
// 计数 invalidVelocityCommands + fail-closed 闭锁。
TEST(FlightRuntimeBehaviorTest, OutputGapFailsClosedAndStopsCommands) {
    // 将 max_step_gap_s 收紧到 30 ms（> 正常 20 ms 控制周期、< 2 个周期 60 ms），
    // 使 2 个周期（60 ms）的控制断档优先到达速度控制器的 velocity_output_gap_or_reset 路径；
    // 60 ms 仍小于 telemetry_stall(150 ms) / 参考断流(400 ms)，不会先触发其它门。
    RuntimeHarness harness(loadHoverMission(), [](config::ApplicationConfig& cfg) {
        cfg.algorithm.velocity.maxStepGapS = 0.03;
    });
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2));
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    const std::uint64_t acceptedBefore = harness.runtime().acceptedCommandCount();
    const std::uint64_t flightBefore = harness.sink()->flightSent();
    ASSERT_GT(flightBefore, 0u);

    // 输入（遥测/导航/TMF）仍每 20 ms 到达，但只入队不 poll：控制任务连续 2 个周期未运行。
    for (int i = 0; i < 2; ++i) {
        harness.clock()->advance(milliseconds(20));
        harness.submitInputs(true);
    }
    harness.poll();  // 控制恢复时距上次 compute 约 60 ms（> max_step_gap_s 30 ms）

    EXPECT_EQ(harness.runtime().flightState(), FlightState::FaultLatched);
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    EXPECT_GE(harness.runtime().counters().invalidVelocityCommands, 1u);
    EXPECT_NE(harness.runtime().lastError().find("velocity_output_gap_or_reset"), std::string::npos)
        << harness.runtime().lastError();
    bool transitionFound = false;
    for (const auto& transition : harness.runtime().sessionTransitions()) {
        if (transition.state == FlightState::FaultLatched && transition.reason == "velocity_output_gap_or_reset") {
            transitionFound = true;
        }
    }
    EXPECT_TRUE(transitionFound);
    EXPECT_EQ(harness.runtime().acceptedCommandCount(), acceptedBefore)
        << "no new command may be accepted after the gap fault";
    // 故障后继续 tick 也不会恢复发送（gate 已取消）。
    harness.tick(true);
    EXPECT_EQ(harness.runtime().acceptedCommandCount(), acceptedBefore);
    EXPECT_EQ(harness.sink()->flightSent(), flightBefore);
    harness.runtime().stop();
}

// G-04 默认时序对照：默认 max_step_gap_s=0.5 s、telemetry_stall=150 ms 下，600 ms 控制断档
// 会在 compute 之前先被 FlightSession 的 telemetry_stall 闭锁（同样 fail-closed、无新指令）；
// 即默认配置下 velocity_output_gap_or_reset 0.5 s 分支是防御性纵深，由更早的安全门兜底。
TEST(FlightRuntimeBehaviorTest, LongControlGapFailsViaTelemetryStallByDefault) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2));
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    const std::uint64_t acceptedBefore = harness.runtime().acceptedCommandCount();
    const std::uint64_t flightBefore = harness.sink()->flightSent();
    ASSERT_GT(flightBefore, 0u);

    // 30 × 20 ms 输入入队但不 poll（600 ms 控制断档）；默认 telemetry_stall=150 ms 先触发。
    for (int i = 0; i < 30; ++i) {
        harness.clock()->advance(milliseconds(20));
        harness.submitInputs(true);
    }
    harness.poll();
    EXPECT_EQ(harness.runtime().flightState(), FlightState::FaultLatched);
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    bool telemetryStallFound = false;
    for (const auto& transition : harness.runtime().sessionTransitions()) {
        if (transition.state == FlightState::FaultLatched && transition.reason == "telemetry_stall") {
            telemetryStallFound = true;
        }
    }
    EXPECT_TRUE(telemetryStallFound) << "default timing must fail via FlightSession telemetry_stall";
    EXPECT_EQ(harness.runtime().counters().invalidVelocityCommands, 0u)
        << "default timing must fail closed before velocity compute";
    EXPECT_EQ(harness.runtime().acceptedCommandCount(), acceptedBefore);
    EXPECT_EQ(harness.sink()->flightSent(), flightBefore);
    harness.runtime().stop();
}

// R5-01：real_hardware 持续缺失速度估计超过 velocity_feedback_timeout_ms 时 fail-closed 闭锁；
// 短暂缺失（< 超时）仍保持不闭锁，恢复后继续。
TEST(FlightRuntimeBehaviorTest, RealHardwareVelocityEstimateUnavailableTimesOut) {
    RuntimeHarness harness(loadHoverMission(), [](config::ApplicationConfig& cfg) {
        cfg.output.authorization = config::OutputAuthorization::RealHardware;
        cfg.output.hardwareVerified = true;
        cfg.sensor.tofMount.provenance = "measured";
        cfg.allowRealOutput = true;
        cfg.algorithm.timing.velocityFeedbackTimeout = milliseconds(300);
    });
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    harness.setPx4VelocityEstimateValid(false);
    for (int i = 0; i < 110; ++i) {
        harness.tick(false);
    }
    // 进入 Executing 后 10 ticks（约 180 ms）缺失 < 300 ms：保持、不闭锁、不发 Flight。
    for (int i = 0; i < 10; ++i) {
        harness.tick(true);
    }
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
    EXPECT_FALSE(harness.runtime().sessionTerminal());
    EXPECT_EQ(harness.sink()->flightSent(), 0u);
    EXPECT_GT(harness.runtime().counters().velocityFeedbackUnavailable, 0u);

    // 恢复有效估计 -> 发送并清理未就绪计时。
    harness.setPx4VelocityEstimateValid(true);
    for (int i = 0; i < 15; ++i) {
        harness.tick(true);
    }
    EXPECT_GT(harness.sink()->flightSent(), 0u);
    EXPECT_EQ(harness.runtime().counters().velocityFeedbackUnavailable, 10u);

    // 再次缺失：恢复后计时必须已重置——先 8 ticks（160 ms < 300 ms）不闭锁，再继续到超时闭锁。
    harness.setPx4VelocityEstimateValid(false);
    for (int i = 0; i < 8; ++i) {
        harness.tick(true);
    }
    EXPECT_FALSE(harness.runtime().sessionTerminal())
        << "unavailable timer must reset after a valid estimate (160 ms < 300 ms)";
    EXPECT_EQ(harness.runtime().flightState(), FlightState::Executing);
    EXPECT_EQ(harness.runtime().counters().velocityFeedbackUnavailable, 18u);
    bool latched = false;
    for (int i = 0; i < 25 && !latched; ++i) {
        harness.tick(true);
        latched = harness.runtime().flightState() == FlightState::FaultLatched;
    }
    EXPECT_TRUE(latched) << "continuous unavailable beyond velocity_feedback_timeout_ms must fail closed";
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    EXPECT_NE(harness.runtime().lastError().find("px4_velocity_estimate_unavailable_timeout"), std::string::npos)
        << harness.runtime().lastError();
    EXPECT_EQ(harness.runtime().missionStatus().state, MissionState::Failed);
    EXPECT_GT(harness.runtime().counters().velocityFeedbackUnavailable, 18u);
    harness.runtime().stop();
}

// R3-02：estimateValid=true 但 PX4 速度向量非有限时必须 fail-closed，不得静默跳过一致性门。
TEST(FlightRuntimeBehaviorTest, NonFinitePx4VelocityFailsClosed) {
    RuntimeHarness harness(loadHoverMission());
    ASSERT_TRUE(harness.runtime().initialize().isOk());
    ASSERT_TRUE(harness.runtime().start().isOk());
    for (int i = 0; i < 150; ++i) {
        harness.tick(harness.clock()->now() >= RuntimeTime::fromSeconds(2.2));
    }
    ASSERT_EQ(harness.runtime().flightState(), FlightState::Executing);
    const std::uint64_t acceptedBefore = harness.runtime().acceptedCommandCount();
    harness.setPx4VelocityNed(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
    for (int i = 0; i < 5; ++i) {
        harness.tick(true);
    }
    EXPECT_TRUE(harness.runtime().sessionTerminal());
    EXPECT_EQ(harness.runtime().flightState(), FlightState::FaultLatched);
    EXPECT_NE(harness.runtime().lastError().find("px4_velocity_nonfinite"), std::string::npos)
        << harness.runtime().lastError();
    EXPECT_EQ(harness.runtime().acceptedCommandCount(), acceptedBefore);
    harness.runtime().stop();
}

}  // namespace
