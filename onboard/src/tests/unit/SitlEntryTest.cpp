#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <unistd.h>

#include "application/CommandLine.hpp"
#include "application/OnboardDriver.hpp"
#include "config/ConfigLoader.hpp"
#include "flight/FlightSession.hpp"
#include "flight/OutputGate.hpp"
#include "hal/sitl/SihGuard.hpp"
#include "hal/sitl/SitlEnvironment.hpp"
#include "hal/sitl/TestOnlyMavrosSink.hpp"
#include "tests/support/FakeCommandSink.hpp"

using namespace boomBirds;

namespace {

using boomBirds::FlightSession;
using boomBirds::OutputDecision;
using boomBirds::OutputDecisionKind;
using boomBirds::OutputGate;
using boomBirds::SinkCapabilities;
using boomBirds::SinkKind;
using boomBirds::VelocityCommand;
using boomBirds::app::CommonOptions;
using boomBirds::app::OnboardEntryContext;
using boomBirds::config::ApplicationMode;
using boomBirds::config::ConfigError;
using boomBirds::config::OutputAuthorization;
using boomBirds::config::OutputGateConfig;
using boomBirds::test::FakeCommandSink;
namespace sitl = boomBirds::sitl;

using Path = std::filesystem::path;

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::string readTextFile(const Path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
}

void writeTextFile(const Path& path, const std::string& content) {
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << content;
}

bool replaceOnce(std::string& text, const std::string& from, const std::string& to) {
    const auto position = text.find(from);
    if (position == std::string::npos) {
        return false;
    }
    text.replace(position, from.size(), to);
    return true;
}

const std::string& defaultOnboardYaml() {
    static const std::string text = readTextFile(onboardRoot() / "config/runtime/onboard.yaml");
    return text;
}

std::string measuredCalibrationYaml() {
    return "schema: 1\n"
           "tof_mount:\n"
           "  offset_body_flu_m: [0.05608412694438869, 0.00082871272153067, 0.01911856477543360]\n"
           "  version: measured-test-v1\n"
           "  provenance: measured\n";
}

class EntryTempDir {
public:
    EntryTempDir() {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("bb_sitl_entry_test_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(counter++));
        std::error_code error;
        std::filesystem::remove_all(path_, error);
        std::filesystem::create_directories(path_, error);
    }
    ~EntryTempDir() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    EntryTempDir(const EntryTempDir&) = delete;
    EntryTempDir& operator=(const EntryTempDir&) = delete;
    [[nodiscard]] const Path& path() const { return path_; }

private:
    Path path_;
};

/// 假 /proc：含 SIH 进程（pid 123，exe 以 /PX4/build/px4_sitl_default/bin/px4 结尾，SIH 三项环境）
/// 和/或 SITL 进程（pid 456，gz_x500）。不接触真实 /proc 或设备。
class FakeProcRoot {
public:
    explicit FakeProcRoot(bool withSih = true, bool withSitl = false) {
        static int counter = 0;
        root_ = std::filesystem::temp_directory_path() /
                ("bb_sitl_entry_proc_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(counter++));
        std::error_code error;
        std::filesystem::remove_all(root_, error);
        procRoot_ = root_ / "proc";
        std::filesystem::create_directories(procRoot_, error);
        if (withSih) {
            const Path executable = root_ / "PX4/build/px4_sitl_default/bin/px4";
            std::filesystem::create_directories(executable.parent_path());
            std::ofstream(executable) << "fake-px4";
            addProcess(123, executable,
                       {"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=sihsim", "PX4_SYS_AUTOSTART=10040"});
        }
        if (withSitl) {
            const Path executable = root_ / "PX4-gz/build/px4_sitl_default/bin/px4";
            std::filesystem::create_directories(executable.parent_path());
            std::ofstream(executable) << "fake-px4";
            addProcess(456, executable, {"PX4_SIM_MODEL=gz_x500", "PX4_SIMULATOR=gz", "PX4_SYS_AUTOSTART=4001"});
        }
    }
    ~FakeProcRoot() {
        std::error_code error;
        std::filesystem::remove_all(root_, error);
    }
    FakeProcRoot(const FakeProcRoot&) = delete;
    FakeProcRoot& operator=(const FakeProcRoot&) = delete;

    void addProcess(int pid, const Path& executable, std::initializer_list<std::string> environment) {
        std::error_code error;
        const Path process = procRoot_ / std::to_string(pid);
        std::filesystem::create_directories(process, error);
        std::filesystem::create_symlink(executable, process / "exe", error);
        writeEnviron(pid, environment);
    }

    void writeEnviron(int pid, std::initializer_list<std::string> entries) {
        std::ofstream environ(procRoot_ / std::to_string(pid) / "environ", std::ios::binary | std::ios::trunc);
        for (const std::string& entry : entries) {
            environ.write(entry.data(), static_cast<std::streamsize>(entry.size()));
            environ.put('\0');
        }
    }

    void removeProcess(int pid) {
        std::error_code error;
        std::filesystem::remove_all(procRoot_ / std::to_string(pid), error);
    }

    [[nodiscard]] const Path& procRoot() const { return procRoot_; }

private:
    Path root_;
    Path procRoot_;
};

std::vector<std::string> baseArguments(const Path& config) {
    return {"--mode", "onboard", "--config", config.string()};
}

CommonOptions parseValid(const std::vector<std::string>& arguments) {
    const auto parsed = boomBirds::app::parseCoreCommandLine(arguments);
    EXPECT_TRUE(parsed.ok) << parsed.error;
    return parsed.options;
}

struct PreflightOutcome {
    int code{0};
    std::string stderrText;
    OnboardEntryContext context;
};

PreflightOutcome runPrepare(const CommonOptions& options, const Path& procRoot) {
    PreflightOutcome outcome;
    testing::internal::CaptureStderr();
    outcome.code = boomBirds::app::prepareOnboardEntry(options, procRoot, outcome.context);
    outcome.stderrText = testing::internal::GetCapturedStderr();
    return outcome;
}

PreflightOutcome runPreflight(const CommonOptions& options, const Path& procRoot) {
    PreflightOutcome outcome;
    testing::internal::CaptureStderr();
    outcome.code = boomBirds::app::preflightOnboardEntry(options, procRoot);
    outcome.stderrText = testing::internal::GetCapturedStderr();
    return outcome;
}

// ================================================================ TestOnlyMavrosSink

SinkCapabilities mavrosRealCaps() {
    return SinkCapabilities{SinkKind::Mavros, true, true, true};
}

TEST(TestOnlyMavrosSinkTest, WrapsRealMavrosDelegateAndNeverClaimsRealHardware) {
    auto delegate = std::make_unique<FakeCommandSink>("bridge-mavros", mavrosRealCaps());
    FakeCommandSink* raw = delegate.get();
    auto sink = std::make_shared<sitl::TestOnlyMavrosSink>(std::move(delegate));

    EXPECT_EQ(sink->name(), "mavros_test_only");
    const SinkCapabilities caps = sink->capabilities();
    EXPECT_EQ(caps.kind, SinkKind::TestOnlyMavros);
    EXPECT_FALSE(caps.isRealHardware);
    EXPECT_TRUE(caps.supportsYaw);
    EXPECT_TRUE(caps.supportsPrestream);
    EXPECT_EQ(sink->delegate().name(), "bridge-mavros");

    VelocityCommand command;
    command.header.valid = true;
    command.header.sampleTime = at(1.0);
    command.purpose = boomBirds::CommandPurpose::Prestream;
    EXPECT_TRUE(sink->send(command).isOk());
    EXPECT_EQ(raw->sendCalls(), 1U);

    sink->close();
    sink->close();  // 幂等：只关闭 delegate 一次
    EXPECT_EQ(raw->closeCalls(), 1U);
    const boomBirds::Status afterClose = sink->send(command);
    EXPECT_FALSE(afterClose.isOk());
    EXPECT_NE(afterClose.message().find("closed"), std::string::npos);
    EXPECT_EQ(raw->sendCalls(), 1U);  // close 后不再委托
}

TEST(TestOnlyMavrosSinkTest, RejectsNonMavrosOrNonRealDelegates) {
    EXPECT_THROW(sitl::TestOnlyMavrosSink(std::unique_ptr<boomBirds::ICommandSink>()), std::invalid_argument);
    EXPECT_THROW(sitl::TestOnlyMavrosSink(std::make_unique<FakeCommandSink>(
                     "recording", SinkCapabilities{SinkKind::Recording, true, false, true})),
                 std::invalid_argument);
    EXPECT_THROW(sitl::TestOnlyMavrosSink(std::make_unique<FakeCommandSink>(
                     "sim", SinkCapabilities{SinkKind::Simulation, true, false, true})),
                 std::invalid_argument);
    EXPECT_THROW(sitl::TestOnlyMavrosSink(std::make_unique<FakeCommandSink>(
                     "mavros-not-real", SinkCapabilities{SinkKind::Mavros, true, false, true})),
                 std::invalid_argument);
    EXPECT_NO_THROW(sitl::TestOnlyMavrosSink(
        std::make_unique<FakeCommandSink>("mavros-real", mavrosRealCaps())));
}

// ================================================================ OutputGate authorization

OutputGateConfig gateConfig(OutputAuthorization authorization, bool hardwareVerified = false) {
    OutputGateConfig config;
    config.authorization = authorization;
    config.hardwareVerified = hardwareVerified;
    config.maxCommandAge = milliseconds(60);
    config.futureTolerance = milliseconds(30);
    config.maxTelemetryAge = milliseconds(150);
    config.maxNavigationAge = milliseconds(150);
    config.minPrestream = seconds(2.0);
    config.requirePrestream = true;
    config.requireOffboardReadback = true;
    config.expectedProducerId = 1;
    return config;
}

VelocityCommand makePrestream(double stamp, std::uint64_t sequence, std::uint64_t sessionId) {
    VelocityCommand command;
    command.header.valid = true;
    command.header.sampleTime = at(stamp);
    command.header.sequence = sequence;
    command.header.sessionId = sessionId;
    command.producerId = 1;
    command.yawRequired = true;
    command.purpose = boomBirds::CommandPurpose::Prestream;
    command.validUntil = at(stamp + 0.1);
    return command;
}

VelocityCommand makeFlight(double stamp, std::uint64_t sequence, std::uint64_t sessionId) {
    VelocityCommand command = makePrestream(stamp, sequence, sessionId);
    command.purpose = boomBirds::CommandPurpose::Flight;
    command.velocityEnuMps = Vec3{0.1, 0.0, 0.0};
    return command;
}

boomBirds::VehicleTelemetry makeTelemetry(double stamp, bool armed = false, bool offboard = false,
                                          bool landedKnown = true, bool landed = true) {
    boomBirds::VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = at(stamp);
    telemetry.linkConnected = true;
    telemetry.armed = armed;
    telemetry.offboard = offboard;
    telemetry.landedKnown = landedKnown;
    telemetry.landed = landed;
    return telemetry;
}

boomBirds::NavigationState makeNavigation(double stamp) {
    boomBirds::NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = at(stamp);
    return navigation;
}

struct AuthFixture {
    std::shared_ptr<boomBirds::ICommandSink> sink;
    FakeCommandSink* raw{nullptr};
    std::unique_ptr<OutputGate> gate;
    FlightSession session{42};

    AuthFixture(const OutputGateConfig& config, SinkKind kind, bool isRealHardware) {
        if (kind == SinkKind::TestOnlyMavros) {
            auto delegate = std::make_unique<FakeCommandSink>("bridge-mavros", mavrosRealCaps());
            raw = delegate.get();
            sink = std::make_shared<sitl::TestOnlyMavrosSink>(std::move(delegate));
        } else {
            auto fake = std::make_shared<FakeCommandSink>("fake-command-sink",
                                                          SinkCapabilities{kind, true, isRealHardware, true});
            raw = fake.get();
            sink = fake;
        }
        gate = std::make_unique<OutputGate>(config, sink);
    }
};

TEST(TestOnlyOutputGateTest, AuthorizationMatrixSeparatesRealHardwareFromTestOnly) {
    struct Case {
        OutputAuthorization authorization;
        bool hardwareVerified;
        SinkKind kind;
        bool isRealHardware;
        bool expectSent;
    };
    const std::vector<Case> cases = {
        // test-only 授权只接受 TestOnlyMavros sink（isRealHardware=false）。
        {OutputAuthorization::TestOnlySitl, false, SinkKind::TestOnlyMavros, false, true},
        {OutputAuthorization::TestOnlySih, false, SinkKind::TestOnlyMavros, false, true},
        // test-only 与 hardware_verified=true 组合必须拒绝。
        {OutputAuthorization::TestOnlySitl, true, SinkKind::TestOnlyMavros, false, false},
        {OutputAuthorization::TestOnlySih, true, SinkKind::TestOnlyMavros, false, false},
        // 真实硬件授权不得接受 test-only 包装；test-only 也不得接受真实 MAVROS sink/其它 sink。
        {OutputAuthorization::RealHardware, true, SinkKind::TestOnlyMavros, false, false},
        {OutputAuthorization::TestOnlySitl, false, SinkKind::Mavros, true, false},
        {OutputAuthorization::TestOnlySih, false, SinkKind::Mavros, true, false},
        {OutputAuthorization::TestOnlySitl, false, SinkKind::Recording, false, false},
        {OutputAuthorization::TestOnlySitl, false, SinkKind::Simulation, false, false},
        {OutputAuthorization::DryRun, false, SinkKind::TestOnlyMavros, false, false},
        {OutputAuthorization::SimulationOnly, false, SinkKind::TestOnlyMavros, false, false},
        // 既有 real_hardware 路径回归：Mavros + isRealHardware + hardwareVerified=true 仍可发送。
        {OutputAuthorization::RealHardware, true, SinkKind::Mavros, true, true},
    };
    for (const Case& item : cases) {
        AuthFixture fixture(gateConfig(item.authorization, item.hardwareVerified), item.kind, item.isRealHardware);
        ASSERT_EQ(fixture.gate->accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        const OutputDecision decision = fixture.gate->transmit(
            makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0));
        if (item.expectSent) {
            EXPECT_EQ(decision.kind, OutputDecisionKind::Sent)
                << "auth=" << static_cast<int>(item.authorization) << " kind=" << static_cast<int>(item.kind);
            EXPECT_EQ(fixture.raw->sendCalls(), 1U);
            EXPECT_EQ(fixture.gate->sentCount(), 1U);
        } else {
            EXPECT_EQ(decision.kind, OutputDecisionKind::Rejected)
                << "auth=" << static_cast<int>(item.authorization) << " kind=" << static_cast<int>(item.kind);
            EXPECT_EQ(decision.reason, "output_unauthorized");
            EXPECT_TRUE(decision.latched);
            EXPECT_EQ(fixture.raw->sendCalls(), 0U);
            EXPECT_EQ(fixture.gate->sentCount(), 0U);
            EXPECT_EQ(fixture.gate->stopReason(), "output_unauthorized");
        }
        EXPECT_EQ(fixture.raw->closeCalls(), 0U);
    }
}

TEST(TestOnlyOutputGateTest, KeepsPrestreamReadbackCancelAndSafetyGates) {
    // 正常 test-only 预流 + 飞行：两段均经包装 sink 发往底层 MAVROS sink。
    {
        AuthFixture fixture(gateConfig(OutputAuthorization::TestOnlySitl), SinkKind::TestOnlyMavros, false);
        ASSERT_EQ(fixture.gate->accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        ASSERT_EQ(fixture.gate->transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Sent);
        fixture.session.observeControl(true, true, false, false);
        ASSERT_TRUE(fixture.session.active());
        ASSERT_EQ(fixture.gate->accept(makeFlight(3.1, 2, 42), fixture.session, at(3.1)).kind,
                  OutputDecisionKind::Accepted);
        const OutputDecision flight = fixture.gate->transmit(
            makeTelemetry(3.1, true, true, false, false), makeNavigation(3.1), fixture.session, at(3.1));
        EXPECT_EQ(flight.kind, OutputDecisionKind::Sent);
        EXPECT_EQ(fixture.raw->sendCalls(), 2U);
    }
    // 未完成预流直接发 Flight：仍以 prestream_missing 闭锁。
    {
        AuthFixture fixture(gateConfig(OutputAuthorization::TestOnlySih), SinkKind::TestOnlyMavros, false);
        fixture.session.observeControl(true, true, false, false);
        ASSERT_EQ(fixture.gate->accept(makeFlight(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate->transmit(
            makeTelemetry(1.0, true, true, false, false), makeNavigation(1.0), fixture.session, at(1.0));
        EXPECT_EQ(rejected.kind, OutputDecisionKind::Rejected);
        EXPECT_EQ(rejected.reason, "prestream_missing");
        EXPECT_EQ(fixture.raw->sendCalls(), 0U);
    }
    // 预流不足 2 s：仍以 prestream_incomplete 闭锁。
    {
        AuthFixture fixture(gateConfig(OutputAuthorization::TestOnlySitl), SinkKind::TestOnlyMavros, false);
        ASSERT_EQ(fixture.gate->accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        ASSERT_EQ(fixture.gate->transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Sent);
        fixture.session.observeControl(true, true, false, false);
        ASSERT_EQ(fixture.gate->accept(makeFlight(2.05, 2, 42), fixture.session, at(2.05)).kind,
                  OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate->transmit(
            makeTelemetry(2.05, true, true, false, false), makeNavigation(2.05), fixture.session, at(2.05));
        EXPECT_EQ(rejected.kind, OutputDecisionKind::Rejected);
        EXPECT_EQ(rejected.reason, "prestream_incomplete");
        EXPECT_EQ(fixture.raw->sendCalls(), 1U);
    }
    // 预流完成后 OFFBOARD 回读丢失：仍以 offboard_lost 闭锁。
    {
        AuthFixture fixture(gateConfig(OutputAuthorization::TestOnlySih), SinkKind::TestOnlyMavros, false);
        ASSERT_EQ(fixture.gate->accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        ASSERT_EQ(fixture.gate->transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Sent);
        fixture.session.observeControl(true, true, false, false);
        ASSERT_EQ(fixture.gate->accept(makeFlight(3.1, 2, 42), fixture.session, at(3.1)).kind,
                  OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate->transmit(
            makeTelemetry(3.1, true, false, false, false), makeNavigation(3.1), fixture.session, at(3.1));
        EXPECT_EQ(rejected.kind, OutputDecisionKind::Rejected);
        EXPECT_EQ(rejected.reason, "offboard_lost");
        EXPECT_EQ(fixture.raw->sendCalls(), 1U);
    }
    // 取消屏障仍然生效：cancel 后不再发送，也不关闭共享 sink。
    {
        AuthFixture fixture(gateConfig(OutputAuthorization::TestOnlySitl), SinkKind::TestOnlyMavros, false);
        ASSERT_EQ(fixture.gate->accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Accepted);
        ASSERT_EQ(fixture.gate->transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0)).kind,
                  OutputDecisionKind::Sent);
        fixture.gate->cancel("manual_abort");
        const OutputDecision afterCancel = fixture.gate->transmit(
            makeTelemetry(3.1), makeNavigation(3.1), fixture.session, at(3.1));
        EXPECT_EQ(afterCancel.kind, OutputDecisionKind::Rejected);
        EXPECT_EQ(afterCancel.reason, "manual_abort");
        EXPECT_EQ(fixture.raw->sendCalls(), 1U);
        EXPECT_EQ(fixture.raw->closeCalls(), 0U);
    }
}

// ================================================================ ConfigLoader test-only gates

std::string configErrorOf(const std::function<void()>& action) {
    try {
        action();
    } catch (const ConfigError& error) {
        return error.what();
    } catch (const std::exception& error) {
        ADD_FAILURE() << "expected ConfigError, got: " << error.what();
        return {};
    }
    ADD_FAILURE() << "expected ConfigError, but nothing was thrown";
    return {};
}

TEST(TestOnlyConfigValidationTest, AppliesSameSafetyGatesAsRealHardware) {
    const Path configPath = onboardRoot() / "config/runtime/onboard.yaml";
    boomBirds::config::ApplicationConfig config =
        boomBirds::config::loadApplicationConfig(configPath, ApplicationMode::Onboard);
    EXPECT_EQ(config.output.authorization, OutputAuthorization::DryRun);
    EXPECT_FALSE(config.output.hardwareVerified);
    EXPECT_EQ(config.sensor.tofMount.provenance, "cad_derived_unverified");

    // 未经显式 test-only 授权提升时拒绝；默认 onboard.yaml 自身不获得 test-only 能力。
    const std::string notTestOnly = configErrorOf([&] { boomBirds::config::validateTestOnlyMavrosConfig(config); });
    EXPECT_NE(notTestOnly.find("test_only_sitl or test_only_sih"), std::string::npos);

    config.output.authorization = OutputAuthorization::TestOnlySitl;
    EXPECT_NO_THROW(boomBirds::config::validateTestOnlyMavrosConfig(config));
    config.output.authorization = OutputAuthorization::TestOnlySih;
    EXPECT_NO_THROW(boomBirds::config::validateTestOnlyMavrosConfig(config));

    auto expectRejected = [&](const char* label, const std::function<void(boomBirds::config::ApplicationConfig&)>& mutate,
                              const std::string& expectedKey, const std::string& expectedLabel) {
        boomBirds::config::ApplicationConfig copy = config;
        copy.output.authorization = OutputAuthorization::TestOnlySitl;
        mutate(copy);
        const std::string error = configErrorOf([&] { boomBirds::config::validateTestOnlyMavrosConfig(copy); });
        EXPECT_NE(error.find(expectedKey), std::string::npos) << label << ": " << error;
        if (!expectedLabel.empty()) {
            EXPECT_NE(error.find(expectedLabel), std::string::npos) << label << ": " << error;
        }
    };

    expectRejected("hardware_verified",
                   [](auto& c) { c.output.hardwareVerified = true; }, "output.hardware_verified", "test_only_sitl");
    expectRejected("allow_real_output",
                   [](auto& c) { c.allowRealOutput = true; }, "allow_real_output", "test_only_sitl");
    expectRejected("measured",
                   [](auto& c) { c.sensor.tofMount.provenance = "measured"; }, "tof_mount.provenance",
                   "test_only_sitl");
    expectRejected("prestream flag",
                   [](auto& c) { c.output.requirePrestream = false; }, "output.require_prestream",
                   "test_only_sitl");
    expectRejected("readback flag",
                   [](auto& c) { c.output.requireOffboardReadback = false; }, "output.require_offboard_readback",
                   "test_only_sitl");
    expectRejected("min prestream",
                   [](auto& c) { c.output.minPrestream = milliseconds(1999); }, "output.min_prestream_ms",
                   "test_only_sitl");
    expectRejected("guard enabled",
                   [](auto& c) { c.algorithm.guard.enabled = false; }, "algorithm.guard.enabled", "test_only_sitl");
    expectRejected("guard ratio",
                   [](auto& c) { c.algorithm.guard.minimumValidZoneRatio = 0.2; },
                   "algorithm.guard.minimum_valid_zone_ratio", "test_only_sitl");
    expectRejected("telemetry timeout",
                   [](auto& c) { c.algorithm.timing.telemetryTimeout = milliseconds(1001); },
                   "algorithm.timing.telemetry_timeout_ms", "test_only_sitl");
    expectRejected("max command age",
                   [](auto& c) { c.output.maxCommandAge = milliseconds(1001); }, "output.max_command_age_ms",
                   "test_only_sitl");
    expectRejected("max velocity",
                   [](auto& c) { c.algorithm.velocity.maxVelocityMps = 5.1; }, "algorithm.velocity.max_velocity_mps",
                   "test_only_sitl");
    expectRejected("max tilt",
                   [](auto& c) { c.algorithm.velocity.maxTiltRad = 1.0; }, "algorithm.velocity.max_tilt_rad",
                   "test_only_sitl");
    // 错误信息中的授权标签必须与实际 test-only 环境一致。
    {
        boomBirds::config::ApplicationConfig copy = config;
        copy.output.authorization = OutputAuthorization::TestOnlySih;
        copy.output.requirePrestream = false;
        const std::string error = configErrorOf([&] { boomBirds::config::validateTestOnlyMavrosConfig(copy); });
        EXPECT_NE(error.find("test_only_sih"), std::string::npos) << error;
    }
    // Replay/非 onboard 模式一律拒绝。
    {
        boomBirds::config::ApplicationConfig copy = config;
        copy.output.authorization = OutputAuthorization::TestOnlySitl;
        copy.mode = ApplicationMode::Replay;
        const std::string error = configErrorOf([&] { boomBirds::config::validateTestOnlyMavrosConfig(copy); });
        EXPECT_NE(error.find("only allowed in onboard mode"), std::string::npos) << error;
    }
}

// ================================================================ CLI environment options

TEST(SitlEntryCliTest, AcceptsExplicitSitlAndSihSelectionOnly) {
    const CommonOptions sitl = parseValid({"--mode", "onboard", "--config", "/tmp/onboard.yaml",
                                           "--environment", "sitl"});
    ASSERT_TRUE(sitl.environment.has_value());
    EXPECT_EQ(*sitl.environment, sitl::Environment::Sitl);
    EXPECT_FALSE(sitl.sihPid.has_value());
    EXPECT_FALSE(sitl.sihPidFile.has_value());
    EXPECT_FALSE(sitl.allowRealOutput);

    const CommonOptions sih = parseValid({"--mode", "onboard", "--config", "/tmp/onboard.yaml",
                                          "--environment", "sih", "--sih-pid", "123"});
    ASSERT_TRUE(sih.environment.has_value());
    EXPECT_EQ(*sih.environment, sitl::Environment::Sih);
    ASSERT_TRUE(sih.sihPid.has_value());
    EXPECT_EQ(*sih.sihPid, 123);

    const CommonOptions sihFile = parseValid({"--mode", "onboard", "--config", "/tmp/onboard.yaml",
                                              "--environment", "sih", "--sih-pid-file", "/tmp/bb_sih.pid"});
    ASSERT_TRUE(sihFile.sihPidFile.has_value());
    EXPECT_EQ(*sihFile.sihPidFile, "/tmp/bb_sih.pid");

    const std::string help = boomBirds::app::coreUsageText();
    EXPECT_NE(help.find("--environment <sitl|sih>"), std::string::npos);
    EXPECT_NE(help.find("--sih-pid <pid>"), std::string::npos);
    EXPECT_NE(help.find("--sih-pid-file <path>"), std::string::npos);
}

TEST(SitlEntryCliTest, RejectsInvalidOrConflictingEnvironmentOptions) {
    auto expectRejected = [](const std::vector<std::string>& arguments, const std::string& needle) {
        const auto parsed = boomBirds::app::parseCoreCommandLine(arguments);
        EXPECT_FALSE(parsed.ok);
        EXPECT_NE(parsed.error.find(needle), std::string::npos) << parsed.error;
    };
    const std::vector<std::string> base = {"--mode", "onboard", "--config", "/tmp/onboard.yaml"};
    auto with = [&base](std::initializer_list<std::string> extra) {
        std::vector<std::string> arguments = base;
        arguments.insert(arguments.end(), extra.begin(), extra.end());
        return arguments;
    };

    expectRejected(with({"--environment", "real_hardware"}), "invalid value for --environment");
    expectRejected(with({"--environment", "simulation"}), "invalid value for --environment");
    expectRejected(with({"--environment", "sihsim"}), "invalid value for --environment");
    expectRejected(with({"--environment", "sitl", "--environment", "sih"}), "specified more than once");
    expectRejected(with({"--environment", "sitl", "--allow-real-output"}),
                   "cannot be combined with --allow-real-output");
    expectRejected(with({"--sih-pid", "123"}), "--sih-pid is only valid with --environment sih");
    expectRejected(with({"--sih-pid-file", "/tmp/x.pid"}),
                   "--sih-pid-file is only valid with --environment sih");
    expectRejected(with({"--environment", "sitl", "--sih-pid", "123"}),
                   "--sih-pid is only valid with --environment sih");
    expectRejected(with({"--environment", "sih", "--sih-pid", "123", "--sih-pid-file", "/tmp/x.pid"}),
                   "mutually exclusive");
    expectRejected(with({"--environment", "sih", "--sih-pid", "0"}), "invalid value for --sih-pid");
    expectRejected(with({"--environment", "sih", "--sih-pid", "-5"}), "invalid value for --sih-pid");
    expectRejected(with({"--environment", "sih", "--sih-pid", "abc"}), "invalid value for --sih-pid");
    expectRejected(with({"--environment", "sih", "--sih-pid", "2147483648"}), "invalid value for --sih-pid");
    expectRejected(with({"--environment", "sih", "--sih-pid-file", ""}), "must not be empty");
    expectRejected({"--mode", "replay", "--config", "/tmp/replay.yaml", "--environment", "sitl"},
                   "--environment is only valid with --mode onboard");
    expectRejected({"--mode", "simulation", "--config", "/tmp/sim.yaml", "--environment", "sih"},
                   "--environment is only valid with --mode onboard");
}

// ================================================================ preflight / prepare entry

class SitlEntryPreflightTest : public ::testing::Test {
protected:
    Path writeVariantConfig(const std::string& name, const std::string& authorization, bool hardwareVerified,
                            const Path& calibration) {
        std::string text = defaultOnboardYaml();
        EXPECT_TRUE(replaceOnce(text, "authorization: dry_run", "authorization: " + authorization));
        EXPECT_TRUE(replaceOnce(text, "hardware_verified: false",
                                std::string("hardware_verified: ") + (hardwareVerified ? "true" : "false")));
        EXPECT_TRUE(replaceOnce(text, "calibration_file: ../calibration/tof_cad_reference.yaml",
                                "calibration_file: " + calibration.string()));
        EXPECT_TRUE(replaceOnce(text, "mission_file: ../missions/hover.yaml",
                                "mission_file: " + (onboardRoot() / "config/missions/hover.yaml").string()));
        const Path path = temp_.path() / name;
        writeTextFile(path, text);
        return path;
    }

    Path measuredCalibration() {
        const Path path = temp_.path() / "calibration_measured.yaml";
        writeTextFile(path, measuredCalibrationYaml());
        return path;
    }

    EntryTempDir temp_;
};

TEST_F(SitlEntryPreflightTest, DefaultDryRunStaysUnchangedAndDoesNotOutput) {
    const Path config = onboardRoot() / "config/runtime/onboard.yaml";
    FakeProcRoot busyProc(true, false);  // 即便本机有 SIH 进程，默认 dry_run 仍不创建任何输出。
    const CommonOptions options = parseValid(baseArguments(config));
    const PreflightOutcome outcome = runPrepare(options, busyProc.procRoot());
    EXPECT_EQ(outcome.code, 0) << outcome.stderrText;
    EXPECT_FALSE(outcome.context.realHardwareOutput);
    EXPECT_FALSE(outcome.context.testOnlyOutput);
    EXPECT_FALSE(outcome.context.environment.has_value());
    EXPECT_EQ(outcome.context.config.output.authorization, OutputAuthorization::DryRun);
    EXPECT_FALSE(outcome.context.config.output.hardwareVerified);
    EXPECT_FALSE(outcome.context.config.allowRealOutput);
    EXPECT_FALSE(outcome.context.sihPid.has_value());
    // preflightOnboardEntry 与 prepareOnboardEntry 返回一致。
    EXPECT_EQ(runPreflight(options, busyProc.procRoot()).code, 0);

    // 默认 dry_run + --allow-real-output：仅警告，不升级输出，行为与旧实现一致。
    CommonOptions withAllowReal = options;
    withAllowReal.allowRealOutput = true;
    const PreflightOutcome warned = runPrepare(withAllowReal, busyProc.procRoot());
    EXPECT_EQ(warned.code, 0) << warned.stderrText;
    EXPECT_FALSE(warned.context.realHardwareOutput);
    EXPECT_FALSE(warned.context.testOnlyOutput);
    EXPECT_EQ(warned.context.config.output.authorization, OutputAuthorization::DryRun);
    EXPECT_NE(warned.stderrText.find("real output is NOT enabled"), std::string::npos) << warned.stderrText;
}

TEST_F(SitlEntryPreflightTest, ExplicitSitlEnablesTestOnlyOnlyAfterPreflight) {
    const Path config = onboardRoot() / "config/runtime/onboard.yaml";
    FakeProcRoot proc(true, false);
    const CommonOptions options = parseValid({"--mode", "onboard", "--config", config.string(),
                                              "--environment", "sitl"});
    const PreflightOutcome outcome = runPrepare(options, proc.procRoot());
    EXPECT_EQ(outcome.code, 0) << outcome.stderrText;
    ASSERT_TRUE(outcome.context.testOnlyOutput);
    EXPECT_FALSE(outcome.context.realHardwareOutput);
    ASSERT_TRUE(outcome.context.environment.has_value());
    EXPECT_EQ(*outcome.context.environment, sitl::Environment::Sitl);
    EXPECT_EQ(outcome.context.config.output.authorization, OutputAuthorization::TestOnlySitl);
    EXPECT_FALSE(outcome.context.config.output.hardwareVerified);
    EXPECT_FALSE(outcome.context.config.allowRealOutput);
    EXPECT_EQ(outcome.context.config.sensor.tofMount.provenance, "cad_derived_unverified");
    EXPECT_FALSE(outcome.context.sihPid.has_value());
    EXPECT_EQ(outcome.stderrText.find("error"), std::string::npos) << outcome.stderrText;
}

TEST_F(SitlEntryPreflightTest, ExplicitSihRequiresAValidProcessOrPidFile) {
    const Path config = onboardRoot() / "config/runtime/onboard.yaml";
    FakeProcRoot proc(true, false);
    auto sihOptions = [&](std::initializer_list<std::string> extra) {
        std::vector<std::string> arguments = {"--mode", "onboard", "--config", config.string(),
                                              "--environment", "sih"};
        arguments.insert(arguments.end(), extra.begin(), extra.end());
        return parseValid(arguments);
    };

    // 缺失 PID：fail-closed，且停在创建 bridge/sink 之前。
    const PreflightOutcome missing = runPreflight(sihOptions({}), proc.procRoot());
    EXPECT_EQ(missing.code, 2);
    EXPECT_NE(missing.stderrText.find("sih_pid_required"), std::string::npos) << missing.stderrText;

    // --sih-pid 指向不存在的进程。
    const PreflightOutcome wrongPid = runPrepare(sihOptions({"--sih-pid", "999"}), proc.procRoot());
    EXPECT_EQ(wrongPid.code, 2);
    EXPECT_NE(wrongPid.stderrText.find("sih_process_not_verified:process_missing"), std::string::npos)
        << wrongPid.stderrText;
    EXPECT_FALSE(wrongPid.context.testOnlyOutput);

    // --sih-pid 指向非 SIH 进程（假 SITL 进程 456：exe 是 px4 但环境为 gz_x500/gz）。
    FakeProcRoot nonSih(false, true);
    const PreflightOutcome sitlPid = runPreflight(sihOptions({"--sih-pid", "456"}), nonSih.procRoot());
    EXPECT_EQ(sitlPid.code, 2);
    EXPECT_NE(sitlPid.stderrText.find("sih_process_not_verified:env_px4_sim_model_mismatch"), std::string::npos)
        << sitlPid.stderrText;

    // --sih-pid 指向普通非 PX4 进程：exe 后缀不符也必须拒绝。
    {
        FakeProcRoot other(false, false);
        const Path otherExe = other.procRoot().parent_path() / "bin/other";
        std::filesystem::create_directories(otherExe.parent_path());
        std::ofstream(otherExe) << "other";
        other.addProcess(777, otherExe, {"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=sihsim",
                                         "PX4_SYS_AUTOSTART=10040"});
        const PreflightOutcome otherPid = runPreflight(sihOptions({"--sih-pid", "777"}), other.procRoot());
        EXPECT_EQ(otherPid.code, 2);
        EXPECT_NE(otherPid.stderrText.find("sih_process_not_verified:exe_not_px4_sitl"), std::string::npos)
            << otherPid.stderrText;
    }

    // --sih-pid 123 通过 /proc 校验。
    const PreflightOutcome okPid = runPrepare(sihOptions({"--sih-pid", "123"}), proc.procRoot());
    EXPECT_EQ(okPid.code, 0) << okPid.stderrText;
    ASSERT_TRUE(okPid.context.testOnlyOutput);
    EXPECT_EQ(okPid.context.config.output.authorization, OutputAuthorization::TestOnlySih);
    ASSERT_TRUE(okPid.context.sihPid.has_value());
    EXPECT_EQ(*okPid.context.sihPid, 123);
    EXPECT_EQ(okPid.context.sihPidSource, "cli");

    // --sih-pid-file 写入真实 PID（含换行/空白）通过。
    const Path pidFile = temp_.path() / "sih.pid";
    writeTextFile(pidFile, " 123 \n");
    const PreflightOutcome okFile = runPrepare(sihOptions({"--sih-pid-file", pidFile.string()}), proc.procRoot());
    EXPECT_EQ(okFile.code, 0) << okFile.stderrText;
    ASSERT_TRUE(okFile.context.sihPid.has_value());
    EXPECT_EQ(*okFile.context.sihPid, 123);
    EXPECT_EQ(okFile.context.sihPidSource, "pid_file");
    EXPECT_EQ(okFile.context.config.output.authorization, OutputAuthorization::TestOnlySih);

    // PID 文件缺失 / 为空 / 非法内容 / 非正数一律拒绝，不猜测 PID。
    const PreflightOutcome missingFile =
        runPreflight(sihOptions({"--sih-pid-file", (temp_.path() / "missing.pid").string()}), proc.procRoot());
    EXPECT_EQ(missingFile.code, 2);
    EXPECT_NE(missingFile.stderrText.find("sih_pid_file_unreadable"), std::string::npos) << missingFile.stderrText;

    const std::vector<std::pair<std::string, std::string>> badFiles = {
        {"empty.pid", " \n"}, {"alpha.pid", "abc\n"}, {"zero.pid", "0\n"}, {"huge.pid", "2147483648\n"}};
    for (const auto& item : badFiles) {
        const Path bad = temp_.path() / item.first;
        writeTextFile(bad, item.second);
        const PreflightOutcome rejected = runPreflight(sihOptions({"--sih-pid-file", bad.string()}), proc.procRoot());
        EXPECT_EQ(rejected.code, 2) << item.first;
        EXPECT_NE(rejected.stderrText.find("sih_pid_file_"), std::string::npos) << rejected.stderrText;
    }
}

TEST_F(SitlEntryPreflightTest, ExplicitEnvironmentRejectsRealHardwareAndMeasuredCombinations) {
    const Path measured = measuredCalibration();
    const Path realConfig = writeVariantConfig("real_hardware.yaml", "real_hardware", true, measured);
    const Path dryMeasured = writeVariantConfig("dry_measured.yaml", "dry_run", false, measured);
    const Path dryVerified = writeVariantConfig("dry_verified.yaml", "dry_run", true,
                                                onboardRoot() / "config/calibration/tof_cad_reference.yaml");
    FakeProcRoot clean(false, false);

    // real_hardware 配置 + --environment sitl/sih：拒绝，test-only 不得扩展真实硬件授权。
    for (const char* environment : {"sitl", "sih"}) {
        const CommonOptions options = parseValid({"--mode", "onboard", "--config", realConfig.string(),
                                                  "--environment", environment});
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("requires config output.authorization=dry_run"), std::string::npos)
            << outcome.stderrText;
    }

    // dry_run + hardware_verified=true：test-only 必须强制 false。
    {
        const CommonOptions options = parseValid({"--mode", "onboard", "--config", dryVerified.string(),
                                                  "--environment", "sitl"});
        const PreflightOutcome outcome = runPrepare(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("requires output.hardware_verified=false"), std::string::npos)
            << outcome.stderrText;
        EXPECT_FALSE(outcome.context.testOnlyOutput);
    }

    // dry_run + measured 标定：test-only 禁止 measured（measured 保留给 real_hardware）。
    for (const char* environment : {"sitl", "sih"}) {
        const CommonOptions options = parseValid({"--mode", "onboard", "--config", dryMeasured.string(),
                                                  "--environment", environment});
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("forbids measured calibration provenance"), std::string::npos)
            << outcome.stderrText;
    }

    // 默认 onboard.yaml + --environment sitl + 程序化 allowRealOutput：拒绝。
    {
        const Path defaultConfig = onboardRoot() / "config/runtime/onboard.yaml";
        CommonOptions options = parseValid({"--mode", "onboard", "--config", defaultConfig.string(),
                                            "--environment", "sitl"});
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("cannot be combined with --allow-real-output"), std::string::npos)
            << outcome.stderrText;
    }

    // 程序化把 sihPid 塞给 --environment sitl：双重防御拒绝。
    {
        const Path defaultConfig = onboardRoot() / "config/runtime/onboard.yaml";
        CommonOptions options = parseValid({"--mode", "onboard", "--config", defaultConfig.string(),
                                            "--environment", "sitl"});
        options.sihPid = 123;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("--sih-pid/--sih-pid-file is only valid with --environment sih"),
                  std::string::npos)
            << outcome.stderrText;
    }

    // 程序化把 sihPid 塞给未显式选择环境的默认 dry_run：同样是非法组合。
    {
        const Path defaultConfig = onboardRoot() / "config/runtime/onboard.yaml";
        CommonOptions options = parseValid(baseArguments(defaultConfig));
        options.sihPidFile = "/tmp/any.pid";
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("--sih-pid/--sih-pid-file is only valid with --environment sih"),
                  std::string::npos)
            << outcome.stderrText;
    }
}

TEST_F(SitlEntryPreflightTest, LegacyRealHardwareMatrixIsNotRelaxed) {
    const Path measured = measuredCalibration();
    const Path realConfig = writeVariantConfig("real_hardware.yaml", "real_hardware", true, measured);
    FakeProcRoot clean(false, false);
    FakeProcRoot withSih(true, false);

    // real_hardware + hardware_verified + measured + --allow-real-output + 无仿真进程：通过启动预检。
    {
        CommonOptions options = parseValid(baseArguments(realConfig));
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPrepare(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 0) << outcome.stderrText;
        ASSERT_TRUE(outcome.context.realHardwareOutput);
        EXPECT_FALSE(outcome.context.testOnlyOutput);
        ASSERT_TRUE(outcome.context.environment.has_value());
        EXPECT_EQ(*outcome.context.environment, sitl::Environment::RealHardware);
        EXPECT_EQ(outcome.context.config.output.authorization, OutputAuthorization::RealHardware);
        EXPECT_TRUE(outcome.context.config.output.hardwareVerified);
        EXPECT_TRUE(outcome.context.config.allowRealOutput);
        EXPECT_EQ(outcome.context.config.sensor.tofMount.provenance, "measured");
        EXPECT_FALSE(outcome.context.sihPid.has_value());
    }

    // real_hardware + 发现运行中的 SIH 进程：拒绝（防止把真实输出误写到本地仿真）。
    {
        CommonOptions options = parseValid(baseArguments(realConfig));
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPrepare(options, withSih.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("sih_or_sitl_process_detected_in_real_hardware"), std::string::npos)
            << outcome.stderrText;
        EXPECT_FALSE(outcome.context.realHardwareOutput);
        EXPECT_FALSE(outcome.context.testOnlyOutput);
    }

    // real_hardware 但未给 --allow-real-output：拒绝且不降级。
    {
        const CommonOptions options = parseValid(baseArguments(realConfig));
        const PreflightOutcome outcome = runPrepare(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("--allow-real-output was not provided"), std::string::npos)
            << outcome.stderrText;
        EXPECT_FALSE(outcome.context.realHardwareOutput);
    }

    // real_hardware 配置 + 显式 --environment sitl（即使带 allow-real）：冲突拒绝。
    {
        CommonOptions options = parseValid({"--mode", "onboard", "--config", realConfig.string(),
                                            "--environment", "sitl"});
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("cannot be combined with --allow-real-output"), std::string::npos)
            << outcome.stderrText;
    }

    // real_hardware 但 hardware_verified=false：ConfigLoader 既有门槛仍先拒绝（不得放宽）。
    {
        const Path unverified = writeVariantConfig("real_unverified.yaml", "real_hardware", false, measured);
        CommonOptions options = parseValid(baseArguments(unverified));
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("hardware_verified: true"), std::string::npos) << outcome.stderrText;
    }

    // real_hardware 但标定为 cad（非 measured）：ConfigLoader 既有门槛仍拒绝。
    {
        const Path cadReal = writeVariantConfig("real_cad.yaml", "real_hardware", true,
                                                onboardRoot() / "config/calibration/tof_cad_reference.yaml");
        CommonOptions options = parseValid(baseArguments(cadReal));
        options.allowRealOutput = true;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("measured calibration is required"), std::string::npos)
            << outcome.stderrText;
    }

    // 非 onboard 模式直接调用预检：拒绝。
    {
        CommonOptions options = parseValid(baseArguments(realConfig));
        options.mode = ApplicationMode::Replay;
        const PreflightOutcome outcome = runPreflight(options, clean.procRoot());
        EXPECT_EQ(outcome.code, 2);
        EXPECT_NE(outcome.stderrText.find("requires --mode onboard"), std::string::npos) << outcome.stderrText;
    }
}

// ================================================================ SIH PID helpers

TEST(SitlPidHelperTest, ReadSihPidFileAcceptsOnlySinglePositiveInteger) {
    EntryTempDir temp;
    auto write = [&](const std::string& name, const std::string& content) {
        const Path path = temp.path() / name;
        writeTextFile(path, content);
        return path;
    };
    int pid = 0;
    EXPECT_TRUE(sitl::readSihPidFile(write("ok.pid", "123\n"), pid).isOk());
    EXPECT_EQ(pid, 123);
    EXPECT_TRUE(sitl::readSihPidFile(write("spaces.pid", "  456 \n"), pid).isOk());
    EXPECT_EQ(pid, 456);
    EXPECT_FALSE(sitl::readSihPidFile(write("empty.pid", "  \n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(write("zero.pid", "0\n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(write("negative.pid", "-1\n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(write("suffix.pid", "123abc\n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(write("multi.pid", "123\n456\n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(write("huge.pid", "2147483648\n"), pid).isOk());
    EXPECT_FALSE(sitl::readSihPidFile(temp.path() / "missing.pid", pid).isOk());
}

TEST(SitlPidHelperTest, DetectsRunningSihAndSitlProcessesWithoutMisclassifyingOthers) {
    FakeProcRoot empty(false, false);
    const sitl::RunningSimulationProcesses none = sitl::detectRunningSimulationProcesses(empty.procRoot());
    EXPECT_FALSE(none.sih);
    EXPECT_FALSE(none.sitl);
    EXPECT_FALSE(none.any());

    FakeProcRoot sih(true, false);
    const sitl::RunningSimulationProcesses sihOnly = sitl::detectRunningSimulationProcesses(sih.procRoot());
    EXPECT_TRUE(sihOnly.sih);
    EXPECT_FALSE(sihOnly.sitl);
    EXPECT_TRUE(sihOnly.any());

    FakeProcRoot both(true, true);
    const sitl::RunningSimulationProcesses bothResult = sitl::detectRunningSimulationProcesses(both.procRoot());
    EXPECT_TRUE(bothResult.sih);
    EXPECT_TRUE(bothResult.sitl);
    EXPECT_TRUE(bothResult.any());

    // 非 px4 可执行文件、非仿真环境变量、非数字 PID 目录都不应误判。
    FakeProcRoot ordinary(false, false);
    const Path otherExe = ordinary.procRoot().parent_path() / "bin/other";
    std::filesystem::create_directories(otherExe.parent_path());
    std::ofstream(otherExe) << "other";
    ordinary.addProcess(777, otherExe, {"PX4_SIMULATOR=sihsim", "PX4_SIM_MODEL=sihsim_quadx"});
    const sitl::RunningSimulationProcesses ignored = sitl::detectRunningSimulationProcesses(ordinary.procRoot());
    EXPECT_FALSE(ignored.any());

    // 普通 px4 可执行文件但无仿真环境变量：不得当作 SITL/SIH。
    FakeProcRoot plainPx4(false, false);
    const Path px4Exe = plainPx4.procRoot().parent_path() / "PX4/build/px4_sitl_default/bin/px4";
    std::filesystem::create_directories(px4Exe.parent_path());
    std::ofstream(px4Exe) << "px4";
    plainPx4.addProcess(888, px4Exe, {"HOME=/root", "PATH=/usr/bin"});
    const sitl::RunningSimulationProcesses realPx4 = sitl::detectRunningSimulationProcesses(plainPx4.procRoot());
    EXPECT_FALSE(realPx4.any());
}

}  // namespace
