#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <unistd.h>

#include "common/types/Geometry.hpp"
#include "hal/sitl/MavlinkClockMapper.hpp"
#include "hal/sitl/SihGuard.hpp"
#include "hal/sitl/SihParams.hpp"
#include "hal/sitl/SitlEnvironment.hpp"
#include "hal/sitl/SitlHoldRelay.hpp"

namespace boomBirds::sitl {
namespace {

constexpr double kPiLocal = 3.14159265358979323846;

// ---------------------------------------------------------------- environment policy

EnvironmentSelection explicitSelection(Environment environment) {
    EnvironmentSelection selection;
    selection.environment = environment;
    selection.explicitlySelected = true;
    return selection;
}

TEST(SitlEnvironmentPolicyTest, MissingOrUnexplicitEnvironmentIsRejected) {
    EnvironmentSelection missing;
    missing.explicitlySelected = true;
    const EnvironmentPolicyResult missingResult = evaluateEnvironmentPolicy(missing);
    EXPECT_FALSE(missingResult.ok);
    EXPECT_EQ(missingResult.reason, "environment_missing");

    // 任何环境都不能靠默认推断启动；simulation 使用单独的显式原因码。
    for (Environment environment : {Environment::RealHardware, Environment::Replay, Environment::Sitl,
                                   Environment::Sih}) {
        EnvironmentSelection selection;
        selection.environment = environment;
        const EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
        EXPECT_FALSE(result.ok);
        EXPECT_EQ(result.reason, "environment_not_explicitly_selected");
    }
    EnvironmentSelection simulation;
    simulation.environment = Environment::Simulation;
    const EnvironmentPolicyResult simulationResult = evaluateEnvironmentPolicy(simulation);
    EXPECT_FALSE(simulationResult.ok);
    EXPECT_EQ(simulationResult.reason, "simulation_requires_explicit_environment");
}

TEST(SitlEnvironmentPolicyTest, ParsingAndProfilesAreStrict) {
    EXPECT_EQ(parseEnvironment("real_hardware"), Environment::RealHardware);
    EXPECT_EQ(parseEnvironment("replay"), Environment::Replay);
    EXPECT_EQ(parseEnvironment("simulation"), Environment::Simulation);
    EXPECT_EQ(parseEnvironment("sitl"), Environment::Sitl);
    EXPECT_EQ(parseEnvironment("sih"), Environment::Sih);
    EXPECT_FALSE(parseEnvironment("").has_value());
    EXPECT_FALSE(parseEnvironment("SITL").has_value());
    EXPECT_FALSE(parseEnvironment("gazebo").has_value());

    EXPECT_TRUE(profileAllowedForEnvironment(Environment::Sitl, LaunchProfile::Px4Sitl));
    EXPECT_TRUE(profileAllowedForEnvironment(Environment::Sih, LaunchProfile::Px4Sih));
    EXPECT_FALSE(profileAllowedForEnvironment(Environment::RealHardware, LaunchProfile::Px4Sitl));
    EXPECT_FALSE(profileAllowedForEnvironment(Environment::RealHardware, LaunchProfile::Px4Sih));

    EnvironmentSelection simulation = explicitSelection(Environment::Simulation);
    const EnvironmentPolicyResult ok = evaluateEnvironmentPolicy(simulation);
    EXPECT_TRUE(ok.ok);
    EXPECT_EQ(ok.profile, LaunchProfile::Simulation);
    EXPECT_FALSE(ok.realOutputAllowed);
    EXPECT_FALSE(ok.truthSourceAllowed);

    simulation.profile = LaunchProfile::Px4Sih;
    const EnvironmentPolicyResult mismatch = evaluateEnvironmentPolicy(simulation);
    EXPECT_FALSE(mismatch.ok);
    EXPECT_EQ(mismatch.reason, "profile_environment_mismatch:environment=simulation:profile=px4_sih");
}

TEST(SitlEnvironmentPolicyTest, RealHardwareRejectsSihSitlAndTruthSource) {
    EnvironmentSelection real = explicitSelection(Environment::RealHardware);
    real.profile = LaunchProfile::RealHardware;
    const EnvironmentPolicyResult plain = evaluateEnvironmentPolicy(real);
    EXPECT_TRUE(plain.ok);
    EXPECT_FALSE(plain.realOutputAllowed);
    EXPECT_FALSE(plain.testOnly);

    real.truthSourceRequested = true;
    real.truthSourceRole = TruthSourceRole::TestOnly;
    const EnvironmentPolicyResult truth = evaluateEnvironmentPolicy(real);
    EXPECT_FALSE(truth.ok);
    EXPECT_EQ(truth.reason, "truth_source_forbidden_in_real_hardware");

    EnvironmentSelection detected = explicitSelection(Environment::RealHardware);
    detected.sitlOrSihProcessDetected = true;
    const EnvironmentPolicyResult sihDetected = evaluateEnvironmentPolicy(detected);
    EXPECT_FALSE(sihDetected.ok);
    EXPECT_EQ(sihDetected.reason, "sih_or_sitl_process_detected_in_real_hardware");

    for (LaunchProfile profile : {LaunchProfile::Px4Sitl, LaunchProfile::Px4Sih,
                                  LaunchProfile::Simulation, LaunchProfile::Replay}) {
        EnvironmentSelection selection = explicitSelection(Environment::RealHardware);
        selection.profile = profile;
        const EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
        EXPECT_FALSE(result.ok);
        EXPECT_EQ(result.reason.rfind("profile_environment_mismatch", 0U), 0U);
    }

    real.truthSourceRequested = false;
    real.truthSourceRole = TruthSourceRole::None;
    real.hardwareVerified = false;
    real.allowRealOutput = true;
    const EnvironmentPolicyResult missingVerified = evaluateEnvironmentPolicy(real);
    EXPECT_FALSE(missingVerified.ok);
    EXPECT_EQ(missingVerified.reason, "real_output_requires_hardware_verified");
    real.hardwareVerified = true;
    const EnvironmentPolicyResult authorized = evaluateEnvironmentPolicy(real);
    EXPECT_TRUE(authorized.ok);
    EXPECT_TRUE(authorized.realOutputAllowed);
    EXPECT_FALSE(authorized.testOnly);
}

TEST(SitlEnvironmentPolicyTest, TruthSourceOnlyAllowedAsExplicitTestOnlyInSitlSih) {
    for (Environment environment : {Environment::Sitl, Environment::Sih}) {
        EnvironmentSelection selection = explicitSelection(environment);
        selection.truthSourceRequested = true;
        selection.truthSourceRole = TruthSourceRole::TestOnly;
        const EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
        EXPECT_TRUE(result.ok) << toString(environment);
        EXPECT_TRUE(result.truthSourceAllowed);
        EXPECT_TRUE(result.testOnly);
        EXPECT_FALSE(result.realOutputAllowed);
    }
    for (Environment environment : {Environment::Simulation, Environment::Replay}) {
        EnvironmentSelection selection = explicitSelection(environment);
        selection.truthSourceRequested = true;
        selection.truthSourceRole = TruthSourceRole::TestOnly;
        const EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
        EXPECT_FALSE(result.ok);
        EXPECT_EQ(result.reason, std::string("truth_source_forbidden_in_") + toString(environment));
    }
    EnvironmentSelection sih = explicitSelection(Environment::Sih);
    sih.truthSourceRequested = true;
    sih.truthSourceRole = TruthSourceRole::None;
    EXPECT_EQ(evaluateEnvironmentPolicy(sih).reason, "truth_source_must_be_test_only");
    sih.truthSourceRequested = false;
    sih.truthSourceRole = TruthSourceRole::TestOnly;
    EXPECT_EQ(evaluateEnvironmentPolicy(sih).reason, "truth_source_role_without_request");
}

TEST(SitlEnvironmentPolicyTest, NonRealEnvironmentsRejectRealAuthorizationFlags) {
    for (Environment environment : {Environment::Replay, Environment::Simulation, Environment::Sitl,
                                   Environment::Sih}) {
        EnvironmentSelection verified = explicitSelection(environment);
        verified.hardwareVerified = true;
        const EnvironmentPolicyResult verifiedResult = evaluateEnvironmentPolicy(verified);
        EXPECT_FALSE(verifiedResult.ok);
        EXPECT_EQ(verifiedResult.reason, std::string("hardware_verified_forbidden_in_") + toString(environment));

        EnvironmentSelection allowed = explicitSelection(environment);
        allowed.allowRealOutput = true;
        const EnvironmentPolicyResult allowedResult = evaluateEnvironmentPolicy(allowed);
        EXPECT_FALSE(allowedResult.ok);
        EXPECT_EQ(allowedResult.reason,
                  std::string("real_output_authorization_forbidden_in_") + toString(environment));
    }
}

TEST(SitlEnvironmentPolicyTest, LaunchArgumentWhitelistRejectsSimulationAndTruthEscalation) {
    EnvironmentSelection real = explicitSelection(Environment::RealHardware);
    EXPECT_TRUE(validateLaunchArguments(LaunchProfile::RealHardware, {"config", "output_dir"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::RealHardware, {"config", "sih_pid"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::RealHardware, {"truth_source"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::RealHardware, {"--allow-real-output"}).isOk());
    EXPECT_FALSE(evaluateLaunchSelection(real, {"sih_pid"}).ok);

    EXPECT_TRUE(validateLaunchArguments(LaunchProfile::Px4Sih,
                                        {"config", "px4_instance", "fcu_url", "ros_domain_id"}).isOk());
    EXPECT_TRUE(validateLaunchArguments(LaunchProfile::Px4Sih,
                                        {"--config=/tmp/x.yaml", "px4_source:=/tmp/PX4"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::Px4Sih, {"gazebo_world"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::Px4Sih, {"truth_source"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::Px4Sih, {"allow_real_output"}).isOk());
    EXPECT_TRUE(validateLaunchArguments(LaunchProfile::Px4Sitl,
                                        {"px4_source", "px4_build", "gazebo_world", "headless", "start_gazebo"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::Px4Sitl, {"sih_pid"}).isOk());
    EXPECT_FALSE(validateLaunchArguments(LaunchProfile::Px4Sitl, {""}).isOk());

    EnvironmentSelection sih = explicitSelection(Environment::Sih);
    const EnvironmentPolicyResult launchOk = evaluateLaunchSelection(sih, {"config", "px4_instance"});
    EXPECT_TRUE(launchOk.ok);
    EXPECT_TRUE(launchOk.testOnly);
    const EnvironmentPolicyResult launchBad = evaluateLaunchSelection(sih, {"config", "allow_real_output"});
    EXPECT_FALSE(launchBad.ok);
    EXPECT_EQ(launchBad.reason, "launch_argument_not_allowed:profile=px4_sih:argument=allow_real_output");
}

// ---------------------------------------------------------------- process guard

class FakeProcRoot {
public:
    FakeProcRoot() {
        root_ = std::filesystem::temp_directory_path() /
                ("bb_sitl_guard_test_" + std::to_string(static_cast<long long>(::getpid())));
        std::error_code error;
        std::filesystem::remove_all(root_, error);
        procRoot_ = root_ / "proc";
        const std::filesystem::path executable =
            root_ / "PX4/build/px4_sitl_default/bin/px4";
        std::filesystem::create_directories(executable.parent_path());
        std::ofstream(executable) << "fake-px4";
        std::filesystem::create_directories(procRoot_ / "123");
        std::filesystem::create_symlink(executable, procRoot_ / "123/exe");
        writeEnviron({"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=sihsim", "PX4_SYS_AUTOSTART=10040"});
    }

    ~FakeProcRoot() {
        std::error_code error;
        std::filesystem::remove_all(root_, error);
    }

    FakeProcRoot(const FakeProcRoot&) = delete;
    FakeProcRoot& operator=(const FakeProcRoot&) = delete;

    void writeEnviron(std::initializer_list<std::string> entries) {
        std::ofstream environ(procRoot_ / "123/environ", std::ios::binary | std::ios::trunc);
        for (const std::string& entry : entries) {
            environ.write(entry.data(), static_cast<std::streamsize>(entry.size()));
            environ.put('\0');
        }
    }

    void removeExecutable() {
        std::error_code error;
        std::filesystem::remove(procRoot_ / "123/exe", error);
    }

    [[nodiscard]] const std::filesystem::path& procRoot() const { return procRoot_; }

private:
    std::filesystem::path root_;
    std::filesystem::path procRoot_;
};

TEST(SihGuardTest, VerifySihProcessRequiresExactPx4BinaryAndSihEnvironment) {
    FakeProcRoot fake;
    EXPECT_TRUE(verifySihProcess(123, fake.procRoot()));
    const ProcessCheckResult valid = checkSihProcess(123, fake.procRoot());
    EXPECT_TRUE(valid.ok);
    EXPECT_TRUE(valid.reason.empty());

    EXPECT_FALSE(verifySihProcess(0, fake.procRoot()));
    EXPECT_EQ(checkSihProcess(0, fake.procRoot()).reason, "pid_invalid");
    EXPECT_FALSE(verifySihProcess(-4, fake.procRoot()));
    EXPECT_FALSE(verifySihProcess(999, fake.procRoot()));
    EXPECT_EQ(checkSihProcess(999, fake.procRoot()).reason, "process_missing");

    // 非 SIH 环境：普通 PX4/真机不得通过 SIH 守卫。
    fake.writeEnviron({"PX4_SIM_MODEL=real", "PX4_SIMULATOR=sihsim", "PX4_SYS_AUTOSTART=10040"});
    EXPECT_FALSE(verifySihProcess(123, fake.procRoot()));
    EXPECT_EQ(checkSihProcess(123, fake.procRoot()).reason, "env_px4_sim_model_mismatch");
    fake.writeEnviron({"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=gz", "PX4_SYS_AUTOSTART=10040"});
    EXPECT_EQ(checkSihProcess(123, fake.procRoot()).reason, "env_px4_simulator_mismatch");
    fake.writeEnviron({"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=sihsim", "PX4_SYS_AUTOSTART=4001"});
    EXPECT_EQ(checkSihProcess(123, fake.procRoot()).reason, "env_px4_sys_autostart_mismatch");
    fake.writeEnviron({"PX4_SIM_MODEL=sihsim_quadx"});
    EXPECT_FALSE(verifySihProcess(123, fake.procRoot()));
    fake.writeEnviron({"PX4_SIM_MODEL=sihsim_quadx", "PX4_SIMULATOR=sihsim", "PX4_SYS_AUTOSTART=10040",
                       "PX4_PARAM_EKF2_GPS_CTRL=0"});
    EXPECT_TRUE(verifySihProcess(123, fake.procRoot()));

    FakeProcRoot noExecutable;
    noExecutable.removeExecutable();
    EXPECT_FALSE(verifySihProcess(123, noExecutable.procRoot()));
    EXPECT_EQ(checkSihProcess(123, noExecutable.procRoot()).reason, "exe_unreadable");
}

TEST(SihGuardTest, StartupRequiresVerifiedSihProcessOnlyForSih) {
    FakeProcRoot fake;
    EnvironmentSelection sih = explicitSelection(Environment::Sih);
    StartupEnvironmentRequest request;
    request.selection = sih;
    request.procRoot = fake.procRoot();
    const EnvironmentPolicyResult noPid = evaluateStartupEnvironment(request);
    EXPECT_FALSE(noPid.ok);
    EXPECT_EQ(noPid.reason, "sih_pid_required");
    request.sihPid = 999;
    EXPECT_EQ(evaluateStartupEnvironment(request).reason, "sih_process_not_verified:process_missing");
    request.sihPid = 123;
    const EnvironmentPolicyResult verified = evaluateStartupEnvironment(request);
    EXPECT_TRUE(verified.ok);
    EXPECT_TRUE(verified.testOnly);

    // SITL 不要求 SIH PID（由 launch 校验 PX4/Gazebo 二进制）。
    request.selection = explicitSelection(Environment::Sitl);
    request.sihPid.reset();
    EXPECT_TRUE(evaluateStartupEnvironment(request).ok);

    // real_hardware 即使带一个合法 SIH PID 也不能启动 SIH 环境；且不能请求真值。
    request.selection = explicitSelection(Environment::RealHardware);
    request.selection.sitlOrSihProcessDetected = true;
    EXPECT_FALSE(evaluateStartupEnvironment(request).ok);
}

// ---------------------------------------------------------------- evidence / truth

RecordedAlignmentRow alignmentRow(double x, double y, double z, double yaw) {
    RecordedAlignmentRow row;
    row.positionAllowed = true;
    row.translationM = Vec3{x, y, z};
    row.yawOffsetRad = yaw;
    return row;
}

TEST(SihEvidenceTest, RecordedAlignmentUsesRecordedTranslationAndHeading) {
    const RecordedAlignmentResult result = recordedAlignment({alignmentRow(-15.0, 2.0, 0.1, kPiLocal / 2.0)});
    ASSERT_TRUE(result.ok) << result.reason;
    EXPECT_EQ(result.alignment.source, "recorded control status");
    EXPECT_NEAR(result.alignment.translationM.x(), -15.0, 1e-12);
    EXPECT_NEAR(result.alignment.yawOffsetRad, kPiLocal / 2.0, 1e-12);
    const Vec3 ros = result.alignment.positionNedToRos(Vec3{2.0, 1.0, -1.0});
    EXPECT_NEAR(ros.x(), -16.0, 1e-12);
    EXPECT_NEAR(ros.y(), 0.0, 1e-12);
    EXPECT_NEAR(ros.z(), 1.1, 1e-12);
    const Vec3 roundTrip = result.alignment.positionRosToNed(ros);
    EXPECT_NEAR(roundTrip.x(), 2.0, 1e-12);
    EXPECT_NEAR(roundTrip.y(), 1.0, 1e-12);
    EXPECT_NEAR(roundTrip.z(), -1.0, 1e-12);
}

TEST(SihEvidenceTest, RecordedAlignmentRefusesMissingChangedAndRestart) {
    const RecordedAlignmentResult empty = recordedAlignment({});
    EXPECT_FALSE(empty.ok);
    EXPECT_EQ(empty.reason, "recorded alignment missing or changed");

    RecordedAlignmentRow skipped;
    skipped.positionAllowed = false;
    const RecordedAlignmentResult onlySkipped = recordedAlignment({skipped});
    EXPECT_EQ(onlySkipped.reason, "recorded alignment missing or changed");

    const RecordedAlignmentResult changed = recordedAlignment(
        {alignmentRow(-15.0, 2.0, 0.1, kPiLocal / 2.0), alignmentRow(-14.0, 2.0, 0.1, kPiLocal / 2.0)});
    EXPECT_FALSE(changed.ok);
    EXPECT_EQ(changed.reason, "recorded alignment missing or changed");

    RecordedAlignmentRow reset = alignmentRow(-15.0, 2.0, 0.1, kPiLocal / 2.0);
    reset.invalidatedAfterPx4Restart = true;
    const RecordedAlignmentResult restart =
        recordedAlignment({alignmentRow(-15.0, 2.0, 0.1, kPiLocal / 2.0), reset});
    EXPECT_FALSE(restart.ok);
    EXPECT_EQ(restart.reason, "recorded alignment reset after PX4 restart");

    RecordedAlignmentRow invalid = alignmentRow(0.0, 0.0, 0.0, 0.0);
    invalid.translationM = Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    EXPECT_EQ(recordedAlignment({invalid}).reason, "recorded alignment is invalid");

    // position_allowed=false 的中间行跳过，但仍保留唯一有效对齐。
    const RecordedAlignmentResult mixed = recordedAlignment(
        {skipped, alignmentRow(-15.0, 2.0, 0.1, kPiLocal / 2.0)});
    EXPECT_TRUE(mixed.ok);
}

TEST(SihEvidenceTest, ProvenanceRejectsTruthAndSihEvidenceInRealHardwareAndMislabeling) {
    EvidenceProvenance hardware;
    hardware.environment = Environment::RealHardware;
    hardware.stage = EvidenceStage::Control;
    hardware.source = "mavros";
    EXPECT_TRUE(validateEvidenceProvenance(hardware).isOk());
    hardware.source = "TEST_ONLY_SIH_truth";
    hardware.truthDerived = true;
    hardware.testOnly = true;
    EXPECT_EQ(validateEvidenceProvenance(hardware).message(), "truth_evidence_forbidden_in_real_hardware");
    hardware.truthDerived = false;
    hardware.testOnly = false;
    EXPECT_FALSE(validateEvidenceProvenance(hardware).isOk());
    hardware.source = "mavros";
    hardware.testOnly = true;
    EXPECT_EQ(validateEvidenceProvenance(hardware).message(), "test_only_evidence_forbidden_in_real_hardware");

    EvidenceProvenance sihTruth;
    sihTruth.environment = Environment::Sih;
    sihTruth.stage = EvidenceStage::Sensor;
    sihTruth.source = "TEST_ONLY_SIH_truth";
    sihTruth.truthDerived = true;
    sihTruth.testOnly = true;
    EXPECT_TRUE(validateEvidenceProvenance(sihTruth).isOk());
    sihTruth.testOnly = false;
    EXPECT_EQ(validateEvidenceProvenance(sihTruth).message(), "truth_evidence_must_be_test_only");
    sihTruth.testOnly = true;
    sihTruth.source = "openvins";
    EXPECT_EQ(validateEvidenceProvenance(sihTruth).message(), "truth_source_label_mismatch");
    sihTruth.source = "TEST_ONLY_SIH_truth_as_openvins";
    EXPECT_FALSE(validateEvidenceProvenance(sihTruth).isOk());
    sihTruth.source = "TEST_ONLY_SIH_truth";
    sihTruth.truthDerived = false;
    EXPECT_EQ(validateEvidenceProvenance(sihTruth).message(), "truth_source_label_without_truth_flag");
    sihTruth.source = "mavros";
    EXPECT_TRUE(validateEvidenceProvenance(sihTruth).isOk());
    sihTruth.source = "sih_control";
    EXPECT_TRUE(validateEvidenceProvenance(sihTruth).isOk());
    sihTruth.source = "";
    EXPECT_EQ(validateEvidenceProvenance(sihTruth).message(), "evidence_source_empty");

    EvidenceProvenance simulation;
    simulation.environment = Environment::Simulation;
    simulation.source = "TEST_ONLY_SIH_truth";
    simulation.truthDerived = true;
    simulation.testOnly = true;
    EXPECT_FALSE(validateEvidenceProvenance(simulation).isOk());
    simulation.truthDerived = false;
    simulation.testOnly = false;
    simulation.source = "TEST_ONLY_SIH_truth";
    EXPECT_FALSE(validateEvidenceProvenance(simulation).isOk());
}

SihTruthSample validTruthSample() {
    SihTruthSample sample;
    sample.connected = true;
    sample.positionNedM = Vec3{1.0, 2.0, -1.5};
    sample.velocityNedMs = Vec3{0.0, 0.0, 0.0};
    sample.yawRad = 0.0;
    sample.rollRad = 0.0;
    sample.pitchRad = 0.0;
    sample.positionAgeS = 0.12;
    sample.attitudeAgeS = 0.10;
    sample.positionReceivedMonoS = 99.88;
    sample.attitudeReceivedMonoS = 99.90;
    sample.restartEpoch = 0;
    return sample;
}

TEST(SihTruthGuardTest, AcceptsFreshMonotonicTruthAndLabelsTestOnly) {
    SihTruthGuard guard;
    const SihTruthDecision first = guard.evaluate(validTruthSample());
    EXPECT_TRUE(first.accepted);
    EXPECT_EQ(first.reject, SihTruthReject::None);
    EXPECT_STREQ(first.sourceLabel, "TEST_ONLY_SIH_truth");
    EXPECT_FALSE(guard.latched());
    EXPECT_EQ(guard.firstEpoch(), std::optional<std::uint64_t>{0U});

    SihTruthSample next = validTruthSample();
    next.positionReceivedMonoS = 99.96;
    next.attitudeReceivedMonoS = 99.98;
    next.positionAgeS = 0.04;
    next.attitudeAgeS = 0.02;
    EXPECT_TRUE(guard.evaluate(next).accepted);
}

TEST(SihTruthGuardTest, RefusesUnavailableStaleUnobservedAndNonIncreasingSourceTimes) {
    {
        SihTruthGuard guard;
        SihTruthSample disconnected = validTruthSample();
        disconnected.connected = false;
        const SihTruthDecision decision = guard.evaluate(disconnected);
        EXPECT_FALSE(decision.accepted);
        EXPECT_EQ(decision.reject, SihTruthReject::Unavailable);
        EXPECT_FALSE(guard.firstEpoch().has_value());
    }
    {
        SihTruthGuard guard;
        SihTruthSample stale = validTruthSample();
        stale.positionAgeS = 0.30;
        EXPECT_EQ(guard.evaluate(stale).reject, SihTruthReject::Stale);
        stale = validTruthSample();
        stale.attitudeAgeS = 0.30;
        EXPECT_EQ(guard.evaluate(stale).reject, SihTruthReject::Stale);
    }
    {
        SihTruthGuard guard;
        SihTruthSample missingField = validTruthSample();
        missingField.positionNedM.reset();
        EXPECT_EQ(guard.evaluate(missingField).reject, SihTruthReject::Unavailable);
    }
    {
        SihTruthGuard guard;
        SihTruthSample unobserved = validTruthSample();
        unobserved.positionReceivedMonoS.reset();
        EXPECT_EQ(guard.evaluate(unobserved).reject, SihTruthReject::SourceTimeUnobserved);
        unobserved = validTruthSample();
        unobserved.attitudeReceivedMonoS = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(guard.evaluate(unobserved).reject, SihTruthReject::SourceTimeUnobserved);
    }
    {
        SihTruthGuard guard;
        ASSERT_TRUE(guard.evaluate(validTruthSample()).accepted);
        SihTruthSample sameAttitude = validTruthSample();
        sameAttitude.attitudeReceivedMonoS = 99.95;
        // 位置源时间未推进：旧实现要求两个来源时间都严格递增，不能把旧位置配新姿态。
        EXPECT_EQ(guard.evaluate(sameAttitude).reject, SihTruthReject::SourceTimeNotIncreasing);
        SihTruthSample backwards = validTruthSample();
        backwards.positionReceivedMonoS = 99.87;
        EXPECT_EQ(guard.evaluate(backwards).reject, SihTruthReject::SourceTimeNotIncreasing);
        SihTruthSample next = validTruthSample();
        next.positionReceivedMonoS = 99.96;
        next.attitudeReceivedMonoS = 99.98;
        EXPECT_TRUE(guard.evaluate(next).accepted);
    }
}

TEST(SihTruthGuardTest, Px4RestartLatchesUntilNewInstance) {
    SihTruthGuard guard;
    ASSERT_TRUE(guard.evaluate(validTruthSample()).accepted);
    SihTruthSample restarted = validTruthSample();
    restarted.restartEpoch = 1;
    restarted.positionReceivedMonoS = 100.88;
    restarted.attitudeReceivedMonoS = 100.90;
    const SihTruthDecision decision = guard.evaluate(restarted);
    EXPECT_FALSE(decision.accepted);
    EXPECT_EQ(decision.reject, SihTruthReject::Px4RestartLatched);
    EXPECT_EQ(std::string(decision.detail), "px4_restart_epoch_changed");
    EXPECT_TRUE(guard.latched());

    // 即使后续样本回到旧 epoch 或来源时间继续递增，也不得自动恢复。
    SihTruthSample later = validTruthSample();
    later.positionReceivedMonoS = 101.0;
    later.attitudeReceivedMonoS = 101.1;
    EXPECT_FALSE(guard.evaluate(later).accepted);
    EXPECT_EQ(guard.evaluate(later).reject, SihTruthReject::Px4RestartLatched);

    SihTruthGuard fresh;
    EXPECT_TRUE(fresh.evaluate(restarted).accepted);
    EXPECT_FALSE(fresh.latched());
}

TEST(SihTruthGuardTest, InvalidConfigRejected) {
    SihTruthConfig config;
    config.maxStateAgeS = 0.0;
    EXPECT_THROW((SihTruthGuard{config}), std::invalid_argument);
    config.maxStateAgeS = 0.25;
    config.worldOriginRosM = Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    EXPECT_THROW((SihTruthGuard{config}), std::invalid_argument);
    EXPECT_FALSE(validateSihTruthConfig(config).isOk());
}

TEST(SihEvidenceTest, FrameAlignmentRejectsNonFiniteInputs) {
    LocalFrameAlignment alignment;
    alignment.yawOffsetRad = 0.0;
    EXPECT_THROW((void)alignment.positionNedToRos(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}),
                 std::invalid_argument);
    alignment.yawOffsetRad = std::numeric_limits<double>::infinity();
    EXPECT_THROW((void)alignment.rotation(), std::invalid_argument);
}

// ---------------------------------------------------------------- hold relay

TEST(SitlHoldRelayTest, LocksHoldAtThresholdAndExpiresOnStalePose) {
    SitlHoldRelayConfig config;
    config.holdLockMinAltitudeAglM = 1.3;
    config.handoffMaxDistanceM = 0.5;
    config.poseTimeoutS = 0.2;
    SitlHoldRelay relay(config);

    relay.observePose(Vec3{0.0, 0.0, 1.29}, 0.0);
    EXPECT_FALSE(relay.holdLocked());
    EXPECT_EQ(relay.holdSetpoint(0.0).action, HoldRelayAction::Suppress);
    EXPECT_EQ(relay.holdSetpoint(0.0).reason, "hold_not_locked");

    relay.observePose(Vec3{0.1, 0.2, 1.3}, 0.05);
    EXPECT_TRUE(relay.holdLocked());
    const HoldRelayDecision hold = relay.holdSetpoint(0.1);
    EXPECT_EQ(hold.action, HoldRelayAction::PublishHold);
    EXPECT_EQ(hold.reason, "hold_ready");
    EXPECT_NEAR(hold.position.x(), 0.1, 1e-12);
    EXPECT_NEAR(hold.position.y(), 0.2, 1e-12);
    EXPECT_NEAR(hold.position.z(), 1.3, 1e-12);

    // 位姿超时：不发布悬停点，避免以过期位姿继续控制。
    const HoldRelayDecision stale = relay.holdSetpoint(0.26);
    EXPECT_EQ(stale.action, HoldRelayAction::Suppress);
    EXPECT_EQ(stale.reason, "pose_stale");
    EXPECT_FALSE(relay.poseFresh(0.26));
    EXPECT_TRUE(relay.poseFresh(0.25));

    // 非有限或时间回退的位姿不更新悬停状态。
    relay.observePose(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 2.0}, 0.30);
    relay.observePose(Vec3{9.0, 9.0, 9.0}, 0.01);
    EXPECT_NEAR(relay.holdPosition()->x(), 0.1, 1e-12);
}

TEST(SitlHoldRelayTest, HandoffRequiresReadyTargetWithinDistanceAndFreshPose) {
    SitlHoldRelay relay;
    relay.observePose(Vec3{0.0, 0.0, 1.3}, 10.0);
    EXPECT_EQ(relay.onEgoTarget(false, Vec3{0.0, 0.0, 1.3}, 10.01).action,
              HoldRelayAction::Suppress);
    EXPECT_EQ(relay.onEgoTarget(false, Vec3{0.0, 0.0, 1.3}, 10.01).reason, "trajectory_not_ready");

    // 首点距离 0.6 m > 0.5 m：拒绝跳入已走过的 EGO 轨迹，保持悬停。
    const HoldRelayDecision tooFar = relay.onEgoTarget(true, Vec3{0.6, 0.0, 1.3}, 10.02);
    EXPECT_EQ(tooFar.action, HoldRelayAction::RejectHandoff);
    EXPECT_EQ(tooFar.reason, "handoff_distance_exceeded");
    EXPECT_FALSE(relay.forwarding());

    // 位姿超时后不得接管。
    const HoldRelayDecision stale = relay.onEgoTarget(true, Vec3{0.0, 0.0, 1.3}, 10.30);
    EXPECT_EQ(stale.action, HoldRelayAction::RejectHandoff);
    EXPECT_EQ(stale.reason, "pose_stale");

    // 边界：恰好等于接管距离允许；接管后锁定转发，后续远点/非 READY 仍透传。
    relay.observePose(Vec3{0.0, 0.0, 1.3}, 10.40);
    const HoldRelayDecision boundary = relay.onEgoTarget(true, Vec3{0.5, 0.0, 1.3}, 10.41);
    EXPECT_EQ(boundary.action, HoldRelayAction::Forward);
    EXPECT_EQ(boundary.reason, "handoff");
    EXPECT_TRUE(relay.forwarding());
    EXPECT_EQ(relay.holdSetpoint(10.42).action, HoldRelayAction::Suppress);
    EXPECT_EQ(relay.holdSetpoint(10.42).reason, "forwarding");
    const HoldRelayDecision later = relay.onEgoTarget(true, Vec3{5.0, 0.0, 1.3}, 10.43);
    EXPECT_EQ(later.action, HoldRelayAction::Forward);
    EXPECT_EQ(later.reason, "forwarding");
    const HoldRelayDecision notReady = relay.onEgoTarget(false, Vec3{5.0, 0.0, 1.3}, 10.44);
    EXPECT_EQ(notReady.action, HoldRelayAction::Forward);
    EXPECT_EQ(notReady.reason, "forwarding_non_ready_passthrough");

    relay.reset();
    EXPECT_FALSE(relay.holdLocked());
    EXPECT_FALSE(relay.forwarding());
    EXPECT_FALSE(relay.holdPosition().has_value());
}

TEST(SitlHoldRelayTest, HandoffHelperAndConfigValidation) {
    EXPECT_TRUE(sitlHandoffAllowed(Vec3{0.0, 0.0, 0.0}, Vec3{0.5, 0.0, 0.0}, 0.5));
    EXPECT_FALSE(sitlHandoffAllowed(Vec3{0.0, 0.0, 0.0}, Vec3{0.51, 0.0, 0.0}, 0.5));
    EXPECT_FALSE(sitlHandoffAllowed(Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, 0.0));
    EXPECT_FALSE(sitlHandoffAllowed(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
                                   Vec3{0.0, 0.0, 0.0}, 0.5));
    SitlHoldRelayConfig invalid;
    invalid.handoffMaxDistanceM = 0.0;
    EXPECT_THROW((SitlHoldRelay{invalid}), std::invalid_argument);
    invalid = SitlHoldRelayConfig{};
    invalid.poseTimeoutS = -1.0;
    EXPECT_THROW((SitlHoldRelay{invalid}), std::invalid_argument);
}

// ---------------------------------------------------------------- mavlink clock

struct FakeAutopilot {
    double bootMinusMonoS{-1600.0};
    double halfTripS{0.003};

    [[nodiscard]] std::pair<std::int64_t, std::int64_t> respond(std::int64_t ts1Echo,
                                                                 double t1MonoS) const {
        const double bootS = t1MonoS + halfTripS + bootMinusMonoS;
        return {static_cast<std::int64_t>(std::llround(bootS * 1.0e9)), ts1Echo};
    }
};

struct ExchangeResult {
    double bootS{0.0};
    MavlinkClockReason reason{MavlinkClockReason::None};
};

ExchangeResult exchange(MavlinkClockMapper& mapper, double t1MonoS, const FakeAutopilot& autopilot) {
    const std::int64_t ts1 = static_cast<std::int64_t>(std::llround(t1MonoS * 1.0e9));
    mapper.noteOutbound();
    const auto [tc1, echo] = autopilot.respond(ts1, t1MonoS);
    const double t3MonoS = t1MonoS + 2.0 * autopilot.halfTripS;
    const MavlinkClockReason reason = mapper.onTimesync(tc1, echo, t1MonoS, t3MonoS, ts1);
    return ExchangeResult{static_cast<double>(tc1) * 1.0e-9, reason};
}

MavlinkClockConfig clockConfig() {
    MavlinkClockConfig config;
    config.maxRttS = 0.02;
    config.syncTimeoutS = 1.0;
    config.maxDeviationS = 0.05;
    config.jumpConfirmSamples = 3;
    return config;
}

TEST(MavlinkClockMapperTest, OffsetConvergesAndMapsBootToMono) {
    MavlinkClockMapper mapper(clockConfig());
    const FakeAutopilot autopilot{-1600.0, 0.003};
    double t1 = 500.0;
    for (int index = 0; index < 20; ++index) {
        t1 += 0.5;
        const ExchangeResult result = exchange(mapper, t1, autopilot);
        ASSERT_EQ(result.reason, MavlinkClockReason::None);
        const auto [mapped, error] = mapper.mapBootToMono(
            static_cast<std::int64_t>(std::llround(result.bootS * 1.0e6)),
            t1 + 2.0 * autopilot.halfTripS);
        ASSERT_EQ(error, MavlinkClockReason::None);
        ASSERT_TRUE(mapped.has_value());
        EXPECT_NEAR(*mapped, t1 + autopilot.halfTripS, 5.0e-3);
    }
    ASSERT_TRUE(mapper.offsetS().has_value());
    EXPECT_NEAR(*mapper.offsetS(), -1600.0, 5.0e-3);
    EXPECT_LT(mapper.errorBoundS(), 0.01);
    EXPECT_TRUE(mapper.stats(t1).locked);
    EXPECT_EQ(mapper.stats(t1).state, "LOCKED");
    EXPECT_EQ(mapper.stats(t1).samplesAccepted, 20U);
    EXPECT_EQ(mapper.stats(t1).counters.outboundRequests, 20U);
}

TEST(MavlinkClockMapperTest, OffsetSignFollowsPx4BootMinusMonoConvention) {
    MavlinkClockMapper lateMapper(clockConfig());
    const ExchangeResult late = exchange(lateMapper, 10.0, FakeAutopilot{100.0, 0.004});
    ASSERT_EQ(late.reason, MavlinkClockReason::None);
    EXPECT_NEAR(*lateMapper.offsetS(), 100.0, 5.0e-3);
    EXPECT_NEAR(late.bootS, 110.004, 5.0e-3);
    const auto [mapped, error] = lateMapper.mapBootToMono(
        static_cast<std::int64_t>(std::llround(late.bootS * 1.0e6)), 10.008);
    ASSERT_EQ(error, MavlinkClockReason::None);
    EXPECT_NEAR(*mapped, 10.004, 5.0e-3);

    MavlinkClockMapper earlyMapper(clockConfig());
    const ExchangeResult early = exchange(earlyMapper, 10.0, FakeAutopilot{-100.0, 0.004});
    ASSERT_EQ(early.reason, MavlinkClockReason::None);
    EXPECT_NEAR(*earlyMapper.offsetS(), -100.0, 5.0e-3);
}

TEST(MavlinkClockMapperTest, Px4InitiatedRequestOnlyGivesUnpairedBaseline) {
    MavlinkClockMapper mapper(clockConfig());
    const MavlinkClockReason reason = mapper.onTimesync(0, 12345, 5.0, 5.1);
    EXPECT_EQ(reason, MavlinkClockReason::NoSample);
    EXPECT_FALSE(mapper.offsetS().has_value());
    const auto [valid, why] = mapper.mappingValid(5.1);
    EXPECT_FALSE(valid);
    EXPECT_EQ(why, MavlinkClockReason::Unpaired);
    const MavlinkClockStats stats = mapper.stats(5.1);
    EXPECT_EQ(stats.counters.ignoredPx4Requests, 1U);
    EXPECT_EQ(stats.invalidReason, MavlinkClockReason::Unpaired);
}

TEST(MavlinkClockMapperTest, RejectsHighRttEchoMismatchAndBadTimestamps) {
    const FakeAutopilot slow{0.0, 0.5};
    {
        MavlinkClockMapper mapper(clockConfig());
        const std::int64_t ts1 = 3000000000LL;
        const auto [tc1, echo] = slow.respond(ts1, 3.0);
        EXPECT_EQ(mapper.onTimesync(tc1, echo, 3.0, 4.0, ts1), MavlinkClockReason::HighRtt);
        EXPECT_FALSE(mapper.offsetS().has_value());
        EXPECT_EQ(mapper.stats(4.0).counters.rejectedHighRtt, 1U);
        EXPECT_FALSE(mapper.mappingValid(4.0).first);
    }
    {
        MavlinkClockMapper mapper(clockConfig());
        const std::int64_t ts1 = 20000000000LL;
        const auto [tc1, echo] = FakeAutopilot{0.0, 0.001}.respond(ts1, 20.0);
        EXPECT_EQ(mapper.onTimesync(tc1, ts1 + 999, 20.0, 20.002, ts1),
                  MavlinkClockReason::EchoMismatch);
        EXPECT_FALSE(mapper.offsetS().has_value());
        EXPECT_EQ(mapper.onTimesync(tc1, echo, 30.0, 30.002, ts1), MavlinkClockReason::EchoMismatch);
    }
    {
        MavlinkClockMapper mapper(clockConfig());
        const std::int64_t ts1 = 30000000000LL;
        const auto [tc1, echo] = FakeAutopilot{0.0, 0.001}.respond(ts1, 30.0);
        EXPECT_EQ(mapper.onTimesync(tc1, echo, 30.0, 29.0, ts1),
                  MavlinkClockReason::CompanionBackwards);
        EXPECT_EQ(mapper.stats(30.0).counters.rejectedBackwards, 1U);
        EXPECT_EQ(mapper.onTimesync(tc1, 0, 30.0, 30.002), MavlinkClockReason::NonPositive);
        EXPECT_EQ(mapper.stats(30.0).counters.rejectedNonPositive, 1U);
    }
}

TEST(MavlinkClockMapperTest, SyncTimeoutInvalidatesMappingWithoutFallback) {
    MavlinkClockMapper mapper(clockConfig());
    const FakeAutopilot autopilot{-100.0, 0.001};
    const ExchangeResult result = exchange(mapper, 40.0, autopilot);
    ASSERT_EQ(result.reason, MavlinkClockReason::None);
    const double t3 = 40.0 + 2.0 * autopilot.halfTripS;
    EXPECT_TRUE(mapper.mappingValid(t3 + 0.5).first);
    const auto [valid, why] = mapper.mappingValid(t3 + 1.2);
    EXPECT_FALSE(valid);
    EXPECT_EQ(why, MavlinkClockReason::Stale);
    const auto [mapped, error] = mapper.mapBootToMono(
        static_cast<std::int64_t>(std::llround(result.bootS * 1.0e6)), t3 + 1.2);
    EXPECT_FALSE(mapped.has_value());
    EXPECT_EQ(error, MavlinkClockReason::Stale);
}

TEST(MavlinkClockMapperTest, Px4RestartImmediateResetThenReconverges) {
    MavlinkClockMapper mapper(clockConfig());
    FakeAutopilot first{-5000.0, 0.001};
    double t1 = 100.0;
    ASSERT_EQ(exchange(mapper, t1, first).reason, MavlinkClockReason::None);
    EXPECT_TRUE(mapper.mappingValid(t1 + 0.002).first);

    // 飞控重启：启动时钟回到接近 0；偏移偏离远大于 restart_deviation_s -> 立即失效。
    FakeAutopilot restarted{-3.0, 0.001};
    const double t1b = t1 + 0.5;
    ASSERT_EQ(exchange(mapper, t1b, restarted).reason, MavlinkClockReason::Deviation);
    MavlinkClockStats stats = mapper.stats(t1b + 0.002);
    EXPECT_EQ(stats.counters.immediateResets, 1U);
    EXPECT_FALSE(mapper.mappingValid(t1b + 0.002).first);
    EXPECT_GE(mapper.resetEpoch(), 1U);

    // 重启后重新收敛。
    double t1c = t1b;
    for (int index = 0; index < 10; ++index) {
        t1c += 0.5;
        ASSERT_EQ(exchange(mapper, t1c, restarted).reason, MavlinkClockReason::None)
            << "iteration=" << index;
    }
    EXPECT_TRUE(mapper.mappingValid(t1c + 0.002).first);
    EXPECT_NEAR(*mapper.offsetS(), -3.0, 5.0e-3);
    stats = mapper.stats(t1c + 0.002);
    EXPECT_EQ(stats.counters.immediateResets, 1U);
    EXPECT_GE(stats.samplesAccepted, 5U);
}

TEST(MavlinkClockMapperTest, SmallOffsetJumpNeedsConsecutiveConfirmation) {
    MavlinkClockMapper mapper(clockConfig());
    FakeAutopilot good{-10.0, 0.001};
    double t1 = 200.0;
    for (int index = 0; index < 5; ++index) {
        t1 += 0.5;
        ASSERT_EQ(exchange(mapper, t1, good).reason, MavlinkClockReason::None);
    }
    const double lockedOffset = *mapper.offsetS();
    ASSERT_NEAR(lockedOffset, -10.0, 5.0e-3);

    // 偏移跳变 0.5 s：超过 max_deviation_s(0.05) 但小于 restart_deviation_s(1.0)。
    FakeAutopilot bad{-9.5, 0.001};
    for (int index = 0; index < 2; ++index) {
        t1 += 0.5;
        ASSERT_EQ(exchange(mapper, t1, bad).reason, MavlinkClockReason::Deviation);
    }
    EXPECT_NEAR(*mapper.offsetS(), lockedOffset, 1.0e-9) << "单次/两次偏离不应立即重置";
    t1 += 0.5;
    ASSERT_EQ(exchange(mapper, t1, bad).reason, MavlinkClockReason::Deviation);
    EXPECT_FALSE(mapper.offsetS().has_value());
    const auto [valid, why] = mapper.mappingValid(t1 + 0.002);
    EXPECT_FALSE(valid);
    EXPECT_EQ(why, MavlinkClockReason::JumpReset);

    for (int index = 0; index < 10; ++index) {
        t1 += 0.5;
        ASSERT_EQ(exchange(mapper, t1, bad).reason, MavlinkClockReason::None);
    }
    EXPECT_TRUE(mapper.mappingValid(t1 + 0.002).first);
    EXPECT_NEAR(*mapper.offsetS(), -9.5, 5.0e-3);
}

TEST(MavlinkClockMapperTest, StatsExposeDiagnosticsAndInvalidConfigRejected) {
    MavlinkClockMapper mapper(clockConfig());
    FakeAutopilot autopilot{-1.0, 0.002};
    double t1 = 1.0;
    for (int index = 0; index < 4; ++index) {
        t1 += 0.5;
        ASSERT_EQ(exchange(mapper, t1, autopilot).reason, MavlinkClockReason::None);
    }
    const MavlinkClockStats stats = mapper.stats(t1 + 0.002);
    EXPECT_TRUE(stats.locked);
    EXPECT_EQ(stats.state, "LOCKED");
    EXPECT_EQ(stats.samplesAccepted, 4U);
    EXPECT_FALSE(stats.converged);  // 默认 converge_samples=5
    EXPECT_TRUE(stats.offsetS.has_value());
    EXPECT_TRUE(stats.rttLastS.has_value());
    EXPECT_TRUE(stats.rttMedianS.has_value());
    EXPECT_GE(*stats.rttMedianS, 0.0);
    EXPECT_LT(*stats.rttMedianS, 0.02);
    EXPECT_TRUE(stats.sampleAgeS.has_value());
    EXPECT_EQ(stats.counters.samplesReceived, 4U);
    EXPECT_EQ(stats.counters.samplesAccepted, 4U);
    EXPECT_EQ(stats.lastReason, std::nullopt);

    MavlinkClockConfig invalid;
    invalid.ewmaAlpha = 1.5;
    EXPECT_THROW((MavlinkClockMapper{invalid}), std::invalid_argument);
    invalid = MavlinkClockConfig{};
    invalid.rttWindow = 1;
    EXPECT_THROW((MavlinkClockMapper{invalid}), std::invalid_argument);
    invalid = MavlinkClockConfig{};
    invalid.restartDeviationS = 0.01;
    invalid.maxDeviationS = 0.05;
    EXPECT_THROW((MavlinkClockMapper{invalid}), std::invalid_argument);
}

// ---------------------------------------------------------------- sih params / launch constraints

TEST(SihParamsTest, BuildsParamAssignmentsAndFixesOffboardLossTimeout) {
    SihParamConfig config;
    std::vector<SihParamAssignment> assignments;
    ASSERT_TRUE(buildSihParamAssignments(config, assignments).isOk());
    ASSERT_EQ(assignments.size(), 3U);
    EXPECT_EQ(assignments[0].name, "MIS_TAKEOFF_ALT");
    EXPECT_EQ(assignments[0].value, "1.5");
    EXPECT_EQ(assignments[1].name, "COM_OBL_RC_ACT");
    EXPECT_EQ(assignments[1].value, "4");
    EXPECT_EQ(assignments[2].name, "COM_OF_LOSS_T");
    EXPECT_EQ(assignments[2].value, "1.0");
    EXPECT_DOUBLE_EQ(kSihOffboardLossTimeoutS, 1.0);

    config.offboardLossAction = OffboardLossAction::Rtl;
    config.takeoffParamName = "MIS_TAKEOFF_ALT";
    config.takeoffAltitudeAglM = 2.0;
    ASSERT_TRUE(buildSihParamAssignments(config, assignments).isOk());
    EXPECT_EQ(assignments[0].value, "2.0");
    EXPECT_EQ(assignments[1].value, "3");
}

TEST(SihParamsTest, RejectsInvalidParamConfigAndFormatsValues) {
    SihParamConfig config;
    config.takeoffParamName = "bad name";
    EXPECT_FALSE(validateSihParamConfig(config).isOk());
    config.takeoffParamName = "";
    EXPECT_FALSE(validateSihParamConfig(config).isOk());
    config.takeoffParamName = "mis_takeoff";
    EXPECT_FALSE(validateSihParamConfig(config).isOk());
    config = SihParamConfig{};
    config.takeoffAltitudeAglM = 0.0;
    EXPECT_FALSE(validateSihParamConfig(config).isOk());
    config.takeoffAltitudeAglM = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(validateSihParamConfig(config).isOk());
    std::vector<SihParamAssignment> assignments;
    EXPECT_FALSE(buildSihParamAssignments(config, assignments).isOk());
    EXPECT_TRUE(assignments.empty());

    EXPECT_EQ(formatSihValue(1.5), "1.5");
    EXPECT_EQ(formatSihValue(1.0), "1.0");
    EXPECT_EQ(formatSihValue(0.25), "0.25");
}

TEST(SihParamsTest, InstanceSpeedAndLoopbackConstraints) {
    EXPECT_TRUE(validateSihInstance(0).isOk());
    for (int instance : {3, 4, 5, 6, 7, 8}) {
        EXPECT_TRUE(validateSihInstance(instance).isOk()) << instance;
    }
    EXPECT_FALSE(validateSihInstance(1).isOk());
    EXPECT_FALSE(validateSihInstance(2).isOk());
    EXPECT_FALSE(validateSihInstance(9).isOk());
    EXPECT_FALSE(validateSihInstance(-1).isOk());
    EXPECT_TRUE(validateSitlInstance(0).isOk());
    EXPECT_FALSE(validateSitlInstance(1).isOk());

    EXPECT_TRUE(validateSimSpeedFactor(0.2).isOk());
    EXPECT_TRUE(validateSimSpeedFactor(1.0).isOk());
    EXPECT_TRUE(validateSimSpeedFactor(4.0).isOk());
    EXPECT_FALSE(validateSimSpeedFactor(0.19).isOk());
    EXPECT_FALSE(validateSimSpeedFactor(4.01).isOk());
    EXPECT_FALSE(validateSimSpeedFactor(std::numeric_limits<double>::quiet_NaN()).isOk());

    EXPECT_EQ(defaultFcuUrlForInstance(0), "udp://127.0.0.1:14540@127.0.0.1:14580");
    EXPECT_EQ(defaultFcuUrlForInstance(3), "udp://127.0.0.1:14543@127.0.0.1:14583");
    EXPECT_EQ(mavlinkEndpointForInstance(8).localPort, 14548);
    EXPECT_EQ(mavlinkEndpointForInstance(8).remotePort, 14588);

    EXPECT_TRUE(validateLoopbackFcuUrl("udp://127.0.0.1:14540@127.0.0.1:14580").isOk());
    EXPECT_TRUE(validateLoopbackFcuUrl("udp://localhost:14540@localhost:14580").isOk());
    EXPECT_TRUE(validateLoopbackFcuUrl("udp://[::1]:14540@[::1]:14580").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("udp://192.168.1.10:14540@127.0.0.1:14580").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("udp://127.0.0.1:14540@10.0.0.2:14580").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("serial:///dev/ttyACM0").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("udp://127.0.0.1:0@127.0.0.1:14580").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("udp://127.0.0.1:14540").isOk());
    EXPECT_FALSE(validateLoopbackFcuUrl("").isOk());
}

TEST(SihParamsTest, LaunchConstraintsBindInstancePortsAndTestOnlyEnvironments) {
    SitlLaunchConstraints sih;
    sih.environment = Environment::Sih;
    sih.px4Instance = 3;
    sih.fcuUrl = defaultFcuUrlForInstance(3);
    sih.rosDomainId = 194;
    sih.truthSourceRequested = true;
    EXPECT_TRUE(validateSitlLaunchConstraints(sih).isOk());

    sih.fcuUrl = defaultFcuUrlForInstance(0);
    EXPECT_EQ(validateSitlLaunchConstraints(sih).message(),
              "fcu_url_port_mismatch:expected_local=14543:expected_remote=14583");
    sih.fcuUrl = "udp://192.168.1.10:14543@127.0.0.1:14583";
    EXPECT_FALSE(validateSitlLaunchConstraints(sih).isOk());
    sih.fcuUrl = defaultFcuUrlForInstance(3);
    sih.rosDomainId = 233;
    EXPECT_FALSE(validateSitlLaunchConstraints(sih).isOk());
    sih.rosDomainId = 194;
    sih.speedFactor = 4.1;
    EXPECT_FALSE(validateSitlLaunchConstraints(sih).isOk());

    SitlLaunchConstraints sitl;
    sitl.environment = Environment::Sitl;
    sitl.px4Instance = 0;
    sitl.fcuUrl = "";  // 空表示按实例推导
    EXPECT_TRUE(validateSitlLaunchConstraints(sitl).isOk());
    sitl.px4Instance = 3;
    EXPECT_FALSE(validateSitlLaunchConstraints(sitl).isOk());
    sitl.px4Instance = 0;
    sitl.environment = Environment::RealHardware;
    EXPECT_EQ(validateSitlLaunchConstraints(sitl).message(),
              "sitl_launch_environment_must_be_sitl_or_sih");
}

}  // namespace
}  // namespace boomBirds::sitl
