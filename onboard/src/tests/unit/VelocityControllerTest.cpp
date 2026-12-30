#include <cmath>
#include <iostream>
#include <string>

#include "flight/VelocityController.hpp"

using namespace boomBirds;

namespace {
int failures = 0;

#define CHECK(condition)                                                                     \
    do {                                                                                     \
        if (!(condition)) {                                                                  \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: " #condition "\n";   \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                             \
    do {                                                                                     \
        const double a_ = static_cast<double>(actual);                                        \
        const double e_ = static_cast<double>(expected);                                      \
        if (!(std::abs(a_ - e_) <= (tolerance))) {                                            \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK_NEAR failed: " #actual       \
                      << "=" << a_ << " expected " << e_ << "\n";                            \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

VehicleTelemetry makeTelemetry(double stamp, const Quaternion& attitude = Quaternion::Identity(),
                               bool armed = false) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = at(stamp);
    telemetry.attitudeBodyFluToWorldEnu = attitude;
    telemetry.armed = armed;
    telemetry.linkConnected = true;
    return telemetry;
}

NavigationState makeNavigation(double stamp, const Vec3& position = Vec3::Zero(),
                               const Vec3& velocity = Vec3::Zero(),
                               const Quaternion& attitude = Quaternion::Identity(),
                               std::uint64_t epoch = 0, std::uint64_t frameResetEpoch = 0) {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = at(stamp);
    navigation.header.epoch = epoch;
    navigation.positionEnuM = position;
    navigation.velocityEnuMps = velocity;
    navigation.attitudeBodyFluToWorldEnu = attitude;
    navigation.frameResetEpoch = frameResetEpoch;
    return navigation;
}

Status observeOnce(VelocityController& controller, double stamp, const Vec3& position = Vec3::Zero(),
                   const Vec3& velocity = Vec3::Zero(), const Quaternion& navAttitude = Quaternion::Identity(),
                   const Quaternion& telemetryAttitude = Quaternion::Identity(), bool armed = false,
                   std::uint64_t epoch = 0, std::uint64_t frameResetEpoch = 0) {
    return controller.observe(
        makeNavigation(stamp, position, velocity, navAttitude, epoch, frameResetEpoch),
        makeTelemetry(stamp, telemetryAttitude, armed), at(stamp));
}

bool alignController(VelocityController& controller, double start = 1.0, int samples = 10,
                     const Quaternion& navAttitude = Quaternion::Identity(),
                     const Quaternion& telemetryAttitude = Quaternion::Identity()) {
    bool ok = true;
    for (int i = 0; i < samples; ++i) {
        const Status status = observeOnce(controller, start + 0.02 * i, Vec3::Zero(), Vec3::Zero(),
                                          navAttitude, telemetryAttitude, false);
        if (!status.isOk()) {
            std::cerr << "align failed at sample " << i << ": " << status.message() << "\n";
            ok = false;
        }
    }
    return ok;
}

VelocityController alignedController(config::VelocityControllerConfig config = {}) {
    VelocityController controller(config);
    CHECK(alignController(controller));
    CHECK(controller.alignmentReady());
    return controller;
}

MissionReference makeDesired(const Vec3& position = Vec3::Zero(), const Vec3& velocity = Vec3::Zero(),
                             const Vec3& acceleration = Vec3::Zero()) {
    MissionReference desired;
    desired.header.valid = true;
    desired.targetPositionEnuM = position;
    desired.targetVelocityEnuMps = velocity;
    desired.targetAccelerationEnuMps2 = acceleration;
    desired.yawEnuRad = 0.0;
    desired.yawRateRadps = 0.0;
    desired.yawRequired = true;
    desired.maxCommandSpeedMps = 0.0;
    return desired;
}

VelocityCommandResult computeAt(VelocityController& controller, double now,
                                const Vec3& currentPosition = Vec3::Zero(),
                                const Vec3& currentVelocity = Vec3::Zero(),
                                const Quaternion& navAttitude = Quaternion::Identity(),
                                const MissionReference& desired = makeDesired(Vec3{1.0, 0.0, 0.0}),
                                std::uint64_t sessionId = 5, std::uint32_t producerId = 7,
                                double validitySeconds = 0.1) {
    NavigationState navigation = makeNavigation(now, currentPosition, currentVelocity, navAttitude);
    VehicleTelemetry telemetry = makeTelemetry(now);
    return controller.compute(desired, navigation, telemetry, at(now), sessionId, producerId,
                              seconds(validitySeconds));
}

void testObserveAlignment() {
    {
        VelocityController controller;
        CHECK(!controller.alignmentReady());
        CHECK(!controller.alignmentOffsetRad().has_value());
        CHECK(controller.latchedReason().empty());
        for (int i = 0; i < 9; ++i) {
            CHECK(observeOnce(controller, 1.0 + 0.02 * i).isOk());
            CHECK(!controller.alignmentReady());
        }
        CHECK(observeOnce(controller, 1.18).isOk());
        CHECK(controller.alignmentReady());
        CHECK(controller.alignmentOffsetRad().has_value());
        CHECK_NEAR(*controller.alignmentOffsetRad(), 0.0, 1e-12);
    }
    {
        // Yaw offset is extracted from relative (PX4 ENU) vs VIO world attitude.
        VelocityController controller;
        CHECK(alignController(controller, 1.0, 10, Quaternion::Identity(), rotationFromYaw(0.5)));
        CHECK(controller.alignmentReady());
        CHECK_NEAR(*controller.alignmentOffsetRad(), 0.5, 1e-9);
    }
    {
        // Armed samples cannot complete alignment; disarming allows the next sample to finish.
        VelocityController controller;
        for (int i = 0; i < 9; ++i) {
            CHECK(observeOnce(controller, 1.0 + 0.02 * i).isOk());
        }
        const Status armed = observeOnce(controller, 1.18, Vec3::Zero(), Vec3::Zero(),
                                         Quaternion::Identity(), Quaternion::Identity(), true);
        CHECK(!armed.isOk());
        CHECK(armed.message() == "alignment_requires_disarmed_samples");
        CHECK(!controller.alignmentReady());
        CHECK(controller.latchedReason().empty());
        CHECK(observeOnce(controller, 1.20).isOk());
        CHECK(controller.alignmentReady());
    }
    {
        // Moving samples reset the consecutive counter; stable speed equal to threshold is allowed.
        VelocityController controller;
        for (int i = 0; i < 9; ++i) {
            CHECK(observeOnce(controller, 1.0 + 0.02 * i).isOk());
        }
        const Status moving = observeOnce(controller, 1.18, Vec3::Zero(), Vec3{0.16, 0.0, 0.0});
        CHECK(!moving.isOk());
        CHECK(moving.message() == "alignment_requires_stationary_samples");
        CHECK(!controller.alignmentReady());
        for (int i = 0; i < 9; ++i) {
            CHECK(observeOnce(controller, 1.20 + 0.02 * i, Vec3::Zero(), Vec3{0.15, 0.0, 0.0}).isOk());
            CHECK(!controller.alignmentReady());
        }
        CHECK(observeOnce(controller, 1.38, Vec3::Zero(), Vec3{0.15, 0.0, 0.0}).isOk());
        CHECK(controller.alignmentReady());
    }
    {
        // Candidate drifting beyond tolerance restarts consecutive samples.
        VelocityController fresh;
        for (int i = 0; i < 5; ++i) {
            CHECK(observeOnce(fresh, 1.0 + 0.02 * i, Vec3::Zero(), Vec3::Zero(),
                              Quaternion::Identity(), rotationFromYaw(0.0)).isOk());
            CHECK(!fresh.alignmentReady());
        }
        for (int i = 0; i < 9; ++i) {
            CHECK(observeOnce(fresh, 1.10 + 0.02 * i, Vec3::Zero(), Vec3::Zero(),
                              Quaternion::Identity(), rotationFromYaw(0.10)).isOk());
            CHECK(!fresh.alignmentReady());
        }
        CHECK(observeOnce(fresh, 1.28, Vec3::Zero(), Vec3::Zero(),
                          Quaternion::Identity(), rotationFromYaw(0.10)).isOk());
        CHECK(fresh.alignmentReady());
        CHECK_NEAR(*fresh.alignmentOffsetRad(), 0.10, 1e-9);
    }
}

void testObserveInvalidations() {
    {
        // Non-increasing time latches vio_clock_reset; subsequent observe fails.
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(!observeOnce(controller, 1.18).isOk());
        CHECK(controller.latchedReason() == "vio_clock_reset");
        CHECK(!controller.alignmentReady());
        CHECK(!controller.alignmentOffsetRad().has_value());
        const Status next = observeOnce(controller, 1.20);
        CHECK(!next.isOk());
        CHECK(next.message() == "vio_clock_reset");
    }
    {
        // Frozen-reference staleness: a gap above the legacy 2*pose_timeout (0.4 s) latches.
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(observeOnce(controller, 1.58).isOk());  // exactly 0.4 s is still accepted
        CHECK(controller.alignmentReady());
        CHECK(!observeOnce(controller, 1.99).isOk());  // 0.41 s gap
        CHECK(controller.latchedReason() == "vio_gap_reference_invalid");
        CHECK(!controller.alignmentReady());
        const Status afterGap = observeOnce(controller, 2.01);
        CHECK(!afterGap.isOk());
        CHECK(afterGap.message() == "vio_gap_reference_invalid");
    }
    {
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(!observeOnce(controller, 1.20, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                           Quaternion::Identity(), false, 1).isOk());
        CHECK(controller.latchedReason() == "vio_epoch_changed");
        const Status next = observeOnce(controller, 1.22, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                                        Quaternion::Identity(), false, 1);
        CHECK(!next.isOk());
        CHECK(next.message() == "vio_epoch_changed");
    }
    {
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(!observeOnce(controller, 1.20, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                           Quaternion::Identity(), false, 0, 1).isOk());
        CHECK(controller.latchedReason() == "vio_epoch_changed");
    }
    {
        // Position jump threshold = maxVelocity*dt + resetMargin = 2.0*0.02 + 0.2 = 0.24 m.
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(observeOnce(controller, 1.20, Vec3{0.239, 0.0, 0.0}).isOk());
        VelocityController jumped;
        CHECK(alignController(jumped));
        CHECK(!observeOnce(jumped, 1.20, Vec3{0.25, 0.0, 0.0}).isOk());
        CHECK(jumped.latchedReason() == "vio_position_reset");
        CHECK(!observeOnce(jumped, 1.22, Vec3{0.25, 0.0, 0.0}).isOk());
        CHECK(jumped.latchedReason() == "vio_position_reset");
    }
    {
        // Frozen reference drift latches attitude_reference_reset.
        VelocityController controller;
        CHECK(alignController(controller));
        CHECK(!observeOnce(controller, 1.20, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                           rotationFromYaw(0.10)).isOk());
        CHECK(controller.latchedReason() == "attitude_reference_reset");
        CHECK(!observeOnce(controller, 1.22, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                           rotationFromYaw(0.10)).isOk());
        CHECK(controller.latchedReason() == "attitude_reference_reset");
    }
    {
        // Relative tilt above alignmentTiltRad latches body_axes_or_gravity_mismatch.
        VelocityController controller;
        CHECK(alignController(controller));
        const Quaternion tilted{Eigen::AngleAxisd{0.6, Vec3::UnitX()}};
        CHECK(!observeOnce(controller, 1.20, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(),
                           tilted).isOk());
        CHECK(controller.latchedReason() == "body_axes_or_gravity_mismatch");
        CHECK(!observeOnce(controller, 1.22).isOk());
    }
    {
        // Velocity over the feedback limit rejects that sample but does not latch.
        VelocityController controller;
        CHECK(alignController(controller));
        const Status fast = observeOnce(controller, 1.20, Vec3::Zero(), Vec3{2.1, 0.0, 0.0});
        CHECK(!fast.isOk());
        CHECK(fast.message() == "vio_velocity_limit");
        CHECK(controller.latchedReason().empty());
        CHECK(controller.alignmentReady());
        CHECK(observeOnce(controller, 1.22).isOk());
    }
    {
        // Input validation failures do not latch and do not advance the time baseline.
        VelocityController controller;
        CHECK(alignController(controller));
        NavigationState bad = makeNavigation(1.20, Vec3{std::nan(""), 0.0, 0.0});
        const Status nonFinite = controller.observe(bad, makeTelemetry(1.20), at(1.20));
        CHECK(!nonFinite.isOk());
        CHECK(nonFinite.message() == "non_finite_or_wrong_shape");
        CHECK(controller.latchedReason().empty());
        CHECK(observeOnce(controller, 1.20).isOk());
    }
    {
        VelocityController controller;
        CHECK(alignController(controller));
        NavigationState bad = makeNavigation(1.20);
        bad.attitudeBodyFluToWorldEnu = Quaternion{0.0, 0.0, 0.0, 0.0};
        const Status quat = controller.observe(bad, makeTelemetry(1.20), at(1.20));
        CHECK(!quat.isOk());
        CHECK(quat.message() == "quaternion_not_unit");
        CHECK(controller.latchedReason().empty());
    }
    {
        VelocityController controller;
        CHECK(alignController(controller));
        NavigationState negative = makeNavigation(-1.0);
        const Status stamp = controller.observe(negative, makeTelemetry(-1.0), at(0.0));
        CHECK(!stamp.isOk());
        CHECK(stamp.message() == "vio_stamp_invalid");
        CHECK(controller.latchedReason().empty());
    }
    {
        VelocityController controller;
        CHECK(alignController(controller));
        controller.invalidate("manual_reset");
        CHECK(!controller.alignmentReady());
        CHECK(!controller.alignmentOffsetRad().has_value());
        const Status next = observeOnce(controller, 1.20);
        CHECK(!next.isOk());
        CHECK(next.message() == "manual_reset");
        const VelocityCommandResult result = computeAt(controller, 2.0);
        CHECK(!result.valid);
        CHECK(result.reason == "manual_reset");
    }
}

void testComputeConverges() {
    VelocityController controller = alignedController();
    double now = 2.0;
    Vec3 previous = Vec3::Zero();
    std::uint64_t expectedSequence = 1;
    VelocityCommandResult result;
    for (int i = 0; i < 100; ++i) {
        result = computeAt(controller, now);
        CHECK(result.valid);
        CHECK(result.reason.empty());
        if (!result.valid) {
            break;
        }
        const Vec3 current = result.command.velocityEnuMps;
        CHECK(current.norm() <= 0.3 + 1e-9);
        CHECK((current - previous).norm() <= 0.3 * 0.02 + 1e-9);
        CHECK(result.command.header.valid);
        CHECK(std::abs(result.command.header.sampleTime.seconds() - now) < 1e-12);
        CHECK(result.command.header.sequence == expectedSequence);
        ++expectedSequence;
        CHECK(result.command.header.sessionId == 5);
        CHECK(result.command.header.sourceId == 7);
        CHECK(result.command.producerId == 7);
        CHECK(result.command.purpose == CommandPurpose::Flight);
        CHECK(result.command.yawRequired);
        CHECK(std::abs(result.command.validUntil.seconds() - (now + 0.1)) < 1e-9);
        CHECK(result.command.accelerationEnuMps2.isZero(1e-12));
        previous = current;
        now += 0.02;
    }
    CHECK(result.valid);
    CHECK_NEAR(result.command.velocityEnuMps.x(), 0.3, 1e-9);
    CHECK_NEAR(result.command.velocityEnuMps.y(), 0.0, 1e-12);
    CHECK_NEAR(result.command.velocityEnuMps.z(), 0.0, 1e-12);
    CHECK(result.command.header.sequence == 100);
}

void testComputeFeedbackAndYaw() {
    VelocityController controller = alignedController();
    MissionReference desired = makeDesired(Vec3{0.05, 0.0, 0.0});
    VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3{0.2, 0.0, 0.0},
                                             Quaternion::Identity(), desired);
    CHECK(result.valid);
    CHECK(result.command.velocityEnuMps.x() < 0.0);
    CHECK_NEAR(result.command.velocityEnuMps.x(), -0.006, 1e-9);

    VelocityController yawController = alignedController();
    MissionReference yawDesired = makeDesired(Vec3::Zero(), Vec3{0.05, 0.0, 0.0});
    yawDesired.yawEnuRad = 0.42;
    yawDesired.yawRateRadps = 0.15;
    yawDesired.yawRequired = false;
    result = computeAt(yawController, 2.0, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(), yawDesired,
                       123, 9, 0.1);
    CHECK(result.valid);
    CHECK_NEAR(result.command.yawEnuRad, 0.42, 1e-12);
    CHECK_NEAR(result.command.yawRateRadps, 0.15, 1e-12);
    CHECK(!result.command.yawRequired);
    CHECK(result.command.header.sessionId == 123);
    CHECK(result.command.producerId == 9);
    CHECK(result.command.header.sourceId == 9);
    CHECK_NEAR(result.command.vioToPx4YawOffsetRad, 0.0, 1e-12);

    // A non-zero frozen alignment offset is carried in the command unchanged.
    VelocityController offsetController;
    CHECK(alignController(offsetController, 1.0, 10, Quaternion::Identity(), rotationFromYaw(0.5)));
    CHECK(offsetController.alignmentReady());
    const VelocityCommandResult offsetResult = computeAt(offsetController, 2.0);
    CHECK(offsetResult.valid);
    CHECK_NEAR(offsetResult.command.vioToPx4YawOffsetRad, 0.5, 1e-9);
}

void testComputeLimitsDoNotAdvance() {
    const Vec3 limitTarget{1.05, 0.0, 0.0};
    {
        VelocityController controller = alignedController();
        CHECK(computeAt(controller, 2.0).valid);
        const VelocityCommandResult rejected = computeAt(controller, 2.02, Vec3::Zero(), Vec3::Zero(),
                                                         Quaternion::Identity(), makeDesired(limitTarget));
        CHECK(!rejected.valid);
        CHECK(rejected.reason == "velocity_command_limits");
        const VelocityCommandResult next = computeAt(controller, 2.04);
        CHECK(next.valid);
        // Last successful output was at 2.0; failed call must not advance outputAt_/slope.
        CHECK_NEAR(next.command.velocityEnuMps.x(), 0.006 + 0.3 * 0.04, 1e-9);
        CHECK(next.command.header.sequence == 2);
    }
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3{0.31, 0.0, 0.0});
        VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                 Quaternion::Identity(), desired);
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_limits");
        desired.targetVelocityEnuMps = Vec3{0.3, 0.0, 0.0};
        result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(), desired);
        CHECK(result.valid);  // limit epsilon
    }
    {
        VelocityController controller = alignedController();
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(),
                                                       Vec3{2.01, 0.0, 0.0});
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_limits");
    }
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3::Zero(), Vec3{0.31, 0.0, 0.0});
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_limits");
    }
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired();
        desired.yawEnuRad = std::nan("");
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_non_finite");
    }
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3::Zero());
        desired.targetPositionEnuM = Vec3{std::nan(""), 0.0, 0.0};
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_non_finite");
    }
    {
        VelocityController controller = alignedController();
        NavigationState badNav = makeNavigation(2.0, Vec3{std::nan(""), 0.0, 0.0});
        const VelocityCommandResult result = controller.compute(
            makeDesired(), badNav, makeTelemetry(2.0), at(2.0), 5, 7, milliseconds(100));
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_non_finite");
    }
}

void testMissionSpeedCap() {
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3{0.11, 0.0, 0.0});
        desired.maxCommandSpeedMps = 0.1;
        const VelocityCommandResult rejected = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                         Quaternion::Identity(), desired);
        CHECK(!rejected.valid);
        CHECK(rejected.reason == "velocity_command_limits");
    }
    {
        // Mission cap clamps the command below the configured 0.3 m/s limit.
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3{1.0, 0.0, 0.0});
        desired.maxCommandSpeedMps = 0.1;
        double now = 2.0;
        VelocityCommandResult result;
        for (int i = 0; i < 60; ++i) {
            result = computeAt(controller, now, Vec3::Zero(), Vec3::Zero(), Quaternion::Identity(), desired);
            CHECK(result.valid);
            if (!result.valid) {
                break;
            }
            CHECK(result.command.velocityEnuMps.norm() <= 0.1 + 1e-9);
            now += 0.02;
        }
        CHECK(result.valid);
        CHECK_NEAR(result.command.velocityEnuMps.x(), 0.1, 1e-9);
    }
    {
        // Mission cap zero keeps old behavior (configured 0.3 m/s).
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3{0.25, 0.0, 0.0});
        desired.maxCommandSpeedMps = 0.0;
        double now = 2.0;
        VelocityCommandResult result;
        for (int i = 0; i < 100; ++i) {
            result = computeAt(controller, now, Vec3::Zero(), Vec3{0.25, 0.0, 0.0},
                               Quaternion::Identity(), desired);
            CHECK(result.valid);
            if (!result.valid) {
                break;
            }
            CHECK(result.command.velocityEnuMps.norm() <= 0.3 + 1e-9);
            now += 0.02;
        }
        CHECK(result.valid);
        CHECK_NEAR(result.command.velocityEnuMps.x(), 0.25, 1e-9);
    }
    {
        // A mission cap above the controller cap still resolves to min(config, mission) = 0.3.
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3{0.31, 0.0, 0.0});
        desired.maxCommandSpeedMps = 1.0;
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_command_limits");
    }
    {
        // Negative mission cap is treated as 0 (use configured limit), matching stated formula.
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3{0.25, 0.0, 0.0});
        desired.maxCommandSpeedMps = -1.0;
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(result.valid);
    }
}

void testGapFirstFrameAndValidity() {
    VelocityController controller = alignedController();
    VelocityCommandResult first = computeAt(controller, 2.0);
    CHECK(first.valid);
    CHECK_NEAR(first.command.velocityEnuMps.x(), 0.006, 1e-9);
    const VelocityCommandResult second = computeAt(controller, 2.02);
    CHECK(second.valid);
    CHECK_NEAR(second.command.velocityEnuMps.x(), 0.012, 1e-9);
    const VelocityCommandResult gap = computeAt(controller, 2.60);
    CHECK(!gap.valid);
    CHECK(gap.reason == "velocity_output_gap_or_reset");
    const VelocityCommandResult afterGap = computeAt(controller, 2.62);
    CHECK(afterGap.valid);
    CHECK_NEAR(afterGap.command.velocityEnuMps.x(), 0.006, 1e-9);  // slope cleared, first frame dt
    CHECK(afterGap.command.header.sequence == 3);  // failed gap did not consume a sequence

    const VelocityCommandResult nonIncreasing = computeAt(controller, 2.62);  // dt == 0
    CHECK(!nonIncreasing.valid);
    CHECK(nonIncreasing.reason == "velocity_output_gap_or_reset");
    const VelocityCommandResult afterReset = computeAt(controller, 2.64);
    CHECK(afterReset.valid);
    CHECK_NEAR(afterReset.command.velocityEnuMps.x(), 0.006, 1e-9);
    CHECK(afterReset.command.header.sequence == 4);

    VelocityController validityController = alignedController();
    MissionReference desired = makeDesired();
    VelocityCommandResult invalidValidity = validityController.compute(
        desired, makeNavigation(2.0), makeTelemetry(2.0), at(2.0), 5, 7, ZERO_DURATION);
    CHECK(!invalidValidity.valid);
    CHECK(invalidValidity.reason == "velocity_command_validity");
    invalidValidity = validityController.compute(desired, makeNavigation(2.0), makeTelemetry(2.0),
                                                 at(2.0), 5, 7, milliseconds(-1));
    CHECK(!invalidValidity.valid);
    CHECK(invalidValidity.reason == "velocity_command_validity");
    // Validity failures must not consume first-frame output state; next valid call starts at 0.006.
    const VelocityCommandResult valid = computeAt(validityController, 2.0);
    CHECK(valid.valid);
    CHECK_NEAR(valid.command.velocityEnuMps.x(), 0.006, 1e-9);
    CHECK(valid.command.header.sequence == 1);

    VelocityController clk = alignedController();
    const VelocityCommandResult negativeNow = clk.compute(makeDesired(), makeNavigation(0.0),
                                                          makeTelemetry(0.0),
                                                          RuntimeTime::fromNanoseconds(-1), 5, 7,
                                                          milliseconds(100));
    CHECK(!negativeNow.valid);
    CHECK(negativeNow.reason == "velocity_command_clock");
}

void testFeedforwardAndTilt() {
    {
        VelocityController controller = alignedController();
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3::Zero(), Vec3{0.1, 0.0, 0.0});
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(result.valid);
        CHECK(result.command.accelerationEnuMps2.isZero(1e-12));
    }
    {
        config::VelocityControllerConfig config;
        config.accelerationFeedforward = true;
        VelocityController controller = alignedController(config);
        MissionReference desired = makeDesired(Vec3::Zero(), Vec3::Zero(), Vec3{0.1, 0.0, 0.0});
        const VelocityCommandResult result = computeAt(controller, 2.0, Vec3::Zero(), Vec3::Zero(),
                                                       Quaternion::Identity(), desired);
        CHECK(result.valid);
        CHECK_NEAR(result.command.accelerationEnuMps2.x(), 0.1, 1e-12);
        CHECK_NEAR(result.command.accelerationEnuMps2.y(), 0.0, 1e-12);
        CHECK_NEAR(result.command.accelerationEnuMps2.z(), 0.0, 1e-12);
    }
    {
        VelocityController controller = alignedController();
        CHECK(computeAt(controller, 2.0).valid);  // output 0.006 at 2.0
        const Quaternion tilted{Eigen::AngleAxisd{0.6, Vec3::UnitX()}};
        const VelocityCommandResult tilt = computeAt(controller, 2.02, Vec3::Zero(), Vec3::Zero(), tilted);
        CHECK(!tilt.valid);
        CHECK(tilt.reason == "velocity_vehicle_tilt");
        // Tilt failure must not advance outputAt_: next valid call sees dt = 0.04 since 2.0.
        const VelocityCommandResult next = computeAt(controller, 2.04);
        CHECK(next.valid);
        CHECK_NEAR(next.command.velocityEnuMps.x(), 0.006 + 0.3 * 0.04, 1e-9);
        CHECK(next.command.header.sequence == 2);
    }
    {
        // Quaternion above max tilt but finite is rejected in compute even if alignment already frozen.
        VelocityController controller = alignedController();
        const Quaternion tilted{Eigen::AngleAxisd{0.35, Vec3::UnitY()}};
        NavigationState nav = makeNavigation(2.0, Vec3::Zero(), Vec3::Zero(), tilted);
        const VelocityCommandResult result = controller.compute(makeDesired(), nav, makeTelemetry(2.0),
                                                                at(2.0), 5, 7, milliseconds(100));
        CHECK(!result.valid);
        CHECK(result.reason == "velocity_vehicle_tilt");
    }
}

void testNotReadyResetAndSequence() {
    {
        VelocityController controller;
        const VelocityCommandResult pending = computeAt(controller, 2.0);
        CHECK(!pending.valid);
        CHECK(pending.reason == "velocity_reference_pending");
        CHECK(!controller.alignmentReady());
    }
    {
        config::VelocityControllerConfig config;
        config.alignmentSamples = 3;
        VelocityController controller = alignedController(config);
        VelocityCommandResult result = computeAt(controller, 2.0);
        CHECK(result.valid);
        result = computeAt(controller, 2.02);
        CHECK(result.valid);
        CHECK(result.command.header.sequence == 2);
        CHECK_NEAR(result.command.velocityEnuMps.x(), 0.012, 1e-9);
        controller.resetOutput();
        result = computeAt(controller, 2.04);
        CHECK(result.valid);
        CHECK_NEAR(result.command.velocityEnuMps.x(), 0.006, 1e-9);  // slope cleared
        CHECK(result.command.header.sequence == 3);  // sequence stays monotonic across resetOutput
    }
}

}  // namespace

int main() {
    testObserveAlignment();
    testObserveInvalidations();
    testComputeConverges();
    testComputeFeedbackAndYaw();
    testComputeLimitsDoNotAdvance();
    testMissionSpeedCap();
    testGapFirstFrameAndValidity();
    testFeedforwardAndTilt();
    testNotReadyResetAndSequence();
    if (failures != 0) {
        std::cerr << "VelocityControllerTest FAILED: " << failures << " checks\n";
        return 1;
    }
    std::cout << "VelocityControllerTest PASS\n";
    return 0;
}
