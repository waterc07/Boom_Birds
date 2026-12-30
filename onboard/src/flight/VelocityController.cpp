#include "flight/VelocityController.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace boomBirds {

namespace {

constexpr double kLimitEpsilon = 1.0e-9;
// 旧 AttitudeReference 的 2 * pose_timeout (0.2 s) 断流闭锁：对齐冻结后样本间隔超过该值即失效。
constexpr Duration kReferenceGapInvalidate{milliseconds(400)};

bool positiveFinite(double value) {
    return std::isfinite(value) && value > 0.0;
}

bool configValid(const config::VelocityControllerConfig& config) {
    if (!config.kp.allFinite() || (config.kp.array() <= 0.0).any()) {
        return false;
    }
    if (!config.kv.allFinite() || (config.kv.array() < 0.0).any()) {
        return false;
    }
    if (!positiveFinite(config.maxVelocityMps) ||
        !positiveFinite(config.maxCommandVelocityMps) ||
        !positiveFinite(config.maxAccelerationMps2) ||
        !positiveFinite(config.maxPositionErrorM) ||
        !positiveFinite(config.maxFeedbackVelocityErrorMps) ||
        !positiveFinite(config.maxTiltRad) ||
        !positiveFinite(config.alignmentToleranceRad) ||
        !positiveFinite(config.alignmentTiltRad) ||
        !positiveFinite(config.resetPositionMarginM) ||
        !positiveFinite(config.alignmentStableSpeedMps) ||
        !positiveFinite(config.maxStepGapS) ||
        !positiveFinite(config.initialStepS)) {
        return false;
    }
    if (config.maxCommandVelocityMps > config.maxVelocityMps ||
        config.maxTiltRad >= kPi * 0.5 || config.alignmentTiltRad >= kPi * 0.5 ||
        config.alignmentSamples < 2) {
        return false;
    }
    return true;
}

Vec3 clampVelocity(const Vec3& value, double maxMagnitude) {
    if (!(maxMagnitude > 0.0) || !std::isfinite(maxMagnitude)) {
        return Vec3::Zero();
    }
    const double magnitude = value.norm();
    if (magnitude <= maxMagnitude || magnitude == 0.0) {
        return value;
    }
    return value * (maxMagnitude / magnitude);
}

std::uint64_t epochKey(const NavigationState& navigation) {
    // header.epoch 与 VIO frameResetEpoch 任一变化都使参考系不可连续沿用。
    return navigation.header.epoch ^ (navigation.frameResetEpoch * 0x9e3779b97f4a7c15ULL);
}

}  // namespace

VelocityController::VelocityController(config::VelocityControllerConfig config)
    : config_(std::move(config)) {}

void VelocityController::resetOutput() {
    outputVelocityMps_ = Vec3::Zero();
    outputAt_.reset();
}

void VelocityController::invalidate(const std::string& reason) {
    latchedReason_ = reason.empty() ? "invalidated" : reason;
    offsetRad_.reset();
    candidateRad_.reset();
    alignmentCount_ = 0;
    resetOutput();
}

Status VelocityController::observe(const NavigationState& navigation,
                                   const VehicleTelemetry& telemetry, RuntimeTime now) {
    (void)now;  // 观测时基取导航样本时间；未来/陈旧由流入口与 OutputGate 按各自时域拒绝。
    if (!configValid(config_)) {
        return Status::error("velocity_config_invalid");
    }
    if (!latchedReason_.empty()) {
        return Status::error(latchedReason_);
    }
    const Vec3 position = navigation.positionEnuM;
    const Vec3 velocity = navigation.velocityEnuMps;
    if (!position.allFinite() || !velocity.allFinite()) {
        return Status::error("non_finite_or_wrong_shape");
    }
    if (!isFinite(navigation.attitudeBodyFluToWorldEnu)) {
        return Status::error("quaternion_not_unit");
    }
    if (!isFinite(telemetry.attitudeBodyFluToWorldEnu)) {
        return Status::error("fcu_rotation_invalid");
    }
    const RuntimeTime stamp = navigation.header.sampleTime;
    if (stamp.nanoseconds() < 0) {
        return Status::error("vio_stamp_invalid");
    }

    const std::uint64_t currentEpoch = epochKey(navigation);
    if (lastEpoch_.has_value() && currentEpoch != *lastEpoch_) {
        invalidate("vio_epoch_changed");
        return Status::error(latchedReason_);
    }

    if (lastNavigationTime_.has_value()) {
        const Duration dt = stamp - *lastNavigationTime_;
        if (dt <= ZERO_DURATION) {
            invalidate("vio_clock_reset");
            return Status::error(latchedReason_);
        }
        if (offsetRad_.has_value() && dt > kReferenceGapInvalidate) {
            // 旧实现 recovery_mode=off 且没有连续源覆盖时的长期断流闭锁。
            invalidate("vio_gap_reference_invalid");
            return Status::error(latchedReason_);
        }
        const double dtSeconds = static_cast<double>(dt.count()) * 1.0e-9;
        if (lastPosition_.has_value() &&
            (position - *lastPosition_).norm() >
                config_.maxVelocityMps * dtSeconds + config_.resetPositionMarginM) {
            invalidate("vio_position_reset");
            return Status::error(latchedReason_);
        }
    }
    if (velocity.norm() > config_.maxVelocityMps) {
        // 旧实现仅拒绝本帧，不冻结对齐/输出；后续有效样本仍可恢复观测。
        return Status::error("vio_velocity_limit");
    }

    const Matrix3 vioRotation = navigation.attitudeBodyFluToWorldEnu.normalized().toRotationMatrix();
    const Matrix3 px4Rotation = telemetry.attitudeBodyFluToWorldEnu.normalized().toRotationMatrix();
    // 两者均为 body FLU -> 各自世界系；relative 为 VIO 世界系 -> PX4 ENU。
    const Matrix3 relative = px4Rotation * vioRotation.transpose();
    const double tilt = std::acos(std::clamp(relative(2, 2), -1.0, 1.0));
    if (tilt > config_.alignmentTiltRad) {
        invalidate("body_axes_or_gravity_mismatch");
        return Status::error(latchedReason_);
    }
    const double angle = std::atan2(relative(1, 0), relative(0, 0));
    if (offsetRad_.has_value()) {
        if (std::abs(wrapAngleRad(angle - *offsetRad_)) > config_.alignmentToleranceRad) {
            invalidate("attitude_reference_reset");
            return Status::error(latchedReason_);
        }
    } else {
        if (telemetry.armed) {
            return Status::error("alignment_requires_disarmed_samples");
        }
        if (velocity.norm() > config_.alignmentStableSpeedMps) {
            alignmentCount_ = 0;
            candidateRad_.reset();
            return Status::error("alignment_requires_stationary_samples");
        }
        if (!candidateRad_.has_value() ||
            std::abs(wrapAngleRad(angle - *candidateRad_)) > config_.alignmentToleranceRad) {
            candidateRad_ = angle;
            alignmentCount_ = 1;
        } else {
            ++alignmentCount_;
        }
        if (alignmentCount_ >= config_.alignmentSamples) {
            offsetRad_ = candidateRad_;
        }
    }

    // 仅通过全部检查的反馈推进时间基准与位置基准。
    lastNavigationTime_ = stamp;
    lastEpoch_ = currentEpoch;
    lastPosition_ = position;
    return Status::ok();
}

VelocityCommandResult VelocityController::compute(const MissionReference& desired,
                                                  const NavigationState& navigation,
                                                  const VehicleTelemetry& telemetry,
                                                  RuntimeTime now, std::uint64_t sessionId,
                                                  std::uint32_t producerId, Duration validity) {
    (void)telemetry;  // 反馈位置/速度/姿态来自 navigation；链路与模式由 OutputGate 复核。
    VelocityCommandResult result;
    if (!configValid(config_)) {
        result.reason = "velocity_config_invalid";
        return result;
    }
    if (!latchedReason_.empty()) {
        result.reason = latchedReason_;
        return result;
    }
    if (!alignmentReady()) {
        result.reason = "velocity_reference_pending";
        return result;
    }
    if (now.nanoseconds() < 0) {
        result.reason = "velocity_command_clock";
        return result;
    }
    if (validity <= ZERO_DURATION) {
        result.reason = "velocity_command_validity";
        return result;
    }

    const Vec3 currentPosition = navigation.positionEnuM;
    const Vec3 currentVelocity = navigation.velocityEnuMps;
    const Vec3 targetPosition = desired.targetPositionEnuM;
    const Vec3 targetVelocity = desired.targetVelocityEnuMps;
    const Vec3 feedforwardAcceleration = desired.targetAccelerationEnuMps2;
    if (!currentPosition.allFinite() || !currentVelocity.allFinite() ||
        !targetPosition.allFinite() || !targetVelocity.allFinite() ||
        !feedforwardAcceleration.allFinite() || !std::isfinite(desired.yawEnuRad) ||
        !std::isfinite(desired.yawRateRadps)) {
        result.reason = "velocity_command_non_finite";
        return result;
    }
    if (!isFinite(navigation.attitudeBodyFluToWorldEnu)) {
        result.reason = "velocity_attitude_invalid";
        return result;
    }

    const double configuredCommandLimit = config_.maxCommandVelocityMps;
    const double missionCommandLimit =
        desired.maxCommandSpeedMps > 0.0 ? desired.maxCommandSpeedMps : configuredCommandLimit;
    const double effectiveCommandLimit = std::min(configuredCommandLimit, missionCommandLimit);
    if (!positiveFinite(effectiveCommandLimit)) {
        result.reason = "velocity_config_invalid";
        return result;
    }

    // 拒绝越界指令；位置误差、反馈速度、目标速度与前馈加速度均按旧门限。
    if ((targetPosition - currentPosition).norm() > config_.maxPositionErrorM ||
        currentVelocity.norm() > config_.maxVelocityMps ||
        targetVelocity.norm() > effectiveCommandLimit + kLimitEpsilon ||
        feedforwardAcceleration.norm() > config_.maxAccelerationMps2 + kLimitEpsilon) {
        result.reason = "velocity_command_limits";
        return result;
    }
    const Matrix3 vioRotation = navigation.attitudeBodyFluToWorldEnu.normalized().toRotationMatrix();
    if (vioRotation(2, 2) < std::cos(config_.maxTiltRad)) {
        result.reason = "velocity_vehicle_tilt";
        return result;
    }

    // 位置 PD：位置误差给出趋近速度，速度误差提供阻尼。
    Vec3 commandVelocity = targetVelocity + config_.kp.cwiseProduct(targetPosition - currentPosition) +
                           config_.kv.cwiseProduct(targetVelocity - currentVelocity);
    commandVelocity = clampVelocity(commandVelocity, effectiveCommandLimit);

    // 用实际调用间隔限制加速度；首帧按 initialStepS 估算。
    Duration dt = seconds(config_.initialStepS);
    if (outputAt_.has_value()) {
        dt = now - *outputAt_;
    }
    if (dt <= ZERO_DURATION || dt > seconds(config_.maxStepGapS)) {
        resetOutput();
        result.reason = "velocity_output_gap_or_reset";
        return result;
    }
    const double dtSeconds = static_cast<double>(dt.count()) * 1.0e-9;
    Vec3 velocityStep = commandVelocity - outputVelocityMps_;
    velocityStep = clampVelocity(velocityStep, config_.maxAccelerationMps2 * dtSeconds);
    const Vec3 nextVelocity = outputVelocityMps_ + velocityStep;

    const Vec3 acceleration =
        config_.accelerationFeedforward ? feedforwardAcceleration : Vec3::Zero();

    // 全部校验与状态推进完成后才生成指令并推进序号。
    outputVelocityMps_ = nextVelocity;
    outputAt_ = now;
    const std::uint64_t sequence = ++commandSequence_;

    VelocityCommand command;
    command.header.valid = true;
    command.header.sampleTime = now;
    command.header.receiveTime = now;
    command.header.publishTime = now;
    command.header.sequence = sequence;
    command.header.sourceId = producerId;
    command.header.sessionId = sessionId;
    command.header.epoch = navigation.header.epoch;
    command.velocityEnuMps = nextVelocity;
    command.accelerationEnuMps2 = acceleration;
    command.yawEnuRad = desired.yawEnuRad;
    command.yawRateRadps = desired.yawRateRadps;
    command.vioToPx4YawOffsetRad = *offsetRad_;
    command.validUntil = now + validity;
    command.producerId = producerId;
    command.yawRequired = desired.yawRequired;
    command.purpose = CommandPurpose::Flight;

    result.valid = true;
    result.reason.clear();
    result.command = command;
    return result;
}

}  // namespace boomBirds
