#include "simulation/QuadrotorPlant.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

/// 命令超过该间隔未刷新即视为断流，按零目标制动并计入 stale。
constexpr Duration kCommandGapLimit = milliseconds(250);
/// prestream 连续流的最大允许间隙；超过则重新累计自动解锁时间。
constexpr Duration kPrestreamGapLimit = milliseconds(200);
/// 与地面高度差超过该值即认为离地（landed=false）。
constexpr double kLandedAltitudeM = 0.12;
/// 落地判定阈值：距地 <=0.03 m、目标 vz <=0.03 m/s、实际 vz <=0.05 m/s。
constexpr double kLandingNearGroundM = 0.03;
constexpr double kLandingTargetVzMps = 0.03;
constexpr double kLandingActualVzMps = 0.05;
/// 简化偏航角速度上限（仿真假设；该值不来自实机辨识）。
constexpr double kMaxYawRateRadps = 1.5;
/// 命令历史有界，避免长仿真无限增长。
constexpr std::size_t kMaxCommandHistory = 256;
constexpr double kZeroVelocityEpsilon = 1.0e-9;

void validateConfig(const SimulationConfig& config) {
    if (!std::isfinite(config.groundHeightM)) {
        throw std::invalid_argument("QuadrotorPlant: groundHeightM must be finite");
    }
    if (!std::isfinite(config.maxPlantAccelerationMps2) || !(config.maxPlantAccelerationMps2 > 0.0)) {
        throw std::invalid_argument("QuadrotorPlant: maxPlantAccelerationMps2 must be finite and positive");
    }
    if (config.autoArmPrestream < ZERO_DURATION) {
        throw std::invalid_argument("QuadrotorPlant: autoArmPrestream must be non-negative");
    }
    if (config.autoDisarmAfterLanding < ZERO_DURATION) {
        throw std::invalid_argument("QuadrotorPlant: autoDisarmAfterLanding must be non-negative");
    }
}

}  // namespace

QuadrotorPlant::QuadrotorPlant(TruthState initial, SimulationConfig config)
    : config_(std::move(config)), truth_(std::move(initial)) {
    validateConfig(config_);
    if (!truth_.positionEnuM.allFinite() || !truth_.velocityEnuMps.allFinite() || !std::isfinite(truth_.yawEnuRad)) {
        throw std::invalid_argument("QuadrotorPlant: initial position, velocity and yaw must be finite");
    }
    // 仿真简化：不给姿态动力学，机体 FLU 到世界 ENU 始终是绕 z 的偏航旋转。
    truth_.attitudeBodyFluToWorldEnu = rotationFromYaw(truth_.yawEnuRad);
    targetYawEnuRad_ = truth_.yawEnuRad;
    targetVelocityEnuMps_.setZero();
    lastStepTime_ = truth_.time;
    if (truth_.positionEnuM.z() < groundZ()) {
        truth_.positionEnuM.z() = groundZ();
        if (truth_.velocityEnuMps.z() < 0.0) {
            truth_.velocityEnuMps.z() = 0.0;
        }
    }
    if (truth_.positionEnuM.z() > groundZ() + kLandedAltitudeM) {
        truth_.landed = false;
    }
}

void QuadrotorPlant::applyCommand(const VelocityCommand& command) {
    const auto reject = [this](const std::string& reason) { lastCommandRejectReason_ = reason; };

    if (!command.header.valid) {
        reject("command header.valid is false");
        return;
    }
    if (command.purpose != CommandPurpose::Prestream && command.purpose != CommandPurpose::Flight) {
        reject("unsupported command purpose");
        return;
    }
    if (!command.velocityEnuMps.allFinite() || !command.accelerationEnuMps2.allFinite() ||
        !std::isfinite(command.yawEnuRad) || !std::isfinite(command.yawRateRadps)) {
        reject("command contains non-finite motion values");
        return;
    }
    const RuntimeTime now = truth_.time;
    if (command.header.sampleTime > now) {
        reject("command sampleTime is in the future");
        return;
    }
    if (command.validUntil <= command.header.sampleTime || command.validUntil <= now) {
        reject("command validity window has already expired");
        return;
    }
    if ((now - command.header.sampleTime) > kCommandGapLimit) {
        reject("command sample is stale (older than 250 ms)");
        return;
    }

    const bool isPrestream = command.purpose == CommandPurpose::Prestream;
    if (isPrestream) {
        if (!(command.velocityEnuMps.norm() <= kZeroVelocityEpsilon)) {
            reject("prestream command must have zero velocity");
            return;
        }
    }

    // 旧命令与新命令之间的 prestream 连续性：间隔 >200ms 时重新计时。
    const bool prestreamGapExceeded = lastCommandTime_.has_value() &&
                                      (now - *lastCommandTime_) > kPrestreamGapLimit;
    if (prestreamSince_.has_value() && prestreamGapExceeded) {
        prestreamSince_.reset();
    }
    const auto maybeAutoArm = [this, now]() {
        if (!config_.autoArmAfterPrestream || (truth_.armed && truth_.offboard)) {
            return;
        }
        if (prestreamSince_.has_value() && (now - *prestreamSince_) >= config_.autoArmPrestream) {
            truth_.armed = true;
            truth_.offboard = true;
        }
    };
    // Flight 指令到达时，若此前连续 prestream 已累计到期，先完成自动解锁再判定 armed/offboard。
    maybeAutoArm();
    if (!isPrestream && !(truth_.armed && truth_.offboard)) {
        reject("flight command rejected before vehicle is armed and offboard");
        return;
    }

    // 接受新指令前，先结算旧指令是否已过期/断流：按零目标制动并计 stale。
    if (hasCommand_ && ((lastCommandTime_.has_value() && (now - *lastCommandTime_) > kCommandGapLimit) ||
                        now > commandValidUntil_)) {
        hasCommand_ = false;
        targetVelocityEnuMps_.setZero();
        ++staleCommandCount_;
        lastCommandRejectReason_ = "active command expired or command gap exceeded 250 ms";
    }

    if (isPrestream) {
        if (!prestreamSince_.has_value()) {
            prestreamSince_ = now;
        }
        targetVelocityEnuMps_.setZero();
        maybeAutoArm();
    } else {
        prestreamSince_.reset();
        targetVelocityEnuMps_ = command.velocityEnuMps;
        if (command.yawRequired) {
            targetYawEnuRad_ = command.yawEnuRad;
        }
    }

    lastCommandTime_ = now;
    lastCommandSampleTime_ = command.header.sampleTime;
    commandValidUntil_ = command.validUntil;
    hasCommand_ = true;
    ++acceptedCommandCount_;
    lastCommandRejectReason_.clear();
    commandHistory_.push_back(PlantCommandRecord{now, command});
    if (commandHistory_.size() > kMaxCommandHistory) {
        commandHistory_.erase(commandHistory_.begin(),
                              commandHistory_.begin() + static_cast<std::ptrdiff_t>(commandHistory_.size() - kMaxCommandHistory));
    }
}

bool QuadrotorPlant::enterOffboard() {
    if (config_.autoArmAfterPrestream || truth_.armed || !truth_.landed || !prestreamSince_ ||
        !lastCommandTime_ || truth_.time - *lastCommandTime_ > kPrestreamGapLimit ||
        truth_.time - *prestreamSince_ < config_.autoArmPrestream) {
        return false;
    }
    truth_.offboard = true;
    return true;
}

bool QuadrotorPlant::armAfterOffboard() {
    if (config_.autoArmAfterPrestream || !truth_.offboard || !truth_.landed || !lastCommandTime_ ||
        truth_.time - *lastCommandTime_ > kPrestreamGapLimit) {
        return false;
    }
    truth_.armed = true;
    landedSince_.reset();
    return true;
}

bool QuadrotorPlant::beginNativeLanding(double speedMps) {
    if (config_.autoArmAfterPrestream || !truth_.offboard || !truth_.armed || truth_.landed ||
        !std::isfinite(speedMps) || speedMps <= 0.0) {
        return false;
    }
    truth_.offboard = false;
    nativeLanding_ = true;
    hasCommand_ = false;
    prestreamSince_.reset();
    targetVelocityEnuMps_ = Vec3{0, 0, -speedMps};
    return true;
}

void QuadrotorPlant::stepTo(RuntimeTime now) {
    if (lastStepTime_.has_value() && now < *lastStepTime_) {
        lastCommandRejectReason_ = "stepTo time moved backwards; state unchanged";
        return;
    }

    // prestream 断流（>200ms 无新命令）后不再累计；已解除武装时也需重新累计。
    if (prestreamSince_.has_value() && lastCommandTime_.has_value() &&
        (now - *lastCommandTime_) > kPrestreamGapLimit) {
        prestreamSince_.reset();
    }
    if (config_.autoArmAfterPrestream && !(truth_.armed && truth_.offboard) && prestreamSince_.has_value() &&
        (now - *prestreamSince_) >= config_.autoArmPrestream) {
        truth_.armed = true;
        truth_.offboard = true;
    }

    // 命令过期或超过 250ms 未刷新：零目标制动并记录 stale。
    if (hasCommand_ && ((lastCommandTime_.has_value() && (now - *lastCommandTime_) > kCommandGapLimit) ||
                        now > commandValidUntil_)) {
        hasCommand_ = false;
        targetVelocityEnuMps_.setZero();
        ++staleCommandCount_;
        lastCommandRejectReason_ = "active command expired or command gap exceeded 250 ms";
    }

    const double dtSeconds =
        lastStepTime_.has_value() ? std::chrono::duration<double>(now - *lastStepTime_).count() : 0.0;
    integrate(dtSeconds);
    truth_.time = now;
    lastStepTime_ = now;

    if (truth_.landed && truth_.positionEnuM.z() > groundZ() + kLandedAltitudeM) {
        truth_.landed = false;
        landedSince_.reset();
    }

    // 落地后连续 autoDisarmAfterLanding 自动上锁；飞手正在指令爬升时不累计落地计时。
    const bool climbingCommanded = targetVelocityEnuMps_.z() > kLandingTargetVzMps;
    if (truth_.landed && (truth_.armed || truth_.offboard) && !climbingCommanded) {
        if (!landedSince_.has_value()) {
            landedSince_ = now;
        }
        if ((now - *landedSince_) >= config_.autoDisarmAfterLanding) {
            truth_.armed = false;
            truth_.offboard = false;
            nativeLanding_ = false;
            targetVelocityEnuMps_.setZero();
            hasCommand_ = false;
            prestreamSince_.reset();
            landedSince_.reset();
        }
    } else {
        landedSince_.reset();
    }
}

void QuadrotorPlant::integrate(double dtSeconds) {
    if (dtSeconds > 0.0) {
        // 速度向量加速度限幅：|Δv| <= maxPlantAccelerationMps2 * dt。
        const Vec3 velocityDelta = targetVelocityEnuMps_ - truth_.velocityEnuMps;
        truth_.velocityEnuMps += clampMagnitude(velocityDelta, config_.maxPlantAccelerationMps2 * dtSeconds);
        truth_.positionEnuM += truth_.velocityEnuMps * dtSeconds;
    }

    // 地面限制：不穿过地面；向下的速度分量在触地时归零。
    if (truth_.positionEnuM.z() < groundZ()) {
        truth_.positionEnuM.z() = groundZ();
        if (truth_.velocityEnuMps.z() < 0.0) {
            truth_.velocityEnuMps.z() = 0.0;
        }
    }

    // 落地判定：接近地面且不再爬升（目标 vz<=0.03、实际 vz<=0.05）时吸附到地面并零速。
    const bool nearGround = truth_.positionEnuM.z() <= groundZ() + kLandingNearGroundM;
    const bool targetNotClimbing = targetVelocityEnuMps_.z() <= kLandingTargetVzMps;
    const bool actualNotClimbing = truth_.velocityEnuMps.z() <= kLandingActualVzMps;
    if (nearGround && targetNotClimbing && actualNotClimbing) {
        truth_.positionEnuM.z() = groundZ();
        truth_.velocityEnuMps.setZero();
        truth_.landed = true;
        targetVelocityEnuMps_.setZero();
    }

    if (dtSeconds > 0.0) {
        const double yawError = wrapAngleRad(targetYawEnuRad_ - truth_.yawEnuRad);
        const double maxYawStep = kMaxYawRateRadps * dtSeconds;
        const double yawStep = std::clamp(yawError, -maxYawStep, maxYawStep);
        truth_.yawEnuRad = wrapAngleRad(truth_.yawEnuRad + yawStep);
    }
    truth_.attitudeBodyFluToWorldEnu = rotationFromYaw(truth_.yawEnuRad);
}

}  // namespace boomBirds
