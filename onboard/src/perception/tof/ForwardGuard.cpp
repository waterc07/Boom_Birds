#include "perception/tof/ForwardGuard.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds {
namespace {

/// 旧 project 只在目标距离大于 1 cm 时使用目标/速度走廊，否则退回航向走廊。
constexpr double kTargetDirectionEpsilonM = 0.01;
constexpr double kQuaternionNormTolerance = 1.0e-3;
constexpr double kIdentityQuaternionTolerance = 1.0e-9;

bool quaternionUsable(const Quaternion& q) {
    return q.coeffs().allFinite() && std::abs(q.norm() - 1.0) <= kQuaternionNormTolerance;
}

bool quaternionIsIdentity(const Quaternion& q) {
    return quaternionUsable(q) && std::abs(q.w()) >= 1.0 - kIdentityQuaternionTolerance;
}

struct AttitudeSelection {
    bool usable{false};
    Quaternion attitude{Quaternion::Identity()};
};

/// 姿态优先级：已提供（header.valid 或非单位阵）的 telemetry（旧实现用飞控姿态），
/// 其次已提供的 navigation 姿态，最后退回任一可用的单位/缺省姿态。
AttitudeSelection selectAttitude(const NavigationState& navigation, const VehicleTelemetry& telemetry) {
    const bool telemetryUsable = quaternionUsable(telemetry.attitudeBodyFluToWorldEnu);
    const bool navUsable = quaternionUsable(navigation.attitudeBodyFluToWorldEnu);
    const bool telemetryPopulated =
        telemetryUsable &&
        (telemetry.header.valid || !quaternionIsIdentity(telemetry.attitudeBodyFluToWorldEnu));
    const bool navPopulated =
        navUsable && (navigation.header.valid || !quaternionIsIdentity(navigation.attitudeBodyFluToWorldEnu));

    const Quaternion* selected = nullptr;
    if (telemetryPopulated) {
        selected = &telemetry.attitudeBodyFluToWorldEnu;
    } else if (navPopulated) {
        selected = &navigation.attitudeBodyFluToWorldEnu;
    } else if (telemetryUsable) {
        selected = &telemetry.attitudeBodyFluToWorldEnu;
    } else if (navUsable) {
        selected = &navigation.attitudeBodyFluToWorldEnu;
    }
    if (selected == nullptr) {
        return {};
    }
    return AttitudeSelection{true, selected->normalized()};
}

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string("ForwardGuardConfig: ") + name + " must be finite");
    }
}

void requirePositive(double value, const char* name) {
    requireFinite(value, name);
    if (!(value > 0.0)) {
        throw std::invalid_argument(std::string("ForwardGuardConfig: ") + name + " must be positive");
    }
}

void requireNonNegative(double value, const char* name) {
    requireFinite(value, name);
    if (!(value >= 0.0)) {
        throw std::invalid_argument(std::string("ForwardGuardConfig: ") + name + " must be non-negative");
    }
}

void validateConfig(const config::ForwardGuardConfig& config) {
    requirePositive(config.verticalHalfHeightM, "verticalHalfHeightM");
    requirePositive(config.laneHalfWidthM, "laneHalfWidthM");
    requirePositive(config.dockingHalfWidthM, "dockingHalfWidthM");
    requireNonNegative(config.dockingRadiusM, "dockingRadiusM");
    requireNonNegative(config.dockingSpeedThresholdMps, "dockingSpeedThresholdMps");
    requireNonNegative(config.laneWidthSlope, "laneWidthSlope");
    requirePositive(config.laneWidthSpeedSpanMps, "laneWidthSpeedSpanMps");
    requireNonNegative(config.minSpeedForDynamicLaneMps, "minSpeedForDynamicLaneMps");
    requireNonNegative(config.reactionTimeS, "reactionTimeS");
    requirePositive(config.brakingDecelerationMps2, "brakingDecelerationMps2");
    requireNonNegative(config.stopMarginM, "stopMarginM");
    requireNonNegative(config.minLaneLengthM, "minLaneLengthM");
    if (!(config.minimumValidZoneRatio > 0.0 && config.minimumValidZoneRatio <= 1.0)) {
        throw std::invalid_argument("ForwardGuardConfig: minimumValidZoneRatio must be in (0, 1]");
    }
}

double stoppingDistanceM(double speedMps, const config::ForwardGuardConfig& config) {
    const double speed = std::max(0.0, speedMps);
    return speed * config.reactionTimeS +
           (speed * speed) / (2.0 * config.brakingDecelerationMps2) + config.stopMarginM;
}

}  // namespace

const char* toString(ForwardGuardStatus status) {
    switch (status) {
        case ForwardGuardStatus::Clear: return "clear";
        case ForwardGuardStatus::NoTarget: return "no_target";
        case ForwardGuardStatus::Obstacle: return "obstacle";
        case ForwardGuardStatus::InvalidData: return "invalid_data";
        case ForwardGuardStatus::Stale: return "stale";
        case ForwardGuardStatus::Disabled: return "disabled";
    }
    return "unknown";
}

ForwardGuard::ForwardGuard(config::ForwardGuardConfig config, Tmf8829Geometry geometry,
                           Duration tmfFreshness)
    : config_(config), geometry_(std::move(geometry)), freshness_(tmfFreshness) {
    validateConfig(config_);
    if (freshness_ < ZERO_DURATION) {
        throw std::invalid_argument("ForwardGuard: tmfFreshness must be non-negative");
    }
}

ForwardGuardResult ForwardGuard::evaluate(const TmfObservation& observation, const NavigationState& navigation,
                                          const VehicleTelemetry& telemetry,
                                          const MissionReference& missionReference, RuntimeTime now,
                                          bool hasNewFrame) const {
    // 兼容同步调用者；FlightRuntime 走带采样时刻的入口。
    NavigationState capture = navigation;
    capture.header.sampleTime = observation.header.sampleTime;
    capture.header.epoch = observation.header.epoch;
    const auto selected = selectAttitude(navigation, telemetry);
    if (selected.usable) {
        capture.attitudeBodyFluToWorldEnu = selected.attitude;
    }
    return evaluateAtCapture(observation, navigation, capture, missionReference, now, hasNewFrame);
}

ForwardGuardResult ForwardGuard::evaluateAtCapture(const TmfObservation& observation,
                                                   const NavigationState& navigation,
                                                   const std::optional<NavigationState>& capture,
                                                   const MissionReference& missionReference, RuntimeTime now,
                                                   bool hasNewFrame) const {
    ForwardGuardResult result;
    const TmfInputState inputState = classifyTmfInput(observation, hasNewFrame, now, freshness_);
    result.inputState = inputState;

    const Vec2 velocity = navigation.velocityEnuMps.head<2>();
    const bool velocityFinite = velocity.allFinite();
    const double speed = velocityFinite ? std::hypot(velocity.x(), velocity.y()) : 0.0;
    result.requiredStopDistanceM = velocityFinite ? stoppingDistanceM(speed, config_) : 0.0;

    if (!config_.enabled) {
        result.status = ForwardGuardStatus::Disabled;
        result.reason = "forward_guard_disabled";
        return result;
    }

    // 先判过期，再判无效；两者都绝不放行为空闲。
    if (inputState == TmfInputState::Stale) {
        result.status = ForwardGuardStatus::Stale;
        result.reason = config_.stopOnStaleTmf ? "tmf_stale" : "tmf_stale_not_stopping";
        return result;
    }

    if (!observation.header.valid) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = config_.stopOnInvalidTmf ? "invalid_header" : "invalid_header_not_stopping";
        return result;
    }

    const bool observationInvalid = observation.status == TmfFrameStatus::InvalidMeasurement;
    const bool heldInvalid = inputState == TmfInputState::NoNewData && observationInvalid;
    if (inputState == TmfInputState::InvalidMeasurement || heldInvalid) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = config_.stopOnInvalidTmf ? "invalid_measurement" : "invalid_measurement_not_stopping";
        return result;
    }

    // 确认无目标（或新鲜的无新帧仍持有确认无目标）在无有效回波时放行。
    if (inputState == TmfInputState::ConfirmedNoTarget ||
        observation.status == TmfFrameStatus::ConfirmedNoTarget) {
        result.status = ForwardGuardStatus::NoTarget;
        result.reason = "confirmed_no_target";
        return result;
    }

    if (observation.status != TmfFrameStatus::ValidMeasurements) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "unsupported_observation_status";
        return result;
    }

    if (!navigation.positionEnuM.allFinite() || !velocityFinite ||
        !std::isfinite(navigation.yawEnuRad)) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "invalid_navigation_state";
        return result;
    }
    const Vec2 position = navigation.positionEnuM.head<2>();
    const Vec2 referencedTarget = missionReference.targetPositionEnuM.head<2>();
    // MissionManager 在任务未激活时不置 header.valid，目标字段保持零；此时不能把原点当作目标。
    // 为兼容只填目标、未置 header.valid 的调用方，非零目标仍按有效目标处理。
    const bool targetProvided = missionReference.header.valid || !referencedTarget.isZero(0.0);
    if (targetProvided && !referencedTarget.allFinite()) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "invalid_mission_reference";
        return result;
    }
    if (!capture || capture->header.sampleTime != observation.header.sampleTime ||
        capture->header.epoch != observation.header.epoch || capture->frameResetEpoch != navigation.frameResetEpoch ||
        !capture->positionEnuM.allFinite()) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "missing_capture_pose";
        return result;
    }
    if (!quaternionUsable(capture->attitudeBodyFluToWorldEnu)) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "invalid_attitude";
        return result;
    }
    if (observation.zonesPerSide != geometry_.zonesPerSide() ||
        observation.axialDepthM.size() != geometry_.zoneCount()) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "observation_geometry_mismatch";
        return result;
    }

    // 观测一致性校验（G-06）：coverage 与走廊判定不得信任可能自相矛盾的聚合计数。
    if (observation.zoneStates.size() != geometry_.zoneCount()) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "observation_zone_state_mismatch";
        return result;
    }
    if (observation.validZoneCount + observation.noTargetZoneCount + observation.invalidZoneCount !=
        geometry_.zoneCount()) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "observation_zone_count_mismatch";
        return result;
    }
    {
        std::uint32_t targets = 0;
        std::uint32_t noTargets = 0;
        std::uint32_t invalids = 0;
        for (const TmfZoneState state : observation.zoneStates) {
            switch (state) {
                case TmfZoneState::Target: ++targets; break;
                case TmfZoneState::ConfirmedNoTarget: ++noTargets; break;
                case TmfZoneState::Invalid: ++invalids; break;
            }
        }
        if (targets != observation.validZoneCount || noTargets != observation.noTargetZoneCount ||
            invalids != observation.invalidZoneCount) {
            result.status = ForwardGuardStatus::InvalidData;
            result.reason = "observation_zone_state_count_mismatch";
            return result;
        }
    }

    // 无效/未知分区不得隐式当作空闲：有效覆盖不足时不得给出 Clear/NoTarget/Obstacle。
    const double validZoneRatio =
        static_cast<double>(observation.validZoneCount + observation.noTargetZoneCount) /
        static_cast<double>(geometry_.zoneCount());
    if (validZoneRatio + 1e-12 < config_.minimumValidZoneRatio) {
        result.status = ForwardGuardStatus::InvalidData;
        result.reason = "insufficient_valid_zone_coverage";
        return result;
    }

    const Vec2 target = targetProvided ? referencedTarget : position;
    const Vec2 goal = target - position;
    const double targetLength = goal.norm();
    const bool hasTargetLeg = targetLength > kTargetDirectionEpsilonM;

    // docking：仅任务参考明确为库位/返航降落（目标=home）且距离进入库位半径时启用
    // （旧实现：|target-home|<=0.01 且 |nav.pos-home|<1.35 m）；普通航点不因距离近而收窄。
    const bool docking = missionReference.docking && targetLength < config_.dockingRadiusM;
    const bool narrowDockingLane = docking && speed < config_.dockingSpeedThresholdMps;
    double laneWidth = config_.laneHalfWidthM;
    if (narrowDockingLane) {
        laneWidth = config_.dockingHalfWidthM;
    } else {
        const double speedExcess = std::clamp(
            (speed - config_.dockingSpeedThresholdMps) / config_.laneWidthSpeedSpanMps, 0.0, 1.0);
        laneWidth = config_.laneHalfWidthM + config_.laneWidthSlope * speedExcess;
    }

    const Vec2 forward{std::cos(navigation.yawEnuRad), std::sin(navigation.yawEnuRad)};
    const Vec2 left{-forward.y(), forward.x()};

    Vec2 targetAxis = Vec2::Zero();
    Vec2 velocityAxis = Vec2::Zero();
    double velocitySpan = 0.0;
    bool useVelocityPath = false;
    if (hasTargetLeg) {
        targetAxis = goal / targetLength;
        if (speed > config_.minSpeedForDynamicLaneMps) {
            velocityAxis = velocity / speed;
            // 惯性前冲走廊至少覆盖停机距离并再留 minLaneLength；不按目标距离截断，
            // 这样目标在近处但速度路径上有障碍时仍能被停机距离规则捕获。
            velocitySpan = result.requiredStopDistanceM + config_.minLaneLengthM;
            useVelocityPath = true;
        }
    }

    const Matrix3 rotation = capture->attitudeBodyFluToWorldEnu.normalized().toRotationMatrix();
    const Vec3 displacement = capture->positionEnuM - navigation.positionEnuM;
    const Vec3& offset = geometry_.offsetBodyFluM();
    const std::vector<Vec3>& rays = geometry_.rays();
    const std::vector<float>& axialDepths = observation.axialDepthM;

    // 某分区的射线在给定轴向深度处是否落入当前走廊/近场；用于判断“未知分区”是否相关。
    const auto rayInLaneAt = [&](std::size_t index, double axialDepthM) -> bool {
        const Vec3 local = rays[index] * axialDepthM + offset;
        const Vec3 delta = displacement + rotation * local;
        if (!delta.allFinite()) {
            return false;
        }
        const double dz = delta.z();
        if (!(std::abs(dz) < config_.verticalHalfHeightM)) {
            return false;
        }
        const Vec2 horizontal = delta.head<2>();
        if (hasTargetLeg) {
            const double targetAlong = horizontal.dot(targetAxis);
            const double targetCross =
                (horizontal - std::clamp(targetAlong, 0.0, targetLength) * targetAxis).norm();
            if (targetAlong > 0.0 && std::hypot(targetCross, dz) < laneWidth) {
                return true;
            }
            if (useVelocityPath) {
                const double velocityAlong = horizontal.dot(velocityAxis);
                const double velocityCross =
                    (horizontal - std::clamp(velocityAlong, 0.0, velocitySpan) * velocityAxis).norm();
                if (velocityAlong > 0.0 && std::hypot(velocityCross, dz) < laneWidth) {
                    return true;
                }
            }
            return false;
        }
        const double distance = horizontal.dot(forward);
        const double lateral = horizontal.dot(left);
        return distance > 0.0 && std::hypot(lateral, dz) < config_.laneHalfWidthM;
    };

    std::optional<double> nearest;
    std::size_t lanePointCount = 0;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        const TmfZoneState state = observation.zoneStates[i];
        if (state != TmfZoneState::Target) {
            // 仅“无效/未知”分区触发走廊未知阻塞；“已确认无目标”分区（ConfirmedNoTarget）
            // 不是未知，正常跳过。未知分区射线按 0.05 m 步长扫过近场/目标段/速度段，
            // 避免仅两点采样漏掉在采样点之间穿过走廊的斜射线（G-02）。
            if (state == TmfZoneState::Invalid) {
                const double nearSample = result.requiredStopDistanceM + config_.minLaneLengthM;
                const double farSample = hasTargetLeg ? targetLength + config_.laneHalfWidthM : nearSample;
                const double maxProbeDepth = std::min(50.0, std::max(0.05, std::max(nearSample, farSample)));
                bool unknownInLane = false;
                for (double depth = 0.05; depth <= maxProbeDepth + 1e-9; depth += 0.05) {
                    if (rayInLaneAt(i, depth)) {
                        unknownInLane = true;
                        break;
                    }
                }
                if (!unknownInLane && rayInLaneAt(i, maxProbeDepth)) {
                    unknownInLane = true;
                }
                if (unknownInLane) {
                    result.status = ForwardGuardStatus::InvalidData;
                    result.reason = "invalid_zone_in_corridor";
                    return result;
                }
            }
            continue;
        }
        const double axialDepthM = static_cast<double>(axialDepths[i]);
        if (!std::isfinite(axialDepthM) || !(axialDepthM > 0.0)) {
            result.status = ForwardGuardStatus::InvalidData;
            result.reason = "observation_target_depth_invalid";
            return result;
        }
        const Vec3 local = rays[i] * axialDepthM + offset;
        const Vec3 delta = displacement + rotation * local;
        if (!delta.allFinite()) {
            continue;
        }
        const double dz = delta.z();
        if (!(std::abs(dz) < config_.verticalHalfHeightM)) {
            continue;
        }
        const Vec2 horizontal = delta.head<2>();
        double distance = 0.0;
        bool inLane = false;
        if (hasTargetLeg) {
            // 旧 project：目标/速度走廊内距离取水平欧氏距离。
            distance = horizontal.norm();
            const double targetAlong = horizontal.dot(targetAxis);
            const double targetCross =
                (horizontal - std::clamp(targetAlong, 0.0, targetLength) * targetAxis).norm();
            inLane = targetAlong > 0.0 && std::hypot(targetCross, dz) < laneWidth;
            if (!inLane && useVelocityPath) {
                const double velocityAlong = horizontal.dot(velocityAxis);
                const double velocityCross =
                    (horizontal - std::clamp(velocityAlong, 0.0, velocitySpan) * velocityAxis).norm();
                inLane = velocityAlong > 0.0 && std::hypot(velocityCross, dz) < laneWidth;
            }
        } else {
            // 旧 project 的静态回落：沿 nav.yaw 的前向走廊。
            distance = horizontal.dot(forward);
            const double lateral = horizontal.dot(left);
            inLane = distance > 0.0 && std::hypot(lateral, dz) < config_.laneHalfWidthM;
        }
        if (!inLane) {
            continue;
        }
        ++lanePointCount;
        if (!nearest.has_value() || distance < *nearest) {
            nearest = distance;
        }
    }
    result.lanePointCount = lanePointCount;
    result.nearestLaneDistanceM = nearest;

    if (nearest.has_value()) {
        const bool withinStopDistance = *nearest <= result.requiredStopDistanceM;
        // 目标剩余距离 + laneHalfWidth 始终参与判定（目标在当前位置时即 0 + laneHalfWidth，
        // 与旧 Avoidance 的 nearest > dist + 0.14 放行条件一致）。
        const bool withinTargetLeg = *nearest <= targetLength + config_.laneHalfWidthM;
        if (withinStopDistance || withinTargetLeg) {
            result.status = ForwardGuardStatus::Obstacle;
            if (withinStopDistance && withinTargetLeg) {
                result.reason = "obstacle_within_stop_distance_and_target_leg";
            } else if (withinStopDistance) {
                result.reason = "obstacle_within_stop_distance";
            } else {
                result.reason = "obstacle_in_target_leg";
            }
            return result;
        }
    }

    result.status = ForwardGuardStatus::Clear;
    result.reason = "clear";
    return result;
}

}  // namespace boomBirds
