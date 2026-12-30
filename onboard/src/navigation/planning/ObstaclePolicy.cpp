#include "navigation/planning/ObstaclePolicy.hpp"

#include <algorithm>
#include <cmath>

namespace boomBirds::navigation {

namespace {

constexpr double kCruiseReserveM = 0.75;
constexpr double kCruiseDelayS = 0.25;
constexpr double kCruiseBrakingMps2 = 3.6;
constexpr double kShortRangeBudgetM = 3.0;
constexpr double kLongRangeBudgetM = 2.30;

}  // namespace

const char* toString(AvoidanceMode mode) {
    switch (mode) {
        case AvoidanceMode::Clear: return "clear";
        case AvoidanceMode::Slow: return "slow";
        case AvoidanceMode::Stop: return "stop";
        case AvoidanceMode::Retreat: return "retreat";
        case AvoidanceMode::Detour: return "detour";
        case AvoidanceMode::Retry: return "retry";
        case AvoidanceMode::Latched: return "latched";
    }
    return "unknown";
}

double cruiseLimitMps(double maxRangeM) {
    if (!std::isfinite(maxRangeM)) {
        // 距离未知/非有限时不能反解出可信巡航速度；保守按 0 处理，交由控制器停稳。
        return 0.0;
    }
    const double usableRange = std::max(0.0, maxRangeM - kCruiseReserveM);
    const double delayTerm = kCruiseBrakingMps2 * kCruiseDelayS;
    const double speed = std::sqrt(delayTerm * delayTerm + 2.0 * kCruiseBrakingMps2 * usableRange) -
                         delayTerm;
    return std::max(0.0, speed);
}

std::optional<double> modeLimitMps(int zonesPerSide) {
    if (zonesPerSide == 16) {
        return cruiseLimitMps(kShortRangeBudgetM);
    }
    if (zonesPerSide == 32) {
        return cruiseLimitMps(kLongRangeBudgetM);
    }
    // 旧 modeLimit 对非 16/32 直接拒绝；C++ 决策路径用 nullopt，不在控制线程抛异常。
    return std::nullopt;
}

ObstacleEvidence ObstacleEvidence::fromTmf(const TmfObservation& observation, bool hasNewFrame) {
    ObstacleEvidence evidence;
    evidence.sampleTime = observation.header.sampleTime;
    evidence.hasTmf = true;
    evidence.hasNewFrame = hasNewFrame;
    evidence.tmfHeaderValid = observation.header.valid;
    evidence.tmfStatus = observation.status;
    evidence.noReturnConfirmed = observation.status == TmfFrameStatus::ConfirmedNoTarget;
    switch (observation.status) {
        case TmfFrameStatus::ValidMeasurements:
            evidence.inputState = TmfInputState::ValidMeasurements;
            break;
        case TmfFrameStatus::ConfirmedNoTarget:
            evidence.inputState = TmfInputState::ConfirmedNoTarget;
            break;
        case TmfFrameStatus::InvalidMeasurement:
            evidence.inputState = TmfInputState::InvalidMeasurement;
            break;
    }
    return evidence;
}

ObstacleEvidence ObstacleEvidence::fromGuard(const ForwardGuardResult& guard,
                                             RuntimeTime sampleTime, bool hasNewFrame) {
    ObstacleEvidence evidence;
    evidence.sampleTime = sampleTime;
    evidence.hasTmf = true;
    evidence.hasNewFrame = hasNewFrame;
    evidence.tmfHeaderValid = true;
    evidence.inputState = guard.inputState;
    evidence.guard = guard;
    if (guard.inputState == TmfInputState::ConfirmedNoTarget ||
        guard.status == ForwardGuardStatus::NoTarget) {
        evidence.tmfStatus = TmfFrameStatus::ConfirmedNoTarget;
        evidence.noReturnConfirmed = true;
    } else if (guard.inputState == TmfInputState::InvalidMeasurement ||
               guard.status == ForwardGuardStatus::InvalidData) {
        evidence.tmfStatus = TmfFrameStatus::InvalidMeasurement;
    } else {
        evidence.tmfStatus = TmfFrameStatus::ValidMeasurements;
    }
    return evidence;
}

ObstaclePolicy::ObstaclePolicy(ObstaclePolicyConfig config) : config_(config) {}

ObstacleAssessment ObstaclePolicy::evaluate(const ObstacleEvidence& evidence, RuntimeTime now) const {
    ObstacleAssessment assessment;
    if (!evidence.hasTmf) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_missing";
        return assessment;
    }
    if (evidence.sampleTime.nanoseconds() < 0) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_stamp_invalid";
        return assessment;
    }
    const Duration age = now - evidence.sampleTime;
    if (age < ZERO_DURATION) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_timestamp_future";
        return assessment;
    }
    if (age > config_.tmfFreshness) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_stale";
        return assessment;
    }
    if (evidence.inputState == TmfInputState::Stale) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_stale";
        return assessment;
    }
    if (!evidence.tmfHeaderValid) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_header_invalid";
        return assessment;
    }
    if (evidence.tmfStatus == TmfFrameStatus::InvalidMeasurement ||
        evidence.inputState == TmfInputState::InvalidMeasurement) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_invalid_measurement";
        return assessment;
    }

    if (evidence.guard.has_value()) {
        const ForwardGuardResult& guard = *evidence.guard;
        if (guard.inputState == TmfInputState::Stale || guard.status == ForwardGuardStatus::Stale) {
            assessment.stopRequired = true;
            assessment.reason = guard.reason.empty() ? "guard_stale" : guard.reason;
            return assessment;
        }
        if (guard.inputState == TmfInputState::InvalidMeasurement ||
            guard.status == ForwardGuardStatus::InvalidData) {
            assessment.stopRequired = true;
            assessment.reason = guard.reason.empty() ? "guard_invalid" : guard.reason;
            return assessment;
        }
        if (guard.status == ForwardGuardStatus::Disabled) {
            assessment.stopRequired = true;
            assessment.reason = "guard_disabled";
            return assessment;
        }
        if (guard.status == ForwardGuardStatus::Clear ||
            guard.status == ForwardGuardStatus::NoTarget) {
            assessment.observationFresh = true;
            assessment.valid = true;
            assessment.hasObstacle = false;
            assessment.noEchoConfirmed = guard.status == ForwardGuardStatus::NoTarget ||
                                         evidence.tmfStatus == TmfFrameStatus::ConfirmedNoTarget ||
                                         evidence.noReturnConfirmed;
            assessment.nearestLaneDistanceM = guard.nearestLaneDistanceM;
            assessment.lanePointCount = guard.lanePointCount;
            assessment.reason = guard.reason.empty()
                                    ? (guard.status == ForwardGuardStatus::NoTarget ? "no_target" : "clear")
                                    : guard.reason;
            return assessment;
        }
        if (guard.status == ForwardGuardStatus::Obstacle) {
            if (!guard.nearestLaneDistanceM.has_value()) {
                assessment.stopRequired = true;
                assessment.reason = "obstacle_without_distance";
                return assessment;
            }
            assessment.observationFresh = true;
            assessment.valid = true;
            assessment.hasObstacle = true;
            assessment.nearestLaneDistanceM = guard.nearestLaneDistanceM;
            assessment.lanePointCount = guard.lanePointCount;
            assessment.reason = guard.reason.empty() ? "obstacle" : guard.reason;
            return assessment;
        }
        assessment.stopRequired = true;
        assessment.reason = "guard_status_unknown";
        return assessment;
    }

    // 没有 ForwardGuard 的几何/走廊评估时，只有“明确确认无目标”才可以放行；
    // ValidMeasurements 只说明有回波，无法判断是否在本机走廊，因此按未知 fail-closed。
    const bool confirmedNoTarget =
        evidence.tmfStatus == TmfFrameStatus::ConfirmedNoTarget ||
        (evidence.inputState == TmfInputState::ConfirmedNoTarget &&
         evidence.tmfStatus != TmfFrameStatus::ValidMeasurements);
    if (!confirmedNoTarget) {
        assessment.stopRequired = true;
        assessment.reason = "tmf_guard_missing";
        return assessment;
    }
    assessment.observationFresh = true;
    assessment.valid = true;
    assessment.hasObstacle = false;
    assessment.noEchoConfirmed = true;
    assessment.reason = "confirmed_no_target";
    return assessment;
}

}  // namespace boomBirds::navigation
