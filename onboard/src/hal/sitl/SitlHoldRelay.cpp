#include "hal/sitl/SitlHoldRelay.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace boomBirds::sitl {
namespace {

bool validConfig(const SitlHoldRelayConfig& config) {
    return std::isfinite(config.holdLockMinAltitudeAglM) && config.holdLockMinAltitudeAglM > 0.0 &&
           std::isfinite(config.handoffMaxDistanceM) && config.handoffMaxDistanceM > 0.0 &&
           std::isfinite(config.poseTimeoutS) && config.poseTimeoutS > 0.0;
}

bool finiteTime(double nowS) {
    return std::isfinite(nowS) && nowS >= 0.0;
}

}  // namespace

const char* toString(HoldRelayAction action) {
    switch (action) {
        case HoldRelayAction::Suppress: return "suppress";
        case HoldRelayAction::PublishHold: return "publish_hold";
        case HoldRelayAction::Forward: return "forward";
        case HoldRelayAction::RejectHandoff: return "reject_handoff";
    }
    return "unknown";
}

bool sitlHandoffAllowed(const Vec3& commandRosM, const Vec3& positionRosM, double maxDistanceM) {
    if (!std::isfinite(maxDistanceM) || maxDistanceM <= 0.0) {
        return false;
    }
    if (!commandRosM.allFinite() || !positionRosM.allFinite()) {
        return false;
    }
    return (commandRosM - positionRosM).norm() <= maxDistanceM;
}

SitlHoldRelay::SitlHoldRelay(SitlHoldRelayConfig config) : config_(config) {
    if (!validConfig(config_)) {
        throw std::invalid_argument("SitlHoldRelay: invalid hold/handoff/timeout config");
    }
}

void SitlHoldRelay::observePose(const Vec3& positionRosM, double nowS) {
    if (!positionRosM.allFinite() || !finiteTime(nowS)) {
        return;
    }
    // 时间回退视为时钟异常：忽略该样本，避免用过旧/未来位姿锁定悬停或放行接管。
    if (latestPoseTimeS_.has_value() && nowS < *latestPoseTimeS_) {
        return;
    }
    latestPose_ = positionRosM;
    latestPoseTimeS_ = nowS;
    if (!hold_.has_value() && positionRosM.z() >= config_.holdLockMinAltitudeAglM) {
        hold_ = positionRosM;
    }
}

bool SitlHoldRelay::poseFresh(double nowS) const {
    if (!latestPose_.has_value() || !latestPoseTimeS_.has_value() || !finiteTime(nowS)) {
        return false;
    }
    const double ageS = nowS - *latestPoseTimeS_;
    return ageS >= 0.0 && ageS <= config_.poseTimeoutS;
}

HoldRelayDecision SitlHoldRelay::holdSetpoint(double nowS) const {
    HoldRelayDecision decision;
    if (!hold_.has_value()) {
        decision.action = HoldRelayAction::Suppress;
        decision.reason = "hold_not_locked";
        return decision;
    }
    if (forwarding_) {
        decision.action = HoldRelayAction::Suppress;
        decision.reason = "forwarding";
        return decision;
    }
    if (!poseFresh(nowS)) {
        decision.action = HoldRelayAction::Suppress;
        decision.reason = "pose_stale";
        return decision;
    }
    decision.action = HoldRelayAction::PublishHold;
    decision.reason = "hold_ready";
    decision.position = *hold_;
    return decision;
}

HoldRelayDecision SitlHoldRelay::onEgoTarget(bool trajectoryReady, const Vec3& targetRosM,
                                             double nowS) {
    HoldRelayDecision decision;
    decision.position = targetRosM;
    if (!hold_.has_value() || !latestPose_.has_value()) {
        // 旧实现：未锁定悬停或没有位姿时直接丢弃 EGO 目标。
        decision.action = HoldRelayAction::Suppress;
        decision.reason = "hold_not_locked";
        return decision;
    }
    if (!trajectoryReady) {
        // 旧实现：已在转发时对非 READY 状态也原样透传，避免已接管后误停发。
        if (forwarding_) {
            decision.action = HoldRelayAction::Forward;
            decision.reason = "forwarding_non_ready_passthrough";
        } else {
            decision.action = HoldRelayAction::Suppress;
            decision.reason = "trajectory_not_ready";
        }
        return decision;
    }
    if (forwarding_) {
        decision.action = HoldRelayAction::Forward;
        decision.reason = "forwarding";
        return decision;
    }
    if (!poseFresh(nowS)) {
        decision.action = HoldRelayAction::RejectHandoff;
        decision.reason = "pose_stale";
        return decision;
    }
    if (!targetRosM.allFinite()) {
        decision.action = HoldRelayAction::RejectHandoff;
        decision.reason = "target_nonfinite";
        return decision;
    }
    if (!sitlHandoffAllowed(targetRosM, *latestPose_, config_.handoffMaxDistanceM)) {
        decision.action = HoldRelayAction::RejectHandoff;
        decision.reason = "handoff_distance_exceeded";
        return decision;
    }
    // 首次满足接管条件即锁定转发；之后不再用距离门拒绝后续轨迹点。
    forwarding_ = true;
    decision.action = HoldRelayAction::Forward;
    decision.reason = "handoff";
    return decision;
}

void SitlHoldRelay::reset() {
    hold_.reset();
    latestPose_.reset();
    latestPoseTimeS_.reset();
    forwarding_ = false;
}

}  // namespace boomBirds::sitl
