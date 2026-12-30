#include "navigation/mapping/PoseContinuity.hpp"

#include <cmath>
#include <stdexcept>

namespace boomBirds::navigation {
namespace {

constexpr double kPoseStepMaxDtS = 0.34;
constexpr double kPoseStepPositionMarginM = 0.03;
constexpr double kPoseStepYawMarginRad = 0.02;
constexpr double kRelockMaxAgeS = 8.0;
constexpr double kRelockMaxAnchorAgeS = 0.75;
constexpr double kRelockMinDtS = 0.08;
constexpr double kRelockMaxDtS = 0.35;
constexpr double kRelockSpeedLimitMps = 0.35;
constexpr double kRelockSpinLimitRadps = 0.25;

bool planarPoseFinite(const PlanarPose& pose) {
    return pose.positionEnuM.allFinite() && std::isfinite(pose.yawRad) &&
           std::isfinite(pose.pitchRad) && std::isfinite(pose.rollRad);
}

Vec3 rotateByYaw(const Vec3& value, double yawRad) {
    const double c = std::cos(yawRad);
    const double s = std::sin(yawRad);
    return Vec3(c * value.x() - s * value.y(), s * value.x() + c * value.y(), value.z());
}

}  // namespace

PlanarTransform poseDelta(const PlanarPose& local, const PlanarPose& reference) {
    if (!planarPoseFinite(local) || !planarPoseFinite(reference)) {
        throw std::invalid_argument("poseDelta: local/reference pose must be finite");
    }
    PlanarTransform transform;
    // 旧实现 yaw = reference.yaw - local.yaw，不在此处 wrap；fromLocal 输出 yaw 时再 wrap。
    transform.yawRad = reference.yawRad - local.yawRad;
    transform.translationM = reference.positionEnuM - rotateByYaw(local.positionEnuM, transform.yawRad);
    return transform;
}

PlanarPose fromLocal(const PlanarPose& local, const PlanarTransform& transform) {
    if (!planarPoseFinite(local) || !std::isfinite(transform.yawRad) ||
        !transform.translationM.allFinite()) {
        throw std::invalid_argument("fromLocal: local pose and transform must be finite");
    }
    PlanarPose result;
    result.positionEnuM = rotateByYaw(local.positionEnuM, transform.yawRad) + transform.translationM;
    result.yawRad = wrapAngleRad(local.yawRad + transform.yawRad);
    result.pitchRad = local.pitchRad;
    result.rollRad = local.rollRad;
    return result;
}

bool plausiblePoseStep(const PlanarPose& oldPose, const PlanarPose& newPose, double dtSeconds,
                       double speedLimitMps, double spinLimitRadps) {
    if (!planarPoseFinite(oldPose) || !planarPoseFinite(newPose) || !std::isfinite(dtSeconds) ||
        !std::isfinite(speedLimitMps) || !std::isfinite(spinLimitRadps)) {
        return false;
    }
    if (speedLimitMps < 0.0 || spinLimitRadps < 0.0) {
        return false;
    }
    if (!(dtSeconds > 0.0 && dtSeconds <= kPoseStepMaxDtS)) {
        return false;
    }
    const double distanceM = (newPose.positionEnuM - oldPose.positionEnuM).norm();
    const double yawDeltaRad = std::abs(wrapAngleRad(newPose.yawRad - oldPose.yawRad));
    return distanceM <= kPoseStepPositionMarginM + speedLimitMps * dtSeconds &&
           yawDeltaRad <= kPoseStepYawMarginRad + spinLimitRadps * dtSeconds;
}

bool canRelockFromHold(const TimedPlanarPose& last, const std::optional<TimedPlanarPose>& before,
                       double ageSeconds, double anchorAgeSeconds) {
    if (!before.has_value() || !std::isfinite(ageSeconds) || !std::isfinite(anchorAgeSeconds) ||
        !std::isfinite(last.timestampSeconds) || !std::isfinite(before->timestampSeconds) ||
        !planarPoseFinite(last.pose) || !planarPoseFinite(before->pose)) {
        return false;
    }
    if (!(ageSeconds > 0.0 && ageSeconds <= kRelockMaxAgeS) ||
        anchorAgeSeconds > kRelockMaxAnchorAgeS) {
        return false;
    }
    const double dtSeconds = last.timestampSeconds - before->timestampSeconds;
    if (!(dtSeconds >= kRelockMinDtS && dtSeconds <= kRelockMaxDtS)) {
        return false;
    }
    const double distanceM = (last.pose.positionEnuM - before->pose.positionEnuM).norm();
    const double yawDeltaRad = std::abs(wrapAngleRad(last.pose.yawRad - before->pose.yawRad));
    return distanceM < kRelockSpeedLimitMps * dtSeconds &&
           yawDeltaRad < kRelockSpinLimitRadps * dtSeconds;
}

}  // namespace boomBirds::navigation
