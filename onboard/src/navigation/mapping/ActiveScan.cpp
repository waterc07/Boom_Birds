#include "navigation/mapping/ActiveScan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace boomBirds::navigation {
namespace {

bool validDisplacement(const ActiveScanMotion& motion) {
    return motion.displacementFirstHeadingFrameM.allFinite();
}

}  // namespace

double ActiveScan::wrapAngle(double angleRad) noexcept {
    if (!std::isfinite(angleRad)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return std::atan2(std::sin(angleRad), std::cos(angleRad));
}

std::optional<ActiveScanPose> ActiveScan::validPose(const ActiveScanView& view) {
    if (!view.ok || !view.pose.has_value() || !view.pose->allFinite()) {
        return std::nullopt;
    }
    return *view.pose;
}

std::optional<ActiveScanDelta> ActiveScan::difference(const ActiveScanPose& first,
                                                      const ActiveScanPose& last, double turnRad,
                                                      const std::optional<ActiveScanMotion>& motion) {
    if (!first.allFinite() || !last.allFinite() || !std::isfinite(turnRad)) {
        return std::nullopt;
    }
    if (motion && !validDisplacement(*motion)) {
        return std::nullopt;
    }
    ActiveScanDelta delta;
    delta.positionDeltaM = last.positionEnuM - first.positionEnuM;
    if (motion) {
        const Vec3& displacement = motion->displacementFirstHeadingFrameM;
        const double c = std::cos(first.yawRad);
        const double s = std::sin(first.yawRad);
        // 机头系（前 x、左 y、上 z） -> ENU：Rz(yaw) 作用于水平分量，z 不变。
        const Vec3 rotated(c * displacement.x() - s * displacement.y(),
                           s * displacement.x() + c * displacement.y(), displacement.z());
        delta.positionDeltaM -= rotated;
    }
    delta.yawDeltaRad = wrapAngle((last.yawRad - first.yawRad) - turnRad);
    if (!delta.positionDeltaM.allFinite() || !std::isfinite(delta.yawDeltaRad)) {
        return std::nullopt;
    }
    return delta;
}

std::optional<ActiveScanPair> ActiveScan::selectPair(const std::vector<ActiveScanView>& views,
                                                     const AngleProvider& angle,
                                                     const DisplacementProvider& displacement) {
    if (!angle) {
        throw std::invalid_argument("ActiveScan::selectPair: angle provider is required");
    }
    if (views.size() < 2) {
        return std::nullopt;
    }
    const std::size_t lastIndex = views.size() - 1;
    const std::optional<ActiveScanPose> last = validPose(views[lastIndex]);
    if (!last.has_value()) {
        return std::nullopt;
    }

    double bestError = std::numeric_limits<double>::infinity();
    std::size_t bestIndex = 0;
    bool found = false;
    for (std::size_t i = 0; i < lastIndex; ++i) {
        const std::optional<ActiveScanPose> first = validPose(views[i]);
        if (!first.has_value()) {
            continue;
        }
        const double turnRad = angle(i, lastIndex);
        if (!std::isfinite(turnRad) ||
            std::abs(wrapAngle(turnRad)) < kActiveScanMinBaselineRad ||
            std::abs(wrapAngle(last->yawRad - first->yawRad)) < kActiveScanMinBaselineRad) {
            continue;
        }
        std::optional<ActiveScanMotion> motion;
        if (displacement) {
            motion = displacement(i, lastIndex);
            if (!motion.has_value() || !validDisplacement(*motion)) {
                continue;
            }
        }
        const std::optional<ActiveScanDelta> delta = difference(*first, *last, turnRad, motion);
        if (!delta.has_value()) {
            continue;
        }
        const double horizontalError =
            std::hypot(delta->positionDeltaM.x(), delta->positionDeltaM.y()) /
            kActiveScanHorizontalToleranceM;
        const double verticalError =
            std::abs(delta->positionDeltaM.z()) / kActiveScanVerticalToleranceM;
        const double yawError = std::abs(delta->yawDeltaRad) / kActiveScanYawToleranceRad;
        const double error = std::max({horizontalError, verticalError, yawError});
        if (error <= kActiveScanMaxNormalizedError && (!found || error < bestError)) {
            found = true;
            bestError = error;
            bestIndex = i;
        }
    }
    if (!found) {
        return std::nullopt;
    }
    return ActiveScanPair{bestIndex, lastIndex};
}

}  // namespace boomBirds::navigation
