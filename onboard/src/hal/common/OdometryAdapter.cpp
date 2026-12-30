#include "hal/common/OdometryAdapter.hpp"

#include <cmath>

namespace boomBirds {

std::optional<NavigationState> adaptOdometry(const config::OdometryConfig& input, const OdometrySample& sample) {
    const double norm = sample.orientation.norm();
    if (!sample.position.allFinite() || !sample.linear.allFinite() || !std::isfinite(norm) || norm < 1e-6 ||
        (!input.worldFrame.empty() && sample.worldFrame != input.worldFrame) ||
        (!input.childFrame.empty() && sample.childFrame != input.childFrame)) {
        return std::nullopt;
    }
    const Quaternion rotation = sample.orientation.normalized();
    NavigationState nav;
    nav.positionEnuM = sample.position;
    nav.attitudeBodyFluToWorldEnu = rotation;
    switch (input.source) {
        case config::OdometrySource::EgoEnu:
            // 旧 pose_adapter 的 odom_ego 即使 child_frame_id 是机体名，速度数值仍为世界系。
            nav.velocityEnuMps = sample.linear;
            break;
        case config::OdometrySource::BodyFlu:
            nav.velocityEnuMps = rotation * sample.linear;
            break;
        case config::OdometrySource::OpenVinsImu:
            if (!input.bodyOriginInImuM || !input.bodyToImu || !sample.angular.allFinite() ||
                !input.bodyToImu->coeffs().allFinite() || std::abs(input.bodyToImu->norm() - 1.0) > 1e-6) {
                return std::nullopt;
            }
            nav.positionEnuM += rotation * *input.bodyOriginInImuM;
            nav.attitudeBodyFluToWorldEnu = (rotation * *input.bodyToImu).normalized();
            nav.velocityEnuMps = rotation * (sample.linear + sample.angular.cross(*input.bodyOriginInImuM));
            break;
        default:
            return std::nullopt;
    }
    if (!nav.positionEnuM.allFinite() || !nav.velocityEnuMps.allFinite()) {
        return std::nullopt;
    }
    nav.yawEnuRad = yawFromRotation(nav.attitudeBodyFluToWorldEnu);
    return nav;
}

}  // namespace boomBirds
