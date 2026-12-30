#include "flight/Px4Target.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace boomBirds::legacy {

Vec3 limitVector(const Vec3& value, double maximum) {
    const double denominator = std::max(1.0e-8, value.norm());
    const double scale = std::min(1.0, maximum / denominator);
    return value * scale;
}

AttitudeTarget px4Target(double stamp, const std::array<double, 4>& control,
                         std::optional<double> yawFeed, double offset) {
    return px4Target(stamp, control[0], control[1], control[2], control[3], yawFeed, offset);
}

AttitudeTarget px4Target(double stamp, double roll, double pitch, double heading, double thrust,
                         std::optional<double> yawFeed, double offset) {
    const bool valid = std::isfinite(stamp) && std::isfinite(offset) && std::isfinite(roll) &&
                       std::isfinite(pitch) && std::isfinite(heading) && std::isfinite(thrust) &&
                       thrust >= kPx4ThrustMin && thrust <= kPx4ThrustMax &&
                       (!yawFeed.has_value() || std::isfinite(*yawFeed));
    if (!valid) {
        throw std::invalid_argument("invalid attitude target");
    }
    const double yaw = offset - heading;
    // scipy Rotation.from_euler('ZYX', [offset-heading, -pitch, roll]) = Rz(yaw) Ry(-pitch) Rx(roll)。
    const Quaternion q = rotationFromYaw(yaw) *
                         Quaternion{Eigen::AngleAxisd{-pitch, Vec3::UnitY()}} *
                         Quaternion{Eigen::AngleAxisd{roll, Vec3::UnitX()}};
    AttitudeTarget target;
    target.stamp = stamp;
    target.quaternionWxyz = q;
    target.thrust = thrust;
    if (yawFeed.has_value()) {
        target.yawRate = -*yawFeed;
    }
    return target;
}

AttitudeTarget groundTarget(double stamp, const Matrix3& attitude) {
    const double yaw = std::atan2(attitude(1, 0), attitude(0, 0));
    return px4Target(stamp, 0.0, 0.0, yaw, 0.0);
}

}  // namespace boomBirds::legacy
