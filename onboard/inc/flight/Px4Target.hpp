#pragma once

#include <array>
#include <optional>

#include "common/types/Geometry.hpp"

namespace boomBirds::legacy {

/// 旧 rmuc2027_flight_core.py 的 AttitudeTarget。quaternionWxyz 为 PX4 本地 NED/FRD 姿态。
struct AttitudeTarget {
    double stamp{0.0};
    Quaternion quaternionWxyz{Quaternion::Identity()};
    double thrust{0.0};
    std::optional<double> yawRate{};  ///< 旧 yawFeed 取负；未提供 yawFeed 时为 nullopt
};

inline constexpr double kPx4ThrustMin = 0.0;
inline constexpr double kPx4ThrustMax = 0.78;

/// 旧 limit(value, maximum)：按欧氏范数等比缩放，分母下限 1e-8；零向量原样返回。
/// 与旧实现一致，本函数不验证有限性（NaN/inf 传播由调用方/后续门控负责）。
[[nodiscard]] Vec3 limitVector(const Vec3& value, double maximum);

/// 旧 px4Target(stamp, control, yawFeed=None, *, offset=0.)。
/// control = (roll, pitch, heading, thrust)；旧公式：
///   yaw = offset - heading，q = Rz(yaw) * Ry(-pitch) * Rx(roll)，rate = -yawFeed。
/// 校验：stamp/offset/roll/pitch/heading/thrust 有限，0 <= thrust <= 0.78，yawFeed 存在时必须有限；
/// 违反时抛 std::invalid_argument("invalid attitude target")。
[[nodiscard]] AttitudeTarget px4Target(double stamp, const std::array<double, 4>& control,
                                       std::optional<double> yawFeed = std::nullopt,
                                       double offset = 0.0);
[[nodiscard]] AttitudeTarget px4Target(double stamp, double roll, double pitch, double heading,
                                       double thrust, std::optional<double> yawFeed = std::nullopt,
                                       double offset = 0.0);

/// 旧 groundTarget(stamp, attitude)：输入为 PX4 局部 FLU 姿态矩阵；取 yaw=atan2(R[1,0], R[0,0])，
/// 输出零推力、roll=pitch=0、无偏航率（px4Target(stamp,(0,0,yaw,0))）。
[[nodiscard]] AttitudeTarget groundTarget(double stamp, const Matrix3& attitude);

}  // namespace boomBirds::legacy
