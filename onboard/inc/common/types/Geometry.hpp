#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace boomBirds {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Quaternion = Eigen::Quaterniond;  ///< 统一使用 w, x, y, z 存储。

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kGravityMps2 = 9.80665;

[[nodiscard]] inline bool isFinite(const Vec3& value) {
    return value.allFinite();
}

[[nodiscard]] inline bool isFinite(const Quaternion& value) {
    return value.coeffs().allFinite() && std::abs(value.norm() - 1.0) <= 1.0e-3;
}

/// 按欧氏范数等比缩放；零向量或未超限时原样返回。
[[nodiscard]] inline Vec3 clampMagnitude(const Vec3& value, double maxMagnitude) {
    if (!(maxMagnitude > 0.0) || !std::isfinite(maxMagnitude)) {
        return Vec3::Zero();
    }
    const double magnitude = value.norm();
    if (magnitude <= maxMagnitude || magnitude == 0.0) {
        return value;
    }
    return value * (maxMagnitude / magnitude);
}

[[nodiscard]] inline double wrapAngleRad(double angleRad) {
    if (!std::isfinite(angleRad)) {
        return angleRad;
    }
    return std::remainder(angleRad, 2.0 * kPi);
}

[[nodiscard]] inline double yawFromRotation(const Quaternion& attitude) {
    const Eigen::Matrix3d rotation = attitude.toRotationMatrix();
    return std::atan2(rotation(1, 0), rotation(0, 0));
}

[[nodiscard]] inline Quaternion rotationFromYaw(double yawRad) {
    return Quaternion{Eigen::AngleAxisd{yawRad, Vec3::UnitZ()}};
}

/// REP-103 ENU 与 PX4/MAVLink NED 的完整轴向重标记（x/y 互换、z 取反）：
/// ENU=(east,north,up) 与 NED=(north,east,down) 的物理方向一致，故两方向使用同一自逆矩阵。
[[nodiscard]] inline Vec3 enuToNedVector(const Vec3& valueEnu) {
    return Vec3{valueEnu.y(), valueEnu.x(), -valueEnu.z()};
}

[[nodiscard]] inline Vec3 nedToEnuVector(const Vec3& valueNed) {
    return Vec3{valueNed.y(), valueNed.x(), -valueNed.z()};
}

/// ENU 偏航角 θ 与 NED 偏航角 ψ 的关系：ψ = π/2 - θ - yawOffset。
[[nodiscard]] inline double enuYawToNed(double yawEnuRad, double yawOffsetRad) {
    return wrapAngleRad(kPi * 0.5 - yawEnuRad - yawOffsetRad);
}

}  // namespace boomBirds
