#pragma once

#include <optional>

#include "common/types/Geometry.hpp"

namespace boomBirds::navigation {

/// 平面（偏航）位姿；位置 ENU 米、姿态角弧度。与旧 rmuc2027_track 的 6 分量位姿前 4 项对应，
/// pitch/roll 仅用于 fromLocal 透传，不参与平面变换。
struct PlanarPose {
    Vec3 positionEnuM{Vec3::Zero()};
    double yawRad{0.0};
    double pitchRad{0.0};
    double rollRad{0.0};
};

/// 局部系 -> 参考系的平面刚体变换：Rz(yawRad) * local.position + translationM。
struct PlanarTransform {
    double yawRad{0.0};
    Vec3 translationM{Vec3::Zero()};
};

struct TimedPlanarPose {
    double timestampSeconds{0.0};
    PlanarPose pose;
};

/// 旧 rmuc2027_track 中可移植的纯位姿逻辑（VIO 轨迹连续性/失锁锚点判定）。
/// 不包含 EdgeMap/竞争偏航/图像配准等视觉依赖部分；非有限输入一律保守拒绝或抛异常。
/// poseDelta/fromLocal 非有限输入抛 std::invalid_argument（属于调用方编程错误）。
[[nodiscard]] PlanarTransform poseDelta(const PlanarPose& local, const PlanarPose& reference);
[[nodiscard]] PlanarPose fromLocal(const PlanarPose& local, const PlanarTransform& transform);

/// 旧 plausible(old, new, dt, speed=5.5, spin=2.25)：
/// 要求 0 < dt <= 0.34 s、|Δposition| <= 0.03 + speed*dt、|wrap(Δyaw)| <= 0.02 + spin*dt。
/// 任一输入非有限、dt 越界或限值为负时返回 false（保守拒绝）。
[[nodiscard]] bool plausiblePoseStep(const PlanarPose& oldPose, const PlanarPose& newPose,
                                     double dtSeconds, double speedLimitMps = 5.5,
                                     double spinLimitRadps = 2.25);

/// 旧 canRelock(last, before, age, anchorAge)：仅允许低速停留后的旧位姿作为局部搜索种子。
/// 要求 before 存在、0 < age <= 8 s、anchorAge <= 0.75 s、0.08 <= dt <= 0.35 s、
/// |Δposition| < 0.35*dt、|wrap(Δyaw)| < 0.25*dt。非有限输入返回 false（旧 NaN anchorAge 可能漏过，
/// 新实现保守拒绝）。
[[nodiscard]] bool canRelockFromHold(const TimedPlanarPose& last,
                                     const std::optional<TimedPlanarPose>& before,
                                     double ageSeconds, double anchorAgeSeconds);

}  // namespace boomBirds::navigation
