#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::navigation {

/// 主动扫描两次曝光之间的相对运动/转角门限（旧 rmuc2027_active_scan）。
inline constexpr double kActiveScanMinBaselineRad = 0.44;
inline constexpr double kActiveScanHorizontalToleranceM = 0.11;
inline constexpr double kActiveScanVerticalToleranceM = 0.09;
inline constexpr double kActiveScanYawToleranceRad = 0.05;
inline constexpr double kActiveScanMaxNormalizedError = 1.0;

/// 一次曝光位姿。位置 ENU 米；yaw/pitch/roll 为弧度。旧 _pose 要求所有分量有限，
/// 因此即使只使用 x/y/z/yaw，也保留 pitch/roll 并参与保守有限性检查。
struct ActiveScanPose {
    Vec3 positionEnuM{Vec3::Zero()};
    double yawRad{0.0};
    double pitchRad{0.0};
    double rollRad{0.0};

    [[nodiscard]] bool allFinite() const noexcept {
        return positionEnuM.allFinite() && std::isfinite(yawRad) && std::isfinite(pitchRad) &&
               std::isfinite(rollRad);
    }
};

/// 一次全场检索曝光结果。ok=false 或 pose 缺失/非有限即视为无效视角（保守拒绝）。
struct ActiveScanView {
    bool ok{false};
    std::optional<ActiveScanPose> pose;
};

/// 第一次曝光时机头水平坐标系下的相对位移，分量顺序为 前、左、上（米）。
/// 与旧调用方 motion = Rz(-yaw_first) * (p_last - p_first) 一致。
struct ActiveScanMotion {
    Vec3 displacementFirstHeadingFrameM{Vec3::Zero()};
};

/// 两次曝光扣除扫描转角与机体位移后的位姿残差（位置米、偏航弧度）。
struct ActiveScanDelta {
    Vec3 positionDeltaM{Vec3::Zero()};
    double yawDeltaRad{0.0};
};

/// 配对结果：firstIndex 为复核所选的较早曝光下标，lastIndex 恒为最新曝光下标。
struct ActiveScanPair {
    std::size_t firstIndex{0};
    std::size_t lastIndex{0};
};

/// 旧 rmuc2027_active_scan.difference/selectPair 的可移植 C++ 迁移（无图像/无 ROS 依赖）。
/// 单线程纯函数；所有非法/非有限输入保守拒绝（返回 nullopt）而不是产生 NaN 配对。
class ActiveScan {
public:
    using AngleProvider = std::function<double(std::size_t firstIndex, std::size_t lastIndex)>;
    using DisplacementProvider =
        std::function<std::optional<ActiveScanMotion>(std::size_t firstIndex, std::size_t lastIndex)>;

    /// 与旧 _wrap 一致：atan2(sin(a), cos(a))；非有限输入返回 NaN。
    [[nodiscard]] static double wrapAngle(double angleRad) noexcept;

    /// 旧 difference(first, last, turn, motion)：motion 在第一次曝光机头系（前、左、上）表达，
    /// 先按 first.yaw 旋转到 ENU 后从位置差中扣除；再扣除扫描转角 turn 并 wrap 偏航差。
    /// 任一输入非有限返回 nullopt。
    [[nodiscard]] static std::optional<ActiveScanDelta> difference(
        const ActiveScanPose& first, const ActiveScanPose& last, double turnRad,
        const std::optional<ActiveScanMotion>& motion = std::nullopt);

    /// 旧 selectPair(views, angle, displacement)：只复核最新曝光 views.back()，对每个较早有效曝光 i：
    ///   - 扫描转角 / 两视角偏航差绝对值均须 >= 0.44 rad（跨 ±π 用 wrap 后比较，两条件同时检查）；
    ///   - 若提供 displacement，则必须返回 3 分量有限位移，否则跳过该候选；
    ///   - 残差归一化误差 max(|Δxy|/0.11, |Δz|/0.09, |Δyaw|/0.05) <= 1.0；
    ///   - 取误差最小者；并列保留较小下标（严格小于才替换）。
    /// views 少于 2、最新视角无效、angle 回调为空或所有候选被拒时返回 nullopt。
    /// angle 为必须提供的回调（空回调抛 std::invalid_argument）；displacement 为空表示不做位移补偿。
    [[nodiscard]] static std::optional<ActiveScanPair> selectPair(
        const std::vector<ActiveScanView>& views, const AngleProvider& angle,
        const DisplacementProvider& displacement = {});

private:
    [[nodiscard]] static std::optional<ActiveScanPose> validPose(const ActiveScanView& view);
};

}  // namespace boomBirds::navigation
