#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/AlgorithmConfig.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"

namespace boomBirds {

/// 前向走廊检查结果。InvalidData/Stale/Obstacle 是停机类结果；Clear/NoTarget 放行；
/// Disabled 表示配置关闭，本模块不参与判定。
enum class ForwardGuardStatus : std::uint8_t {
    Clear = 0,
    NoTarget = 1,
    Obstacle = 2,
    InvalidData = 3,
    Stale = 4,
    Disabled = 5,
};

[[nodiscard]] const char* toString(ForwardGuardStatus status);

struct ForwardGuardResult {
    using Status = ForwardGuardStatus;

    ForwardGuardStatus status{ForwardGuardStatus::InvalidData};
    TmfInputState inputState{TmfInputState::InvalidMeasurement};
    /// 走廊内最近点的距离（米）：静态航向走廊为沿航向纵向距离，目标/速度走廊为水平欧氏距离。
    /// 走廊内无有效点时为空。
    std::optional<double> nearestLaneDistanceM;
    /// 按水平速度计算的停机距离：v*reactionTime + v^2/(2*brakingDecel) + stopMargin。
    /// 供日志/上层判断使用；Disabled 且速度无效时为 0。
    double requiredStopDistanceM{0.0};
    /// 进入 corridor lane 的有效分区数。
    std::size_t lanePointCount{0};
    /// 机器可读原因标识（含 invalid_measurement_not_stopping / tmf_stale_not_stopping 等）。
    std::string reason;
};

/// 前向 TMF8829 走廊安全检查。
/// 投影移植旧 `rmuc2027_tof_input.project`：有效轴向深度 -> 机体系局部点 -> 世界 ENU，
/// 用世界高度带与航向/目标/速度走廊筛选，再结合停机距离与目标航段判定障碍。
/// 无效/过期输入默认停机；stopOnInvalidTmf/stopOnStaleTmf=false 时仍返回 InvalidData/Stale，
/// 仅 reason 标注 not_stopping，便于上层显式决定是否忽略。
class ForwardGuard {
public:
    /// tmfFreshness 缺省 200 ms（旧实现的 0.2 s 阈值，与 FlightTimingConfig 默认值一致）。
    ForwardGuard(config::ForwardGuardConfig config, Tmf8829Geometry geometry,
                 Duration tmfFreshness = milliseconds(200));

    /// navigation 提供位置/速度/yaw 与（回退）姿态；telemetry 提供优先姿态。
    /// missionReference.targetPositionEnuM 为当前航段目标（ENU 米）；速度取 navigation.velocityEnuMps，
    /// 不使用 missionReference.targetVelocityEnuMps。
    [[nodiscard]] ForwardGuardResult evaluate(const TmfObservation& observation,
                                              const NavigationState& navigation,
                                              const VehicleTelemetry& telemetry,
                                              const MissionReference& missionReference,
                                              RuntimeTime now, bool hasNewFrame) const;

    /// 运行时用采样位姿将回波放到 ENU，再相对当前飞机位置检查当前航段和制动走廊。
    /// 有实测回波但缺少采样位姿时返回 InvalidData，不用当前姿态替代。
    [[nodiscard]] ForwardGuardResult evaluateAtCapture(const TmfObservation& observation,
                                                       const NavigationState& navigation,
                                                       const std::optional<NavigationState>& capture,
                                                       const MissionReference& missionReference,
                                                       RuntimeTime now, bool hasNewFrame) const;

    [[nodiscard]] const config::ForwardGuardConfig& config() const { return config_; }
    [[nodiscard]] const Tmf8829Geometry& geometry() const { return geometry_; }
    [[nodiscard]] Duration tmfFreshness() const { return freshness_; }

private:
    config::ForwardGuardConfig config_;
    Tmf8829Geometry geometry_;
    Duration freshness_;
};

}  // namespace boomBirds
