#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "perception/tof/ForwardGuard.hpp"

namespace boomBirds::navigation {

/// 避障决策模式。Clear/Slow 仍允许前进但受速度上限约束；Stop/Retry/Retreat/Latched
/// 当前周期必须停止向原目标前进。Latched 为永久闭锁，调用方只能新建 supervisor。
enum class AvoidanceMode : std::uint8_t {
    Clear = 0,
    Slow = 1,
    Stop = 2,
    Retreat = 3,
    Detour = 4,
    Retry = 5,
    Latched = 6,
};

[[nodiscard]] const char* toString(AvoidanceMode mode);

/// 旧 rmuc2027_avoid.py〔cruise_limit〕：为转向/定位误差预留 0.75 m，0.25 s 响应延迟，
/// 按 a=3.6 m/s² 制动距离反解允许巡航速度：v*delay + v²/(2a) <= range - reserve。
/// 输入米，输出 m/s；非法/非有限 range 保守返回 0。
[[nodiscard]] double cruiseLimitMps(double maxRangeM = 2.30);

/// 旧〔modeLimit〕：16×16 以 3 m 制动预算，32×32 以 2.3 m；仅接受 16/32。
[[nodiscard]] std::optional<double> modeLimitMps(int zonesPerSide);

/// 局部障碍证据。ForwardGuard 已用当前位姿/目标完成 TMF 投影与走廊判定；
/// obstacleCloudEnuM 为投影后的水平障碍点（ENU 米，非伪造：缺失时绕行 planning 失败闭锁）。
struct ObstacleEvidence {
    RuntimeTime sampleTime{};  ///< TMF 采样时刻（业务时域，不是接收时刻）。
    bool hasTmf{false};
    bool hasNewFrame{false};      ///< 本控制周期是否收到新帧。
    bool tmfHeaderValid{false};
    TmfFrameStatus tmfStatus{TmfFrameStatus::InvalidMeasurement};
    TmfInputState inputState{TmfInputState::Stale};
    bool noReturnConfirmed{false};  ///< 仅来源明确确认的整帧无目标；全零未知帧不得置 true。
    std::optional<ForwardGuardResult> guard;
    std::vector<Vec2> obstacleCloudEnuM;  ///< 供 Detour 规划器使用的走廊/障碍投影点。

    /// 从 TmfObservation 构造保守证据（无 guard 时仅 ConfirmedNoTarget 可放行）。
    [[nodiscard]] static ObstacleEvidence fromTmf(const TmfObservation& observation, bool hasNewFrame);
    /// 从 ForwardGuardResult 与采样时间构造证据；无原始帧状态时按 guard.inputState 映射。
    [[nodiscard]] static ObstacleEvidence fromGuard(const ForwardGuardResult& guard,
                                                    RuntimeTime sampleTime, bool hasNewFrame);
};

struct ObstaclePolicyConfig {
    /// 旧 Avoidance 的 t-self.last > .2 s 视为陈旧；与 FlightTimingConfig.tmfFreshness 默认一致。
    Duration tmfFreshness{milliseconds(200)};
    /// 旧 threshold：nearest > dist + .14 时放行（目标剩余距离外仍有障碍不算挡路）。
    double targetMarginM{0.14};
    /// 旧 bypass 速度上限 speedGuard=.92 m/s。
    double bypassSpeedLimitMps{0.92};
    /// 旧 cruise_limit 的制动预算参数，仅用于 modeLimit/cruiseLimit，不重算 Guard 制动距离。
    double cruiseMaxRangeM{2.30};
    double shortRangeMaxRangeM{3.0};
};

struct ObstacleAssessment {
    bool observationFresh{false};  ///< 在 tmfFreshness 内且来源/状态有效。
    bool valid{false};             ///< 可用于避障决策。
    bool hasObstacle{false};
    bool noEchoConfirmed{false};   ///< 明确确认无目标，而不是未知/丢区。
    bool stopRequired{false};      ///< 丢失/过期/丢区/未知/证据冲突时 fail-closed。
    std::optional<double> nearestLaneDistanceM;
    std::size_t lanePointCount{0};
    std::string reason;
};

/// 无状态障碍策略：把 TMF/ForwardGuard 结果映射为保守风险判定。
/// 线程/调用约束：每实例只由控制线程串行调用；不访问设备/图像/真值。
class ObstaclePolicy {
public:
    explicit ObstaclePolicy(ObstaclePolicyConfig config = {});

    /// 关键保守规则：无数据、未来时间戳、超时、丢区/无效帧、未评估的 ValidMeasurements、
    /// Guard Disabled/InvalidData/Stale/Obstacle 无距离，均 stopRequired=true；不会当作净空。
    [[nodiscard]] ObstacleAssessment evaluate(const ObstacleEvidence& evidence, RuntimeTime now) const;

    [[nodiscard]] const ObstaclePolicyConfig& config() const { return config_; }

private:
    ObstaclePolicyConfig config_;
};

}  // namespace boomBirds::navigation
