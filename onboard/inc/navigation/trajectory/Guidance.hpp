#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "navigation/trajectory/PathTiming.hpp"
#include "navigation/trajectory/RoutePlan.hpp"

namespace boomBirds::navigation {

/// 轨迹播放器生命周期（与 MissionManager 的 Idle/Active/终态对应，但不管 Start/Cancel/来源）。
enum class TrajectoryState : std::uint8_t { Idle = 0, Active = 1, Completed = 2, Failed = 3 };

/// 航点路线阶段。Return 是旧式逆序返航（映射到 MissionPhase::Transit 的返航子阶段）。
enum class TrajectoryPhase : std::uint8_t {
    Idle = 0,
    Takeoff = 1,
    Transit = 2,
    Hold = 3,
    Return = 4,
    Landing = 5,
    WaitDisarm = 6,
    Completed = 7,
    Failed = 8,
};

[[nodiscard]] const char* toString(TrajectoryState state);
[[nodiscard]] const char* toString(TrajectoryPhase phase);

/// 路径轨迹参考（EGO/重定时样条）选项。
struct PathReferenceOptions {
    double maxCommandSpeedMps{0.0};  ///< 任务级速度上限；0 表示沿用控制器配置上限。
    bool docking{false};              ///< 仅在最终进近/降落目标=home 时为 true。
    std::optional<double> yawEnuRad{};  ///< 显式航向；为空按速度切线；静止且无显式航向时 yawRequired=false。
};

/// 每 tick 从采样轨迹生成 MissionReference：位置/速度/加速度取路径在 age 处采样（夹到端点），
/// 航向按显式值或速度切线，maxCommandSpeedMps/docking 原样写入。
/// 非法路径/非有限 age/负或非有限 maxCommandSpeedMps 抛 TrajectoryError。
[[nodiscard]] MissionReference makePathMissionReference(const PathSamples& path, double ageSeconds,
                                                        RuntimeTime now, std::uint64_t sequence,
                                                        const PathReferenceOptions& options = {});

/// 航点/旧式返航路线的每 tick 参考播放器。
/// 所有权/线程：调用者持有本对象；内部拷贝 RoutePlan 与返航段，不读写外部状态、不加锁，
/// 只能在单一控制线程串行调用 update()/begin()/requestLand()/fail()/reset()。
/// 失败语义：
///  - 构造/begin 前校验路线；非法抛 RouteError。
///  - Active 期间 now 回退 -> Failed("clock_non_monotonic")（相等允许；begin() 建立基线）。
///  - Landing/WaitDisarm 且 sessionActive 时：armed=false 且未确认 landedKnown&&landed ->
///    Failed("unexpected_disarm")；landedKnown&&landed -> WaitDisarm；WaitDisarm 接地上锁 -> Completed。
///  - sessionActive=false 冻结所有阶段推进/保持计时/降落与 disarm 监视，但仍输出当前阶段有效参考。
///  - guardBlocked 仅 Takeoff/Transit/Hold/Return 生效：冻结进度、清空 Hold 计时、参考位置保持为当前
///    导航位置（非有限时回退阶段目标），yaw 与速度上限保持阶段定义；Landing/WaitDisarm 忽略 guard。
///  - 终态后 update 返回 header.valid=false；fail()/requestLand() 对终态不覆盖。
///  - 不消费任务来源、不持有 missionId、不处理 Cancel；由 MissionManager/FlightRuntime 负责生命周期，
///    可在任务 Start 时 begin(now)，每控制周期用同一 now/sessionActive/guardBlocked 调用 update()。
class TrajectoryReferencePlayer {
public:
    explicit TrajectoryReferencePlayer(RoutePlan plan);

    /// 开始一次任务：Active/Takeoff，清空 hold、返航索引与参考序号，记录时钟基线。
    void begin(RuntimeTime now);

    /// 每个控制周期调用一次；返回本周期 MissionReference（非 Active 时 header.valid=false）。
    [[nodiscard]] MissionReference update(RuntimeTime now, const NavigationState& navigation,
                                          const VehicleTelemetry& telemetry, bool sessionActive,
                                          bool guardBlocked);

    /// 外部 Land 命令：Active 且未处于 Landing/WaitDisarm 时立即切到 Landing（目标 home，docking=true）。
    void requestLand();
    /// 显式失败闭锁；空 reason 记为 "fault"。终态不覆盖。
    void fail(const std::string& reason);
    /// 回到 Idle 并清空参考序号/基线；不重建路线。
    void reset();

    [[nodiscard]] TrajectoryState state() const { return state_; }
    [[nodiscard]] TrajectoryPhase phase() const { return phase_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] bool active() const { return state_ == TrajectoryState::Active; }
    [[nodiscard]] bool completed() const { return state_ == TrajectoryState::Completed; }
    [[nodiscard]] bool failed() const { return state_ == TrajectoryState::Failed; }
    /// 当前参考是否带 docking 语义（仅 Landing/WaitDisarm 且目标为 home）。
    [[nodiscard]] bool docking() const;
    /// 当前是否在旧式逆序返航阶段。
    [[nodiscard]] bool returning() const { return phase_ == TrajectoryPhase::Return; }
    [[nodiscard]] std::size_t waypointIndex() const { return waypointIndex_; }
    [[nodiscard]] std::size_t returnIndex() const { return returnIndex_; }
    [[nodiscard]] std::uint64_t referenceSequence() const { return referenceSequence_; }
    [[nodiscard]] const RoutePlan& plan() const { return plan_; }

private:
    void advanceOutbound(RuntimeTime now);
    void enterLanding(const std::string& reason);
    void setFailed(const std::string& reason);
    void setCompleted();

    RoutePlan plan_;
    std::vector<ReturnLeg> returnLegs_;
    TrajectoryState state_{TrajectoryState::Idle};
    TrajectoryPhase phase_{TrajectoryPhase::Idle};
    std::string reason_;
    std::size_t waypointIndex_{0};
    std::size_t returnIndex_{0};
    std::optional<RuntimeTime> holdSince_;
    std::optional<RuntimeTime> lastUpdate_;
    std::uint64_t referenceSequence_{0};
    double lastCourseYaw_{0.0};
};

}  // namespace boomBirds::navigation
