#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "navigation/planning/ObstaclePolicy.hpp"

namespace boomBirds::navigation {

/// 旧 rmuc2027_avoid.py〔DetourRetry〕：同一受阻挡航段最多 3 次失败；
/// 等待新回波、延迟 1 s 后才允许重试；通过需连续 4 帧无回波且目标距离缩短 0.6 m。
class DetourRetry {
public:
    explicit DetourRetry(Duration delay = seconds(1.0), std::size_t maximum = 3,
                         Duration echoWindow = milliseconds(200), int clearFramesNeeded = 4,
                         double resumeProgressM = 0.6);

    /// 清除失败计数、等待状态、计时与回波通过窗口；用于新航段/新架次。
    void reset();
    /// 清除位置先验时丢弃航段进度/回波累计，但保留同一受阻事件已消耗的失败预算。
    void clearHistory();
    /// 仅在 out/back_entry/home 航段进入新键时重置预算；brake/settle/probe 不消耗新预算。
    void enter(const std::string& stage, int index, bool returning, bool finalLeg);
    /// 记录一次失败；已耗尽时返回 false 且不增加计数。
    bool failed(RuntimeTime now, const std::string& reason, double remaining);
    /// 是否允许提交下一次规划：未耗尽，且非等待或（延迟到、新回波晚于失败时刻且足够新鲜）。
    [[nodiscard]] bool ready(RuntimeTime now, RuntimeTime newStamp) const;
    /// 旧 started/resumed 仅在实际处于 waiting 时产生日志事件；此处返回是否应记录。
    [[nodiscard]] bool noteStarted() const;
    [[nodiscard]] bool noteResumed();
    /// 每次收到新观测（stamp 为 TMF 采样时间）调用；clear 表示本帧无走廊/障碍回波。
    void observe(RuntimeTime stamp, bool clear, double remaining);

    [[nodiscard]] int failures() const { return failures_; }
    [[nodiscard]] std::size_t maximum() const { return maximum_; }
    [[nodiscard]] bool exhausted() const { return failures_ >= static_cast<int>(maximum_); }
    [[nodiscard]] bool waiting() const { return waiting_; }
    [[nodiscard]] int clearFrames() const { return clearFrames_; }
    [[nodiscard]] std::optional<RuntimeTime> failedAt() const { return failedAt_; }

private:
    struct LegKey {
        std::string stage;
        int index{0};
        bool returning{false};
        bool finalLeg{false};
        [[nodiscard]] bool operator==(const LegKey& other) const = default;
    };

    Duration delay_;
    std::size_t maximum_;
    Duration echoWindow_;
    int clearFramesNeeded_;
    double resumeProgressM_;
    std::optional<LegKey> legKey_;
    int failures_{0};
    int clearFrames_{0};
    std::optional<RuntimeTime> failedAt_;
    std::optional<RuntimeTime> measuredAt_;
    std::optional<double> remaining_;
    bool waiting_{false};
};

/// 航段/任务阶段输入，字段对应旧 WaypointMission 中 Avoidance 使用的属性。
struct AvoidanceLegInfo {
    std::string stage{"out"};  ///< out/back_entry/home 为前向避障航段；其余为惰性。
    int index{0};
    bool returning{false};
    bool finalLeg{false};
    bool rtlRequested{false};  ///< 旧 m.rtlAt is not None。
    bool holdAngle{false};
    bool turning{false};       ///< 任务正在转向/对准，短暂抑制新制动（旧 m.turning）。
    Vec2 goal{Vec2::Zero()};               ///< 当前航段目标（ENU 米）。
    Vec2 approach{Vec2::Zero()};           ///< home 非最终段进近点（ENU 米）。
    Vec2 home{Vec2::Zero()};               ///< 库位/返航点（ENU 米）。
    double targetZ{0.0};       ///< 规划高度（米），传给外部 Detour 规划器。
};

struct AvoidanceInput {
    RuntimeTime now{};
    NavigationState navigation;  ///< 位置/速度 ENU 米、m/s，yawEnuRad 弧度；已由上游校验 epoch 时效。
    AvoidanceLegInfo leg;
    ObstacleEvidence obstacle;
    int zonesPerSide{32};  ///< TMF 分区数，决定 modeLimit 的制动预算。
    bool faultActive{false};  ///< 旧 m.fault is not None && m.restored is None：禁止搜索但保留防撞。
};

/// 外部 Detour 规划器接口（EGO C++ 组件在外部实现，不在此重写 ctypes/EGO）。
struct DetourRequest {
    RuntimeTime stamp{};
    Vec2 start{Vec2::Zero()};
    Vec2 goal{Vec2::Zero()};
    double targetZ{0.0};
    std::vector<Vec2> cloud;  ///< ENU 障碍点；为空时 supervisor 不提交规划（见调用约束）。
    std::size_t failureCount{0};
};

enum class DetourPlanStatus : std::uint8_t {
    NoPath = 0,
    Pending = 1,  ///< 异步规划中；调用方随后用 provideDetourResult 交付结果，超时由 supervisor 判定。
    Ready = 2,
};

struct DetourPlanResult {
    DetourPlanStatus status{DetourPlanStatus::NoPath};
    std::vector<Vec2> path;  ///< 水平航点 ENU 米，不含起点；空路径按 no_path 处理。
    std::string reason;
};

using DetourPlanner = std::function<DetourPlanResult(const DetourRequest&)>;

enum class AvoidanceEventKind : std::uint8_t {
    Brake = 0,
    RetryStarted = 1,
    Resumed = 2,
    DetourFound = 3,
    AttemptFailed = 4,
    Blocked = 5,
    ReturnRequested = 6,
    Cleared = 7,
    Stale = 8,
    FailClosed = 9,
    WaypointReached = 10,
    Retrace = 11,
    BudgetExtended = 12,
    InputRejected = 13,
};

[[nodiscard]] const char* toString(AvoidanceEventKind kind);

struct AvoidanceEvent {
    RuntimeTime stamp{};
    AvoidanceEventKind kind{AvoidanceEventKind::Stale};
    std::string reason;
    int attempt{0};
    int maxAttempts{0};
};

struct AvoidanceDecision {
    AvoidanceMode mode{AvoidanceMode::Clear};
    /// 本周期局部允许速度上限（m/s）；0 表示必须停止向原目标前进。
    double allowedSpeedMps{0.0};
    bool stopTowardBrake{true};  ///< 旧 m.tofBrake：停止前进等待新回波/重试。
    bool returnRequested{false}; ///< 旧 m.rtlAt 请求；Retreat 时置位，直到任务/调用方返航。
    bool latched{false};
    bool turning{false};  ///< 建议任务清空 course/转向标记（旧 m.turning=True）。
    bool pathUpdated{false};
    bool resumeLeg{false};  ///< 绕行路径走完，恢复原航段。
    double budgetExtensionS{0.0};  ///< 旧 leg_limit/homeTimeout += 6 s/航点。
    std::string reason;
    std::vector<Vec2> path;
    std::optional<Vec2> activeWaypoint;
    std::optional<double> nearestObstacleM;
    std::vector<AvoidanceEvent> events;
};

struct AvoidanceConfig {
    ObstaclePolicyConfig obstacle;
    double waypointReachRadiusM{0.10};
    double waypointReachSpeedMps{0.16};
    double obstacleBrakeIgnoreDistanceM{0.12};  ///< 旧 dist <= .12 不触发新制动。
    double slowObstacleSpeedMps{0.35};          ///< 低速且侧向净空足够时可不制动。
    double slowLaneClearanceM{0.14};
    int resumeClearFrames{4};
    double resumeProgressM{0.6};
    double clearResumeSpeedMps{0.16};
    double planMaxSpeedMps{0.14};  ///< 旧速度 >= .14 时只制动不提交规划。
    double targetHomeEpsilonM{0.01};
    double dockingProbeRadiusM{1.35};
    Duration retryDelay{seconds(1.0)};
    std::size_t maxRetryAttempts{3};
    Duration retryEchoWindow{milliseconds(200)};
    Duration detourTimeout{milliseconds(450)};
    std::size_t maxCloudPoints{4096};
};

/// 局部避障监督器：融合旧 Avoidance/DetourRetry 的离线决策逻辑，不包含 EGO/ctypes。
/// 输入模块化 DTO（导航、阶段/目标、ForwardGuard/TMF 证据），输出模式/限速/停机制动/
/// 绕行路径/重试与闭锁、事件，由 FlightRuntime/任务层接入。
/// 线程约束：非线程安全，仅由控制线程串行调用；规划器回调不得阻塞（返回 Pending 走异步）。
class AvoidanceSupervisor {
public:
    explicit AvoidanceSupervisor(AvoidanceConfig config = {}, DetourPlanner planner = {});

    /// 新架次/新任务：清空锁存、航段、重试预算、路径、时间与回波状态。
    void reset();
    /// 清先验（对应旧 clearHistory）：清路径/回波/待规划结果，要求新回波，但保留同一受阻预算。
    void clearHistory();

    /// 每控制周期调用一次；时间回退、TMF 回退/重复、导航非有限等 fail-closed。
    AvoidanceDecision step(const AvoidanceInput& input);
    /// 向尚未完成的异步 Detour 任务交付结果；无 pending 任务时返回 false。
    bool provideDetourResult(RuntimeTime now, const std::vector<Vec2>& path);

    [[nodiscard]] bool detourPending() const { return pendingJob_; }
    [[nodiscard]] std::size_t retryFailures() const { return static_cast<std::size_t>(retry_.failures()); }
    [[nodiscard]] bool latched() const { return latched_; }
    [[nodiscard]] const std::string& latchedReason() const { return latchedReason_; }
    [[nodiscard]] const std::vector<Vec2>& currentPath() const { return path_; }
    [[nodiscard]] const AvoidanceConfig& config() const { return config_; }

private:
    AvoidanceConfig config_;
    DetourPlanner planner_;
    ObstaclePolicy obstaclePolicy_;
    DetourRetry retry_;
    bool latched_{false};
    std::string latchedReason_;
    std::optional<RuntimeTime> lastStepTime_;
    std::optional<RuntimeTime> lastAcceptedTmfStamp_;
    bool waitFresh_{false};
    bool hasLeg_{false};
    std::string legStage_;
    int legIndex_{0};
    bool legReturning_{false};
    bool legFinalLeg_{false};
    bool legRtlRequested_{false};
    std::optional<RuntimeTime> stopSince_;
    int clearedFrames_{0};
    std::vector<Vec2> cloud_;
    std::vector<Vec2> path_;
    bool returnRequested_{false};
    bool pendingJob_{false};
    bool asyncResultReady_{false};
    std::optional<RuntimeTime> pendingSentAt_;
    std::vector<Vec2> asyncPath_;
    std::map<int, std::vector<Vec2>> outboundReached_;
};

}  // namespace boomBirds::navigation
