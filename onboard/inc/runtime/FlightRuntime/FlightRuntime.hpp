#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <variant>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Status.hpp"
#include "config/ApplicationConfig.hpp"
#include "flight/FlightSession.hpp"
#include "flight/OutputGate.hpp"
#include "flight/VelocityController.hpp"
#include "hal/interface/ICommandSink.hpp"
#include "mission/IMissionSource.hpp"
#include "mission/MissionManager.hpp"
#include "navigation/planning/AvoidanceSupervisor.hpp"
#include "navigation/planning/RecoverySupervisor.hpp"
#include "perception/tof/ForwardGuard.hpp"
#include "perception/tof/Tmf8829Processor.hpp"
#include "runtime/FlightRuntime/StateSnapshot.hpp"
#include "runtime/clock/IClock.hpp"
#include "runtime/databus/EventQueue.hpp"
#include "runtime/databus/LatestValue.hpp"
#include "runtime/databus/RingBuffer.hpp"
#include "runtime/health_monitor/HealthMonitor.hpp"
#include "runtime/logger/Logger.hpp"
#include "runtime/scheduler/TaskScheduler.hpp"

namespace boomBirds {

namespace navigation {
class EchoProjector;
class ObstacleMap;
}

struct FlightRuntimeOptions {
    config::ApplicationConfig config;
    config::ApplicationMode mode{config::ApplicationMode::Onboard};
    bool manualMode{false};
    std::shared_ptr<IClock> clock;
    std::shared_ptr<ICommandSink> sink;
    std::unique_ptr<IMissionSource> missionSource;
    std::string logFileName{"onboard.jsonl"};
    std::string egoLibrary;
    std::optional<TagTaskRuntimeConfig> tagReplay;
    std::function<TagTaskInput(const StateSnapshot&, std::uint64_t, bool)> tagStep;
    std::function<navigation::RecoveryDecision(const StateSnapshot&)> recoveryStep;
};

struct RuntimeCounters {
    std::uint64_t inputEvents{0};
    std::uint64_t inputDropped{0};
    std::uint64_t rejectedEpochInputs{0};
    std::uint64_t rejectedOutOfOrderTmf{0};
    std::uint64_t malformedTmfFrames{0};
    std::uint64_t invalidVelocityCommands{0};
    std::uint64_t velocityFeedbackMismatches{0};
    /// real_hardware 下缺少有效 PX4 速度估计（estimateValid=false）而暂停新指令的周期数；
    /// 属于未就绪保持（不闭锁），区别于数值不一致的 velocityFeedbackMismatches。
    std::uint64_t velocityFeedbackUnavailable{0};
    std::uint64_t controlCycles{0};
    std::uint64_t outputFaults{0};
    std::uint64_t missionCommands{0};
    /// 导航避障（algorithm.avoidance.enabled）运行计数：TMF 回波图更新/投影失败/保持/闭锁。
    std::uint64_t obstacleMapUpdates{0};
    std::uint64_t obstacleProjectionErrors{0};
    std::uint64_t avoidanceStops{0};
    std::uint64_t avoidanceLatched{0};
    std::uint64_t detourRequests{0};
    std::uint64_t detourPlans{0};
    std::uint64_t detourWaypointsReached{0};
};

/// 正式上位机运行框架。按 T0 Input / T1 Control / T2 Navigation / T3 Output / T4 Background 组织；
/// 线程模式由 TaskScheduler 驱动，仿真/回放使用 manual 模式在同一驱动线程按业务时域确定性推进。
/// 业务模块只见内部类型；唯一发送权在 OutputGate。
class FlightRuntime {
public:
    explicit FlightRuntime(FlightRuntimeOptions options);
    ~FlightRuntime();

    FlightRuntime(const FlightRuntime&) = delete;
    FlightRuntime& operator=(const FlightRuntime&) = delete;

    Status initialize();
    /// 线程模式启动调度；manual 模式不创建线程，由调用者 poll()。
    Status start();
    void stop();
    [[nodiscard]] bool isRunning() const;

    /// manual 模式：在 clock()->now() 执行到期任务（输入、导航、控制、输出、后台）。线程模式返回 0。
    std::size_t poll();
    // 仅供手动回放。每个已记录的控制周期按时间戳消费一次，不在两个周期间插值。
    TagTaskOutput pollTagReplay(TagTaskInput input);

    bool submitTelemetry(VehicleTelemetry telemetry);
    bool submitNavigation(NavigationState navigation);
    bool submitTmf(TmfRawFrame frame);
    bool submitMissionCommand(MissionCommand command);

    [[nodiscard]] std::shared_ptr<IClock> clock() const { return clock_; }
    [[nodiscard]] std::shared_ptr<ICommandSink> sink() const { return sink_; }
    [[nodiscard]] bool manualMode() const { return options_.manualMode; }
    [[nodiscard]] StateSnapshot snapshot() const;
    [[nodiscard]] std::optional<TagTaskOutput> manualTagDecision() const;
    [[nodiscard]] HealthSnapshot health() const;
    [[nodiscard]] RuntimeCounters counters() const;
    [[nodiscard]] std::string lastError() const;

    [[nodiscard]] std::vector<FlightSession::Transition> sessionTransitions() const;
    [[nodiscard]] std::uint64_t sessionId() const;
    [[nodiscard]] FlightState flightState() const;
    [[nodiscard]] MissionStatus missionStatus() const;
    [[nodiscard]] std::shared_ptr<OutputGate> outputGate() const;
    [[nodiscard]] std::uint64_t acceptedCommandCount() const;
    [[nodiscard]] std::uint64_t sentCommandCount() const;
    [[nodiscard]] bool sessionTerminal() const;
    [[nodiscard]] std::string stopReason() const;

private:
    struct InputEvent {
        enum class Type : std::uint8_t { Telemetry, Navigation, Tmf, Mission };
        Type type{Type::Telemetry};
        std::variant<VehicleTelemetry, NavigationState, TmfRawFrame, MissionCommand> payload;
    };

    /// 输出线程报告的故障带 session 归属：旧 gate 的取消/闭锁竞态不得施加到新会话。
    struct PendingOutputFault {
        std::uint64_t sessionId{0};
        std::string reason;
    };

    /// 导航避障监督结果：可能被保持/限速的参考，以及需要 fail-closed 的故障原因。
    struct AvoidanceOutcome {
        MissionReference reference;
        std::string faultReason;
    };

    void inputStep();
    void navigationStep();
    void controlStep();
    void outputStep();
    void backgroundStep();

    void processTelemetry(VehicleTelemetry telemetry);
    void processNavigation(NavigationState navigation);
    void processTmf(TmfRawFrame frame);

    /// 导航避障监督（仅在 avoidance_ 构造成功后由控制线程调用）：TMF 轴向深度 -> EchoProjector
    /// -> EchoObservation/ObstacleMap，并把 ObstacleEvidence（ForwardGuard+TMF 回波云）与任务
    /// leg 元数据送入 AvoidanceSupervisor；Stop/Retry/Retreat 时保持当前导航位置，Clear/Slow 时
    /// 以 allowedSpeed 限速，Latched/returnRequested 时返回 faultReason 由控制线程 fail-closed。
    [[nodiscard]] AvoidanceOutcome applyNavigationAvoidance(MissionReference reference,
                                                            const MissionReference& missionReference,
                                                            StateSnapshot& snapshot,
                                                            const ForwardGuardResult& guardResult, RuntimeTime now);

    StateSnapshot buildSnapshot(RuntimeTime now);
    void rotateSessionForMission(std::uint64_t missionId);
    void log(LogLevel level, const std::string& module, const std::string& message,
             std::uint64_t sessionId = 0, const std::string& task = "");
    void incrementCounter(std::uint64_t RuntimeCounters::*counter);
    void recordError(const std::string& error);
    void notifyOutput() { scheduler_->notify("output"); }

    FlightRuntimeOptions options_;
    std::shared_ptr<IClock> clock_;
    std::shared_ptr<ICommandSink> sink_;
    std::unique_ptr<TaskScheduler> scheduler_;
    std::unique_ptr<Logger> logger_;
    std::unique_ptr<HealthMonitor> healthMonitor_;
    std::unique_ptr<Tmf8829Processor> tmfProcessor_;
    std::unique_ptr<Tmf8829Geometry> tmfGeometry_;
    std::unique_ptr<ForwardGuard> guard_;
    std::unique_ptr<MissionManager> missionManager_;
    std::optional<TagTaskInput> currentTagInput_;
    std::unique_ptr<VelocityController> velocityController_;
    std::unique_ptr<navigation::EchoProjector> echoProjector_;
    std::unique_ptr<navigation::ObstacleMap> obstacleMap_;
    std::unique_ptr<navigation::AvoidanceSupervisor> avoidance_;

    // 手动调度只留一个请求。控制任务交单，输出完成后搜索，下一拍处理结果。
    navigation::DetourPlanner detourPlanner_;
    std::optional<navigation::DetourRequest> pendingDetour_;

    EventQueue<InputEvent> inputQueue_;
    EventQueue<NavigationState> navigationQueue_;
    EventQueue<MissionCommand> missionCommandQueue_;
    LatestValue<VehicleTelemetry> telemetryBus_;
    // 最新值和插值邻帧来自同一份快照。64 帧覆盖 200 Hz 导航下的 200 ms 新鲜窗口。
    RingBuffer<NavigationState> navigationBus_{64};
    LatestValue<TmfObservation> tmfBus_;

    mutable std::mutex sessionMutex_;
    std::shared_ptr<FlightSession> session_;
    std::shared_ptr<OutputGate> gate_;
    std::uint64_t activeMissionId_{0};
    std::uint64_t nextSessionId_{1};
    std::uint64_t commandSequence_{0};
    std::uint64_t lastBegunTelemetrySequence_{0};
    bool sessionStartedForMission_{false};

    mutable std::shared_mutex callbackMutex_;
    mutable std::mutex stateMutex_;
    StateSnapshot latestSnapshot_;
    HealthSnapshot latestHealth_;
    RuntimeCounters counters_;
    std::string lastError_;
    std::string stopReason_;
    std::uint64_t lastObservedNavigationBusSequence_{0};
    std::uint64_t lastTmfBusSequence_{0};
    std::uint64_t lastMappedTmfSequence_{0};
    std::optional<std::uint64_t> mapClockEpoch_;
    std::optional<std::uint64_t> mapFrameEpoch_;
    std::uint64_t lastSeenTransitionCount_{0};
    std::uint64_t lastLoggedMissionId_{0};
    std::uint64_t lastSeenGateAccepted_{0};
    std::uint64_t lastSeenGateSent_{0};
    PendingOutputFault pendingOutputFault_;
    MissionReference lastMissionReference_;
    MissionStatus latestMissionStatus_;
    std::optional<RuntimeTime> lastNavSampleTime_;
    std::optional<std::uint64_t> lastNavEpoch_;
    std::optional<RuntimeTime> lastTmfSampleTime_;
    std::optional<std::uint64_t> lastTmfEpoch_;
    std::optional<RuntimeTime> lastFeedbackMismatchLog_;
    std::optional<RuntimeTime> velocityUnavailableSince_;  ///< real_hardware 速度估计连续缺失起点（R5-01）
    bool initialized_{false};
    std::atomic<bool> started_{false};
    std::atomic<bool> stopping_{false};
};

}  // namespace boomBirds
