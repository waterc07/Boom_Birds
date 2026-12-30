#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {

/// 旧 TagFlightTask 生命周期状态（对应 AttitudeLifecycle / Lifecycle 的 State）。
/// Recovering 仅保持枚举对齐；旧 Tag 任务构造时拒绝 recovery，本例程不进入。
enum class TagTaskState : std::uint8_t {
    Idle = 0,
    Precheck = 1,
    HoldReady = 2,
    OffboardPending = 3,
    Takeoff = 4,
    Executing = 5,
    Recovering = 6,
    Landing = 7,
    Complete = 8,
    FaultLatched = 9,
};
[[nodiscard]] inline const char* toString(TagTaskState state) {
    switch (state) {
        case TagTaskState::Idle: return "IDLE";
        case TagTaskState::Precheck: return "PRECHECK";
        case TagTaskState::HoldReady: return "HOLD_READY";
        case TagTaskState::OffboardPending: return "OFFBOARD_PENDING";
        case TagTaskState::Takeoff: return "TAKEOFF";
        case TagTaskState::Executing: return "EXECUTING";
        case TagTaskState::Recovering: return "RECOVERING";
        case TagTaskState::Landing: return "LANDING";
        case TagTaskState::Complete: return "COMPLETE";
        case TagTaskState::FaultLatched: return "FAULT_LATCHED";
    }
    return "UNKNOWN";
}

/// 旧 TagFlightTask.phase 字符串的阶段枚举（beginStage 的 action.upper() 与 TAG_* 映射）。
enum class TagTaskPhase : std::uint8_t {
    Idle = 0,
    Takeoff = 1,
    Hold = 2,
    Move = 3,
    Turn = 4,
    TagAcquire = 5,
    TagDescend = 6,
    Px4FinalLand = 7,
};
[[nodiscard]] inline const char* toString(TagTaskPhase phase) {
    switch (phase) {
        case TagTaskPhase::Idle: return "IDLE";
        case TagTaskPhase::Takeoff: return "TAKEOFF";
        case TagTaskPhase::Hold: return "HOLD";
        case TagTaskPhase::Move: return "MOVE";
        case TagTaskPhase::Turn: return "TURN";
        case TagTaskPhase::TagAcquire: return "TAG_ACQUIRE";
        case TagTaskPhase::TagDescend: return "TAG_DESCEND";
        case TagTaskPhase::Px4FinalLand: return "PX4_FINAL_LAND";
    }
    return "UNKNOWN";
}

/// 每 tick 输出的请求动作；由外部执行器决定是否以及如何发送给 PX4。
/// 本例程不调用解锁、模式切换或任何真实输出。
enum class TagTaskAction : std::uint8_t {
    HoldSetpoint = 0,
    Offboard = 1,
    Arm = 2,
    Land = 3,
    Disarm = 4,
    Cancel = 5,
    DisablePlanner = 6,
};
[[nodiscard]] inline const char* toString(TagTaskAction action) {
    switch (action) {
        case TagTaskAction::HoldSetpoint: return "hold_setpoint";
        case TagTaskAction::Offboard: return "offboard";
        case TagTaskAction::Arm: return "arm";
        case TagTaskAction::Land: return "land";
        case TagTaskAction::Disarm: return "disarm";
        case TagTaskAction::Cancel: return "cancel";
        case TagTaskAction::DisablePlanner: return "disable_planner";
    }
    return "unknown";
}

/// 旧 Tag 路径内嵌的 FlightSession 镜像状态（不是本模块输出总闸）。
enum class TagSessionState : std::uint8_t {
    Waiting = 0,
    Executing = 1,
    Recovering = 2,
    Landing = 3,
    WaitDisarm = 4,
    Complete = 5,
    FaultLatched = 6,
};
[[nodiscard]] inline const char* toString(TagSessionState state) {
    switch (state) {
        case TagSessionState::Waiting: return "WAITING";
        case TagSessionState::Executing: return "EXECUTING";
        case TagSessionState::Recovering: return "RECOVERING";
        case TagSessionState::Landing: return "LANDING";
        case TagSessionState::WaitDisarm: return "WAIT_DISARM";
        case TagSessionState::Complete: return "COMPLETE";
        case TagSessionState::FaultLatched: return "FAULT_LATCHED";
    }
    return "UNKNOWN";
}

/// PX4/MAV_LANDED_STATE 的三态以上映射；Unknown 与 Ground 严格区分，避免未确认落地误完成。
enum class TagLandedState : std::uint8_t { Unknown = 0, Ground = 1, Air = 2, Takeoff = 3, Landing = 4 };
[[nodiscard]] inline const char* toString(TagLandedState state) {
    switch (state) {
        case TagLandedState::Unknown: return "unknown";
        case TagLandedState::Ground: return "ground";
        case TagLandedState::Air: return "air";
        case TagLandedState::Takeoff: return "takeoff";
        case TagLandedState::Landing: return "landing";
    }
    return "unknown";
}

/// 下视 Tag 观测来源。旧 tag_flight_task 只区分 tag/resolved_tag/tag_approach 等字符串。
enum class TagFixSource : std::uint8_t { Tag = 0, ResolvedTag = 1, Features = 2, Approach = 3, Ekf = 4, Other = 5 };
[[nodiscard]] inline const char* toString(TagFixSource source) {
    switch (source) {
        case TagFixSource::Tag: return "tag";
        case TagFixSource::ResolvedTag: return "resolved_tag";
        case TagFixSource::Features: return "features";
        case TagFixSource::Approach: return "tag_approach";
        case TagFixSource::Ekf: return "ekf";
        case TagFixSource::Other: return "other";
    }
    return "other";
}

/// 上游（TagLandingFix/视觉桥）已经完成相机/板几何/测距配对后给出的 LandingFix。
/// 本模块不重新做 PnP/测距配对；在此做旧 freshFix/身份/时效/地面一致性复核，非法观测 fail-closed。
struct TagLandingFixInput {
    RuntimeTime stamp{};
    Vec3 targetEnuM{Vec3::Zero()};   ///< 板/落点世界 ENU 目标（xy；z 应接近地面）
    double heightM{0.0};               ///< 相对地面的视觉高度（旧 LandingFix.height）
    TagFixSource source{TagFixSource::Tag};
    bool yawValid{true};               ///< 旧 LandingFix.yaw_valid
    bool identityValid{true};          ///< 上游完整身份/板 family/frame 校验结果
    bool rangeValid{true};             ///< 上游 range 证据新鲜且有效（旧 TagLandingFix 的配对结果）
    bool groundValid{true};            ///< 地面/高度参考有效
    std::string boardIdentity{};       ///< 可选：与 runtime.expectedBoardIdentity 比对
};

/// 每 tick 的状态机输入 DTO。字段按旧 TagFlightTask + TagFlightNode 实际消费面定义。
struct TagTaskInput {
    RuntimeTime now{};
    std::uint64_t sessionId{1};
    bool connected{true};
    bool armed{false};
    bool landedKnown{true};
    TagLandedState landed{TagLandedState::Ground};
    std::string modeDetail{"offboard"};   ///< 旧完整模式名：offboard / auto:land / manual 等
    bool alignmentValid{true};
    bool sensorsReady{true};
    bool sending{true};
    double statusAgeS{0.0};
    double poseAgeS{0.0};
    bool navigationValid{true};
    bool yawValid{true};
    Vec3 positionEnuM{Vec3::Zero()};
    Vec3 velocityEnuMps{Vec3::Zero()};
    double yawEnuRad{0.0};
    bool bootEpochKnown{true};
    std::uint64_t bootEpoch{0};
    bool landingInputsReady{true};      ///< 旧 landingInputsReady：下视图像/测距/特征/发布者健康
    bool obstacleClear{true};           ///< 仅在 runtime.obstacleGuardEnabled 时参与；避障本体未迁移
    std::string fault{};                ///< 非空即旧 observation.fault，按旧行为闭锁
    std::optional<TagLandingFixInput> tagFix{};
};

/// 运行期时序/策略配置。旧任务 YAML 未携带这些运行参数；默认取旧 AttitudeMissionConfig/RuntimeConfig 值。
/// 旧生产 px4_velocity 入口对应 velocityMode=true；flight_budget_s/landing_reserve_s 旧默认 45/14（Tag 单测）。
struct TagTaskRuntimeConfig {
    bool velocityMode{false};
    bool enforceTaskDeadlines{true};
    bool obstacleGuardEnabled{false};
    double flightBudgetS{45.0};
    double landingReserveS{14.0};
    double prestreamS{1.2};
    double stableDurationS{1.0};
    double statusTimeoutS{1.0};
    double modeTimeoutS{3.0};
    double poseTimeoutS{0.2};
    double precheckTimeoutS{20.0};
    double holdReadyTimeoutS{45.0};
    double landedConfirmS{1.0};
    double sensorFaultConfirmS{0.30};
    double setpointInterruptTimeoutS{1.0};
    double groundClearanceM{0.05};
    std::string expectedBoardIdentity{};
};

/// 从 MissionDefinition.task（E1 MissionTaskPack）展开的不可变任务配置。
struct TagTaskConfig {
    std::string missionName;
    double heightM{0.0};
    double positionToleranceM{0.0};
    double stableSpeedMps{0.0};
    double takeoffSpeedMps{0.0};
    double maxSpeedMps{0.0};
    double landingSpeedMps{0.0};
    TaskLimits limits{};
    TagLandingParameters tag{};
    TaskLandingParameters landing{};
    std::vector<MissionStep> steps;
    TagTaskRuntimeConfig runtime{};
};

/// 状态机事件（用于日志/诊断/测试；reason 为旧风格原因码）。
struct TagTaskEvent {
    RuntimeTime at{};
    TagTaskState from{TagTaskState::Idle};
    TagTaskState to{TagTaskState::Idle};
    TagTaskPhase phase{TagTaskPhase::Idle};
    std::string reason;
};

/// 每 tick 输出：参考 + 请求动作 + 阶段/状态/事件/失败原因。
struct TagTaskOutput {
    TagTaskState state{TagTaskState::Idle};
    TagTaskPhase phase{TagTaskPhase::Idle};
    std::string reason;
    MissionReference reference{};   ///< reference.header.valid=false 表示本 tick 停发参考
    std::vector<TagTaskAction> actions;
    TagSessionState sessionState{TagSessionState::Waiting};
    std::string sessionReason;
    bool sessionActive{false};
    bool goalReached{false};
    bool nativeLandStarted{false};
    bool nativeLandConfirmed{false};
    bool disarmRequested{false};
    bool captureReady{false};
    std::int32_t stageIndex{-1};
    std::vector<TagTaskEvent> events;   ///< 本 tick 产生的事件
};

/// 离线可合成观测验证的 Tag 任务状态机：步骤推进 + Tag 捕获/对准/末段下降/确认 + 原生 Land/闭锁。
/// 仅计算参考与请求动作；不执行 PX4 解锁/模式切换/真实输出，不依赖相机/模型/硬件。
class TagFlightTask {
public:
    explicit TagFlightTask(const MissionDefinition& mission, TagTaskRuntimeConfig runtime = {});

    /// 校验 MissionDefinition.task（MissionTaskPack + MissionStep）并生成配置；非法配置抛 std::invalid_argument。
    [[nodiscard]] static TagTaskConfig buildConfig(const MissionDefinition& mission,
                                                  const TagTaskRuntimeConfig& runtime = {});

    [[nodiscard]] const TagTaskConfig& config() const { return config_; }

    /// 旧 start(session, goal, now)：只接受 Idle/Complete；重置为 PRECHECK，返回是否接受。
    bool start(RuntimeTime now, std::uint64_t sessionId = 1);

    /// 单周期推进；返回本周期参考/动作/状态/事件。终态后只返回空动作并保持闭锁。
    TagTaskOutput update(const TagTaskInput& input);

    /// 旧 TagFlightTask.land 覆盖：直接 latch task_land_requested（不伪造 Tag fix）；飞行中追加 Land 动作。
    TagTaskOutput requestLand(RuntimeTime now, const std::string& reason = "task_land_requested");
    /// 旧 AttitudeLifecycle.cancel：latch manual_cancel；飞行中追加 Land 动作。
    TagTaskOutput requestCancel(RuntimeTime now, const std::string& reason = "manual_cancel");

    [[nodiscard]] TagTaskState state() const { return state_; }
    [[nodiscard]] TagTaskPhase phase() const { return phase_; }
    [[nodiscard]] const char* phaseName() const { return toString(phase_); }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] TagSessionState sessionState() const { return sessionState_; }
    [[nodiscard]] const std::string& sessionReason() const { return sessionReason_; }
    [[nodiscard]] bool stopped() const { return state_ == TagTaskState::Complete || state_ == TagTaskState::FaultLatched; }
    [[nodiscard]] bool active() const { return !stopped() && state_ != TagTaskState::Idle; }
    [[nodiscard]] bool sessionStopped() const {
        return sessionState_ == TagSessionState::Complete || sessionState_ == TagSessionState::FaultLatched;
    }
    [[nodiscard]] bool sessionActive() const {
        return !sessionStopped() && sessionState_ != TagSessionState::Waiting;
    }
    [[nodiscard]] bool goalReached() const { return goalReached_; }
    [[nodiscard]] bool nativeLandStarted() const { return nativeLandStarted_.has_value(); }
    [[nodiscard]] bool nativeLandConfirmed() const { return nativeLandConfirmed_; }
    [[nodiscard]] bool disarmRequested() const { return disarmRequested_; }
    [[nodiscard]] bool captureReady() const { return captureReady_; }
    [[nodiscard]] std::int32_t stageIndex() const { return stageIndex_; }
    [[nodiscard]] const std::optional<double>& yawSetpoint() const { return yawSetpoint_; }
    [[nodiscard]] const std::optional<Vec3>& landingSetpoint() const { return landingSetpoint_; }
    [[nodiscard]] const Vec3& landingVelocity() const { return landingVelocity_; }
    [[nodiscard]] std::uint64_t sessionId() const { return sessionId_; }
    [[nodiscard]] const std::vector<TagTaskEvent>& history() const { return history_; }

private:
    void resetTaskState();
    void transitionTo(TagTaskState state, RuntimeTime now, const std::string& reason = "");
    void setPhase(TagTaskPhase phase, RuntimeTime now);
    TagTaskOutput buildOutput(const TagTaskInput& input, std::vector<TagTaskAction> actions, RuntimeTime now);
    void fillReference(TagTaskOutput& output, const TagTaskInput& input, RuntimeTime now);
    bool poseFresh(const TagTaskInput& input) const;
    bool offboardObserved(const TagTaskInput& input) const;
    bool fixFresh(const TagTaskInput& input, RuntimeTime now) const;
    bool tagTargetInsideCorrection(const TagLandingFixInput& fix) const;
    bool inBoundary(const TagTaskInput& input) const;
    std::vector<TagTaskAction> latch(RuntimeTime now, const std::string& reason);
    void holdHere(const TagTaskInput& input);
    void beginStage(RuntimeTime now);
    void updateStepSamples(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> executingActions(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> landingActions(const TagTaskInput& input, RuntimeTime now, bool acquiring);
    std::vector<TagTaskAction> landingWrapper(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> nativeFinalTick(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> precheckActions(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> holdReadyActions(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> offboardPendingActions(const TagTaskInput& input, RuntimeTime now);
    std::vector<TagTaskAction> takeoffActions(const TagTaskInput& input, RuntimeTime now);
    void trackLandingXY(const TagLandingFixInput& fix, double dt);
    void sessionFail(const std::string& reason);
    void sessionTaskPhase(const char* phase, bool landing, bool waitingDisarm);
    void sessionObserveControl(bool armed, bool offboard, bool landedGround, bool nativeLand);
    static std::string mapSessionFault(const std::string& reason);
    bool hasAction(const std::vector<TagTaskAction>& actions, TagTaskAction action) const;

    TagTaskConfig config_;
    std::uint64_t sessionId_{0};
    TagTaskState state_{TagTaskState::Idle};
    TagTaskPhase phase_{TagTaskPhase::Idle};
    std::string reason_;
    RuntimeTime entered_{};
    RuntimeTime lastUpdate_{};
    bool hasLastUpdate_{false};
    std::optional<RuntimeTime> sessionLastStamp_;
    bool cancelled_{false};
    bool armRequested_{false};
    bool flightStartedSet_{false};
    RuntimeTime flightStarted_{};
    bool armedSeen_{false};
    std::optional<RuntimeTime> poseMissingSince_;
    std::optional<RuntimeTime> sendingMissingSince_;
    std::optional<RuntimeTime> sensorsMissingSince_;
    std::optional<std::uint64_t> bootEpoch_;
    std::optional<Vec3> hold_;
    std::optional<Vec3> takeoffOrigin_;
    std::optional<Vec3> landingOrigin_;
    std::optional<double> groundZ_;
    std::optional<double> initialYaw_;
    std::optional<double> yawSetpoint_;
    bool airborneHold_{false};
    std::int32_t stageIndex_{-1};
    std::optional<RuntimeTime> stageSince_;
    std::optional<RuntimeTime> settleSince_;
    std::optional<RuntimeTime> alignSince_;
    std::optional<RuntimeTime> lastLandingTick_;
    std::optional<RuntimeTime> landingSince_;
    std::optional<RuntimeTime> nearGroundSince_;
    std::optional<RuntimeTime> nativeLandStarted_;
    std::optional<RuntimeTime> landSince_;
    std::optional<RuntimeTime> lastTagStamp_;
    std::optional<RuntimeTime> landingCaptureStamp_;
    std::optional<RuntimeTime> lastApproachStamp_;
    int tagSamples_{0};
    int landingCaptureSamples_{0};
    int approachSamples_{0};
    bool tagCaptured_{false};
    bool goalReached_{false};
    bool nativeLandConfirmed_{false};
    bool disarmRequested_{false};
    bool captureReady_{false};
    std::optional<double> finalCaptureZ_;
    Vec3 segmentStart_{Vec3::Zero()};
    Vec3 segmentGoal_{Vec3::Zero()};
    double segmentYawStart_{0.0};
    double segmentYawGoal_{0.0};
    double segmentDuration_{0.02};
    std::optional<Vec3> landingSetpoint_;
    Vec3 landingVelocity_{Vec3::Zero()};
    std::optional<TagLandingFixInput> lastConfirmedFix_;
    std::uint64_t referenceSequence_{0};
    std::vector<TagTaskEvent> history_;
    std::size_t emittedEvents_{0};
    TagSessionState sessionState_{TagSessionState::Waiting};
    std::string sessionReason_;
    std::string sessionPhase_;
};

}  // namespace boomBirds
