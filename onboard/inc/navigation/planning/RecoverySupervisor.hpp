#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"
#include "common/types/Time.hpp"

namespace boomBirds::navigation {

/// 旧 rmuc2027_recovery.py〔DockAnchor〕：测绘的板中心/板前向/机位/测距安装偏置，ENU 米/弧度。
struct DockAnchor {
    Vec3 centerEnuM{Vec3::Zero()};
    double yawRad{0.0};
    Vec3 dockEnuM{Vec3::Zero()};
    Vec3 rangeOffsetFluM{Vec3::Zero()};
};

/// 校验 anchor 各向量有限、yaw 有限且 dock.z >= center.z（旧 __post_init__ 契约）。
[[nodiscard]] Status validateDockAnchor(const DockAnchor& anchor);

/// 失锁/冲击恢复阶段；覆盖旧 Mission 的 stabilize/brake/settle/probe/back_entry/home/
/// align/descend/touch/cut/complete/abort 中不依赖图像/地图的离线部分。
enum class RecoveryPhase : std::uint8_t {
    Idle = 0,
    Stabilize = 1,
    Brake = 2,
    Settle = 3,
    Probe = 4,
    BackEntry = 5,
    Home = 6,
    Align = 7,
    Descend = 8,
    Touch = 9,
    Cut = 10,
    Complete = 11,
    Abort = 12,
};

[[nodiscard]] const char* toString(RecoveryPhase phase);

enum class RecoveryEventKind : std::uint8_t {
    EnteredPhase = 0,
    ShockImpact = 1,
    NavigationLost = 2,
    ControlLost = 3,
    ProbeStarted = 4,
    RelockAccepted = 5,
    FinalLeg = 6,
    Touchdown = 7,
    Cut = 8,
    Completed = 9,
    Aborted = 10,
};

[[nodiscard]] const char* toString(RecoveryEventKind kind);

struct RecoveryEvent {
    RuntimeTime stamp{};
    RecoveryEventKind kind{RecoveryEventKind::EnteredPhase};
    RecoveryPhase phase{RecoveryPhase::Idle};
    std::string reason;
};

struct RecoveryConfig {
    // 冲击回稳窗口（旧 stabilizeStep）：故障后最多 2 s 必须回稳；quiet 连续 0.25 s；
    // 光流/斜距年龄分别 <= 0.12 s 才允许进入 Brake。
    Duration shockTimeout{seconds(2.0)};
    Duration shockQuietHold{milliseconds(250)};
    Duration shockFlowFresh{milliseconds(120)};
    Duration shockAltFresh{milliseconds(120)};
    // 制动/失锁探测超时与门限（旧 Mission.step brake/settle/probe）。
    Duration flowTimeout{milliseconds(420)};
    Duration altTimeout{milliseconds(650)};
    double brakeStopSpeedMps{0.13};
    Duration brakeSettleHold{milliseconds(280)};
    Duration brakeTimeout{seconds(3.0)};
    double settleSpeedMps{0.08};
    double settleVerticalSpeedMps{0.08};
    Duration settleQuietHold{milliseconds(400)};
    Duration settleMinAge{seconds(2.25)};
    Duration settleNotStationaryTimeout{seconds(8.0)};
    double probeDistanceM{0.36};
    Duration probeMinAge{seconds(4.9)};
    Duration probeTimeout{seconds(12.0)};
    // 返航/对准/下降/接地约束（旧 Mission.step back_entry/home/align/descend/touch/cut）。
    double backEntryRadiusM{0.15};
    double backEntrySpeedMps{0.30};
    Duration returnFlowTimeout{milliseconds(420)};
    Duration returnCoupledTimeout{milliseconds(250)};
    Duration returnFixTimeout{milliseconds(250)};
    Duration returnTagTimeout{milliseconds(180)};
    Duration returnAltTimeout{milliseconds(650)};
    double approachRadiusM{0.12};
    double approachSpeedMps{0.25};
    double homeRadiusM{0.12};
    double homeSpeedMps{0.17};
    Duration homeTagFresh{milliseconds(180)};
    Duration homeTimeout{seconds(15.0)};
    double alignHomeRadiusM{0.04};
    double alignSpeedMps{0.07};
    Duration alignTagFresh{milliseconds(140)};
    Duration alignMinAge{milliseconds(450)};
    Duration alignTimeout{seconds(6.0)};
    Duration descendTagLostAge{milliseconds(550)};
    double descendTagLostHeightM{0.14};
    double dockDescentFloorOffsetM{0.065};
    double descentRateMps{0.17};
    double touchdownRangeM{0.055};
    double touchdownHomeRadiusM{0.075};
    Duration touchHold{milliseconds(360)};
    Duration cutTimeout{seconds(9.0)};
    // 速度输出上限（旧 control 中 slow=.43、返航接近 min(speed,.90)、末段 .20）。
    double maxSpeedMps{1.0};
    double slowSpeedMps{0.43};
    double returnCruiseSpeedMps{0.90};
    double returnApproachSpeedMps{0.20};
};

/// 返航/降落几何与航线选择（ENU 米；短航线跳过 entry 直接返 home）。
struct RecoveryGeometry {
    Vec2 home{Vec2::Zero()};
    Vec2 entry{Vec2::Zero()};
    Vec2 approach{Vec2::Zero()};
    double dockZ{0.0};
    double cruiseZ{0.0};
    double homeYawRad{0.0};
    bool shortRoute{false};
};

/// 恢复输入：图像/地图/全局检索相关证据不在此伪造，必须以外部已确认标志/时间戳输入。
/// - probeReady：旧 scanAt/dwell 条件满足（相机/地图子系统提供）；决定 Settle->Probe 与 not_stationary。
/// - relockEvidenceReady：旧 confirm>=3 && crossChecked && 地图/光流/高度新鲜等证据已满足；
///   vioRecovered 仅用于标签（旧 vio_map vs map_only），不在本模块重算视觉。
struct RecoveryInput {
    RuntimeTime now{};
    NavigationState navigation;
    bool armed{false};
    bool offboard{false};
    bool shockImpact{false};  ///< ShockDetector event==Impact 的一次性输入；振动不触发冲击恢复。
    bool shockQuiet{false};   ///< ShockDetector.quiet（回稳门限）。
    bool vioLost{false};      ///< 外部失锁探测（旧 advance 的 vio_lost 条件）。
    bool probeReady{false};
    bool relockEvidenceReady{false};
    bool vioRecovered{false};
    bool tofBrake{false};
    bool bypassActive{false};
    bool allowAidedApproach{true};
    std::optional<RuntimeTime> lastFlow;
    std::optional<RuntimeTime> lastAlt;
    std::optional<RuntimeTime> lastVio;
    std::optional<RuntimeTime> lastFix;
    std::optional<RuntimeTime> lastTag;
    std::optional<RuntimeTime> lastCoupled;
    std::optional<double> rangeToGroundM{std::nullopt};
};

struct RecoveryDecision {
    RecoveryPhase phase{RecoveryPhase::Idle};
    std::string reason;
    bool phaseChanged{false};
    bool abort{false};
    bool latched{false};
    bool requestNavigationReset{false};  ///< 旧 nav.reset()：调用方清除 flow/锁存/VIO 连续性。
    bool requestReturn{false};             ///< 旧 rtlAt 建议；冲击（impact）触发时置位。
    Vec2 goal{Vec2::Zero()};
    double targetZ{0.0};
    double allowedSpeedMps{0.0};
    bool finalLeg{false};
    bool probeActive{false};
    bool quiet{false};
    std::vector<RecoveryEvent> events;
};

/// 失锁/冲击恢复状态机（离线部分）：移植旧 Navigator/Mission 中不依赖图像的部分：
/// 制动/回稳/探测/返航/对准/下降/接地/上锁阶段、时间窗、失锁看门狗、返航 aiding 门、
/// 高度与落点约束、速度上限。World 位置/速度由输入 navigation 提供，不读取真值。
/// 线程约束：非线程安全，仅由控制线程串行调用；不访问相机/地图/全局检索/设备。
class RecoverySupervisor {
public:
    explicit RecoverySupervisor(RecoveryGeometry geometry, RecoveryConfig config = {});

    /// 新架次重置到 Idle 并清空所有计时/锁存/hold。
    void reset();

    /// 返回本周期决策与阶段事件；时间回退/重复输入/受控丢失/超时均闭锁 Abort。
    RecoveryDecision step(const RecoveryInput& input);
    /// 显式触发恢复（例如任务/操作员在 Idle 请求返航），返回是否接受（仅 Idle 可触发）。
    bool beginRecovery(RuntimeTime now, const RecoveryInput& input);

    [[nodiscard]] RecoveryPhase phase() const { return phase_; }
    [[nodiscard]] bool terminal() const {
        return phase_ == RecoveryPhase::Complete || phase_ == RecoveryPhase::Abort;
    }
    [[nodiscard]] bool latched() const { return phase_ == RecoveryPhase::Abort; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] std::optional<RuntimeTime> phaseSince() const { return since_; }
    [[nodiscard]] const RecoveryGeometry& geometry() const { return geometry_; }
    [[nodiscard]] const RecoveryConfig& config() const { return config_; }

private:
    RecoveryGeometry geometry_;
    RecoveryConfig config_;
    RecoveryPhase phase_{RecoveryPhase::Idle};
    std::string reason_;
    std::optional<RuntimeTime> since_;
    std::optional<RuntimeTime> lastStepTime_;
    std::optional<RuntimeTime> shockSince_;
    std::optional<RuntimeTime> quietSince_;
    std::optional<RuntimeTime> restoredAt_;
    Vec2 hold_{Vec2::Zero()};
    Vec2 probe_{Vec2::Zero()};
    Vec2 pivot_{Vec2::Zero()};
    Vec2 goal_{Vec2::Zero()};
    double holdZ_{0.0};
    double targetZ_{0.0};
    bool finalLeg_{false};
    bool returnRequested_{false};
};

}  // namespace boomBirds::navigation
