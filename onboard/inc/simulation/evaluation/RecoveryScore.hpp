#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "simulation/evaluation/VisitAudit.hpp"

namespace boomBirds::evaluation {

/// 旧 recovery_score 读取的 case.json 字段（路线/流量/种子/指令速度 m/s/触发距离 m/断流 s）。
struct RecoveryCase {
    std::string route;
    int flow{0};
    int seed{0};
    double speedCmdMps{0.0};
    double triggerM{0.0};
    double gapS{0.0};
};

/// 旧 audit.json 的离地接触真值（t 秒、xy 误差 m、下沉/水平速度 m/s）。
struct RecoveryContact {
    double tS{0.0};
    double errorXyM{0.0};
    double downMps{0.0};
    double horizontalMps{0.0};
};

/// 旧 audit.json 的飞控/PX4/ULog 审计摘要；文件与 ULog 解码未迁移，由适配器解析后传入。
struct RecoveryAudit {
    std::optional<double> takeoffS;
    std::optional<double> disarmedS;
    std::optional<RecoveryContact> contact;
    bool autoDisarmed{false};
    bool gpsFusionOff{false};
    bool failsafe{false};
    bool offboardWhileArmed{false};
    int dropouts{0};
    bool landed{false};
    bool fileCorruption{false};
};

/// 旧 CAD 净空 JSON 摘要（verdict 字符串与静态/脚/支撑余量 m）。
struct RecoveryClearance {
    std::string verdict;
    double staticMarginM{0.0};
    double footMinM{0.0};
    double supportMarginM{0.0};
};

/// 旧 fixes.json 条目（search 成功时间用于 search_s；t 秒）。
struct RecoveryFixEvent {
    std::string stage;
    std::string reason;
    double timeS{0.0};
};

/// 旧 track.csv 行（质量/恢复评分用；t 秒、位置/真值 m、yaw/tyaw rad、真值速度 m/s、传感器年龄 s、
/// vio_ok 0/1、耦合计数与 confirm 计数）。仅评价/回放侧读取，不进入业务。
struct RecoveryTrackSample {
    double timeS{0.0};
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    double yawRad{0.0};
    double truthYawRad{0.0};
    double truthVxMps{0.0};
    double truthVyMps{0.0};
    double imuAgeS{0.0};
    int vioOk{0};
    double lastCoupledS{0.0};
    double lastFlowS{0.0};
    double lastAltS{0.0};
    std::int64_t coupled{0};
    int confirm{0};
};

/// 纯评分输入：旧 score() 读的文件已由适配器解析为 DTO；缺失文件/ULog/CAD 解码仍 BLOCKED。
struct RecoveryScoreInput {
    std::string runName;
    RecoveryCase caseInfo;
    RecoveryAudit audit;
    RecoveryClearance clearance;
    std::vector<EvaluationEvent> events;
    std::vector<RecoveryTrackSample> track;
    std::vector<RecoveryFixEvent> fixes;
    bool hasVioOkColumn{true};
};

/// 旧 recovery_score.score 的全部纯统计输出（字段对应旧 dict；缺省分支保持 nullopt）。时间 s、距离 m、速度 m/s、角度 deg。
struct RecoveryScoreResult {
    std::string run;
    std::string route;
    int flow{0};
    int seed{0};
    double speedCmdMps{0.0};
    double triggerM{0.0};
    double gapS{0.0};
    std::string endEvent;
    std::string endReason;
    std::optional<double> faultS;
    std::optional<double> brakeS;
    std::optional<double> holdS;
    std::optional<double> epochS;
    std::optional<double> probeS;
    std::optional<double> restoredS;
    std::optional<double> tagS;
    std::optional<double> takeoffS;
    std::optional<double> contactS;
    std::optional<double> disarmS;
    std::string cad;
    double marginM{0.0};
    double feetM{0.0};
    double rimM{0.0};
    double maxImuAgeS{0.0};
    bool autoDisarmed{false};
    bool gpsOff{false};
    bool failsafe{false};
    bool offboard{false};
    int dropouts{0};
    int airN{0};
    int within10N{0};
    int within30N{0};
    std::optional<double> xyP50M;
    std::optional<double> xyP95M;
    std::optional<double> xyMaxM;
    std::optional<double> zP95M;
    std::optional<double> yawP95Deg;
    std::optional<double> within30Pct;
    std::optional<double> within10Pct;
    std::optional<bool> faultVio;
    std::optional<double> faultAgeS;
    std::optional<double> cameraOnS;
    std::optional<double> view2S;
    std::optional<double> faultSpeedMps;
    std::optional<double> faultX;
    std::optional<double> faultY;
    std::optional<double> latencyS;
    std::optional<double> bridgeP95M;
    std::optional<double> bridgeMaxM;
    std::optional<double> flowPct;
    std::optional<double> rangePct;
    std::optional<double> stoppedS;
    std::optional<double> excursionM;
    std::optional<double> holdDriftM;
    std::optional<double> holdDzM;
    std::optional<double> recoveryS;
    std::optional<double> recoveryXyM;
    std::optional<double> recoveryZM;
    std::optional<double> recoveryYawDeg;
    std::optional<std::int64_t> updatesAtReturn;
    std::optional<double> flowAgeS;
    std::optional<double> coupledAgeS;
    std::optional<double> returnVioPct;
    std::optional<double> landM;
    std::optional<double> landDown;
    std::optional<double> landHorizontal;
    bool vioStart{false};
    bool mapOnly{false};
    bool vioReturn{false};
    std::optional<double> returnStrictPct;
    std::optional<double> vioConfirmS;
    std::optional<double> searchS;
    std::optional<double> threeMapS;
    bool braked{false};
    bool relocked{false};
    bool px4Ok{false};
    bool success{false};
    bool fullVio{false};
};

/// 旧 rmuc2027_recovery_score.score 的纯聚合：飞后对真值/估计/相位/审计/CAD/搜索事件做统计与门限判定。
/// 不读取 JSON/CSV/ULog/CAD，凭据与硬件交互未涉及；空事件或空航迹/时间非严格递增抛 std::invalid_argument。
/// 门限：px4_ok 需 complete + align + gps_fusion_off + offboard + landed + auto_disarm + 无 failsafe/损坏/dropouts + contact；
/// relocked 需 braked + fault_vio + fault_speed>0.45 + second_view + recovery_xy<=0.10 m + yaw<=3 deg；
/// success 需 relocked + land_xy<=0.10 m + 0<=land_down<=0.30 m/s + cad=="CLEAR"；full_vio 另需 vio_map 相位。
[[nodiscard]] RecoveryScoreResult evaluateRecoveryScore(const RecoveryScoreInput& input);

}  // namespace boomBirds::evaluation
