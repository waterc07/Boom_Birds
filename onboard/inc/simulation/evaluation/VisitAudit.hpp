#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace boomBirds::evaluation {

/// 旧评估 phase 字典中的时间字段（单位 s，控制/仿真时基）。仅评价使用，不进入正式业务。
/// hasVioOff/hasWpDock 保留旧字典的“键存在性”：旧实现用 'vio_off' in phase / 'wp_dock' in phase
/// 区分“未注入”与“注入了 null”，从而影响返航窗口和严格判定分支。
struct PhaseTimes {
    std::optional<double> rtlRequestedS;
    std::optional<double> rtlStartS;
    std::optional<double> outS;
    std::optional<double> vioOffS;
    std::optional<double> vioMapS;
    std::optional<double> wpReturnS;
    std::optional<double> wpReachedS;
    std::optional<double> wpDockS;
    std::optional<double> alignS;
    std::optional<double> attackStartS;
    std::optional<double> attackRunupS;
    std::optional<double> touchS;
    std::optional<double> secondViewS;
    std::optional<double> mapReadyS;
    std::optional<double> backEntryS;
    bool hasVioOff{false};
    bool hasWpDock{false};
};

/// 旧 events.json 中 [time_s, name, detail] 的只读投影。detail 仅个别事件需要非空字符串（ego_start 序号）。
struct EvaluationEvent {
    double timeS{0.0};
    std::string name;
    std::string detail;
};

/// 旧航点结构（已归一化）：场地 ENU x/y（m）、相对 HOME 的高度 h（m）、速度上限（m/s）、连续保持（s）。
/// yaw 为目标航向（度）；nullopt 表示旧任务未指定 yaw，不检查航向。
struct WaypointSpec {
    double xM{0.0};
    double yM{0.0};
    double heightAboveHomeM{0.0};
    double speedMps{0.0};
    double holdS{0.0};
    std::optional<double> yawDeg;
};

/// 航迹样本：同时含 Gazebo 真值（t*/t 前缀）与估计值，仅用于仿真飞后复核。
struct VisitTrackSample {
    double timeS{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    double estimateX{0.0};
    double estimateY{0.0};
    double estimateZ{0.0};
    double velocityX{0.0};
    double velocityY{0.0};
    double velocityZ{0.0};
    std::optional<double> truthYawRad;
    std::optional<double> estimateYawRad;
    std::optional<double> wallS;  // 墙钟/录制时间戳（s）；存在时才计算 hold_wall_s
};

/// 旧 audit_points 的到点明细。窗口、误差与门限含义见 VisitAudit.cpp。
struct WaypointVisit {
    int index{0};
    double timeS{0.0};
    double xM{0.0};
    double yM{0.0};
    std::optional<double> xyM;
    std::optional<double> zM;
    std::optional<double> estimateXyM;
    std::optional<double> vxyMps;
    std::optional<double> windowS;
    bool ok{false};
    std::optional<double> holdWallS;
    std::optional<double> targetYawDeg;
    std::optional<double> yawDeg;
    std::optional<double> estimateYawDeg;
    std::optional<double> yawErrorDeg;
    std::optional<double> estimateYawErrorDeg;
    std::optional<double> maxYawDeg;
    std::optional<double> maxEstimateYawDeg;
};

/// 航点到点复核结果。失败返回 false 且保留已核实的前缀；不抛异常（输入非法按旧实现判失败）。
struct VisitAuditResult {
    bool ok{false};
    std::vector<WaypointVisit> visits;
};

/// 复核每个 wp_reached：连续保持窗口内估计位置/速度与真值偏差、事件顺序、航点序号。
/// 单位：时间 s、位置 m、速度 m/s、角度 deg；homeZEnuM 为 HOME 的场地 ENU 高度（m），与旧 HOME[2] 对应。
[[nodiscard]] VisitAuditResult auditPoints(const std::vector<WaypointSpec>& points,
                                           const std::vector<EvaluationEvent>& events,
                                           const std::vector<VisitTrackSample>& track,
                                           double homeZEnuM);

/// 旧 return_window：有 wp_dock 键时取 out（并下界到 vio_map）到 wp_reached；否则 wp_return 到 align。
struct ReturnWindow {
    std::optional<double> startS;
    std::optional<double> endS;
};
[[nodiscard]] ReturnWindow returnWindow(const PhaseTimes& phase);

/// 返航窗口统计所需航迹列（时间 s、估计/真值 ENU m、vio_ok == 1、传感器年龄 s、yaw rad、耦合计数等）。
struct WindowTrackSample {
    double timeS{0.0};
    double estimateX{0.0};
    double estimateY{0.0};
    double estimateZ{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    bool vioOk{false};  // 对应旧 track.csv 的 vio_ok == 1
    double lastFlowS{0.0};
    double lastAltS{0.0};
    double lastCoupledS{0.0};
    double yawRad{0.0};
    double truthYawRad{0.0};
    bool locked{false};
    std::int64_t coupledCount{0};
    double wallS{0.0};
    double queueS{0.0};
};

/// 旧评分行中供 window_stats 读取的恢复证据字段（缺省即旧 row.get 默认语义）。
struct WindowRecoveryEvidence {
    std::optional<bool> faultVio;
    std::optional<double> faultSpeedMps;
    std::optional<double> stoppedS;
    std::optional<int> searchHits;
    std::optional<bool> vioCut;
    std::optional<int> vioGateErrors;
    std::optional<double> touchS;
};

/// 返航窗口与重定位恢复统计结果；未计算字段保持 nullopt（对应旧 row 中的 None）。
struct WindowStatsResult {
    std::optional<double> returnS;
    std::optional<double> okS;
    std::optional<std::size_t> returnN;
    std::optional<std::size_t> okN;
    std::optional<double> returnStrictPct;
    std::optional<double> returnTimePct;
    std::optional<double> returnBadS;
    std::optional<double> returnMaxBadS;
    std::optional<double> returnXyP95M;
    std::optional<double> returnVioHz;

    std::optional<double> restoredS;
    std::optional<double> wallRecoveryS;

    std::optional<double> recoveryS;
    std::optional<double> recoveryXyM;
    std::optional<double> recoveryZM;
    std::optional<double> recoveryYawDeg;
    std::optional<std::int64_t> updatesAtReturn;
    std::optional<double> flowAgeS;
    std::optional<double> coupledAgeS;
    std::optional<double> bridgeP95M;
    std::optional<double> bridgeMaxM;
    std::optional<double> flowPct;
    std::optional<double> rangePct;
    std::optional<double> flowTimePct;
    std::optional<double> rangeTimePct;
    std::optional<bool> relocked;
    std::optional<bool> vioOk;
};

/// 旧 window_stats：按 vio_map 截止制动接管计算返航可用率与重定位恢复指标。
/// 时间 s、位置 m、角度 deg、比例 %；frames 为 inputs.csv 中 vio_stamp 的去重集合（s）。
/// 控制时间非空/有限/严格递增不成立时抛 std::invalid_argument（旧 ValueError("bad control time")）。
/// 恢复证据必须提供有效恢复事件，否则 relocked/vio_ok 保持 false，不能用 back_entry 冒充重锁。
[[nodiscard]] WindowStatsResult windowStats(const std::vector<WindowTrackSample>& track,
                                            const PhaseTimes& phase,
                                            const WindowRecoveryEvidence& evidence,
                                            const std::vector<double>& frames);

/// 评价航迹样本（真值 ENU 米与真值航向/速度；仅评价侧）。
struct CourseTrackSample {
    double timeS{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    double truthVxMps{0.0};
    double truthVyMps{0.0};
    double truthYawRad{0.0};
};

struct ObstacleBox {
    double centerX{0.0};
    double centerY{0.0};
    double centerZ{0.0};
    double sizeX{0.0};
    double sizeY{0.0};
    double sizeZ{0.0};
};

/// 旧 course_and_clearance 的统计字段；未设置项为 nullopt（旧 row 未写入）。
struct CourseClearanceResult {
    std::optional<double> courseP95Deg;
    std::optional<double> courseMaxDeg;
    std::optional<std::size_t> courseBackwardN;
    std::optional<std::size_t> courseSamples;
    std::size_t turnSamples{0};
    std::optional<double> turnP95Deg;
    std::optional<double> turnMaxDeg;
    std::size_t bypasses{0};
    std::size_t brakes{0};
    std::optional<double> obstacleMarginM;
    std::optional<bool> obstacleOk;
};

/// 旧 course_and_clearance：真值速度与航向夹角、3 s 窗口转向样本、绕障/制动事件计数、
/// 首段固定障碍的采样线段净空（AABB 距离 - 半段位移 - 0.11 m 整机包络）。
/// 输入非有限或障碍模式下航迹不足 2 点时抛 std::invalid_argument（旧实现为 ValueError/NaN 未定义）。
[[nodiscard]] CourseClearanceResult courseAndClearance(const std::vector<CourseTrackSample>& track,
                                                       const std::vector<EvaluationEvent>& events,
                                                       const std::optional<ObstacleBox>& obstacle);

}  // namespace boomBirds::evaluation
