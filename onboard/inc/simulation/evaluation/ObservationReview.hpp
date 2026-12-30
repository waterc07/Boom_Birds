#pragma once

#include <optional>
#include <string>
#include <vector>

#include "simulation/evaluation/VisitAudit.hpp"

namespace boomBirds::evaluation {

/// 观测任务计划（旧 _normalize 固定模板的只读投影，坐标/高度单位 m、速度 m/s、停留 s、yaw 度）。
/// 仅固定、非编辑、非攻击的红/蓝双方前哨或基地观测模板参与评分；editable/attack 尚未迁移。
struct ObservationWaypoint {
    double xM{0.0};
    double yM{0.0};
    double heightAboveHomeM{0.0};
    double speedMps{0.0};
    double holdS{0.0};
    std::optional<double> yawDeg;
};

struct ObservationPlanView {
    std::string name;
    std::string observeKind;                 // "base" | "outpost"
    std::optional<std::string> observeSide;  // 旧 plan.get('observe_side')；缺失为 nullopt
    std::string team{"blue"};
    bool hasRadarBoard{false};
    bool radarBoard{false};
    bool hasAttack{false};
    bool attack{false};
    bool hasEditable{false};
    bool editable{false};
    bool hasUnknownFields{false};  // 适配器遇到 DTO 未表示的额外键时置 true，防止改写模板混入
    int faultSegment{0};
    double gapS{0.0};
    std::vector<ObservationWaypoint> points;
};

/// 校验任务是否等于旧 _normalize 后的固定观测模板（观察目标为对方阵营、红方镜像且 yaw 按旧式归一）。
/// 旧 assess_observation 通过 plan == _normalize(plan) 拒绝改写模板；可编辑观测与攻击模式不在此实现。
[[nodiscard]] bool isNormalizedObservationPlan(const ObservationPlanView& plan);

/// 旧 rgb.csv / 图像分类 / 实时屏幕核验经适配器得到的逐曝光证据（只读，不进入业务）。
/// scene 为分类标签（"base"/"outpost"/"unknown"等）；similarity 在 [0,1]；实时模式可带屏幕延迟。
struct ObservationClassification {
    std::string scene;
    double similarity{0.0};
    std::optional<double> delayMs;
};

struct ObservationExposureSample {
    int frame{0};
    double stampS{0.0};
    std::optional<ObservationClassification> classification;
};

struct ObservationPhoto {
    int frame{0};
    double stampS{0.0};
    std::string scene{"unknown"};
    double similarity{0.0};
    std::optional<double> delayMs;
};

struct ObservationRowInput {
    bool success{false};  // 旧 row.success（飞行成功；进入观测前的既有结论）
    bool cadOk{false};
    bool px4Ok{false};
    bool tagOk{false};
    bool landOk{false};
    bool gradeError{false};
    std::optional<bool> autoDisarm;
    bool clockOk{false};
    std::optional<double> armToDisarmS;
    std::optional<double> wallArmToDisarmS;
};

/// 观测复核结果；字段对应旧 assess_observation 写回 row 的键。photos 与 observation.json 的 frames 同义。
struct ObservationReviewResult {
    std::optional<std::string> observationMode;  // live 模式为 "live"，离线图像模式为 nullopt
    std::optional<int> observationReady;         // 实时模式含有效 delay_ms 的帧数
    std::optional<std::string> observationSide;
    std::string observationScene{"unknown"};
    bool observationOk{false};
    std::string observationNote{"invalid_plan"};
    int observationTotal{0};
    int observationFrames{0};
    std::optional<int> observationFrame;
    std::optional<double> observationStamp;
    bool observationReturnOk{false};
    bool flightSuccess{false};
    bool success{false};
    bool success30{false};
    bool wallSuccess30{false};
    bool observationWall30{false};
    std::vector<ObservationPhoto> photos;
};

/// 旧 assess_observation 的纯复核部分。
/// 输入：固定观测计划、phase（取 wp_return）、旧行输入、航点 visits、rgb 曝光样本（已按文件顺序）、
/// live 标志、evidenceReadable（适配器读 rgb/plates/screen 或分类出错时置 false，复现 camera_log 语义）。
/// 只统计起飞后停留窗口 [stop.t-hold, stop.t] 内每 5 帧、帧号与曝光时间严格递增的曝光；
/// 目标类命中 >=3 帧、占全部曝光 >=60% 且命中首末曝光间隔 >=0.30 s 才确认。
/// 画面分类/实时屏幕核验（含 SHA-256 与图像读取）在适配器中完成，本函数不读取图像、不伪造分类。
[[nodiscard]] ObservationReviewResult evaluateObservation(const ObservationPlanView& plan,
                                                          const std::optional<double>& returnedS,
                                                          const std::optional<double>& touchS,
                                                          const ObservationRowInput& row,
                                                          const std::vector<WaypointVisit>& visits,
                                                          const std::vector<ObservationExposureSample>& samples,
                                                          bool live,
                                                          bool evidenceReadable = true);

}  // namespace boomBirds::evaluation
