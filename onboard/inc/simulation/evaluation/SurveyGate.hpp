#pragma once

#include <optional>
#include <string>
#include <vector>

#include "simulation/evaluation/VisitAudit.hpp"

namespace boomBirds::evaluation {

/// 旧 events 中 survey_gap_* 的时间与 detail 解包（次数为 epoch/streak 计数，其余为 s）。
/// 单位：时间 s；epoch/streak 为无量纲计数；anchorS 为 relocked 时间 s。
struct SurveyGapEvidence {
    std::optional<double> beginS;
    std::optional<double> resetS;
    std::optional<double> firstS;
    std::optional<double> readyS;
    std::optional<double> relockedS;
    std::optional<double> delayS;
    std::optional<double> oldEpoch;
    std::optional<double> resetEpoch;
    std::optional<double> resetExposedS;
    std::optional<double> newEpoch;
    std::optional<double> streak;
    std::optional<double> lastCoupledS;
    std::optional<double> anchorS;
};

/// 旧 survey_gate 输入：auditRange 结果由图像/遮挡适配器先算好；不伪造 range/box50 通过。
/// rangeOk/box50Ok/box50Frames 对应旧 auditRange 写回字段；case.json 缺失时 gapS 置 nullopt。
struct SurveyGateInput {
    bool rangeOk{false};
    bool box50Ok{false};
    int box50Frames{0};
    bool success{false};
    bool success30{false};
    bool wallSuccess30{false};
    bool observationWall30{false};
    std::vector<WaypointVisit> visits;
    std::optional<double> gapS;  // case.json survey_gap_s；缺失/unreadable 为 nullopt
    SurveyGapEvidence gap;
};

struct SurveyGateResult {
    bool hold5Ok{false};
    double holdWallS{0.0};
    bool surveyGapOk{false};
    std::optional<double> surveyGapS;
    std::optional<double> surveyReadyS;
    std::optional<double> surveyRecoveryS;
    bool rangeOk{false};
    bool box50Ok{false};
    int box50Frames{0};
    bool passed{false};
    bool success{false};
    bool success30{false};
    bool wallSuccess30{false};
    bool observationWall30{false};
};

/// 旧 survey_gate 的纯门控：停留 >=5 s（仿真与墙钟）、survey_gap 整段证据、range/box50 观测证据必须同时满足。
/// survey_gap 要求 wp_return == begin、begin+gap-1e-8 <= exposed <= reset、reset < first <= ready <= fix < align、
/// reset < last <= ready 且 ready-last<=0.25 s、begin < anchor <= fix 且 fix-anchor<0.35 s、delay==gap、
/// old+1==epoch==new 且 streak>=3；无 gap 且无 survey_gap_* 事件时放行。
/// 旧实现遇缺事件/缺键会捕获异常使 survey_gap_ok=0；此处同样不抛异常，缺字段保持未通过。
[[nodiscard]] SurveyGateResult evaluateSurveyGate(const SurveyGateInput& input, const PhaseTimes& phase);

}  // namespace boomBirds::evaluation
