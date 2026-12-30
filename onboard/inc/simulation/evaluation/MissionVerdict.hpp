#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "simulation/evaluation/VisitAudit.hpp"

namespace boomBirds::evaluation {

/// 旧评分计划中 classify 判定所需的只读摘要；由已归一化的任务计划生成。
struct MissionPlanSummary {
    int faultSegment{0};  // 1-based；0 表示无故障段
    double gapS{0.0};
    bool obstacle{false};
    bool moving{false};
    bool hasCrossing{false};  // 旧 plan['crossing'] 非空（列表）
    bool manual{false};       // 手动布障
    std::vector<WaypointSpec> points;  // 至少 1 个；仅取速度上限，校验由计划侧完成
};

/// classify 判定所需评分证据。字段对应旧评分行 row 的输入键；未提供等同于旧 row.get 缺失。
struct MissionVerdictEvidence {
    std::optional<double> touchS;
    bool gradeError{false};  // 旧 grade_error 非空即真
    bool cadOk{false};
    bool px4Ok{false};
    bool tagOk{false};
    bool landOk{false};
    std::optional<bool> autoDisarm;
    std::optional<bool> relocked;
    std::optional<bool> vioOk;
    std::optional<int> okN;
    std::optional<bool> obstacleOk;
    std::optional<double> returnTimePct;
    std::optional<bool> faultInEgo;
    std::optional<bool> movingOk;
    std::optional<bool> crossingManual;
    std::optional<int> egoPlans;
    std::optional<int> egoFirstPlans;
    std::optional<bool> vioCut;
    std::optional<double> armToDisarmS;
    std::optional<double> wallArmToDisarmS;
    std::optional<bool> pass30;
    std::optional<bool> wallPass30;
    std::optional<bool> egoUnforcedOk;
    std::optional<bool> egoContinuous;
    std::optional<bool> egoInflight;
    std::optional<bool> crossingSync;
    std::optional<bool> egoFirstInflight;
    std::optional<bool> crossingPreset;
    std::optional<int> crossingVersion;
    std::optional<int> crossingPassCount;
    // 故障注入分支由 classify 保留的既有字段（通常来自 windowStats / 旧评分行）。
    std::optional<double> restoredS;
    std::optional<std::string> mode;
};

/// 旧 classify 写回的派生字段；与旧评分行同名键一一对应（snake_case -> lowerCamelCase）。
/// 成功语义：wp_ok && fault_ok && landed && return_time_pct && 障碍条件；moving 另加移动绕障/穿越证据。
/// strict_30 只在 moving 计划出现；手动布障时为 nullopt（旧 None），不冒充通过。
struct MissionVerdictResult {
    int rtlRequested{0};
    std::optional<double> rtlRequestedS;
    bool rtlStarted{false};
    std::optional<double> rtlStartS;
    std::optional<bool> rtlSuccess;
    std::size_t wpCount{0};
    std::size_t wpReached{0};
    bool wpOk{false};
    std::optional<double> wpMaxXyM;
    std::optional<double> wpMaxZM;
    std::optional<double> wpMaxYawDeg;
    double speedCmdMps{0.0};
    double gapS{0.0};
    std::string route{"waypoints"};
    std::optional<double> triggerM;
    std::optional<double> restoredS;
    std::optional<std::string> mode;
    std::optional<bool> vioOk;
    std::optional<bool> relocked;
    bool success{false};
    std::optional<bool> success30;
    std::optional<bool> wallSuccess30;
    std::optional<bool> strict30;
};

/// 旧 evaluation.rmuc2027_verdict.classify 的纯判定迁移。
/// 输入：已归一化计划摘要、行证据、phase 时间（含键存在性）、航点复核结果与 visits。
/// 输出：派生判定；不读写文件、不生成真值。预算速度/时间单位 m/s、s。
/// 与旧实现一致：提前回库（rtl_start 存在）时 wp_ok 必须为 0，但仍保留实际注入与恢复证据。
/// 计划 points 为空或 visits 缺少 xy_m/z_m 时抛 std::invalid_argument（旧实现为 ValueError/KeyError）。
[[nodiscard]] MissionVerdictResult classifyMission(const MissionPlanSummary& plan,
                                                   const MissionVerdictEvidence& evidence,
                                                   const PhaseTimes& phase,
                                                   bool waypointAuditOk,
                                                   const std::vector<WaypointVisit>& visits);

}  // namespace boomBirds::evaluation
