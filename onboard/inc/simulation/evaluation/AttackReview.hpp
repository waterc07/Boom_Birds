#pragma once

#include <optional>
#include <string>
#include <vector>

namespace boomBirds::evaluation {

/// 旧 field.json 中的移动机构节奏（仅基地/前哨真值板心计算用，不进入业务控制）。
struct AttackMotion {
    double outpost{0.0};
    double stopBlueS{180.0};
    double stopRedS{180.0};
};

struct AttackPlanView {
    std::string observeKind;  // "base" | "outpost"
    bool attack{false};
    std::string team{"blue"};
};

/// 真值航迹样本（t 秒、场地 ENU m、速度 m/s）。仅评价侧读取，不对业务暴露。
struct AttackTrackSample {
    double timeS{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    double truthVxMps{0.0};
    double truthVyMps{0.0};
    double truthVzMps{0.0};
};

/// 旧 session.jsonl 的终态证据；适配器读到首个 FAULT_LATCHED/COMPLETE 即停止并传入。
struct AttackSessionEvidence {
    std::optional<std::string> state;
    std::optional<std::string> reason;
};

/// 旧 assess_attack 写回 row 与 attack.json 的字段。速度 m/s，距离 m，时间 s。
/// attackSpeedMps/attackMinM 为旧 row 展示精度（3/4 位小数）；*Raw 为 attack.json 原值。
struct AttackReviewResult {
    bool attackOk{false};
    std::string attackNote{"invalid_plan"};
    std::optional<double> attackSpeedMps;
    std::optional<double> speedRawMps;
    std::optional<double> impactS;
    std::optional<std::string> plate;
    std::optional<double> attackMinM;
    std::optional<double> minRawM;
    std::optional<double> minTimeS;
    std::optional<std::string> minPlate;
    std::string sessionState{"unverified"};
    std::string sessionReason;
    bool success{false};
    bool success30{false};
    bool wallSuccess30{false};
};

/// 旧 assess_attack 的纯真值判定：真值板心 0.15 m 内为命中；撞击速度取进入命中前最后一个真值样本。
/// 命中前速度 < 3.0 m/s 记 too_slow；从未命中记 no_impact；未进入 attack 记 not_started；非法计划记 invalid_plan。
/// 输入：计划视图、攻击起点（取 attack_runup，否则 attack_start，0 视为未设）、真值航迹、motion 与
/// fieldAvailable（field.json 缺失时适配器置 false；仅在已开始攻击时影响判定）、session 终态、pass30 证据。
/// 会话闭锁或记录不全时 attackOk 可为真，但整架次 success 必须同时为 COMPLETE/landed_disarmed。
/// 真实图像攻击检测与 field.json/session.jsonl 读取未迁移；本函数不读取文件。
[[nodiscard]] AttackReviewResult evaluateAttackTruth(const AttackPlanView& plan,
                                                     const std::optional<double>& attackRunupS,
                                                     const std::optional<double>& attackStartS,
                                                     const std::vector<AttackTrackSample>& track,
                                                     const std::optional<AttackMotion>& motion,
                                                     bool fieldAvailable,
                                                     const AttackSessionEvidence& session,
                                                     bool pass30,
                                                     bool wallPass30);

}  // namespace boomBirds::evaluation
