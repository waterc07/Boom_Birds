#include "simulation/evaluation/AttackReview.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kArmorHitRadiusM = 0.15;
constexpr double kMinImpactSpeedMps = 3.0;
constexpr double kSlopeRad = kPi / 120.0;
constexpr std::array<double, 3> kLevelsM = {-0.132, 0.072, -0.030};

struct PlateOption {
    std::array<double, 3> center;
    const char* label;
};

[[nodiscard]] std::string sideName(const std::string& team) { return team == "blue" ? "red" : "blue"; }

[[nodiscard]] double outpostPhase(const std::optional<AttackMotion>& motion, const std::string& side, double timeS) {
    if (!motion.has_value()) {
        return 0.0;
    }
    const double stopS = side == "blue" ? motion->stopBlueS : motion->stopRedS;
    const double clampedS = std::max(0.0, std::min(timeS, stopS));
    const double progress = clampedS < 5.0 ? (clampedS * clampedS / 10.0) : (clampedS - 2.5);
    return motion->outpost * 0.8 * kPi * progress;
}

/// 旧 rmuc2027_armor.plates 的板心与标签（不迁轴/半尺寸，因为评分只用板心与标签）。
[[nodiscard]] std::vector<PlateOption> plateOptions(const std::string& kind, const std::string& side,
                                                    const std::optional<AttackMotion>& motion, double timeS) {
    std::vector<PlateOption> options;
    const bool blue = side == "blue";
    if (kind == "base") {
        const std::array<double, 3> center = blue ? std::array<double, 3>{11.45864, 0.0, 1.07081}
                                                  : std::array<double, 3>{-11.46024, 0.00005, 1.07081};
        // 标签需与旧实现逐字节一致；用静态字符串保存两个固定标签。
        static const std::string kBlueLabel = "蓝方基地中央板 · 1 号板";
        static const std::string kRedLabel = "红方基地中央板 · 1 号板";
        options.push_back({center, blue ? kBlueLabel.c_str() : kRedLabel.c_str()});
        return options;
    }
    const double numeric = blue ? 1.0 : -1.0;
    const double phase = outpostPhase(motion, side, timeS);
    const double upY = numeric * std::sin(kSlopeRad);
    const double upZ = std::cos(kSlopeRad);
    static const std::string kBlueLabels[3] = {"蓝方前哨 · 1 号板", "蓝方前哨 · 2 号板", "蓝方前哨 · 3 号板"};
    static const std::string kRedLabels[3] = {"红方前哨 · 1 号板", "红方前哨 · 2 号板", "红方前哨 · 3 号板"};
    for (std::size_t index = 0; index < 3; ++index) {
        const double angle = phase + static_cast<double>(index) * 2.0 * kPi / 3.0;
        const double sine = std::sin(angle);
        const double cosine = std::cos(angle);
        const double radialX = numeric * cosine;
        const double radialY = numeric * sine * std::cos(kSlopeRad);
        const double radialZ = -sine * std::sin(kSlopeRad);
        const std::array<double, 3> center = {numeric * 3.1 + radialX * 0.268,
                                              numeric * 3.89414 + radialY * 0.268 + upY * kLevelsM[index],
                                              1.49 + radialZ * 0.268 + upZ * kLevelsM[index]};
        options.push_back({center, blue ? kBlueLabels[index].c_str() : kRedLabels[index].c_str()});
    }
    return options;
}

[[nodiscard]] double norm3(double x, double y, double z) { return std::sqrt(x * x + y * y + z * z); }

}  // namespace

AttackReviewResult evaluateAttackTruth(const AttackPlanView& plan, const std::optional<double>& attackRunupS,
                                       const std::optional<double>& attackStartS,
                                       const std::vector<AttackTrackSample>& track,
                                       const std::optional<AttackMotion>& motion, bool fieldAvailable,
                                       const AttackSessionEvidence& session, bool pass30, bool wallPass30) {
    AttackReviewResult result;
    result.sessionState = session.state.value_or("unverified");
    result.sessionReason = session.reason.value_or("");

    std::string note = "invalid_plan";
    std::optional<double> speedRaw;
    std::optional<double> impactS;
    std::optional<std::string> plate;
    std::optional<double> bestDistance;
    std::optional<double> bestTime;
    std::optional<std::string> bestPlate;

    const bool validKind = plan.observeKind == "base" || plan.observeKind == "outpost";
    if (validKind && plan.attack) {
        std::optional<double> startS;
        if (attackRunupS.has_value() && *attackRunupS != 0.0) {
            startS = *attackRunupS;
        } else if (attackStartS.has_value() && *attackStartS != 0.0) {
            startS = *attackStartS;
        }
        if (!startS.has_value()) {
            note = "not_started";
        } else if (!fieldAvailable) {
            note = "invalid_plan";
        } else {
            const std::string side = sideName(plan.team);
            const AttackTrackSample* previous = nullptr;
            for (const auto& sample : track) {
                const double timeS = sample.timeS;
                if (timeS < *startS) {
                    previous = &sample;
                    continue;
                }
                const double px = sample.truthX;
                const double py = sample.truthY;
                const double pz = sample.truthZ;
                bool impactedHere = false;
                for (const auto& option : plateOptions(plan.observeKind, side, motion, timeS)) {
                    const double distance =
                        norm3(px - option.center[0], py - option.center[1], pz - option.center[2]);
                    if (!bestDistance.has_value() || distance < *bestDistance) {
                        bestDistance = distance;
                        bestTime = timeS;
                        bestPlate = std::string(option.label);
                    }
                    if (distance <= kArmorHitRadiusM && !speedRaw.has_value()) {
                        if (previous != nullptr) {
                            speedRaw = norm3(previous->truthVxMps, previous->truthVyMps, previous->truthVzMps);
                        } else {
                            speedRaw = 0.0;
                        }
                        impactS = timeS;
                        plate = std::string(option.label);
                        impactedHere = true;
                        break;
                    }
                }
                previous = &sample;
                if (impactedHere) {
                    break;
                }
            }
            if (!speedRaw.has_value()) {
                note = "no_impact";
            } else {
                note = *speedRaw < kMinImpactSpeedMps ? "too_slow" : "ok";
            }
        }
    }

    result.attackNote = note;
    result.attackOk = note == "ok";
    result.speedRawMps = speedRaw;
    result.attackSpeedMps = speedRaw.has_value() ? std::optional<double>{detail::roundDecimal(*speedRaw, 3)}
                                                 : std::nullopt;
    result.impactS = impactS;
    result.plate = plate;
    result.minRawM = bestDistance;
    result.minTimeS = bestTime;
    result.minPlate = bestPlate;
    result.attackMinM = bestDistance.has_value() ? std::optional<double>{detail::roundDecimal(*bestDistance, 4)}
                                                 : std::nullopt;
    result.success = result.attackOk && result.sessionState == "COMPLETE" && result.sessionReason == "landed_disarmed";
    result.success30 = result.success && pass30;
    result.wallSuccess30 = result.success && wallPass30;
    return result;
}

}  // namespace boomBirds::evaluation
