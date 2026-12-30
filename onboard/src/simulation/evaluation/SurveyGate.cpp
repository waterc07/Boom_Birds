#include "simulation/evaluation/SurveyGate.hpp"

#include <cmath>

namespace boomBirds::evaluation {
namespace {

[[nodiscard]] bool hasValue(const std::optional<double>& value, double& out) {
    if (!value.has_value()) {
        return false;
    }
    out = *value;
    return true;
}

}  // namespace

SurveyGateResult evaluateSurveyGate(const SurveyGateInput& input, const PhaseTimes& phase) {
    SurveyGateResult result;
    result.rangeOk = input.rangeOk;
    result.box50Ok = input.box50Ok;
    result.box50Frames = input.box50Frames;

    bool hold5 = false;
    if (!input.visits.empty()) {
        const WaypointVisit& last = input.visits.back();
        result.holdWallS = last.holdWallS.value_or(0.0);
        hold5 = last.ok && last.windowS.has_value() && *last.windowS >= 5.0 && result.holdWallS >= 5.0;
    }
    result.hold5Ok = hold5;

    bool gapOk = false;
    if (input.gapS.has_value()) {
        const double gap = *input.gapS;
        result.surveyGapS = gap;
        const bool anySurveyEvent = input.gap.beginS.has_value() || input.gap.resetS.has_value() ||
                                    input.gap.firstS.has_value() || input.gap.readyS.has_value() ||
                                    input.gap.relockedS.has_value();
        if (gap == 0.0 && !anySurveyEvent) {
            gapOk = true;
        } else if (gap > 0.0) {
            double beginS = 0.0;
            double resetS = 0.0;
            double firstS = 0.0;
            double readyS = 0.0;
            double fixS = 0.0;
            if (hasValue(input.gap.beginS, beginS) && hasValue(input.gap.resetS, resetS) &&
                hasValue(input.gap.firstS, firstS) && hasValue(input.gap.readyS, readyS) &&
                hasValue(input.gap.relockedS, fixS)) {
                result.surveyReadyS = readyS - beginS;
                result.surveyRecoveryS = fixS - beginS;
                double delay = 0.0;
                double oldEpoch = 0.0;
                double resetEpoch = 0.0;
                double exposed = 0.0;
                double newEpoch = 0.0;
                double streak = 0.0;
                double lastCoupled = 0.0;
                double anchor = 0.0;
                if (hasValue(input.gap.delayS, delay) && hasValue(input.gap.oldEpoch, oldEpoch) &&
                    hasValue(input.gap.resetEpoch, resetEpoch) && hasValue(input.gap.resetExposedS, exposed) &&
                    hasValue(input.gap.newEpoch, newEpoch) && hasValue(input.gap.streak, streak) &&
                    hasValue(input.gap.lastCoupledS, lastCoupled) && hasValue(input.gap.anchorS, anchor) &&
                    phase.wpReturnS.has_value() && phase.alignS.has_value()) {
                    gapOk = delay == gap && oldEpoch + 1.0 == resetEpoch && resetEpoch == newEpoch && streak >= 3.0 &&
                            *phase.wpReturnS == beginS && beginS + gap - 1.0e-8 <= exposed && exposed <= resetS &&
                            resetS < firstS && firstS <= readyS && readyS <= fixS && fixS < *phase.alignS &&
                            resetS < lastCoupled && lastCoupled <= readyS && readyS - lastCoupled <= 0.25 &&
                            beginS < anchor && anchor <= fixS && fixS - anchor < 0.35;
                }
            }
        }
    }
    result.surveyGapOk = gapOk;
    result.passed = result.rangeOk && result.hold5Ok && result.surveyGapOk && result.box50Ok;
    result.success = result.passed && input.success;
    result.success30 = result.passed && input.success30;
    result.wallSuccess30 = result.passed && input.wallSuccess30;
    result.observationWall30 = result.passed && input.observationWall30;
    return result;
}

}  // namespace boomBirds::evaluation
