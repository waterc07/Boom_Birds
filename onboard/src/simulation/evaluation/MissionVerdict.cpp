#include "simulation/evaluation/MissionVerdict.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace boomBirds::evaluation {
namespace {

[[nodiscard]] bool truthy(const std::optional<bool>& value) { return value.value_or(false); }

[[nodiscard]] bool truthyCount(const std::optional<int>& value) {
    return value.has_value() && *value != 0;
}

[[nodiscard]] bool truthyPositive(const std::optional<double>& value) {
    return value.has_value() && *value != 0.0;
}

[[nodiscard]] bool within30(const std::optional<double>& durationS) {
    return durationS.has_value() && *durationS > 0.0 && *durationS <= 30.0;
}

[[nodiscard]] bool hasVioOff(const PhaseTimes& phase) { return phase.hasVioOff || phase.vioOffS.has_value(); }

[[nodiscard]] bool hasWpDock(const PhaseTimes& phase) { return phase.hasWpDock || phase.wpDockS.has_value(); }

}  // namespace

MissionVerdictResult classifyMission(const MissionPlanSummary& plan, const MissionVerdictEvidence& evidence,
                                     const PhaseTimes& phase, bool waypointAuditOk,
                                     const std::vector<WaypointVisit>& visits) {
    if (plan.points.empty()) {
        throw std::invalid_argument("mission plan requires at least one waypoint");
    }
    MissionVerdictResult result;
    result.restoredS = evidence.restoredS;
    result.mode = evidence.mode;
    result.vioOk = evidence.vioOk;
    result.relocked = evidence.relocked;

    const bool early = phase.rtlStartS.has_value();
    const bool landed = !evidence.gradeError && evidence.cadOk && evidence.px4Ok && evidence.tagOk && evidence.landOk;
    const bool injected = hasVioOff(phase);
    bool faultOk = false;
    if (injected) {
        faultOk = plan.faultSegment != 0 && truthy(evidence.relocked) && truthy(evidence.vioOk);
    } else {
        faultOk = plan.faultSegment == 0 && truthyCount(evidence.okN);
        if (early || plan.faultSegment == 0) {
            result.restoredS = std::nullopt;
            result.mode = std::string("none");
            result.vioOk = truthyCount(evidence.okN);
            result.relocked = std::nullopt;
        }
    }

    std::optional<bool> rtlSuccess;
    if (early) {
        const bool rtlOk = landed && truthy(evidence.autoDisarm) && phase.rtlRequestedS.has_value() &&
                           phase.wpReturnS.has_value() && evidence.touchS.has_value() &&
                           *phase.rtlRequestedS <= *phase.rtlStartS && *phase.rtlStartS <= *phase.wpReturnS &&
                           *phase.wpReturnS <= *evidence.touchS;
        rtlSuccess = rtlOk;
    }
    result.rtlRequested = phase.rtlRequestedS.has_value() ? 1 : 0;
    result.rtlRequestedS = phase.rtlRequestedS;
    result.rtlStarted = early;
    result.rtlStartS = early ? phase.rtlStartS : std::nullopt;
    result.rtlSuccess = rtlSuccess;
    result.wpCount = plan.points.size();
    result.wpReached = visits.size();
    result.wpOk = waypointAuditOk && !early;

    std::optional<double> maxXy;
    std::optional<double> maxZ;
    std::optional<double> maxYaw;
    for (const auto& visit : visits) {
        if (!visit.xyM.has_value() || !visit.zM.has_value()) {
            throw std::invalid_argument("visit is missing xy_m/z_m");
        }
        maxXy = maxXy.has_value() ? std::max(*maxXy, *visit.xyM) : *visit.xyM;
        maxZ = maxZ.has_value() ? std::max(*maxZ, *visit.zM) : *visit.zM;
        if (visit.maxYawDeg.has_value()) {
            maxYaw = maxYaw.has_value() ? std::max(*maxYaw, *visit.maxYawDeg) : *visit.maxYawDeg;
        }
    }
    result.wpMaxXyM = maxXy;
    result.wpMaxZM = maxZ;
    result.wpMaxYawDeg = maxYaw;

    double maxSpeed = plan.points.front().speedMps;
    for (const auto& point : plan.points) {
        maxSpeed = std::max(maxSpeed, point.speedMps);
    }
    result.speedCmdMps = maxSpeed;
    result.gapS = plan.faultSegment != 0 ? plan.gapS : 0.0;
    result.route = "waypoints";
    result.triggerM = std::nullopt;

    bool success = result.wpOk && faultOk && landed && truthyPositive(evidence.returnTimePct) &&
                   (!plan.obstacle || truthy(evidence.obstacleOk));

    const bool overlap = plan.hasCrossing && !plan.manual && plan.faultSegment == 1;
    if (plan.moving) {
        if (overlap) {
            success = success && truthy(evidence.faultInEgo);
        }
        // 手动箱体可布置在路线外，不将未触发规划当作任务失败；仍要求实际绕障/连续证据。
        const bool challenged = truthyCount(evidence.egoPlans) && truthyCount(evidence.egoFirstPlans);
        success = success && truthy(evidence.movingOk) && (truthy(evidence.crossingManual) || challenged) &&
                  truthy(evidence.autoDisarm) &&
                  (plan.faultSegment == 0 || (truthy(evidence.vioCut) && injected)) &&
                  (phase.wpReturnS.has_value() || (plan.manual && hasWpDock(phase)));
    }
    result.success = success;

    bool within = truthy(evidence.pass30);
    bool wallWithin = truthy(evidence.wallPass30);
    if (plan.moving) {
        within = within30(evidence.armToDisarmS);
        wallWithin = within30(evidence.wallArmToDisarmS);
    }
    result.success30 = success && within;
    result.wallSuccess30 = success && wallWithin;

    if (plan.moving) {
        bool strict = *result.success30 && *result.wallSuccess30 &&
                      truthy(overlap ? evidence.egoUnforcedOk : evidence.egoContinuous) &&
                      truthy(evidence.egoInflight);
        std::optional<bool> strict30 = strict;
        if (plan.hasCrossing) {
            strict = strict && truthy(evidence.crossingSync) && truthy(evidence.egoFirstInflight);
            strict30 = strict;
            if (plan.manual || truthy(evidence.crossingManual)) {
                strict30 = std::nullopt;
            } else if (truthy(evidence.crossingPreset) && evidence.crossingVersion.value_or(0) == 2) {
                strict30 = strict && truthyCount(evidence.crossingPassCount);
            }
        }
        result.strict30 = strict30;
    }
    return result;
}

}  // namespace boomBirds::evaluation
