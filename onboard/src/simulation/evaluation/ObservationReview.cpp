#include "simulation/evaluation/ObservationReview.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace boomBirds::evaluation {
namespace {

[[nodiscard]] bool finite(double value) { return std::isfinite(value); }

[[nodiscard]] bool within30(const std::optional<double>& durationS) {
    return durationS.has_value() && *durationS > 0.0 && *durationS <= 30.0;
}

[[nodiscard]] bool truthy(const std::optional<bool>& value) { return value.value_or(false); }

[[nodiscard]] bool nearlyEqual(double lhs, double rhs) { return lhs == rhs; }

[[nodiscard]] bool waypointEquals(const ObservationWaypoint& actual, double xM, double yM, double heightM,
                                  double speedMps, double holdS, std::optional<double> yawDeg) {
    return nearlyEqual(actual.xM, xM) && nearlyEqual(actual.yM, yM) && nearlyEqual(actual.heightAboveHomeM, heightM) &&
           nearlyEqual(actual.speedMps, speedMps) && nearlyEqual(actual.holdS, holdS) &&
           actual.yawDeg.has_value() == yawDeg.has_value() &&
           (!yawDeg.has_value() || nearlyEqual(*actual.yawDeg, *yawDeg));
}

struct Template {
    const char* name;
    double viaX;
    double viaY;
    double viaH;
    double viaSpeed;
    double stopX;
    double stopY;
    double stopH;
    double stopSpeed;
    double stopYaw;
};

[[nodiscard]] Template fixedTemplate(const std::string& kind, const std::string& team) {
    const bool red = team == "red";
    if (kind == "base") {
        return red ? Template{"蓝方基地 · 非接触观测", 0.70, -2.65, 0.32, 1.6, 10.56, 0.15, -0.45, 2.3, -10.0}
                   : Template{"红方基地 · 非接触观测", -0.70, 2.65, 0.32, 1.6, -10.56, -0.15, -0.45, 2.3, 170.0};
    }
    return red ? Template{"蓝方前哨站 · 非接触观测", 0.70, -2.65, 0.32, 1.6, 2.46, 3.10, -0.26, 1.6, 53.0}
               : Template{"红方前哨站 · 非接触观测", -0.70, 2.65, 0.32, 1.6, -2.46, -3.10, -0.26, 1.6, -127.0};
}

}  // namespace

bool isNormalizedObservationPlan(const ObservationPlanView& plan) {
    if (plan.hasUnknownFields || plan.hasAttack || plan.hasEditable) {
        return false;
    }
    if (plan.team != "blue" && plan.team != "red") {
        return false;
    }
    if (plan.observeKind != "base" && plan.observeKind != "outpost") {
        return false;
    }
    if (plan.hasRadarBoard && !plan.radarBoard) {
        // 旧 _normalize 会把显式 false 规范成 true，原计划因此不等于规范化结果。
        return false;
    }
    const std::string expectedSide = plan.team == "blue" ? "red" : "blue";
    if (!plan.observeSide.has_value() || *plan.observeSide != expectedSide) {
        return false;
    }
    if (plan.faultSegment != 0 || !nearlyEqual(plan.gapS, 2.2)) {
        return false;
    }
    const Template expected = fixedTemplate(plan.observeKind, plan.team);
    if (plan.name != expected.name || plan.points.size() != 2) {
        return false;
    }
    return waypointEquals(plan.points[0], expected.viaX, expected.viaY, expected.viaH, expected.viaSpeed, 0.0,
                          std::nullopt) &&
           waypointEquals(plan.points[1], expected.stopX, expected.stopY, expected.stopH, expected.stopSpeed, 5.1,
                          expected.stopYaw);
}

ObservationReviewResult evaluateObservation(const ObservationPlanView& plan, const std::optional<double>& returnedS,
                                           const std::optional<double>& touchS, const ObservationRowInput& row,
                                           const std::vector<WaypointVisit>& visits,
                                           const std::vector<ObservationExposureSample>& samples, bool live,
                                           bool evidenceReadable) {
    ObservationReviewResult result;
    if (live) {
        result.observationMode = std::string("live");
    }
    const bool validPlan = isNormalizedObservationPlan(plan);
    const bool hasStop = validPlan && !visits.empty() && !plan.points.empty() &&
                         visits.back().index == static_cast<int>(plan.points.size());
    const std::optional<WaypointVisit>& stop = hasStop ? std::optional<WaypointVisit>{visits.back()} : std::nullopt;
    const bool ordered = returnedS.has_value() && touchS.has_value() && *returnedS > 0.0 &&
                         *returnedS <= *touchS && (!stop.has_value() || stop->timeS <= *returnedS);
    std::vector<ObservationPhoto> photos;
    std::string note = validPlan ? "incomplete_stop" : "invalid_plan";

    if (stop.has_value() && stop->ok && ordered) {
        if (!evidenceReadable) {
            note = "camera_log";
        } else {
            const double endS = stop->timeS;
            const double beginS = endS - plan.points.back().holdS;
            int lastFrame = 0;
            double lastStamp = -std::numeric_limits<double>::infinity();
            for (const auto& sample : samples) {
                if (!finite(sample.stampS)) {
                    continue;
                }
                if (sample.frame % 5 != 0 || sample.stampS < beginS || sample.stampS > endS ||
                    sample.frame <= lastFrame || sample.stampS <= lastStamp) {
                    continue;
                }
                lastFrame = sample.frame;
                lastStamp = sample.stampS;
                ObservationPhoto photo;
                photo.frame = sample.frame;
                photo.stampS = sample.stampS;
                if (sample.classification.has_value()) {
                    const auto& classification = *sample.classification;
                    if (!finite(classification.similarity)) {
                        throw std::invalid_argument("observation classification similarity must be finite");
                    }
                    photo.scene = classification.scene;
                    photo.similarity = classification.similarity;
                    photo.delayMs = classification.delayMs;
                }
                photos.push_back(photo);
            }
            note = photos.size() < 3 ? "insufficient_frames" : "unconfirmed";
        }
    }

    std::vector<ObservationPhoto> matched;
    for (const auto& photo : photos) {
        if (photo.scene == plan.observeKind) {
            matched.push_back(photo);
        }
    }
    const bool enoughFrames = matched.size() >= 3;
    const bool enoughShare = !photos.empty() && 5 * matched.size() >= 3 * photos.size();
    const bool longEnough = !matched.empty() && (matched.back().stampS - matched.front().stampS) >= 0.30;
    const bool confirmed = enoughFrames && enoughShare && longEnough;
    if (confirmed) {
        note = "confirmed";
    }

    if (live) {
        int ready = 0;
        for (const auto& photo : photos) {
            if (photo.delayMs.has_value()) {
                ++ready;
            }
        }
        result.observationReady = ready;
    }

    const auto& bestPool = matched.empty() ? photos : matched;
    if (!bestPool.empty()) {
        const ObservationPhoto* best = &bestPool.front();
        for (const auto& photo : bestPool) {
            if (photo.similarity > best->similarity) {
                best = &photo;
            }
        }
        result.observationFrame = best->frame;
        result.observationStamp = best->stampS;
    }

    result.observationSide = plan.observeSide;
    result.observationScene = plan.observeKind;
    result.observationOk = confirmed;
    result.observationNote = note;
    result.observationTotal = static_cast<int>(photos.size());
    result.observationFrames = static_cast<int>(matched.size());
    result.observationReturnOk =
        ordered && !row.gradeError && row.cadOk && row.px4Ok && row.tagOk && row.landOk && truthy(row.autoDisarm);
    result.flightSuccess = row.success;
    result.success = row.success && result.observationReturnOk && confirmed;
    result.success30 = result.success && within30(row.armToDisarmS);
    result.wallSuccess30 = result.success && within30(row.wallArmToDisarmS);
    result.observationWall30 = result.wallSuccess30 && result.success30 && row.clockOk;
    result.photos = std::move(photos);
    return result;
}

}  // namespace boomBirds::evaluation
