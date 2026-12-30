#include "simulation/evaluation/VisitAudit.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEstimateHoldRadiusM = 0.10;
constexpr double kEstimateHoldHeightM = 0.06;
constexpr double kVelocityLimitMps = 0.16;
constexpr double kVerticalVelocityLimitMps = 0.12;
constexpr double kTruthHoldRadiusM = 0.20;
constexpr double kTruthHoldHeightM = 0.12;
constexpr double kYawToleranceDeg = 8.0;
constexpr double kEventTimeToleranceS = 0.05;
constexpr double kMaxTelemetryGapS = 0.150001;
constexpr double kCourseSpeedThresholdMps = 0.35;
constexpr double kTurnRateThresholdDegps = 30.0;
constexpr double kTurnHalfWindowS = 0.10;
constexpr double kBodyEnvelopeM = 0.11;

[[nodiscard]] bool finite(double value) { return std::isfinite(value); }

[[nodiscard]] bool truthy(const std::optional<double>& value) {
    return value.has_value() && *value != 0.0;
}

/// 旧事件 detail 经 int()/str() 往返：仅接受无前导零的规范正整数字符串，避免把 "01"/True/1.1 误当航点序号。
[[nodiscard]] std::optional<int> parseCanonicalWaypointIndex(const std::string& text) {
    if (text.empty()) {
        return std::nullopt;
    }
    long long parsed = 0;
    for (const char ch : text) {
        if (ch < '0' || ch > '9') {
            return std::nullopt;
        }
        parsed = parsed * 10 + (ch - '0');
        if (parsed > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
    }
    const int value = static_cast<int>(parsed);
    if (std::to_string(value) != text) {
        return std::nullopt;
    }
    return value;
}

[[nodiscard]] std::size_t nearestIndex(const std::vector<double>& times, double stampS) {
    // numpy.argmin 遇并列取第一个：严格小于才替换。
    std::size_t best = 0;
    double bestDistance = std::abs(times[0] - stampS);
    for (std::size_t index = 1; index < times.size(); ++index) {
        const double distance = std::abs(times[index] - stampS);
        if (distance < bestDistance) {
            best = index;
            bestDistance = distance;
        }
    }
    return best;
}

[[nodiscard]] double columnValue(const VisitTrackSample& sample, int column) {
    switch (column) {
        case 0:
            return sample.truthX;
        case 1:
            return sample.truthY;
        case 2:
            return sample.truthZ;
        case 3:
            return sample.estimateX;
        case 4:
            return sample.estimateY;
        case 5:
            return sample.estimateZ;
        case 6:
            return sample.velocityX;
        case 7:
            return sample.velocityY;
        case 8:
            return sample.velocityZ;
        default:
            return std::numeric_limits<double>::quiet_NaN();
    }
}

[[nodiscard]] bool windowColumnFinite(const std::vector<VisitTrackSample>& track, std::size_t first, std::size_t last,
                                      std::optional<double> VisitTrackSample::*member) {
    for (std::size_t index = first; index <= last; ++index) {
        const auto& value = track[index].*member;
        if (!value.has_value() || !finite(*value)) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] double yawErrorDeg(double valueDeg, double targetDeg) {
    // 旧公式 abs((value - target + 180) % 360 - 180)，保持 ±180° 边界与旧实现一致。
    return std::abs(detail::positiveModulo(valueDeg - targetDeg + 180.0, 360.0) - 180.0);
}

[[nodiscard]] double linearInterpolate(const std::vector<double>& times, const std::vector<double>& values,
                                       double stampS) {
    if (stampS <= times.front()) {
        return values.front();
    }
    if (stampS >= times.back()) {
        return values.back();
    }
    const auto upperIt = std::upper_bound(times.begin(), times.end(), stampS);
    const std::size_t upper = static_cast<std::size_t>(upperIt - times.begin());
    const std::size_t lower = upper - 1;
    const double span = times[upper] - times[lower];
    if (!(span > 0.0)) {
        return values[upper];
    }
    const double alpha = (stampS - times[lower]) / span;
    return values[lower] * (1.0 - alpha) + values[upper] * alpha;
}

[[nodiscard]] std::vector<double> weightsForInterval(const std::vector<double>& times, double startS, double endS) {
    std::vector<double> weights(times.size(), 0.0);
    for (std::size_t index = 0; index < times.size(); ++index) {
        const double next = (index + 1 < times.size()) ? times[index + 1] : times.back();
        weights[index] = std::max(0.0, std::min(next, endS) - std::max(times[index], startS));
    }
    return weights;
}

[[nodiscard]] bool allFinite(const WindowTrackSample& sample) {
    return finite(sample.timeS) && finite(sample.estimateX) && finite(sample.estimateY) && finite(sample.estimateZ) &&
           finite(sample.truthX) && finite(sample.truthY) && finite(sample.truthZ) && finite(sample.lastFlowS) &&
           finite(sample.lastAltS) && finite(sample.lastCoupledS) && finite(sample.yawRad) &&
           finite(sample.truthYawRad) && finite(sample.wallS) && finite(sample.queueS);
}

[[nodiscard]] bool allFinite(const CourseTrackSample& sample) {
    return finite(sample.timeS) && finite(sample.truthX) && finite(sample.truthY) && finite(sample.truthZ) &&
           finite(sample.truthVxMps) && finite(sample.truthVyMps) && finite(sample.truthYawRad);
}

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

/// np.interp 在 [t0, tn] 外按 left/right=nan 返回 NaN，供转向率窗口使用。
[[nodiscard]] Vec2 interpolateVelocity(const std::vector<CourseTrackSample>& track, double stampS) {
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    if (stampS < track.front().timeS || stampS > track.back().timeS) {
        return {kNan, kNan};
    }
    std::vector<double> times;
    std::vector<double> vx;
    std::vector<double> vy;
    times.reserve(track.size());
    vx.reserve(track.size());
    vy.reserve(track.size());
    for (const auto& sample : track) {
        times.push_back(sample.timeS);
        vx.push_back(sample.truthVxMps);
        vy.push_back(sample.truthVyMps);
    }
    return {linearInterpolate(times, vx, stampS), linearInterpolate(times, vy, stampS)};
}

}  // namespace

VisitAuditResult auditPoints(const std::vector<WaypointSpec>& points, const std::vector<EvaluationEvent>& events,
                             const std::vector<VisitTrackSample>& track, double homeZEnuM) {
    VisitAuditResult result;
    if (points.empty() || track.empty() || !finite(homeZEnuM)) {
        return result;
    }
    std::vector<double> times;
    times.reserve(track.size());
    for (const auto& sample : track) {
        if (!finite(sample.timeS)) {
            return result;
        }
        times.push_back(sample.timeS);
    }
    for (std::size_t index = 1; index < times.size(); ++index) {
        if (!(times[index] > times[index - 1])) {
            return result;
        }
    }

    double previousEventS = -std::numeric_limits<double>::infinity();
    for (const auto& event : events) {
        if (event.name != "wp_reached") {
            continue;
        }
        const double eventS = event.timeS;
        const auto parsedIndex = parseCanonicalWaypointIndex(event.detail);
        if (!finite(eventS) || !(eventS > previousEventS) || !parsedIndex.has_value() || *parsedIndex < 1 ||
            *parsedIndex > static_cast<int>(points.size())) {
            return result;
        }
        const int waypointNumber = *parsedIndex;
        const WaypointSpec& point = points[static_cast<std::size_t>(waypointNumber - 1)];
        if (!finite(point.xM) || !finite(point.yM) || !finite(point.heightAboveHomeM) || !finite(point.holdS) ||
            point.holdS < 0.0) {
            return result;
        }
        const std::size_t last = nearestIndex(times, eventS);
        // np.searchsorted(times, times[last]-hold+1e-9, side='right')-1。
        const double threshold = times[last] - point.holdS + 1.0e-9;
        const std::size_t firstRaw = static_cast<std::size_t>(
            std::upper_bound(times.begin(), times.end(), threshold) - times.begin());
        const bool hasFullHold = firstRaw > 0;
        const std::size_t first = hasFullHold ? firstRaw - 1 : 0;
        const std::size_t start = first;

        for (std::size_t index = start; index <= last; ++index) {
            for (int column = 0; column < 9; ++column) {
                if (!finite(columnValue(track[index], column))) {
                    return result;
                }
            }
        }

        std::vector<double> xy;
        std::vector<double> dz;
        std::vector<double> estimateXy;
        std::vector<double> vxy;
        std::vector<double> truthYawDeg;
        std::vector<double> estimateYawDeg;
        std::vector<double> yawErrors;
        std::vector<double> estimateYawErrors;
        std::vector<double> wall;
        bool goodAll = true;
        bool trackWall = track[start].wallS.has_value();
        double wallLast = 0.0;
        if (trackWall && !windowColumnFinite(track, start, last, &VisitTrackSample::wallS)) {
            return result;
        }
        bool yawSpecified = point.yawDeg.has_value();
        double targetYaw = 0.0;
        if (yawSpecified) {
            targetYaw = *point.yawDeg;
            if (!finite(targetYaw)) {
                return result;
            }
            if (!windowColumnFinite(track, start, last, &VisitTrackSample::truthYawRad) ||
                !windowColumnFinite(track, start, last, &VisitTrackSample::estimateYawRad)) {
                return result;
            }
        }

        for (std::size_t index = start; index <= last; ++index) {
            const auto& sample = track[index];
            const double tx = sample.truthX;
            const double ty = sample.truthY;
            const double tz = sample.truthZ;
            const double truthXy = std::hypot(tx - point.xM, ty - point.yM);
            const double truthDz = std::abs(tz - homeZEnuM - point.heightAboveHomeM);
            const double estXy = std::hypot(sample.estimateX - point.xM, sample.estimateY - point.yM);
            const double speedXy = std::hypot(sample.velocityX, sample.velocityY);
            bool good = estXy <= kEstimateHoldRadiusM &&
                        std::abs(sample.estimateZ - homeZEnuM - point.heightAboveHomeM) <= kEstimateHoldHeightM &&
                        speedXy <= kVelocityLimitMps && std::abs(sample.velocityZ) <= kVerticalVelocityLimitMps &&
                        truthXy <= kTruthHoldRadiusM && truthDz <= kTruthHoldHeightM;
            if (yawSpecified) {
                const double truthYaw = sample.truthYawRad.value() * 180.0 / kPi;
                const double estimateYaw = sample.estimateYawRad.value() * 180.0 / kPi;
                const double error = yawErrorDeg(truthYaw, targetYaw);
                const double estimateError = yawErrorDeg(estimateYaw, targetYaw);
                good = good && error <= kYawToleranceDeg + 1.0e-9 && estimateError <= kYawToleranceDeg + 1.0e-9;
                yawErrors.push_back(error);
                estimateYawErrors.push_back(estimateError);
                truthYawDeg.push_back(truthYaw);
                estimateYawDeg.push_back(estimateYaw);
            }
            goodAll = goodAll && good;
            xy.push_back(truthXy);
            dz.push_back(truthDz);
            estimateXy.push_back(estXy);
            vxy.push_back(speedXy);
            if (trackWall) {
                wall.push_back(track[index].wallS.value());
            }
        }

        bool telemetryContinuous = true;
        for (std::size_t index = start + 1; index <= last; ++index) {
            if (!(times[index] - times[index - 1] <= kMaxTelemetryGapS)) {
                telemetryContinuous = false;
                break;
            }
        }
        bool held = hasFullHold && times[start] > previousEventS &&
                    std::abs(times[last] - eventS) < kEventTimeToleranceS && telemetryContinuous && goodAll;

        WaypointVisit visit;
        visit.index = waypointNumber;
        visit.timeS = eventS;
        visit.xM = track[last].truthX;
        visit.yM = track[last].truthY;
        visit.xyM = xy.back();
        visit.zM = dz.back();
        visit.estimateXyM = estimateXy.back();
        visit.vxyMps = vxy.back();
        visit.windowS = times[last] - times[start];
        visit.ok = held;
        if (trackWall) {
            bool increasing = true;
            for (std::size_t index = 1; index < wall.size(); ++index) {
                if (!(wall[index] > wall[index - 1])) {
                    increasing = false;
                    break;
                }
            }
            wallLast = wall.back();
            visit.holdWallS = increasing ? (wallLast - wall.front()) : 0.0;
        }
        if (yawSpecified) {
            visit.targetYawDeg = targetYaw;
            visit.yawDeg = truthYawDeg.back();
            visit.estimateYawDeg = estimateYawDeg.back();
            visit.yawErrorDeg = yawErrors.back();
            visit.estimateYawErrorDeg = estimateYawErrors.back();
            visit.maxYawDeg = *std::max_element(yawErrors.begin(), yawErrors.end());
            visit.maxEstimateYawDeg = *std::max_element(estimateYawErrors.begin(), estimateYawErrors.end());
        }
        result.visits.push_back(visit);
        previousEventS = eventS;
    }

    if (result.visits.size() != points.size()) {
        return result;
    }
    for (std::size_t index = 0; index < result.visits.size(); ++index) {
        if (result.visits[index].index != static_cast<int>(index + 1) || !result.visits[index].ok) {
            return result;
        }
    }
    result.ok = true;
    return result;
}

ReturnWindow returnWindow(const PhaseTimes& phase) {
    if (phase.hasWpDock || phase.wpDockS.has_value()) {
        std::optional<double> start = phase.outS;
        if (start.has_value() && phase.vioMapS.has_value()) {
            start = std::max(*start, *phase.vioMapS);
        }
        return {start, phase.wpReachedS};
    }
    return {phase.wpReturnS, phase.alignS};
}

WindowStatsResult windowStats(const std::vector<WindowTrackSample>& track, const PhaseTimes& phase,
                              const WindowRecoveryEvidence& evidence, const std::vector<double>& frames) {
    if (track.empty()) {
        throw std::invalid_argument("bad control time");
    }
    for (const auto& sample : track) {
        if (!allFinite(sample)) {
            throw std::invalid_argument("bad control time");
        }
    }
    for (std::size_t index = 1; index < track.size(); ++index) {
        if (!(track[index].timeS > track[index - 1].timeS)) {
            throw std::invalid_argument("bad control time");
        }
    }

    const std::size_t count = track.size();
    std::vector<double> times(count);
    std::vector<double> error(count);
    std::vector<bool> gate(count);
    for (std::size_t index = 0; index < count; ++index) {
        times[index] = track[index].timeS;
        error[index] = std::hypot(track[index].estimateX - track[index].truthX,
                                  track[index].estimateY - track[index].truthY);
        gate[index] = track[index].vioOk;
    }

    WindowStatsResult result;
    const ReturnWindow window = returnWindow(phase);
    if (window.startS.has_value() && window.endS.has_value() && times.front() <= *window.startS &&
        *window.startS < *window.endS && *window.endS <= times.back()) {
        const double startS = *window.startS;
        const double endS = *window.endS;
        std::vector<bool> mask(count, false);
        bool anyMasked = false;
        for (std::size_t index = 0; index < count; ++index) {
            mask[index] = times[index] >= startS && times[index] < endS;
            anyMasked = anyMasked || mask[index];
        }
        const std::vector<double> weights = weightsForInterval(times, startS, endS);
        double totalS = 0.0;
        double okS = 0.0;
        double maxBadS = 0.0;
        double currentBadS = 0.0;
        int returnN = 0;
        int okN = 0;
        std::vector<double> maskedError;
        for (std::size_t index = 0; index < count; ++index) {
            totalS += weights[index];
            if (gate[index]) {
                okS += weights[index];
                currentBadS = 0.0;
            } else {
                currentBadS += weights[index];
                maxBadS = std::max(maxBadS, currentBadS);
            }
            if (mask[index]) {
                ++returnN;
                if (gate[index]) {
                    ++okN;
                }
                maskedError.push_back(error[index]);
            }
        }
        if (anyMasked && totalS > 0.0) {
            result.returnS = totalS;
            result.okS = okS;
            result.returnN = static_cast<std::size_t>(returnN);
            result.okN = static_cast<std::size_t>(okN);
            result.returnStrictPct = 100.0 * static_cast<double>(okN) / static_cast<double>(returnN);
            result.returnTimePct = 100.0 * okS / totalS;
            result.returnBadS = totalS - okS;
            result.returnMaxBadS = maxBadS;
            result.returnXyP95M = detail::percentileLinear(maskedError, 0.95);
            std::size_t vioFrames = 0;
            for (const double stamp : frames) {
                if (startS <= stamp && stamp < endS) {
                    ++vioFrames;
                }
            }
            result.returnVioHz = static_cast<double>(vioFrames) / totalS;
        }
    }

    result.restoredS = phase.vioMapS;
    if (!phase.vioOffS.has_value()) {
        return result;
    }
    result.relocked = false;
    result.vioOk = false;

    const double faultS = *phase.vioOffS;
    const std::optional<double> restoredS = phase.vioMapS;
    const double stopS = restoredS.has_value() ? *restoredS
                                               : (evidence.touchS.has_value() ? *evidence.touchS : times.back());

    std::vector<bool> bridge(count, false);
    bool anyBridge = false;
    for (std::size_t index = 0; index < count; ++index) {
        bridge[index] = times[index] >= faultS && times[index] < stopS;
        anyBridge = anyBridge || bridge[index];
    }
    if (anyBridge && faultS < times.back()) {
        const std::vector<double> weights = weightsForInterval(times, faultS, stopS);
        std::vector<double> bridgeError;
        std::vector<double> flow;
        std::vector<double> alt;
        double flowBridgeSum = 0.0;
        double altBridgeSum = 0.0;
        double bridgeWeightSum = 0.0;
        double flowWeighted = 0.0;
        double altWeighted = 0.0;
        for (std::size_t index = 0; index < count; ++index) {
            const bool flowOk = track[index].lastFlowS < 0.001;
            const bool altOk = track[index].lastAltS < 0.001;
            if (bridge[index]) {
                bridgeError.push_back(error[index]);
                flow.push_back(flowOk ? 1.0 : 0.0);
                alt.push_back(altOk ? 1.0 : 0.0);
                flowBridgeSum += flowOk ? 1.0 : 0.0;
                altBridgeSum += altOk ? 1.0 : 0.0;
            }
            bridgeWeightSum += weights[index];
            flowWeighted += weights[index] * (flowOk ? 1.0 : 0.0);
            altWeighted += weights[index] * (altOk ? 1.0 : 0.0);
        }
        if (!(bridgeWeightSum > 0.0)) {
            throw std::invalid_argument("recovery window has zero measure");
        }
        result.bridgeP95M = detail::percentileLinear(bridgeError, 0.95);
        result.bridgeMaxM = *std::max_element(bridgeError.begin(), bridgeError.end());
        result.flowPct = 100.0 * flowBridgeSum / static_cast<double>(flow.size());
        result.rangePct = 100.0 * altBridgeSum / static_cast<double>(alt.size());
        result.flowTimePct = 100.0 * flowWeighted / bridgeWeightSum;
        result.rangeTimePct = 100.0 * altWeighted / bridgeWeightSum;
    }

    if (!restoredS.has_value() || !(times.front() <= faultS && faultS < *restoredS && *restoredS <= times.back())) {
        return result;
    }
    const double recoveredAtS = *restoredS;

    std::vector<double> wall(count);
    bool wallIncreasing = true;
    for (std::size_t index = 0; index < count; ++index) {
        wall[index] = track[index].wallS - track[index].queueS;
        if (index > 0 && !(wall[index] > wall[index - 1])) {
            wallIncreasing = false;
        }
    }
    if (wallIncreasing) {
        result.wallRecoveryS = linearInterpolate(times, wall, recoveredAtS) -
                               linearInterpolate(times, wall, faultS);
    }

    const std::size_t restoredIndex = nearestIndex(times, recoveredAtS);
    const WindowTrackSample& restoredSample = track[restoredIndex];
    const double yawError = std::abs(std::remainder(restoredSample.yawRad - restoredSample.truthYawRad, 2.0 * kPi)) *
                            180.0 / kPi;
    const std::size_t faultIndex = nearestIndex(times, faultS);
    const WindowTrackSample& faultSample = track[faultIndex];
    const std::int64_t updates = restoredSample.coupledCount - faultSample.coupledCount;
    const bool stopped = truthy(evidence.stoppedS);
    const bool secondView = truthy(phase.secondViewS);
    const bool mapReady = truthy(phase.mapReadyS);
    const bool locked = evidence.faultVio.value_or(false) && evidence.faultSpeedMps.value_or(0.0) > 0.45 && stopped &&
                        secondView && mapReady && evidence.searchHits.value_or(0) >= 2 && error[restoredIndex] <= 0.10 &&
                        yawError <= 3.0 && restoredSample.locked;
    const bool vio = evidence.vioCut.value_or(false) && gate[restoredIndex] && updates >= 3 &&
                     !(evidence.vioGateErrors.has_value() && *evidence.vioGateErrors != 0);

    result.recoveryS = recoveredAtS - faultS;
    result.recoveryXyM = error[restoredIndex];
    result.recoveryZM = std::abs(restoredSample.estimateZ - restoredSample.truthZ);
    result.recoveryYawDeg = yawError;
    result.updatesAtReturn = updates;
    result.flowAgeS = restoredSample.lastFlowS;
    result.coupledAgeS = restoredSample.lastCoupledS;
    result.relocked = locked;
    result.vioOk = vio;
    return result;
}

CourseClearanceResult courseAndClearance(const std::vector<CourseTrackSample>& track,
                                         const std::vector<EvaluationEvent>& events,
                                         const std::optional<ObstacleBox>& obstacle) {
    for (const auto& sample : track) {
        if (!allFinite(sample)) {
            throw std::invalid_argument("course track contains non-finite value");
        }
    }
    CourseClearanceResult result;
    std::vector<double> deltaFull(track.size(), 0.0);
    std::vector<bool> moving(track.size(), false);
    std::vector<double> deltaMoving;
    for (std::size_t index = 0; index < track.size(); ++index) {
        const auto& sample = track[index];
        moving[index] = std::hypot(sample.truthVxMps, sample.truthVyMps) >= kCourseSpeedThresholdMps;
        const double velocityAngle = std::atan2(sample.truthVyMps, sample.truthVxMps);
        const double angle = sample.truthYawRad - velocityAngle;
        const double delta = std::abs(detail::wrapDegrees180(angle * 180.0 / kPi));
        deltaFull[index] = delta;
        if (moving[index]) {
            deltaMoving.push_back(delta);
        }
    }
    if (!deltaMoving.empty()) {
        result.courseP95Deg = detail::percentileLinear(deltaMoving, 0.95);
        result.courseMaxDeg = *std::max_element(deltaMoving.begin(), deltaMoving.end());
        result.courseBackwardN = static_cast<std::size_t>(
            std::count_if(deltaMoving.begin(), deltaMoving.end(), [](double value) { return value > 90.0; }));
        result.courseSamples = deltaMoving.size();
    }

    std::vector<double> turnSamples;
    if (!track.empty()) {
        for (std::size_t index = 0; index < track.size(); ++index) {
            if (!moving[index]) {
                continue;
            }
            const double stampS = track[index].timeS;
            const Vec2 past = interpolateVelocity(track, stampS - kTurnHalfWindowS);
            const Vec2 future = interpolateVelocity(track, stampS + kTurnHalfWindowS);
            const double pastNorm = std::hypot(past.x, past.y);
            const double futureNorm = std::hypot(future.x, future.y);
            const double cross = past.x * future.y - past.y * future.x;
            const double dot = past.x * future.x + past.y * future.y;
            const double rate = std::abs(std::atan2(cross, dot) * 180.0 / kPi) / (2.0 * kTurnHalfWindowS);
            if (pastNorm >= kCourseSpeedThresholdMps && futureNorm >= kCourseSpeedThresholdMps &&
                rate >= kTurnRateThresholdDegps - 1.0e-9) {
                turnSamples.push_back(deltaFull[index]);
            }
        }
    }
    result.turnSamples = turnSamples.size();
    if (!turnSamples.empty()) {
        result.turnP95Deg = detail::percentileLinear(turnSamples, 0.95);
        result.turnMaxDeg = *std::max_element(turnSamples.begin(), turnSamples.end());
    }

    result.bypasses = static_cast<std::size_t>(std::count_if(events.begin(), events.end(), [](const auto& event) {
        return event.name == "tof_bypass" || (event.name == "ego_start" && !event.detail.empty());
    }));
    result.brakes = static_cast<std::size_t>(std::count_if(events.begin(), events.end(), [](const auto& event) {
        return event.name == "tof_brake" || event.name == "ego_brake";
    }));

    if (obstacle.has_value()) {
        if (track.size() < 2) {
            throw std::invalid_argument("obstacle clearance requires at least two track samples");
        }
        double minMargin = std::numeric_limits<double>::infinity();
        for (std::size_t index = 0; index + 1 < track.size(); ++index) {
            const auto& first = track[index];
            const auto& second = track[index + 1];
            const double step = std::hypot(second.truthX - first.truthX, second.truthY - first.truthY,
                                           second.truthZ - first.truthZ) /
                                2.0;
            const double firstDistance = std::hypot(std::max(std::abs(first.truthX - obstacle->centerX) -
                                                                 obstacle->sizeX * 0.5,
                                                             0.0),
                                                    std::max(std::abs(first.truthY - obstacle->centerY) -
                                                                 obstacle->sizeY * 0.5,
                                                             0.0),
                                                    std::max(std::abs(first.truthZ - obstacle->centerZ) -
                                                                 obstacle->sizeZ * 0.5,
                                                             0.0));
            const double secondDistance = std::hypot(std::max(std::abs(second.truthX - obstacle->centerX) -
                                                                  obstacle->sizeX * 0.5,
                                                              0.0),
                                                     std::max(std::abs(second.truthY - obstacle->centerY) -
                                                                  obstacle->sizeY * 0.5,
                                                              0.0),
                                                     std::max(std::abs(second.truthZ - obstacle->centerZ) -
                                                                  obstacle->sizeZ * 0.5,
                                                              0.0));
            minMargin = std::min(minMargin, std::min(firstDistance, secondDistance) - step);
        }
        const double margin = minMargin - kBodyEnvelopeM;
        const bool blocked = std::any_of(events.begin(), events.end(),
                                         [](const auto& event) { return event.name == "tof_blocked"; });
        result.obstacleMarginM = margin;
        result.obstacleOk = margin > 0.0 && result.bypasses > 0 && !blocked;
    }
    return result;
}

}  // namespace boomBirds::evaluation
