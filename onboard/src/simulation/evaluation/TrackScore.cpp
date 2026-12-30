#include "simulation/evaluation/TrackScore.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

[[nodiscard]] bool finite(double value) { return std::isfinite(value); }

}  // namespace

PositionStats comparePositions(const std::vector<Vec3>& truth, const std::vector<Vec3>& estimate) {
    if (truth.empty() || truth.size() != estimate.size()) {
        throw std::invalid_argument("expected equal, nonempty position arrays");
    }
    std::vector<double> xy;
    std::vector<double> z;
    xy.reserve(truth.size());
    z.reserve(truth.size());
    double sumSquared = 0;
    for (std::size_t index = 0; index < truth.size(); ++index) {
        const Vec3 delta = truth[index] - estimate[index];
        sumSquared += delta.squaredNorm();
        if (!std::isfinite(sumSquared)) {
            throw std::invalid_argument("invalid position error");
        }
        xy.push_back(delta.head<2>().norm());
        z.push_back(std::abs(delta.z()));
    }
    return {xy.size(), detail::percentileLinear(xy, 0.95), detail::percentileLinear(z, 0.95),
            std::sqrt(sumSquared / xy.size()), xy.back()};
}

std::vector<TrackScoreRow> compareTrack(const std::vector<TrackTruthSample>& truth,
                                        const std::vector<TrackEstimateSample>& estimate) {
    if (truth.size() != estimate.size()) {
        throw std::runtime_error("incomplete track");
    }
    std::vector<TrackScoreRow> rows;
    rows.reserve(truth.size());
    for (std::size_t index = 0; index < truth.size(); ++index) {
        const auto& expected = truth[index];
        const auto& actual = estimate[index];
        if (!(std::abs(expected.timeS - actual.timeS) < 1.0e-6)) {
            throw std::invalid_argument("track time mismatch");
        }
        const double t = actual.timeS;
        const double yawError =
            std::abs(detail::positiveModulo(actual.yawDeg - expected.yawDeg + 180.0, 360.0) - 180.0);
        const bool allEstimateFinite = finite(actual.xM) && finite(actual.yM) && finite(actual.zM);
        const bool finiteCheck = allEstimateFinite && finite(yawError);
        if (actual.valid != finiteCheck) {
            throw std::invalid_argument("track valid flag inconsistent with finite estimate");
        }
        const double xyError = std::hypot(expected.xM - actual.xM, expected.yM - actual.yM);
        const double zError = std::abs(expected.zM - actual.zM);
        TrackScoreRow row;
        row.timeS = t;
        row.truthX = expected.xM;
        row.truthY = expected.yM;
        row.truthZ = expected.zM;
        row.truthYawDeg = expected.yawDeg;
        row.estimateX = actual.xM;
        row.estimateY = actual.yM;
        row.estimateZ = actual.zM;
        row.estimateYawDeg = actual.yawDeg;
        row.valid = actual.valid;
        row.anchor = actual.anchor;
        row.xyErrorM = xyError;
        row.zErrorM = zError;
        row.yawErrorDeg = yawError;
        row.good = actual.valid && xyError <= 0.5 && yawError <= 5.0;
        rows.push_back(row);
    }
    return rows;
}

TrackStat computeTrackStats(const std::vector<TrackScoreRow>& rows) {
    if (rows.empty()) {
        throw std::invalid_argument("empty track");
    }
    TrackStat stat;
    stat.n = rows.size();
    std::vector<double> errors;
    std::vector<double> heights;
    std::vector<double> yaws;
    errors.reserve(rows.size());
    heights.reserve(rows.size());
    yaws.reserve(rows.size());
    int good = 0;
    std::size_t maxInvalidRun = 0;
    std::size_t currentInvalidRun = 0;
    for (const auto& row : rows) {
        stat.fixes += row.anchor;
        if (row.good) {
            ++good;
        }
        if (row.valid) {
            errors.push_back(row.xyErrorM);
            heights.push_back(row.zErrorM);
            yaws.push_back(row.yawErrorDeg);
            currentInvalidRun = 0;
        } else {
            ++currentInvalidRun;
            maxInvalidRun = std::max(maxInvalidRun, currentInvalidRun);
        }
    }
    stat.good = good;
    stat.valid = errors.size();
    stat.bad = static_cast<int>(stat.valid) - good;
    stat.coverage = static_cast<double>(stat.valid) / static_cast<double>(stat.n);
    stat.passRate = static_cast<double>(good) / static_cast<double>(stat.n);
    stat.gap = static_cast<double>(maxInvalidRun == 0 ? stat.n : maxInvalidRun) / 15.0;
    if (stat.valid > 0) {
        stat.xy50 = detail::percentileLinear(errors, 0.50);
        stat.xy95 = detail::percentileLinear(errors, 0.95);
        stat.xyMax = detail::percentileLinear(errors, 1.0);
        stat.z95 = detail::percentileLinear(heights, 0.95);
        stat.yaw95 = detail::percentileLinear(yaws, 0.95);
        stat.yawMax = detail::percentileLinear(yaws, 1.0);
        double squaredSum = 0.0;
        for (const double error : errors) {
            squaredSum += error * error;
        }
        stat.rmse = std::sqrt(squaredSum / static_cast<double>(errors.size()));
        stat.first = rows.front().timeS;
        for (const auto& row : rows) {
            if (row.valid) {
                stat.first = row.timeS;
                break;
            }
        }
    }
    if (rows.back().valid) {
        stat.finalXy = rows.back().xyErrorM;
    }
    return stat;
}

}  // namespace boomBirds::evaluation
