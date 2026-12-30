#include "simulation/evaluation/LocalizationReview.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kPositionGateM = 0.20;
constexpr double kYawGateDeg = 5.0;
constexpr double kPairXyGateM = 0.18;
constexpr double kPairZGateM = 0.18;
constexpr double kPairYawGateRad = 0.126;
constexpr double kPureTurnRateRadps = 1.55;

[[nodiscard]] std::optional<SummaryStats> statsFor(const std::vector<double>& values) {
    if (values.empty()) {
        return std::nullopt;
    }
    double sum = 0.0;
    for (const double value : values) {
        sum += value;
    }
    return SummaryStats{detail::roundDecimal(sum / static_cast<double>(values.size()), 6),
                        detail::roundDecimal(detail::percentileLinear(values, 0.50), 6),
                        detail::roundDecimal(detail::percentileLinear(values, 0.95), 6),
                        detail::roundDecimal(detail::percentileLinear(values, 1.0), 6)};
}

}  // namespace

double wrapRadiansPi(double radiansValue) { return detail::wrapRadiansPi(radiansValue); }

Pose6 mirrorPose(const Pose6& pose) {
    Pose6 mirrored = pose;
    mirrored[0] = -mirrored[0];
    mirrored[1] = -mirrored[1];
    mirrored[3] = wrapRadiansPi(mirrored[3] + kPi);
    return mirrored;
}

PoseDistanceResult poseDistance(const Pose6& lhs, const Pose6& rhs) {
    return {std::sqrt((lhs[0] - rhs[0]) * (lhs[0] - rhs[0]) + (lhs[1] - rhs[1]) * (lhs[1] - rhs[1]) +
                      (lhs[2] - rhs[2]) * (lhs[2] - rhs[2])),
            std::abs(wrapRadiansPi(lhs[3] - rhs[3]))};
}

GlobalPoseClass classifyGlobalPose(const Pose6& target, const std::optional<Pose6>& estimate) {
    GlobalPoseClass result;
    if (!estimate.has_value()) {
        return result;
    }
    for (const double value : *estimate) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("invalid output");
        }
    }
    for (const double value : target) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("invalid target");
        }
    }
    const PoseDistanceResult direct = poseDistance(*estimate, target);
    const double xy = std::sqrt(((*estimate)[0] - target[0]) * ((*estimate)[0] - target[0]) +
                                ((*estimate)[1] - target[1]) * ((*estimate)[1] - target[1]));
    const PoseDistanceResult alternate = poseDistance(*estimate, mirrorPose(target));
    const double yawDeg = direct.yawRad * 180.0 / kPi;
    result.normM = direct.normM;
    result.xyM = xy;
    result.yawDeg = yawDeg;
    if (direct.normM <= kPositionGateM && yawDeg <= kYawGateDeg) {
        result.label = "correct";
    } else if (alternate.normM <= kPositionGateM && alternate.yawRad * 180.0 / kPi <= kYawGateDeg) {
        result.label = "mirror";
    } else {
        result.label = "other";
    }
    return result;
}

GlobalSummary summarizeGlobal(const std::vector<GlobalScoreRow>& rows) {
    GlobalSummary summary;
    summary.n = static_cast<int>(rows.size());
    std::vector<double> ms;
    std::vector<double> correctXyz;
    std::vector<double> correctXy;
    std::vector<double> correctYaw;
    std::vector<double> chosenXyz;
    std::vector<double> chosenYaw;
    std::map<std::string, int> pairCorrect;
    for (const auto& row : rows) {
        ++summary.raw[row.raw];
        ++summary.result[row.result];
        ++summary.reasons[row.reason];
        ms.push_back(row.elapsedMs);
        if (row.result == "correct") {
            if (row.xyzM.has_value()) {
                correctXyz.push_back(*row.xyzM);
            }
            if (row.xyM.has_value()) {
                correctXy.push_back(*row.xyM);
            }
            if (row.yawDeg.has_value()) {
                correctYaw.push_back(*row.yawDeg);
            }
            ++pairCorrect[row.pair];
        } else {
            pairCorrect.emplace(row.pair, 0);
        }
        if (row.ok) {
            if (row.xyzM.has_value()) {
                chosenXyz.push_back(*row.xyzM);
            }
            if (row.yawDeg.has_value()) {
                chosenYaw.push_back(*row.yawDeg);
            }
            if (row.xyM.value_or(std::numeric_limits<double>::infinity()) <= 0.1 &&
                row.yawDeg.value_or(std::numeric_limits<double>::infinity()) <= 3.0) {
                ++summary.strict10cm;
            }
            if (row.opposite) {
                ++summary.wrongSide;
            }
        }
    }
    // 旧实现按 pair 汇总后统计“每对正确数”的分布（所有出现在输入中的 pair 都计入，含 0 正确）。
    for (const auto& [pair, count] : pairCorrect) {
        (void)pair;
        ++summary.correctPerPair[count];
    }
    summary.ms = statsFor(ms);
    summary.xyz = statsFor(correctXyz);
    summary.xy = statsFor(correctXy);
    summary.yawDeg = statsFor(correctYaw);
    summary.acceptedXyz = statsFor(chosenXyz);
    summary.acceptedYaw = statsFor(chosenYaw);
    return summary;
}

TurnAngleTable defaultTurnAngleTable(double stepRad) {
    TurnAngleTable table;
    for (int a = 0; a < 8; ++a) {
        for (int b = a + 1; b < 8; ++b) {
            table.values[static_cast<std::size_t>(a)][static_cast<std::size_t>(b)] =
                static_cast<double>(b - a) * stepRad;
        }
    }
    return table;
}

double angleBetween(const TurnAngleTable& turns, int a, int b) {
    if (a == b) {
        return 0.0;
    }
    if (b < a) {
        return -angleBetween(turns, b, a);
    }
    return wrapRadiansPi(turns.values[static_cast<std::size_t>(a)][static_cast<std::size_t>(b)]);
}

std::optional<std::pair<int, int>> previousPairPolicy(const std::vector<ViewEvidence>& views,
                                                     const ViewAngleFn& angle) {
    const int latest = static_cast<int>(views.size()) - 1;
    if (latest < 0 || !views[static_cast<std::size_t>(latest)].ok) {
        return std::nullopt;
    }
    if (!views[static_cast<std::size_t>(latest)].pose.has_value()) {
        throw std::invalid_argument("accepted view missing pose");
    }
    for (int index = 0; index < latest; ++index) {
        const auto& earlier = views[static_cast<std::size_t>(index)];
        if (!earlier.ok) {
            continue;
        }
        if (!earlier.pose.has_value()) {
            throw std::invalid_argument("accepted view missing pose");
        }
        const Pose6& current = *views[static_cast<std::size_t>(latest)].pose;
        const Pose6& old = *earlier.pose;
        const double dx = current[0] - old[0];
        const double dy = current[1] - old[1];
        const bool close = std::hypot(dx, dy) <= kPairXyGateM && std::abs(current[2] - old[2]) <= kPairZGateM &&
                           std::abs(wrapRadiansPi(current[3] - old[3] - angle(index, latest))) <= kPairYawGateRad;
        if (close) {
            return std::pair<int, int>{index, latest};
        }
    }
    return std::nullopt;
}

ViewChoice chooseViews(const std::vector<ViewEvidence>& frames, const TurnAngleTable& turns,
                       const std::vector<int>& order, const PairPolicy& policy) {
    if (order.empty()) {
        throw std::invalid_argument("chooseViews order must not be empty");
    }
    std::vector<ViewEvidence> seen;
    std::optional<std::pair<int, int>> pair;
    for (const int key : order) {
        if (key < 0 || key >= static_cast<int>(frames.size())) {
            throw std::out_of_range("unobserved frame");
        }
        ViewEvidence view = frames[static_cast<std::size_t>(key)];
        if (!view.ok) {
            view.pose = std::nullopt;
        }
        seen.push_back(view);
        if (seen.size() < 2) {
            continue;
        }
        const ViewAngleFn angle = [&](int i, int j) {
            if (!(0 <= i && i < static_cast<int>(seen.size()) && 0 <= j && j < static_cast<int>(seen.size()))) {
                throw std::out_of_range("unobserved turn");
            }
            return angleBetween(turns, order[static_cast<std::size_t>(i)], order[static_cast<std::size_t>(j)]);
        };
        const auto match = policy(seen, angle);
        if (match.has_value()) {
            const int a = match->first;
            const int b = match->second;
            const int latest = static_cast<int>(seen.size()) - 1;
            if (!(0 <= a && a < b && b == latest && seen[static_cast<std::size_t>(a)].ok &&
                  seen[static_cast<std::size_t>(b)].ok)) {
                throw std::invalid_argument("pair must use accepted frames including latest");
            }
            pair = match;
            break;
        }
    }
    ViewChoice choice;
    const std::size_t usedCount = seen.size();
    const std::vector<int> used(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(usedCount));
    int turnSteps = 0;
    for (std::size_t index = 1; index < used.size(); ++index) {
        const int diff = std::abs(used[index] - used[index - 1]);
        turnSteps += std::min(diff, 8 - diff);
    }
    choice.turnDeg = 45.0 * static_cast<double>(turnSteps);
    if (pair.has_value()) {
        choice.views = std::to_string(order[static_cast<std::size_t>(pair->first)]) +
                       std::to_string(order[static_cast<std::size_t>(pair->second)]);
        choice.pose = seen.back().pose;
    }
    choice.last = used.back();
    choice.count = static_cast<int>(seen.size());
    choice.elapsedMs = 0.0;
    for (const auto& view : seen) {
        choice.elapsedMs += view.elapsedMs;
        choice.reason.push_back(view.reason);
    }
    return choice;
}

ActiveEvalRow evaluateActiveView(const ActiveTruth& truth, const ViewChoice& item, const std::string& method) {
    const double yawOffset = kPi / 4.0 * static_cast<double>(item.last);
    Pose6 target = {truth.xM, truth.yM, truth.zM, wrapRadiansPi(truth.yawRad + yawOffset), truth.pitchRad,
                    truth.rollRad};
    const GlobalPoseClass classified = classifyGlobalPose(target, item.pose);
    const double dot = -std::cos(truth.pitchRad) *
                       (truth.xM * std::cos(truth.yawRad) + truth.yM * std::sin(truth.yawRad));
    ActiveEvalRow row;
    row.id = truth.id;
    row.pair = truth.pair;
    row.method = method;
    row.band = truth.band;
    row.side = truth.xM > 0.0 ? "X+" : "X-";
    row.direction = dot > 0.0 ? "in" : "out";
    row.result = classified.label == "none" ? "reject" : classified.label;
    row.opposite = item.pose.has_value() && ((*item.pose)[0] * truth.xM < 0.0);
    row.views = item.views.value_or("none");
    row.count = item.count;
    row.turnDeg = item.turnDeg;
    row.pureTurnS = item.turnDeg * kPi / 180.0 / kPureTurnRateRadps;
    row.elapsedMs = item.elapsedMs;
    row.xyzM = classified.normM;
    row.xyM = classified.xyM;
    row.yawDeg = classified.yawDeg;
    for (std::size_t index = 0; index < item.reason.size(); ++index) {
        if (index > 0) {
            row.reasons += ',';
        }
        row.reasons += item.reason[index];
    }
    return row;
}

ActiveSummary summarizeActive(const std::vector<ActiveEvalRow>& rows) {
    ActiveSummary summary;
    summary.n = static_cast<int>(rows.size());
    std::vector<double> ms;
    std::vector<double> acceptedMs;
    std::vector<double> acceptedXyz;
    std::vector<double> acceptedXy;
    std::vector<double> acceptedYaw;
    std::vector<double> frames;
    std::vector<double> turnDeg;
    std::vector<double> pureTurnS;
    std::map<int, std::vector<std::string>> pairResults;
    std::map<int, int> pairTotals;
    int accepted = 0;
    for (const auto& row : rows) {
        pairTotals[row.pair]++;
        pairResults[row.pair].push_back(row.result);
        if (row.result == "correct") {
            ++summary.correct;
        } else if (row.result == "reject") {
            ++summary.reject;
        } else {
            ++summary.wrong;
        }
        if (row.result == "mirror") {
            ++summary.mirror;
        }
        if (row.opposite) {
            ++summary.opposite;
        }
        ms.push_back(row.elapsedMs);
        frames.push_back(static_cast<double>(row.count));
        turnDeg.push_back(row.turnDeg);
        pureTurnS.push_back(row.pureTurnS);
        if (row.result != "reject") {
            ++accepted;
            acceptedMs.push_back(row.elapsedMs);
            if (row.xyzM.has_value()) {
                acceptedXyz.push_back(*row.xyzM);
            }
            if (row.xyM.has_value()) {
                acceptedXy.push_back(*row.xyM);
            }
            if (row.yawDeg.has_value()) {
                acceptedYaw.push_back(*row.yawDeg);
            }
            ++summary.byFrame[row.count];
        }
        std::size_t start = 0;
        while (true) {
            const std::size_t comma = row.reasons.find(',', start);
            if (comma == std::string::npos) {
                ++summary.reasons[row.reasons.substr(start)];
                break;
            }
            ++summary.reasons[row.reasons.substr(start, comma - start)];
            start = comma + 1;
        }
    }
    if (summary.n > 0) {
        summary.wrongPct = detail::roundDecimal(100.0 * static_cast<double>(summary.wrong) / static_cast<double>(summary.n), 6);
        summary.correctPct = detail::roundDecimal(100.0 * static_cast<double>(summary.correct) / static_cast<double>(summary.n), 6);
        summary.rejectPct = detail::roundDecimal(100.0 * static_cast<double>(summary.reject) / static_cast<double>(summary.n), 6);
        if (accepted > 0) {
            summary.wrongPerAcceptedPct =
                detail::roundDecimal(100.0 * static_cast<double>(summary.wrong) / static_cast<double>(accepted), 6);
        }
    }
    for (const auto& [pair, total] : pairTotals) {
        if (total == 2) {
            const auto& results = pairResults[pair];
            const int correctCount = static_cast<int>(std::count(results.begin(), results.end(), "correct"));
            ++summary.correctPerPair[correctCount];
        }
    }
    summary.ms = statsFor(ms);
    summary.acceptedMs = statsFor(acceptedMs);
    summary.xyz = statsFor(acceptedXyz);
    summary.xy = statsFor(acceptedXy);
    summary.yaw = statsFor(acceptedYaw);
    summary.frames = statsFor(frames);
    summary.turnDeg = statsFor(turnDeg);
    summary.pureTurnS = statsFor(pureTurnS);
    return summary;
}

}  // namespace boomBirds::evaluation
