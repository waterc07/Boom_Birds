#include "simulation/evaluation/ReturnGate.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kMaxAgeS = 0.20;
constexpr double kGapEpsilonS = 1.0e-6;
constexpr double kHoldExpireS = 8.0;
constexpr double kTrailStepM = 0.25;
constexpr double kHomeOriginRadiusM = 0.50;
constexpr double kHomeYawDeg = 20.0;
constexpr double kReacquireRadiusM = 1.0;
constexpr double kReacquireYawDeg = 25.0;
constexpr double kConfirmWindowS = 0.12;
constexpr double kFollowDtS = 0.05;
constexpr double kFollowMaxSpeedMps = 3.0;
constexpr double kFollowMaxVerticalMps = 0.35;
constexpr double kFollowMaxYawRateDegps = 60.0;
constexpr double kHomeYawGain = 2.0;
constexpr double kHomeReachRadiusM = 0.025;
constexpr double kHomeReachYawDeg = 2.0;
constexpr int kFollowMaxSteps = 1200;

[[nodiscard]] bool finite(double value) { return std::isfinite(value); }

[[nodiscard]] double distance3(const ReturnFix& fix, double x, double y, double z) {
    return std::sqrt((fix.xM - x) * (fix.xM - x) + (fix.yM - y) * (fix.yM - y) + (fix.zM - z) * (fix.zM - z));
}

[[nodiscard]] double distance3(const ReturnFix& lhs, const ReturnFix& rhs) {
    return std::sqrt((lhs.xM - rhs.xM) * (lhs.xM - rhs.xM) + (lhs.yM - rhs.yM) * (lhs.yM - rhs.yM) +
                     (lhs.zM - rhs.zM) * (lhs.zM - rhs.zM));
}

[[nodiscard]] std::optional<unsigned long long> parseEpoch(const std::string& text) {
    if (text.empty()) {
        return std::nullopt;
    }
    unsigned long long value = 0;
    for (const char ch : text) {
        if (ch < '0' || ch > '9') {
            return std::nullopt;
        }
        if (value > (std::numeric_limits<unsigned long long>::max() - static_cast<unsigned long long>(ch - '0')) / 10ULL) {
            return std::nullopt;
        }
        value = value * 10ULL + static_cast<unsigned long long>(ch - '0');
    }
    return value;
}

}  // namespace

double wrapHeadingDeg(double degreesValue) {
    return detail::positiveModulo(degreesValue + 180.0, 360.0) - 180.0;
}

HomeScoreResult homeScore(const std::array<double, 4>& poseXyzYaw, const HomePose& home) {
    HomeScoreResult result;
    result.xyM = std::hypot(poseXyzYaw[0] - home.xM, poseXyzYaw[1] - home.yM);
    result.zM = std::abs(poseXyzYaw[2] - home.zM);
    result.yawDeg = std::abs(wrapHeadingDeg(poseXyzYaw[3] - home.yawDeg));
    result.inWindow = result.xyM <= 0.10 && result.zM <= 0.08 && result.yawDeg <= 8.0;
    return result;
}

ReturnGate::ReturnGate(const HomePose& home) : home_(home) {
    trail_.push_back({home.xM, home.yM, home.zM});
}

std::string ReturnGate::hold(const char* reason) {
    ready_ = false;
    pending_.clear();
    return reason;
}

std::string ReturnGate::update(const ReturnFix& fix, double nowS) {
    if (!finite(fix.timeS) || !finite(nowS) || (lastTimeS_.has_value() && fix.timeS <= *lastTimeS_)) {
        return hold("clock");
    }
    const bool gap = lastTimeS_.has_value() && fix.timeS - *lastTimeS_ > kMaxAgeS + kGapEpsilonS;
    lastTimeS_ = fix.timeS;
    if (!(0.0 <= nowS - fix.timeS && nowS - fix.timeS <= kMaxAgeS)) {
        return hold("stale");
    }
    const auto parsedEpoch = parseEpoch(fix.epoch);
    if (!parsedEpoch.has_value()) {
        return hold("invalid");
    }
    if (*parsedEpoch < latestEpoch_) {
        return hold("old_epoch");
    }
    latestEpoch_ = *parsedEpoch;
    if (!fix.valid || !finite(fix.xM) || !finite(fix.yM) || !finite(fix.zM) || !finite(fix.yawDeg)) {
        return hold("invalid");
    }
    const std::optional<ReturnFix> previous = pending_.empty() ? lastGood_ : std::optional<ReturnFix>{pending_.back()};
    if (gap || (previous.has_value() && fix.epoch != previous->epoch)) {
        (void)hold("discontinuity");
    }
    if (ready_ || !pending_.empty()) {
        const double dt = fix.timeS - previous->timeS;
        if (distance3(fix, *previous) > 0.20 + 3.5 * dt ||
            std::abs(wrapHeadingDeg(fix.yawDeg - previous->yawDeg)) > 10.0 + 150.0 * dt) {
            return hold("jump");
        }
    }
    if (!ready_) {
        if (lastGood_.has_value() && fix.timeS - lastGood_->timeS > kHoldExpireS) {
            return hold("hold_expired");
        }
        if (pending_.empty()) {
            if (!lastGood_.has_value()) {
                if (*parsedEpoch != 0ULL || distance3(fix, home_.xM, home_.yM, home_.zM) > kHomeOriginRadiusM ||
                    std::abs(wrapHeadingDeg(fix.yawDeg - home_.yawDeg)) > kHomeYawDeg) {
                    return "no_origin";
                }
            } else {
                if (!fix.anchor) {
                    return "no_anchor";
                }
                if (distance3(fix, *lastGood_) > kReacquireRadiusM ||
                    std::abs(wrapHeadingDeg(fix.yawDeg - lastGood_->yawDeg)) > kReacquireYawDeg) {
                    return "outside_hold";
                }
            }
        }
        pending_.push_back(fix);
        if (pending_.size() < 3 || fix.timeS - pending_.front().timeS < kConfirmWindowS) {
            return "confirming";
        }
        pending_.clear();
        ready_ = true;
    }
    lastGood_ = fix;
    const auto& trailBack = trail_.back();
    if (std::sqrt((fix.xM - trailBack[0]) * (fix.xM - trailBack[0]) +
                  (fix.yM - trailBack[1]) * (fix.yM - trailBack[1]) +
                  (fix.zM - trailBack[2]) * (fix.zM - trailBack[2])) >= kTrailStepM) {
        trail_.push_back({fix.xM, fix.yM, fix.zM});
    }
    return "ready";
}

std::optional<std::vector<std::array<double, 3>>> ReturnGate::route(double nowS) const {
    if (!ready_ || !lastGood_.has_value() || !(0.0 <= nowS - lastGood_->timeS && nowS - lastGood_->timeS <= kMaxAgeS)) {
        return std::nullopt;
    }
    std::vector<std::array<double, 3>> points;
    points.reserve(trail_.size() + 1);
    points.push_back({lastGood_->xM, lastGood_->yM, lastGood_->zM});
    for (auto it = trail_.rbegin(); it != trail_.rend(); ++it) {
        points.push_back(*it);
    }
    return points;
}

std::optional<std::vector<std::array<double, 4>>> followReturnRoute(
    const std::vector<std::array<double, 3>>& route, double startYawDeg, const HomePose& home) {
    if (route.size() < 2) {
        throw std::invalid_argument("followReturnRoute requires at least two route points");
    }
    std::array<double, 3> position = route.front();
    double yaw = startYawDeg;
    std::vector<std::array<double, 4>> output;
    output.reserve(kFollowMaxSteps + 1);
    output.push_back({position[0], position[1], position[2], yaw});
    std::size_t target = 1;
    for (int step = 0; step < kFollowMaxSteps; ++step) {
        if (target + 1 < route.size()) {
            const auto& candidate = route[target];
            const double distance = std::sqrt((candidate[0] - position[0]) * (candidate[0] - position[0]) +
                                              (candidate[1] - position[1]) * (candidate[1] - position[1]) +
                                              (candidate[2] - position[2]) * (candidate[2] - position[2]));
            if (distance < 0.08) {
                ++target;
            }
        }
        const auto& targetPoint = route[target];
        const double dx = targetPoint[0] - position[0];
        const double dy = targetPoint[1] - position[1];
        const double dz = targetPoint[2] - position[2];
        const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double speed = std::min(kFollowMaxSpeedMps, 1.0 / std::max(1.0e-8, distance));
        position[0] += dx * speed * kFollowDtS;
        position[1] += dy * speed * kFollowDtS;
        position[2] += std::clamp(dz * speed, -kFollowMaxVerticalMps, kFollowMaxVerticalMps) * kFollowDtS;
        yaw += std::clamp(kHomeYawGain * wrapHeadingDeg(home.yawDeg - yaw), -kFollowMaxYawRateDegps,
                          kFollowMaxYawRateDegps) *
               kFollowDtS;
        output.push_back({position[0], position[1], position[2], yaw});
        if (target == route.size() - 1) {
            const double homeDistance = std::sqrt((home.xM - position[0]) * (home.xM - position[0]) +
                                                  (home.yM - position[1]) * (home.yM - position[1]) +
                                                  (home.zM - position[2]) * (home.zM - position[2]));
            if (homeDistance < kHomeReachRadiusM && std::abs(wrapHeadingDeg(home.yawDeg - yaw)) < kHomeReachYawDeg) {
                return output;
            }
        }
    }
    return std::nullopt;
}

std::vector<std::array<double, 4>> frozenFrame(const std::vector<std::array<double, 4>>& estimate,
                                               const std::array<double, 4>& startTruth) {
    if (estimate.empty()) {
        throw std::invalid_argument("frozenFrame requires at least one estimate sample");
    }
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double angleDeg = startTruth[3] - estimate.front()[3];
    const double angleRad = angleDeg * kDegToRad;
    const double cosine = std::cos(angleRad);
    const double sine = std::sin(angleRad);
    std::vector<std::array<double, 4>> actual = estimate;
    for (auto& row : actual) {
        const double dx = row[0] - estimate.front()[0];
        const double dy = row[1] - estimate.front()[1];
        const double dz = row[2] - estimate.front()[2];
        row[0] = startTruth[0] + cosine * dx - sine * dy;
        row[1] = startTruth[1] + sine * dx + cosine * dy;
        row[2] = startTruth[2] + dz;
        row[3] += angleDeg;
    }
    return actual;
}

}  // namespace boomBirds::evaluation
