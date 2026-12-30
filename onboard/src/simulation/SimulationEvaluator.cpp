#include "simulation/SimulationWorld.hpp"
#include "simulation/SimulationEvaluator.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

/// 机体碰撞半径仅用于评价；与 TMF/Plant 的仿真假设保持一致。
constexpr double kEvaluatorBodyRadiusM = 0.08;
/// 离地判定阈值：与 QuadrotorPlant 的 landed 判定一致。
constexpr double kAirborneAltitudeM = 0.12;

std::string boolText(bool value) { return value ? "true" : "false"; }

}  // namespace

SimulationEvaluator::SimulationEvaluator(const SimulationWorld& world, double groundHeightM)
    : world_(world), groundHeightM_(groundHeightM) {}

void SimulationEvaluator::record(const TruthState& truth, const Vec3& targetPositionEnuM, bool targetActive) {
    const double timeS = truth.time.seconds();
    if (truth.restartEpoch != restartEpoch_ || truth.frameResetEpoch != frameResetEpoch_ ||
        (!truthTrack_.empty() && truthTrack_.back().timeS >= timeS)) {
        epochStart_ = truthTrack_.size();
        restartEpoch_ = truth.restartEpoch;
        frameResetEpoch_ = truth.frameResetEpoch;
    }
    const auto& position = truth.positionEnuM;
    truthTrack_.push_back({timeS, position.x(), position.y(), position.z(), truth.yawEnuRad * 180.0 / kPi});
    // 每个仿真采样时刻占一行。未交付、丢帧和停机时仍在队列里的末帧都计入分母。
    constexpr double missing = std::numeric_limits<double>::quiet_NaN();
    navigationTrack_.push_back({timeS, missing, missing, missing, missing, false, 0});
    ++evaluation_.samples;

    if (world_.collides(truth.positionEnuM, kEvaluatorBodyRadiusM)) {
        ++evaluation_.collisionSamples;
    }

    // 离地判定同时参考位置高度与 truth.landed，避免只依赖其中一项造成漏判。
    const double altitudeM = truth.positionEnuM.z() - groundHeightM_;
    if (altitudeM > kAirborneAltitudeM || !truth.landed) {
        sawAirborne_ = true;
    }
    if (std::isfinite(altitudeM)) {
        evaluation_.maxAltitudeM = std::max(evaluation_.maxAltitudeM, altitudeM);
    }
    if (truth.velocityEnuMps.allFinite()) {
        evaluation_.maxSpeedMps = std::max(evaluation_.maxSpeedMps, truth.velocityEnuMps.norm());
    }
    if (targetActive && targetPositionEnuM.allFinite() && truth.positionEnuM.allFinite()) {
        const double deviationM = (truth.positionEnuM - targetPositionEnuM).norm();
        if (!evaluation_.maxPositionDeviationFromTargetM.has_value() ||
            deviationM > *evaluation_.maxPositionDeviationFromTargetM) {
            evaluation_.maxPositionDeviationFromTargetM = deviationM;
        }
    }

    evaluation_.landedAfterFlight = sawAirborne_ && truth.landed;
    evaluation_.disarmedAtEnd = !truth.armed;
}

void SimulationEvaluator::recordNavigation(const NavigationState& navigation) {
    if (!navigation.header.valid || navigation.header.epoch != restartEpoch_ ||
        navigation.frameResetEpoch != frameResetEpoch_ || !navigation.positionEnuM.allFinite() ||
        !std::isfinite(navigation.yawEnuRad)) {
        return;
    }
    const double timeS = navigation.header.sampleTime.seconds();
    const auto begin = navigationTrack_.begin() + static_cast<std::ptrdiff_t>(epochStart_);
    auto row = std::lower_bound(begin, navigationTrack_.end(), timeS,
                                [](const auto& sample, double t) { return sample.timeS < t; });
    if (row == navigationTrack_.end() || row->timeS != timeS || row->valid) {
        return;
    }
    const auto& position = navigation.positionEnuM;
    *row = {timeS, position.x(), position.y(), position.z(), navigation.yawEnuRad * 180.0 / kPi, true, 0};
}

SimulationEvaluation SimulationEvaluator::finish() const {
    SimulationEvaluation result = evaluation_;
    if (!truthTrack_.empty()) {
        const auto rows = evaluation::compareTrack(truthTrack_, navigationTrack_);
        result.navigationTrack = evaluation::computeTrackStats(rows);
    }
    std::ostringstream summary;
    summary << std::fixed << std::setprecision(6);
    summary << "samples=" << result.samples << " collisionSamples=" << result.collisionSamples
            << " offlineSamples=" << (result.samples - result.collisionSamples)
            << " sawAirborne=" << boolText(sawAirborne_)
            << " landedAfterFlight=" << boolText(result.landedAfterFlight)
            << " disarmedAtEnd=" << boolText(result.disarmedAtEnd)
            << " maxSpeedMps=" << result.maxSpeedMps << " maxAltitudeM=" << result.maxAltitudeM
            << " maxPositionDeviationFromTargetM=";
    if (result.maxPositionDeviationFromTargetM.has_value()) {
        summary << *result.maxPositionDeviationFromTargetM;
    } else {
        summary << "none";
    }
    result.summary = summary.str();
    return result;
}

}  // namespace boomBirds
