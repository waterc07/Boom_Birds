#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "simulation/QuadrotorPlant.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/SimulationWorld.hpp"
#include "simulation/evaluation/TrackScore.hpp"

namespace boomBirds {

struct TruthSample {
    RuntimeTime time{};
    Vec3 positionEnuM{Vec3::Zero()};
    Vec3 velocityEnuMps{Vec3::Zero()};
    bool armed{false};
    bool landed{true};
};

struct SimulationEvaluation {
    std::uint64_t samples{0};
    std::uint64_t collisionSamples{0};
    bool landedAfterFlight{false};
    bool disarmedAtEnd{false};
    double maxSpeedMps{0.0};
    double maxAltitudeM{0.0};
    std::optional<double> maxPositionDeviationFromTargetM;
    std::optional<evaluation::TrackStat> navigationTrack;
    std::string summary;
};

/// 仅评价模块读取真值；不得被正式业务库链接/调用。由 simulation app 在飞行结束后评测。
class SimulationEvaluator {
public:
    SimulationEvaluator(const SimulationWorld& world, double groundHeightM);

    void record(const TruthState& truth, const Vec3& targetPositionEnuM, bool targetActive);
    /// 在 record 之后传入控制线程当期可见的导航值。按采样时刻回填，重复读取不增加有效帧数。
    void recordNavigation(const NavigationState& navigation);
    [[nodiscard]] SimulationEvaluation finish() const;

private:
    const SimulationWorld& world_;
    double groundHeightM_{0.0};
    SimulationEvaluation evaluation_;
    bool sawAirborne_{false};
    std::vector<evaluation::TrackTruthSample> truthTrack_;
    std::vector<evaluation::TrackEstimateSample> navigationTrack_;
    std::size_t epochStart_{0};
    std::uint64_t restartEpoch_{0};
    std::uint64_t frameResetEpoch_{0};
};

}  // namespace boomBirds
