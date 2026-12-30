#pragma once

#include <random>

#include "common/types/TmfTypes.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/SimulationWorld.hpp"

namespace boomBirds {

/// 仿真 TMF8829 传感器：从真值机体位姿按每区中心射线对仿真世界求交，输出带明确编码的原始帧。
/// 噪声/丢区/量程截断均为仿真假设，不代表器件实测；字段写入 frame 的 raw + noReturnConfirmed。
class Tmf8829SensorModel {
public:
    Tmf8829SensorModel(const config::TmfConfig& config, Vec3 offsetBodyFluM,
                       const SimulationWorld& world, const SimulationConfig& simulation);

    [[nodiscard]] TmfRawFrame sample(const TruthState& truth, RuntimeTime sampleTime, std::uint64_t sequence);

private:
    config::TmfConfig config_;
    Vec3 offsetBodyFluM_;
    Tmf8829Geometry geometry_;
    const SimulationWorld& world_;
    SimulationConfig simulation_;
    std::mt19937 rng_;
    std::uint64_t nextSequence_{0};
};

}  // namespace boomBirds
