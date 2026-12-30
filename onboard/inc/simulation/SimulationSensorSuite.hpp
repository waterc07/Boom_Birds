#pragma once

#include <optional>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "config/ApplicationConfig.hpp"
#include "simulation/QuadrotorPlant.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/Tmf8829SensorModel.hpp"
#include "simulation/SimulationWorld.hpp"

namespace boomBirds {

/// 把真值经观测模型转换成正式输入端可见的遥测/导航/TMF 帧。不得在 payload 中携带真值或场景内部状态。
class SimulationSensorSuite {
public:
    SimulationSensorSuite(const config::ApplicationConfig& appConfig, const SimulationConfig& simulation,
                          const SimulationWorld& world);

    /// 采样一组遥测与导航，返回带可用时间的事件（延迟由配置决定）。
    [[nodiscard]] std::vector<SimulatedEvent> sampleTelemetryAndNavigation(const TruthState& truth,
                                                                          RuntimeTime sampleTime,
                                                                          std::uint64_t sequence);
    /// 仅在 TMF 采样时刻调用；延迟含 ±jitter，仍以 sampleTime 为采样时刻。
    [[nodiscard]] SimulatedEvent sampleTmf(const TruthState& truth, RuntimeTime sampleTime,
                                           std::uint64_t sequence);

private:
    config::ApplicationConfig appConfig_;
    SimulationConfig simulation_;
    const SimulationWorld& world_;
    Tmf8829SensorModel tmfModel_;
    std::mt19937 navRng_;
    std::uint64_t telemetrySequence_{0};
    std::uint64_t navigationSequence_{0};
    std::uint64_t tmfSequence_{0};
};

}  // namespace boomBirds
