#pragma once

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"

namespace boomBirds {

struct SimulationConfig {
    std::string scenarioName{"hover"};
    double durationS{30.0};
    uint32_t seed{27};
    bool noiseEnabled{true};
    double navPositionSigmaM{0.01};
    double navVelocitySigmaMps{0.01};
    double navYawSigmaRad{0.005};
    Duration telemetryLatency{milliseconds(20)};
    Duration tmfLatency{milliseconds(60)};
    double tmfJitterMs{10.0};
    double tmfDropoutProbability{0.0};
    bool autoArmAfterPrestream{true};
    Duration autoArmPrestream{seconds(2.0)};
    Duration autoDisarmAfterLanding{seconds(1.0)};
    double maxPlantAccelerationMps2{3.0};
    double groundHeightM{0.0};
};

/// 仿真真值。仅允许 simulation 模块与 evaluation 访问；正式业务模块不得包含本类型。
struct TruthState {
    RuntimeTime time{};
    Vec3 positionEnuM{Vec3::Zero()};
    Vec3 velocityEnuMps{Vec3::Zero()};
    Quaternion attitudeBodyFluToWorldEnu{Quaternion::Identity()};
    double yawEnuRad{0.0};
    bool armed{false};
    bool offboard{false};
    bool landed{true};
    std::uint64_t restartEpoch{1};
    std::uint64_t frameResetEpoch{0};
};

struct AxisAlignedBox {
    Vec3 centerEnuM{Vec3::Zero()};
    Vec3 sizeM{Vec3::Ones()};
};

using SimulationPayload = std::variant<VehicleTelemetry, NavigationState, TmfRawFrame>;

/// 由传感器模型生成、可在 availableTime 释放给正式运行时的观测。真值不进入 payload。
struct SimulatedEvent {
    RuntimeTime availableTime{};
    SimulationPayload payload;
};

}  // namespace boomBirds
