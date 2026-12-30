#include "simulation/SimulationSensorSuite.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

constexpr char kDefaultCalibrationVersion[] = "simulated_tmf8829";

/// 序列号规则：调用方给出递增的 sequence 时沿用；为 0 或回退时用各流内部计数器继续递增。
std::uint64_t nextStreamSequence(std::uint64_t& counter, std::uint64_t requested) {
    if (requested != 0 && requested > counter) {
        counter = requested;
    } else {
        ++counter;
    }
    return counter;
}

}  // namespace

SimulationSensorSuite::SimulationSensorSuite(const config::ApplicationConfig& appConfig,
                                             const SimulationConfig& simulation,
                                             const SimulationWorld& world)
    : appConfig_(appConfig),
      simulation_(simulation),
      world_(world),
      tmfModel_(appConfig_.sensor.tmf,
                appConfig_.sensor.tofMount.offsetBodyFluM.value_or(Vec3::Zero()),
                world_,
                simulation_),
      navRng_(simulation_.seed) {
    const auto fail = [](const std::string& detail) {
        throw std::invalid_argument("SimulationSensorSuite: " + detail);
    };
    if (!std::isfinite(simulation_.navPositionSigmaM) || simulation_.navPositionSigmaM < 0.0) {
        fail("navPositionSigmaM must be finite and non-negative");
    }
    if (!std::isfinite(simulation_.navVelocitySigmaMps) || simulation_.navVelocitySigmaMps < 0.0) {
        fail("navVelocitySigmaMps must be finite and non-negative");
    }
    if (!std::isfinite(simulation_.navYawSigmaRad) || simulation_.navYawSigmaRad < 0.0) {
        fail("navYawSigmaRad must be finite and non-negative");
    }
    if (simulation_.telemetryLatency < ZERO_DURATION) {
        fail("telemetryLatency must be non-negative");
    }
    if (simulation_.tmfLatency < ZERO_DURATION) {
        fail("tmfLatency must be non-negative");
    }
    if (!std::isfinite(simulation_.tmfJitterMs) || simulation_.tmfJitterMs < 0.0) {
        fail("tmfJitterMs must be finite and non-negative");
    }
    if (!std::isfinite(simulation_.tmfDropoutProbability) || simulation_.tmfDropoutProbability < 0.0 ||
        simulation_.tmfDropoutProbability > 1.0) {
        fail("tmfDropoutProbability must be finite and in [0, 1]");
    }
}

std::vector<SimulatedEvent> SimulationSensorSuite::sampleTelemetryAndNavigation(const TruthState& truth,
                                                                               RuntimeTime sampleTime,
                                                                               std::uint64_t sequence) {
    const std::uint64_t telemetrySequence = nextStreamSequence(telemetrySequence_, sequence);
    const std::uint64_t navigationSequence = nextStreamSequence(navigationSequence_, sequence);
    const RuntimeTime availableTime = sampleTime + simulation_.telemetryLatency;

    VehicleTelemetry telemetry;
    telemetry.header.sampleTime = sampleTime;
    telemetry.header.receiveTime = availableTime;
    telemetry.header.publishTime = availableTime;
    telemetry.header.sequence = telemetrySequence;
    telemetry.header.sourceId = 0;
    telemetry.header.epoch = truth.restartEpoch;
    telemetry.header.sessionId = 0;
    telemetry.header.valid = true;
    telemetry.attitudeBodyFluToWorldEnu = truth.attitudeBodyFluToWorldEnu;
    telemetry.linkConnected = true;
    telemetry.armed = truth.armed;
    telemetry.offboard = truth.offboard;
    telemetry.landedKnown = true;
    telemetry.landed = truth.landed;
    telemetry.px4VelocityEstimateValid = true;
    telemetry.px4VelocityNedMps = enuToNedVector(truth.velocityEnuMps);
    telemetry.px4RestartEpoch = truth.restartEpoch;
    telemetry.frameResetEpoch = truth.frameResetEpoch;

    Vec3 position = truth.positionEnuM;
    Vec3 velocity = truth.velocityEnuMps;
    double yaw = truth.yawEnuRad;
    if (simulation_.noiseEnabled) {
        std::normal_distribution<double> unitNormal(0.0, 1.0);
        position.x() += unitNormal(navRng_) * simulation_.navPositionSigmaM;
        position.y() += unitNormal(navRng_) * simulation_.navPositionSigmaM;
        position.z() += unitNormal(navRng_) * simulation_.navPositionSigmaM;
        velocity.x() += unitNormal(navRng_) * simulation_.navVelocitySigmaMps;
        velocity.y() += unitNormal(navRng_) * simulation_.navVelocitySigmaMps;
        velocity.z() += unitNormal(navRng_) * simulation_.navVelocitySigmaMps;
        yaw += unitNormal(navRng_) * simulation_.navYawSigmaRad;
    }
    yaw = wrapAngleRad(yaw);

    NavigationState navigation;
    navigation.header.sampleTime = sampleTime;
    navigation.header.receiveTime = availableTime;
    navigation.header.publishTime = availableTime;
    navigation.header.sequence = navigationSequence;
    navigation.header.sourceId = 0;
    navigation.header.epoch = truth.restartEpoch;
    navigation.header.sessionId = 0;
    navigation.header.valid = true;
    navigation.positionEnuM = position;
    navigation.velocityEnuMps = velocity;
    navigation.attitudeBodyFluToWorldEnu = rotationFromYaw(yaw);
    navigation.yawEnuRad = yaw;
    navigation.frameResetEpoch = truth.frameResetEpoch;

    std::vector<SimulatedEvent> events;
    events.reserve(2);
    events.push_back(SimulatedEvent{availableTime, SimulationPayload{telemetry}});
    events.push_back(SimulatedEvent{availableTime, SimulationPayload{navigation}});
    return events;
}

SimulatedEvent SimulationSensorSuite::sampleTmf(const TruthState& truth, RuntimeTime sampleTime,
                                                std::uint64_t sequence) {
    const std::uint64_t tmfSequence = nextStreamSequence(tmfSequence_, sequence);

    Duration delay = simulation_.tmfLatency;
    if (simulation_.tmfJitterMs > 0.0) {
        std::uniform_real_distribution<double> jitterDraw(-simulation_.tmfJitterMs, simulation_.tmfJitterMs);
        const double jitterMs = jitterDraw(navRng_);
        delay += Duration{static_cast<std::int64_t>(std::llround(jitterMs * 1.0e6))};
    }
    if (delay < ZERO_DURATION) {
        // 抖动大于基准延迟时不产生“早于采样时刻可用”的事件。
        delay = ZERO_DURATION;
    }
    const RuntimeTime availableTime = sampleTime + delay;

    TmfRawFrame frame = tmfModel_.sample(truth, sampleTime, tmfSequence);
    frame.header.sampleTime = sampleTime;
    frame.header.receiveTime = availableTime;
    frame.header.publishTime = availableTime;
    frame.header.sequence = tmfSequence;
    frame.header.sourceId = 0;
    frame.header.epoch = truth.restartEpoch;
    frame.header.sessionId = 0;
    frame.header.valid = true;
    frame.sourceKind = TmfSourceKind::Simulated;
    if (!appConfig_.sensor.tofMount.calibrationVersion.empty()) {
        frame.calibrationVersion = appConfig_.sensor.tofMount.calibrationVersion;
    } else if (frame.calibrationVersion.empty()) {
        frame.calibrationVersion = kDefaultCalibrationVersion;
    }
    return SimulatedEvent{availableTime, SimulationPayload{frame}};
}

}  // namespace boomBirds
