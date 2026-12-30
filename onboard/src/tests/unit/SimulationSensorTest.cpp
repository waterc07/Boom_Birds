#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/ApplicationConfig.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"
#include "simulation/SimulationSensorSuite.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/SimulationWorld.hpp"
#include "simulation/Tmf8829SensorModel.hpp"

namespace boomBirds {
namespace {

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

TruthState makeTruth(const Vec3& position, double yawRad = 0.0) {
    TruthState truth;
    truth.time = at(0.0);
    truth.positionEnuM = position;
    truth.velocityEnuMps = Vec3::Zero();
    truth.yawEnuRad = yawRad;
    truth.attitudeBodyFluToWorldEnu = rotationFromYaw(yawRad);
    truth.armed = true;
    truth.offboard = true;
    truth.landed = false;
    truth.restartEpoch = 1;
    truth.frameResetEpoch = 0;
    return truth;
}

config::TmfConfig makeTmfConfig(std::uint8_t zones, TmfEncoding encoding,
                                double maxRange32 = 2.3, double maxRange16 = 5.0) {
    config::TmfConfig config;
    config.zonesPerSide = zones;
    config.encoding = encoding;
    config.fovDiagonalDeg = 80.0;
    config.aspectRatio = 4.0 / 3.0;
    config.maxSlantRangeM = maxRange32;
    config.maxSlantRange16M = maxRange16;
    return config;
}

SimulationConfig makeSimConfig() {
    SimulationConfig simulation;
    simulation.seed = 27;
    simulation.noiseEnabled = false;
    simulation.tmfDropoutProbability = 0.0;
    simulation.tmfJitterMs = 0.0;
    return simulation;
}

config::ApplicationConfig makeAppConfig(std::uint8_t zones, TmfEncoding encoding, const Vec3& offset = Vec3::Zero(),
                                        const std::string& calibrationVersion = "unit-test-cal") {
    config::ApplicationConfig app;
    app.sensor.tmf = makeTmfConfig(zones, encoding);
    app.sensor.tofMount.offsetBodyFluM = offset;
    app.sensor.tofMount.calibrationVersion = calibrationVersion;
    app.sensor.tofMount.provenance = "simulation_configured";
    return app;
}

AxisAlignedBox frontWall(double frontX, double centerZ = 0.5) {
    return AxisAlignedBox{Vec3{frontX + 0.01, 0.0, centerZ}, Vec3{0.02, 10.0, 10.0}};
}

AxisAlignedBox sideWall(double frontY, double centerZ = 0.5) {
    return AxisAlignedBox{Vec3{0.0, frontY + 0.01, centerZ}, Vec3{6.0, 0.02, 10.0}};
}

float expectedMillimeters(double meters) {
    const long long millimeters = static_cast<long long>(std::llround(meters * 1000.0));
    return static_cast<float>(std::clamp<long long>(millimeters, 1, 65534));
}

}  // namespace

// ============================================================================
// Tmf8829SensorModel
// ============================================================================

TEST(Tmf8829SensorModelTest, EmptyWorldHasNoReturnForAllZonesAndEncodingsIgnoringGround) {
    const SimulationWorld world(0.0, {});
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        for (const TmfEncoding encoding :
             {TmfEncoding::SlantMillimeters, TmfEncoding::AxialMillimeters, TmfEncoding::AxialMeters}) {
            const config::TmfConfig tmfConfig = makeTmfConfig(zones, encoding);
            const SimulationConfig simConfig = makeSimConfig();
            Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
            // 相机贴近地面：TMF 仿真模型只对障碍盒体求交，不把近地地面回波当障碍。
            const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.019});
            const TmfRawFrame frame = model.sample(truth, at(1.0), 7);
            const std::size_t zoneCount = static_cast<std::size_t>(zones) * zones;

            EXPECT_EQ(frame.zonesPerSide, zones);
            EXPECT_EQ(frame.encoding, encoding);
            EXPECT_EQ(frame.sourceKind, TmfSourceKind::Simulated);
            EXPECT_EQ(frame.calibrationVersion, "simulated_tmf8829");
            EXPECT_EQ(frame.header.sampleTime.nanoseconds(), at(1.0).nanoseconds());
            EXPECT_EQ(frame.header.receiveTime.nanoseconds(), at(1.0).nanoseconds());
            EXPECT_EQ(frame.header.publishTime.nanoseconds(), at(1.0).nanoseconds());
            EXPECT_EQ(frame.header.sequence, 7u);
            EXPECT_TRUE(frame.header.valid);
            EXPECT_EQ(frame.header.epoch, truth.restartEpoch);
            ASSERT_EQ(frame.encodedValues.size(), zoneCount);
            ASSERT_EQ(frame.zoneValidMask.size(), zoneCount);
            EXPECT_TRUE(frame.noReturnConfirmed);
            for (std::size_t index = 0; index < zoneCount; ++index) {
                EXPECT_EQ(frame.encodedValues[index], 0.0f) << "zone " << index << " encoding " << toString(encoding);
                EXPECT_EQ(frame.zoneValidMask[index], 1u) << "zone " << index;
            }
            // 经正式解码器应得到 ConfirmedNoTarget（0 表示无回波，noReturnConfirmed 为 true）。
            const Tmf8829Processor processor(tmfConfig);
            const TmfObservation observation = processor.process(frame);
            EXPECT_EQ(observation.status, TmfFrameStatus::ConfirmedNoTarget);
            EXPECT_EQ(observation.validZoneCount, 0u);
            EXPECT_EQ(observation.invalidZoneCount, 0u);
            EXPECT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(zoneCount));
        }
    }
}

TEST(Tmf8829SensorModelTest, FrontWallEncodesSlantAxialAndMetersConsistently) {
    const SimulationWorld world(0.0, {frontWall(1.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    const Vec3 eye = truth.positionEnuM;
    for (const TmfEncoding encoding :
         {TmfEncoding::SlantMillimeters, TmfEncoding::AxialMillimeters, TmfEncoding::AxialMeters}) {
        const config::TmfConfig tmfConfig = makeTmfConfig(32, encoding);
        const SimulationConfig simConfig = makeSimConfig();
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
        const TmfRawFrame frame = model.sample(truth, at(2.0), 11);
        const Tmf8829Geometry geometry(tmfConfig);
        const std::vector<Vec3>& unitRays = geometry.unitRays();
        const std::vector<double>& axialFactors = geometry.axialFactor();
        ASSERT_EQ(frame.encodedValues.size(), 1024u);
        ASSERT_EQ(frame.zoneValidMask.size(), 1024u);
        // 全墙命中且无丢区：noReturnConfirmed 表示“零值区已确认无回波”，无零值区时为 true。
        EXPECT_TRUE(frame.noReturnConfirmed);
        for (std::size_t index = 0; index < frame.encodedValues.size(); ++index) {
            EXPECT_EQ(frame.zoneValidMask[index], 1u);
            const Vec3 ray = truth.attitudeBodyFluToWorldEnu.toRotationMatrix() * unitRays[index];
            const double slant = world.traceSlantDistanceMBoxesOnly(eye, ray);
            ASSERT_TRUE(std::isfinite(slant));
            ASSERT_LE(slant, tmfConfig.maxSlantRangeM);
            if (encoding == TmfEncoding::SlantMillimeters) {
                EXPECT_FLOAT_EQ(frame.encodedValues[index], expectedMillimeters(slant)) << "zone " << index;
            } else if (encoding == TmfEncoding::AxialMillimeters) {
                // 墙前表面 x=1.0：所有命中区的前轴深度均为 1.0 m。
                EXPECT_FLOAT_EQ(frame.encodedValues[index], 1000.0f) << "zone " << index;
                EXPECT_NEAR(slant * axialFactors[index], 1.0, 1e-9);
            } else {
                EXPECT_NEAR(frame.encodedValues[index], 1.0f, 1e-5f) << "zone " << index;
            }
        }
        const Tmf8829Processor processor(tmfConfig);
        const TmfObservation observation = processor.process(frame);
        EXPECT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(observation.validZoneCount, 1024u);
        EXPECT_EQ(observation.invalidZoneCount, 0u);
        for (std::size_t index = 0; index < observation.axialDepthM.size(); ++index) {
            EXPECT_NEAR(observation.axialDepthM[index], 1.0f, 0.002f) << "zone " << index;
        }
    }
}

TEST(Tmf8829SensorModelTest, AppliesMountOffsetAndBodyYawToRays) {
    // 安装偏移 +x 0.05 m：墙在 x=1.0，命中区前轴深度应为 0.95 m。
    {
        const SimulationWorld world(0.0, {frontWall(1.0)});
        const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::AxialMillimeters);
        const SimulationConfig simConfig = makeSimConfig();
        Tmf8829SensorModel model(tmfConfig, Vec3{0.05, 0.0, 0.0}, world, simConfig);
        const TmfRawFrame frame = model.sample(makeTruth(Vec3{0.0, 0.0, 0.5}), at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 256u);
        EXPECT_TRUE(frame.noReturnConfirmed);
        for (const float value : frame.encodedValues) {
            EXPECT_FLOAT_EQ(value, 950.0f);
        }
    }
    // 机头偏航 +90°：FLU +x 指向 ENU +y，应命中 +y 方向的墙；yaw=0 时同场景无回波。
    {
        const SimulationWorld world(0.0, {sideWall(2.0)});
        const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::AxialMillimeters);
        const SimulationConfig simConfig = makeSimConfig();
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
        const TmfRawFrame rotated = model.sample(makeTruth(Vec3{0.0, 0.0, 0.5}, kPi * 0.5), at(0.0), 1);
        ASSERT_EQ(rotated.encodedValues.size(), 256u);
        EXPECT_TRUE(rotated.noReturnConfirmed);
        for (const float value : rotated.encodedValues) {
            EXPECT_FLOAT_EQ(value, 2000.0f);
        }
        const TmfRawFrame unrotated = model.sample(makeTruth(Vec3{0.0, 0.0, 0.5}, 0.0), at(0.02), 2);
        EXPECT_TRUE(unrotated.noReturnConfirmed);
        for (const float value : unrotated.encodedValues) {
            EXPECT_EQ(value, 0.0f);
        }
        for (const std::uint8_t bit : unrotated.zoneValidMask) {
            EXPECT_EQ(bit, 1u);
        }
    }
}

TEST(Tmf8829SensorModelTest, SelectsRangeLimitByZoneCount) {
    const SimulationWorld world(0.0, {frontWall(3.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    // 16x16 使用 maxSlantRange16M=5.0：3 m 处墙可见。
    {
        const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::SlantMillimeters, 2.3, 5.0);
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, makeSimConfig());
        const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 256u);
        EXPECT_TRUE(frame.noReturnConfirmed);
        for (const float value : frame.encodedValues) {
            EXPECT_GT(value, 2900.0f);
            EXPECT_LT(value, 3900.0f);
        }
    }
    // 32x32 使用 maxSlantRangeM=2.3：同一 3 m 墙超量程，全部 0 且确认无目标。
    {
        const config::TmfConfig tmfConfig = makeTmfConfig(32, TmfEncoding::SlantMillimeters, 2.3, 5.0);
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, makeSimConfig());
        const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 1024u);
        EXPECT_TRUE(frame.noReturnConfirmed);
        for (const float value : frame.encodedValues) {
            EXPECT_EQ(value, 0.0f);
        }
        for (const std::uint8_t bit : frame.zoneValidMask) {
            EXPECT_EQ(bit, 1u);
        }
    }
    // 16x16 同样超量程（墙在 6 m > 5 m）：全部 0 且确认无目标。
    {
        const SimulationWorld farWorld(0.0, {frontWall(6.0)});
        const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::AxialMeters, 2.3, 5.0);
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), farWorld, makeSimConfig());
        const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
        EXPECT_TRUE(frame.noReturnConfirmed);
        for (const float value : frame.encodedValues) {
            EXPECT_EQ(value, 0.0f);
        }
    }
}

TEST(Tmf8829SensorModelTest, FullDropoutMarksAllZonesInvalidAndNeverConfirmsNoReturn) {
    const SimulationWorld world(0.0, {frontWall(1.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    for (const TmfEncoding encoding : {TmfEncoding::SlantMillimeters, TmfEncoding::AxialMeters}) {
        const config::TmfConfig tmfConfig = makeTmfConfig(32, encoding);
        SimulationConfig simConfig = makeSimConfig();
        simConfig.tmfDropoutProbability = 1.0;
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
        const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 1024u);
        ASSERT_EQ(frame.zoneValidMask.size(), 1024u);
        EXPECT_FALSE(frame.noReturnConfirmed);
        for (std::size_t index = 0; index < 1024u; ++index) {
            EXPECT_EQ(frame.zoneValidMask[index], 0u);
            if (encoding == TmfEncoding::SlantMillimeters) {
                EXPECT_EQ(frame.encodedValues[index], 65535.0f);
            } else {
                EXPECT_TRUE(std::isnan(frame.encodedValues[index]));
            }
        }
        const Tmf8829Processor processor(tmfConfig);
        const TmfObservation observation = processor.process(frame);
        EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(observation.invalidZoneCount, 1024u);
        EXPECT_EQ(observation.validZoneCount, 0u);
    }
}

TEST(Tmf8829SensorModelTest, MixedDropoutMarksOnlyDroppedZonesAndDoesNotConfirmNoReturn) {
    // 有墙 + 25% 丢区：未丢区命中，丢区 65535 + mask=0。
    {
        const SimulationWorld world(0.0, {frontWall(1.0)});
        const config::TmfConfig tmfConfig = makeTmfConfig(32, TmfEncoding::SlantMillimeters);
        SimulationConfig simConfig = makeSimConfig();
        simConfig.seed = 5;
        simConfig.tmfDropoutProbability = 0.25;
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
        const TmfRawFrame frame = model.sample(makeTruth(Vec3{0.0, 0.0, 0.5}), at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 1024u);
        ASSERT_EQ(frame.zoneValidMask.size(), 1024u);
        EXPECT_FALSE(frame.noReturnConfirmed);
        std::size_t dropped = 0;
        std::size_t hits = 0;
        for (std::size_t index = 0; index < 1024u; ++index) {
            if (frame.zoneValidMask[index] == 0u) {
                ++dropped;
                EXPECT_EQ(frame.encodedValues[index], 65535.0f);
            } else {
                ++hits;
                EXPECT_NE(frame.encodedValues[index], 65535.0f);
                EXPECT_GT(frame.encodedValues[index], 0.0f);
                const Tmf8829Geometry geometry(tmfConfig);
                const Vec3 ray = geometry.unitRays()[index];
                const double slant = world.traceSlantDistanceMBoxesOnly(Vec3{0.0, 0.0, 0.5}, ray);
                EXPECT_FLOAT_EQ(frame.encodedValues[index], expectedMillimeters(slant)) << "zone " << index;
            }
        }
        EXPECT_GT(dropped, 0u);
        EXPECT_GT(hits, 0u);
        EXPECT_EQ(dropped + hits, 1024u);
        const Tmf8829Processor processor(tmfConfig);
        const TmfObservation observation = processor.process(frame);
        EXPECT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(observation.invalidZoneCount, static_cast<std::uint32_t>(dropped));
        EXPECT_EQ(observation.validZoneCount, static_cast<std::uint32_t>(hits));
    }
    // 无墙 + 50% 丢区：未丢区 0（无回波），丢区 65535 + mask=0；因有丢区不得确认无目标。
    {
        const SimulationWorld world(0.0, {});
        const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::SlantMillimeters);
        SimulationConfig simConfig = makeSimConfig();
        simConfig.seed = 9;
        simConfig.tmfDropoutProbability = 0.5;
        Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
        const TmfRawFrame frame = model.sample(makeTruth(Vec3{0.0, 0.0, 0.02}), at(0.0), 1);
        ASSERT_EQ(frame.encodedValues.size(), 256u);
        EXPECT_FALSE(frame.noReturnConfirmed);
        std::size_t dropped = 0;
        for (std::size_t index = 0; index < 256u; ++index) {
            if (frame.zoneValidMask[index] == 0u) {
                ++dropped;
                EXPECT_EQ(frame.encodedValues[index], 65535.0f);
            } else {
                EXPECT_EQ(frame.encodedValues[index], 0.0f);
            }
        }
        EXPECT_GT(dropped, 0u);
        EXPECT_LT(dropped, 256u);
        const Tmf8829Processor processor(tmfConfig);
        const TmfObservation observation = processor.process(frame);
        EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
    }
}

TEST(Tmf8829SensorModelTest, NoiseSigmaFollowsConfiguredFormula) {
    const SimulationWorld world(0.0, {frontWall(1.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    const config::TmfConfig tmfConfig = makeTmfConfig(32, TmfEncoding::SlantMillimeters);
    SimulationConfig simConfig = makeSimConfig();
    simConfig.noiseEnabled = true;
    simConfig.seed = 27;
    Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
    const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
    const Tmf8829Geometry geometry(tmfConfig);
    const std::vector<Vec3>& unitRays = geometry.unitRays();
    const double sigmaAtOneMeterMm = 15.0 + 15.0 * (1.0 / 2.3);
    double sum = 0.0;
    double sumSquares = 0.0;
    std::size_t nonzero = 0;
    for (std::size_t index = 0; index < 1024u; ++index) {
        ASSERT_EQ(frame.zoneValidMask[index], 1u);
        ASSERT_TRUE(frame.noReturnConfirmed);
        const Vec3 ray = truth.attitudeBodyFluToWorldEnu.toRotationMatrix() * unitRays[index];
        const double slant = world.traceSlantDistanceMBoxesOnly(truth.positionEnuM, ray);
        const double sigmaMm = 15.0 + 15.0 * std::clamp(slant, 0.0, 2.3) / 2.3;
        const double errorMm = static_cast<double>(frame.encodedValues[index]) - slant * 1000.0;
        // 单区误差应在约 ±5 sigma 内（sigma 21.6..23.2 mm）。
        EXPECT_LT(std::abs(errorMm), 6.0 * sigmaAtOneMeterMm + 5.0) << "zone " << index;
        if (std::abs(errorMm) > 0.5) {
            ++nonzero;
        }
        sum += errorMm;
        sumSquares += errorMm * errorMm;
        (void)sigmaMm;
    }
    const double mean = sum / 1024.0;
    const double variance = sumSquares / 1024.0 - mean * mean;
    const double standardDeviation = std::sqrt(variance);
    EXPECT_LT(std::abs(mean), 12.0);
    EXPECT_GT(standardDeviation, 12.0);
    EXPECT_LT(standardDeviation, 35.0);
    EXPECT_GT(nonzero, 1000u);
}

TEST(Tmf8829SensorModelTest, NoiseDisabledProducesExactRoundedValuesAndInvalidTruthIsMasked) {
    const SimulationWorld world(0.0, {frontWall(1.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::SlantMillimeters);
    const SimulationConfig simConfig = makeSimConfig();
    Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
    const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
    const Tmf8829Geometry geometry(tmfConfig);
    for (std::size_t index = 0; index < 256u; ++index) {
        const Vec3 ray = truth.attitudeBodyFluToWorldEnu.toRotationMatrix() * geometry.unitRays()[index];
        const double slant = world.traceSlantDistanceMBoxesOnly(truth.positionEnuM, ray);
        EXPECT_FLOAT_EQ(frame.encodedValues[index], expectedMillimeters(slant));
    }

    TruthState invalid = truth;
    invalid.positionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
    const TmfRawFrame invalidFrame = model.sample(invalid, at(0.1), 2);
    EXPECT_FALSE(invalidFrame.noReturnConfirmed);
    for (std::size_t index = 0; index < 256u; ++index) {
        EXPECT_EQ(invalidFrame.zoneValidMask[index], 0u);
        EXPECT_EQ(invalidFrame.encodedValues[index], 65535.0f);
    }
}

TEST(Tmf8829SensorModelTest, RejectsInvalidConfiguration) {
    const SimulationWorld world(0.0, {});
    const config::TmfConfig tmfConfig = makeTmfConfig(16, TmfEncoding::SlantMillimeters);
    for (const double probability : {-0.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        SimulationConfig simConfig = makeSimConfig();
        simConfig.tmfDropoutProbability = probability;
        EXPECT_THROW(Tmf8829SensorModel(tmfConfig, Vec3::Zero(), world, simConfig), std::invalid_argument);
    }
    config::TmfConfig badEncoding = tmfConfig;
    badEncoding.encoding = static_cast<TmfEncoding>(9);
    EXPECT_THROW(Tmf8829SensorModel(badEncoding, Vec3::Zero(), world, makeSimConfig()), std::invalid_argument);
    config::TmfConfig badZones = tmfConfig;
    badZones.zonesPerSide = 20;
    EXPECT_THROW(Tmf8829SensorModel(badZones, Vec3::Zero(), world, makeSimConfig()), std::invalid_argument);
}

// ============================================================================
// SimulationSensorSuite
// ============================================================================

static_assert(std::is_same_v<SimulationPayload, std::variant<VehicleTelemetry, NavigationState, TmfRawFrame>>);
static_assert(!std::is_constructible_v<SimulationPayload, TruthState>);

TEST(SimulationSensorSuiteTest, TelemetryAndNavigationCarryDelaysFlagsAndEpochs) {
    const config::ApplicationConfig appConfig = makeAppConfig(32, TmfEncoding::SlantMillimeters);
    SimulationConfig simConfig = makeSimConfig();
    simConfig.telemetryLatency = milliseconds(20);
    simConfig.tmfLatency = milliseconds(60);
    simConfig.tmfJitterMs = 0.0;
    const SimulationWorld world(0.0, {});
    SimulationSensorSuite suite(appConfig, simConfig, world);

    TruthState truth = makeTruth(Vec3{1.0, 2.0, 0.5}, 0.4);
    truth.time = at(1.0);
    truth.velocityEnuMps = Vec3{0.1, -0.2, 0.3};
    truth.armed = true;
    truth.offboard = true;
    truth.landed = false;
    truth.restartEpoch = 7;
    truth.frameResetEpoch = 3;
    const RuntimeTime sampleTime = at(1.0);
    const RuntimeTime expectedAvailable = sampleTime + milliseconds(20);

    const std::vector<SimulatedEvent> events = suite.sampleTelemetryAndNavigation(truth, sampleTime, 11);
    ASSERT_EQ(events.size(), 2u);
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(events[0].payload));
    ASSERT_TRUE(std::holds_alternative<NavigationState>(events[1].payload));
    const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(events[0].payload);
    const NavigationState& navigation = std::get<NavigationState>(events[1].payload);

    EXPECT_EQ(events[0].availableTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(events[1].availableTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(telemetry.header.sampleTime.nanoseconds(), sampleTime.nanoseconds());
    EXPECT_EQ(telemetry.header.receiveTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(telemetry.header.publishTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(telemetry.header.sequence, 11u);
    EXPECT_EQ(telemetry.header.epoch, 7u);
    EXPECT_TRUE(telemetry.header.valid);
    EXPECT_NEAR(telemetry.attitudeBodyFluToWorldEnu.w(), truth.attitudeBodyFluToWorldEnu.w(), 1e-12);
    EXPECT_NEAR(telemetry.attitudeBodyFluToWorldEnu.z(), truth.attitudeBodyFluToWorldEnu.z(), 1e-12);
    EXPECT_TRUE(telemetry.linkConnected);
    EXPECT_TRUE(telemetry.armed);
    EXPECT_TRUE(telemetry.offboard);
    EXPECT_TRUE(telemetry.landedKnown);
    EXPECT_FALSE(telemetry.landed);
    EXPECT_TRUE(telemetry.px4VelocityEstimateValid);
    // F-04：仿真 PX4 速度估计 = 真值 ENU 速度转 NED（无噪声、独立于 VIO 噪声）。
    EXPECT_TRUE(telemetry.px4VelocityNedMps.isApprox(enuToNedVector(truth.velocityEnuMps)));
    EXPECT_EQ(telemetry.px4RestartEpoch, 7u);
    EXPECT_EQ(telemetry.frameResetEpoch, 3u);

    EXPECT_EQ(navigation.header.sampleTime.nanoseconds(), sampleTime.nanoseconds());
    EXPECT_EQ(navigation.header.receiveTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(navigation.header.publishTime.nanoseconds(), expectedAvailable.nanoseconds());
    EXPECT_EQ(navigation.header.sequence, 11u);
    EXPECT_EQ(navigation.header.epoch, 7u);
    EXPECT_TRUE(navigation.header.valid);
    EXPECT_DOUBLE_EQ(navigation.positionEnuM.x(), 1.0);
    EXPECT_DOUBLE_EQ(navigation.positionEnuM.y(), 2.0);
    EXPECT_DOUBLE_EQ(navigation.positionEnuM.z(), 0.5);
    EXPECT_DOUBLE_EQ(navigation.velocityEnuMps.x(), 0.1);
    EXPECT_DOUBLE_EQ(navigation.velocityEnuMps.y(), -0.2);
    EXPECT_DOUBLE_EQ(navigation.velocityEnuMps.z(), 0.3);
    EXPECT_NEAR(navigation.yawEnuRad, 0.4, 1e-12);
    EXPECT_NEAR(yawFromRotation(navigation.attitudeBodyFluToWorldEnu), 0.4, 1e-12);
    EXPECT_EQ(navigation.frameResetEpoch, 3u);

    // 序列号：传入递增 sequence 时沿用；传入 0 时内部计数器继续递增。
    const std::vector<SimulatedEvent> second = suite.sampleTelemetryAndNavigation(truth, at(1.02), 12);
    ASSERT_EQ(second.size(), 2u);
    EXPECT_EQ(std::get<VehicleTelemetry>(second[0].payload).header.sequence, 12u);
    EXPECT_EQ(std::get<NavigationState>(second[1].payload).header.sequence, 12u);
    const std::vector<SimulatedEvent> third = suite.sampleTelemetryAndNavigation(truth, at(1.04), 0);
    EXPECT_EQ(std::get<VehicleTelemetry>(third[0].payload).header.sequence, 13u);
    EXPECT_EQ(std::get<NavigationState>(third[1].payload).header.sequence, 13u);

    // TMF：model 结果 + 套件延迟/接收时间与标定版本覆盖。
    const SimulatedEvent tmfEvent = suite.sampleTmf(truth, at(1.0), 5);
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(tmfEvent.payload));
    const TmfRawFrame& tmf = std::get<TmfRawFrame>(tmfEvent.payload);
    EXPECT_EQ(tmfEvent.availableTime.nanoseconds(), (at(1.0) + milliseconds(60)).nanoseconds());
    EXPECT_EQ(tmf.header.sampleTime.nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(tmf.header.receiveTime.nanoseconds(), tmfEvent.availableTime.nanoseconds());
    EXPECT_EQ(tmf.header.publishTime.nanoseconds(), tmfEvent.availableTime.nanoseconds());
    EXPECT_EQ(tmf.header.sequence, 5u);
    EXPECT_EQ(tmf.header.epoch, 7u);
    EXPECT_TRUE(tmf.header.valid);
    EXPECT_EQ(tmf.zonesPerSide, 32u);
    EXPECT_EQ(tmf.encoding, TmfEncoding::SlantMillimeters);
    EXPECT_EQ(tmf.sourceKind, TmfSourceKind::Simulated);
    EXPECT_EQ(tmf.calibrationVersion, "unit-test-cal");
    EXPECT_EQ(tmf.encodedValues.size(), 1024u);
    EXPECT_EQ(tmf.zoneValidMask.size(), 1024u);
    EXPECT_TRUE(tmf.noReturnConfirmed);
    for (const float value : tmf.encodedValues) {
        EXPECT_EQ(value, 0.0f);
    }
    const SimulatedEvent tmfSecond = suite.sampleTmf(truth, at(1.02), 0);
    EXPECT_EQ(std::get<TmfRawFrame>(tmfSecond.payload).header.sequence, 6u);
    const SimulatedEvent tmfThird = suite.sampleTmf(truth, at(1.04), 20);
    EXPECT_EQ(std::get<TmfRawFrame>(tmfThird.payload).header.sequence, 20u);
}

TEST(SimulationSensorSuiteTest, NavNoiseIsGaussianAndTelemetryAttitudeStaysTruth) {
    const config::ApplicationConfig appConfig = makeAppConfig(16, TmfEncoding::SlantMillimeters);
    SimulationConfig simConfig = makeSimConfig();
    simConfig.noiseEnabled = true;
    simConfig.seed = 27;
    simConfig.navPositionSigmaM = 0.05;
    simConfig.navVelocitySigmaMps = 0.02;
    simConfig.navYawSigmaRad = 0.03;
    simConfig.telemetryLatency = milliseconds(20);
    const SimulationWorld world(0.0, {});
    SimulationSensorSuite suite(appConfig, simConfig, world);
    const TruthState truth = makeTruth(Vec3{1.0, 2.0, 0.5}, 0.0);
    double positionSumSquares = 0.0;
    double velocitySumSquares = 0.0;
    double yawSumSquares = 0.0;
    std::size_t nonzeroPosition = 0;
    std::size_t nonzeroYaw = 0;
    constexpr int kSamples = 200;
    for (int i = 0; i < kSamples; ++i) {
        const std::vector<SimulatedEvent> events =
            suite.sampleTelemetryAndNavigation(truth, at(0.02 * static_cast<double>(i)), static_cast<std::uint64_t>(i + 1));
        const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(events[0].payload);
        const NavigationState& navigation = std::get<NavigationState>(events[1].payload);
        // telemetry 姿态保持 truth，不注入噪声。
        EXPECT_DOUBLE_EQ(telemetry.attitudeBodyFluToWorldEnu.w(), 1.0);
        EXPECT_DOUBLE_EQ(telemetry.attitudeBodyFluToWorldEnu.z(), 0.0);
        const Vec3 positionError = navigation.positionEnuM - truth.positionEnuM;
        const Vec3 velocityError = navigation.velocityEnuMps - truth.velocityEnuMps;
        const double yawError = wrapAngleRad(navigation.yawEnuRad - truth.yawEnuRad);
        EXPECT_LT(std::abs(positionError.x()), 0.35);
        EXPECT_LT(std::abs(positionError.y()), 0.35);
        EXPECT_LT(std::abs(positionError.z()), 0.35);
        EXPECT_NEAR(navigation.attitudeBodyFluToWorldEnu.norm(), 1.0, 1e-9);
        EXPECT_NEAR(yawFromRotation(navigation.attitudeBodyFluToWorldEnu), navigation.yawEnuRad, 1e-9);
        positionSumSquares += positionError.squaredNorm();
        velocitySumSquares += velocityError.squaredNorm();
        yawSumSquares += yawError * yawError;
        if (positionError.norm() > 1e-6) {
            ++nonzeroPosition;
        }
        if (std::abs(yawError) > 1e-9) {
            ++nonzeroYaw;
        }
    }
    // 每轴方差：位置 0.05^2（3 轴合计 0.0025*3）；速度 0.02^2；yaw 0.03^2。
    const double positionStd = std::sqrt(positionSumSquares / static_cast<double>(kSamples) / 3.0);
    const double velocityStd = std::sqrt(velocitySumSquares / static_cast<double>(kSamples) / 3.0);
    const double yawStd = std::sqrt(yawSumSquares / static_cast<double>(kSamples));
    EXPECT_NEAR(positionStd, 0.05, 0.02);
    EXPECT_NEAR(velocityStd, 0.02, 0.008);
    EXPECT_NEAR(yawStd, 0.03, 0.012);
    EXPECT_GT(nonzeroPosition, 150u);
    EXPECT_GT(nonzeroYaw, 100u);
}

TEST(SimulationSensorSuiteTest, TmfJitterStaysWithinLatencyBoundsAndNeverPrecedesSampleTime) {
    const config::ApplicationConfig appConfig = makeAppConfig(16, TmfEncoding::SlantMillimeters);
    SimulationConfig simConfig = makeSimConfig();
    simConfig.seed = 27;
    simConfig.noiseEnabled = false;
    simConfig.tmfLatency = milliseconds(60);
    simConfig.tmfJitterMs = 10.0;
    const SimulationWorld world(0.0, {});
    SimulationSensorSuite suite(appConfig, simConfig, world);
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    const RuntimeTime sampleTime = at(2.0);
    bool sawBelow = false;
    bool sawAbove = false;
    for (int i = 0; i < 100; ++i) {
        const SimulatedEvent event = suite.sampleTmf(truth, sampleTime, static_cast<std::uint64_t>(i + 1));
        const std::int64_t delayNs = (event.availableTime - sampleTime).count();
        EXPECT_GE(delayNs, milliseconds(50).count());
        EXPECT_LE(delayNs, milliseconds(70).count());
        const TmfRawFrame& frame = std::get<TmfRawFrame>(event.payload);
        EXPECT_EQ(frame.header.sampleTime.nanoseconds(), sampleTime.nanoseconds());
        EXPECT_EQ(frame.header.receiveTime.nanoseconds(), event.availableTime.nanoseconds());
        EXPECT_EQ(frame.header.publishTime.nanoseconds(), event.availableTime.nanoseconds());
        if (delayNs < milliseconds(60).count()) {
            sawBelow = true;
        }
        if (delayNs > milliseconds(60).count()) {
            sawAbove = true;
        }
    }
    EXPECT_TRUE(sawBelow);
    EXPECT_TRUE(sawAbove);

    // 抖动大于基准延迟时，可用时间不早于采样时刻。
    SimulationConfig smallLatency = simConfig;
    smallLatency.tmfLatency = milliseconds(4);
    smallLatency.tmfJitterMs = 10.0;
    SimulationSensorSuite smallSuite(appConfig, smallLatency, world);
    for (int i = 0; i < 100; ++i) {
        const SimulatedEvent event = smallSuite.sampleTmf(truth, sampleTime, static_cast<std::uint64_t>(i + 1));
        const std::int64_t delayNs = (event.availableTime - sampleTime).count();
        EXPECT_GE(delayNs, 0);
        EXPECT_LE(delayNs, milliseconds(14).count());
    }
}

TEST(SimulationSensorSuiteTest, TmfFrameMatchesStandaloneModelAndUsesConfiguredOffsetAndVersion) {
    const Vec3 offset{0.05, 0.0, 0.0};
    config::ApplicationConfig appConfig = makeAppConfig(16, TmfEncoding::AxialMillimeters, offset, "cal-42");
    SimulationConfig simConfig = makeSimConfig();
    simConfig.tmfLatency = milliseconds(60);
    simConfig.tmfJitterMs = 0.0;
    const SimulationWorld world(0.0, {frontWall(1.0)});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5}, 0.0);
    SimulationSensorSuite suite(appConfig, simConfig, world);
    const SimulatedEvent event = suite.sampleTmf(truth, at(1.0), 3);
    const TmfRawFrame& frame = std::get<TmfRawFrame>(event.payload);
    EXPECT_EQ(frame.calibrationVersion, "cal-42");
    EXPECT_EQ(frame.encodedValues.size(), 256u);
    EXPECT_TRUE(frame.noReturnConfirmed);
    // 偏移 0.05 m 后墙前轴深度为 0.95 m（全部命中区一致）。
    for (const float value : frame.encodedValues) {
        EXPECT_FLOAT_EQ(value, 950.0f);
    }

    // 与直接使用 Tmf8829SensorModel 的结果逐区一致（噪声/丢包关闭时）。
    Tmf8829SensorModel model(appConfig.sensor.tmf, offset, world, simConfig);
    const TmfRawFrame direct = model.sample(truth, at(1.0), 3);
    ASSERT_EQ(direct.encodedValues.size(), frame.encodedValues.size());
    for (std::size_t index = 0; index < frame.encodedValues.size(); ++index) {
        EXPECT_EQ(frame.encodedValues[index], direct.encodedValues[index]) << "zone " << index;
        EXPECT_EQ(frame.zoneValidMask[index], direct.zoneValidMask[index]);
    }
    EXPECT_EQ(frame.noReturnConfirmed, direct.noReturnConfirmed);
    EXPECT_EQ(frame.encoding, direct.encoding);
    EXPECT_EQ(frame.zonesPerSide, direct.zonesPerSide);
    EXPECT_EQ(frame.sourceKind, direct.sourceKind);

    // 未配置 calibrationVersion 时保留模型默认值；未配置 offset 时按零偏移。
    config::ApplicationConfig appWithoutCal = appConfig;
    appWithoutCal.sensor.tofMount.calibrationVersion.clear();
    appWithoutCal.sensor.tofMount.offsetBodyFluM = Vec3::Zero();
    SimulationSensorSuite fallbackSuite(appWithoutCal, simConfig, world);
    const SimulatedEvent fallbackEvent = fallbackSuite.sampleTmf(truth, at(1.0), 1);
    const TmfRawFrame& fallbackFrame = std::get<TmfRawFrame>(fallbackEvent.payload);
    EXPECT_EQ(fallbackFrame.calibrationVersion, "simulated_tmf8829");
    for (const float value : fallbackFrame.encodedValues) {
        EXPECT_FLOAT_EQ(value, 1000.0f);
    }
}

TEST(SimulationSensorSuiteTest, RejectsInvalidNoiseLatencyAndDropoutSettings) {
    const config::ApplicationConfig appConfig = makeAppConfig(16, TmfEncoding::SlantMillimeters);
    const SimulationWorld world(0.0, {});
    const auto expectInvalid = [&appConfig, &world](const SimulationConfig& simConfig) {
        EXPECT_THROW(SimulationSensorSuite(appConfig, simConfig, world), std::invalid_argument);
    };
    {
        SimulationConfig bad = makeSimConfig();
        bad.navPositionSigmaM = -0.1;
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.navVelocitySigmaMps = std::numeric_limits<double>::quiet_NaN();
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.navYawSigmaRad = -1.0;
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.telemetryLatency = milliseconds(-1);
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.tmfLatency = milliseconds(-1);
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.tmfJitterMs = -1.0;
        expectInvalid(bad);
    }
    {
        SimulationConfig bad = makeSimConfig();
        bad.tmfDropoutProbability = 1.5;
        expectInvalid(bad);
    }
}


TEST(Tmf8829SensorModelTest, MixedEchoWithoutDropoutConfirmsZeroZonesForCoverage) {
    // 2026-12-29（G-01）：无丢区的混合命中帧必须把未命中区标为“确认无回波”，
    // 否则 ForwardGuard 的有效覆盖率永远不足，TMF 障碍链路在仿真/实机不可用。
    const SimulationWorld world(0.0, {AxisAlignedBox{Vec3{2.0, 0.0, 0.5}, Vec3{0.4, 0.4, 1.0}}});
    const TruthState truth = makeTruth(Vec3{0.0, 0.0, 0.5});
    const config::TmfConfig tmfConfig = makeTmfConfig(32, TmfEncoding::SlantMillimeters);
    const SimulationConfig simConfig = makeSimConfig();
    Tmf8829SensorModel model(tmfConfig, Vec3::Zero(), world, simConfig);
    const TmfRawFrame frame = model.sample(truth, at(0.0), 1);
    ASSERT_EQ(frame.encodedValues.size(), 1024u);
    EXPECT_TRUE(frame.noReturnConfirmed);
    std::size_t hits = 0;
    std::size_t zeros = 0;
    for (const float value : frame.encodedValues) {
        if (value > 0.0f) {
            ++hits;
        } else {
            ++zeros;
        }
    }
    EXPECT_GT(hits, 0u);
    EXPECT_GT(zeros, 0u);
    const Tmf8829Processor processor(tmfConfig);
    const TmfObservation observation = processor.process(frame);
    ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
    EXPECT_EQ(observation.validZoneCount, static_cast<std::uint32_t>(hits));
    EXPECT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(zeros));
    EXPECT_EQ(observation.invalidZoneCount, 0u);
    EXPECT_EQ(observation.validZoneCount + observation.noTargetZoneCount, 1024u);
}

}  // namespace boomBirds
