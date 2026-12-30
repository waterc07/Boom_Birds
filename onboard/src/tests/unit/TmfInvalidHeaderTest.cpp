#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "config/AlgorithmConfig.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/ForwardGuard.hpp"
#include "perception/tof/Tmf8829Processor.hpp"

namespace {

using namespace boomBirds;

TmfRawFrame makeFrame(bool headerValid, bool noReturnConfirmed) {
    config::TmfConfig tmf;
    tmf.zonesPerSide = 32;
    TmfRawFrame frame;
    frame.header.valid = headerValid;
    frame.header.sampleTime = RuntimeTime::fromSeconds(1.0);
    frame.header.receiveTime = RuntimeTime::fromSeconds(1.0);
    frame.header.publishTime = RuntimeTime::fromSeconds(1.0);
    frame.header.epoch = 1;
    frame.zonesPerSide = 32;
    frame.encoding = TmfEncoding::SlantMillimeters;
    frame.encodedValues.assign(32 * 32, 0.0f);
    frame.zoneValidMask.assign(32 * 32, 1);
    frame.noReturnConfirmed = noReturnConfirmed;
    return frame;
}

TEST(TmfInvalidHeaderTest, InvalidHeaderIsNeverTreatedAsNoTargetOrClear) {
    config::TmfConfig tmfConfig;
    tmfConfig.zonesPerSide = 32;
    Tmf8829Processor processor(tmfConfig);
    TmfRawFrame raw = makeFrame(false, true);
    const TmfObservation observation = processor.process(raw);
    EXPECT_FALSE(observation.header.valid);
    EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
    EXPECT_EQ(observation.validZoneCount, 0U);
    EXPECT_EQ(observation.noTargetZoneCount, 0U);
    EXPECT_EQ(observation.invalidZoneCount, 32U * 32U);
    const RuntimeTime now = RuntimeTime::fromSeconds(1.05);
    EXPECT_EQ(classifyTmfInput(observation, true, now, milliseconds(200)), TmfInputState::InvalidMeasurement);
    EXPECT_EQ(classifyTmfInput(observation, false, now, milliseconds(200)), TmfInputState::InvalidMeasurement);

    NavigationState nav;
    nav.header.valid = true;
    nav.header.sampleTime = now;
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = now;
    MissionReference ref;
    ref.header.valid = true;
    ref.targetPositionEnuM = Vec3{2.0, 0.0, 0.0};
    config::ForwardGuardConfig guardConfig;
    ForwardGuard guard(guardConfig, Tmf8829Geometry(tmfConfig, Vec3::Zero()));
    const ForwardGuardResult result = guard.evaluate(observation, nav, telemetry, ref, now, true);
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.reason, "invalid_header");
}

TEST(TmfInvalidHeaderTest, ValidEmptyFrameStillClassifiesAsConfirmedNoTarget) {
    config::TmfConfig tmfConfig;
    tmfConfig.zonesPerSide = 32;
    Tmf8829Processor processor(tmfConfig);
    TmfRawFrame raw = makeFrame(true, true);
    const TmfObservation observation = processor.process(raw);
    EXPECT_TRUE(observation.header.valid);
    EXPECT_EQ(observation.status, TmfFrameStatus::ConfirmedNoTarget);
    const RuntimeTime now = RuntimeTime::fromSeconds(1.05);
    EXPECT_EQ(classifyTmfInput(observation, true, now, milliseconds(200)), TmfInputState::ConfirmedNoTarget);
    NavigationState nav;
    nav.header.valid = true;
    nav.header.sampleTime = now;
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = now;
    MissionReference ref;
    ref.header.valid = true;
    ref.targetPositionEnuM = Vec3{2.0, 0.0, 0.0};
    config::ForwardGuardConfig guardConfig;
    ForwardGuard guard(guardConfig, Tmf8829Geometry(tmfConfig, Vec3::Zero()));
    const ForwardGuardResult result = guard.evaluate(observation, nav, telemetry, ref, now, true);
    EXPECT_EQ(result.status, ForwardGuardStatus::NoTarget);
}

}  // namespace
