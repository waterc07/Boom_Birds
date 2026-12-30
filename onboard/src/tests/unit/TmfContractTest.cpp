// TMF8829 真实输入契约（旧 16UC1 兼容 + tmf8829_v1 原子包）、时序门与 Guard 链路测试（非 ROS）。
//
// 数值容差：axialDepthM 为 float，米制深度/距离断言使用 1e-6 m；其余几何换算在 double 中比较。
// 本测试不启动 ROS、不访问设备；v1 包由测试内编码器按公开契约字节布局构造。
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/AlgorithmConfig.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/ForwardGuard.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"
#include "perception/tof/TmfInputContract.hpp"

using namespace boomBirds;

namespace {

constexpr double kTolM = 1.0e-6;
constexpr std::uint32_t kRosSourceId = 3U;
const RuntimeTime kSampleTime = RuntimeTime::fromSeconds(100.0);
const RuntimeTime kNow = RuntimeTime::fromSeconds(100.0);

config::TmfConfig tmfConfig(std::uint8_t zones) {
    config::TmfConfig config;
    config.zonesPerSide = zones;
    return config;
}

TmfWireContext makeContext(std::uint64_t epoch = 1U, std::uint64_t sessionId = 0U) {
    TmfWireContext context;
    context.sampleTime = kSampleTime;
    context.receiveTime = kNow;
    context.epoch = epoch;
    context.sessionId = sessionId;
    context.sourceId = kRosSourceId;
    return context;
}

void appendU16(std::vector<std::uint8_t>& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

void appendU32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    for (std::size_t byte = 0; byte < 4; ++byte) {
        out.push_back(static_cast<std::uint8_t>((value >> (8U * byte)) & 0xFFU));
    }
}

void appendU64(std::vector<std::uint8_t>& out, std::uint64_t value) {
    for (std::size_t byte = 0; byte < 8; ++byte) {
        out.push_back(static_cast<std::uint8_t>((value >> (8U * byte)) & 0xFFU));
    }
}

void appendF32(std::vector<std::uint8_t>& out, float value) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    appendU32(out, bits);
}

void writeU16At(std::vector<std::uint8_t>& bytes, std::size_t offset, std::uint16_t value) {
    bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
    bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

void writeU32At(std::vector<std::uint8_t>& bytes, std::size_t offset, std::uint32_t value) {
    for (std::size_t byte = 0; byte < 4; ++byte) {
        bytes[offset + byte] = static_cast<std::uint8_t>((value >> (8U * byte)) & 0xFFU);
    }
}

void writeU64At(std::vector<std::uint8_t>& bytes, std::size_t offset, std::uint64_t value) {
    for (std::size_t byte = 0; byte < 8; ++byte) {
        bytes[offset + byte] = static_cast<std::uint8_t>((value >> (8U * byte)) & 0xFFU);
    }
}

struct V1Spec {
    std::uint8_t version{1};
    std::uint8_t encoding{0};  ///< 0=slant_mm, 1=axial_mm, 2=axial_m
    std::uint8_t zones{32};
    std::uint8_t flags{0};
    std::uint32_t rangeMm{2300};
    std::uint64_t sequence{1};
    std::string calibrationVersion{"cal-v1"};
    std::vector<float> values;
    std::vector<std::uint8_t> mask;
};

V1Spec baseV1(std::uint8_t zones = 32, std::uint8_t encodingByte = 0) {
    V1Spec spec;
    spec.zones = zones;
    spec.encoding = encodingByte;
    spec.rangeMm = zones == 16 ? 5000U : 2300U;
    const std::size_t count = static_cast<std::size_t>(zones) * zones;
    spec.values.assign(count, 0.0F);
    spec.mask.assign(count, 1U);
    return spec;
}

std::vector<std::uint8_t> buildV1(const V1Spec& spec) {
    std::vector<std::uint8_t> bytes;
    bytes.insert(bytes.end(), {'T', 'M', 'F', '1'});
    bytes.push_back(spec.version);
    bytes.push_back(spec.encoding);
    bytes.push_back(spec.zones);
    bytes.push_back(spec.flags);
    appendU32(bytes, spec.rangeMm);
    appendU64(bytes, spec.sequence);
    appendU16(bytes, static_cast<std::uint16_t>(spec.calibrationVersion.size()));
    bytes.insert(bytes.end(), spec.calibrationVersion.begin(), spec.calibrationVersion.end());
    for (const float value : spec.values) {
        if (spec.encoding == 0U || spec.encoding == 1U) {
            appendU16(bytes, static_cast<std::uint16_t>(value));
        } else {
            appendF32(bytes, value);
        }
    }
    bytes.insert(bytes.end(), spec.mask.begin(), spec.mask.end());
    return bytes;
}

TmfContractResult decodeV1Bytes(const std::vector<std::uint8_t>& packet, std::uint32_t width,
                                std::uint32_t height, const config::TmfConfig& config,
                                const TmfWireContext& context = makeContext(),
                                const std::string& imageEncoding = "tmf8829_v1",
                                std::uint8_t isBigEndian = 0U, std::uint32_t step = 0U) {
    const std::uint8_t* data = packet.empty() ? nullptr : packet.data();
    return decodeTmfImageV1(data, packet.size(), width, height, step, isBigEndian, imageEncoding,
                            context, config);
}

TmfContractResult decodeV1(const V1Spec& spec, const config::TmfConfig& config,
                           const TmfWireContext& context = makeContext(),
                           std::uint32_t widthOverride = 0U, std::uint32_t heightOverride = 0U) {
    const std::vector<std::uint8_t> packet = buildV1(spec);
    const std::uint32_t width = widthOverride == 0U ? spec.zones : widthOverride;
    const std::uint32_t height = heightOverride == 0U ? spec.zones : heightOverride;
    return decodeV1Bytes(packet, width, height, config, context);
}

std::vector<std::uint8_t> buildLegacyRows(std::uint8_t side, std::uint32_t step, bool setSentinels) {
    const std::size_t rowBytes = static_cast<std::size_t>(side) * 2U;
    const std::size_t stride = step == 0U ? rowBytes : static_cast<std::size_t>(step);
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(side) * stride, 0xAAU);
    for (std::size_t row = 0; row < side; ++row) {
        for (std::size_t col = 0; col < side; ++col) {
            const std::size_t index = row * side + col;
            std::uint16_t raw = static_cast<std::uint16_t>((index * 7U + 3U) % 65536U);
            if (setSentinels) {
                if (index == 1U) {
                    raw = 65535U;
                } else if (index == 2U) {
                    raw = 0U;
                }
            }
            bytes[row * stride + col * 2U] = static_cast<std::uint8_t>(raw & 0xFFU);
            bytes[row * stride + col * 2U + 1U] = static_cast<std::uint8_t>((raw >> 8U) & 0xFFU);
        }
    }
    return bytes;
}

TmfContractResult decodeLegacy(const std::vector<std::uint8_t>& bytes, std::uint32_t width,
                               std::uint32_t height, std::uint32_t step = 0U,
                               std::uint8_t isBigEndian = 0U,
                               const std::string& imageEncoding = "16UC1",
                               const TmfWireContext& context = makeContext(),
                               std::uint64_t sequence = 1U) {
    const std::uint8_t* data = bytes.empty() ? nullptr : bytes.data();
    return decodeTmfLegacyImage16(data, bytes.size(), width, height, step, isBigEndian, imageEncoding,
                                  context, sequence);
}

TmfRawFrame makeRawFrame(std::uint8_t zones, TmfEncoding encoding, std::vector<float> values,
                         std::vector<std::uint8_t> mask, bool noReturnConfirmed,
                         std::uint64_t sequence = 1U, std::uint64_t epoch = 1U,
                         RuntimeTime sampleTime = kSampleTime) {
    TmfRawFrame frame;
    frame.header.sampleTime = sampleTime;
    frame.header.receiveTime = kNow;
    frame.header.publishTime = kNow;
    frame.header.sequence = sequence;
    frame.header.sourceId = kRosSourceId;
    frame.header.epoch = epoch;
    frame.header.sessionId = 0U;
    frame.header.valid = true;
    frame.zonesPerSide = zones;
    frame.encoding = encoding;
    frame.sourceKind = TmfSourceKind::Simulated;
    frame.encodedValues = std::move(values);
    frame.zoneValidMask = std::move(mask);
    frame.noReturnConfirmed = noReturnConfirmed;
    frame.calibrationVersion = "simulated_tmf8829";
    return frame;
}

struct GuardChain {
    config::TmfConfig tmf;
    Tmf8829Geometry geometry;
    Tmf8829Processor processor;
    ForwardGuard guard;

    explicit GuardChain(std::uint8_t zones)
        : tmf(tmfConfig(zones)),
          geometry(tmf, Vec3::Zero()),
          processor(tmf),
          guard(config::ForwardGuardConfig{}, geometry) {}
};

NavigationState makeNavigation() {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = kNow;
    navigation.positionEnuM = Vec3::Zero();
    navigation.velocityEnuMps = Vec3::Zero();
    navigation.yawEnuRad = 0.0;
    return navigation;
}

VehicleTelemetry makeTelemetry() {
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = kNow;
    telemetry.attitudeBodyFluToWorldEnu = Quaternion::Identity();
    return telemetry;
}

MissionReference makeTarget(double x, double y = 0.0) {
    MissionReference mission;
    mission.header.valid = true;
    mission.header.sampleTime = kNow;
    mission.targetPositionEnuM = Vec3{x, y, 0.0};
    return mission;
}

ForwardGuardResult runGuard(const GuardChain& chain, const TmfObservation& observation,
                            const MissionReference& mission) {
    return chain.guard.evaluate(observation, makeNavigation(), makeTelemetry(), mission, kNow, true);
}

}  // namespace

TEST(TmfContractTest, Legacy16Uc1PreservesRawCodesAndMetadata) {
    for (const std::uint8_t side : {std::uint8_t{16}, std::uint8_t{32}}) {
        const std::uint32_t paddedStep = static_cast<std::uint32_t>(side) * 2U + 4U;
        for (const std::uint32_t step : {std::uint32_t{0}, static_cast<std::uint32_t>(side) * 2U, paddedStep}) {
            const std::vector<std::uint8_t> bytes = buildLegacyRows(side, step, true);
            const TmfContractResult result =
                decodeLegacy(bytes, side, side, step, 0U, "16UC1", makeContext(2U, 5U), 9U);
            ASSERT_TRUE(result.accepted) << result.reason;
            EXPECT_EQ(result.reject, TmfContractReject::None);
            const TmfRawFrame& frame = result.frame;
            EXPECT_TRUE(frame.header.valid);
            EXPECT_EQ(frame.header.sampleTime, kSampleTime);
            EXPECT_EQ(frame.header.receiveTime, kNow);
            EXPECT_EQ(frame.header.publishTime, kNow);
            EXPECT_EQ(frame.header.sequence, 9U);
            EXPECT_EQ(frame.header.sourceId, kRosSourceId);
            EXPECT_EQ(frame.header.epoch, 2U);
            EXPECT_EQ(frame.header.sessionId, 5U);
            EXPECT_EQ(frame.zonesPerSide, side);
            EXPECT_EQ(frame.encoding, TmfEncoding::SlantMillimeters);
            EXPECT_EQ(frame.sourceKind, TmfSourceKind::RosTopic);
            EXPECT_TRUE(frame.zoneValidMask.empty());
            EXPECT_FALSE(frame.noReturnConfirmed);
            EXPECT_TRUE(frame.calibrationVersion.empty());
            ASSERT_EQ(frame.encodedValues.size(), static_cast<std::size_t>(side) * side);
            const auto expectedRaw = [](std::size_t index) {
                return static_cast<float>((index * 7U + 3U) % 65536U);
            };
            EXPECT_FLOAT_EQ(frame.encodedValues[0], expectedRaw(0));
            EXPECT_FLOAT_EQ(frame.encodedValues[1], 65535.0F);  // 原码保留，不在此层解释
            EXPECT_FLOAT_EQ(frame.encodedValues[2], 0.0F);
            EXPECT_FLOAT_EQ(frame.encodedValues.back(), expectedRaw(static_cast<std::size_t>(side) * side - 1U));
        }
    }
}

TEST(TmfContractTest, LegacyRejectsInvalidMetadataAndTruncation) {
    const std::uint8_t side = 16U;
    const std::vector<std::uint8_t> good = buildLegacyRows(side, 0U, false);
    auto expectReject = [](const TmfContractResult& result, TmfContractReject reject, const char* reason) {
        EXPECT_FALSE(result.accepted);
        EXPECT_EQ(result.reject, reject);
        EXPECT_EQ(result.reason, reason);
    };
    expectReject(decodeLegacy(good, side, side, 0U, 0U, "mono8"),
                 TmfContractReject::UnsupportedFormat, "unsupported_image_encoding");
    expectReject(decodeLegacy(good, 8U, 8U), TmfContractReject::UnsupportedFormat, "invalid_image_dimensions");
    expectReject(decodeLegacy(good, side, 8U), TmfContractReject::UnsupportedFormat,
                 "invalid_image_dimensions");
    expectReject(decodeLegacy(good, side, side, 0U, 1U), TmfContractReject::UnsupportedFormat,
                 "big_endian_unsupported");
    expectReject(decodeLegacy(good, side, side, static_cast<std::uint32_t>(side) * 2U - 2U),
                 TmfContractReject::UnsupportedFormat, "invalid_step");
    std::vector<std::uint8_t> truncated = good;
    truncated.pop_back();
    expectReject(decodeLegacy(truncated, side, side), TmfContractReject::InvalidPacket, "truncated_image");
    expectReject(decodeLegacy({}, side, side), TmfContractReject::InvalidPacket, "truncated_image");
    expectReject(decodeLegacy(good, side, side, 0U, 0U, "16UC1", makeContext(), 0U),
                 TmfContractReject::InvalidPacket, "missing_sequence");
}

TEST(TmfContractTest, LegacyAllZeroIsNotNoTargetAndGuardBlocks) {
    const std::uint8_t side = 16U;
    const std::vector<std::uint8_t> zeros(static_cast<std::size_t>(side) * side * 2U, 0U);
    const TmfContractResult decoded = decodeLegacy(zeros, side, side);
    ASSERT_TRUE(decoded.accepted) << decoded.reason;
    EXPECT_TRUE(decoded.frame.zoneValidMask.empty());
    EXPECT_FALSE(decoded.frame.noReturnConfirmed);
    GuardChain chain(side);
    const TmfObservation observation = chain.processor.process(decoded.frame);
    EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
    EXPECT_EQ(observation.validZoneCount, 0U);
    EXPECT_EQ(observation.noTargetZoneCount, 0U);
    EXPECT_EQ(observation.invalidZoneCount, static_cast<std::uint32_t>(side) * side);
    const ForwardGuardResult guard = runGuard(chain, observation, makeTarget(0.0, 0.0));
    EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(guard.inputState, TmfInputState::InvalidMeasurement);
    EXPECT_EQ(guard.reason, "invalid_measurement");
}

TEST(TmfContractTest, V1DecodesAllThreeEncodingsAndMapsMetadata) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        for (const std::uint8_t encodingByte : {std::uint8_t{0}, std::uint8_t{1}, std::uint8_t{2}}) {
            V1Spec spec = baseV1(zones, encodingByte);
            spec.flags = 0x01U;  // noReturnConfirmed：其余 0 区为确认无回波
            spec.sequence = 123456789ULL;
            spec.calibrationVersion = "tof-calib-v1";
            const std::size_t center = static_cast<std::size_t>(zones / 2U) * zones + zones / 2U;
            spec.values[center] = encodingByte == 2U ? 1.0F : 1000.0F;
            const config::TmfConfig config = tmfConfig(zones);
            const TmfContractResult result = decodeV1(spec, config, makeContext(3U, 7U));
            ASSERT_TRUE(result.accepted) << result.reason;
            const TmfRawFrame& frame = result.frame;
            EXPECT_TRUE(frame.header.valid);
            EXPECT_EQ(frame.header.sequence, 123456789ULL);
            EXPECT_EQ(frame.header.epoch, 3U);
            EXPECT_EQ(frame.header.sessionId, 7U);
            EXPECT_EQ(frame.header.sourceId, kRosSourceId);
            EXPECT_EQ(frame.zonesPerSide, zones);
            EXPECT_EQ(frame.encoding, static_cast<TmfEncoding>(encodingByte));
            EXPECT_EQ(frame.sourceKind, TmfSourceKind::RosTopic);
            EXPECT_TRUE(frame.noReturnConfirmed);
            EXPECT_EQ(frame.calibrationVersion, "tof-calib-v1");
            ASSERT_EQ(frame.encodedValues.size(), static_cast<std::size_t>(zones) * zones);
            ASSERT_EQ(frame.zoneValidMask.size(), static_cast<std::size_t>(zones) * zones);
            EXPECT_FLOAT_EQ(frame.encodedValues[center], encodingByte == 2U ? 1.0F : 1000.0F);

            const Tmf8829Geometry geometry(config, Vec3::Zero());
            const TmfObservation observation = Tmf8829Processor(config).process(frame);
            ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
            EXPECT_EQ(observation.validZoneCount, 1U);
            EXPECT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(zones) * zones - 1U);
            EXPECT_EQ(observation.invalidZoneCount, 0U);
            EXPECT_EQ(observation.zoneStates[center], TmfZoneState::Target);
            const double expectedDepth = encodingByte == 0U ? 1.0 * geometry.axialFactor()[center] : 1.0;
            EXPECT_NEAR(static_cast<double>(observation.axialDepthM[center]), expectedDepth, kTolM);
            EXPECT_TRUE(std::isnan(observation.axialDepthM[0]));
        }
    }
}

TEST(TmfContractTest, V1MaskAndNoReturnSemantics) {
    constexpr std::uint8_t zones = 16U;
    constexpr std::size_t count = static_cast<std::size_t>(zones) * zones;
    const std::size_t center = static_cast<std::size_t>(zones / 2U) * zones + zones / 2U;
    const config::TmfConfig config = tmfConfig(zones);
    GuardChain chain(zones);
    auto processSpec = [&](const V1Spec& spec) {
        const TmfContractResult decoded = decodeV1(spec, config);
        EXPECT_TRUE(decoded.accepted) << decoded.reason;
        return chain.processor.process(decoded.frame);
    };

    // 1) 全零 + mask 全有效 + noReturnConfirmed=true -> 确认无目标。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::ConfirmedNoTarget);
        EXPECT_EQ(obs.validZoneCount, 0U);
        EXPECT_EQ(obs.noTargetZoneCount, count);
        EXPECT_EQ(obs.invalidZoneCount, 0U);
    }
    // 2) 全零但 noReturnConfirmed=false -> 无效，不得当作无目标/空闲。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0U;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(obs.validZoneCount, 0U);
        EXPECT_EQ(obs.noTargetZoneCount, 0U);
        EXPECT_EQ(obs.invalidZoneCount, count);
    }
    // 3) noReturnConfirmed=true 但存在 mask=0 丢区（即使值为 0）-> 整帧 InvalidMeasurement。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.mask[center] = 0U;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(obs.invalidZoneCount, 1U);
        EXPECT_EQ(obs.noTargetZoneCount, count - 1U);
        EXPECT_EQ(obs.zoneStates[center], TmfZoneState::Invalid);
    }
    // 4) noReturnConfirmed=true 且丢区带 65535 无效哨兵 -> 仍 InvalidMeasurement。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.mask[center] = 0U;
        spec.values[center] = 65535.0F;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(obs.invalidZoneCount, 1U);
        EXPECT_EQ(obs.noTargetZoneCount, count - 1U);
    }
    // 5) mask 全 0：全部未知/丢区；即使 noReturnConfirmed=true 也不得确认无目标。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.mask.assign(count, 0U);
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(obs.invalidZoneCount, count);
        EXPECT_EQ(obs.noTargetZoneCount, 0U);
    }
    // 6) 命中区 + 其余 0 区 + noReturnConfirmed=true（仿真混合帧语义）：0 区为确认无回波。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.values[center] = 1000.0F;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.validZoneCount, 1U);
        EXPECT_EQ(obs.noTargetZoneCount, count - 1U);
        EXPECT_EQ(obs.invalidZoneCount, 0U);
    }
    // 7) 命中区 + 其余 0 区但 noReturnConfirmed=false：0 区为未确认 Invalid；
    //    有效区仍使 ValidMeasurements，但 Guard 覆盖门会阻塞。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0U;
        spec.values[center] = 1000.0F;
        const TmfContractResult decoded = decodeV1(spec, config);
        ASSERT_TRUE(decoded.accepted) << decoded.reason;
        const TmfObservation obs = chain.processor.process(decoded.frame);
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.validZoneCount, 1U);
        EXPECT_EQ(obs.noTargetZoneCount, 0U);
        EXPECT_EQ(obs.invalidZoneCount, count - 1U);
        const ForwardGuardResult guard = runGuard(chain, obs, makeTarget(0.0, 0.0));
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "insufficient_valid_zone_coverage");
    }
    // 8) 混合帧中一个丢区 mask=0 + 命中：noReturnConfirmed=true 时丢区仍 Invalid，
    //    不会被当无回波；其余 0 区为确认无回波。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.values[center] = 1000.0F;
        spec.mask[0] = 0U;
        spec.values[0] = 65535.0F;
        const TmfObservation obs = processSpec(spec);
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.validZoneCount, 1U);
        EXPECT_EQ(obs.invalidZoneCount, 1U);
        EXPECT_EQ(obs.noTargetZoneCount, count - 2U);
        EXPECT_EQ(obs.zoneStates[0], TmfZoneState::Invalid);
    }
}

TEST(TmfContractTest, V1RejectsMalformedMissingOutOfRangeAndNonFinite) {
    const config::TmfConfig config32 = tmfConfig(32U);
    const V1Spec base = baseV1(32U, 0U);
    const std::vector<std::uint8_t> good = buildV1(base);
    auto expectReject = [](const TmfContractResult& result, TmfContractReject reject, const char* reason) {
        EXPECT_FALSE(result.accepted);
        EXPECT_EQ(result.reject, reject);
        EXPECT_EQ(result.reason, reason);
    };
    // 基线必须可接受（rangeMm=2300 == config 32 量程）。
    ASSERT_TRUE(decodeV1Bytes(good, 32U, 32U, config32).accepted);

    // 图像元数据。
    expectReject(decodeV1Bytes(good, 32U, 32U, config32, makeContext(), "16UC1"),
                 TmfContractReject::UnsupportedFormat, "unsupported_image_encoding");
    expectReject(decodeV1Bytes(good, 16U, 32U, config32), TmfContractReject::UnsupportedFormat,
                 "invalid_image_dimensions");
    expectReject(decodeV1Bytes(good, 32U, 32U, config32, makeContext(), "tmf8829_v1", 1U),
                 TmfContractReject::UnsupportedFormat, "big_endian_unsupported");

    // 包头字段逐项破坏。
    {
        std::vector<std::uint8_t> p = good;
        p[0] = 'X';
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "bad_magic");
    }
    {
        std::vector<std::uint8_t> p = good;
        p[4] = 2U;
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "unsupported_packet_version");
    }
    {
        std::vector<std::uint8_t> p = good;
        p[5] = 3U;
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "unsupported_encoding");
    }
    {
        std::vector<std::uint8_t> p = good;
        p[6] = 8U;
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "invalid_zones");
    }
    expectReject(decodeV1Bytes(buildV1(baseV1(16U, 0U)), 32U, 32U, config32), TmfContractReject::InvalidPacket,
                 "zones_mismatch");
    {
        std::vector<std::uint8_t> p = good;
        p[7] = 0x02U;
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "invalid_flags");
    }
    {
        std::vector<std::uint8_t> p = good;
        writeU32At(p, 8U, 0U);
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "invalid_range");
    }
    {
        std::vector<std::uint8_t> p = good;
        writeU32At(p, 8U, 20001U);
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "invalid_range");
    }
    {
        std::vector<std::uint8_t> p = good;
        writeU32At(p, 8U, 2301U);  // 超过 config 32 量程 2.3 m
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "range_exceeds_config");
    }
    {
        std::vector<std::uint8_t> p = good;
        writeU64At(p, 12U, 0U);
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "missing_sequence");
    }
    {
        std::vector<std::uint8_t> p = good;
        writeU16At(p, 20U, 129U);  // 标定版本长度上限 128
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "calibration_version_too_long");
    }

    // 缺区/截断/多余字节。
    {
        std::vector<std::uint8_t> p = good;
        p.pop_back();  // 缺最后一个 mask 字节
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "truncated_packet");
    }
    {
        std::vector<std::uint8_t> p = good;
        p.resize(22U + 2U);  // 标定版本声明 6 字节但只给 2 字节
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                     "truncated_packet");
    }
    expectReject(decodeV1Bytes({}, 32U, 32U, config32), TmfContractReject::InvalidPacket,
                 "truncated_packet");
    {
        std::vector<std::uint8_t> p = good;
        p.push_back(0U);  // 多余尾字节
        expectReject(decodeV1Bytes(p, 32U, 32U, config32), TmfContractReject::InvalidPacket, "trailing_bytes");
    }

    // 非有限/负值：即使该区 mask=0 也拒绝损坏包。
    {
        V1Spec spec = baseV1(32U, 2U);
        spec.values[0] = std::numeric_limits<float>::quiet_NaN();
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "non_finite_value");
        spec.values[0] = std::numeric_limits<float>::infinity();
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "non_finite_value");
        spec.values[0] = std::numeric_limits<float>::quiet_NaN();
        spec.mask[0] = 0U;
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "non_finite_value");
        spec.values[0] = -1.0F;
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "negative_value");
    }

    // 越界：mask 有效区按斜距校验；mask=0 丢区忽略量程但仍保留原值。
    {
        V1Spec spec = baseV1(32U, 0U);
        spec.values[0] = 2301.0F;
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "value_out_of_range");
        spec.mask[0] = 0U;
        const TmfContractResult dropped = decodeV1(spec, config32);
        EXPECT_TRUE(dropped.accepted) << dropped.reason;
        EXPECT_EQ(dropped.frame.zoneValidMask[0], 0U);
        EXPECT_FLOAT_EQ(dropped.frame.encodedValues[0], 2301.0F);
        // 边界：range=2300 时 slant_mm=2300 允许（容差 1e-6 m）。
        V1Spec boundary = baseV1(32U, 0U);
        boundary.values[0] = 2300.0F;
        EXPECT_TRUE(decodeV1(boundary, config32).accepted);
    }
    {
        // axial_mm 角落：2300 mm 前轴在角落斜距 > 2300 mm -> 拒绝。
        V1Spec spec = baseV1(32U, 1U);
        spec.values[0] = 2300.0F;
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "value_out_of_range");
    }
    {
        // axial_m 角落：2.3 m 前轴在角落斜距 > 2.3 m -> 拒绝；3.0 m 更明显越界。
        V1Spec spec = baseV1(32U, 2U);
        spec.values[0] = 2.3F;
        expectReject(decodeV1(spec, config32), TmfContractReject::InvalidPacket, "value_out_of_range");
        V1Spec farSpec = baseV1(32U, 2U);
        farSpec.values[0] = 3.0F;
        expectReject(decodeV1(farSpec, config32), TmfContractReject::InvalidPacket, "value_out_of_range");
    }
    {
        // 65535 是 mm 原始无效哨兵：契约允许其进入 raw，由 Processor 判 Invalid（不得当无目标）。
        V1Spec spec = baseV1(16U, 0U);
        spec.flags = 0x01U;
        spec.values[0] = 65535.0F;
        const TmfContractResult decoded = decodeV1(spec, tmfConfig(16U));
        ASSERT_TRUE(decoded.accepted) << decoded.reason;
        const TmfObservation observation = Tmf8829Processor(tmfConfig(16U)).process(decoded.frame);
        EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(observation.invalidZoneCount, 1U);
        EXPECT_EQ(observation.noTargetZoneCount, 255U);
    }
    {
        // 16 模式：量程上限 5000 mm；5001 拒绝，5000 允许。
        V1Spec spec = baseV1(16U, 0U);
        spec.rangeMm = 5001U;
        expectReject(decodeV1(spec, tmfConfig(16U)), TmfContractReject::InvalidPacket,
                     "range_exceeds_config");
        spec.rangeMm = 5000U;
        EXPECT_TRUE(decodeV1(spec, tmfConfig(16U)).accepted);
    }
    {
        // 标定版本：空串/128 字节允许并原样保留；129 字节拒绝（已在上面验证长度字段）。
        V1Spec spec = baseV1(32U, 0U);
        spec.calibrationVersion.clear();
        const TmfContractResult empty = decodeV1(spec, config32);
        ASSERT_TRUE(empty.accepted) << empty.reason;
        EXPECT_TRUE(empty.frame.calibrationVersion.empty());
        spec.calibrationVersion.assign(128U, 'c');
        const TmfContractResult maxCal = decodeV1(spec, config32);
        ASSERT_TRUE(maxCal.accepted) << maxCal.reason;
        EXPECT_EQ(maxCal.frame.calibrationVersion, spec.calibrationVersion);
        // v1 的 Image.step 不参与解析（data 是完整原子包）。
        const std::vector<std::uint8_t> packet = buildV1(spec);
        EXPECT_TRUE(decodeV1Bytes(packet, 32U, 32U, config32, makeContext(), "tmf8829_v1", 0U, 4096U).accepted);
    }
}

TEST(TmfContractTest, ContractAxialFactorsMatchGeometryAtRangeBoundary) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = tmfConfig(zones);
        const Tmf8829Geometry geometry(config, Vec3::Zero());
        const std::vector<double> factors = tmfContractDetail::axialFactors(config, zones);
        ASSERT_EQ(factors.size(), geometry.zoneCount());
        for (std::size_t i = 0; i < factors.size(); ++i) {
            EXPECT_NEAR(factors[i], geometry.axialFactor()[i], 1.0e-12) << "zone " << i;
        }
    }
    // axial_mm 角落分区：最大值按几何轴向因子反算斜距；floor 允许，ceil+1 拒绝。
    const config::TmfConfig config = tmfConfig(32U);
    const Tmf8829Geometry geometry(config, Vec3::Zero());
    const double maxAxialMm = 2300.0 * geometry.axialFactor()[0];
    V1Spec allowed = baseV1(32U, 1U);
    allowed.values[0] = static_cast<float>(std::floor(maxAxialMm));
    const TmfContractResult ok = decodeV1(allowed, config);
    ASSERT_TRUE(ok.accepted) << ok.reason;
    V1Spec rejectedSpec = baseV1(32U, 1U);
    rejectedSpec.values[0] = static_cast<float>(std::ceil(maxAxialMm) + 1.0);
    const TmfContractResult bad = decodeV1(rejectedSpec, config);
    EXPECT_FALSE(bad.accepted);
    EXPECT_EQ(bad.reason, "value_out_of_range");
}

TEST(TmfContractTest, InputGateRejectsDuplicatesRollbacksAndOldEpoch) {
    auto makeFrame = [](std::uint64_t sequence, double sampleTimeSeconds, std::uint64_t epoch,
                        bool headerValid = true) {
        TmfRawFrame frame;
        frame.header.valid = headerValid;
        frame.header.sequence = sequence;
        frame.header.sampleTime = RuntimeTime::fromSeconds(sampleTimeSeconds);
        frame.header.epoch = epoch;
        frame.zonesPerSide = 16U;
        frame.encoding = TmfEncoding::SlantMillimeters;
        frame.encodedValues.assign(256U, 0.0F);
        frame.noReturnConfirmed = true;
        return frame;
    };
    TmfInputGate gate;
    EXPECT_TRUE(gate.accept(makeFrame(5U, 10.0, 2U), 2U).accepted);

    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(5U, 10.1, 2U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::DuplicateOrRollback);
        EXPECT_EQ(d.reason, "duplicate_sequence");
    }
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(4U, 10.2, 2U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::DuplicateOrRollback);
        EXPECT_EQ(d.reason, "rollback_sequence");
    }
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(6U, 10.0, 2U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::DuplicateOrRollback);
        EXPECT_EQ(d.reason, "duplicate_sample_time");
    }
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(7U, 9.9, 2U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::DuplicateOrRollback);
        EXPECT_EQ(d.reason, "sample_time_rollback");
    }
    // 旧 epoch 帧拒收且不得推进/重置当前 epoch 的单调基准。
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(99U, 11.0, 1U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::StaleEpoch);
        EXPECT_EQ(d.reason, "stale_epoch");
    }
    // 旧 epoch 被拒后，当前 epoch 的正常递增帧仍可接受。
    EXPECT_TRUE(gate.accept(makeFrame(6U, 10.1, 2U), 2U).accepted);
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(7U, 10.2, 2U, false), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::InvalidHeader);
        EXPECT_EQ(d.reason, "invalid_header");
    }
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(0U, 10.2, 2U), 2U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::InvalidPacket);
        EXPECT_EQ(d.reason, "missing_sequence");
    }

    // 业务 epoch 变化：旧 epoch 仍拒收；新 epoch 首帧重置基准（允许序号/时间重新开始）。
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(100U, 20.0, 2U), 3U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::StaleEpoch);
    }
    EXPECT_TRUE(gate.accept(makeFrame(1U, 1.0, 3U), 3U).accepted);
    {
        const TmfInputGate::Decision d = gate.accept(makeFrame(1U, 2.0, 3U), 3U);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reason, "duplicate_sequence");
    }
    gate.reset();
    EXPECT_TRUE(gate.accept(makeFrame(1U, 1.0, 3U), 3U).accepted);
}

TEST(TmfContractTest, DecodedV1FramesAreGatedForReplayRollbackAndOldEpoch) {
    const config::TmfConfig config = tmfConfig(16U);
    V1Spec spec = baseV1(16U, 0U);
    spec.flags = 0x01U;
    spec.sequence = 7U;
    const TmfWireContext context = makeContext(2U);
    const TmfContractResult first = decodeV1(spec, config, context);
    ASSERT_TRUE(first.accepted) << first.reason;

    TmfInputGate gate;
    EXPECT_TRUE(gate.accept(first.frame, context.epoch).accepted);
    // 重放同一帧：重复序号。
    const TmfContractResult replay = decodeV1(spec, config, context);
    ASSERT_TRUE(replay.accepted);
    {
        const TmfInputGate::Decision d = gate.accept(replay.frame, context.epoch);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::DuplicateOrRollback);
        EXPECT_EQ(d.reason, "duplicate_sequence");
    }
    // 序号前进但采样时间回退：拒绝。
    V1Spec rollback = spec;
    rollback.sequence = 8U;
    TmfWireContext older = context;
    older.sampleTime = RuntimeTime::fromSeconds(99.0);
    const TmfContractResult oldSample = decodeV1(rollback, config, older);
    ASSERT_TRUE(oldSample.accepted);
    {
        const TmfInputGate::Decision d = gate.accept(oldSample.frame, context.epoch);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reason, "sample_time_rollback");
    }
    // 旧 epoch 帧：即使序号/时间更大也拒绝。
    V1Spec next = spec;
    next.sequence = 9U;
    TmfWireContext oldEpoch = context;
    oldEpoch.epoch = 1U;
    oldEpoch.sampleTime = RuntimeTime::fromSeconds(101.0);
    const TmfContractResult stale = decodeV1(next, config, oldEpoch);
    ASSERT_TRUE(stale.accepted);
    {
        const TmfInputGate::Decision d = gate.accept(stale.frame, context.epoch);
        EXPECT_FALSE(d.accepted);
        EXPECT_EQ(d.reject, TmfContractReject::StaleEpoch);
    }
    // 当前 epoch 的正常下一帧仍接受。
    TmfWireContext nextContext = context;
    nextContext.sampleTime = RuntimeTime::fromSeconds(100.1);
    const TmfContractResult nextFrame = decodeV1(next, config, nextContext);
    ASSERT_TRUE(nextFrame.accepted);
    EXPECT_TRUE(gate.accept(nextFrame.frame, context.epoch).accepted);
}

TEST(TmfContractTest, SimulationNoReturnSemanticsArePreserved) {
    constexpr std::uint8_t zones = 32U;
    constexpr std::size_t count = static_cast<std::size_t>(zones) * zones;
    const std::size_t center = static_cast<std::size_t>(zones / 2U) * zones + zones / 2U;
    GuardChain chain(zones);

    // 1) 仿真无丢区：noReturnConfirmed=true；命中区 Target，未命中 0 区 ConfirmedNoTarget；
    //    coverage=1.0，Guard 不因未命中 0 区阻塞（G-01 不回退）。
    {
        std::vector<float> values(count, 0.0F);
        values[center] = 1000.0F;
        std::vector<std::uint8_t> mask(count, 1U);
        const TmfRawFrame frame = makeRawFrame(zones, TmfEncoding::SlantMillimeters, values, mask, true);
        const TmfObservation observation = chain.processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(observation.validZoneCount, 1U);
        EXPECT_EQ(observation.noTargetZoneCount, count - 1U);
        EXPECT_EQ(observation.invalidZoneCount, 0U);
        const ForwardGuardResult guard = runGuard(chain, observation, makeTarget(0.0, 0.0));
        EXPECT_EQ(guard.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(guard.inputState, TmfInputState::ValidMeasurements);
        EXPECT_EQ(guard.lanePointCount, 1U);
        ASSERT_TRUE(guard.nearestLaneDistanceM.has_value());
        EXPECT_GT(*guard.nearestLaneDistanceM, guard.requiredStopDistanceM);
    }
    // 2) 仿真存在丢区：noReturnConfirmed=false；丢区 mask=0 + 65535，其余 0 区未确认 -> 大量
    //    Invalid；coverage 不足，Guard 必须 InvalidData（不得 Clear）。
    {
        std::vector<float> values(count, 0.0F);
        values[center] = 1000.0F;
        values[0] = 65535.0F;
        std::vector<std::uint8_t> mask(count, 1U);
        mask[0] = 0U;
        const TmfRawFrame frame = makeRawFrame(zones, TmfEncoding::SlantMillimeters, values, mask, false);
        const TmfObservation observation = chain.processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(observation.validZoneCount, 1U);
        EXPECT_EQ(observation.noTargetZoneCount, 0U);
        EXPECT_EQ(observation.invalidZoneCount, count - 1U);
        const ForwardGuardResult guard = runGuard(chain, observation, makeTarget(0.0, 0.0));
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "insufficient_valid_zone_coverage");
    }
    // 3) 仿真 axial_m 丢区写 NaN：Processor 仍按 Invalid 处理（不因 NaN 抛异常/崩溃）。
    {
        std::vector<float> values(count, 0.0F);
        values[center] = 1.0F;
        values[1] = std::numeric_limits<float>::quiet_NaN();
        std::vector<std::uint8_t> mask(count, 1U);
        mask[1] = 0U;
        const TmfRawFrame frame = makeRawFrame(zones, TmfEncoding::AxialMeters, values, mask, false);
        const TmfObservation observation = chain.processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(observation.validZoneCount, 1U);
        EXPECT_EQ(observation.invalidZoneCount, count - 1U);
        EXPECT_EQ(observation.zoneStates[1], TmfZoneState::Invalid);
        EXPECT_TRUE(std::isnan(observation.axialDepthM[1]));
        const ForwardGuardResult guard = runGuard(chain, observation, makeTarget(0.0, 0.0));
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
    }
    // 4) 全部丢区：InvalidMeasurement -> Guard InvalidData。
    {
        std::vector<float> values(count, 65535.0F);
        std::vector<std::uint8_t> mask(count, 0U);
        const TmfRawFrame frame = makeRawFrame(zones, TmfEncoding::SlantMillimeters, values, mask, false);
        const TmfObservation observation = chain.processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(observation.invalidZoneCount, count);
        const ForwardGuardResult guard = runGuard(chain, observation, makeTarget(0.0, 0.0));
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "invalid_measurement");
    }
}

TEST(TmfContractTest, GuardChainBlocksUnknownDroppedAndInvalidZones) {
    constexpr std::uint8_t zones = 16U;
    constexpr std::size_t count = static_cast<std::size_t>(zones) * zones;
    const std::size_t center = static_cast<std::size_t>(zones / 2U) * zones + zones / 2U;
    const config::TmfConfig config = tmfConfig(zones);
    GuardChain chain(zones);
    auto runV1 = [&](const V1Spec& spec, const MissionReference& mission) {
        const TmfContractResult decoded = decodeV1(spec, config);
        EXPECT_TRUE(decoded.accepted) << decoded.reason;
        const TmfObservation observation = chain.processor.process(decoded.frame);
        return std::make_pair(observation, runGuard(chain, observation, mission));
    };

    // 1) 混合命中帧 + noReturnConfirmed=true：coverage 完整；命中在目标航段内 -> Obstacle。
    {
        V1Spec spec = baseV1(zones, 2U);  // axial_m
        spec.flags = 0x01U;
        spec.values[center] = 1.0F;
        const auto [obs, guard] = runV1(spec, makeTarget(5.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(guard.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(guard.lanePointCount, 1U);
        ASSERT_TRUE(guard.nearestLaneDistanceM.has_value());
        // 目标/速度走廊距离为水平欧氏距离：|(1.0, ray.y)|（中心附近射线 y 非零）。
        const double expectedNearest = std::hypot(1.0, chain.geometry.rays()[center].y());
        EXPECT_NEAR(*guard.nearestLaneDistanceM, expectedNearest, kTolM);
        EXPECT_EQ(guard.reason, "obstacle_in_target_leg");
    }
    // 2) 同一混合帧，目标在当前位置（静态航向走廊）：回波不在停机距离/目标阈值内 -> Clear。
    {
        V1Spec spec = baseV1(zones, 2U);
        spec.flags = 0x01U;
        spec.values[center] = 1.0F;
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(guard.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(guard.lanePointCount, 1U);
        ASSERT_TRUE(guard.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*guard.nearestLaneDistanceM, 1.0, kTolM);
    }
    // 3) 命中 + 其余 0 区但 noReturnConfirmed=false：未确认 0 区为 Invalid；coverage 不足 -> InvalidData。
    {
        V1Spec spec = baseV1(zones, 2U);
        spec.flags = 0U;
        spec.values[center] = 1.0F;
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.invalidZoneCount, count - 1U);
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "insufficient_valid_zone_coverage");
        EXPECT_FALSE(guard.nearestLaneDistanceM.has_value());
    }
    // 4) 覆盖足够但走廊内有一个丢区（mask=0，中心）：invalid_zone_in_corridor -> InvalidData。
    {
        V1Spec spec = baseV1(zones, 2U);
        spec.flags = 0x01U;
        spec.mask[center] = 0U;  // 未知/丢区，恰好位于前向走廊
        spec.values[0] = 1.0F;   // 一个有效回波在左上角，高度带外，不构成走廊障碍
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.invalidZoneCount, 1U);
        EXPECT_EQ(obs.zoneStates[center], TmfZoneState::Invalid);
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "invalid_zone_in_corridor");
    }
    // 5) mask 全 0 + noReturnConfirmed=true：无有效/确认区 -> InvalidMeasurement -> InvalidData。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        spec.mask.assign(count, 0U);
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(guard.reason, "invalid_measurement");
    }
    // 6) 全零 + mask 全有效 + noReturnConfirmed=true：确认无目标 -> NoTarget。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0x01U;
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::ConfirmedNoTarget);
        EXPECT_EQ(guard.status, ForwardGuardStatus::NoTarget);
        EXPECT_EQ(guard.inputState, TmfInputState::ConfirmedNoTarget);
    }
    // 7) 全零 + mask 全有效 + noReturnConfirmed=false：InvalidMeasurement -> InvalidData（不是 NoTarget/Clear）。
    {
        V1Spec spec = baseV1(zones, 0U);
        spec.flags = 0U;
        const auto [obs, guard] = runV1(spec, makeTarget(0.0, 0.0));
        ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
        EXPECT_EQ(guard.status, ForwardGuardStatus::InvalidData);
    }
}
