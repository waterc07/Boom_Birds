// TMF8829 几何、解码与输入分类单元测试（纯计算，不依赖 ROS/Gazebo/设备）。
//
// 数值容差说明：TmfObservation::axialDepthM 为 float（5 m 处约 5e-7 m 舍入），
// 因此涉及米制距离的断言使用 1e-6 m 容差；几何/三角量使用 1e-12 容差（double 运算）。
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/TmfTypes.hpp"
#include "common/types/Time.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"

using namespace boomBirds;

namespace {

constexpr double kTolM = 1.0e-6;
constexpr double kTolExact = 1.0e-12;

config::TmfConfig makeConfig(std::uint8_t zones) {
    config::TmfConfig config;
    config.zonesPerSide = zones;
    return config;
}

TmfRawFrame makeFrame(std::uint8_t zones, TmfEncoding encoding) {
    TmfRawFrame frame;
    frame.zonesPerSide = zones;
    frame.encoding = encoding;
    frame.encodedValues.assign(static_cast<std::size_t>(zones) * zones, 0.0f);
    frame.calibrationVersion = "calib-default";
    frame.header.sampleTime = RuntimeTime::fromSeconds(10.0);
    frame.header.valid = true;
    frame.header.sequence = 1;
    return frame;
}

bool isNaN(float value) { return std::isnan(value); }

}  // namespace

TEST(TmfTest, GeometryDerivesFovFromDiagonalAndAspect) {
    const double tan40 = std::tan(40.0 * kPi / 180.0);
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const Tmf8829Geometry geometry(makeConfig(zones));
        EXPECT_EQ(geometry.zonesPerSide(), zones);
        EXPECT_EQ(geometry.zoneCount(), static_cast<std::size_t>(zones) * zones);
        // 旧 FOV_DEG: tan(half) = [0.8, 0.6] * tan(40 deg)。
        EXPECT_NEAR(geometry.horizontalHalfAngleTan(), 0.8 * tan40, kTolExact);
        EXPECT_NEAR(geometry.verticalHalfAngleTan(), 0.6 * tan40, kTolExact);
        EXPECT_NEAR(geometry.horizontalHalfAngleTan() / geometry.verticalHalfAngleTan(), 4.0 / 3.0,
                    kTolExact);
        EXPECT_NEAR(std::hypot(geometry.horizontalHalfAngleTan(), geometry.verticalHalfAngleTan()), tan40,
                    kTolExact);
    }

    // 非默认 FOV/宽高比：对角 90 deg、宽高比 2:1 -> tanH = 2/sqrt(5), tanV = 1/sqrt(5)。
    config::TmfConfig wide = makeConfig(32);
    wide.fovDiagonalDeg = 90.0;
    wide.aspectRatio = 2.0;
    const Tmf8829Geometry wideGeometry(wide);
    const double tanHalfVertical = 1.0 / std::sqrt(5.0);
    EXPECT_NEAR(wideGeometry.horizontalHalfAngleTan(), 2.0 * tanHalfVertical, kTolExact);
    EXPECT_NEAR(wideGeometry.verticalHalfAngleTan(), tanHalfVertical, kTolExact);
    EXPECT_NEAR(std::hypot(wideGeometry.horizontalHalfAngleTan(), wideGeometry.verticalHalfAngleTan()), 1.0,
                kTolExact);
}

TEST(TmfTest, GeometryRaysRowColumnOrderAndAxialScaling) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const Tmf8829Geometry geometry(makeConfig(zones));
        const std::size_t n = zones;
        const double tanH = geometry.horizontalHalfAngleTan();
        const double tanV = geometry.verticalHalfAngleTan();
        const std::vector<Vec3>& rays = geometry.rays();
        const std::vector<Vec3>& unitRays = geometry.unitRays();
        const std::vector<double>& axialFactor = geometry.axialFactor();
        ASSERT_EQ(rays.size(), n * n);
        ASSERT_EQ(unitRays.size(), n * n);
        ASSERT_EQ(axialFactor.size(), n * n);

        for (std::size_t row = 0; row < n; ++row) {
            for (std::size_t col = 0; col < n; ++col) {
                const std::size_t index = row * n + col;
                EXPECT_EQ(geometry.index(row, col), index);
                const Vec3& ray = rays[index];
                ASSERT_EQ(ray.x(), 1.0);  // 每区射线以 1 m 前轴深度为基准
                const double length = ray.norm();
                EXPECT_NEAR(axialFactor[index], 1.0 / length, kTolExact);
                EXPECT_NEAR(unitRays[index].norm(), 1.0, kTolExact);
                EXPECT_NEAR(unitRays[index].x(), axialFactor[index], kTolExact);
                EXPECT_LE(axialFactor[index], 1.0 + kTolExact);
            }
        }

        // row 0 在上（+z）、末行在下（-z）；col 0 在左（+y）、末列在右（-y）。
        for (std::size_t col = 0; col < n; ++col) {
            EXPECT_GT(rays[geometry.index(0, col)].z(), 0.0);
            EXPECT_LT(rays[geometry.index(n - 1, col)].z(), 0.0);
        }
        for (std::size_t row = 0; row < n; ++row) {
            EXPECT_GT(rays[geometry.index(row, 0)].y(), 0.0);
            EXPECT_LT(rays[geometry.index(row, n - 1)].y(), 0.0);
        }

        // 旧 grid = ((N-1)/2 - index)/(N/2)：首区偏移 (N-1)/N。
        const double edge = static_cast<double>(n - 1) / static_cast<double>(n);
        EXPECT_NEAR(rays[geometry.index(0, 0)].y(), edge * tanH, kTolExact);
        EXPECT_NEAR(rays[geometry.index(0, 0)].z(), edge * tanV, kTolExact);
        EXPECT_NEAR(rays[geometry.index(n - 1, n - 1)].y(), -edge * tanH, kTolExact);
        EXPECT_NEAR(rays[geometry.index(n - 1, n - 1)].z(), -edge * tanV, kTolExact);

        // 行、列同时翻转等价于绕前轴旋转 180 deg：y/z 取反。
        for (std::size_t row = 0; row < n; ++row) {
            for (std::size_t col = 0; col < n; ++col) {
                const Vec3& a = rays[geometry.index(row, col)];
                const Vec3& b = rays[geometry.index(n - 1 - row, n - 1 - col)];
                EXPECT_NEAR(a.y(), -b.y(), kTolExact);
                EXPECT_NEAR(a.z(), -b.z(), kTolExact);
                EXPECT_NEAR(a.x(), b.x(), kTolExact);
            }
        }
    }
}

TEST(TmfTest, GeometryMaxSlantRangeUsesZoneMode) {
    EXPECT_DOUBLE_EQ(Tmf8829Geometry(makeConfig(16)).maxSlantRangeM(), 5.0);
    EXPECT_DOUBLE_EQ(Tmf8829Geometry(makeConfig(32)).maxSlantRangeM(), 2.3);

    config::TmfConfig custom = makeConfig(16);
    custom.maxSlantRangeM = 2.5;
    custom.maxSlantRange16M = 4.25;
    EXPECT_DOUBLE_EQ(Tmf8829Geometry(custom).maxSlantRangeM(), 4.25);
    custom.zonesPerSide = 32;
    EXPECT_DOUBLE_EQ(Tmf8829Geometry(custom).maxSlantRangeM(), 2.5);
}

TEST(TmfTest, GeometryOffsetAndValidation) {
    const Vec3 offset{0.05608412694438869, 0.00082871272153067, 0.01911856477543360};
    const config::TmfConfig config = makeConfig(32);
    const Tmf8829Geometry centered(config);
    EXPECT_DOUBLE_EQ(centered.offsetBodyFluM().x(), 0.0);
    EXPECT_DOUBLE_EQ(centered.offsetBodyFluM().y(), 0.0);
    EXPECT_DOUBLE_EQ(centered.offsetBodyFluM().z(), 0.0);

    const Tmf8829Geometry mounted(config, offset);
    EXPECT_DOUBLE_EQ(mounted.offsetBodyFluM().x(), offset.x());
    EXPECT_DOUBLE_EQ(mounted.offsetBodyFluM().y(), offset.y());
    EXPECT_DOUBLE_EQ(mounted.offsetBodyFluM().z(), offset.z());

    config::TofMountConfig mount;
    mount.offsetBodyFluM = offset;
    mount.calibrationVersion = "calib-1";
    const Tmf8829Geometry fromMount(config, mount);
    EXPECT_DOUBLE_EQ(fromMount.offsetBodyFluM().x(), offset.x());
    EXPECT_DOUBLE_EQ(fromMount.offsetBodyFluM().y(), offset.y());
    EXPECT_DOUBLE_EQ(fromMount.offsetBodyFluM().z(), offset.z());

    config::TofMountConfig missingMount;
    try {
        const Tmf8829Geometry invalid(config, missingMount);
        (void)invalid;
        FAIL() << "expected std::invalid_argument for missing mount offset";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find("offsetBodyFluM"), std::string::npos) << error.what();
    }

    auto expectInvalid = [](const config::TmfConfig& cfg, const std::string& part) {
        try {
            const Tmf8829Geometry geometry(cfg);
            (void)geometry;
            FAIL() << "expected std::invalid_argument containing '" << part << "'";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(part), std::string::npos) << error.what();
        }
    };

    for (const std::uint8_t zones : {std::uint8_t{0}, std::uint8_t{8}, std::uint8_t{24}, std::uint8_t{64}}) {
        expectInvalid(makeConfig(zones), "zonesPerSide");
    }
    for (const double fov : {0.0, 180.0, -10.0, std::numeric_limits<double>::quiet_NaN()}) {
        config::TmfConfig cfg = makeConfig(32);
        cfg.fovDiagonalDeg = fov;
        expectInvalid(cfg, "fovDiagonalDeg");
    }
    for (const double aspect : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        config::TmfConfig cfg = makeConfig(32);
        cfg.aspectRatio = aspect;
        expectInvalid(cfg, "aspectRatio");
    }
    for (const double range : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        config::TmfConfig cfg = makeConfig(32);
        cfg.maxSlantRangeM = range;
        expectInvalid(cfg, "maxSlantRangeM");
    }
    for (const double range : {0.0, std::numeric_limits<double>::quiet_NaN()}) {
        config::TmfConfig cfg = makeConfig(16);
        cfg.maxSlantRange16M = range;
        expectInvalid(cfg, "maxSlantRange16M");
    }

    for (const Vec3& badOffset :
         {Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
          Vec3{0.0, std::numeric_limits<double>::infinity(), 0.0}}) {
        try {
            const Tmf8829Geometry bad(config, badOffset);
            (void)bad;
            FAIL() << "expected std::invalid_argument for non-finite offset";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find("offsetBodyFluM"), std::string::npos) << error.what();
        }
    }
}

TEST(TmfTest, ProcessorDecodesSlantMillimetersWithAxialFactor) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = makeConfig(zones);
        const Tmf8829Geometry geometry(config);
        const Tmf8829Processor processor(config);
        TmfRawFrame frame = makeFrame(zones, TmfEncoding::SlantMillimeters);
        frame.calibrationVersion = "tof-calib-20261229-01";
        frame.sourceKind = TmfSourceKind::Replay;
        frame.header.sampleTime = RuntimeTime::fromSeconds(12.5);
        frame.header.sequence = 42;
        frame.noReturnConfirmed = false;

        const std::size_t idxTarget = geometry.index(3, 0);  // 左侧非中心：axialFactor < 1
        const std::size_t idxMasked = geometry.index(3, 2);
        const std::size_t idxSentinel = geometry.index(4, 4);
        frame.encodedValues[idxTarget] = 1250.0f;
        frame.encodedValues[idxMasked] = 1250.0f;
        frame.encodedValues[idxSentinel] = 65535.0f;
        frame.zoneValidMask.assign(geometry.zoneCount(), 1);
        frame.zoneValidMask[idxMasked] = 0;

        const TmfObservation obs = processor.process(frame);
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.zonesPerSide, zones);
        EXPECT_EQ(obs.validZoneCount, 1u);
        EXPECT_EQ(obs.noTargetZoneCount, 0u);
        EXPECT_EQ(obs.invalidZoneCount, geometry.zoneCount() - 1u);
        EXPECT_EQ(obs.zoneStates[idxTarget], TmfZoneState::Target);
        EXPECT_EQ(obs.zoneStates[idxMasked], TmfZoneState::Invalid);
        EXPECT_EQ(obs.zoneStates[idxSentinel], TmfZoneState::Invalid);

        const double expectedDepth = 1.25 * geometry.axialFactor()[idxTarget];
        EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxTarget]), expectedDepth, kTolM);
        EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxTarget]),
                    1.25 * geometry.unitRays()[idxTarget].x(), kTolM);
        EXPECT_LT(static_cast<double>(obs.axialDepthM[idxTarget]), 1.25);  // 施加了轴向因子
        EXPECT_TRUE(isNaN(obs.axialDepthM[idxMasked]));
        EXPECT_TRUE(isNaN(obs.axialDepthM[idxSentinel]));

        EXPECT_EQ(obs.sourceEncoding, TmfEncoding::SlantMillimeters);
        EXPECT_EQ(obs.sourceKind, TmfSourceKind::Replay);
        EXPECT_EQ(obs.calibrationVersion, "tof-calib-20261229-01");
        EXPECT_EQ(obs.raw.encodedValues, frame.encodedValues);
        EXPECT_EQ(obs.raw.zoneValidMask, frame.zoneValidMask);
        EXPECT_FALSE(obs.raw.noReturnConfirmed);
        EXPECT_EQ(obs.raw.calibrationVersion, "tof-calib-20261229-01");
        EXPECT_EQ(obs.header.sampleTime, frame.header.sampleTime);
        EXPECT_EQ(obs.header.sequence, 42u);
        EXPECT_EQ(obs.raw.header.sequence, 42u);
    }
}

TEST(TmfTest, ProcessorDecodesAxialMillimetersAndMetersWithoutAxialFactor) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = makeConfig(zones);
        const Tmf8829Geometry geometry(config);
        const Tmf8829Processor processor(config);
        const std::size_t idxNear = geometry.index(0, 0);  // 角落：axialFactor 明显小于 1
        const std::size_t idxCenter = geometry.index(8, 8);
        const std::size_t idxSentinel = geometry.index(5, 5);
        const std::size_t idxMasked = geometry.index(7, 7);
        const std::size_t idxInf = geometry.index(4, 4);

        // 轴向毫米：直接 *0.001，不再乘 axialFactor；65535 无效，mask=0 无效。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::AxialMillimeters);
            frame.encodedValues[idxNear] = 2500.0f;
            frame.encodedValues[idxCenter] = 1000.0f;
            frame.encodedValues[idxSentinel] = 65535.0f;
            frame.encodedValues[idxMasked] = 1500.0f;
            frame.zoneValidMask.assign(geometry.zoneCount(), 1);
            frame.zoneValidMask[idxMasked] = 0;
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
            EXPECT_EQ(obs.validZoneCount, 2u);
            EXPECT_EQ(obs.noTargetZoneCount, 0u);
            EXPECT_EQ(obs.invalidZoneCount, geometry.zoneCount() - 2u);
            EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxNear]), 2.5, kTolM);
            EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxCenter]), 1.0, kTolM);
            // 若误乘轴向因子，角落读数会明显变小；直接换算应大于该值。
            EXPECT_GT(static_cast<double>(obs.axialDepthM[idxNear]),
                      2.5 * geometry.axialFactor()[idxNear] + 1.0e-3);
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxSentinel]));
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxMasked]));
            EXPECT_EQ(obs.zoneStates[idxMasked], TmfZoneState::Invalid);
            EXPECT_EQ(obs.sourceEncoding, TmfEncoding::AxialMillimeters);
        }

        // 轴向米：直接采用浮点值；0 无回波、NaN/inf 无效、mask=0 无效。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::AxialMeters);
            frame.encodedValues[idxNear] = 2.5f;
            frame.encodedValues[idxCenter] = 1.25f;
            frame.encodedValues[idxSentinel] = std::numeric_limits<float>::quiet_NaN();
            frame.encodedValues[idxInf] = std::numeric_limits<float>::infinity();
            frame.encodedValues[idxMasked] = 1.0f;
            frame.zoneValidMask.assign(geometry.zoneCount(), 1);
            frame.zoneValidMask[idxMasked] = 0;
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
            EXPECT_EQ(obs.validZoneCount, 2u);
            EXPECT_EQ(obs.noTargetZoneCount, 0u);
            EXPECT_EQ(obs.invalidZoneCount, geometry.zoneCount() - 2u);
            EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxNear]), 2.5, kTolM);
            EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxCenter]), 1.25, kTolM);
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxSentinel]));
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxInf]));
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxMasked]));
            EXPECT_EQ(obs.sourceEncoding, TmfEncoding::AxialMeters);
        }
    }
}

TEST(TmfTest, ProcessorAllZeroWithoutConfirmationIsInvalid) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = makeConfig(zones);
        const Tmf8829Geometry geometry(config);
        const Tmf8829Processor processor(config);
        for (const TmfEncoding encoding :
             {TmfEncoding::SlantMillimeters, TmfEncoding::AxialMillimeters, TmfEncoding::AxialMeters}) {
            // 全零但来源未确认：不得当作 ConfirmedNoTarget / 空闲。
            TmfRawFrame frame = makeFrame(zones, encoding);
            frame.noReturnConfirmed = false;
            TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(obs.validZoneCount, 0u);
            EXPECT_EQ(obs.noTargetZoneCount, 0u);
            EXPECT_EQ(obs.invalidZoneCount, geometry.zoneCount());
            for (const TmfZoneState state : obs.zoneStates) {
                EXPECT_EQ(state, TmfZoneState::Invalid);
            }
            for (const float depth : obs.axialDepthM) {
                EXPECT_TRUE(isNaN(depth));
            }

            // 来源明确确认 noReturn 后才允许 ConfirmedNoTarget。
            frame.noReturnConfirmed = true;
            obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::ConfirmedNoTarget);
            EXPECT_EQ(obs.validZoneCount, 0u);
            EXPECT_EQ(obs.noTargetZoneCount, geometry.zoneCount());
            EXPECT_EQ(obs.invalidZoneCount, 0u);
            for (const TmfZoneState state : obs.zoneStates) {
                EXPECT_EQ(state, TmfZoneState::ConfirmedNoTarget);
            }
            for (const float depth : obs.axialDepthM) {
                EXPECT_TRUE(isNaN(depth));
            }
        }
    }
}

TEST(TmfTest, ProcessorNoReturnWithUncertainZonesIsNeverConfirmedNoTarget) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = makeConfig(zones);
        const Tmf8829Geometry geometry(config);
        const Tmf8829Processor processor(config);

        // 1) uint16 mm 的 65535 无效码污染。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::SlantMillimeters);
            frame.noReturnConfirmed = true;
            frame.encodedValues[geometry.index(0, 0)] = 65535.0f;
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(obs.validZoneCount, 0u);
            EXPECT_EQ(obs.noTargetZoneCount, geometry.zoneCount() - 1u);
            EXPECT_EQ(obs.invalidZoneCount, 1u);
            EXPECT_EQ(obs.zoneStates[geometry.index(0, 0)], TmfZoneState::Invalid);
            EXPECT_EQ(obs.zoneStates[geometry.index(0, 1)], TmfZoneState::ConfirmedNoTarget);
            EXPECT_TRUE(isNaN(obs.axialDepthM[geometry.index(0, 0)]));
        }

        // 2) NaN/inf/负值/掩码无效都算污染，不得当作无回波零。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::AxialMeters);
            frame.noReturnConfirmed = true;
            frame.encodedValues[geometry.index(0, 1)] = std::numeric_limits<float>::quiet_NaN();
            frame.encodedValues[geometry.index(0, 2)] = std::numeric_limits<float>::infinity();
            frame.encodedValues[geometry.index(0, 3)] = -1.0f;
            frame.zoneValidMask.assign(geometry.zoneCount(), 1);
            frame.zoneValidMask[geometry.index(0, 4)] = 0;  // 值为 0 但掩码无效 -> 污染
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(obs.validZoneCount, 0u);
            EXPECT_EQ(obs.invalidZoneCount, 4u);
            EXPECT_EQ(obs.noTargetZoneCount, geometry.zoneCount() - 4u);
            for (const std::size_t index : {geometry.index(0, 1), geometry.index(0, 2), geometry.index(0, 3),
                                            geometry.index(0, 4)}) {
                EXPECT_EQ(obs.zoneStates[index], TmfZoneState::Invalid);
                EXPECT_TRUE(isNaN(obs.axialDepthM[index]));
            }
            EXPECT_EQ(obs.zoneStates[geometry.index(0, 5)], TmfZoneState::ConfirmedNoTarget);
        }

        // 3) 全零掩码（非空、长度匹配）：每区 mask=0 均无效，不能确认无目标。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::AxialMillimeters);
            frame.noReturnConfirmed = true;
            frame.zoneValidMask.assign(geometry.zoneCount(), 0);
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(obs.validZoneCount, 0u);
            EXPECT_EQ(obs.noTargetZoneCount, 0u);
            EXPECT_EQ(obs.invalidZoneCount, geometry.zoneCount());
        }

        // 4) 仅一个掩码无效的零值区也足以把整帧降为 InvalidMeasurement。
        {
            TmfRawFrame frame = makeFrame(zones, TmfEncoding::AxialMillimeters);
            frame.noReturnConfirmed = true;
            frame.zoneValidMask.assign(geometry.zoneCount(), 1);
            frame.zoneValidMask[geometry.index(9, 9)] = 0;
            const TmfObservation obs = processor.process(frame);
            ASSERT_EQ(obs.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(obs.invalidZoneCount, 1u);
            EXPECT_EQ(obs.noTargetZoneCount, geometry.zoneCount() - 1u);
            EXPECT_EQ(obs.zoneStates[geometry.index(9, 9)], TmfZoneState::Invalid);
        }
    }
}

TEST(TmfTest, ProcessorValidEchoWinsOverNoReturnAndPollution) {
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const config::TmfConfig config = makeConfig(zones);
        const Tmf8829Geometry geometry(config);
        const Tmf8829Processor processor(config);
        for (const TmfEncoding encoding : {TmfEncoding::SlantMillimeters, TmfEncoding::AxialMeters}) {
            TmfRawFrame frame = makeFrame(zones, encoding);
            frame.noReturnConfirmed = true;
            const std::size_t idxTarget = geometry.index(2, 2);
            const std::size_t idxPollution = geometry.index(2, 3);
            const bool millimeters = encoding == TmfEncoding::SlantMillimeters;
            frame.encodedValues[idxTarget] = millimeters ? 1500.0f : 1.5f;
            frame.encodedValues[idxPollution] =
                millimeters ? 65535.0f : std::numeric_limits<float>::quiet_NaN();
            const TmfObservation obs = processor.process(frame);
            // 只要存在有效回波即 ValidMeasurements；污染区仍计 Invalid，不能吞掉。
            ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
            EXPECT_EQ(obs.validZoneCount, 1u);
            EXPECT_EQ(obs.invalidZoneCount, 1u);
            EXPECT_EQ(obs.noTargetZoneCount, geometry.zoneCount() - 2u);
            EXPECT_EQ(obs.zoneStates[idxTarget], TmfZoneState::Target);
            EXPECT_EQ(obs.zoneStates[idxPollution], TmfZoneState::Invalid);
            const double expected = millimeters ? 1.5 * geometry.axialFactor()[idxTarget] : 1.5;
            EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idxTarget]), expected, kTolM);
            EXPECT_TRUE(isNaN(obs.axialDepthM[idxPollution]));
        }
    }
}

TEST(TmfTest, ProcessorRejectsInvalidStructure) {
    const config::TmfConfig config = makeConfig(32);
    const Tmf8829Processor processor(config);
    const std::size_t zoneCount = 32u * 32u;

    auto expectInvalid = [&processor](TmfRawFrame frame, const std::string& part) {
        try {
            const TmfObservation obs = processor.process(frame);
            (void)obs;
            FAIL() << "expected std::invalid_argument containing '" << part << "'";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(part), std::string::npos) << error.what();
        }
    };

    for (const std::uint8_t badZones : {std::uint8_t{0}, std::uint8_t{8}, std::uint8_t{24}, std::uint8_t{64}}) {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.zonesPerSide = badZones;
        frame.encodedValues.assign(static_cast<std::size_t>(badZones) * badZones, 0.0f);
        expectInvalid(frame, "zonesPerSide");
    }

    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.encoding = static_cast<TmfEncoding>(99);
        expectInvalid(frame, "encoding");
    }
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.encodedValues.pop_back();
        expectInvalid(frame, "encodedValues");
    }
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.encodedValues.push_back(0.0f);
        expectInvalid(frame, "encodedValues");
    }
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.zoneValidMask.assign(zoneCount - 1, 1);
        expectInvalid(frame, "zoneValidMask");
    }
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.zoneValidMask.assign(zoneCount + 1, 1);
        expectInvalid(frame, "zoneValidMask");
    }

    // 空 mask（未提供）与匹配长度 mask 都接受；空标定版本原样保留。
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.calibrationVersion.clear();
        const TmfObservation obs = processor.process(frame);
        EXPECT_EQ(obs.status, TmfFrameStatus::ConfirmedNoTarget);
        EXPECT_TRUE(obs.calibrationVersion.empty());
    }
    {
        TmfRawFrame frame = makeFrame(32, TmfEncoding::AxialMeters);
        frame.noReturnConfirmed = true;
        frame.zoneValidMask.assign(zoneCount, 1);
        const TmfObservation obs = processor.process(frame);
        EXPECT_EQ(obs.status, TmfFrameStatus::ConfirmedNoTarget);
    }
}

TEST(TmfTest, ProcessorSupportsBothZoneModesFromOneInstance) {
    const config::TmfConfig config = makeConfig(32);
    const Tmf8829Processor processor(config);
    for (const std::uint8_t zones : {std::uint8_t{16}, std::uint8_t{32}}) {
        const Tmf8829Geometry geometry(makeConfig(zones));
        TmfRawFrame frame = makeFrame(zones, TmfEncoding::SlantMillimeters);
        const std::size_t idx = geometry.index(3, 0);
        frame.encodedValues[idx] = 1250.0f;
        frame.noReturnConfirmed = false;
        const TmfObservation obs = processor.process(frame);
        ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
        EXPECT_EQ(obs.zonesPerSide, zones);
        EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idx]), 1.25 * geometry.axialFactor()[idx], kTolM);
    }

    // 用 16x16 几何构造的处理器同样可解码 32x32 帧（轴向因子按帧 zones 选择）。
    const Tmf8829Geometry geometry16(makeConfig(16));
    const Tmf8829Processor processor16(geometry16);
    const Tmf8829Geometry geometry32(makeConfig(32));
    TmfRawFrame frame = makeFrame(32, TmfEncoding::SlantMillimeters);
    const std::size_t idx = geometry32.index(3, 0);
    frame.encodedValues[idx] = 1250.0f;
    frame.noReturnConfirmed = false;
    const TmfObservation obs = processor16.process(frame);
    ASSERT_EQ(obs.status, TmfFrameStatus::ValidMeasurements);
    EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idx]), 1.25 * geometry32.axialFactor()[idx], kTolM);
}

TEST(TmfTest, ProcessorObservationOwnsRawCopy) {
    const config::TmfConfig config = makeConfig(16);
    const Tmf8829Geometry geometry(config);
    const Tmf8829Processor processor(config);
    TmfRawFrame frame = makeFrame(16, TmfEncoding::AxialMeters);
    const std::size_t idx = geometry.index(7, 7);
    frame.encodedValues[idx] = 1.0f;
    frame.calibrationVersion = "raw-version";
    const TmfObservation obs = processor.process(frame);
    frame.encodedValues[idx] = 9.0f;
    frame.calibrationVersion = "mutated";
    EXPECT_FLOAT_EQ(obs.raw.encodedValues[idx], 1.0f);
    EXPECT_EQ(obs.raw.calibrationVersion, "raw-version");
    EXPECT_EQ(obs.calibrationVersion, "raw-version");
    EXPECT_NEAR(static_cast<double>(obs.axialDepthM[idx]), 1.0, kTolM);
}

TEST(TmfTest, ClassifyTmfInputAgeAndFreshnessPrecedence) {
    const config::TmfConfig config = makeConfig(16);
    const Tmf8829Geometry geometry(config);
    const Tmf8829Processor processor(config);
    const RuntimeTime sampleTime = RuntimeTime::fromNanoseconds(100'000'000'000LL);
    const Duration freshness = milliseconds(200);
    TmfRawFrame frame = makeFrame(16, TmfEncoding::AxialMeters);
    frame.header.sampleTime = sampleTime;
    frame.encodedValues[geometry.index(7, 7)] = 1.0f;
    const TmfObservation valid = processor.process(frame);
    ASSERT_EQ(valid.status, TmfFrameStatus::ValidMeasurements);

    // 年龄恰好等于 freshness 仍新鲜；超过 1 ns 即 Stale。
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime, freshness), TmfInputState::ValidMeasurements);
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime + freshness, freshness),
              TmfInputState::ValidMeasurements);
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime + freshness + std::chrono::nanoseconds{1}, freshness),
              TmfInputState::Stale);
    // 未来时间戳（负年龄）为 Stale。
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime - std::chrono::nanoseconds{1}, freshness),
              TmfInputState::Stale);

    // 无新帧：新鲜时 NoNewData；一旦过期仍按 Stale（先判年龄）。
    EXPECT_EQ(classifyTmfInput(valid, false, sampleTime, freshness), TmfInputState::NoNewData);
    EXPECT_EQ(classifyTmfInput(valid, false, sampleTime + freshness, freshness), TmfInputState::NoNewData);
    EXPECT_EQ(classifyTmfInput(valid, false, sampleTime + freshness + std::chrono::nanoseconds{1}, freshness),
              TmfInputState::Stale);
    EXPECT_EQ(classifyTmfInput(valid, false, sampleTime - std::chrono::nanoseconds{1}, freshness),
              TmfInputState::Stale);

    // freshness = 0：仅 sampleTime 当刻新鲜。
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime, milliseconds(0)), TmfInputState::ValidMeasurements);
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime + std::chrono::nanoseconds{1}, milliseconds(0)),
              TmfInputState::Stale);
}

TEST(TmfTest, ClassifyTmfInputMapsFrameStatusAndNoNewData) {
    const config::TmfConfig config = makeConfig(16);
    const Tmf8829Geometry geometry(config);
    const Tmf8829Processor processor(config);
    const RuntimeTime sampleTime = RuntimeTime::fromNanoseconds(50'000'000'000LL);
    const Duration freshness = milliseconds(200);

    TmfRawFrame validFrame = makeFrame(16, TmfEncoding::AxialMeters);
    validFrame.header.sampleTime = sampleTime;
    validFrame.encodedValues[geometry.index(7, 7)] = 1.0f;
    const TmfObservation valid = processor.process(validFrame);
    ASSERT_EQ(valid.status, TmfFrameStatus::ValidMeasurements);
    EXPECT_EQ(classifyTmfInput(valid, true, sampleTime, freshness), TmfInputState::ValidMeasurements);
    EXPECT_EQ(classifyTmfInput(valid, false, sampleTime, freshness), TmfInputState::NoNewData);

    TmfRawFrame noTargetFrame = makeFrame(16, TmfEncoding::AxialMeters);
    noTargetFrame.header.sampleTime = sampleTime;
    noTargetFrame.noReturnConfirmed = true;
    const TmfObservation noTarget = processor.process(noTargetFrame);
    ASSERT_EQ(noTarget.status, TmfFrameStatus::ConfirmedNoTarget);
    EXPECT_EQ(classifyTmfInput(noTarget, true, sampleTime, freshness), TmfInputState::ConfirmedNoTarget);
    EXPECT_EQ(classifyTmfInput(noTarget, false, sampleTime, freshness), TmfInputState::NoNewData);

    TmfRawFrame invalidFrame = makeFrame(16, TmfEncoding::AxialMeters);
    invalidFrame.header.sampleTime = sampleTime;
    invalidFrame.noReturnConfirmed = false;  // 全零未确认 -> InvalidMeasurement
    const TmfObservation invalid = processor.process(invalidFrame);
    ASSERT_EQ(invalid.status, TmfFrameStatus::InvalidMeasurement);
    EXPECT_EQ(classifyTmfInput(invalid, true, sampleTime, freshness), TmfInputState::InvalidMeasurement);
    EXPECT_EQ(classifyTmfInput(invalid, false, sampleTime, freshness), TmfInputState::NoNewData);

    // 过期优先于帧内容：无效帧过期仍为 Stale，不能因无新帧变 NoNewData。
    const RuntimeTime staleNow = sampleTime + freshness + std::chrono::nanoseconds{1};
    EXPECT_EQ(classifyTmfInput(invalid, true, staleNow, freshness), TmfInputState::Stale);
    EXPECT_EQ(classifyTmfInput(invalid, false, staleNow, freshness), TmfInputState::Stale);
}
