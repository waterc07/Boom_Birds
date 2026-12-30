// ForwardGuard 单元测试：投影、姿态/航向、走廊、停机距离与安全状态映射。
//
// 数值容差说明：TmfObservation::axialDepthM 为 float，且 Eigen/三角换算存在舍入；
// 米制距离断言统一使用 1e-6 m 容差。测试不依赖 ROS/Gazebo/设备或系统时钟。
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/AlgorithmConfig.hpp"
#include "perception/tof/ForwardGuard.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"

using namespace boomBirds;

namespace {

constexpr double kTolM = 1.0e-6;
constexpr std::uint8_t kZones = 16;
const RuntimeTime kSampleTime = RuntimeTime::fromSeconds(10.0);
const RuntimeTime kNow = RuntimeTime::fromSeconds(10.0);
const Duration kFreshness = milliseconds(200);

config::TmfConfig tmfConfig(std::uint8_t zones = kZones) {
    config::TmfConfig config;
    config.zonesPerSide = zones;
    return config;
}

Vec3 legacyOffset() {
    return Vec3{0.05608412694438869, 0.00082871272153067, 0.01911856477543360};
}

Tmf8829Geometry makeGeometry(std::uint8_t zones = kZones) {
    return Tmf8829Geometry(tmfConfig(zones), legacyOffset());
}

NavigationState makeNavigation(const Vec3& position = Vec3::Zero(), const Vec3& velocity = Vec3::Zero(),
                               double yawEnuRad = 0.0) {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = kNow;
    navigation.positionEnuM = position;
    navigation.velocityEnuMps = velocity;
    navigation.yawEnuRad = yawEnuRad;
    return navigation;
}

VehicleTelemetry makeTelemetry(const Quaternion& attitude = Quaternion::Identity(), bool valid = true) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = valid;
    telemetry.header.sampleTime = kNow;
    telemetry.attitudeBodyFluToWorldEnu = attitude;
    return telemetry;
}

MissionReference makeTarget(double x, double y = 0.0) {
    MissionReference mission;
    mission.header.valid = true;
    mission.targetPositionEnuM = Vec3{x, y, 0.0};
    return mission;
}

TmfObservation makeObservation(const Tmf8829Geometry& geometry, TmfFrameStatus status,
                               const std::vector<std::pair<std::size_t, double>>& points = {},
                               RuntimeTime sampleTime = kSampleTime) {
    TmfObservation observation;
    observation.header.sampleTime = sampleTime;
    observation.header.valid = true;
    observation.zonesPerSide = geometry.zonesPerSide();
    observation.status = status;
    observation.sourceEncoding = TmfEncoding::AxialMeters;
    observation.raw.zonesPerSide = geometry.zonesPerSide();
    observation.raw.encoding = TmfEncoding::AxialMeters;
    observation.raw.encodedValues.assign(geometry.zoneCount(), 0.0f);
    observation.axialDepthM.assign(geometry.zoneCount(), std::numeric_limits<float>::quiet_NaN());
    observation.zoneStates.assign(geometry.zoneCount(), TmfZoneState::Invalid);
    if (status == TmfFrameStatus::ConfirmedNoTarget) {
        observation.zoneStates.assign(geometry.zoneCount(), TmfZoneState::ConfirmedNoTarget);
        observation.noTargetZoneCount = static_cast<std::uint32_t>(geometry.zoneCount());
    } else if (status == TmfFrameStatus::InvalidMeasurement) {
        // 无效帧可携带看似合理的深度；guard 必须以帧状态为准，不得使用这些值。
        observation.invalidZoneCount = static_cast<std::uint32_t>(geometry.zoneCount());
        for (const auto& [index, depth] : points) {
            observation.axialDepthM[index] = static_cast<float>(depth);
        }
    } else {
        // 有效的真实帧应明确区分“目标”“确认无目标”和“无效/未知”分区；测试默认把
        // 未列出的分区视为已确认无目标，从而满足 coverage 策略。需要构造无效分区时
        // 由用例显式改写 zoneStates/计数。
        observation.zoneStates.assign(geometry.zoneCount(), TmfZoneState::ConfirmedNoTarget);
        observation.noTargetZoneCount = static_cast<std::uint32_t>(geometry.zoneCount());
        for (const auto& [index, depth] : points) {
            observation.axialDepthM[index] = static_cast<float>(depth);
            observation.zoneStates[index] = TmfZoneState::Target;
            ++observation.validZoneCount;
            --observation.noTargetZoneCount;
        }
    }
    return observation;
}

double expectedNearestDynamic(const Tmf8829Geometry& geometry, std::size_t index, double axialDepthM) {
    const Vec3 local = geometry.rays()[index] * axialDepthM + geometry.offsetBodyFluM();
    return std::hypot(local.x(), local.y());
}

ForwardGuardResult evaluate(const ForwardGuard& guard, const TmfObservation& observation,
                            const NavigationState& navigation, const VehicleTelemetry& telemetry,
                            const MissionReference& mission, RuntimeTime now = kNow, bool hasNewFrame = true) {
    return guard.evaluate(observation, navigation, telemetry, mission, now, hasNewFrame);
}


TEST(ForwardGuardTest, SparseValidFrameIsBlockedByCoveragePolicy) {
    // F-02 复现：32x32 仅 1 个远端（走廊外）分区有效、其余 1023 个无效/未知。
    const Tmf8829Geometry geometry = makeGeometry(32);
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t corner = geometry.index(0, 0);
    TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{corner, 2.5}});
    // 将默认为“确认无目标”的分区改为无效/未知：1 valid + 1023 invalid。
    observation.zoneStates.assign(geometry.zoneCount(), TmfZoneState::Invalid);
    observation.zoneStates[corner] = TmfZoneState::Target;
    observation.noTargetZoneCount = 0;
    observation.validZoneCount = 1;
    observation.invalidZoneCount = static_cast<std::uint32_t>(geometry.zoneCount() - 1);
    const ForwardGuardResult result =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(2.0, 0.0));
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.reason, "insufficient_valid_zone_coverage");
    EXPECT_EQ(result.lanePointCount, 0u);
    EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
}

TEST(ForwardGuardTest, UnknownZoneInCorridorBlocksEvenWithSufficientCoverage) {
    // 覆盖率达到阈值，但走廊近场存在未知分区 -> 不得 Clear。
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t corner = geometry.index(0, 0);
    TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{corner, 2.0}});
    const std::size_t center = geometry.index(7, 7);
    ASSERT_EQ(observation.zoneStates[center], TmfZoneState::ConfirmedNoTarget);
    observation.zoneStates[center] = TmfZoneState::Invalid;
    --observation.noTargetZoneCount;
    ++observation.invalidZoneCount;
    const ForwardGuardResult result =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(5.0, 0.0));
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.reason, "invalid_zone_in_corridor");
}

TEST(ForwardGuardTest, CoveragePolicyAllowsMinimumBoundaryAndRejectsBelow) {
    const Tmf8829Geometry geometry = makeGeometry();
    config::ForwardGuardConfig config;
    config.minimumValidZoneRatio = 0.5;
    const ForwardGuard guard(config, geometry);
    const std::size_t corner = geometry.index(0, 0);
    TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{corner, 2.0}});
    const std::size_t half = geometry.zoneCount() / 2;
    const std::size_t toInvalid = geometry.zoneCount() - half;
    // 将恰好一半分区改为无效（zoneStates 与计数同步）：0.5 边界允许（随后因走廊未知阻塞）。
    for (std::size_t k = 0; k < toInvalid; ++k) {
        const std::size_t index = (corner + 1 + k) % geometry.zoneCount();
        ASSERT_EQ(observation.zoneStates[index], TmfZoneState::ConfirmedNoTarget);
        observation.zoneStates[index] = TmfZoneState::Invalid;
        --observation.noTargetZoneCount;
        ++observation.invalidZoneCount;
    }
    ASSERT_EQ(observation.validZoneCount, 1u);
    ASSERT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(half - 1));
    ASSERT_EQ(observation.invalidZoneCount, static_cast<std::uint32_t>(toInvalid));
    const ForwardGuardResult atBoundary =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(5.0, 0.0));
    EXPECT_NE(atBoundary.reason, "insufficient_valid_zone_coverage");
    // 再多一个无效区：有效覆盖低于 0.5 -> 覆盖不足阻塞。
    for (std::size_t index = 0; index < geometry.zoneCount(); ++index) {
        if (observation.zoneStates[index] == TmfZoneState::ConfirmedNoTarget) {
            observation.zoneStates[index] = TmfZoneState::Invalid;
            --observation.noTargetZoneCount;
            ++observation.invalidZoneCount;
            break;
        }
    }
    const ForwardGuardResult below =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(5.0, 0.0));
    EXPECT_EQ(below.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(below.reason, "insufficient_valid_zone_coverage");
}


TEST(ForwardGuardTest, AngledUnknownZoneCrossingNearCorridorIsBlocked) {
    // G-02 回归：未知区斜射线只在近场（约 0.3–0.4 m）穿过走廊，
    // 仅按 near/far 两点采样会漏检；0.05 m 步长扫描必须阻塞。
    const Tmf8829Geometry geometry = makeGeometry(32);
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t corner = geometry.index(0, 0);
    TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{corner, 2.5}});
    const std::size_t angled = geometry.index(15, 7);
    ASSERT_EQ(observation.zoneStates[angled], TmfZoneState::ConfirmedNoTarget);
    observation.zoneStates[angled] = TmfZoneState::Invalid;
    --observation.noTargetZoneCount;
    ++observation.invalidZoneCount;
    const ForwardGuardResult result =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(2.0, 0.0));
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.reason, "invalid_zone_in_corridor");
}

TEST(ForwardGuardTest, InconsistentZoneCountsAreRejected) {
    // G-06 回归：Guard 不得盲信聚合计数；zoneStates 与计数矛盾时按 InvalidData 处理。
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
    --observation.noTargetZoneCount;
    ++observation.invalidZoneCount;
    const ForwardGuardResult result =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(5.0, 0.0));
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.reason, "observation_zone_state_count_mismatch");
}

}  // namespace

TEST(ForwardGuardTest, ProjectionAtIdentityAttitudeFindsObstacleInTargetLeg) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
    const ForwardGuardResult result =
        evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(5.0, 0.0));

    EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
    EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
    ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
    EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 1.0), kTolM);
    EXPECT_EQ(result.lanePointCount, 1u);
    EXPECT_NEAR(result.requiredStopDistanceM, 0.15, kTolM);
    EXPECT_EQ(result.reason, "obstacle_in_target_leg");
}

TEST(ForwardGuardTest, StaticCorridorUsesYawAndStopMargin) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation farEcho =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
    const MissionReference atSelf = makeTarget(0.0, 0.0);

    // 目标在当前位置 -> 退回沿 nav.yaw 的静态走廊；目标航段阈值 0 + 0.14。
    {
        const ForwardGuardResult result =
            evaluate(guard, farEcho, makeNavigation(), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        // 静态走廊距离为沿航向纵向距离 d·forward（非水平欧氏距离）。
        const double expectedLongitudinal = 1.0 + legacyOffset().x();
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedLongitudinal, kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
        EXPECT_EQ(result.reason, "clear");
    }

    // 航向旋转 90 deg：机体前方回波落在航向侧方，不在走廊内。
    {
        const ForwardGuardResult result =
            evaluate(guard, farEcho, makeNavigation(Vec3::Zero(), Vec3::Zero(), kPi * 0.5),
                     makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }

    // 静止时的近距回波在停机距离/目标航段阈值内 -> Obstacle。
    {
        const TmfObservation closeEcho =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.05}});
        const ForwardGuardResult result =
            evaluate(guard, closeEcho, makeNavigation(), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_LE(*result.nearestLaneDistanceM, result.requiredStopDistanceM);
        EXPECT_NEAR(result.requiredStopDistanceM, 0.15, kTolM);
        EXPECT_EQ(result.reason, "obstacle_within_stop_distance_and_target_leg");
    }
}

TEST(ForwardGuardTest, StopDistanceFollowsReactionBrakingAndMargin) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const MissionReference atSelf = makeTarget(0.0, 0.0);
    // F-17：默认 Guard 制动假设与控制器 maxAccelerationMps2(0.3) 一致。
    const double stopAtOne = 0.2 + 1.0 / (2.0 * 0.3) + 0.15;  // 2.016666...
    const double stopAtTwo = 2.0 * 0.2 + 4.0 / (2.0 * 0.3) + 0.15;  // 7.216666...

    // 速度 1 m/s：0.2 m 前轴深度 -> 纵向约 0.256 m <= 停机距离，且超过目标航段阈值 0.14。
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.2}});
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_NEAR(result.requiredStopDistanceM, stopAtOne, kTolM);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, 0.2 + legacyOffset().x(), kTolM);
        EXPECT_EQ(result.reason, "obstacle_within_stop_distance");
    }

    // 同一速度下 2.2 m 前轴深度：纵向约 2.256 m > 停机距离 2.0167 m，且 > 目标航段阈值 -> Clear。
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 2.2}});
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_NEAR(result.requiredStopDistanceM, stopAtOne, kTolM);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, 2.2 + legacyOffset().x(), kTolM);
        EXPECT_EQ(result.reason, "clear");
    }

    // 速度 2 m/s：默认 16 分区几何在 ~4.6 m 之外中心射线已超出 0.165 m 垂直走廊，无法用默认
    // 几何验证“停机距离外仍 Clear”。这里用加宽垂直/横向走廊的配置隔离验证停机距离规则本身：
    // 7.0 m 回波 <= 7.2167 m 停机距离 -> Obstacle；7.35 m 位于速度走廊
    // [0, stop+minLaneLength=7.4967 m] 内、超出停机距离 -> Clear（lanePointCount==1）。
    config::ForwardGuardConfig wide;
    wide.verticalHalfHeightM = 0.5;
    wide.laneHalfWidthM = 0.5;
    const ForwardGuard wideGuard(wide, geometry);
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 7.0}});
        const ForwardGuardResult result = evaluate(
            wideGuard, observation, makeNavigation(Vec3::Zero(), Vec3{2.0, 0.0, 0.0}), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_NEAR(result.requiredStopDistanceM, stopAtTwo, kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
        EXPECT_EQ(result.reason, "obstacle_within_stop_distance");
    }
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 7.35}});
        const ForwardGuardResult result = evaluate(
            wideGuard, observation, makeNavigation(Vec3::Zero(), Vec3{2.0, 0.0, 0.0}), makeTelemetry(), atSelf);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_NEAR(result.requiredStopDistanceM, stopAtTwo, kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_GT(*result.nearestLaneDistanceM, stopAtTwo);
        EXPECT_EQ(result.reason, "clear");
    }
}

TEST(ForwardGuardTest, CorridorFiltersHeightAndLateralAndChecksTargetLeg) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const MissionReference target = makeTarget(5.0, 0.0);

    // 近处中央回波：位于目标航段 (1.05 m <= 5 m + 0.14 m) -> Obstacle。
    {
        const std::size_t center = geometry.index(7, 7);
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.3}});
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.reason, "obstacle_in_target_leg");
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 0.3), kTolM);
    }

    // 侧方回波（col 0, 约 0.63 m 横向）：不在 0.14 m 走廊内。
    {
        const std::size_t lateral = geometry.index(7, 0);
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{lateral, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }

    // 上方回波（row 0, 约 0.49 m 高）：超出 verticalHalfHeightM=0.165。
    {
        const std::size_t high = geometry.index(0, 7);
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{high, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }
}

TEST(ForwardGuardTest, TelemetryPitchCompensationUsesCurrentAttitude) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    // row 2 的射线在 +20 deg 俯仰下映射到世界高度带内；identity 时 z≈0.365 m 被高度带排除。
    const std::size_t index = geometry.index(2, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{index, 1.0}}, kSampleTime);
    const Quaternion pitch = Quaternion{Eigen::AngleAxisd{20.0 * kPi / 180.0, Vec3::UnitY()}};
    const VehicleTelemetry pitchedTelemetry = makeTelemetry(pitch, true);
    const NavigationState navigation = makeNavigation();
    const MissionReference target = makeTarget(5.0, 0.0);

    const Vec3 local = geometry.rays()[index] * 1.0 + geometry.offsetBodyFluM();
    const Vec3 world = pitch * local;
    ASSERT_LT(std::abs(world.z()), 0.165);
    const double expectedNearest = std::hypot(world.x(), world.y());

    // 采样时刻 10.0 s、评估时刻 now=10.1 s：只做新鲜度检查，姿态取当前 telemetry，
    // 不移植旧 TofInput._at 的历史姿态插值。
    {
        const ForwardGuardResult result = evaluate(guard, observation, navigation, pitchedTelemetry, target,
                                                   kSampleTime + milliseconds(100), true);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearest, kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
    }

    // 同一射线、identity 姿态：z 超出 0.165 m 高度带 -> 被过滤，Clear。
    {
        const ForwardGuardResult result = evaluate(guard, observation, navigation,
                                                   makeTelemetry(Quaternion::Identity(), true), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }
}

TEST(ForwardGuardTest, NavRollFallbackCompensationUsesHeightBand) {
    const Tmf8829Geometry geometry = makeGeometry();
    config::ForwardGuardConfig config;
    config.verticalHalfHeightM = 0.10;
    const ForwardGuard guard(config, geometry);
    // row 4 中央回波：机体系 z≈0.129 m；identity 被 0.10 m 高度带排除，
    // 滚转 60 deg 后世界 z≈0.084 m，进入高度带与 0.14 m 走廊。
    const std::size_t index = geometry.index(4, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{index, 0.5}});
    const Quaternion roll = Quaternion{Eigen::AngleAxisd{60.0 * kPi / 180.0, Vec3::UnitX()}};
    const Vec3 local = geometry.rays()[index] * 0.5 + geometry.offsetBodyFluM();
    const Vec3 world = roll * local;
    ASSERT_LT(std::abs(world.z()), config.verticalHalfHeightM);
    const double expectedNearest = std::hypot(world.x(), world.y());

    // nav 姿态非单位阵且 telemetry 未标记有效 -> 使用 nav 姿态。
    NavigationState rolledNavigation = makeNavigation();
    rolledNavigation.attitudeBodyFluToWorldEnu = roll;
    {
        const ForwardGuardResult result =
            evaluate(guard, observation, rolledNavigation, makeTelemetry(Quaternion::Identity(), false),
                     makeTarget(5.0, 0.0));
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearest, kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
    }
    {
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(Quaternion::Identity(), false),
                     makeTarget(5.0, 0.0));
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }
}

TEST(ForwardGuardTest, TargetDirectionControlsCorridor) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});

    // 目标在前方 +x：回波在目标走廊内。
    {
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), makeTarget(2.0, 0.0));
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 1.0), kTolM);
    }

    // 目标在 +y（即使 nav.yaw=90 deg 指向 +y），机体 +x 回波落在目标走廊侧方 -> Clear。
    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3::Zero(), kPi * 0.5), makeTelemetry(),
            makeTarget(0.0, 2.0));
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    }
}

TEST(ForwardGuardTest, VelocityPathCoversStopDistanceBeyondTargetSpan) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    // 目标仅 0.3 m 在前；回波在 0.4 m 前轴深度（水平约 0.456 m），超出目标走廊，
    // 但速度 1 m/s 时位于速度前冲走廊且 <= 停机距离 2.0167 m（F-17 后制动减速度 0.3）。
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.4}});
    const MissionReference nearTarget = makeTarget(0.3, 0.0);

    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), makeTelemetry(), nearTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_NEAR(result.requiredStopDistanceM, 0.2 + 1.0 / (2.0 * 0.3) + 0.15, kTolM);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 0.4), kTolM);
        EXPECT_EQ(result.reason, "obstacle_within_stop_distance");
    }
    // 无速度时没有速度路径，也不在 0.3 m 目标走廊内 -> Clear。
    {
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), nearTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    }
}

TEST(ForwardGuardTest, DockingNarrowCorridorUsesRadiusAndSpeedThresholds) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    // row 7 col 6, depth 0.9：横向+高度约 0.124 m，落在普通 0.14 m 与库位 0.116 m 之间。
    const std::size_t edge = geometry.index(7, 6);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{edge, 0.9}});
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation centered =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.9}});

    MissionReference dockingTarget = makeTarget(1.0, 0.0);
    dockingTarget.docking = true;  // MissionManager 仅在返航/降落阶段置位（目标=home）
    MissionReference approachTarget = makeTarget(1.0, 0.0);  // 普通近距航点，非库位
    MissionReference farDockingTarget = makeTarget(2.0, 0.0);
    farDockingTarget.docking = true;

    // 库位：目标 1.0 m（< dockingRadius 1.35 m）、速度 0.5 m/s（< 0.8 m/s）-> 窄走廊 0.116 m，
    // 横向约 0.124 m 的边缘回波被排除。
    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{0.5, 0.0, 0.0}), makeTelemetry(),
            dockingTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    }
    // F-09 兼容：同一几何/速度/距离，但目标只是普通近距航点（docking=false）-> 普通走廊
    // 0.14 m，边缘回波命中 -> Obstacle（旧实现：只有 target==home 才收窄）。
    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{0.5, 0.0, 0.0}), makeTelemetry(),
            approachTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, edge, 0.9), kTolM);
    }
    // 同一位置与速度，库位目标 2.0 m（> 1.35 m）：普通走廊 0.14 m，边缘回波命中 -> Obstacle。
    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{0.5, 0.0, 0.0}), makeTelemetry(),
            farDockingTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_LE(*result.nearestLaneDistanceM, 2.0 + 0.14 + kTolM);
    }
    // 仍在库位半径内，但速度 1.0 m/s（>= 0.8 m/s）：恢复普通宽度并随速度展开到约 0.147 m。
    {
        const ForwardGuardResult result = evaluate(
            guard, observation, makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), makeTelemetry(),
            dockingTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.lanePointCount, 1u);
    }
    // 库位窄走廊仍能捕获正前方（中央）回波。
    {
        const ForwardGuardResult result = evaluate(
            guard, centered, makeNavigation(Vec3::Zero(), Vec3{0.5, 0.0, 0.0}), makeTelemetry(),
            dockingTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 0.9), kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
    }
}

TEST(ForwardGuardTest, ConfirmedNoTargetIsNoTargetNotObstacle) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const TmfObservation observation = makeObservation(geometry, TmfFrameStatus::ConfirmedNoTarget);
    const ForwardGuardResult result = evaluate(
        guard, observation, makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), makeTelemetry(),
        makeTarget(5.0, 0.0));
    EXPECT_EQ(result.status, ForwardGuardStatus::NoTarget);
    EXPECT_EQ(result.inputState, TmfInputState::ConfirmedNoTarget);
    EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    EXPECT_EQ(result.lanePointCount, 0u);
    EXPECT_NEAR(result.requiredStopDistanceM, 0.2 + 1.0 / (2.0 * 0.3) + 0.15, kTolM);
    EXPECT_EQ(result.reason, "confirmed_no_target");
}

TEST(ForwardGuardTest, InvalidMeasurementIsNeverTreatedAsFree) {
    const Tmf8829Geometry geometry = makeGeometry();
    const std::size_t center = geometry.index(7, 7);
    // 即使无效帧带有 0.1 m 的“看似危险”深度，也必须按 InvalidMeasurement 拒绝。
    const TmfObservation invalidWithDepth =
        makeObservation(geometry, TmfFrameStatus::InvalidMeasurement, {{center, 0.1}});
    const TmfObservation invalidEmpty = makeObservation(geometry, TmfFrameStatus::InvalidMeasurement);
    const NavigationState navigation = makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0});
    const MissionReference target = makeTarget(5.0, 0.0);

    for (const TmfObservation& observation : {invalidWithDepth, invalidEmpty}) {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.inputState, TmfInputState::InvalidMeasurement);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_EQ(result.reason, "invalid_measurement");
        EXPECT_NE(result.status, ForwardGuardStatus::Clear);
        EXPECT_NE(result.status, ForwardGuardStatus::NoTarget);
        EXPECT_NEAR(result.requiredStopDistanceM, 0.2 + 1.0 / (2.0 * 0.3) + 0.15, kTolM);
    }

    // stopOnInvalidTmf=false：仍返回 InvalidData，仅 reason 标注 not_stopping，绝不返回 Clear。
    config::ForwardGuardConfig continueConfig;
    continueConfig.stopOnInvalidTmf = false;
    const ForwardGuard continueGuard(continueConfig, geometry);
    const ForwardGuardResult result =
        evaluate(continueGuard, invalidWithDepth, navigation, makeTelemetry(), target);
    EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
    EXPECT_EQ(result.inputState, TmfInputState::InvalidMeasurement);
    EXPECT_NE(result.reason.find("not_stopping"), std::string::npos) << result.reason;
    EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    EXPECT_EQ(result.lanePointCount, 0u);
}

TEST(ForwardGuardTest, StaleInputIsNotTreatedAsFreeAndStopFlagOnlyChangesReason) {
    const Tmf8829Geometry geometry = makeGeometry();
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
    const NavigationState navigation = makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0});
    const MissionReference target = makeTarget(5.0, 0.0);
    const RuntimeTime staleNow = kSampleTime + kFreshness + std::chrono::nanoseconds{1};

    // 边界：age == freshness 仍新鲜，能检测到障碍。
    {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, makeTelemetry(), target, kSampleTime + kFreshness);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
    }
    // 超过 freshness 1 ns -> Stale，即使帧内有近距回波也不返回 Obstacle/Clear。
    {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, makeTelemetry(), target, staleNow);
        EXPECT_EQ(result.status, ForwardGuardStatus::Stale);
        EXPECT_EQ(result.inputState, TmfInputState::Stale);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_EQ(result.reason, "tmf_stale");
        EXPECT_NEAR(result.requiredStopDistanceM, 0.2 + 1.0 / (2.0 * 0.3) + 0.15, kTolM);
    }
    // 未来时间戳（负年龄）同样 Stale。
    {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
        const ForwardGuardResult result = evaluate(guard, observation, navigation, makeTelemetry(), target,
                                                   kSampleTime - std::chrono::nanoseconds{1});
        EXPECT_EQ(result.status, ForwardGuardStatus::Stale);
        EXPECT_EQ(result.inputState, TmfInputState::Stale);
    }
    // stopOnStaleTmf=false：状态仍为 Stale，仅 reason 标注 not_stopping。
    {
        config::ForwardGuardConfig continueConfig;
        continueConfig.stopOnStaleTmf = false;
        const ForwardGuard guard(continueConfig, geometry);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, makeTelemetry(), target, staleNow);
        EXPECT_EQ(result.status, ForwardGuardStatus::Stale);
        EXPECT_EQ(result.inputState, TmfInputState::Stale);
        EXPECT_NE(result.reason.find("not_stopping"), std::string::npos) << result.reason;
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }
    // 过期优先于帧内容：无效/无目标帧过期都归为 Stale。
    {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
        const TmfObservation invalid = makeObservation(geometry, TmfFrameStatus::InvalidMeasurement);
        const TmfObservation noTarget = makeObservation(geometry, TmfFrameStatus::ConfirmedNoTarget);
        EXPECT_EQ(evaluate(guard, invalid, navigation, makeTelemetry(), target, staleNow).status,
                  ForwardGuardStatus::Stale);
        EXPECT_EQ(evaluate(guard, noTarget, navigation, makeTelemetry(), target, staleNow).status,
                  ForwardGuardStatus::Stale);
    }
}

TEST(ForwardGuardTest, NoNewDataStillUsesFreshHeldObservation) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const NavigationState navigation = makeNavigation();
    const VehicleTelemetry telemetry = makeTelemetry();
    const RuntimeTime freshNow = kSampleTime + milliseconds(50);  // 年龄 50 ms < 200 ms

    // 新鲜的有效障碍帧 + 本周期无新帧 -> 仍按持有帧报告 Obstacle，不直接当空闲。
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, makeTarget(5.0, 0.0), freshNow, false);
        EXPECT_EQ(result.inputState, TmfInputState::NoNewData);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 1.0), kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
    }
    // 新鲜的有效无阻帧 + 无新帧 -> Clear（保留最近点统计）。
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, makeTarget(0.0, 0.0), freshNow, false);
        EXPECT_EQ(result.inputState, TmfInputState::NoNewData);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 1u);
    }
    // 新鲜的无目标帧 + 无新帧 -> NoTarget。
    {
        const TmfObservation observation = makeObservation(geometry, TmfFrameStatus::ConfirmedNoTarget);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, makeTarget(5.0, 0.0), freshNow, false);
        EXPECT_EQ(result.inputState, TmfInputState::NoNewData);
        EXPECT_EQ(result.status, ForwardGuardStatus::NoTarget);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    }
    // 新鲜但帧本身无效 + 无新帧 -> InvalidData，不因 NoNewData 放行。
    {
        const TmfObservation observation = makeObservation(geometry, TmfFrameStatus::InvalidMeasurement);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, makeTarget(5.0, 0.0), freshNow, false);
        EXPECT_EQ(result.inputState, TmfInputState::NoNewData);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.reason, "invalid_measurement");
    }
    // 超过 freshness 的无新帧 -> Stale（年龄优先）。
    {
        const TmfObservation observation =
            makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
        const ForwardGuardResult result = evaluate(
            guard, observation, navigation, telemetry, makeTarget(5.0, 0.0),
            kSampleTime + kFreshness + std::chrono::nanoseconds{1}, false);
        EXPECT_EQ(result.inputState, TmfInputState::Stale);
        EXPECT_EQ(result.status, ForwardGuardStatus::Stale);
    }
}

TEST(ForwardGuardTest, DisabledReturnsDisabledRegardlessOfInput) {
    const Tmf8829Geometry geometry = makeGeometry();
    config::ForwardGuardConfig config;
    config.enabled = false;
    const ForwardGuard guard(config, geometry);
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation obstacle =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 0.1}});
    const NavigationState navigation = makeNavigation(Vec3::Zero(), Vec3{1.0, 0.0, 0.0});
    const MissionReference target = makeTarget(5.0, 0.0);

    {
        const ForwardGuardResult result = evaluate(guard, obstacle, navigation, makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Disabled);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        EXPECT_EQ(result.reason, "forward_guard_disabled");
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
        EXPECT_NEAR(result.requiredStopDistanceM, 0.2 + 1.0 / (2.0 * 0.3) + 0.15, kTolM);
    }
    {
        const TmfObservation stale = makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, stale, navigation, makeTelemetry(), target, kSampleTime + milliseconds(500));
        EXPECT_EQ(result.status, ForwardGuardStatus::Disabled);
        EXPECT_EQ(result.inputState, TmfInputState::Stale);
    }
    {
        const TmfObservation invalid = makeObservation(geometry, TmfFrameStatus::InvalidMeasurement);
        const ForwardGuardResult result =
            evaluate(guard, invalid, navigation, makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Disabled);
        EXPECT_EQ(result.inputState, TmfInputState::InvalidMeasurement);
    }
}

TEST(ForwardGuardTest, EndToEndProcessorAllZeroAndEcho) {
    const Tmf8829Geometry geometry = makeGeometry();
    const Tmf8829Processor processor(tmfConfig());
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const NavigationState navigation = makeNavigation();
    const VehicleTelemetry telemetry = makeTelemetry();
    const MissionReference target = makeTarget(2.0, 0.0);
    const std::size_t center = geometry.index(7, 7);

    auto makeFrame = [&geometry]() {
        TmfRawFrame frame;
        frame.zonesPerSide = geometry.zonesPerSide();
        frame.encoding = TmfEncoding::AxialMeters;
        frame.encodedValues.assign(geometry.zoneCount(), 0.0f);
        frame.header.sampleTime = kSampleTime;
        frame.header.valid = true;
        return frame;
    };

    // 全零且无 noReturn 确认 -> InvalidMeasurement -> InvalidData，绝不 NoTarget/Clear。
    {
        TmfRawFrame frame = makeFrame();
        const TmfObservation observation = processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.inputState, TmfInputState::InvalidMeasurement);
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        EXPECT_EQ(result.lanePointCount, 0u);
    }
    // 全零且 noReturn 确认 -> ConfirmedNoTarget -> NoTarget。
    {
        TmfRawFrame frame = makeFrame();
        frame.noReturnConfirmed = true;
        const TmfObservation observation = processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ConfirmedNoTarget);
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, target);
        EXPECT_EQ(result.status, ForwardGuardStatus::NoTarget);
        EXPECT_EQ(result.inputState, TmfInputState::ConfirmedNoTarget);
    }
    // 中央区 1 m 回波，其余分区已确认无回波（noReturnConfirmed=true 与有效回波共存，
    // Processor 按 ValidMeasurements 并保留 ConfirmedNoTarget 计数）-> 覆盖完整 -> Obstacle。
    {
        TmfRawFrame frame = makeFrame();
        frame.noReturnConfirmed = true;
        frame.encodedValues[center] = 1.0f;
        const TmfObservation observation = processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        ASSERT_EQ(observation.validZoneCount, 1u);
        ASSERT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(geometry.zoneCount() - 1));
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, target);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 1.0), kTolM);
        EXPECT_EQ(result.lanePointCount, 1u);
    }
    // F-02：同一有效回波但其余分区“未确认的零”= 无效/未知 -> 不得 Clear/NoTarget，覆盖不足阻塞。
    {
        TmfRawFrame frame = makeFrame();
        frame.encodedValues[center] = 1.0f;
        const TmfObservation observation = processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
        ASSERT_EQ(observation.validZoneCount, 1u);
        ASSERT_EQ(observation.invalidZoneCount, static_cast<std::uint32_t>(geometry.zoneCount() - 1));
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.reason, "insufficient_valid_zone_coverage");
    }
}

TEST(ForwardGuardTest, InvalidPoseOrGeometryReportsInvalidData) {
    const Tmf8829Geometry geometry = makeGeometry();
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation observation = makeObservation(geometry, TmfFrameStatus::ValidMeasurements,
                                                       {{center, 1.0}});
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const MissionReference target = makeTarget(5.0, 0.0);

    // 姿态四元数非有限：telemetry 与 nav 都不可用。
    {
        Quaternion bad;
        bad.coeffs().setConstant(std::numeric_limits<double>::quiet_NaN());
        const VehicleTelemetry telemetry = makeTelemetry(bad, true);
        NavigationState navigation = makeNavigation();
        navigation.attitudeBodyFluToWorldEnu = bad;
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, telemetry, target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.inputState, TmfInputState::ValidMeasurements);
        EXPECT_EQ(result.reason, "invalid_attitude");
        EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
    }
    // 导航位置非有限。
    {
        NavigationState navigation = makeNavigation(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
        const ForwardGuardResult result =
            evaluate(guard, observation, navigation, makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.reason, "invalid_navigation_state");
    }
    // 目标位置非有限。
    {
        MissionReference badTarget = makeTarget(std::numeric_limits<double>::quiet_NaN(), 0.0);
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), makeTelemetry(), badTarget);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.reason, "invalid_mission_reference");
    }
    // 观测分区模式与 guard 几何不一致。
    {
        const Tmf8829Geometry geometry32 = makeGeometry(32);
        const std::size_t center32 = geometry32.index(15, 15);
        const TmfObservation observation32 = makeObservation(
            geometry32, TmfFrameStatus::ValidMeasurements, {{center32, 1.0}});
        const ForwardGuardResult result =
            evaluate(guard, observation32, makeNavigation(), makeTelemetry(), target);
        EXPECT_EQ(result.status, ForwardGuardStatus::InvalidData);
        EXPECT_EQ(result.reason, "observation_geometry_mismatch");
    }
}

TEST(ForwardGuardTest, InactiveMissionReferenceFallsBackToHeadingCorridor) {
    const Tmf8829Geometry geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const std::size_t center = geometry.index(7, 7);
    const TmfObservation observation =
        makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{center, 1.0}});
    const VehicleTelemetry telemetry = makeTelemetry();

    // MissionManager 在任务未激活时返回 header.valid=false、目标为零的参考；
    // 此时应退回沿 yaw 的航向走廊，而不是把原点当成目标（否则目标方向是“回原点”）。
    {
        MissionReference inactive;  // header.valid=false, targetPositionEnuM=0
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(Vec3{2.0, 3.0, 0.0}), telemetry, inactive);
        EXPECT_EQ(result.status, ForwardGuardStatus::Clear);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, 1.0 + legacyOffset().x(), kTolM);
    }
    // 兼容只填目标、未置 header.valid 的调用方：非零目标仍按有效目标处理。
    {
        MissionReference targetOnly;
        targetOnly.targetPositionEnuM = Vec3{2.0, 0.0, 0.0};
        const ForwardGuardResult result =
            evaluate(guard, observation, makeNavigation(), telemetry, targetOnly);
        EXPECT_EQ(result.status, ForwardGuardStatus::Obstacle);
        EXPECT_EQ(result.lanePointCount, 1u);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, expectedNearestDynamic(geometry, center, 1.0), kTolM);
    }
}

TEST(ForwardGuardTest, RejectsInvalidConfigAndNegativeFreshness) {
    const Tmf8829Geometry geometry = makeGeometry();
    auto expectInvalid = [&geometry](config::ForwardGuardConfig config, const std::string& part) {
        try {
            const ForwardGuard guard(config, geometry);
            (void)guard;
            FAIL() << "expected std::invalid_argument containing '" << part << "'";
        } catch (const std::invalid_argument& error) {
            EXPECT_NE(std::string(error.what()).find(part), std::string::npos) << error.what();
        }
    };

    { config::ForwardGuardConfig c; c.brakingDecelerationMps2 = 0.0; expectInvalid(c, "brakingDecelerationMps2"); }
    { config::ForwardGuardConfig c; c.reactionTimeS = -0.1; expectInvalid(c, "reactionTimeS"); }
    { config::ForwardGuardConfig c; c.stopMarginM = -0.1; expectInvalid(c, "stopMarginM"); }
    { config::ForwardGuardConfig c; c.verticalHalfHeightM = 0.0; expectInvalid(c, "verticalHalfHeightM"); }
    { config::ForwardGuardConfig c; c.laneHalfWidthM = 0.0; expectInvalid(c, "laneHalfWidthM"); }
    { config::ForwardGuardConfig c; c.dockingHalfWidthM = 0.0; expectInvalid(c, "dockingHalfWidthM"); }
    { config::ForwardGuardConfig c; c.minimumValidZoneRatio = 0.0; expectInvalid(c, "minimumValidZoneRatio"); }
    { config::ForwardGuardConfig c; c.minimumValidZoneRatio = 1.5; expectInvalid(c, "minimumValidZoneRatio"); }
    { config::ForwardGuardConfig c; c.laneWidthSpeedSpanMps = 0.0; expectInvalid(c, "laneWidthSpeedSpanMps"); }
    { config::ForwardGuardConfig c; c.dockingRadiusM = -1.0; expectInvalid(c, "dockingRadiusM"); }
    try {
        const ForwardGuard guard(config::ForwardGuardConfig{}, geometry, milliseconds(-1));
        (void)guard;
        FAIL() << "expected std::invalid_argument for negative freshness";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find("tmfFreshness"), std::string::npos) << error.what();
    }
}

TEST(ForwardGuardTest, DelayedRayUsesCaptureRotationAndDistanceFromCurrentVehicle) {
    const auto geometry = makeGeometry();
    const ForwardGuard guard(config::ForwardGuardConfig{}, geometry);
    const auto zone = geometry.index(7, 7);
    auto observation = makeObservation(geometry, TmfFrameStatus::ValidMeasurements, {{zone, 1.0}},
                                       kNow - milliseconds(80));
    auto capture = makeNavigation();
    capture.header = observation.header;
    capture.attitudeBodyFluToWorldEnu = rotationFromYaw(kPi * 0.5);
    const auto current = makeNavigation(Vec3{0.0, 0.12, 0.0}, Vec3{0.0, 0.60, 0.0});
    const auto target = makeTarget(0.0, 2.0);
    const auto result = guard.evaluateAtCapture(observation, current, capture, target, kNow, true);
    ASSERT_EQ(result.status, ForwardGuardStatus::Obstacle);
    ASSERT_TRUE(result.nearestLaneDistanceM);
    const Vec3 point = capture.attitudeBodyFluToWorldEnu * (geometry.rays()[zone] + geometry.offsetBodyFluM());
    EXPECT_NEAR(*result.nearestLaneDistanceM, (point - current.positionEnuM).head<2>().norm(), kTolM);
    EXPECT_GT(result.requiredStopDistanceM, guard.config().stopMarginM);
    EXPECT_EQ(guard.evaluateAtCapture(observation, current, std::nullopt, target, kNow, true).reason,
              "missing_capture_pose");
    capture.header.sampleTime = kNow;
    EXPECT_EQ(guard.evaluateAtCapture(observation, current, capture, target, kNow, false).status,
              ForwardGuardStatus::InvalidData);
    EXPECT_EQ(guard.evaluateAtCapture(observation, current, std::nullopt, target, kNow + milliseconds(121), false).status,
              ForwardGuardStatus::Stale);
}
