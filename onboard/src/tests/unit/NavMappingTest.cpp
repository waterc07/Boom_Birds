// 导航映射（回波栅格 / 动态障碍跟踪 / 主动扫描选对 / 投影 / 位姿连续性）单元测试。
//
// 金样来源（2026-12-29，批次 refactor-20261229-01）：
//   在 WSL 内使用旧 venv companion/ros2_ws/.venv/bin/python（numpy 1.26.4、scipy 1.11.4、opencv 4.6.0）
//   直接导入 companion/ros2_ws/flight 下旧模块：
//     navigation.rmuc2027_echo_map.EchoMap / crossSection
//     navigation.rmuc2027_active_scan.difference / selectPair
//     navigation.rmuc2027_track.plausible / canRelock / poseDelta / fromLocal / wrap
//     perception.rmuc2027_tof_input.project
//   旧 EchoMap 用 scipy cKDTree + OpenCV connectedComponents；C++ 以空间哈希 + 并查集复现同一数值契约。
//   旧函数无法在本机运行时才退回手算；本机可运行，故下方数值均来自旧函数真实输出（容差 1e-9，投影解码 1e-12）。
//   复现脚本片段见 onboard/navigation/mapping/README.md。
// 时间单位秒、坐标 ENU 米；测试不依赖 ROS/设备/系统时钟/仿真真值。
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "navigation/mapping/ActiveScan.hpp"
#include "navigation/mapping/EchoMap.hpp"
#include "navigation/mapping/MappingTypes.hpp"
#include "navigation/mapping/ObstacleMap.hpp"
#include "navigation/mapping/PoseContinuity.hpp"
#include "navigation/mapping/TofEchoProjection.hpp"

using namespace boomBirds;
using namespace boomBirds::navigation;

namespace {

constexpr double kTol = 1.0e-9;

EchoObservation makeObservation(double stampSeconds, std::vector<Vec2> cloud,
                                const Vec2& sensorPosition = Vec2::Zero(),
                                std::vector<std::uint8_t> boundary = {}) {
    EchoObservation observation;
    observation.stampSeconds = stampSeconds;
    observation.sensorPositionEnuM = sensorPosition;
    observation.cloudEnuM = std::move(cloud);
    observation.boundary = std::move(boundary);
    return observation;
}

void expectVec2Near(const Vec2& actual, double expectedX, double expectedY, double tolerance = kTol) {
    EXPECT_NEAR(actual.x(), expectedX, tolerance);
    EXPECT_NEAR(actual.y(), expectedY, tolerance);
}

void expectVec3Near(const Vec3& actual, double expectedX, double expectedY, double expectedZ,
                    double tolerance = kTol) {
    EXPECT_NEAR(actual.x(), expectedX, tolerance);
    EXPECT_NEAR(actual.y(), expectedY, tolerance);
    EXPECT_NEAR(actual.z(), expectedZ, tolerance);
}

std::vector<EchoTrackSnapshot> snapshotsOf(const EchoMap& map, double tSeconds,
                                           std::optional<double> observedAfter = std::nullopt) {
    const EchoTrackQuery query = map.trackSnapshots(tSeconds, observedAfter);
    EXPECT_TRUE(query.status.ok()) << query.status.reason;
    return query.tracks;
}

std::vector<Vec2> predictionOf(const EchoMap& map, double tSeconds,
                               std::optional<double> observedAfter = std::nullopt) {
    const EchoPrediction prediction = map.predict(tSeconds, observedAfter);
    EXPECT_TRUE(prediction.status.ok()) << prediction.status.reason;
    return prediction.pointsEnuM;
}

void expectPointBounds(const std::vector<Vec2>& points, double minX, double minY, double maxX,
                       double maxY, double tolerance = kTol) {
    if (points.empty()) {
        ADD_FAILURE() << "expected non-empty obstacle points";
        return;
    }
    double actualMinX = std::numeric_limits<double>::infinity();
    double actualMinY = std::numeric_limits<double>::infinity();
    double actualMaxX = -std::numeric_limits<double>::infinity();
    double actualMaxY = -std::numeric_limits<double>::infinity();
    for (const Vec2& point : points) {
        actualMinX = std::min(actualMinX, point.x());
        actualMinY = std::min(actualMinY, point.y());
        actualMaxX = std::max(actualMaxX, point.x());
        actualMaxY = std::max(actualMaxY, point.y());
    }
    EXPECT_NEAR(actualMinX, minX, tolerance);
    EXPECT_NEAR(actualMinY, minY, tolerance);
    EXPECT_NEAR(actualMaxX, maxX, tolerance);
    EXPECT_NEAR(actualMaxY, maxY, tolerance);
}

std::size_t distinctX(const std::vector<Vec2>& points) {
    std::set<long long> keys;
    for (const Vec2& point : points) {
        keys.insert(static_cast<long long>(std::llround(point.x() * 1.0e6)));
    }
    return keys.size();
}

std::size_t distinctY(const std::vector<Vec2>& points) {
    std::set<long long> keys;
    for (const Vec2& point : points) {
        keys.insert(static_cast<long long>(std::llround(point.y() * 1.0e6)));
    }
    return keys.size();
}

ActiveScanView scanFrame(double x = 0.0, double y = 0.0, double z = 1.0, double yaw = 0.0) {
    ActiveScanView view;
    view.ok = true;
    view.pose = ActiveScanPose{Vec3(x, y, z), yaw, 0.0, 0.0};
    return view;
}

std::vector<Vec3> makeRays(std::uint8_t zones) {
    std::vector<Vec3> rays(static_cast<std::size_t>(zones) * zones, Vec3(1.0, 0.0, 0.0));
    for (std::size_t row = 0; row < zones; ++row) {
        rays[row * static_cast<std::size_t>(zones)] = Vec3(1.0, 0.75, 0.0);
    }
    return rays;
}

}  // namespace

TEST(NavMappingTest, EchoMapFiltersStaticSurfaceAndDeduplicatesCells) {
    // 旧输出：surface=[[1,1]]，cloud=[[1,1],[1.07,1],[1.08,1],[1,1.14]]；
    // 前两点距表面 <= 0.075 被过滤；后两点落在 7 cm 栅格 (14,16)/(15,14) 同一簇。
    EchoMap map({Vec2(1.0, 1.0)});
    const EchoUpdateResult result = map.update(makeObservation(
        0.0, {Vec2(1.0, 1.0), Vec2(1.07, 1.0), Vec2(1.08, 1.0), Vec2(1.0, 1.14)}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    EXPECT_EQ(result.inputPointCount, 4U);
    EXPECT_EQ(result.surfaceFilteredCount, 2U);
    EXPECT_EQ(result.keptPointCount, 2U);
    EXPECT_EQ(result.uniqueCellCount, 2U);
    EXPECT_EQ(result.groupCount, 1U);
    EXPECT_EQ(result.createdTrackCount, 1U);
    EXPECT_EQ(result.updatedTrackCount, 0U);
    EXPECT_EQ(result.expiredTrackCount, 0U);

    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
    ASSERT_EQ(snapshots.size(), 1U);
    const EchoTrack& track = snapshots[0].track;
    EXPECT_EQ(track.id, 1U);
    EXPECT_TRUE(track.confirmed);
    EXPECT_FALSE(track.clipped);
    EXPECT_EQ(track.observationCount, 1U);
    EXPECT_EQ(track.cellCount, 2U);
    EXPECT_NEAR(snapshots[0].ageSeconds, 0.0, kTol);
    expectVec2Near(track.centerEnuM, 1.0984026516216971, 1.1362786051258935);
    expectVec2Near(track.hitEnuM, 1.015, 1.05);
    ASSERT_EQ(snapshots[0].samples.size(), 1U);
    ASSERT_EQ(snapshots[0].samples[0].cellsEnuM.size(), 2U);
    expectVec2Near(snapshots[0].samples[0].cellsEnuM[0], 0.98, 1.12);
    expectVec2Near(snapshots[0].samples[0].cellsEnuM[1], 1.05, 0.98);
}

TEST(NavMappingTest, EchoMapDedupSameCellVotesOnce) {
    // 旧输出：cells=2（三点同格只投一票）、hit=[0.98,0.07]、center=[1.0996950439796882,0.07854964599854916]。
    EchoMap map({});
    const EchoUpdateResult result = map.update(
        makeObservation(0.0, {Vec2(1.0, 0.0), Vec2(1.01, 0.02), Vec2(1.0, 0.14)}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    EXPECT_EQ(result.inputPointCount, 3U);
    EXPECT_EQ(result.surfaceFilteredCount, 0U);
    EXPECT_EQ(result.keptPointCount, 3U);
    EXPECT_EQ(result.uniqueCellCount, 2U);
    EXPECT_EQ(result.groupCount, 1U);
    EXPECT_EQ(result.createdTrackCount, 1U);

    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
    ASSERT_EQ(snapshots.size(), 1U);
    EXPECT_EQ(snapshots[0].track.cellCount, 2U);
    expectVec2Near(snapshots[0].track.hitEnuM, 0.98, 0.07);
    expectVec2Near(snapshots[0].track.centerEnuM, 1.0996950439796882, 0.07854964599854916);
    ASSERT_EQ(snapshots[0].samples.size(), 1U);
    ASSERT_EQ(snapshots[0].samples[0].cellsEnuM.size(), 2U);
    expectVec2Near(snapshots[0].samples[0].cellsEnuM[0], 0.98, 0.0);
    expectVec2Near(snapshots[0].samples[0].cellsEnuM[1], 0.98, 0.14);
}

TEST(NavMappingTest, EchoMapDenseAndSparseResolutionDiffer) {
    // 两个相距很远的单格簇：dense 32 要求每簇 >=2 格，全部跳过；sparse 16 允许单格簇且初始未确认。
    EchoMap dense({}, EchoGridResolution::Dense32);
    const EchoUpdateResult denseResult =
        dense.update(makeObservation(0.0, {Vec2(1.0, 0.0), Vec2(5.0, 0.0)}));
    ASSERT_TRUE(denseResult.status.ok()) << denseResult.status.reason;
    EXPECT_EQ(denseResult.uniqueCellCount, 2U);
    EXPECT_EQ(denseResult.groupCount, 2U);
    EXPECT_EQ(denseResult.skippedSingletonGroupCount, 2U);
    EXPECT_EQ(denseResult.createdTrackCount, 0U);
    EXPECT_EQ(dense.trackCount(), 0U);
    EXPECT_TRUE(predictionOf(dense, 0.05).empty());

    EchoMap sparse({}, EchoGridResolution::Sparse16);
    const EchoUpdateResult sparseResult =
        sparse.update(makeObservation(0.0, {Vec2(1.0, 0.0), Vec2(5.0, 0.0)}));
    ASSERT_TRUE(sparseResult.status.ok()) << sparseResult.status.reason;
    EXPECT_EQ(sparseResult.groupCount, 2U);
    EXPECT_EQ(sparseResult.skippedSingletonGroupCount, 0U);
    EXPECT_EQ(sparseResult.createdTrackCount, 2U);
    EXPECT_EQ(sparse.trackCount(), 2U);
    {
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(sparse, 0.05);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_FALSE(snapshots[0].track.confirmed);
        EXPECT_FALSE(snapshots[1].track.confirmed);
        EXPECT_EQ(snapshots[0].track.cellCount, 1U);
        expectVec2Near(snapshots[0].track.centerEnuM, 1.1, 0.0);
        expectVec2Near(snapshots[0].track.hitEnuM, 0.98, 0.0);
        expectVec2Near(snapshots[1].track.centerEnuM, 5.09, 0.0);
        expectVec2Near(snapshots[1].track.hitEnuM, 4.97, 0.0);
    }
    EXPECT_TRUE(predictionOf(sparse, 0.05).empty());
    // 查询时也按未确认生命周期 0.13 s 过滤：0.129 s 仍存活，达到 0.13 s 即过期（无需先 update）。
    EXPECT_EQ(snapshotsOf(sparse, 0.129).size(), 2U);
    EXPECT_TRUE(snapshotsOf(sparse, 0.13).empty());

    const EchoUpdateResult confirmResult =
        sparse.update(makeObservation(0.034, {Vec2(1.0, 0.0), Vec2(5.0, 0.0)}));
    ASSERT_TRUE(confirmResult.status.ok()) << confirmResult.status.reason;
    EXPECT_EQ(confirmResult.createdTrackCount, 0U);
    EXPECT_EQ(confirmResult.updatedTrackCount, 2U);
    const std::vector<EchoTrackSnapshot> confirmed = snapshotsOf(sparse, 0.034);
    ASSERT_EQ(confirmed.size(), 2U);
    for (const EchoTrackSnapshot& snapshot : confirmed) {
        EXPECT_TRUE(snapshot.track.confirmed);
        EXPECT_EQ(snapshot.track.observationCount, 2U);
    }
    EXPECT_FALSE(predictionOf(sparse, 0.094).empty());
}

TEST(NavMappingTest, EchoMapDenseFirstFramePredictionAndSingletonCutoff) {
    // 旧输出：dense 首帧（2 格簇）confirmed=true/n=1，predict(0.05) 64 点；
    // 旧 predict 守卫 n<2 且 age>0.15 时跳过：predict(0.15) 非空、predict(0.16) 空。
    EchoMap map({});
    const EchoUpdateResult result =
        map.update(makeObservation(0.0, {Vec2(1.0, 0.0), Vec2(1.0, 0.14)}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
    ASSERT_EQ(snapshots.size(), 1U);
    EXPECT_TRUE(snapshots[0].track.confirmed);
    EXPECT_EQ(snapshots[0].track.observationCount, 1U);
    expectVec2Near(snapshots[0].track.centerEnuM, 1.0996950439796882, 0.07854964599854916);
    expectVec2Near(snapshots[0].track.hitEnuM, 0.98, 0.07);

    const std::vector<Vec2> points = predictionOf(map, 0.05);
    ASSERT_EQ(points.size(), 64U);
    expectVec2Near(points.front(), 0.8746950439796882, -0.14645035400145084);
    expectVec2Near(points.back(), 1.3296950439796882, 0.30854964599854917);
    EXPECT_EQ(distinctX(points), 8U);
    EXPECT_EQ(distinctY(points), 8U);
    EXPECT_EQ(predictionOf(map, 0.15).size(), 64U);
    EXPECT_TRUE(predictionOf(map, 0.16).empty());
}

TEST(NavMappingTest, EchoMapSparseConfirmationAndLongRangePredictionGolden) {
    // 旧 test_confirmation_and_long_range_grid 金样。
    EchoMap map({Vec2(0.0, -1.0)}, EchoGridResolution::Sparse16);
    const std::vector<Vec2> cloud = {Vec2(5.67, 0.0), Vec2(-5.6, 0.07), Vec2(0.0, -1.0)};
    const EchoUpdateResult first = map.update(makeObservation(0.0, cloud));
    ASSERT_TRUE(first.status.ok()) << first.status.reason;
    EXPECT_EQ(first.surfaceFilteredCount, 1U);
    EXPECT_EQ(first.keptPointCount, 2U);
    EXPECT_EQ(first.uniqueCellCount, 2U);
    EXPECT_EQ(first.groupCount, 2U);
    EXPECT_EQ(first.createdTrackCount, 2U);
    {
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_FALSE(snapshots[0].track.confirmed);
        EXPECT_FALSE(snapshots[1].track.confirmed);
        expectVec2Near(snapshots[0].track.centerEnuM, -5.7199906260984905, 0.07149988282623113);
        expectVec2Near(snapshots[0].track.hitEnuM, -5.6, 0.07);
        expectVec2Near(snapshots[1].track.centerEnuM, 5.79, 0.0);
        expectVec2Near(snapshots[1].track.hitEnuM, 5.67, 0.0);
    }
    EXPECT_TRUE(predictionOf(map, 0.06).empty());

    const EchoUpdateResult second = map.update(makeObservation(0.034, cloud));
    ASSERT_TRUE(second.status.ok()) << second.status.reason;
    EXPECT_EQ(second.createdTrackCount, 0U);
    EXPECT_EQ(second.updatedTrackCount, 2U);
    for (const EchoTrackSnapshot& snapshot : snapshotsOf(map, 0.034)) {
        EXPECT_TRUE(snapshot.track.confirmed);
        EXPECT_EQ(snapshot.track.observationCount, 2U);
        EXPECT_EQ(snapshot.track.cellCount, 1U);
    }

    const std::vector<Vec2> points = predictionOf(map, 0.094);
    ASSERT_EQ(points.size(), 128U);
    expectPointBounds(points, -5.94499062609849, -0.22499999999999998, 6.020000000000001,
                      0.30149988282623114);
    expectVec2Near(points.front(), -5.94499062609849, -0.15350011717376888);
    expectVec2Near(points.back(), 6.020000000000001, 0.23000000000000004);
    EXPECT_EQ(distinctX(points), 16U);

    const EchoUpdateResult expired = map.update(makeObservation(1.7, {}));
    ASSERT_TRUE(expired.status.ok()) << expired.status.reason;
    EXPECT_EQ(expired.expiredTrackCount, 2U);
    EXPECT_EQ(map.trackCount(), 0U);
    EXPECT_TRUE(predictionOf(map, 1.7).empty());
}

TEST(NavMappingTest, EchoMapMovingTrackGoldenAndOcclusionRetention) {
    // 旧 test_track_and_expiry 金样（dense 32，6 帧移动回波），随后只喂空读数验证遮挡保留/有限外推/过期。
    EchoMap map({});
    for (int i = 0; i < 6; ++i) {
        const double t = 0.1 * i;
        const EchoUpdateResult result = map.update(
            makeObservation(t, {Vec2(1.0, 0.04 * i), Vec2(1.0, 0.14 + 0.04 * i)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
    }
    {
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.5);
        ASSERT_EQ(snapshots.size(), 1U);
        const EchoTrack& track = snapshots[0].track;
        EXPECT_EQ(track.id, 1U);
        EXPECT_TRUE(track.confirmed);
        EXPECT_FALSE(track.clipped);
        EXPECT_EQ(track.observationCount, 6U);
        EXPECT_EQ(track.cellCount, 2U);
        expectVec2Near(track.centerEnuM, 1.0965774721493036, 0.2677791960954453);
        expectVec2Near(track.velocityEnuMps, -0.0053724919737741465, 0.3168061833753902);
        expectVec2Near(track.hitEnuM, 0.98, 0.28);
        EXPECT_EQ(snapshots[0].history.size(), 6U);
        EXPECT_EQ(snapshots[0].samples.size(), 4U);
        ASSERT_EQ(snapshots[0].samples.back().cellsEnuM.size(), 2U);
        expectVec2Near(snapshots[0].samples.back().cellsEnuM[0], 0.98, 0.21);
        expectVec2Near(snapshots[0].samples.back().cellsEnuM[1], 0.98, 0.35);
    }
    {
        const std::vector<Vec2> points = predictionOf(map, 0.5);
        ASSERT_EQ(points.size(), 96U);
        expectPointBounds(points, 0.8672794785702843, 0.02500000000000001, 1.3222794785702843,
                          0.7400000000000001);
        expectVec2Near(points.front(), 0.8672794785702843, 0.02500000000000001);
        expectVec2Near(points.back(), 1.3222794785702843, 0.7400000000000001);
        EXPECT_EQ(distinctX(points), 8U);
        EXPECT_EQ(distinctY(points), 12U);
    }

    // 遮挡：空读数不得清空未过期航迹；外推因子 min(0.9, age+0.8) 在 age>=0.1 后封顶，故 .6..2.0 包络一致。
    for (const double t : {0.6, 0.8, 1.5, 2.0}) {
        const EchoUpdateResult result = map.update(makeObservation(t, {}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.expiredTrackCount, 0U);
        EXPECT_EQ(map.trackCount(), 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, t);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_NEAR(snapshots[0].track.lastObservationTimeSeconds, 0.5, kTol);
        EXPECT_NEAR(snapshots[0].ageSeconds, t - 0.5, kTol);
        EXPECT_EQ(snapshots[0].track.observationCount, 6U);
        EXPECT_EQ(snapshots[0].samples.size(), 4U);
        const std::vector<Vec2> points = predictionOf(map, t);
        ASSERT_EQ(points.size(), 104U);
        expectPointBounds(points, 0.8667422293729069, 0.02500000000000001, 1.3217422293729069,
                          0.805);
    }

    // 本实现查询时也按 1.6 s 生命周期过滤（旧实现仅 update 时清理）：无需再 update 即可看到过期。
    EXPECT_TRUE(predictionOf(map, 2.1).empty());
    EXPECT_TRUE(snapshotsOf(map, 2.1).empty());
    const EchoUpdateResult expired = map.update(makeObservation(2.1, {}));
    ASSERT_TRUE(expired.status.ok()) << expired.status.reason;
    EXPECT_EQ(expired.expiredTrackCount, 1U);
    EXPECT_EQ(map.trackCount(), 0U);
    EXPECT_TRUE(predictionOf(map, 2.1).empty());
}

TEST(NavMappingTest, EchoMapSparseMotionHistoryLimitAndVelocityGolden) {
    // 旧 test_sparse_motion_and_default_singletons 金样：30 Hz 稀疏单格移动目标。
    EchoMap legacy({}, EchoGridResolution::Dense32);
    EchoMap sparse({}, EchoGridResolution::Sparse16);
    for (int i = 0; i < 30; ++i) {
        const double t = static_cast<double>(i) / 30.0;
        const EchoObservation observation = makeObservation(t, {Vec2(2.0, 0.42 * t)});
        const EchoUpdateResult sparseResult = sparse.update(observation);
        ASSERT_TRUE(sparseResult.status.ok()) << sparseResult.status.reason;
        const EchoUpdateResult legacyResult = legacy.update(observation);
        ASSERT_TRUE(legacyResult.status.ok()) << legacyResult.status.reason;
        EXPECT_EQ(legacyResult.skippedSingletonGroupCount, 1U);
        EXPECT_EQ(legacyResult.createdTrackCount, 0U);
    }
    // 同一单格回波序列在 dense 32 下每帧单格簇被跳过，始终无航迹（旧测试的 legacy 对照）。
    EXPECT_EQ(legacy.trackCount(), 0U);
    EXPECT_TRUE(predictionOf(legacy, 29.0 / 30.0).empty());
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(sparse, 29.0 / 30.0);
    ASSERT_EQ(snapshots.size(), 1U);
    const EchoTrack& track = snapshots[0].track;
    EXPECT_EQ(track.observationCount, 30U);
    EXPECT_EQ(snapshots[0].history.size(), 10U);
    expectVec2Near(track.centerEnuM, 2.147723221933365, 0.43646791850841554);
    expectVec2Near(track.velocityEnuMps, -0.002427494444491444, 0.4444182153630555);
    expectVec2Near(track.hitEnuM, 2.03, 0.42);

    const std::vector<Vec2> points = predictionOf(sparse, 29.0 / 30.0);
    ASSERT_EQ(points.size(), 112U);
    expectPointBounds(points, 1.920781226377772, 0.21146791850841556, 2.375781226377772,
                      1.0564679185084156);
    EXPECT_EQ(distinctX(points), 8U);
    EXPECT_EQ(distinctY(points), 14U);
}

TEST(NavMappingTest, EchoMapClippedFaceFreezesVelocityAndKeepsSamples) {
    // 旧 test_clipped_face_does_not_accelerate_track 金样。
    EchoMap map({Vec2(4.0, 1.0)});
    const std::vector<Vec2> raw = {Vec2(1.0, 0.0), Vec2(1.0, 0.14), Vec2(1.0, 0.21)};
    for (int i = 0; i < 6; ++i) {
        const EchoUpdateResult result = map.update(makeObservation(0.08 * i, raw));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
    }
    {
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.4);
        ASSERT_EQ(snapshots.size(), 1U);
        const EchoTrack& track = snapshots[0].track;
        EXPECT_NEAR(track.centerEnuM.x(), 1.0993170984703773, kTol);
        EXPECT_NEAR(track.centerEnuM.y(), 0.11778397483611183, kTol);
        EXPECT_NEAR(track.velocityEnuMps.norm(), 0.0, kTol);
        EXPECT_EQ(track.observationCount, 6U);
        EXPECT_EQ(track.cellCount, 3U);
        EXPECT_FALSE(track.clipped);
        EXPECT_EQ(snapshots[0].samples.size(), 5U);
        EXPECT_EQ(snapshots[0].history.size(), 6U);
    }

    // 目标横向出画：两格中一格带 boundary 标志 => 整簇 clipped；只按已有速度外推，不更新速度/历史，n 不递增。
    const std::vector<Vec2> partial = {Vec2(1.0, -0.16), Vec2(1.0, -0.02)};
    const EchoUpdateResult clipped =
        map.update(makeObservation(0.48, partial, Vec2::Zero(), {1U, 0U}));
    ASSERT_TRUE(clipped.status.ok()) << clipped.status.reason;
    EXPECT_EQ(clipped.createdTrackCount, 0U);
    EXPECT_EQ(clipped.updatedTrackCount, 1U);
    EXPECT_EQ(clipped.uniqueCellCount, 2U);
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.48);
    ASSERT_EQ(snapshots.size(), 1U);
    const EchoTrack& track = snapshots[0].track;
    EXPECT_TRUE(track.clipped);
    EXPECT_EQ(track.observationCount, 6U);
    EXPECT_EQ(track.cellCount, 2U);
    expectVec2Near(track.centerEnuM, 1.0993170984703773, 0.11778397483611183);
    EXPECT_NEAR(track.velocityEnuMps.norm(), 0.0, kTol);
    EXPECT_NEAR(track.lastObservationTimeSeconds, 0.48, kTol);
    EXPECT_EQ(snapshots[0].samples.size(), 5U);
    EXPECT_EQ(snapshots[0].history.size(), 6U);
    ASSERT_EQ(snapshots[0].samples.back().cellsEnuM.size(), 2U);
    EXPECT_TRUE(snapshots[0].samples.back().clipped);
    expectVec2Near(snapshots[0].samples.back().cellsEnuM[0], 0.98, -0.14);
    expectVec2Near(snapshots[0].samples.back().cellsEnuM[1], 0.98, 0.0);

    const std::vector<Vec2> points = predictionOf(map, 0.48);
    ASSERT_EQ(points.size(), 72U);
    expectPointBounds(points, 0.8743170984703773, -0.185, 1.3293170984703773, 0.335);
}

TEST(NavMappingTest, EchoMapClippedMovingTrackExtrapolatesAndKeepsVelocity) {
    // 旧 EchoMap 金样：移动航迹（6 帧，vel=[-0.005372...,0.316806...]）收到 clipped 簇后，
    // 只按已有速度外推 center += dt*vel（不更新速度/历史、n 不递增），样本仍追加。
    EchoMap map({});
    for (int i = 0; i < 6; ++i) {
        const double t = 0.1 * i;
        ASSERT_TRUE(map
                        .update(makeObservation(t, {Vec2(1.0, 0.04 * i), Vec2(1.0, 0.14 + 0.04 * i)}))
                        .status.ok());
    }
    const EchoUpdateResult result =
        map.update(makeObservation(0.58, {Vec2(0.98, 0.42), Vec2(0.98, 0.49)}, Vec2::Zero(), {1U, 0U}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    EXPECT_EQ(result.createdTrackCount, 0U);
    EXPECT_EQ(result.updatedTrackCount, 1U);
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.58);
    ASSERT_EQ(snapshots.size(), 1U);
    const EchoTrack& track = snapshots[0].track;
    EXPECT_TRUE(track.clipped);
    EXPECT_EQ(track.observationCount, 6U);
    EXPECT_EQ(track.cellCount, 2U);
    EXPECT_NEAR(track.lastObservationTimeSeconds, 0.58, kTol);
    expectVec2Near(track.centerEnuM, 1.0961476727914017, 0.2931236907654765);
    expectVec2Near(track.velocityEnuMps, -0.0053724919737741465, 0.3168061833753902);
    EXPECT_EQ(snapshots[0].history.size(), 6U);
    EXPECT_EQ(snapshots[0].samples.size(), 4U);
    ASSERT_EQ(snapshots[0].samples.back().cellsEnuM.size(), 2U);
    expectVec2Near(snapshots[0].samples.back().cellsEnuM[0], 0.98, 0.42);
    expectVec2Near(snapshots[0].samples.back().cellsEnuM[1], 0.98, 0.49);
    {
        const std::vector<Vec2> points = predictionOf(map, 0.58);
        ASSERT_EQ(points.size(), 96U);
        expectPointBounds(points, 0.8668496792123824, 0.06812369076547652, 1.3218496792123824,
                          0.7831236907654766);
        expectVec2Near(points.front(), 0.8668496792123824, 0.06812369076547652);
        expectVec2Near(points.back(), 1.3218496792123824, 0.7831236907654766);
    }
    // 遮挡后继续用旧速度外推；center 已含 clipped 分支更新结果。
    const EchoUpdateResult occlusion = map.update(makeObservation(0.8, {}));
    ASSERT_TRUE(occlusion.status.ok()) << occlusion.status.reason;
    EXPECT_EQ(occlusion.expiredTrackCount, 0U);
    const std::vector<EchoTrackSnapshot> occluded = snapshotsOf(map, 0.8);
    ASSERT_EQ(occluded.size(), 1U);
    expectVec2Near(occluded[0].track.centerEnuM, 1.0961476727914017, 0.2931236907654765);
    expectVec2Near(occluded[0].track.velocityEnuMps, -0.0053724919737741465, 0.3168061833753902);
    EXPECT_EQ(occluded[0].track.observationCount, 6U);
    const std::vector<Vec2> occludedPoints = predictionOf(map, 0.8);
    ASSERT_EQ(occludedPoints.size(), 104U);
    expectPointBounds(occludedPoints, 0.866312430015005, 0.06812369076547652, 1.321312430015005,
                      0.8481236907654766);
}

TEST(NavMappingTest, EchoMapBoundaryDedupMarksClippedCell) {
    // 同格多行中仅一行位于视场边缘：整格 clipped=true，且样本保留 clipped 位。
    EchoMap map({});
    const EchoUpdateResult result = map.update(makeObservation(
        0.0, {Vec2(1.0, 0.0), Vec2(1.01, 0.02), Vec2(1.0, 0.14)}, Vec2::Zero(), {1U, 0U, 0U}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
    ASSERT_EQ(snapshots.size(), 1U);
    EXPECT_TRUE(snapshots[0].track.clipped);
    EXPECT_EQ(snapshots[0].track.cellCount, 2U);
    ASSERT_EQ(snapshots[0].samples.size(), 1U);
    EXPECT_TRUE(snapshots[0].samples[0].clipped);
}

TEST(NavMappingTest, EchoMapClippedFirstObservationSemantics) {
    // 旧输出：稀疏首帧 clipped 后第二次 clipped 观测只外推且不递增 n；n=1 且 age<=0.15 仍可预测。
    EchoMap map({}, EchoGridResolution::Sparse16);
    const EchoUpdateResult first =
        map.update(makeObservation(0.0, {Vec2(2.0, 0.0)}, Vec2::Zero(), {1U}));
    ASSERT_TRUE(first.status.ok()) << first.status.reason;
    {
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_FALSE(snapshots[0].track.confirmed);
        EXPECT_TRUE(snapshots[0].track.clipped);
        EXPECT_EQ(snapshots[0].track.observationCount, 1U);
        expectVec2Near(snapshots[0].track.centerEnuM, 2.15, 0.0);
    }
    const EchoUpdateResult second =
        map.update(makeObservation(0.05, {Vec2(2.0, 0.0)}, Vec2::Zero(), {1U}));
    ASSERT_TRUE(second.status.ok()) << second.status.reason;
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.05);
    ASSERT_EQ(snapshots.size(), 1U);
    EXPECT_TRUE(snapshots[0].track.confirmed);
    EXPECT_TRUE(snapshots[0].track.clipped);
    EXPECT_EQ(snapshots[0].track.observationCount, 1U);
    EXPECT_EQ(snapshots[0].samples.size(), 2U);
    EXPECT_EQ(snapshots[0].history.size(), 1U);
    expectVec2Near(snapshots[0].track.centerEnuM, 2.15, 0.0);
    EXPECT_EQ(predictionOf(map, 0.16).size(), 64U);
    EXPECT_TRUE(predictionOf(map, 0.21).empty());
}

TEST(NavMappingTest, EchoMapAssociationGatesAndUnconfirmedCandidateLimit) {
    // 未确认航迹关联门限 0.21 m：偏移 0.35 m 的簇不得并入未确认航迹，而是新建航迹（旧金样）。
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        ASSERT_TRUE(map.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        const EchoUpdateResult result = map.update(makeObservation(0.034, {Vec2(2.0, 0.35)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 1U);
        EXPECT_EQ(result.updatedTrackCount, 0U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.034);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_FALSE(snapshots[0].track.confirmed);
        expectVec2Near(snapshots[0].track.centerEnuM, 2.15, 0.0);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_FALSE(snapshots[1].track.confirmed);
        expectVec2Near(snapshots[1].track.centerEnuM, 2.148255213889322, 0.3703888299809176);
        expectVec2Near(snapshots[1].track.hitEnuM, 2.03, 0.35);
        EXPECT_TRUE(predictionOf(map, 0.034).empty());
    }
    // 未确认航迹在 0.21 m 内可关联并确认（实测 0.10 m 偏移，旧金样）。
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        ASSERT_TRUE(map.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        const EchoUpdateResult result = map.update(makeObservation(0.034, {Vec2(2.0, 0.10)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 0U);
        EXPECT_EQ(result.updatedTrackCount, 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.034);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_TRUE(snapshots[0].track.confirmed);
        EXPECT_EQ(snapshots[0].track.observationCount, 2U);
        expectVec2Near(snapshots[0].track.centerEnuM, 2.149975051972851, 0.025947415585270712);
        expectVec2Near(snapshots[0].track.hitEnuM, 2.03, 0.07);
    }
    // 已确认航迹关联门限 0.40 m：0.35 m 偏移并入（残差限幅 0.09 m），0.45 m 偏移新建航迹（旧金样）。
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        ASSERT_TRUE(map.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        ASSERT_TRUE(map.update(makeObservation(0.034, {Vec2(2.0, 0.0)})).status.ok());
        const EchoUpdateResult result = map.update(makeObservation(0.1, {Vec2(2.0, 0.35)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 0U);
        EXPECT_EQ(result.updatedTrackCount, 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.1);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_EQ(snapshots[0].track.observationCount, 3U);
        expectVec2Near(snapshots[0].track.centerEnuM, 2.1498516149833846, 0.03149965050420154);
        expectVec2Near(snapshots[0].track.hitEnuM, 2.03, 0.35);
    }
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        ASSERT_TRUE(map.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        ASSERT_TRUE(map.update(makeObservation(0.034, {Vec2(2.0, 0.0)})).status.ok());
        const EchoUpdateResult result = map.update(makeObservation(0.1, {Vec2(2.0, 0.45)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 1U);
        EXPECT_EQ(result.updatedTrackCount, 0U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.1);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_EQ(snapshots[0].track.observationCount, 2U);
        EXPECT_NEAR(snapshots[0].track.lastObservationTimeSeconds, 0.034, kTol);
        expectVec2Near(snapshots[0].track.centerEnuM, 2.15, 0.0);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_FALSE(snapshots[1].track.confirmed);
        EXPECT_EQ(snapshots[1].track.observationCount, 1U);
        expectVec2Near(snapshots[1].track.centerEnuM, 2.1475112503408527, 0.44431267248431433);
        expectVec2Near(snapshots[1].track.hitEnuM, 2.03, 0.42);
    }
}

TEST(NavMappingTest, EchoMapCompetingGroupsAndNearestTrackSelection) {
    // 同帧两个簇争用同一已确认航迹：先用者占用，后到者不得复用（used 集合），距离 >0.40 m 则新建（旧金样）。
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        ASSERT_TRUE(map.update(makeObservation(0.0, {Vec2(1.0, 0.0)})).status.ok());
        ASSERT_TRUE(map.update(makeObservation(0.05, {Vec2(1.0, 0.0)})).status.ok());
        const EchoUpdateResult result =
            map.update(makeObservation(0.1, {Vec2(1.0, 0.0), Vec2(1.0, 0.35)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 1U);
        EXPECT_EQ(result.updatedTrackCount, 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.1);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_EQ(snapshots[0].track.observationCount, 3U);
        expectVec2Near(snapshots[0].track.centerEnuM, 1.1, 0.0);
        expectVec2Near(snapshots[0].track.hitEnuM, 0.98, 0.0);
        EXPECT_NEAR(snapshots[0].track.lastObservationTimeSeconds, 0.1, kTol);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_FALSE(snapshots[1].track.confirmed);
        EXPECT_EQ(snapshots[1].track.observationCount, 1U);
        expectVec2Near(snapshots[1].track.centerEnuM, 1.0930090293913806, 0.39036036763977877);
        expectVec2Near(snapshots[1].track.hitEnuM, 0.98, 0.35);
        const std::vector<Vec2> points = predictionOf(map, 0.1);
        ASSERT_EQ(points.size(), 64U);
        expectPointBounds(points, 0.8750000000000001, -0.22499999999999998, 1.33,
                          0.23000000000000004);
    }
    // 两个已确认航迹都在门限内时选最近者，另一航迹不被更新（旧金样）。
    {
        EchoMap map({}, EchoGridResolution::Sparse16);
        for (const double t : {0.0, 0.034}) {
            const EchoUpdateResult result =
                map.update(makeObservation(t, {Vec2(1.0, 0.0), Vec2(1.0, 0.35)}));
            ASSERT_TRUE(result.status.ok()) << result.status.reason;
        }
        const EchoUpdateResult result = map.update(makeObservation(0.1, {Vec2(1.0, 0.07)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_EQ(result.createdTrackCount, 0U);
        EXPECT_EQ(result.updatedTrackCount, 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.1);
        ASSERT_EQ(snapshots.size(), 2U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
        EXPECT_EQ(snapshots[0].track.observationCount, 3U);
        expectVec2Near(snapshots[0].track.centerEnuM, 1.099893265392891, 0.027492376099492205);
        expectVec2Near(snapshots[0].track.hitEnuM, 0.98, 0.07);
        EXPECT_NEAR(snapshots[0].track.lastObservationTimeSeconds, 0.1, kTol);
        EXPECT_EQ(snapshots[1].track.id, 2U);
        EXPECT_EQ(snapshots[1].track.observationCount, 2U);
        EXPECT_NEAR(snapshots[1].track.lastObservationTimeSeconds, 0.034, kTol);
        expectVec2Near(snapshots[1].track.centerEnuM, 1.0930090293913806, 0.39036036763977877);
    }
}

TEST(NavMappingTest, EchoMapInputValidationRejectsWithoutMutation) {
    EchoMap map({});
    const std::vector<Vec2> baseCloud = {Vec2(1.0, 0.0), Vec2(1.0, 0.14)};
    ASSERT_TRUE(map.update(makeObservation(1.0, baseCloud)).status.ok());
    const std::vector<EchoTrackSnapshot> base = snapshotsOf(map, 1.0);
    ASSERT_EQ(base.size(), 1U);
    const Vec2 baseCenter = base[0].track.centerEnuM;
    const Vec2 baseVelocity = base[0].track.velocityEnuMps;

    auto expectRejected = [&map, &baseCenter, &baseVelocity](const EchoObservation& observation, MappingError expected) {
        const EchoUpdateResult result = map.update(observation);
        EXPECT_FALSE(result.status.ok());
        EXPECT_EQ(result.status.error, expected);
        EXPECT_FALSE(result.status.reason.empty());
        EXPECT_EQ(map.trackCount(), 1U);
        ASSERT_TRUE(map.lastUpdateTimeSeconds().has_value());
        EXPECT_NEAR(*map.lastUpdateTimeSeconds(), 1.0, kTol);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 1.0);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_NEAR(snapshots[0].track.centerEnuM.x(), baseCenter.x(), kTol);
        EXPECT_NEAR(snapshots[0].track.centerEnuM.y(), baseCenter.y(), kTol);
        EXPECT_NEAR(snapshots[0].track.velocityEnuMps.x(), baseVelocity.x(), kTol);
        EXPECT_NEAR(snapshots[0].track.velocityEnuMps.y(), baseVelocity.y(), kTol);
    };

    expectRejected(makeObservation(std::numeric_limits<double>::quiet_NaN(), baseCloud),
                   MappingError::NonFiniteTime);
    expectRejected(makeObservation(std::numeric_limits<double>::infinity(), baseCloud),
                   MappingError::NonFiniteTime);
    expectRejected(makeObservation(0.9, baseCloud), MappingError::NonMonotonicTime);
    expectRejected(makeObservation(1.01, baseCloud, Vec2(std::numeric_limits<double>::quiet_NaN(), 0.0)),
                   MappingError::NonFinitePosition);
    expectRejected(makeObservation(1.01, {Vec2(1.0, 0.0), Vec2(std::numeric_limits<double>::quiet_NaN(), 0.14)}),
                   MappingError::NonFiniteCloudPoint);
    expectRejected(makeObservation(1.01, {Vec2(1.0, 0.0), Vec2(std::numeric_limits<double>::infinity(), 0.14)}),
                   MappingError::NonFiniteCloudPoint);
    expectRejected(makeObservation(1.01, {Vec2(1.0e9, 0.0), Vec2(1.0, 0.14)}),
                   MappingError::CoordinateOutOfRange);
    expectRejected(makeObservation(1.01, baseCloud, Vec2::Zero(), {1U}),
                   MappingError::BoundarySizeMismatch);
    expectRejected(makeObservation(1.01, {}, Vec2::Zero(), {1U}),
                   MappingError::BoundarySizeMismatch);

    // 被拒帧不推进时间/ID：随后合法帧仍可接受，且同刻重复 update 仍允许（旧 dt=0 语义）。
    const EchoUpdateResult sameTime = map.update(makeObservation(1.0, baseCloud));
    ASSERT_TRUE(sameTime.status.ok()) << sameTime.status.reason;
    EXPECT_EQ(sameTime.createdTrackCount, 0U);
    EXPECT_EQ(sameTime.updatedTrackCount, 1U);
    const EchoUpdateResult accepted = map.update(makeObservation(1.01, baseCloud));
    ASSERT_TRUE(accepted.status.ok()) << accepted.status.reason;
    EXPECT_EQ(accepted.createdTrackCount, 0U);
    EXPECT_EQ(accepted.updatedTrackCount, 1U);
    EXPECT_NEAR(*map.lastUpdateTimeSeconds(), 1.01, kTol);

    // 查询输入校验：非有限时间、时间回退、非有限 observedAfter 均显式拒绝。
    {
        const EchoPrediction prediction = map.predict(0.99);
        EXPECT_FALSE(prediction.status.ok());
        EXPECT_EQ(prediction.status.error, MappingError::NonMonotonicTime);
        EXPECT_TRUE(prediction.pointsEnuM.empty());
    }
    {
        const EchoPrediction prediction = map.predict(std::numeric_limits<double>::quiet_NaN());
        EXPECT_FALSE(prediction.status.ok());
        EXPECT_EQ(prediction.status.error, MappingError::NonFiniteTime);
    }
    {
        const EchoPrediction prediction =
            map.predict(1.01, std::numeric_limits<double>::infinity());
        EXPECT_FALSE(prediction.status.ok());
        EXPECT_EQ(prediction.status.error, MappingError::NonFiniteTime);
        EXPECT_TRUE(prediction.pointsEnuM.empty());
    }
    {
        const EchoTrackQuery query = map.trackSnapshots(0.99);
        EXPECT_FALSE(query.status.ok());
        EXPECT_EQ(query.status.error, MappingError::NonMonotonicTime);
        EXPECT_TRUE(query.tracks.empty());
    }
    {
        const EchoTrackQuery query =
            map.trackSnapshots(std::numeric_limits<double>::quiet_NaN());
        EXPECT_FALSE(query.status.ok());
        EXPECT_EQ(query.status.error, MappingError::NonFiniteTime);
    }

    // 容量上限：航迹数上限触发整帧拒绝且不改变状态/ID。
    {
        EchoConfig config;
        config.maxTracks = 1;
        EchoMap capped({}, EchoGridResolution::Sparse16, config);
        ASSERT_TRUE(capped.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        const EchoUpdateResult overflow = capped.update(makeObservation(0.05, {Vec2(5.0, 0.0)}));
        EXPECT_FALSE(overflow.status.ok());
        EXPECT_EQ(overflow.status.error, MappingError::CapacityExceeded);
        EXPECT_EQ(capped.trackCount(), 1U);
        EXPECT_NEAR(*capped.lastUpdateTimeSeconds(), 0.0, kTol);
        const EchoUpdateResult recovery = capped.update(makeObservation(0.06, {Vec2(2.0, 0.0)}));
        ASSERT_TRUE(recovery.status.ok()) << recovery.status.reason;
        EXPECT_EQ(recovery.createdTrackCount, 0U);
        EXPECT_EQ(recovery.updatedTrackCount, 1U);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(capped, 0.06);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_EQ(snapshots[0].track.id, 1U);
    }
    {
        EchoConfig config;
        config.maxCloudPoints = 1;
        EchoMap capped({}, EchoGridResolution::Dense32, config);
        const EchoUpdateResult overflow = capped.update(makeObservation(0.0, baseCloud));
        EXPECT_FALSE(overflow.status.ok());
        EXPECT_EQ(overflow.status.error, MappingError::CapacityExceeded);
        EXPECT_EQ(capped.trackCount(), 0U);
        EXPECT_FALSE(capped.lastUpdateTimeSeconds().has_value());
    }
    // 预测包络点数上限：显式拒绝并返回空点位，不静默截断。
    {
        EchoConfig config;
        config.maxPredictedPoints = 10;
        EchoMap capped({}, EchoGridResolution::Dense32, config);
        ASSERT_TRUE(capped.update(makeObservation(0.0, baseCloud)).status.ok());
        const EchoPrediction prediction = capped.predict(0.05);
        EXPECT_FALSE(prediction.status.ok());
        EXPECT_EQ(prediction.status.error, MappingError::CapacityExceeded);
        EXPECT_TRUE(prediction.pointsEnuM.empty());
    }
    // 每航迹样本上限：追加前触限则整帧拒绝，航迹计数/时间保持不变。
    {
        EchoConfig config;
        config.maxSamplesPerTrack = 1;
        EchoMap capped({}, EchoGridResolution::Dense32, config);
        ASSERT_TRUE(capped.update(makeObservation(0.0, baseCloud)).status.ok());
        const EchoUpdateResult overflow = capped.update(makeObservation(0.1, baseCloud));
        EXPECT_FALSE(overflow.status.ok());
        EXPECT_EQ(overflow.status.error, MappingError::CapacityExceeded);
        EXPECT_EQ(capped.trackCount(), 1U);
        EXPECT_NEAR(*capped.lastUpdateTimeSeconds(), 0.0, kTol);
        const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(capped, 0.0);
        ASSERT_EQ(snapshots.size(), 1U);
        EXPECT_EQ(snapshots[0].track.observationCount, 1U);
    }

    // 构造参数校验：非法 resolution、非有限/越界表面点、0 上限。
    {
        EchoConfig invalid;
        invalid.maxTracks = 0;
        EXPECT_THROW(EchoMap({}, EchoGridResolution::Dense32, invalid), std::invalid_argument);
        EchoConfig invalidSurfaceCount;
        invalidSurfaceCount.maxSurfacePoints = 1;
        EXPECT_THROW(EchoMap({Vec2(0.0, 0.0), Vec2(1.0, 1.0)}, EchoGridResolution::Dense32,
                             invalidSurfaceCount),
                     std::invalid_argument);
    }
    EXPECT_THROW(EchoMap({}, static_cast<EchoGridResolution>(8)), std::invalid_argument);
    EXPECT_THROW(EchoMap({Vec2(0.0, std::numeric_limits<double>::quiet_NaN())}),
                 std::invalid_argument);
    EXPECT_THROW(EchoMap({Vec2(20000.0, 0.0)}), std::invalid_argument);
}

TEST(NavMappingTest, EchoMapResetClearsTracksAndTime) {
    EchoMap map({});
    ASSERT_TRUE(map.update(makeObservation(5.0, {Vec2(1.0, 0.0), Vec2(1.0, 0.14)})).status.ok());
    ASSERT_EQ(map.trackCount(), 1U);
    map.reset();
    EXPECT_EQ(map.trackCount(), 0U);
    EXPECT_FALSE(map.lastUpdateTimeSeconds().has_value());
    EXPECT_TRUE(predictionOf(map, 0.0).empty());
    EXPECT_TRUE(snapshotsOf(map, 0.0).empty());
    // 重置后时间与 ID 重新开始。
    const EchoUpdateResult result =
        map.update(makeObservation(0.0, {Vec2(1.0, 0.0), Vec2(1.0, 0.14)}));
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    const std::vector<EchoTrackSnapshot> snapshots = snapshotsOf(map, 0.0);
    ASSERT_EQ(snapshots.size(), 1U);
    EXPECT_EQ(snapshots[0].track.id, 1U);
}

TEST(NavMappingTest, ObstacleMapSnapshotOccupancyAndNearestGolden) {
    ObstacleMap map({});
    for (int i = 0; i < 6; ++i) {
        const double t = 0.1 * i;
        const EchoUpdateResult result = map.update(
            makeObservation(t, {Vec2(1.0, 0.04 * i), Vec2(1.0, 0.14 + 0.04 * i)}));
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
    }
    const ObstacleSnapshotResult result = map.snapshot(0.5);
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    const ObstacleSnapshot& snapshot = result.snapshot;
    EXPECT_DOUBLE_EQ(snapshot.timestampSeconds, 0.5);
    ASSERT_EQ(snapshot.obstaclePointsEnuM.size(), 96U);
    expectPointBounds(snapshot.obstaclePointsEnuM, 0.8672794785702843, 0.02500000000000001,
                      1.3222794785702843, 0.7400000000000001);

    ASSERT_EQ(snapshot.tracks.size(), 1U);
    const ObstacleTrack& track = snapshot.tracks[0];
    EXPECT_EQ(track.id, 1U);
    expectVec2Near(track.positionEnuM, 1.0965774721493036, 0.2677791960954453);
    expectVec2Near(track.velocityEnuMps, -0.0053724919737741465, 0.3168061833753902);
    expectVec2Near(track.hitEnuM, 0.98, 0.28);
    EXPECT_NEAR(track.ageSeconds, 0.0, kTol);
    EXPECT_NEAR(track.lastObservationTimeSeconds, 0.5, kTol);
    EXPECT_EQ(track.observationCount, 6U);
    EXPECT_EQ(track.cellCount, 2U);
    EXPECT_TRUE(track.confirmed);
    EXPECT_FALSE(track.clipped);

    // 占用栅格来自存活航迹最近样本：5 个 7 cm 格；同格取最后观测时刻（旧金样聚合）。
    ASSERT_EQ(snapshot.occupancy.size(), 5U);
    const std::array<double, 5> expectedStamps = {0.2, 0.4, 0.5, 0.4, 0.5};
    for (std::size_t i = 0; i < snapshot.occupancy.size(); ++i) {
        const ObstacleGridCell& cell = snapshot.occupancy[i];
        EXPECT_EQ(cell.cellX, 14);
        EXPECT_EQ(cell.cellY, static_cast<std::int64_t>(i + 1));
        expectVec2Near(cell.centerEnuM, 0.98, 0.07 * static_cast<double>(i + 1));
        EXPECT_NEAR(cell.lastObservationTimeSeconds, expectedStamps[i], kTol);
        EXPECT_EQ(cell.trackId, 1U);
        EXPECT_FALSE(cell.clipped);
    }

    // 旧 EchoMap.predict 包络点上的最近距离（金样）。
    const NearestObstacleResult nearest = map.nearestObstacle(Vec2(1.0, 0.0), 0.5);
    ASSERT_TRUE(nearest.status.ok()) << nearest.status.reason;
    ASSERT_TRUE(nearest.found);
    EXPECT_NEAR(nearest.distanceM, 0.02514758908622341, kTol);
    expectVec2Near(nearest.nearestPointEnuM, 0.9972794785702843, 0.02500000000000001);

    // 到线段 [1.5,0]-[1.5,1] 的最近距离（旧 nearestPoint(...).min() 金样）。
    const ObstacleSegmentDistanceResult segment =
        map.nearestObstacleToSegment(Vec2(1.5, 0.0), Vec2(1.5, 1.0), 0.5);
    ASSERT_TRUE(segment.status.ok()) << segment.status.reason;
    ASSERT_TRUE(segment.found);
    EXPECT_NEAR(segment.distanceM, 0.17772052142971573, kTol);
    expectVec2Near(segment.obstaclePointEnuM, 1.3222794785702843, 0.02500000000000001);

    // 空读数后：observedAfter 过滤旧观测；无包络点/无航迹/无占用。
    const EchoUpdateResult emptyUpdate = map.update(makeObservation(0.6, {}));
    ASSERT_TRUE(emptyUpdate.status.ok()) << emptyUpdate.status.reason;
    {
        const ObstacleSnapshotResult filtered = map.snapshot(0.6, 0.5);
        ASSERT_TRUE(filtered.status.ok()) << filtered.status.reason;
        EXPECT_TRUE(filtered.snapshot.obstaclePointsEnuM.empty());
        EXPECT_TRUE(filtered.snapshot.tracks.empty());
        EXPECT_TRUE(filtered.snapshot.occupancy.empty());
        const NearestObstacleResult none = map.nearestObstacle(Vec2(1.0, 0.0), 0.6, 0.5);
        ASSERT_TRUE(none.status.ok());
        EXPECT_FALSE(none.found);
        const ObstacleSegmentDistanceResult noneSegment =
            map.nearestObstacleToSegment(Vec2(1.5, 0.0), Vec2(1.5, 1.0), 0.6, 0.5);
        ASSERT_TRUE(noneSegment.status.ok());
        EXPECT_FALSE(noneSegment.found);
    }
    {
        const ObstacleSnapshotResult fresh = map.snapshot(0.6, 0.49);
        ASSERT_TRUE(fresh.status.ok()) << fresh.status.reason;
        ASSERT_EQ(fresh.snapshot.tracks.size(), 1U);
        EXPECT_NEAR(fresh.snapshot.tracks[0].ageSeconds, 0.1, kTol);
        EXPECT_EQ(fresh.snapshot.obstaclePointsEnuM.size(), 104U);
        EXPECT_EQ(fresh.snapshot.occupancy.size(), 5U);
        const NearestObstacleResult nearestFresh = map.nearestObstacle(Vec2(1.0, 0.0), 0.6, 0.49);
        ASSERT_TRUE(nearestFresh.status.ok());
        EXPECT_TRUE(nearestFresh.found);
    }

    // 过期后（最后观测 .5 + 1.6 = 2.1 s 达到生命周期）三视图应为空。
    const EchoUpdateResult expired = map.update(makeObservation(2.1, {}));
    ASSERT_TRUE(expired.status.ok()) << expired.status.reason;
    EXPECT_EQ(expired.expiredTrackCount, 1U);
    const ObstacleSnapshotResult afterExpiry = map.snapshot(2.1);
    ASSERT_TRUE(afterExpiry.status.ok()) << afterExpiry.status.reason;
    EXPECT_TRUE(afterExpiry.snapshot.obstaclePointsEnuM.empty());
    EXPECT_TRUE(afterExpiry.snapshot.tracks.empty());
    EXPECT_TRUE(afterExpiry.snapshot.occupancy.empty());
    const NearestObstacleResult noneAfter = map.nearestObstacle(Vec2(1.0, 0.0), 2.1);
    ASSERT_TRUE(noneAfter.status.ok());
    EXPECT_FALSE(noneAfter.found);
}

TEST(NavMappingTest, ObstacleMapUnconfirmedAndOccupancyClippedSemantics) {
    ObstacleMap map({}, EchoGridResolution::Sparse16);
    EchoUpdateResult update =
        map.update(makeObservation(0.0, {Vec2(2.0, 0.0)}, Vec2::Zero(), {1U}));
    ASSERT_TRUE(update.status.ok()) << update.status.reason;
    {
        const ObstacleSnapshotResult result = map.snapshot(0.05);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        // 未确认航迹不进入预测包络，但仍出现在航迹列表与观测占用栅格中（首帧即可用于近障制动）。
        EXPECT_TRUE(result.snapshot.obstaclePointsEnuM.empty());
        ASSERT_EQ(result.snapshot.tracks.size(), 1U);
        EXPECT_FALSE(result.snapshot.tracks[0].confirmed);
        EXPECT_TRUE(result.snapshot.tracks[0].clipped);
        ASSERT_EQ(result.snapshot.occupancy.size(), 1U);
        EXPECT_EQ(result.snapshot.occupancy[0].cellX, 29);
        EXPECT_EQ(result.snapshot.occupancy[0].cellY, 0);
        expectVec2Near(result.snapshot.occupancy[0].centerEnuM, 2.03, 0.0);
        EXPECT_TRUE(result.snapshot.occupancy[0].clipped);
        EXPECT_NEAR(result.snapshot.occupancy[0].lastObservationTimeSeconds, 0.0, kTol);
        const NearestObstacleResult nearest = map.nearestObstacle(Vec2(2.0, 0.0), 0.05);
        ASSERT_TRUE(nearest.status.ok());
        EXPECT_FALSE(nearest.found);
    }
    // 第二次观测（非 clipped）确认航迹；占用格最新样本不再带 clipped。
    update = map.update(makeObservation(0.034, {Vec2(2.0, 0.0)}));
    ASSERT_TRUE(update.status.ok()) << update.status.reason;
    {
        const ObstacleSnapshotResult result = map.snapshot(0.034);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        ASSERT_FALSE(result.snapshot.obstaclePointsEnuM.empty());
        ASSERT_EQ(result.snapshot.tracks.size(), 1U);
        EXPECT_TRUE(result.snapshot.tracks[0].confirmed);
        EXPECT_FALSE(result.snapshot.tracks[0].clipped);
        ASSERT_EQ(result.snapshot.occupancy.size(), 1U);
        EXPECT_FALSE(result.snapshot.occupancy[0].clipped);
        EXPECT_NEAR(result.snapshot.occupancy[0].lastObservationTimeSeconds, 0.034, kTol);
        const NearestObstacleResult nearest = map.nearestObstacle(Vec2(2.0, 0.0), 0.034);
        ASSERT_TRUE(nearest.status.ok());
        EXPECT_TRUE(nearest.found);
    }

    // 占用栅格上限显式拒绝（查询层），不影响已存航迹。
    {
        ObstacleMapConfig config;
        config.maxOccupancyCells = 1;
        ObstacleMap limited({}, EchoGridResolution::Sparse16, config);
        ASSERT_TRUE(limited.update(makeObservation(0.0, {Vec2(2.0, 0.0)})).status.ok());
        ASSERT_TRUE(limited
                        .update(makeObservation(0.034, {Vec2(2.0, 0.0), Vec2(5.0, 0.0)}))
                        .status.ok());
        const ObstacleSnapshotResult overflow = limited.snapshot(0.034);
        EXPECT_FALSE(overflow.status.ok());
        EXPECT_EQ(overflow.status.error, MappingError::CapacityExceeded);
        EXPECT_TRUE(overflow.snapshot.occupancy.empty());
        EXPECT_EQ(limited.echoMap().trackCount(), 2U);
    }
    {
        ObstacleMapConfig invalid;
        invalid.maxOccupancyCells = 0;
        EXPECT_THROW(ObstacleMap({}, EchoGridResolution::Dense32, invalid), std::invalid_argument);
    }
    EXPECT_THROW(ObstacleMap({Vec2(0.0, std::numeric_limits<double>::quiet_NaN())}),
                 std::invalid_argument);
}

TEST(NavMappingTest, ObstacleMapRejectsInvalidQueryAndUpdateInputs) {
    ObstacleMap map({});
    ASSERT_TRUE(map.update(makeObservation(0.5, {Vec2(1.0, 0.0), Vec2(1.0, 0.14)})).status.ok());

    const ObstacleSnapshotResult rollbackSnapshot = map.snapshot(0.4);
    EXPECT_FALSE(rollbackSnapshot.status.ok());
    EXPECT_EQ(rollbackSnapshot.status.error, MappingError::NonMonotonicTime);
    EXPECT_TRUE(rollbackSnapshot.snapshot.tracks.empty());

    EXPECT_EQ(map.snapshot(std::numeric_limits<double>::quiet_NaN()).status.error,
              MappingError::NonFiniteTime);
    EXPECT_EQ(map.snapshot(0.5, std::numeric_limits<double>::infinity()).status.error,
              MappingError::NonFiniteTime);

    const NearestObstacleResult badPosition =
        map.nearestObstacle(Vec2(std::numeric_limits<double>::quiet_NaN(), 0.0), 0.5);
    EXPECT_EQ(badPosition.status.error, MappingError::NonFinitePosition);
    EXPECT_FALSE(badPosition.found);
    const NearestObstacleResult rollbackNearest = map.nearestObstacle(Vec2(1.0, 0.0), 0.4);
    EXPECT_EQ(rollbackNearest.status.error, MappingError::NonMonotonicTime);
    EXPECT_FALSE(rollbackNearest.found);
    EXPECT_EQ(map.nearestObstacle(Vec2(1.0, 0.0), std::numeric_limits<double>::quiet_NaN()).status.error,
              MappingError::NonFiniteTime);
    EXPECT_EQ(map.nearestObstacle(Vec2(1.0, 0.0), 0.5, std::numeric_limits<double>::quiet_NaN())
                  .status.error,
              MappingError::NonFiniteTime);

    const ObstacleSegmentDistanceResult badSegment = map.nearestObstacleToSegment(
        Vec2(1.0, 0.0), Vec2(std::numeric_limits<double>::quiet_NaN(), 0.0), 0.5);
    EXPECT_EQ(badSegment.status.error, MappingError::NonFinitePosition);
    EXPECT_FALSE(badSegment.found);
    EXPECT_EQ(map.nearestObstacleToSegment(Vec2(1.0, 0.0), Vec2(2.0, 0.0), 0.4).status.error,
              MappingError::NonMonotonicTime);

    const EchoUpdateResult rollbackUpdate = map.update(makeObservation(0.4, {}));
    EXPECT_FALSE(rollbackUpdate.status.ok());
    EXPECT_EQ(rollbackUpdate.status.error, MappingError::NonMonotonicTime);
    EXPECT_EQ(map.echoMap().trackCount(), 1U);
    EXPECT_NEAR(*map.lastUpdateTimeSeconds(), 0.5, kTol);

    const EchoUpdateResult nonFiniteUpdate = map.update(
        makeObservation(0.6, {Vec2(std::numeric_limits<double>::quiet_NaN(), 0.0)}));
    EXPECT_FALSE(nonFiniteUpdate.status.ok());
    EXPECT_EQ(nonFiniteUpdate.status.error, MappingError::NonFiniteCloudPoint);
    EXPECT_EQ(map.echoMap().trackCount(), 1U);
    EXPECT_NEAR(*map.lastUpdateTimeSeconds(), 0.5, kTol);
}

TEST(NavMappingTest, ActiveScanPairCrossesPiAndChecksMotion) {
    // 旧 test_pair_crosses_pi_and_checks_motion 参数化金样。
    struct Case {
        double x;
        double z;
        double yaw;
        bool expected;
    };
    const double step = kPi / 4.0;
    const std::vector<Case> cases = {
        {0.10, 0.08, 0.049, true},  {0.111, 0.0, 0.0, false}, {0.0, 0.091, 0.0, false},
        {0.0, 0.0, -0.051, false},  {0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, false},
        {0.0, 0.0, kPi, false},
    };
    for (const Case& item : cases) {
        std::vector<ActiveScanView> views = {
            scanFrame(0.0, 0.0, 1.0, kPi),
            scanFrame(item.x - 0.4, 0.0, 1.0 + item.z, -kPi + step + item.yaw),
        };
        const auto angle = [step](std::size_t, std::size_t) { return step; };
        const auto displacement = [](std::size_t, std::size_t) -> std::optional<ActiveScanMotion> {
            return ActiveScanMotion{Vec3(0.4, 0.0, 0.0)};
        };
        const std::optional<ActiveScanPair> pair = ActiveScan::selectPair(views, angle, displacement);
        if (item.expected) {
            ASSERT_TRUE(pair.has_value());
            EXPECT_EQ(pair->firstIndex, 0U);
            EXPECT_EQ(pair->lastIndex, 1U);
        } else {
            EXPECT_FALSE(pair.has_value());
        }
    }

    // difference 直接金样：位置差扣除第一次曝光机头系位移，偏航差扣除 turn 并跨 ±π wrap。
    const ActiveScanPose first{Vec3(0.0, 0.0, 1.0), kPi, 0.0, 0.0};
    const ActiveScanPose last{Vec3(-0.3, 0.0, 1.08), -kPi + step + 0.049, 0.0, 0.0};
    const std::optional<ActiveScanDelta> delta =
        ActiveScan::difference(first, last, step, ActiveScanMotion{Vec3(0.4, 0.0, 0.0)});
    ASSERT_TRUE(delta.has_value());
    expectVec3Near(delta->positionDeltaM, 0.10, 0.0, 0.08);
    EXPECT_NEAR(delta->yawDeltaRad, 0.049, kTol);
    const std::optional<ActiveScanDelta> noMotion = ActiveScan::difference(first, last, step);
    ASSERT_TRUE(noMotion.has_value());
    expectVec3Near(noMotion->positionDeltaM, -0.3, 0.0, 0.08);

    EXPECT_NEAR(ActiveScan::wrapAngle(kPi + 0.25), -kPi + 0.25, kTol);
    EXPECT_NEAR(ActiveScan::wrapAngle(3.0 * kPi), kPi, 1.0e-12);
    EXPECT_TRUE(std::isnan(ActiveScan::wrapAngle(std::numeric_limits<double>::quiet_NaN())));
    EXPECT_FALSE(ActiveScan::difference(first, last, std::numeric_limits<double>::infinity()).has_value());
    EXPECT_FALSE((ActiveScan::difference(first, last, step, ActiveScanMotion{Vec3(0.0, std::numeric_limits<double>::infinity(), 0.0)}))
                     .has_value());
}

TEST(NavMappingTest, ActiveScanRejectsBadSensorsAndSmallBaseline) {
    const std::vector<ActiveScanView> views = {scanFrame(0.0, 0.0, 1.0, 0.0),
                                               scanFrame(0.0, 0.0, 1.0, 0.6)};
    const auto angleNaN = [](std::size_t, std::size_t) {
        return std::numeric_limits<double>::quiet_NaN();
    };
    EXPECT_FALSE(ActiveScan::selectPair(views, angleNaN).has_value());

    const auto anglePoint6 = [](std::size_t, std::size_t) { return 0.6; };
    const auto infiniteMotion = [](std::size_t, std::size_t) -> std::optional<ActiveScanMotion> {
        return ActiveScanMotion{Vec3(std::numeric_limits<double>::infinity(), 0.0, 0.0)};
    };
    EXPECT_FALSE(ActiveScan::selectPair(views, anglePoint6, infiniteMotion).has_value());
    const auto missingMotion = [](std::size_t, std::size_t) -> std::optional<ActiveScanMotion> {
        return std::nullopt;
    };
    EXPECT_FALSE(ActiveScan::selectPair(views, anglePoint6, missingMotion).has_value());

    const std::vector<ActiveScanView> smallBaseline = {scanFrame(0.0, 0.0, 1.0, 0.0),
                                                      scanFrame(0.0, 0.0, 1.0, 0.4)};
    const auto anglePoint4 = [](std::size_t, std::size_t) { return 0.4; };
    EXPECT_FALSE(ActiveScan::selectPair(smallBaseline, anglePoint4).has_value());

    const std::vector<ActiveScanView> badLast = {scanFrame(), ActiveScanView{}};
    EXPECT_FALSE(ActiveScan::selectPair(badLast, anglePoint6).has_value());

    ActiveScanView missingPose;
    missingPose.ok = true;
    EXPECT_FALSE(ActiveScan::selectPair({scanFrame(), missingPose}, anglePoint6).has_value());

    ActiveScanView nonFinitePose = scanFrame();
    nonFinitePose.pose->yawRad = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ActiveScan::selectPair({scanFrame(), nonFinitePose}, anglePoint6).has_value());
    EXPECT_FALSE(ActiveScan::selectPair({scanFrame()}, anglePoint6).has_value());

    // 空 angle 回调属于调用方编程错误，显式抛异常而非静默通过。
    EXPECT_THROW(static_cast<void>(ActiveScan::selectPair(
                     {scanFrame(), scanFrame(0.0, 0.0, 1.0, 0.6)}, ActiveScan::AngleProvider{})),
                 std::invalid_argument);
}

TEST(NavMappingTest, ActiveScanSelectsLowestErrorAndHonorsThresholds) {
    // 三个候选：0 误差 0.636、1 无效被跳过、2 误差 0.182；选 2；无效视角不调用 angle。
    {
        std::vector<ActiveScanView> views = {
            scanFrame(-0.05, 0.0, 0.0, 0.0),
            ActiveScanView{},
            scanFrame(0.0, 0.0, 0.0, 0.0),
            scanFrame(0.02, 0.0, 0.0, 1.0),
        };
        std::vector<std::size_t> angleCalls;
        const auto angle = [&angleCalls](std::size_t firstIndex, std::size_t) {
            angleCalls.push_back(firstIndex);
            return 1.0;
        };
        const std::optional<ActiveScanPair> pair = ActiveScan::selectPair(views, angle);
        ASSERT_TRUE(pair.has_value());
        EXPECT_EQ(pair->firstIndex, 2U);
        EXPECT_EQ(pair->lastIndex, 3U);
        ASSERT_EQ(angleCalls.size(), 2U);
        EXPECT_EQ(angleCalls[0], 0U);
        EXPECT_EQ(angleCalls[1], 2U);
    }
    // 误差并列时保留较小下标（严格 < 才替换）。
    {
        std::vector<ActiveScanView> views = {
            scanFrame(-0.02, 0.0, 0.0, 0.0),
            scanFrame(0.02, 0.0, 0.0, 0.0),
            scanFrame(0.0, 0.0, 0.0, 1.0),
        };
        const auto angle = [](std::size_t, std::size_t) { return 1.0; };
        const std::optional<ActiveScanPair> pair = ActiveScan::selectPair(views, angle);
        ASSERT_TRUE(pair.has_value());
        EXPECT_EQ(pair->firstIndex, 0U);
    }
    // 位移补偿：无补偿时误差 >1 被拒；提供补偿后选中；某候选 displacement 返回非法值时保守跳过该候选。
    {
        std::vector<ActiveScanView> views = {
            scanFrame(0.0, 0.0, 0.0, 0.0),
            scanFrame(0.4, 0.0, 0.0, 0.0),
            scanFrame(0.4, 0.0, 0.0, 1.0),
        };
        const auto angle = [](std::size_t, std::size_t) { return 1.0; };
        const std::optional<ActiveScanPair> uncompensated = ActiveScan::selectPair(views, angle);
        ASSERT_TRUE(uncompensated.has_value());
        EXPECT_EQ(uncompensated->firstIndex, 1U);
        const auto compensate = [](std::size_t, std::size_t)
            -> std::optional<ActiveScanMotion> {
            return ActiveScanMotion{Vec3(0.4, 0.0, 0.0)};
        };
        const std::optional<ActiveScanPair> compensated =
            ActiveScan::selectPair(views, angle, compensate);
        ASSERT_TRUE(compensated.has_value());
        EXPECT_EQ(compensated->firstIndex, 0U);
        const auto partiallyInvalid = [](std::size_t firstIndex, std::size_t)
            -> std::optional<ActiveScanMotion> {
            if (firstIndex == 1U) {
                return std::nullopt;
            }
            return ActiveScanMotion{Vec3(0.4, 0.0, 0.0)};
        };
        const std::optional<ActiveScanPair> conservative =
            ActiveScan::selectPair(views, angle, partiallyInvalid);
        ASSERT_TRUE(conservative.has_value());
        EXPECT_EQ(conservative->firstIndex, 0U);
    }
    // 误差门限：位置/高度/偏航边界内接受，越界保守拒绝。
    const auto singlePair = [](Vec3 firstPos, Vec3 lastPos, double firstYaw, double lastYaw,
                               double turn) -> std::optional<ActiveScanPair> {
        std::vector<ActiveScanView> views;
        ActiveScanView first;
        first.ok = true;
        first.pose = ActiveScanPose{firstPos, firstYaw, 0.0, 0.0};
        views.push_back(first);
        ActiveScanView last;
        last.ok = true;
        last.pose = ActiveScanPose{lastPos, lastYaw, 0.0, 0.0};
        views.push_back(last);
        const auto angle = [turn](std::size_t, std::size_t) { return turn; };
        return ActiveScan::selectPair(views, angle);
    };
    EXPECT_TRUE(singlePair(Vec3::Zero(), Vec3(0.1099, 0.0, 0.0), 0.0, 1.0, 1.0).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3(0.1101, 0.0, 0.0), 0.0, 1.0, 1.0).has_value());
    EXPECT_TRUE(singlePair(Vec3::Zero(), Vec3(0.0, 0.0, 0.0899), 0.0, 1.0, 1.0).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3(0.0, 0.0, 0.0901), 0.0, 1.0, 1.0).has_value());
    EXPECT_TRUE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 1.0499, 1.0).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 1.0501, 1.0).has_value());
    // 基线门限 0.44 rad：turn 或两视角偏航差任一不足即拒绝。
    EXPECT_TRUE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 0.45, 0.45).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 0.43, 0.43).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 1.0, 0.43).has_value());
    EXPECT_FALSE(singlePair(Vec3::Zero(), Vec3::Zero(), 0.0, 0.43, 1.0).has_value());
}

TEST(NavMappingTest, PoseContinuityPlausibleAndRelockGates) {
    const PlanarPose origin{};
    EXPECT_FALSE(plausiblePoseStep(origin, origin, 0.0));
    EXPECT_FALSE(plausiblePoseStep(origin, origin, 0.5));
    EXPECT_FALSE(plausiblePoseStep(origin, origin, -0.01));
    PlanarPose jump = origin;
    jump.positionEnuM = Vec3(1.0, 0.0, 0.0);
    EXPECT_FALSE(plausiblePoseStep(origin, jump, 0.067));
    EXPECT_TRUE(plausiblePoseStep(origin, origin, 0.067));

    // dt=0.1：位置限值 0.03 + 5.5*0.1 = 0.58 m；偏航限值 0.02 + 2.25*0.1 = 0.245 rad。
    PlanarPose moved = origin;
    moved.positionEnuM = Vec3(0.58, 0.0, 0.0);
    EXPECT_TRUE(plausiblePoseStep(origin, moved, 0.1));
    moved.positionEnuM = Vec3(0.581, 0.0, 0.0);
    EXPECT_FALSE(plausiblePoseStep(origin, moved, 0.1));
    PlanarPose turned = origin;
    turned.yawRad = 0.245;
    EXPECT_TRUE(plausiblePoseStep(origin, turned, 0.1));
    turned.yawRad = 0.246;
    EXPECT_FALSE(plausiblePoseStep(origin, turned, 0.1));
    PlanarPose left;
    left.yawRad = kPi - 0.01;
    PlanarPose right;
    right.yawRad = -kPi + 0.01;
    EXPECT_TRUE(plausiblePoseStep(left, right, 0.067));
    EXPECT_TRUE(plausiblePoseStep(origin, origin, 0.34));
    EXPECT_FALSE(plausiblePoseStep(origin, origin, 0.3401));
    PlanarPose nonFinite = origin;
    nonFinite.positionEnuM.y() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(plausiblePoseStep(origin, nonFinite, 0.067));
    EXPECT_FALSE(plausiblePoseStep(origin, origin, 0.067, -1.0, 2.25));

    TimedPlanarPose last{1.0, origin};
    TimedPlanarPose before{0.8, origin};
    EXPECT_TRUE(canRelockFromHold(last, before, 5.0, 0.3));
    EXPECT_FALSE(canRelockFromHold(last, before, 9.0, 0.3));
    EXPECT_FALSE(canRelockFromHold(last, before, 5.0, 1.0));
    EXPECT_FALSE(canRelockFromHold(last, std::nullopt, 5.0, 0.3));
    EXPECT_FALSE(canRelockFromHold(last, before, 0.0, 0.3));
    EXPECT_TRUE(canRelockFromHold(last, before, 8.0, 0.75));
    EXPECT_FALSE(canRelockFromHold(last, before, 5.0, 0.751));

    TimedPlanarPose movedBefore = before;
    movedBefore.pose.positionEnuM = Vec3(0.3, 0.0, 0.0);
    EXPECT_FALSE(canRelockFromHold(last, movedBefore, 5.0, 0.3));

    // dt 必须在 [0.08, 0.35]：在 0.2 s 基线内位移 < 0.35*dt=0.07 m、偏航 < 0.25*dt=0.05 rad。
    TimedPlanarPose tooClose{0.93, origin};
    TimedPlanarPose tooFar{0.64, origin};
    EXPECT_FALSE(canRelockFromHold(last, tooClose, 5.0, 0.3));
    EXPECT_FALSE(canRelockFromHold(last, tooFar, 5.0, 0.3));
    // 注意二进制浮点：1.0-0.92=0.07999999999999996 < 0.08，旧实现同样拒绝；取 0.919/0.651 验证区间内部。
    TimedPlanarPose minBaseline{0.919, origin};
    TimedPlanarPose maxBaseline{0.651, origin};
    EXPECT_TRUE(canRelockFromHold(last, minBaseline, 5.0, 0.3));
    EXPECT_TRUE(canRelockFromHold(last, maxBaseline, 5.0, 0.3));
    TimedPlanarPose atLimit = before;
    atLimit.pose.positionEnuM = Vec3(0.07, 0.0, 0.0);
    EXPECT_FALSE(canRelockFromHold(last, atLimit, 5.0, 0.3));
    atLimit.pose.positionEnuM = Vec3(0.069, 0.0, 0.0);
    EXPECT_TRUE(canRelockFromHold(last, atLimit, 5.0, 0.3));
    TimedPlanarPose spinning = before;
    spinning.pose.yawRad = 0.05;
    EXPECT_FALSE(canRelockFromHold(last, spinning, 5.0, 0.3));
    spinning.pose.yawRad = 0.049;
    EXPECT_TRUE(canRelockFromHold(last, spinning, 5.0, 0.3));

    // 非有限输入保守拒绝（旧 NaN anchorAge 可能漏过）。
    EXPECT_FALSE(canRelockFromHold(last, before, std::numeric_limits<double>::quiet_NaN(), 0.3));
    EXPECT_FALSE(canRelockFromHold(last, before, 5.0, std::numeric_limits<double>::quiet_NaN()));
    TimedPlanarPose badPose = before;
    badPose.pose.yawRad = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(canRelockFromHold(last, badPose, 5.0, 0.3));
}

TEST(NavMappingTest, PoseContinuityDeltaRoundTripAndWrap) {
    PlanarPose local;
    local.positionEnuM = Vec3(0.3, 7.0, 1.0);
    local.yawRad = -178.0 * kPi / 180.0;
    local.pitchRad = 0.03;
    local.rollRad = -0.02;
    PlanarPose reference;
    reference.positionEnuM = Vec3(3.0, 2.0, 2.3);
    reference.yawRad = 177.0 * kPi / 180.0;

    const PlanarTransform transform = poseDelta(local, reference);
    const PlanarPose roundTrip = fromLocal(local, transform);
    EXPECT_NEAR(roundTrip.positionEnuM.x(), reference.positionEnuM.x(), 1.0e-10);
    EXPECT_NEAR(roundTrip.positionEnuM.y(), reference.positionEnuM.y(), 1.0e-10);
    EXPECT_NEAR(roundTrip.positionEnuM.z(), reference.positionEnuM.z(), 1.0e-10);
    EXPECT_NEAR(wrapAngleRad(roundTrip.yawRad - reference.yawRad), 0.0, 1.0e-10);
    EXPECT_NEAR(roundTrip.pitchRad, local.pitchRad, 0.0);
    EXPECT_NEAR(roundTrip.rollRad, local.rollRad, 0.0);
    EXPECT_NEAR(wrapAngleRad(reference.yawRad - local.yawRad), -5.0 * kPi / 180.0, 1.0e-10);

    PlanarPose nonFinite = local;
    nonFinite.positionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(poseDelta(nonFinite, reference), std::invalid_argument);
    EXPECT_THROW(fromLocal(local, PlanarTransform{std::numeric_limits<double>::quiet_NaN(), Vec3::Zero()}),
                 std::invalid_argument);
}

TEST(NavMappingTest, EchoProjectorDecodesEncodingsAndProjectsGolden) {
    struct EncodingCase {
        EchoDepthEncoding encoding;
        double value;
    };
    const std::vector<EncodingCase> encodings = {
        {EchoDepthEncoding::SlantMillimeters, 1250.0},
        {EchoDepthEncoding::AxialMillimeters, 1000.0},
        {EchoDepthEncoding::AxialMeters, 1.0},
    };
    for (const std::uint8_t zones : {static_cast<std::uint8_t>(16), static_cast<std::uint8_t>(32)}) {
        const std::size_t zoneCount = static_cast<std::size_t>(zones) * zones;
        EchoProjector projector(makeRays(zones), Vec3(0.05, 0.0, 0.0));
        EXPECT_EQ(projector.zonesPerSide(), zones);
        EXPECT_EQ(projector.zoneCount(), zoneCount);
        for (const EncodingCase& item : encodings) {
            EchoDepthFrame frame;
            frame.stampSeconds = 1.0;
            frame.encoding = item.encoding;
            frame.values.assign(zoneCount, 0.0);
            frame.validMask.assign(zoneCount, 1U);
            const std::size_t row = 7;
            const std::size_t col0 = 0;
            const std::size_t col2 = 2;
            frame.values[row * zones + col0] = item.value;
            frame.values[row * zones + col2] = item.value;
            if (item.encoding == EchoDepthEncoding::AxialMeters) {
                frame.values[8 * zones + 8] = std::numeric_limits<double>::quiet_NaN();
            } else {
                frame.values[8 * zones + 8] = 65535.0;
            }
            frame.validMask[row * zones + col2] = 0U;

            const EchoDepthResult depth = projector.decodeDepth(frame);
            ASSERT_TRUE(depth.status.ok()) << depth.status.reason;
            EXPECT_EQ(depth.stampSeconds, 1.0);
            EXPECT_EQ(depth.validZoneCount, 1U);
            EXPECT_NEAR(depth.axialDepthM[row * zones + col0], 1.0, 1.0e-12);
            EXPECT_TRUE(std::isinf(depth.axialDepthM[row * zones + col2]));
            EXPECT_TRUE(std::isinf(depth.axialDepthM[8 * zones + 8]));

            EchoProjectionInput input;
            input.axialDepthM = depth.axialDepthM;
            input.sensorPositionEnuM = Vec2(2.0, 3.0);
            input.bodyFluToWorldEnu = Matrix3::Identity();
            input.yawEnuRad = 0.0;
            input.includeBoundary = true;
            const EchoProjectionResult projection = projector.project(input);
            ASSERT_TRUE(projection.status.ok()) << projection.status.reason;
            ASSERT_EQ(projection.projection.cloudEnuM.size(), 1U);
            expectVec2Near(projection.projection.cloudEnuM[0], 3.05, 3.75, 1.0e-12);
            EXPECT_TRUE(projection.projection.laneDistancesM.empty());
            ASSERT_EQ(projection.projection.boundary.size(), 1U);
            EXPECT_EQ(projection.projection.boundary[0], 1U);
        }
    }
}

TEST(NavMappingTest, EchoProjectorLaneWidthsDockingAndVelocityPaths) {
    // 旧 project 金样：列 6/7/8 的横向偏移分别为 0.12/0.18/0.20 m。
    std::vector<Vec3> rays(16U * 16U, Vec3(1.0, 0.0, 0.0));
    for (std::size_t row = 0; row < 16; ++row) {
        rays[row * 16 + 6] = Vec3(1.0, 0.12, 0.0);
        rays[row * 16 + 7] = Vec3(1.0, 0.18, 0.0);
        rays[row * 16 + 8] = Vec3(1.0, 0.20, 0.0);
    }
    EchoProjector projector(rays, Vec3::Zero());
    EchoProjectionInput input;
    input.axialDepthM.assign(256, std::numeric_limits<double>::infinity());
    input.axialDepthM[8 * 16 + 6] = 1.0;
    input.axialDepthM[8 * 16 + 7] = 1.0;
    input.axialDepthM[8 * 16 + 8] = 1.0;
    input.sensorPositionEnuM = Vec2::Zero();
    input.bodyFluToWorldEnu = Matrix3::Identity();
    input.yawEnuRad = 0.0;
    input.includeBoundary = true;

    {
        const EchoProjectionResult result = projector.project(input);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        ASSERT_EQ(result.projection.cloudEnuM.size(), 3U);
        expectVec2Near(result.projection.cloudEnuM[0], 1.0, 0.12);
        expectVec2Near(result.projection.cloudEnuM[1], 1.0, 0.18);
        expectVec2Near(result.projection.cloudEnuM[2], 1.0, 0.20);
        ASSERT_EQ(result.projection.laneDistancesM.size(), 1U);
        EXPECT_NEAR(result.projection.laneDistancesM[0], 1.0, kTol);
        EXPECT_EQ(result.projection.boundary, (std::vector<std::uint8_t>{0U, 0U, 0U}));
    }
    {
        // 目标走廊：横向限宽 0.14 m，x 改用水平欧氏距离。
        input.targetEnuM = Vec2(5.0, 0.0);
        input.velocityEnuMps = Vec2(0.0, 0.0);
        const EchoProjectionResult result = projector.project(input);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        ASSERT_EQ(result.projection.laneDistancesM.size(), 1U);
        EXPECT_NEAR(result.projection.laneDistancesM[0], 1.0071742649611337, kTol);
    }
    {
        // 库位低速：宽 0.116 m，横向 0.12 m 不再入廊。
        input.docking = true;
        const EchoProjectionResult result = projector.project(input);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        EXPECT_TRUE(result.projection.laneDistancesM.empty());
    }
    {
        // 速度 2.2 m/s：宽 0.14 + 0.05 = 0.19 m，0.12/0.18 m 入廊。
        input.docking = false;
        input.velocityEnuMps = Vec2(2.2, 0.0);
        const EchoProjectionResult result = projector.project(input);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        ASSERT_EQ(result.projection.laneDistancesM.size(), 2U);
        EXPECT_NEAR(result.projection.laneDistancesM[0], 1.0071742649611337, kTol);
        EXPECT_NEAR(result.projection.laneDistancesM[1], 1.016070863670443, kTol);
    }
    {
        // 目标距离 <=0.01 m：退回航向走廊，x 保持前向投影值 1.0。
        input.velocityEnuMps = Vec2(0.0, 0.0);
        input.targetEnuM = Vec2(0.0, 0.0);
        const EchoProjectionResult result = projector.project(input);
        ASSERT_TRUE(result.status.ok()) << result.status.reason;
        ASSERT_EQ(result.projection.laneDistancesM.size(), 1U);
        EXPECT_NEAR(result.projection.laneDistancesM[0], 1.0, kTol);
    }

    // 目标横向偏移时，正前方回波不在目标走廊内（旧实现会覆盖航向走廊判定）。
    {
        std::vector<Vec3> straightRays(16U * 16U, Vec3(1.0, 0.0, 0.0));
        EchoProjector straight(straightRays, Vec3::Zero());
        EchoProjectionInput straightInput;
        straightInput.axialDepthM.assign(256, std::numeric_limits<double>::infinity());
        straightInput.axialDepthM[8 * 16 + 8] = 1.5;
        straightInput.sensorPositionEnuM = Vec2::Zero();
        straightInput.yawEnuRad = 0.0;
        straightInput.velocityEnuMps = Vec2(0.0, 0.0);
        straightInput.targetEnuM = Vec2(5.0, 2.0);
        const EchoProjectionResult offsetTarget = straight.project(straightInput);
        ASSERT_TRUE(offsetTarget.status.ok()) << offsetTarget.status.reason;
        ASSERT_EQ(offsetTarget.projection.cloudEnuM.size(), 1U);
        expectVec2Near(offsetTarget.projection.cloudEnuM[0], 1.5, 0.0);
        EXPECT_TRUE(offsetTarget.projection.laneDistancesM.empty());
        straightInput.targetEnuM = Vec2(5.0, 0.0);
        const EchoProjectionResult onAxis = straight.project(straightInput);
        ASSERT_TRUE(onAxis.status.ok()) << onAxis.status.reason;
        ASSERT_EQ(onAxis.projection.laneDistancesM.size(), 1U);
        EXPECT_NEAR(onAxis.projection.laneDistancesM[0], 1.5, kTol);
    }
}

TEST(NavMappingTest, EchoProjectorHeightBandBoundaryAndInvalidInputs) {
    // 高度带 |z| < 0.165 m；首末列回波带 boundary；点顺序保持 row-major。
    std::vector<Vec3> rays(16U * 16U, Vec3(1.0, 0.0, 0.0));
    rays[0 * 16 + 0] = Vec3(1.0, 0.0, 0.20);
    rays[0 * 16 + 15] = Vec3(1.0, 0.0, -0.10);
    rays[8 * 16 + 0] = Vec3(1.0, 0.0, 0.10);
    EchoProjector projector(rays, Vec3::Zero());
    EchoProjectionInput input;
    input.axialDepthM.assign(256, std::numeric_limits<double>::infinity());
    input.axialDepthM[0 * 16 + 0] = 1.0;
    input.axialDepthM[0 * 16 + 15] = 1.0;
    input.axialDepthM[8 * 16 + 0] = 1.0;
    input.axialDepthM[8 * 16 + 7] = 1.0;
    input.axialDepthM[8 * 16 + 15] = 1.0;
    input.sensorPositionEnuM = Vec2(2.0, 3.0);
    input.yawEnuRad = 0.0;
    input.includeBoundary = true;
    const EchoProjectionResult result = projector.project(input);
    ASSERT_TRUE(result.status.ok()) << result.status.reason;
    ASSERT_EQ(result.projection.cloudEnuM.size(), 4U);
    for (const Vec2& point : result.projection.cloudEnuM) {
        expectVec2Near(point, 3.0, 3.0);
    }
    EXPECT_EQ(result.projection.boundary, (std::vector<std::uint8_t>{1U, 1U, 0U, 1U}));
    ASSERT_EQ(result.projection.laneDistancesM.size(), 4U);
    for (const double distance : result.projection.laneDistancesM) {
        EXPECT_NEAR(distance, 1.0, kTol);
    }

    // 深度解码错误：尺寸、编码、掩码、无有效测量、非有限时间戳。
    {
        const EchoProjector small(makeRays(16), Vec3(0.05, 0.0, 0.0));
        EchoDepthFrame frame;
        frame.stampSeconds = 1.0;
        frame.values.assign(10, 0.0);
        frame.noReturnConfirmed = true;
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::InvalidDepthFrame);

        frame = EchoDepthFrame{};
        frame.stampSeconds = 1.0;
        frame.values.assign(256, 1.0);
        frame.encoding = static_cast<EchoDepthEncoding>(9);
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::UnsupportedEncoding);

        frame = EchoDepthFrame{};
        frame.stampSeconds = 1.0;
        frame.values.assign(256, 1.0);
        frame.validMask.assign(256, 0U);
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::InvalidZoneMask);

        frame = EchoDepthFrame{};
        frame.stampSeconds = 1.0;
        frame.values.assign(256, 1.0);
        frame.validMask.assign(10, 1U);
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::InvalidZoneMask);

        frame = EchoDepthFrame{};
        frame.stampSeconds = 1.0;
        frame.values.assign(256, 0.0);
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::NoValidMeasurement);

        frame.values.assign(256, 1.0);
        frame.values[4] = 65535.0;
        frame.noReturnConfirmed = true;
        // 65535 无效但其余 255 区有效：解码成功且 validZoneCount 为 255。
        const EchoDepthResult sentinel = small.decodeDepth(frame);
        ASSERT_TRUE(sentinel.status.ok()) << sentinel.status.reason;
        EXPECT_EQ(sentinel.validZoneCount, 255U);
        EXPECT_TRUE(std::isinf(sentinel.axialDepthM[4]));

        frame.values.assign(256, 0.0);
        frame.noReturnConfirmed = true;
        const EchoDepthResult noReturn = small.decodeDepth(frame);
        ASSERT_TRUE(noReturn.status.ok()) << noReturn.status.reason;
        EXPECT_EQ(noReturn.validZoneCount, 0U);
        EchoProjectionInput noReturnInput;
        noReturnInput.axialDepthM = noReturn.axialDepthM;
        noReturnInput.includeBoundary = true;
        const EchoProjectionResult noReturnProjection = small.project(noReturnInput);
        ASSERT_TRUE(noReturnProjection.status.ok()) << noReturnProjection.status.reason;
        EXPECT_TRUE(noReturnProjection.projection.cloudEnuM.empty());
        EXPECT_TRUE(noReturnProjection.projection.laneDistancesM.empty());
        EXPECT_TRUE(noReturnProjection.projection.boundary.empty());

        frame.stampSeconds = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(small.decodeDepth(frame).status.error, MappingError::NonFiniteTime);
    }

    // 构造校验：尺寸、射线长度、非有限射线/偏移。
    EXPECT_THROW(EchoProjector(std::vector<Vec3>(255, Vec3(1.0, 0.0, 0.0)), Vec3::Zero()),
                 std::invalid_argument);
    EXPECT_THROW(EchoProjector(std::vector<Vec3>(256, Vec3(0.5, 0.0, 0.0)), Vec3::Zero()),
                 std::invalid_argument);
    {
        std::vector<Vec3> badRays(256, Vec3(1.0, 0.0, 0.0));
        badRays[3] = Vec3(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
        EXPECT_THROW(EchoProjector(badRays, Vec3::Zero()), std::invalid_argument);
    }
    EXPECT_THROW(EchoProjector(std::vector<Vec3>(256, Vec3(1.0, 0.0, 0.0)),
                               Vec3(std::numeric_limits<double>::infinity(), 0.0, 0.0)),
                 std::invalid_argument);

    // 投影输入校验。
    {
        const EchoProjector valid(makeRays(16), Vec3::Zero());
        EchoProjectionInput good;
        good.axialDepthM.assign(256, std::numeric_limits<double>::infinity());
        good.sensorPositionEnuM = Vec2::Zero();
        good.yawEnuRad = 0.0;

        EchoProjectionInput bad = good;
        bad.axialDepthM.resize(10);
        EXPECT_EQ(valid.project(bad).status.error, MappingError::InvalidDepthFrame);
        bad = good;
        bad.sensorPositionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(valid.project(bad).status.error, MappingError::NonFinitePosition);
        bad = good;
        bad.yawEnuRad = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(valid.project(bad).status.error, MappingError::NonFiniteYaw);
        bad = good;
        bad.bodyFluToWorldEnu = Matrix3::Zero();
        EXPECT_EQ(valid.project(bad).status.error, MappingError::InvalidRotation);
        bad = good;
        bad.bodyFluToWorldEnu = Matrix3::Identity();
        bad.bodyFluToWorldEnu(0, 0) = -1.0;
        EXPECT_EQ(valid.project(bad).status.error, MappingError::InvalidRotation);
        bad = good;
        bad.velocityEnuMps = Vec2(0.0, 0.0);
        EXPECT_EQ(valid.project(bad).status.error, MappingError::InvalidConfiguration);
        bad = good;
        bad.velocityEnuMps = Vec2(std::numeric_limits<double>::quiet_NaN(), 0.0);
        bad.targetEnuM = Vec2(5.0, 0.0);
        EXPECT_EQ(valid.project(bad).status.error, MappingError::NonFiniteMotion);
        bad = good;
        bad.velocityEnuMps = Vec2(0.0, 0.0);
        bad.targetEnuM = Vec2(5.0, std::numeric_limits<double>::infinity());
        EXPECT_EQ(valid.project(bad).status.error, MappingError::NonFiniteMotion);
    }
}
