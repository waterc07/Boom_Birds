#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "simulation/evaluation/AttackReview.hpp"
#include "simulation/evaluation/MissionVerdict.hpp"
#include "simulation/evaluation/LocalizationReview.hpp"
#include "simulation/evaluation/MovingCrossing.hpp"
#include "simulation/evaluation/OverlayTrackHistory.hpp"
#include "simulation/evaluation/ObservationReview.hpp"
#include "simulation/evaluation/RecoveryScore.hpp"
#include "simulation/evaluation/ReturnGate.hpp"
#include "simulation/evaluation/ScreenReview.hpp"
#include "simulation/evaluation/SurveyGate.hpp"
#include "simulation/evaluation/TrackScore.hpp"
#include "simulation/evaluation/VisitAudit.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kPi = 3.14159265358979323846;
// 旧 27UC HOME（flight_samples / clearance 共用）：场地 ENU m，yaw 度。
constexpr double kHomeX = 1.03237595;
constexpr double kHomeY = 1.03237595;
constexpr double kHomeZ = 2.1448983;
constexpr double kHomeYaw = 135.0;

WaypointSpec makePoint(double x, double y, double h = 0.58, double speed = 1.2, double hold = 0.0,
                       std::optional<double> yaw = std::nullopt) {
    WaypointSpec point;
    point.xM = x;
    point.yM = y;
    point.heightAboveHomeM = h;
    point.speedMps = speed;
    point.holdS = hold;
    point.yawDeg = yaw;
    return point;
}

VisitTrackSample makeVisitSample(double timeS, const WaypointSpec& point, double dx = 0.0, double dy = 0.0,
                                 double dz = 0.0) {
    VisitTrackSample sample;
    sample.timeS = timeS;
    sample.truthX = point.xM + dx;
    sample.truthY = point.yM + dy;
    sample.truthZ = kHomeZ + point.heightAboveHomeM + dz;
    sample.estimateX = point.xM;
    sample.estimateY = point.yM;
    sample.estimateZ = kHomeZ + point.heightAboveHomeM;
    sample.velocityX = 0.0;
    sample.velocityY = 0.0;
    sample.velocityZ = 0.0;
    return sample;
}

EvaluationEvent makeEvent(double timeS, const std::string& name, const std::string& detail = {}) {
    return EvaluationEvent{timeS, name, detail};
}

ScreenRecord screenRecord(int frame, double stampS, std::int64_t submitNs, std::int64_t readyNs,
                          const std::string& photoSha, const std::string& overlaySha) {
    ScreenRecord record;
    record.frame = frame;
    record.stampS = stampS;
    record.submitNs = submitNs;
    record.readyNs = readyNs;
    record.photoSha256 = photoSha;
    record.overlaySha256 = overlaySha;
    ScreenDetection detection;
    detection.kind = "base";
    detection.side = std::string("red");
    detection.x = 7.0;
    detection.y = 9.0;
    detection.width = 4.0;
    detection.height = 3.0;
    detection.score = 0.9;
    record.detections.push_back(detection);
    return record;
}

// ===== VisitAudit / 旧 rmuc2027_visits 与 score_plan 纯统计 =====

TEST(EvaluationScoringTest, VisitAuditMatchesOldNearestTruthGolden) {
    const std::vector<WaypointSpec> points = {makePoint(-1.4, 4.0), makePoint(1.6, 4.0)};
    const std::vector<EvaluationEvent> events = {
        makeEvent(1.0, "out", "1"),       makeEvent(3.0, "wp_reached", "1"),
        makeEvent(3.0, "out", "2"),       makeEvent(4.0, "vio_off"),
        makeEvent(7.0, "vio_map"),        makeEvent(7.0, "wp_resume", "2"),
        makeEvent(9.0, "wp_reached", "2"), makeEvent(9.0, "wp_return"),
        makeEvent(13.0, "wp_pass", "1")};
    const std::vector<VisitTrackSample> track = {
        makeVisitSample(1.0, points[0], 0.7, 0.0, 0.0),
        makeVisitSample(3.0, points[0], 0.08, 0.06, -0.035),
        makeVisitSample(8.94, points[1], 0.34, 0.0, 0.0),
        makeVisitSample(9.01, points[1], -0.10, 0.10, 0.075)};
    const VisitAuditResult result = auditPoints(points, events, track, kHomeZ);
    ASSERT_TRUE(result.ok);
    ASSERT_EQ(result.visits.size(), 2u);
    EXPECT_EQ(result.visits[0].index, 1);
    EXPECT_EQ(result.visits[1].index, 2);
    EXPECT_NEAR(*result.visits[0].xyM, 0.10, 1e-9);
    EXPECT_NEAR(*result.visits[0].zM, 0.035, 1e-9);
    EXPECT_NEAR(*result.visits[1].xyM, std::sqrt(0.02), 1e-9);
    EXPECT_NEAR(*result.visits[1].zM, 0.075, 1e-9);
    EXPECT_NEAR(*result.visits[0].windowS, 0.0, 1e-12);
    EXPECT_NEAR(*result.visits[1].windowS, 0.0, 1e-12);
}

TEST(EvaluationScoringTest, VisitAuditRejectsEstimateOnlyAndHoldViolations) {
    const WaypointSpec point = makePoint(1.0, 1.0);
    const auto one = [&](double trackTime, double dx, double dy, double dz) {
        return auditPoints({point}, {makeEvent(2.0, "wp_reached", "1")},
                           {makeVisitSample(trackTime, point, dx, dy, dz)}, kHomeZ);
    };
    EXPECT_FALSE(one(2.0, 0.15, 0.15, 0.0).ok);
    EXPECT_FALSE(one(2.0, 0.0, 0.0, -0.121).ok);
    EXPECT_FALSE(one(2.051, 0.0, 0.0, 0.0).ok);

    const WaypointSpec holdPoint = makePoint(1.0, 2.0, 0.58, 1.2, 0.3);
    std::vector<VisitTrackSample> clean;
    for (const double timeS : {0.65, 0.70, 0.80, 0.90, 1.0}) {
        clean.push_back(makeVisitSample(timeS, holdPoint));
    }
    const VisitAuditResult cleanResult =
        auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, clean, kHomeZ);
    ASSERT_TRUE(cleanResult.ok);
    EXPECT_NEAR(*cleanResult.visits[0].windowS, 0.3, 1e-9);

    // 旧测试逐项：保持窗口中点超速、估计/真值漂移都必须使整次复核失败。
    std::vector<VisitTrackSample> bad = clean;
    bad[2].velocityX = 0.14;
    bad[2].velocityY = 0.08;
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, bad, kHomeZ).ok);
    bad = clean;
    bad[2].velocityZ = -0.121;
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, bad, kHomeZ).ok);
    bad = clean;
    bad[2].estimateX = 1.1001;
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, bad, kHomeZ).ok);
    bad = clean;
    bad[2].truthZ = kHomeZ + 0.72;
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, bad, kHomeZ).ok);
    bad = clean;
    bad[2].truthY = 1.79;
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, bad, kHomeZ).ok);

    // 保持时间不足或遥测中断均不得确认。
    const std::vector<double> shortTimes = {0.72, 0.8, 0.9, 1.0};
    std::vector<VisitTrackSample> shortTrack;
    for (const double timeS : shortTimes) {
        shortTrack.push_back(makeVisitSample(timeS, holdPoint));
    }
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, shortTrack, kHomeZ).ok);
    std::vector<VisitTrackSample> gapTrack;
    for (const double timeS : {0.69, 0.9, 1.0}) {
        gapTrack.push_back(makeVisitSample(timeS, holdPoint));
    }
    EXPECT_FALSE(auditPoints({holdPoint}, {makeEvent(1.0, "wp_reached", "1")}, gapTrack, kHomeZ).ok);
}

TEST(EvaluationScoringTest, VisitAuditYawWrapAndMalformedEvidence) {
    const WaypointSpec point = makePoint(1.0, 2.0, 0.58, 1.2, 0.2, 179.0);
    std::vector<VisitTrackSample> rows;
    for (const double timeS : {0.8, 0.9, 1.0}) {
        VisitTrackSample row = makeVisitSample(timeS, point);
        row.truthYawRad = -179.0 * kPi / 180.0;
        row.estimateYawRad = -173.0 * kPi / 180.0;
        rows.push_back(row);
    }
    rows[1].truthYawRad = 173.0 * kPi / 180.0;
    const VisitAuditResult yawResult =
        auditPoints({point}, {makeEvent(1.0, "wp_reached", "1")}, rows, kHomeZ);
    ASSERT_TRUE(yawResult.ok);
    EXPECT_NEAR(*yawResult.visits[0].maxYawDeg, 6.0, 1e-9);
    EXPECT_NEAR(*yawResult.visits[0].yawErrorDeg, 2.0, 1e-9);
    EXPECT_NEAR(*yawResult.visits[0].maxEstimateYawDeg, 8.0, 1e-9);
    EXPECT_NEAR(*yawResult.visits[0].estimateYawDeg, -173.0, 1e-9);

    // 显式航向 NaN 不能借均值/默认值通过。
    std::vector<VisitTrackSample> badYaw = rows;
    badYaw[1].truthYawRad = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(auditPoints({point}, {makeEvent(1.0, "wp_reached", "1")}, badYaw, kHomeZ).ok);

    const WaypointSpec plain = makePoint(1.0, 2.0);
    const VisitAuditResult noYaw = auditPoints({plain}, {makeEvent(1.0, "wp_reached", "1")},
                                               {makeVisitSample(1.0, plain)}, kHomeZ);
    ASSERT_TRUE(noYaw.ok);
    EXPECT_FALSE(noYaw.visits[0].maxYawDeg.has_value());

    const std::vector<WaypointSpec> two = {makePoint(-1.4, 4.0), makePoint(1.6, 4.0)};
    for (const std::string index : {"0", "2", "-1", "bad", "1.2", "01"}) {
        EXPECT_FALSE(auditPoints({plain}, {makeEvent(1.0, "wp_reached", index)},
                                 {makeVisitSample(1.0, plain)}, kHomeZ)
                         .ok)
            << index;
    }
    // 重复/回归航迹与乱序事件。
    EXPECT_FALSE(auditPoints({plain}, {makeEvent(1.0, "wp_reached", "1")},
                             {makeVisitSample(1.0, plain), makeVisitSample(1.0, plain)}, kHomeZ)
                     .ok);
    EXPECT_FALSE(auditPoints({plain}, {makeEvent(1.0, "wp_reached", "1")},
                             {makeVisitSample(2.0, plain), makeVisitSample(1.0, plain)}, kHomeZ)
                     .ok);
    const auto sampleA = makeVisitSample(1.0, two[1]);
    const auto sampleB = makeVisitSample(2.0, two[0]);
    EXPECT_FALSE(auditPoints(two, {makeEvent(2.0, "wp_reached", "1"), makeEvent(1.0, "wp_reached", "2")},
                             {sampleA, sampleB}, kHomeZ)
                     .ok);
    // 每点必须按顺序各到达一次。
    const auto t1 = makeVisitSample(1.0, two[0]);
    const auto t2 = makeVisitSample(2.0, two[1]);
    EXPECT_FALSE(auditPoints(two, {makeEvent(1.0, "wp_reached", "1")}, {t1, t2}, kHomeZ).ok);
    EXPECT_FALSE(auditPoints(two, {makeEvent(1.0, "wp_reached", "2")}, {t1, t2}, kHomeZ).ok);
    EXPECT_FALSE(auditPoints(two, {makeEvent(1.0, "wp_reached", "1"), makeEvent(2.0, "wp_reached", "1")},
                             {t1, t2}, kHomeZ)
                     .ok);
}

struct CoverageFixture {
    std::vector<WindowTrackSample> track;
    std::vector<double> frames{4.0, 5.0, 6.0, 8.0, 9.0};
};

CoverageFixture makeCoverageFixture() {
    CoverageFixture fixture;
    const WaypointSpec point = makePoint(1.0, 2.0);
    const double gates[] = {1.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0};
    const double dxs[] = {0.01, 0.03, 0.02, 0.4, 0.01, 0.03, 0.02, 0.3};
    const double times[] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 9.0};
    for (int index = 0; index < 8; ++index) {
        const auto base = makeVisitSample(times[index], point, dxs[index]);
        WindowTrackSample row;
        row.timeS = times[index];
        row.estimateX = base.estimateX;
        row.estimateY = base.estimateY;
        row.estimateZ = base.estimateZ;
        row.truthX = base.truthX;
        row.truthY = base.truthY;
        row.truthZ = base.truthZ;
        row.vioOk = gates[index] == 1.0;
        row.wallS = times[index] * 1.1 + 0.02 * index;
        row.queueS = 0.02 * index;
        row.coupledCount = 2 * index;
        row.lastFlowS = (times[index] == 2.0 || times[index] == 4.0) ? 0.2 : 0.0;
        row.lastAltS = times[index] == 4.0 ? 0.3 : 0.0;
        row.lastCoupledS = 0.0;
        row.yawRad = 0.01;
        row.truthYawRad = 0.0;
        row.locked = true;
        fixture.track.push_back(row);
    }
    return fixture;
}

TEST(EvaluationScoringTest, WindowStatsMatchesOldGoldenIncludingRecoveryEvidence) {
    const CoverageFixture fixture = makeCoverageFixture();
    PhaseTimes phase;
    phase.wpReturnS = 5.0;
    phase.backEntryS = 8.0;
    phase.alignS = 9.0;
    WindowRecoveryEvidence noFault;
    const WindowStatsResult plain = windowStats(fixture.track, phase, noFault, fixture.frames);
    ASSERT_TRUE(plain.returnS.has_value());
    EXPECT_NEAR(*plain.returnS, 4.0, 1e-12);
    EXPECT_NEAR(*plain.okS, 2.0, 1e-12);
    EXPECT_EQ(*plain.returnN, 3u);
    EXPECT_EQ(*plain.okN, 2u);
    EXPECT_NEAR(*plain.returnStrictPct, 100.0 * 2.0 / 3.0, 1e-9);
    EXPECT_NEAR(*plain.returnTimePct, 50.0, 1e-12);
    EXPECT_NEAR(*plain.returnBadS, 2.0, 1e-12);
    EXPECT_NEAR(*plain.returnMaxBadS, 2.0, 1e-12);
    EXPECT_NEAR(*plain.returnXyP95M, 0.029, 1e-9);
    EXPECT_NEAR(*plain.returnVioHz, 0.75, 1e-12);
    EXPECT_FALSE(plain.restoredS.has_value());
    EXPECT_FALSE(plain.wallRecoveryS.has_value());
    EXPECT_FALSE(plain.relocked.has_value());
    EXPECT_FALSE(plain.vioOk.has_value());

    phase.vioOffS = 1.0;
    phase.vioMapS = 3.0;
    phase.secondViewS = 2.8;
    phase.mapReadyS = 3.0;
    WindowRecoveryEvidence injection;
    injection.faultVio = true;
    injection.faultSpeedMps = 0.6;
    injection.stoppedS = 0.5;
    injection.searchHits = 2;
    injection.vioCut = true;
    injection.vioGateErrors = 0;
    const WindowStatsResult recovered = windowStats(fixture.track, phase, injection, fixture.frames);
    EXPECT_NEAR(*recovered.restoredS, 3.0, 1e-12);
    EXPECT_NEAR(*recovered.wallRecoveryS, 2.2, 1e-9);
    EXPECT_NEAR(*recovered.recoveryS, 2.0, 1e-12);
    EXPECT_NEAR(*recovered.recoveryXyM, 0.02, 1e-12);
    EXPECT_NEAR(*recovered.recoveryZM, 0.0, 1e-12);
    EXPECT_NEAR(*recovered.recoveryYawDeg, 0.01 * 180.0 / kPi, 1e-9);
    EXPECT_EQ(*recovered.updatesAtReturn, 4);
    EXPECT_NEAR(*recovered.flowAgeS, 0.0, 1e-12);
    EXPECT_NEAR(*recovered.coupledAgeS, 0.0, 1e-12);
    EXPECT_NEAR(*recovered.bridgeP95M, 0.029, 1e-9);
    EXPECT_NEAR(*recovered.bridgeMaxM, 0.03, 1e-9);
    EXPECT_NEAR(*recovered.flowPct, 50.0, 1e-12);
    EXPECT_NEAR(*recovered.rangePct, 100.0, 1e-12);
    EXPECT_NEAR(*recovered.flowTimePct, 50.0, 1e-12);
    EXPECT_NEAR(*recovered.rangeTimePct, 100.0, 1e-12);
    EXPECT_TRUE(recovered.relocked.value_or(false));
    EXPECT_TRUE(recovered.vioOk.value_or(false));

    // 无 vio_map 恢复事件：不能用 back_entry 冒充重锁。
    PhaseTimes missingRestore;
    missingRestore.vioOffS = 1.0;
    missingRestore.wpReturnS = 5.0;
    missingRestore.backEntryS = 5.0;
    missingRestore.alignS = 9.0;
    const WindowStatsResult missing = windowStats(fixture.track, missingRestore, injection, {});
    EXPECT_FALSE(missing.restoredS.has_value());
    EXPECT_FALSE(missing.recoveryS.has_value());
    EXPECT_FALSE(missing.wallRecoveryS.has_value());
    EXPECT_FALSE(missing.relocked.value_or(true));
    EXPECT_FALSE(missing.vioOk.value_or(true));

    // 末点为 wp_dock 时按实际返航窗口（out/vio_map 到 wp_reached）统计。
    for (const std::pair<std::optional<double>, double>& item :
         {std::pair<std::optional<double>, double>{std::nullopt, 4.0},
          std::pair<std::optional<double>, double>{2.0, 4.0},
          std::pair<std::optional<double>, double>{6.0, 2.0}}) {
        PhaseTimes dock;
        dock.hasWpDock = true;
        dock.outS = 4.0;
        dock.wpDockS = 8.0;
        dock.wpReachedS = 8.0;
        dock.wpReturnS = 8.0;
        dock.alignS = 8.1;
        dock.vioMapS = item.first;
        const WindowStatsResult answer = windowStats(fixture.track, dock, injection, fixture.frames);
        ASSERT_TRUE(answer.returnS.has_value());
        EXPECT_NEAR(*answer.returnS, item.second, 1e-12) << item.second;
    }

    EXPECT_THROW((void)windowStats({}, phase, injection, {}), std::invalid_argument);
    std::vector<WindowTrackSample> regressed = fixture.track;
    std::swap(regressed[1], regressed[2]);
    EXPECT_THROW((void)windowStats(regressed, phase, injection, {}), std::invalid_argument);
}

TEST(EvaluationScoringTest, CourseClearanceAndTurnRateMatchOldGolden) {
    const std::vector<WaypointSpec> points = {makePoint(kHomeX + 6.0, kHomeY)};
    const std::vector<EvaluationEvent> events = {
        makeEvent(1.0, "tof_bypass"), makeEvent(2.0, "ego_replan", "3"), makeEvent(3.0, "ego_brake", "stale"),
        makeEvent(5.0, "tof_brake"), makeEvent(6.0, "brake")};
    std::vector<CourseTrackSample> track;
    for (int index = 0; index < 7; ++index) {
        CourseTrackSample row;
        row.timeS = static_cast<double>(index);
        row.truthX = kHomeX + index;
        row.truthY = kHomeY + 1.0;
        row.truthZ = kHomeZ + 0.58;
        row.truthVxMps = 1.0;
        row.truthYawRad = 0.0;
        track.push_back(row);
    }
    // 旧 sim_boxes：首段中点 (home+p)/2，尺寸 0.38 x 0.38 x 0.90。
    ObstacleBox obstacle;
    obstacle.centerX = kHomeX + 3.0;
    obstacle.centerY = kHomeY;
    obstacle.centerZ = kHomeZ + 0.58;
    obstacle.sizeX = 0.38;
    obstacle.sizeY = 0.38;
    obstacle.sizeZ = 0.90;
    const CourseClearanceResult clear = courseAndClearance(track, events, obstacle);
    EXPECT_NEAR(*clear.courseP95Deg, 0.0, 1e-12);
    EXPECT_NEAR(*clear.courseMaxDeg, 0.0, 1e-12);
    EXPECT_EQ(*clear.courseBackwardN, 0u);
    EXPECT_EQ(*clear.courseSamples, 7u);
    EXPECT_EQ(clear.turnSamples, 0u);
    EXPECT_FALSE(clear.turnP95Deg.has_value());
    EXPECT_EQ(clear.bypasses, 1u);
    EXPECT_EQ(clear.brakes, 2u);
    EXPECT_NEAR(*clear.obstacleMarginM, 0.2, 1e-9);
    EXPECT_TRUE(clear.obstacleOk.value_or(false));

    std::vector<CourseTrackSample> hit = track;
    hit[3].truthY = kHomeY;
    const CourseClearanceResult blocked = courseAndClearance(hit, events, obstacle);
    EXPECT_NEAR(*blocked.obstacleMarginM, -0.8171067811865474, 1e-9);
    EXPECT_FALSE(blocked.obstacleOk.value_or(true));
    std::vector<EvaluationEvent> blockedEvents = events;
    blockedEvents.push_back(makeEvent(7.0, "tof_blocked"));
    const CourseClearanceResult blockedByEvent = courseAndClearance(track, blockedEvents, obstacle);
    EXPECT_FALSE(blockedByEvent.obstacleOk.value_or(true));

    // 实际转向样本：真值速度以 1.5 rad/s 旋转、机头保持 0°，20 Hz 采样；3 s 转向窗口取 ±0.10 s 插值。
    std::vector<CourseTrackSample> rotating;
    for (int index = 0; index <= 20; ++index) {
        const double timeS = 0.05 * index;
        const double angle = 1.5 * timeS;
        CourseTrackSample row;
        row.timeS = timeS;
        row.truthVxMps = std::cos(angle);
        row.truthVyMps = std::sin(angle);
        rotating.push_back(row);
    }
    const CourseClearanceResult turn = courseAndClearance(rotating, {}, std::nullopt);
    EXPECT_NEAR(*turn.courseP95Deg, 81.64648580614231, 1e-9);
    EXPECT_NEAR(*turn.courseMaxDeg, 85.94366926962348, 1e-9);
    EXPECT_EQ(*turn.courseBackwardN, 0u);
    EXPECT_EQ(*turn.courseSamples, 21u);
    EXPECT_EQ(turn.turnSamples, 17u);
    EXPECT_NEAR(*turn.turnP95Deg, 73.9115555718762, 1e-9);
    EXPECT_NEAR(*turn.turnMaxDeg, 77.34930234266115, 1e-9);
    EXPECT_EQ(turn.bypasses, 0u);
    EXPECT_EQ(turn.brakes, 0u);
}

// ===== MissionVerdict / 旧 verdict.classify =====

MissionVerdictEvidence landedEvidence() {
    MissionVerdictEvidence evidence;
    evidence.touchS = 11.0;
    evidence.autoDisarm = true;
    evidence.px4Ok = true;
    evidence.tagOk = true;
    evidence.cadOk = true;
    evidence.landOk = true;
    evidence.okN = 3;
    evidence.returnTimePct = 87.0;
    evidence.pass30 = true;
    evidence.wallPass30 = true;
    return evidence;
}

WaypointVisit summaryVisit(double xyM, double zM, std::optional<double> maxYaw = std::nullopt) {
    WaypointVisit visit;
    visit.index = 1;
    visit.xyM = xyM;
    visit.zM = zM;
    visit.maxYawDeg = maxYaw;
    visit.ok = true;
    return visit;
}

TEST(EvaluationScoringTest, ClassifyMatchesOldPartialAndReturnVerdicts) {
    MissionPlanSummary plan;
    plan.faultSegment = 2;
    plan.gapS = 2.2;
    plan.points = {makePoint(-1.4, 4.0), makePoint(1.6, 4.0)};
    MissionVerdictEvidence evidence = landedEvidence();
    PhaseTimes phase;
    phase.rtlRequestedS = 5.0;
    phase.rtlStartS = 5.2;
    phase.wpReturnS = 6.0;
    MissionVerdictResult result = classifyMission(plan, evidence, phase, false, {summaryVisit(0.05, 0.01, 5.0)});
    EXPECT_EQ(result.rtlRequested, 1);
    EXPECT_NEAR(*result.rtlRequestedS, 5.0, 1e-12);
    EXPECT_TRUE(result.rtlStarted);
    EXPECT_NEAR(*result.rtlStartS, 5.2, 1e-12);
    EXPECT_TRUE(result.rtlSuccess.value_or(false));
    EXPECT_EQ(result.wpCount, 2u);
    EXPECT_EQ(result.wpReached, 1u);
    EXPECT_FALSE(result.wpOk);
    EXPECT_NEAR(*result.wpMaxXyM, 0.05, 1e-12);
    EXPECT_NEAR(*result.wpMaxZM, 0.01, 1e-12);
    EXPECT_NEAR(*result.wpMaxYawDeg, 5.0, 1e-12);
    EXPECT_NEAR(result.speedCmdMps, 1.2, 1e-12);
    EXPECT_NEAR(result.gapS, 2.2, 1e-12);
    EXPECT_EQ(result.route, "waypoints");
    EXPECT_FALSE(result.triggerM.has_value());
    EXPECT_FALSE(result.restoredS.has_value());
    EXPECT_EQ(result.mode.value_or(""), "none");
    EXPECT_TRUE(result.vioOk.value_or(false));
    EXPECT_FALSE(result.relocked.has_value());
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.success30.value_or(true));
    EXPECT_FALSE(result.wallSuccess30.value_or(true));
    EXPECT_FALSE(result.strict30.has_value());

    // 迟到返航请求不抹去已完成任务；无故障时 gap 归零、vio_ok 由 ok_n 合成。
    plan.faultSegment = 0;
    evidence = landedEvidence();
    phase = PhaseTimes{};
    phase.wpReturnS = 6.0;
    phase.rtlRequestedS = 7.0;
    result = classifyMission(plan, evidence, phase, true, {summaryVisit(0.03, 0.01), summaryVisit(0.03, 0.01)});
    EXPECT_TRUE(result.wpOk);
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30.value_or(false));
    EXPECT_TRUE(result.wallSuccess30.value_or(false));
    EXPECT_EQ(result.rtlRequested, 1);
    EXPECT_FALSE(result.rtlStarted);
    EXPECT_FALSE(result.rtlSuccess.has_value());
    EXPECT_NEAR(result.gapS, 0.0, 1e-12);
    EXPECT_FALSE(result.wpMaxYawDeg.has_value());

    // 提前回库即使遥测干净也不算完成航点，但保留 rtl 成功证据。
    phase = PhaseTimes{};
    phase.rtlRequestedS = 5.0;
    phase.rtlStartS = 5.2;
    phase.wpReturnS = 6.0;
    result = classifyMission(plan, evidence, phase, true, {});
    EXPECT_FALSE(result.wpOk);
    EXPECT_TRUE(result.rtlSuccess.value_or(false));
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.wpMaxXyM.has_value());

    // 落地/上锁任一失败即不能算返航成功。
    evidence = landedEvidence();
    evidence.landOk = false;
    plan.faultSegment = 2;
    result = classifyMission(plan, evidence, phase, false, {});
    EXPECT_FALSE(result.rtlSuccess.value_or(true));
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.gapS, 2.2);

    // 空计划在旧实现 max() 抛错；C++ 明确拒绝。
    MissionPlanSummary empty;
    EXPECT_THROW(classifyMission(empty, evidence, phase, false, {}), std::invalid_argument);
}

MissionVerdictEvidence movingEvidence() {
    MissionVerdictEvidence evidence = landedEvidence();
    evidence.okN = 0;
    evidence.relocked = true;
    evidence.vioOk = true;
    evidence.returnTimePct = 99.0;
    evidence.autoDisarm = true;
    evidence.armToDisarmS = 29.0;
    evidence.wallArmToDisarmS = 30.0;
    evidence.movingOk = true;
    evidence.egoPlans = 2;
    evidence.egoFirstPlans = 2;
    evidence.vioCut = true;
    evidence.egoContinuous = true;
    evidence.egoInflight = true;
    return evidence;
}

MissionPlanSummary movingPlan() {
    MissionPlanSummary plan;
    plan.moving = true;
    plan.faultSegment = 2;
    plan.gapS = 2.2;
    plan.points = {makePoint(-1.4, 4.0, 0.58, 1.5), makePoint(1.6, 4.0, 0.58, 2.0)};
    return plan;
}

PhaseTimes movingPhase() {
    PhaseTimes phase;
    phase.hasVioOff = true;
    phase.outS = 1.0;
    phase.vioOffS = 6.0;
    phase.vioMapS = 8.8;
    phase.wpReturnS = 9.1;
    return phase;
}

TEST(EvaluationScoringTest, ClassifyMovingObstacleAndCrossingBranches) {
    MissionPlanSummary plan = movingPlan();
    MissionVerdictEvidence evidence = movingEvidence();
    PhaseTimes phase = movingPhase();
    MissionVerdictResult result = classifyMission(plan, evidence, phase, true, {});
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30.value_or(false));
    EXPECT_TRUE(result.wallSuccess30.value_or(false));
    EXPECT_TRUE(result.strict30.value_or(false));
    EXPECT_TRUE(result.wpOk);
    EXPECT_NEAR(result.gapS, 2.2, 1e-12);
    EXPECT_NEAR(result.speedCmdMps, 2.0, 1e-12);
    EXPECT_TRUE(result.vioOk.value_or(false));
    EXPECT_TRUE(result.relocked.value_or(false));
    EXPECT_FALSE(result.mode.has_value());
    EXPECT_FALSE(result.restoredS.has_value());

    // 连续绕行失败（制动/stall）仍可 success，但 strict_30 必须为 0。
    evidence = movingEvidence();
    evidence.egoContinuous = false;
    result = classifyMission(plan, evidence, phase, true, {});
    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.strict30.value_or(true));

    // 超 30 s：success 仍真，success_30/wall_success_30/strict_30 分别失败。
    evidence = movingEvidence();
    evidence.wallArmToDisarmS = 30.001;
    result = classifyMission(plan, evidence, phase, true, {});
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30.value_or(false));
    EXPECT_FALSE(result.wallSuccess30.value_or(true));
    EXPECT_FALSE(result.strict30.value_or(true));
    evidence = movingEvidence();
    evidence.armToDisarmS = 30.001;
    result = classifyMission(plan, evidence, phase, true, {});
    EXPECT_FALSE(result.success30.value_or(true));
    EXPECT_TRUE(result.wallSuccess30.value_or(false));
    EXPECT_FALSE(result.strict30.value_or(true));

    // 三箱同步穿越：strict 还要 crossing_sync / ego_first_inflight / 预设 v2 的 pass_count。
    MissionPlanSummary crossing = movingPlan();
    crossing.hasCrossing = true;
    MissionVerdictEvidence crossEvidence = movingEvidence();
    crossEvidence.egoFirstPlans = 1;
    crossEvidence.crossingSync = true;
    crossEvidence.egoFirstInflight = true;
    crossEvidence.crossingPreset = true;
    crossEvidence.crossingVersion = 2;
    crossEvidence.crossingPassCount = 1;
    PhaseTimes crossPhase = movingPhase();
    crossPhase.vioMapS = 8.0;
    crossPhase.wpReturnS = 9.0;
    result = classifyMission(crossing, crossEvidence, crossPhase, true, {});
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.strict30.value_or(false));
    crossEvidence.crossingPassCount = 0;
    EXPECT_FALSE(classifyMission(crossing, crossEvidence, crossPhase, true, {}).strict30.value_or(true));
    crossEvidence.crossingSync = false;
    EXPECT_FALSE(classifyMission(crossing, crossEvidence, crossPhase, true, {}).strict30.value_or(true));
    crossEvidence = movingEvidence();
    crossEvidence.egoFirstPlans = 1;
    crossEvidence.crossingManual = true;
    crossEvidence.crossingSync = true;
    crossEvidence.egoFirstInflight = true;
    result = classifyMission(crossing, crossEvidence, crossPhase, true, {});
    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.strict30.has_value());
}

// ===== ObservationReview / 旧 verdict.assess_observation =====

ObservationWaypoint obsWaypoint(double x, double y, double h, double speed, double hold,
                                std::optional<double> yaw = std::nullopt) {
    ObservationWaypoint point;
    point.xM = x;
    point.yM = y;
    point.heightAboveHomeM = h;
    point.speedMps = speed;
    point.holdS = hold;
    point.yawDeg = yaw;
    return point;
}

ObservationPlanView makeObservationPlan(const std::string& kind, const std::string& team = "blue") {
    const bool red = team == "red";
    ObservationPlanView plan;
    plan.team = team;
    plan.observeKind = kind;
    plan.observeSide = red ? "blue" : "red";
    if (kind == "base") {
        plan.name = red ? "蓝方基地 · 非接触观测" : "红方基地 · 非接触观测";
        plan.points = {obsWaypoint(red ? 0.70 : -0.70, red ? -2.65 : 2.65, 0.32, 1.6, 0.0),
                       obsWaypoint(red ? 10.56 : -10.56, red ? 0.15 : -0.15, -0.45, 2.3, 5.1,
                                   red ? -10.0 : 170.0)};
    } else {
        plan.name = red ? "蓝方前哨站 · 非接触观测" : "红方前哨站 · 非接触观测";
        plan.points = {obsWaypoint(red ? 0.70 : -0.70, red ? -2.65 : 2.65, 0.32, 1.6, 0.0),
                       obsWaypoint(red ? 2.46 : -2.46, red ? 3.10 : -3.10, -0.26, 1.6, 5.1,
                                   red ? 53.0 : -127.0)};
    }
    plan.faultSegment = 0;
    plan.gapS = 2.2;
    return plan;
}

ObservationRowInput defaultObservationRow() {
    ObservationRowInput row;
    row.success = true;
    row.cadOk = true;
    row.px4Ok = true;
    row.tagOk = true;
    row.landOk = true;
    row.autoDisarm = true;
    row.clockOk = true;
    row.armToDisarmS = 22.0;
    row.wallArmToDisarmS = 24.0;
    return row;
}

WaypointVisit observationVisit(bool ok = true) {
    WaypointVisit visit;
    visit.index = 2;
    visit.timeS = 10.0;
    visit.ok = ok;
    visit.windowS = 5.1;
    visit.holdWallS = 5.1;
    return visit;
}

std::vector<ObservationExposureSample> fiveExposures(const std::vector<std::string>& labels) {
    std::vector<ObservationExposureSample> samples;
    for (int index = 0; index < 5; ++index) {
        ObservationExposureSample sample;
        sample.frame = 5 * (index + 1);
        sample.stampS = 9.0 + 0.2 * index;
        if (index < static_cast<int>(labels.size())) {
            sample.classification = ObservationClassification{labels[index], 0.9, std::nullopt};
        }
        samples.push_back(sample);
    }
    return samples;
}

TEST(EvaluationScoringTest, ObservationVotesFramesAndReturnGates) {
    ObservationPlanView plan = makeObservationPlan("outpost");
    ASSERT_TRUE(isNormalizedObservationPlan(plan));
    ObservationRowInput row = defaultObservationRow();
    std::vector<ObservationExposureSample> samples = fiveExposures({"outpost", "outpost", "outpost", "base", "base"});
    ObservationReviewResult result =
        evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()}, samples, false);
    EXPECT_TRUE(result.observationOk);
    EXPECT_EQ(result.observationNote, "confirmed");
    EXPECT_EQ(result.observationSide.value_or(""), "red");
    EXPECT_EQ(result.observationScene, "outpost");
    EXPECT_EQ(result.observationTotal, 5);
    EXPECT_EQ(result.observationFrames, 3);
    ASSERT_TRUE(result.observationFrame.has_value());
    EXPECT_EQ(*result.observationFrame, 5);
    ASSERT_TRUE(result.observationStamp.has_value());
    EXPECT_NEAR(*result.observationStamp, 9.0, 1e-12);
    EXPECT_TRUE(result.observationReturnOk);
    EXPECT_TRUE(result.flightSuccess);
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30);
    EXPECT_TRUE(result.wallSuccess30);
    EXPECT_TRUE(result.observationWall30);
    EXPECT_FALSE(result.observationMode.has_value());
    EXPECT_FALSE(result.observationReady.has_value());
    ASSERT_EQ(result.photos.size(), 5u);
    EXPECT_EQ(result.photos[0].scene, "outpost");
    EXPECT_EQ(result.photos[3].scene, "base");

    // 2/5 命中不过票，但返航仍独立成立；最佳帧为命中帧首帧。
    samples = fiveExposures({"outpost", "outpost", "base", "base", "base"});
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()}, samples, false);
    EXPECT_FALSE(result.observationOk);
    EXPECT_EQ(result.observationNote, "unconfirmed");
    EXPECT_EQ(result.observationTotal, 5);
    EXPECT_EQ(result.observationFrames, 2);
    ASSERT_TRUE(result.observationFrame.has_value());
    EXPECT_EQ(*result.observationFrame, 5);
    EXPECT_TRUE(result.observationReturnOk);
    EXPECT_TRUE(result.flightSuccess);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.success30);

    // 基地模板 + base 分类可确认。
    plan = makeObservationPlan("base");
    ASSERT_TRUE(isNormalizedObservationPlan(plan));
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()},
                                 fiveExposures({"base", "base", "base", "base", "base"}), false);
    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.observationScene, "base");

    // 每 5 帧、窗口内、帧号与曝光严格递增；重复曝光/窗口外样本被剔除。
    plan = makeObservationPlan("outpost");
    std::vector<ObservationExposureSample> distinct;
    const double frames[] = {5, 10, 15, 20, 25, 30};
    const double stamps[] = {10.0 - 5.1 - 0.01, 9.0, 9.0, 9.1, 9.2, 10.01};
    for (int index = 0; index < 6; ++index) {
        ObservationExposureSample sample;
        sample.frame = static_cast<int>(frames[index]);
        sample.stampS = stamps[index];
        sample.classification = ObservationClassification{"outpost", 0.9, std::nullopt};
        distinct.push_back(sample);
    }
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()}, distinct, false);
    EXPECT_EQ(result.observationTotal, 3);
    EXPECT_EQ(result.observationFrames, 3);
    EXPECT_EQ(result.observationNote, "unconfirmed");
    ASSERT_TRUE(result.observationFrame.has_value());
    EXPECT_EQ(*result.observationFrame, 10);
    ASSERT_TRUE(result.observationStamp.has_value());
    EXPECT_NEAR(*result.observationStamp, 9.0, 1e-12);
    EXPECT_FALSE(result.observationOk);

    // 未验证停留 / 非法模板 / 返航顺序均由独立门拒绝。
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit(false)},
                                 fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
    EXPECT_EQ(result.observationNote, "incomplete_stop");
    EXPECT_EQ(result.observationTotal, 0);
    EXPECT_TRUE(result.observationReturnOk);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.observationFrame.has_value());

    ObservationPlanView modified = plan;
    modified.gapS = 3.0;
    result = evaluateObservation(modified, 10.0, 18.0, row, {observationVisit()},
                                 fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
    EXPECT_EQ(result.observationNote, "invalid_plan");
    EXPECT_EQ(result.observationScene, "outpost");
    EXPECT_FALSE(result.observationOk);
    EXPECT_TRUE(result.observationReturnOk);

    modified = plan;
    modified.observeKind = "unknown";
    result = evaluateObservation(modified, 10.0, 18.0, row, {observationVisit()}, {}, false);
    EXPECT_EQ(result.observationNote, "invalid_plan");
    EXPECT_EQ(result.observationScene, "unknown");
    EXPECT_FALSE(result.observationOk);

    modified = plan;
    modified.observeSide = "blue";
    result = evaluateObservation(modified, 10.0, 18.0, row, {observationVisit()}, {}, false);
    EXPECT_EQ(result.observationNote, "invalid_plan");
    EXPECT_EQ(result.observationSide.value_or(""), "blue");

    modified = plan;
    modified.observeSide = std::nullopt;
    result = evaluateObservation(modified, 10.0, 18.0, row, {observationVisit()}, {}, false);
    EXPECT_EQ(result.observationNote, "invalid_plan");
    EXPECT_FALSE(result.observationSide.has_value());

    for (const double returned : {9.9, 19.0}) {
        result = evaluateObservation(plan, returned, 18.0, row, {observationVisit()},
                                     fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
        EXPECT_EQ(result.observationNote, "incomplete_stop");
        EXPECT_EQ(result.observationTotal, 0);
        EXPECT_FALSE(result.observationReturnOk);
        EXPECT_FALSE(result.success);
    }

    // 未上锁失败：观测本身成立、返航门失败；墙钟超限与 clock_ok 独立。
    row = defaultObservationRow();
    row.autoDisarm = false;
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()},
                                 fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
    EXPECT_TRUE(result.observationOk);
    EXPECT_FALSE(result.observationReturnOk);
    EXPECT_TRUE(result.flightSuccess);
    EXPECT_FALSE(result.success);

    row = defaultObservationRow();
    row.wallArmToDisarmS = 30.01;
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()},
                                 fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
    EXPECT_TRUE(result.success30);
    EXPECT_FALSE(result.wallSuccess30);
    EXPECT_FALSE(result.observationWall30);
    row = defaultObservationRow();
    row.clockOk = false;
    result = evaluateObservation(plan, 10.0, 18.0, row, {observationVisit()},
                                 fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"}), false);
    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.observationWall30);

    // 缩略图/不可读证据：全部 unknown 或 camera_log，不得确认。
    samples = fiveExposures({"unknown", "unknown", "unknown", "unknown", "unknown"});
    result = evaluateObservation(plan, 10.0, 18.0, defaultObservationRow(), {observationVisit()}, samples, false);
    EXPECT_EQ(result.observationTotal, 5);
    EXPECT_EQ(result.observationFrames, 0);
    EXPECT_EQ(result.observationNote, "unconfirmed");
    ASSERT_TRUE(result.observationFrame.has_value());
    EXPECT_EQ(*result.observationFrame, 5);
    EXPECT_FALSE(result.success);
    samples = fiveExposures({"outpost", "outpost", "outpost", "outpost", "outpost"});
    result = evaluateObservation(plan, 10.0, 18.0, defaultObservationRow(), {observationVisit()}, samples, false,
                                 false);
    EXPECT_EQ(result.observationNote, "camera_log");
    EXPECT_EQ(result.observationTotal, 0);
    EXPECT_FALSE(result.observationOk);

    // 模板校验：红方镜像、editable/attack/额外键/显式 radar_board=false 均不冒充固定模板。
    ObservationPlanView redBase = makeObservationPlan("base", "red");
    ObservationPlanView redOutpost = makeObservationPlan("outpost", "red");
    EXPECT_TRUE(isNormalizedObservationPlan(redBase));
    EXPECT_TRUE(isNormalizedObservationPlan(redOutpost));
    ObservationPlanView invalid = redBase;
    invalid.hasEditable = true;
    invalid.editable = true;
    EXPECT_FALSE(isNormalizedObservationPlan(invalid));
    invalid = redBase;
    invalid.hasAttack = true;
    invalid.attack = true;
    EXPECT_FALSE(isNormalizedObservationPlan(invalid));
    invalid = redBase;
    invalid.hasUnknownFields = true;
    EXPECT_FALSE(isNormalizedObservationPlan(invalid));
    invalid = redBase;
    invalid.hasRadarBoard = true;
    invalid.radarBoard = false;
    EXPECT_FALSE(isNormalizedObservationPlan(invalid));
}

// ===== AttackReview / 旧 verdict.assess_attack =====

std::vector<AttackTrackSample> baseFastTrack() {
    std::vector<AttackTrackSample> track;
    AttackTrackSample first;
    first.timeS = 0.9;
    first.truthX = -11.25;
    first.truthZ = 1.07;
    first.truthVxMps = -3.6;
    AttackTrackSample second;
    second.timeS = 1.0;
    second.truthX = -11.46;
    second.truthZ = 1.07;
    track.push_back(first);
    track.push_back(second);
    return track;
}

TEST(EvaluationScoringTest, AttackTruthGoldenAndSessionGate) {
    AttackPlanView plan;
    plan.observeKind = "base";
    plan.attack = true;
    AttackSessionEvidence unverified;
    const std::vector<AttackTrackSample> fast = baseFastTrack();
    AttackReviewResult result =
        evaluateAttackTruth(plan, std::nullopt, 0.5, fast, std::nullopt, true, unverified, true, true);
    EXPECT_TRUE(result.attackOk);
    EXPECT_EQ(result.attackNote, "ok");
    ASSERT_TRUE(result.attackSpeedMps.has_value());
    EXPECT_NEAR(*result.attackSpeedMps, 3.6, 1e-12);
    ASSERT_TRUE(result.speedRawMps.has_value());
    EXPECT_NEAR(*result.speedRawMps, 3.6, 1e-12);
    ASSERT_TRUE(result.impactS.has_value());
    EXPECT_NEAR(*result.impactS, 1.0, 1e-12);
    ASSERT_TRUE(result.plate.has_value());
    EXPECT_EQ(*result.plate, "红方基地中央板 · 1 号板");
    ASSERT_TRUE(result.attackMinM.has_value());
    EXPECT_NEAR(*result.attackMinM, 0.0008, 1e-12);
    ASSERT_TRUE(result.minRawM.has_value());
    EXPECT_NEAR(*result.minRawM, 0.000846286003665348, 1e-12);
    ASSERT_TRUE(result.minTimeS.has_value());
    EXPECT_NEAR(*result.minTimeS, 1.0, 1e-12);
    EXPECT_EQ(result.minPlate.value_or(""), "红方基地中央板 · 1 号板");
    EXPECT_EQ(result.sessionState, "unverified");
    EXPECT_EQ(result.sessionReason, "");
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.success30);
    EXPECT_FALSE(result.wallSuccess30);

    // 慢撞击：速度取进入命中前最后一个真值样本，<3 m/s 记 too_slow。
    std::vector<AttackTrackSample> slow = fast;
    slow[0].truthVxMps = -2.9;
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, slow, std::nullopt, true, unverified, true, true);
    EXPECT_FALSE(result.attackOk);
    EXPECT_EQ(result.attackNote, "too_slow");
    EXPECT_NEAR(*result.attackSpeedMps, 2.9, 1e-12);
    EXPECT_FALSE(result.success);

    // 无命中：保留最近真值距离/时刻/板名。
    std::vector<AttackTrackSample> far(1);
    far[0].timeS = 0.9;
    far[0].truthX = -8.0;
    far[0].truthZ = 1.07;
    far[0].truthVxMps = -3.6;
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, far, std::nullopt, true, unverified, true, true);
    EXPECT_FALSE(result.attackOk);
    EXPECT_EQ(result.attackNote, "no_impact");
    EXPECT_FALSE(result.attackSpeedMps.has_value());
    ASSERT_TRUE(result.minRawM.has_value());
    EXPECT_NEAR(*result.minRawM, 3.4602400951668084, 1e-9);
    EXPECT_NEAR(*result.attackMinM, 3.4602, 1e-12);
    EXPECT_NEAR(*result.minTimeS, 0.9, 1e-12);
    EXPECT_FALSE(result.success);

    // 未开始：不读取 field，不报 invalid_plan。
    result = evaluateAttackTruth(plan, std::nullopt, std::nullopt, {}, std::nullopt, false, unverified, true, true);
    EXPECT_EQ(result.attackNote, "not_started");
    EXPECT_FALSE(result.attackOk);
    EXPECT_FALSE(result.attackMinM.has_value());
    EXPECT_FALSE(result.success);

    // 计划非法 / field 缺失：invalid_plan；会话仍读取，但 success 不成立。
    AttackPlanView noAttack = plan;
    noAttack.attack = false;
    result = evaluateAttackTruth(noAttack, std::nullopt, 0.5, fast, std::nullopt, true, unverified, true, true);
    EXPECT_EQ(result.attackNote, "invalid_plan");
    EXPECT_FALSE(result.attackOk);
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, fast, std::nullopt, false, unverified, true, true);
    EXPECT_EQ(result.attackNote, "invalid_plan");
    EXPECT_FALSE(result.attackOk);

    // COMPLETE + landed_disarmed 才能把 attack_ok 升级为整架次 success；pass30/wall_pass30 独立。
    AttackSessionEvidence complete;
    complete.state = std::string("COMPLETE");
    complete.reason = std::string("landed_disarmed");
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, fast, std::nullopt, true, complete, true, true);
    EXPECT_TRUE(result.attackOk);
    EXPECT_EQ(result.sessionState, "COMPLETE");
    EXPECT_EQ(result.sessionReason, "landed_disarmed");
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30);
    EXPECT_TRUE(result.wallSuccess30);
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, fast, std::nullopt, true, complete, true, false);
    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.wallSuccess30);
    AttackSessionEvidence faulted;
    faulted.state = std::string("FAULT_LATCHED");
    faulted.reason = std::string("x");
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, fast, std::nullopt, true, faulted, true, true);
    EXPECT_TRUE(result.attackOk);
    EXPECT_EQ(result.sessionState, "FAULT_LATCHED");
    EXPECT_FALSE(result.success);

    // 前哨站旋转板心：命中按每帧真值时刻的板心计算（旧金样在 t=0.9 首次命中，前序样本为空故 speed=0）。
    plan.observeKind = "outpost";
    const double centerX = -3.359580287182473;
    const double centerY = -3.9573106936736147;
    const double centerZ = 1.356300568561197;
    std::vector<AttackTrackSample> outpostTrack;
    AttackTrackSample outFirst;
    outFirst.timeS = 0.9;
    outFirst.truthX = centerX + 0.1;
    outFirst.truthY = centerY;
    outFirst.truthZ = centerZ;
    outFirst.truthVxMps = -3.6;
    AttackTrackSample outSecond;
    outSecond.timeS = 1.0;
    outSecond.truthX = centerX;
    outSecond.truthY = centerY;
    outSecond.truthZ = centerZ;
    outpostTrack.push_back(outFirst);
    outpostTrack.push_back(outSecond);
    AttackMotion motion;
    motion.outpost = 1.0;
    motion.stopBlueS = 180.0;
    motion.stopRedS = 180.0;
    result = evaluateAttackTruth(plan, std::nullopt, 0.5, outpostTrack, motion, true, unverified, true, true);
    EXPECT_EQ(result.attackNote, "too_slow");
    EXPECT_FALSE(result.attackOk);
    ASSERT_TRUE(result.attackSpeedMps.has_value());
    EXPECT_NEAR(*result.attackSpeedMps, 0.0, 1e-12);
    ASSERT_TRUE(result.impactS.has_value());
    EXPECT_NEAR(*result.impactS, 0.9, 1e-12);
    EXPECT_EQ(result.plate.value_or(""), "红方前哨 · 1 号板");
    EXPECT_NEAR(*result.attackMinM, 0.1036, 1e-12);
}

// ===== SurveyGate / 旧 verdict.survey_gate =====

SurveyGateInput surveyInput() {
    SurveyGateInput input;
    input.rangeOk = true;
    input.box50Ok = true;
    input.box50Frames = 0;
    input.success = true;
    input.success30 = true;
    input.wallSuccess30 = true;
    input.observationWall30 = true;
    input.gapS = 0.5;
    WaypointVisit visit;
    visit.index = 2;
    visit.timeS = 10.0;
    visit.ok = true;
    visit.windowS = 5.0;
    visit.holdWallS = 5.0;
    input.visits.push_back(visit);
    SurveyGapEvidence gap;
    gap.beginS = 5.0;
    gap.resetS = 5.6;
    gap.firstS = 5.9;
    gap.readyS = 6.25;
    gap.relockedS = 6.5;
    gap.delayS = 0.5;
    gap.oldEpoch = 0.0;
    gap.resetEpoch = 1.0;
    gap.resetExposedS = 5.55;
    gap.newEpoch = 1.0;
    gap.streak = 3.0;
    gap.lastCoupledS = 6.2;
    gap.anchorS = 6.45;
    input.gap = gap;
    return input;
}

PhaseTimes surveyPhase() {
    PhaseTimes phase;
    phase.wpReturnS = 5.0;
    phase.alignS = 7.0;
    return phase;
}

TEST(EvaluationScoringTest, SurveyGateMatchesOldHoldGapMatrix) {
    SurveyGateInput input = surveyInput();
    SurveyGateResult result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_TRUE(result.hold5Ok);
    EXPECT_TRUE(result.surveyGapOk);
    EXPECT_TRUE(result.passed);
    EXPECT_TRUE(result.success);
    EXPECT_TRUE(result.success30);
    EXPECT_TRUE(result.wallSuccess30);
    EXPECT_TRUE(result.observationWall30);
    EXPECT_NEAR(result.holdWallS, 5.0, 1e-12);
    EXPECT_NEAR(*result.surveyGapS, 0.5, 1e-12);
    EXPECT_NEAR(*result.surveyReadyS, 1.25, 1e-12);
    EXPECT_NEAR(*result.surveyRecoveryS, 1.5, 1e-12);
    EXPECT_EQ(result.rangeOk, true);
    EXPECT_EQ(result.box50Ok, true);
    EXPECT_EQ(result.box50Frames, 0);

    // 仿真停留 4.999 s：即使 survey_gap 正确也失败。
    input = surveyInput();
    input.visits[0].windowS = 4.999;
    input.visits[0].holdWallS = 4.999;
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_FALSE(result.hold5Ok);
    EXPECT_FALSE(result.passed);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.wallSuccess30);

    // 重锁过晚：gap 失败，但 ready/recovery 数值仍保留（旧实现写回语义）。
    input = surveyInput();
    input.gap.relockedS = 7.0;
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_FALSE(result.surveyGapOk);
    EXPECT_NEAR(*result.surveyRecoveryS, 2.0, 1e-12);
    EXPECT_FALSE(result.passed);

    // 返航时间晚于 begin：gap 失败（begin 4.9, ready 6.25, recovery 6.5）。
    input = surveyInput();
    input.gap.beginS = 4.9;
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_FALSE(result.surveyGapOk);
    EXPECT_NEAR(*result.surveyReadyS, 1.35, 1e-9);
    EXPECT_NEAR(*result.surveyRecoveryS, 1.6, 1e-9);
    EXPECT_FALSE(result.success);

    input = surveyInput();
    input.box50Ok = false;
    EXPECT_FALSE(evaluateSurveyGate(input, surveyPhase()).passed);
    input = surveyInput();
    input.rangeOk = false;
    EXPECT_FALSE(evaluateSurveyGate(input, surveyPhase()).passed);

    // 无 gap 且无 survey_gap_* 事件放行；缺失 case.json 不放行；缺事件不放行。
    input = surveyInput();
    input.gapS = 0.0;
    input.gap = SurveyGapEvidence{};
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_TRUE(result.surveyGapOk);
    EXPECT_TRUE(result.passed);
    EXPECT_FALSE(result.surveyReadyS.has_value());
    EXPECT_FALSE(result.surveyRecoveryS.has_value());
    input = surveyInput();
    input.gapS = std::nullopt;
    input.gap = SurveyGapEvidence{};
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_FALSE(result.surveyGapOk);
    EXPECT_FALSE(result.surveyGapS.has_value());
    EXPECT_FALSE(result.passed);
    input = surveyInput();
    input.gap.resetS = std::nullopt;
    result = evaluateSurveyGate(input, surveyPhase());
    EXPECT_FALSE(result.surveyGapOk);
    EXPECT_FALSE(result.surveyReadyS.has_value());
    EXPECT_FALSE(result.surveyRecoveryS.has_value());
    EXPECT_FALSE(result.passed);
}

// ===== TrackScore / 旧 rmuc2027_track_score =====

TrackScoreRow scoreRow(double timeS, bool valid, int anchor, double xyError, double zError, double yawError,
                       bool good) {
    TrackScoreRow row;
    row.timeS = timeS;
    row.valid = valid;
    row.anchor = anchor;
    row.xyErrorM = xyError;
    row.zErrorM = zError;
    row.yawErrorDeg = yawError;
    row.good = good;
    return row;
}

TEST(EvaluationScoringTest, TrackScoreMatchesOldStatAndCompareGolden) {
    std::vector<TrackScoreRow> rows(20);
    TrackStat stat = computeTrackStats(rows);
    EXPECT_EQ(stat.n, 20u);
    EXPECT_EQ(stat.valid, 0u);
    EXPECT_EQ(stat.good, 0);
    EXPECT_EQ(stat.bad, 0);
    EXPECT_EQ(stat.fixes, 0);
    EXPECT_NEAR(stat.coverage, 0.0, 1e-12);
    EXPECT_NEAR(stat.passRate, 0.0, 1e-12);
    EXPECT_FALSE(stat.xy50.has_value());
    EXPECT_FALSE(stat.xy95.has_value());
    EXPECT_FALSE(stat.rmse.has_value());
    EXPECT_FALSE(stat.first.has_value());
    EXPECT_NEAR(stat.gap, 20.0 / 15.0, 1e-12);
    EXPECT_FALSE(stat.finalXy.has_value());

    for (std::size_t index = 5; index < 20; ++index) {
        rows[index].valid = true;
        rows[index].good = index >= 6;
        rows[index].xyErrorM = 0.0;
        rows[index].zErrorM = 0.0;
        rows[index].yawErrorDeg = 0.0;
    }
    stat = computeTrackStats(rows);
    EXPECT_EQ(stat.valid, 15u);
    EXPECT_EQ(stat.good, 14);
    EXPECT_EQ(stat.bad, 1);
    EXPECT_NEAR(stat.coverage, 0.75, 1e-12);
    EXPECT_NEAR(stat.passRate, 0.70, 1e-12);
    EXPECT_NEAR(*stat.xy50, 0.0, 1e-12);
    EXPECT_NEAR(*stat.xy95, 0.0, 1e-12);
    EXPECT_NEAR(*stat.rmse, 0.0, 1e-12);
    EXPECT_NEAR(*stat.first, 0.0, 1e-12);
    EXPECT_NEAR(stat.gap, 5.0 / 15.0, 1e-12);
    EXPECT_NEAR(*stat.finalXy, 0.0, 1e-12);

    const std::vector<TrackScoreRow> custom = {
        scoreRow(0.0, true, 1, 0.1, 0.02, 1.0, true),   scoreRow(0.5, true, 0, 0.2, 0.01, 2.0, true),
        scoreRow(1.0, true, 1, 0.6, 0.03, 3.0, false),  scoreRow(1.5, false, 1, 0.4, 0.02, 4.0, false),
        scoreRow(2.0, true, 0, 0.05, 0.08, 5.0, true),  scoreRow(2.5, true, 1, 0.3, 0.04, 6.0, false)};
    stat = computeTrackStats(custom);
    EXPECT_EQ(stat.n, 6u);
    EXPECT_EQ(stat.valid, 5u);
    EXPECT_EQ(stat.good, 3);
    EXPECT_EQ(stat.bad, 2);
    EXPECT_EQ(stat.fixes, 4);
    EXPECT_NEAR(stat.coverage, 5.0 / 6.0, 1e-12);
    EXPECT_NEAR(stat.passRate, 0.5, 1e-12);
    EXPECT_NEAR(*stat.xy50, 0.2, 1e-12);
    EXPECT_NEAR(*stat.xy95, 0.54, 1e-12);
    EXPECT_NEAR(*stat.xyMax, 0.6, 1e-12);
    EXPECT_NEAR(*stat.z95, 0.072, 1e-12);
    EXPECT_NEAR(*stat.yaw95, 5.8, 1e-12);
    EXPECT_NEAR(*stat.yawMax, 6.0, 1e-12);
    EXPECT_NEAR(*stat.rmse, 0.31701734968294715, 1e-12);
    EXPECT_NEAR(*stat.first, 0.0, 1e-12);
    EXPECT_NEAR(stat.gap, 1.0 / 15.0, 1e-12);
    EXPECT_NEAR(*stat.finalXy, 0.3, 1e-12);
    EXPECT_THROW((void)computeTrackStats({}), std::invalid_argument);

    const std::vector<TrackTruthSample> truth = {{0.0, 0.0, 0.0, 1.0, 0.0},
                                                 {0.5, 0.0, 0.0, 1.0, 0.0},
                                                 {1.0, 0.0, 0.0, 1.0, 0.0}};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::vector<TrackEstimateSample> estimate = {
        {0.0, 0.0, 0.0, 1.0, 0.0, true, 1},
        {0.5, 0.4, 0.0, 1.1, 2.0, true, 0},
        {1.0, nan, nan, nan, nan, false, 1}};
    const std::vector<TrackScoreRow> compared = compareTrack(truth, estimate);
    ASSERT_EQ(compared.size(), 3u);
    EXPECT_TRUE(compared[0].good);
    EXPECT_NEAR(compared[0].xyErrorM, 0.0, 1e-12);
    EXPECT_TRUE(compared[1].good);
    EXPECT_NEAR(compared[1].xyErrorM, 0.4, 1e-12);
    EXPECT_NEAR(compared[1].zErrorM, 0.10000000000000009, 1e-12);
    EXPECT_NEAR(compared[1].yawErrorDeg, 2.0, 1e-12);
    EXPECT_FALSE(compared[2].valid);
    EXPECT_TRUE(std::isnan(compared[2].xyErrorM));
    EXPECT_TRUE(std::isnan(compared[2].yawErrorDeg));
    EXPECT_FALSE(compared[2].good);
    stat = computeTrackStats(compared);
    EXPECT_EQ(stat.valid, 2u);
    EXPECT_EQ(stat.good, 2);
    EXPECT_EQ(stat.bad, 0);
    EXPECT_EQ(stat.fixes, 2);
    EXPECT_NEAR(stat.coverage, 2.0 / 3.0, 1e-12);
    EXPECT_NEAR(stat.passRate, 2.0 / 3.0, 1e-12);
    EXPECT_NEAR(*stat.xy50, 0.2, 1e-12);
    EXPECT_NEAR(*stat.xy95, 0.38, 1e-12);
    EXPECT_NEAR(*stat.xyMax, 0.4, 1e-12);
    EXPECT_NEAR(*stat.z95, 0.09500000000000008, 1e-12);
    EXPECT_NEAR(*stat.yaw95, 1.9, 1e-12);
    EXPECT_NEAR(*stat.yawMax, 2.0, 1e-12);
    EXPECT_NEAR(*stat.rmse, 0.28284271247461906, 1e-12);
    EXPECT_NEAR(*stat.first, 0.0, 1e-12);
    EXPECT_NEAR(stat.gap, 1.0 / 15.0, 1e-12);
    EXPECT_FALSE(stat.finalXy.has_value());

    std::vector<TrackEstimateSample> shortEstimate = estimate;
    shortEstimate.pop_back();
    EXPECT_THROW(compareTrack(truth, shortEstimate), std::runtime_error);
    std::vector<TrackEstimateSample> wrongTime = estimate;
    wrongTime[1].timeS = 0.5001;
    EXPECT_THROW(compareTrack(truth, wrongTime), std::invalid_argument);
    std::vector<TrackEstimateSample> wrongValid = estimate;
    wrongValid[2].valid = true;
    EXPECT_THROW(compareTrack(truth, wrongValid), std::invalid_argument);
}

// ===== ReturnGate / 旧 rmuc2027_return 纯状态机与评分辅助 =====

HomePose oldHome() { return HomePose{kHomeX, kHomeY, kHomeZ, kHomeYaw}; }

ReturnFix homeFix(double timeS, double dx = 0.0, double yawDeg = 135.0, const std::string& epoch = "0",
                  bool valid = true, bool anchor = false) {
    ReturnFix fix;
    fix.timeS = timeS;
    fix.xM = kHomeX + dx;
    fix.yM = kHomeY;
    fix.zM = kHomeZ;
    fix.yawDeg = yawDeg;
    fix.epoch = epoch;
    fix.valid = valid;
    fix.anchor = anchor;
    return fix;
}

ReturnGate initializedGate() {
    ReturnGate gate(oldHome());
    EXPECT_EQ(gate.update(homeFix(0.0), 0.0), "confirming");
    EXPECT_EQ(gate.update(homeFix(0.07), 0.07), "confirming");
    EXPECT_EQ(gate.update(homeFix(0.14), 0.14), "ready");
    return gate;
}

TEST(EvaluationScoringTest, ReturnGateMatchesOldEpochAndJumpGoldens) {
    ReturnGate gate(oldHome());
    for (const double timeS : {0.0, 0.07, 0.14}) {
        const std::string expected = timeS == 0.14 ? "ready" : "confirming";
        EXPECT_EQ(gate.update(homeFix(timeS), timeS), expected);
    }
    EXPECT_EQ(gate.update(homeFix(0.21, 0.0, 135.0, "1"), 0.21), "no_anchor");
    EXPECT_EQ(gate.update(homeFix(0.28, 0.0, 135.0, "1", true, true), 0.28), "confirming");
    EXPECT_EQ(gate.update(homeFix(0.35, 0.0, 135.0, "1"), 0.35), "confirming");
    EXPECT_FALSE(gate.route(0.35).has_value());
    EXPECT_EQ(gate.update(homeFix(0.42, 0.0, 135.0, "1"), 0.42), "ready");
    const auto route = gate.route(0.42);
    ASSERT_TRUE(route.has_value());
    ASSERT_EQ(route->size(), 2u);
    EXPECT_NEAR((*route)[0][0], kHomeX, 1e-12);
    EXPECT_NEAR((*route)[1][2], kHomeZ, 1e-12);
    EXPECT_FALSE(gate.route(0.63).has_value());

    gate = initializedGate();
    EXPECT_EQ(gate.update(homeFix(0.21, 0.0, -45.0), 0.21), "jump");
    EXPECT_EQ(gate.update(homeFix(0.28, 0.0, -45.0, "0", true, true), 0.28), "outside_hold");
    EXPECT_EQ(gate.update(homeFix(0.35, 3.0, 135.0, "0", true, true), 0.35), "outside_hold");
    EXPECT_EQ(gate.update(homeFix(0.42), 0.42), "no_anchor");
    EXPECT_EQ(gate.update(homeFix(0.42), 0.42), "clock");
    EXPECT_FALSE(gate.route(0.42).has_value());
}

TEST(EvaluationScoringTest, ReturnGateRejectsBadInputsAndRequiresContinuousReacquisition) {
    struct BadCase {
        ReturnFix fix;
        double nowS;
        const char* cause;
    };
    const BadCase badCases[] = {
        {homeFix(0.21, 0.0, 135.0, "0", false), 0.21, "invalid"},
        {[&] {
             ReturnFix fix = homeFix(0.21);
             fix.xM = std::numeric_limits<double>::infinity();
             return fix;
         }(),
         0.21, "invalid"},
        {homeFix(0.21, 0.0, 135.0, ""), 0.21, "invalid"},
        {homeFix(0.21), 0.42, "stale"},
        {homeFix(0.21), 0.20, "stale"},
        {homeFix(0.40), 0.40, "no_anchor"},
        {homeFix(0.13), 0.15, "clock"},
        {homeFix(std::numeric_limits<double>::quiet_NaN()), 0.15, "clock"}};
    for (const auto& item : badCases) {
        ReturnGate gate = initializedGate();
        EXPECT_EQ(gate.update(item.fix, item.nowS), item.cause) << item.cause;
        EXPECT_FALSE(gate.ready());
        EXPECT_FALSE(gate.route(item.nowS).has_value());
    }

    ReturnGate gate = initializedGate();
    for (const double timeS : {0.21, 0.28, 0.35}) {
        EXPECT_EQ(gate.update(homeFix(timeS, 0.0, 135.0, "0", false), timeS), "invalid");
    }
    EXPECT_EQ(gate.update(homeFix(0.42, 0.0, 135.0, "0", true, true), 0.42), "confirming");
    EXPECT_EQ(gate.update(homeFix(0.49, 1.0), 0.49), "jump");
    EXPECT_EQ(gate.update(homeFix(0.56), 0.56), "no_anchor");
    EXPECT_EQ(gate.update(homeFix(0.63, 0.0, 135.0, "0", true, true), 0.63), "confirming");
    EXPECT_EQ(gate.update(homeFix(0.70, 0.0, 135.0, "1"), 0.70), "no_anchor");
    EXPECT_FALSE(gate.ready());

    gate = initializedGate();
    EXPECT_EQ(gate.update(homeFix(9.0, 0.0, 135.0, "1", true, true), 9.0), "hold_expired");
    EXPECT_FALSE(gate.ready());
    EXPECT_FALSE(gate.route(9.0).has_value());

    gate = initializedGate();
    EXPECT_EQ(gate.update(homeFix(0.21, 0.0, 135.0, "1", false), 0.21), "invalid");
    for (const double timeS : {0.28, 0.35, 0.42}) {
        EXPECT_EQ(gate.update(homeFix(timeS, 0.0, 135.0, "0", true, true), timeS), "old_epoch");
    }
    EXPECT_FALSE(gate.route(0.42).has_value());

    gate = initializedGate();
    EXPECT_EQ(gate.update(homeFix(8.10, 0.0, 135.0, "1", true, true), 8.10), "confirming");
    EXPECT_EQ(gate.update(homeFix(8.17, 0.0, 135.0, "1"), 8.17), "hold_expired");
    EXPECT_FALSE(gate.route(8.17).has_value());
}

TEST(EvaluationScoringTest, ReturnFollowFrozenFrameAndHomeScoreMatchOldGolden) {
    for (const std::pair<double, double>& pair :
         {std::pair<double, double>{-540.0, -180.0}, std::pair<double, double>{-181.0, 179.0},
          std::pair<double, double>{-180.0, -180.0}, std::pair<double, double>{180.0, -180.0},
          std::pair<double, double>{181.0, -179.0}, std::pair<double, double>{540.0, -180.0},
          std::pair<double, double>{0.0, 0.0}}) {
        EXPECT_NEAR(wrapHeadingDeg(pair.first), pair.second, 1e-12) << pair.first;
    }
    const std::vector<std::array<double, 3>> route = {
        {kHomeX + 10.0, kHomeY, kHomeZ}, {kHomeX, kHomeY, kHomeZ}};
    const auto modeled = followReturnRoute(route, 135.0, oldHome());
    ASSERT_TRUE(modeled.has_value());
    EXPECT_EQ(modeled->size(), 211u);
    const auto& end = modeled->back();
    EXPECT_NEAR(end[0], 1.0546512758708178, 1e-9);
    EXPECT_NEAR(end[1], 1.03237595, 1e-9);
    EXPECT_NEAR(end[2], 2.1448983, 1e-9);
    EXPECT_NEAR(end[3], 135.0, 1e-9);
    const auto modeledScore = homeScore(end, oldHome());
    EXPECT_TRUE(modeledScore.inWindow);
    EXPECT_NEAR(modeledScore.xyM, 0.022275325870817708, 1e-9);

    const std::array<double, 4> startTruth = {route[0][0], route[0][1], route[0][2], 136.0};
    const auto truth = frozenFrame(*modeled, startTruth);
    ASSERT_EQ(truth.size(), modeled->size());
    EXPECT_NEAR(truth.back()[0], 1.0561709316668821, 1e-9);
    EXPECT_NEAR(truth.back()[1], 0.8582406436677854, 1e-9);
    EXPECT_NEAR(truth.back()[2], 2.1448983, 1e-9);
    EXPECT_NEAR(truth.back()[3], 136.0, 1e-9);
    const auto truthScore = homeScore(truth.back(), oldHome());
    EXPECT_FALSE(truthScore.inWindow);
    EXPECT_NEAR(truthScore.xyM, 0.17575353784189235, 1e-9);
    EXPECT_NEAR(truthScore.zM, 0.0, 1e-12);
    EXPECT_NEAR(truthScore.yawDeg, 1.0, 1e-12);
    EXPECT_THROW(frozenFrame({}, startTruth), std::invalid_argument);
    EXPECT_THROW(followReturnRoute({{0.0, 0.0, 0.0}}, 0.0, oldHome()), std::invalid_argument);
}

// ===== MovingCrossing / 旧 rmuc2027_moving.crossingTimes =====

TEST(EvaluationScoringTest, MovingCrossingTimesMatchOldGolden) {
    std::vector<double> times;
    for (int index = 0; index <= 40; ++index) {
        times.push_back(0.1 * index);
    }
    const auto makeBoxes = [&](const std::array<double, 3>& delays) {
        std::vector<MoverTripletSample> samples;
        for (const double timeS : times) {
            MoverTripletSample sample;
            for (int box = 0; box < 3; ++box) {
                sample.boxesM[box] = {1.0, timeS - 2.0 + delays[box], 1.0};
            }
            samples.push_back(sample);
        }
        return samples;
    };
    auto matches = crossingTimes(times, makeBoxes({0.0, 0.02, -0.03}), {1.0, 0.0}, 5.0, 0.0, 4.0, 0.0, 0.0);
    ASSERT_EQ(matches.size(), 1u);
    EXPECT_NEAR(matches[0][0], 2.0, 1e-12);
    EXPECT_NEAR(matches[0][1], 1.98, 1e-12);
    EXPECT_NEAR(matches[0][2], 2.03, 1e-12);
    matches = crossingTimes(times, makeBoxes({0.0, 0.2, 0.0}), {1.0, 0.0}, 5.0, 0.0, 4.0, 0.0, 0.0);
    EXPECT_TRUE(matches.empty());

    // 过线不在首段窗口/线段内不算；真值时间必须严格递增。
    matches = crossingTimes(times, makeBoxes({0.0, 0.02, -0.03}), {1.0, 0.0}, 5.0, 0.0, 1.5, 0.0, 0.0);
    EXPECT_TRUE(matches.empty());
    matches = crossingTimes(times, makeBoxes({0.0, 0.02, -0.03}), {1.0, 0.0}, 0.5, 0.0, 4.0, 0.0, 0.0);
    EXPECT_TRUE(matches.empty());
    std::vector<double> repeated = times;
    repeated[3] = repeated[2];
    EXPECT_THROW(crossingTimes(repeated, makeBoxes({0.0, 0.02, -0.03}), {1.0, 0.0}, 5.0, 0.0, 4.0, 0.0, 0.0),
                 std::invalid_argument);
}

// ===== ScreenReview / 旧 verdict.recorded_screens + screen_result 纯核验 =====

constexpr const char* kFrontFiveSha = "44933152611ddccd019a8b8e7ce52505fcd0fd337251f74a59e92d7875f41d60";
constexpr const char* kOverlayFiveSha = "8d36248fd3adc5935c5ef6bf20ea4c98bfcedcc9b59c934d619d8452f9cc8e81";

TEST(EvaluationScoringTest, ScreenReviewMatchesOldMonotonicClockAndHashGolden) {
    const ScreenRecord record = screenRecord(5, 9.0, 9005000000LL, 9040000000LL, kFrontFiveSha, kOverlayFiveSha);
    const ScreenEvidence evidence =
        buildScreenEvidence({record}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0);
    EXPECT_EQ(evidence.cutoffNs, 10000000000LL);
    const ScreenSample sample{5, 9.0, 9.0};
    const ScreenImageDigests digests{std::string(kFrontFiveSha), std::string(kOverlayFiveSha)};
    auto result = evaluateScreenSample(evidence, sample, "base", "red", digests);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->scene, "base");
    EXPECT_NEAR(result->similarity, 0.9, 1e-12);
    EXPECT_NEAR(result->delayMs, 40.0, 1e-12);

    // 逐项失败：曝光戳、周期键、超时/晚到、原图/叠图摘要、框范围/类别/阵营/分数。
    EXPECT_FALSE(evaluateScreenSample(evidence, ScreenSample{5, 9.04, 9.0}, "base", "red", digests).has_value());
    EXPECT_FALSE(evaluateScreenSample(evidence, ScreenSample{5, 9.0, 9.3}, "base", "red", digests).has_value());
    EXPECT_FALSE(evaluateScreenSample(evidence, ScreenSample{6, 9.0, 9.0}, "base", "red", digests).has_value());
    EXPECT_FALSE(evaluateScreenSample(evidence, sample, "base", "red", {std::nullopt, std::string(kOverlayFiveSha)})
                     .has_value());
    ScreenImageDigests wrongOverlay = digests;
    wrongOverlay.overlaySha256 = std::string("00");
    EXPECT_FALSE(evaluateScreenSample(evidence, sample, "base", "red", wrongOverlay).has_value());

    auto mutated = record;
    mutated.readyNs = mutated.submitNs + 150000001LL;
    const ScreenEvidence slow = buildScreenEvidence({mutated}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0);
    EXPECT_FALSE(evaluateScreenSample(slow, sample, "base", "red", digests).has_value());
    mutated = record;
    mutated.readyNs = 10000000001LL;
    const ScreenEvidence late = buildScreenEvidence({mutated}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0);
    EXPECT_FALSE(evaluateScreenSample(late, sample, "base", "red", digests).has_value());

    auto bad = record;
    bad.detections[0].score = 0.0;
    const ScreenEvidence zeroScore = buildScreenEvidence({bad}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0);
    result = evaluateScreenSample(zeroScore, sample, "base", "red", digests);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->scene, "unknown");
    EXPECT_NEAR(result->similarity, 0.0, 1e-12);
    EXPECT_NEAR(result->delayMs, 40.0, 1e-12);
    bad = record;
    bad.detections[0].side = std::string("blue");
    EXPECT_EQ(evaluateScreenSample(buildScreenEvidence({bad}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0),
                                   sample, "base", "red", digests)
                  ->scene,
              "unknown");
    bad = record;
    bad.detections[0].x = 637.0;
    EXPECT_EQ(evaluateScreenSample(buildScreenEvidence({bad}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0),
                                   sample, "base", "red", digests)
                  ->scene,
              "unknown");
    // 多框取合法最高分（0.9 -> 0.95）。
    auto multi = record;
    ScreenDetection extra = record.detections[0];
    extra.x = 1.0;
    extra.score = 0.95;
    multi.detections.push_back(extra);
    result = evaluateScreenSample(
        buildScreenEvidence({multi}, {{9.0, 9000000000LL}, {10.0, 10000000000LL}}, 10.0), sample, "base", "red",
        digests);
    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(result->similarity, 0.95, 1e-12);

    // round(t,6) 周期键与 round(control,6) 同键；重复帧/缺失返航周期明确拒绝。
    const ScreenEvidence rounded = buildScreenEvidence({record}, {{9.0000004, 9000000000LL}, {10.0, 10000000000LL}}, 10.0);
    EXPECT_TRUE(evaluateScreenSample(rounded, ScreenSample{5, 9.0, 9.0000001}, "base", "red", digests).has_value());
    EXPECT_THROW(buildScreenEvidence({record, record}, {{9.0, 9000000000LL}}, 9.0), std::invalid_argument);
    EXPECT_THROW(buildScreenEvidence({record}, {{9.0, 9000000000LL}}, 10.0), std::invalid_argument);
}

// ===== 组合路径：ScreenReview -> ObservationReview（实时观测的适配器边界） =====

TEST(EvaluationScoringTest, LiveScreenVerificationFeedsObservationVote) {
    struct LiveFixture {
        std::vector<ScreenRecord> records;
        std::vector<std::pair<double, std::int64_t>> cycles;
    };
    const std::array<const char*, 5> frontShas = {
        "ebd31e18d1162da67545c24d585b7347e31acc2091d23f42e9feab649795c3b2",
        "3023a742b3f370d0070f48b3cbadc8a09043fb0f83615731ba6afb487b7819dd",
        "722b7d656c782cbe81fef1b0260c62b6f2295f19f714b563ace894a67139b792",
        "128491cfbc92cf77adca19c815d0abee9b9cc682b5df69883f43f514a32ea2d4",
        "00833904d656132728dc6627277b6911334a31435b6d28be4e786676be69ebb7"};
    const std::array<const char*, 5> overlayShas = {
        "42270cb76668537c61dbe5be34d4cc36518ce355b16f9421659b0d155bfd75c3",
        "3431d297b232a4d64a7da4c0cd4eba6645755c4d4287ce553c85fe93165625fd",
        "aa35af15439c0333d7af0a640aed738a355231b94228e26c61f85c9f648d1aae",
        "0626cb5d16e343a01af264066bd3d8c81f8a054428eb88519496a9b1c4d846c7",
        "6a9977b8b4af40879bb6f787bf21ae4898563d906c2c381f899c4d866e80a40b"};
    const auto run = [&](bool wrongSide) {
        std::vector<ScreenRecord> records;
        std::vector<std::pair<double, std::int64_t>> cycles;
        for (int index = 0; index < 5; ++index) {
            const int frame = 5 * (index + 1);
            const double stamp = 9.0 + 0.2 * index;
            const std::int64_t start = static_cast<std::int64_t>(std::llround(1.0e9 * stamp));
            cycles.emplace_back(stamp, start);
            ScreenRecord record =
                screenRecord(frame, stamp, start + 5000000LL, start + 40000000LL, frontShas[index], overlayShas[index]);
            if (wrongSide && index < 3) {
                record.detections[0].side = std::string("blue");
            }
            records.push_back(record);
        }
        cycles.emplace_back(10.0, 10000000000LL);
        const ScreenEvidence evidence = buildScreenEvidence(records, cycles, 10.0);
        std::vector<ObservationExposureSample> exposures;
        for (const auto& record : records) {
            ObservationExposureSample sample;
            sample.frame = record.frame;
            sample.stampS = record.stampS;
            const ScreenImageDigests digests{record.photoSha256, record.overlaySha256};
            const auto screen =
                evaluateScreenSample(evidence, ScreenSample{record.frame, record.stampS, record.stampS}, "base", "red",
                                     digests);
            if (screen.has_value()) {
                sample.classification = ObservationClassification{screen->scene, screen->similarity, screen->delayMs};
            }
            exposures.push_back(sample);
        }
        const ObservationPlanView plan = makeObservationPlan("base");
        ObservationRowInput row = defaultObservationRow();
        row.armToDisarmS = 25.0;
        row.wallArmToDisarmS = 25.0;
        return evaluateObservation(plan, 10.0, 22.0, row, {observationVisit()}, exposures, true);
    };

    ObservationReviewResult valid = run(false);
    EXPECT_EQ(valid.observationMode.value_or(""), "live");
    EXPECT_EQ(valid.observationReady.value_or(-1), 5);
    EXPECT_TRUE(valid.observationOk);
    EXPECT_EQ(valid.observationNote, "confirmed");
    EXPECT_EQ(valid.observationTotal, 5);
    EXPECT_EQ(valid.observationFrames, 5);
    EXPECT_EQ(valid.observationFrame.value_or(-1), 5);
    EXPECT_NEAR(valid.observationStamp.value_or(-1.0), 9.0, 1e-12);
    EXPECT_TRUE(valid.observationReturnOk);
    EXPECT_TRUE(valid.success);
    EXPECT_TRUE(valid.success30);
    EXPECT_TRUE(valid.wallSuccess30);
    EXPECT_TRUE(valid.observationWall30);
    ASSERT_EQ(valid.photos.size(), 5u);
    EXPECT_NEAR(valid.photos[0].delayMs.value_or(-1.0), 40.0, 1e-12);

    ObservationReviewResult wrong = run(true);
    EXPECT_EQ(wrong.observationMode.value_or(""), "live");
    EXPECT_EQ(wrong.observationReady.value_or(-1), 5);
    EXPECT_FALSE(wrong.observationOk);
    EXPECT_EQ(wrong.observationNote, "unconfirmed");
    EXPECT_EQ(wrong.observationTotal, 5);
    EXPECT_EQ(wrong.observationFrames, 2);
    EXPECT_EQ(wrong.observationFrame.value_or(-1), 20);
    EXPECT_NEAR(wrong.observationStamp.value_or(-1.0), 9.6, 1e-12);
    EXPECT_TRUE(wrong.observationReturnOk);
    EXPECT_TRUE(wrong.flightSuccess);
    EXPECT_FALSE(wrong.success);
    EXPECT_FALSE(wrong.success30);
    EXPECT_FALSE(wrong.observationWall30);
}

// ===== OverlayTrackHistory / 旧 rmuc2027_overlays.FrontTracks 纯状态 =====

OverlayTrackState trailState(std::int64_t epoch, double tS, std::vector<OverlayTrackPoint> points,
                             const std::string& status = "tracking", std::vector<int> lost = {},
                             bool fresh = false) {
    OverlayTrackState state;
    state.hasTime = true;
    state.tS = tS;
    state.epoch = epoch;
    state.trackStatus = status;
    state.tracks = std::move(points);
    state.lostTracks = std::move(lost);
    state.fresh = fresh;
    return state;
}

OverlayTrackPoint trailPoint(int code, double u, double v) {
    OverlayTrackPoint point;
    point.code = code;
    point.u = u;
    point.v = v;
    return point;
}

TEST(EvaluationScoringTest, OverlayTrackHistoryMatchesOldGhostAndEpochRules) {
    // 轨迹最长 7 点；跨 epoch/超过 0.25 s 断流清空，不连接上一轮 ID。
    OverlayTrackHistory overlay;
    for (int index = 0; index < 8; ++index) {
        overlay.update(1.0 + 0.04 * index,
                       trailState(2, 1.0 + 0.04 * index, {trailPoint(91, 100.0 + index, 120.0)}));
    }
    ASSERT_TRUE(overlay.paths().count(91) == 1);
    ASSERT_EQ(overlay.paths().at(91).size(), 7u);
    EXPECT_NEAR(overlay.paths().at(91).back().first, 107.0, 1e-12);
    EXPECT_NEAR(overlay.paths().at(91).back().second, 120.0, 1e-12);
    EXPECT_EQ(overlay.record().count, 1);
    EXPECT_EQ(overlay.record().trackStatus, "tracking");

    overlay.update(1.32, trailState(3, 1.32, {trailPoint(91, 70.0, 10.0)}, "initial"));
    ASSERT_EQ(overlay.paths().at(91).size(), 1u);
    EXPECT_NEAR(overlay.paths().at(91).front().first, 70.0, 1e-12);
    overlay.update(1.65, trailState(3, 1.65, {trailPoint(91, 87.0, 9.0)}, "initial"));
    ASSERT_EQ(overlay.paths().at(91).size(), 1u);
    EXPECT_NEAR(overlay.paths().at(91).front().second, 9.0, 1e-12);
    // 回复的 state.t=1.60 与抓帧 t=1.68 不一致 -> stale，不画当前点，且记录 fresh=false。
    OverlayTrackState stale = trailState(3, 1.60, {trailPoint(91, 90.0, 25.0)}, "legacy", {}, true);
    overlay.update(1.68, stale);
    EXPECT_TRUE(overlay.paths().empty());
    EXPECT_FALSE(overlay.record().fresh);
    EXPECT_EQ(overlay.record().trackStatus, "stale");
    EXPECT_EQ(overlay.record().count, 0);

    // seed/imu_only/legacy/lost/initial 无新轨迹时不得残留上一帧 ghost path。
    for (const std::string status : {"imu_only", "seed", "legacy", "lost", "initial"}) {
        OverlayTrackHistory freshOverlay;
        freshOverlay.update(1.0, trailState(1, 1.0, {trailPoint(7, 100.0, 120.0)}, "initial"));
        ASSERT_EQ(freshOverlay.paths().at(7).size(), 1u);
        OverlayTrackState empty = trailState(1, 1.04, {}, status, {7});
        freshOverlay.update(1.04, empty);
        EXPECT_TRUE(freshOverlay.paths().empty()) << status;
        EXPECT_EQ(freshOverlay.record().count, 0) << status;
        EXPECT_EQ(freshOverlay.record().trackStatus, status) << status;
        ASSERT_EQ(freshOverlay.record().lostTracks.size(), 1u) << status;
        EXPECT_EQ(freshOverlay.record().lostTracks[0], 7) << status;
    }

    // state 缺失 -> paused（无轨迹、无 fresh）；5 元组点按上一帧点决定续线或重开。
    OverlayTrackHistory linked;
    linked.update(1.0, trailState(4, 1.0, {trailPoint(5, 100.0, 100.0)}));
    OverlayTrackPoint five = trailPoint(5, 110.0, 110.0);
    five.hasPrevious = true;
    five.prevU = 100.0;
    five.prevV = 100.0;
    linked.update(1.04, trailState(4, 1.04, {five}));
    ASSERT_EQ(linked.paths().at(5).size(), 2u);
    EXPECT_NEAR(linked.paths().at(5)[0].first, 100.0, 1e-12);
    EXPECT_NEAR(linked.paths().at(5)[1].first, 110.0, 1e-12);
    five.u = 111.0;
    five.v = 111.0;
    five.prevU = 110.0;
    five.prevV = 110.0;
    linked.update(1.08, trailState(4, 1.08, {five}));
    ASSERT_EQ(linked.paths().at(5).size(), 3u);
    five.u = 120.0;
    five.v = 120.0;
    five.prevU = 99.0;
    five.prevV = 99.0;
    linked.update(1.20, trailState(4, 1.20, {five}));
    ASSERT_EQ(linked.paths().at(5).size(), 2u);
    EXPECT_NEAR(linked.paths().at(5)[0].first, 99.0, 1e-12);
    linked.update(1.24, std::nullopt);
    EXPECT_TRUE(linked.paths().empty());
    EXPECT_EQ(linked.record().trackStatus, "paused");
    EXPECT_FALSE(linked.record().fresh);
    EXPECT_EQ(linked.record().count, 0);
    EXPECT_TRUE(linked.record().lostTracks.empty());
}

// ===== LocalizationReview / 旧 global_eval 与 active_eval 纯选择/统计 =====

TEST(EvaluationScoringTest, GlobalPoseClassificationAndSummaryMatchOldGolden) {
    const Pose6 pose = {2.0, -1.0, 1.2, 2.95, 0.1, 0.04};
    const Pose6 opposite = mirrorPose(pose);
    EXPECT_NEAR(opposite[0], -2.0, 1e-12);
    EXPECT_NEAR(opposite[1], 1.0, 1e-12);
    EXPECT_NEAR(opposite[3], wrapRadiansPi(2.95 + kPi), 1e-12);
    EXPECT_EQ(classifyGlobalPose(pose, opposite).label, "mirror");
    EXPECT_EQ(classifyGlobalPose(pose, mirrorPose(opposite)).label, "correct");
    const PoseDistanceResult distance = poseDistance(pose, mirrorPose(opposite));
    EXPECT_LT(distance.normM, 1e-10);
    EXPECT_LT(distance.yawRad, 1e-10);
    Pose6 yawOff = pose;
    yawOff[3] += 5.01 * kPi / 180.0;
    EXPECT_EQ(classifyGlobalPose(pose, yawOff).label, "other");
    Pose6 zOff = pose;
    zOff[2] += 0.21;
    EXPECT_EQ(classifyGlobalPose(pose, zOff).label, "other");
    EXPECT_EQ(classifyGlobalPose(pose, std::nullopt).label, "none");
    Pose6 bad = pose;
    bad[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(classifyGlobalPose(pose, bad), std::invalid_argument);

    // 旧 test_statistics_dont_hide_wrong_output：reject 与镜像不能从统计中消失；accepted* 含错误输出。
    GlobalScoreRow base;
    base.pair = "p";
    base.elapsedMs = 150.0;
    base.yawDeg = 1.0;
    base.xyM = 0.06;
    base.xyzM = 0.08;
    base.opposite = false;
    std::vector<GlobalScoreRow> rows;
    GlobalScoreRow row = base;
    row.ok = true;
    row.result = "correct";
    row.raw = "correct";
    row.reason = "ok";
    rows.push_back(row);
    row = base;
    row.ok = false;
    row.result = "reject";
    row.raw = "mirror";
    row.reason = "ambiguous";
    rows.push_back(row);
    row = base;
    row.pair = "q";
    row.ok = true;
    row.result = "other";
    row.raw = "other";
    row.reason = "ok";
    row.xyzM = 2.0;
    rows.push_back(row);
    row = base;
    row.pair = "q";
    row.ok = true;
    row.result = "mirror";
    row.raw = "mirror";
    row.reason = "ok";
    row.xyzM = 10.0;
    row.opposite = true;
    rows.push_back(row);
    const GlobalSummary summary = summarizeGlobal(rows);
    EXPECT_EQ(summary.n, 4);
    EXPECT_EQ(summary.result.at("reject"), 1);
    EXPECT_EQ(summary.result.at("mirror"), 1);
    EXPECT_EQ(summary.raw.at("mirror"), 2);
    ASSERT_TRUE(summary.xyz.has_value());
    EXPECT_NEAR(summary.xyz->max, 0.08, 1e-12);
    ASSERT_TRUE(summary.acceptedXyz.has_value());
    EXPECT_NEAR(summary.acceptedXyz->max, 10.0, 1e-12);
    EXPECT_EQ(summary.strict10cm, 3);
    EXPECT_EQ(summary.wrongSide, 1);
    EXPECT_EQ(summary.correctPerPair.at(1), 1);
    EXPECT_EQ(summary.correctPerPair.at(0), 1);
}

ViewEvidence activeFrame(int index, bool ok = true, double x = 2.0, double yawOffset = 0.0) {
    ViewEvidence frame;
    frame.ok = ok;
    frame.reason = ok ? "ok" : "weak";
    frame.elapsedMs = 1.0 + index;
    if (ok) {
        frame.pose = Pose6{x, 1.0, 1.0, wrapRadiansPi(yawOffset + index * kPi / 4.0), 0.0, 0.0};
    }
    return frame;
}

std::vector<ViewEvidence> activeFrames(bool ok = true) {
    std::vector<ViewEvidence> frames;
    for (int index = 0; index < 8; ++index) {
        frames.push_back(activeFrame(index, ok));
    }
    return frames;
}

TEST(EvaluationScoringTest, ActiveViewSelectionMatchesOldOrderClockAndGate) {
    const TurnAngleTable turns = defaultTurnAngleTable();
    std::vector<ViewEvidence> frames = activeFrames();
    ViewChoice choice = chooseViews(frames, turns, {0, 1, 7}, previousPairPolicy);
    EXPECT_EQ(choice.views.value_or(""), "01");
    EXPECT_NEAR(choice.turnDeg, 45.0, 1e-12);
    EXPECT_NEAR(choice.elapsedMs, 3.0, 1e-12);
    EXPECT_EQ(choice.count, 2);
    EXPECT_EQ(choice.last, 1);

    frames[0].ok = false;
    choice = chooseViews(frames, turns, {0, 1, 7}, previousPairPolicy);
    EXPECT_EQ(choice.views.value_or(""), "17");
    EXPECT_NEAR(choice.turnDeg, 135.0, 1e-12);
    EXPECT_NEAR(choice.elapsedMs, 11.0, 1e-12);
    ASSERT_TRUE(choice.pose.has_value());
    EXPECT_NEAR((*choice.pose)[0], 2.0, 1e-12);
    EXPECT_NEAR((*choice.pose)[3], wrapRadiansPi(7.0 * kPi / 4.0), 1e-12);
    EXPECT_NEAR(angleBetween(turns, 7, 1), kPi / 2.0, 1e-12);

    // 自定义策略只能看见已消费帧；拒绝帧 pose 为空；越界 angle 抛 out_of_range。
    std::vector<ViewEvidence> sparse = activeFrames();
    for (int index = 0; index < 8; ++index) {
        sparse[index].ok = index == 2 || index == 5;
        if (!sparse[index].ok) {
            sparse[index].pose = std::nullopt;
        }
    }
    auto policy = [](const std::vector<ViewEvidence>& views, const ViewAngleFn& angle) {
        EXPECT_FALSE(views.front().pose.has_value());
        bool threw = false;
        try {
            (void)angle(0, static_cast<int>(views.size()));
        } catch (const std::out_of_range&) {
            threw = true;
        }
        EXPECT_TRUE(threw);
        return previousPairPolicy(views, angle);
    };
    choice = chooseViews(sparse, turns, {0, 1, 2, 3, 4, 5, 6, 7}, policy);
    EXPECT_EQ(choice.views.value_or(""), "25");
    EXPECT_NEAR(choice.turnDeg, 225.0, 1e-12);
    EXPECT_NEAR(choice.elapsedMs, 21.0, 1e-12);
    EXPECT_EQ(choice.count, 6);
    EXPECT_TRUE(choice.pose.has_value());
    choice = chooseViews(sparse, turns, {0, 1, 2}, policy);
    EXPECT_FALSE(choice.views.has_value());
    EXPECT_FALSE(choice.pose.has_value());
    EXPECT_NEAR(choice.elapsedMs, 6.0, 1e-12);
    EXPECT_THROW(chooseViews(sparse, turns, {0, 1, 7}, [](const auto&, const auto&) {
                     return std::make_optional(std::pair<int, int>{0, 1});
                 }),
                 std::invalid_argument);

    // 配对门限：位置/高度 0.181 m 或航向差 0.127 rad 均不配对；转向表微调 0.004 rad 后可接受。
    for (const int axis : {0, 2}) {
        std::vector<ViewEvidence> pair = {activeFrame(0), activeFrame(1)};
        (*pair[1].pose)[static_cast<std::size_t>(axis)] += 0.181;
        EXPECT_FALSE(chooseViews(pair, turns, {0, 1}, previousPairPolicy).pose.has_value());
    }
    std::vector<ViewEvidence> yawPair = {activeFrame(0), activeFrame(1)};
    (*yawPair[1].pose)[3] += 0.127;
    EXPECT_FALSE(chooseViews(yawPair, turns, {0, 1}, previousPairPolicy).pose.has_value());
    TurnAngleTable adjusted = turns;
    adjusted.values[0][1] += 0.004;
    choice = chooseViews(yawPair, adjusted, {0, 1}, previousPairPolicy);
    EXPECT_EQ(choice.views.value_or(""), "01");
}

TEST(EvaluationScoringTest, ActiveViewEvaluationAndSummaryMatchOldMirrorRejectGolden) {
    const TurnAngleTable turns = defaultTurnAngleTable();
    const ActiveTruth truth{"1234", 1, 0, -2.0, -1.0, 1.0, -kPi, 0.0, 0.0};
    std::vector<ActiveEvalRow> rows;
    for (const bool ok : {true, false}) {
        const std::vector<ViewEvidence> frames = activeFrames(ok);
        const ViewChoice choice = chooseViews(frames, turns, {0, 1, 2, 3, 4, 5, 6, 7}, previousPairPolicy);
        rows.push_back(evaluateActiveView(truth, choice, "active"));
    }
    EXPECT_EQ(rows[0].direction, "out");
    EXPECT_TRUE(rows[0].opposite);
    EXPECT_EQ(rows[0].result, "mirror");
    EXPECT_EQ(rows[0].side, "X-");
    EXPECT_EQ(rows[1].result, "reject");
    EXPECT_FALSE(rows[1].opposite);
    const ActiveSummary summary = summarizeActive(rows);
    EXPECT_EQ(summary.mirror, 1);
    EXPECT_EQ(summary.reject, 1);
    EXPECT_EQ(summary.wrong, 1);
    EXPECT_EQ(summary.opposite, 1);
    EXPECT_NEAR(summary.wrongPct.value_or(-1.0), 50.0, 1e-12);
    EXPECT_NEAR(summary.wrongPerAcceptedPct.value_or(-1.0), 100.0, 1e-12);
    ASSERT_TRUE(summary.ms.has_value());
    EXPECT_NEAR(summary.ms->mean, 19.5, 1e-12);
    ASSERT_TRUE(summary.acceptedMs.has_value());
    EXPECT_NEAR(summary.acceptedMs->mean, 3.0, 1e-12);
    EXPECT_EQ(summary.correctPerPair.at(0), 1);
    EXPECT_EQ(summary.byFrame.at(2), 1);
    EXPECT_EQ(summary.byFrame.size(), 1u);
    EXPECT_EQ(summary.reasons.at("ok"), 2);
    EXPECT_EQ(summary.reasons.at("weak"), 8);
}

// ===== RecoveryScore / 旧 rmuc2027_recovery_score.score 纯聚合 =====

RecoveryScoreInput recoveryFixture() {
    RecoveryScoreInput input;
    input.runName = "run";
    input.caseInfo = RecoveryCase{"C", 1, 27, 1.2, 1.5, 0.5};
    input.audit.takeoffS = 0.0;
    input.audit.disarmedS = 9.0;
    input.audit.contact = RecoveryContact{9.0, 0.05, 0.1, 0.04};
    input.audit.autoDisarmed = true;
    input.audit.gpsFusionOff = true;
    input.audit.failsafe = false;
    input.audit.offboardWhileArmed = true;
    input.audit.dropouts = 0;
    input.audit.landed = true;
    input.audit.fileCorruption = false;
    input.clearance = RecoveryClearance{"CLEAR", 0.12, 0.05, 0.03};
    input.events = {
        makeEvent(0.0, "out", "1"),       makeEvent(0.0, "takeoff"),
        makeEvent(2.0, "camera_off"),     makeEvent(2.2, "brake"),
        makeEvent(3.0, "new_epoch"),      makeEvent(3.0, "camera_on"),
        makeEvent(3.2, "second_view"),    makeEvent(4.0, "settle"),
        makeEvent(4.5, "vio_map"),        makeEvent(6.0, "probe"),
        makeEvent(8.0, "back_entry"),     makeEvent(8.5, "align"),
        makeEvent(9.0, "complete", "landed")};
    input.fixes = {{"search", "no", 3.5}, {"search", "ok", 4.0}};
    for (int index = 0; index <= 9; ++index) {
        const double timeS = static_cast<double>(index);
        const double truthX = timeS <= 2.0 ? 0.0 : 0.5;
        const double estimateX = truthX + (index == 6 ? 0.35 : 0.02);
        RecoveryTrackSample row;
        row.timeS = timeS;
        row.xM = estimateX;
        row.zM = 2.0;
        row.truthX = truthX;
        row.truthZ = 2.0;
        row.yawRad = index == 4 ? 0.05 : (index == 9 ? 0.0 : 0.01);
        row.truthVxMps = timeS <= 2.0 ? 1.0 : 0.1;
        row.imuAgeS = index % 2 == 0 ? 0.001 : -0.002;
        row.vioOk = index == 5 ? 0 : 1;
        row.lastCoupledS = index == 5 ? 0.2 : 0.0;
        row.lastFlowS = index == 5 ? 0.2 : 0.0;
        row.lastAltS = index == 5 ? 0.3 : 0.0;
        row.coupled = 2 * index;
        row.confirm = index >= 4 ? 3 : 0;
        input.track.push_back(row);
    }
    return input;
}

TEST(EvaluationScoringTest, RecoveryScoreMatchesOldGoldenAggregation) {
    const RecoveryScoreResult out = evaluateRecoveryScore(recoveryFixture());
    EXPECT_EQ(out.run, "run");
    EXPECT_EQ(out.route, "C");
    EXPECT_EQ(out.flow, 1);
    EXPECT_EQ(out.seed, 27);
    EXPECT_NEAR(out.speedCmdMps, 1.2, 1e-12);
    EXPECT_NEAR(out.triggerM, 1.5, 1e-12);
    EXPECT_NEAR(out.gapS, 0.5, 1e-12);
    EXPECT_EQ(out.endEvent, "complete");
    EXPECT_EQ(out.endReason, "landed");
    EXPECT_NEAR(out.faultS.value_or(-1.0), 2.0, 1e-12);
    EXPECT_NEAR(out.brakeS.value_or(-1.0), 2.2, 1e-12);
    EXPECT_NEAR(out.holdS.value_or(-1.0), 4.0, 1e-12);
    EXPECT_NEAR(out.epochS.value_or(-1.0), 3.0, 1e-12);
    EXPECT_NEAR(out.probeS.value_or(-1.0), 6.0, 1e-12);
    EXPECT_NEAR(out.restoredS.value_or(-1.0), 8.0, 1e-12);
    EXPECT_NEAR(out.tagS.value_or(-1.0), 8.5, 1e-12);
    EXPECT_NEAR(out.takeoffS.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.contactS.value_or(-1.0), 9.0, 1e-12);
    EXPECT_NEAR(out.disarmS.value_or(-1.0), 9.0, 1e-12);
    EXPECT_EQ(out.cad, "CLEAR");
    EXPECT_NEAR(out.marginM, 0.12, 1e-12);
    EXPECT_NEAR(out.feetM, 0.05, 1e-12);
    EXPECT_NEAR(out.rimM, 0.03, 1e-12);
    EXPECT_NEAR(out.maxImuAgeS, 0.002, 1e-12);
    EXPECT_TRUE(out.autoDisarmed);
    EXPECT_TRUE(out.gpsOff);
    EXPECT_FALSE(out.failsafe);
    EXPECT_TRUE(out.offboard);
    EXPECT_EQ(out.dropouts, 0);
    EXPECT_EQ(out.airN, 10);
    EXPECT_EQ(out.within10N, 9);
    EXPECT_EQ(out.within30N, 9);
    EXPECT_NEAR(out.xyP50M.value_or(-1.0), 0.02, 1e-12);
    EXPECT_NEAR(out.xyP95M.value_or(-1.0), 0.2015, 1e-12);
    EXPECT_NEAR(out.xyMaxM.value_or(-1.0), 0.35, 1e-12);
    EXPECT_NEAR(out.zP95M.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.yawP95Deg.value_or(-1.0), 1.833465, 1e-9);
    EXPECT_NEAR(out.within30Pct.value_or(-1.0), 90.0, 1e-12);
    EXPECT_NEAR(out.within10Pct.value_or(-1.0), 90.0, 1e-12);
    EXPECT_TRUE(out.faultVio.value_or(false));
    EXPECT_NEAR(out.faultAgeS.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.cameraOnS.value_or(-1.0), 3.0, 1e-12);
    EXPECT_NEAR(out.view2S.value_or(-1.0), 3.2, 1e-12);
    EXPECT_NEAR(out.faultSpeedMps.value_or(-1.0), 1.0, 1e-12);
    EXPECT_NEAR(out.faultX.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.faultY.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.latencyS.value_or(-1.0), 0.2, 1e-12);
    EXPECT_NEAR(out.bridgeP95M.value_or(-1.0), 0.2675, 1e-12);
    EXPECT_NEAR(out.bridgeMaxM.value_or(-1.0), 0.35, 1e-12);
    EXPECT_NEAR(out.flowPct.value_or(-1.0), 83.333333, 1e-9);
    EXPECT_NEAR(out.rangePct.value_or(-1.0), 83.333333, 1e-9);
    EXPECT_NEAR(out.stoppedS.value_or(-1.0), 1.0, 1e-12);
    EXPECT_NEAR(out.excursionM.value_or(-1.0), 0.5, 1e-12);
    EXPECT_NEAR(out.holdDriftM.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.holdDzM.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.recoveryS.value_or(-1.0), 6.0, 1e-12);
    EXPECT_NEAR(out.recoveryXyM.value_or(-1.0), 0.02, 1e-12);
    EXPECT_NEAR(out.recoveryZM.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.recoveryYawDeg.value_or(-1.0), 0.572958, 1e-9);
    EXPECT_EQ(out.updatesAtReturn.value_or(-1), 12);
    EXPECT_NEAR(out.flowAgeS.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.coupledAgeS.value_or(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(out.returnVioPct.value_or(-1.0), 100.0, 1e-12);
    EXPECT_NEAR(out.landM.value_or(-1.0), 0.05, 1e-12);
    EXPECT_NEAR(out.landDown.value_or(-1.0), 0.1, 1e-12);
    EXPECT_NEAR(out.landHorizontal.value_or(-1.0), 0.04, 1e-12);
    EXPECT_TRUE(out.vioStart);
    EXPECT_FALSE(out.mapOnly);
    EXPECT_TRUE(out.vioReturn);
    EXPECT_NEAR(out.returnStrictPct.value_or(-1.0), 100.0, 1e-12);
    EXPECT_NEAR(out.vioConfirmS.value_or(-1.0), 1.0, 1e-12);
    EXPECT_NEAR(out.searchS.value_or(-1.0), 2.0, 1e-12);
    EXPECT_NEAR(out.threeMapS.value_or(-1.0), 4.0, 1e-12);
    EXPECT_TRUE(out.braked);
    EXPECT_TRUE(out.relocked);
    EXPECT_TRUE(out.px4Ok);
    EXPECT_TRUE(out.success);
    EXPECT_TRUE(out.fullVio);

    // 无接触/无返航时不得凭统计默认成功；空航迹、事件缺失与时钟回退明确拒绝。
    RecoveryScoreInput noContact = recoveryFixture();
    noContact.audit.contact = std::nullopt;
    noContact.audit.gpsFusionOff = false;
    const RecoveryScoreResult noContactResult = evaluateRecoveryScore(noContact);
    EXPECT_FALSE(noContactResult.px4Ok);
    EXPECT_FALSE(noContactResult.success);
    EXPECT_FALSE(noContactResult.contactS.has_value());
    EXPECT_FALSE(noContactResult.landM.has_value());
    RecoveryScoreInput empty = recoveryFixture();
    empty.track.clear();
    EXPECT_THROW((void)evaluateRecoveryScore(empty), std::invalid_argument);
    RecoveryScoreInput regressed = recoveryFixture();
    regressed.track[3].timeS = 2.0;
    EXPECT_THROW((void)evaluateRecoveryScore(regressed), std::invalid_argument);
    RecoveryScoreInput noEvents = recoveryFixture();
    noEvents.events.clear();
    EXPECT_THROW((void)evaluateRecoveryScore(noEvents), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds::evaluation

TEST(FlatPositionScore, PositionOnlyAndIncompleteTracks) {
    using boomBirds::Vec3;
    using boomBirds::evaluation::comparePositions;
    const std::vector<Vec3> truth{Vec3::Zero(), Vec3(1, 2, 3)};
    const auto stats = comparePositions(truth, {Vec3::Zero(), Vec3(4, 6, 1)});
    EXPECT_EQ(stats.count, 2u);
    EXPECT_DOUBLE_EQ(stats.xy95M, 4.75);
    EXPECT_DOUBLE_EQ(stats.z95M, 1.9);
    EXPECT_DOUBLE_EQ(stats.finalXyM, 5.0);
    EXPECT_NEAR(stats.rmse3dM, std::sqrt(14.5), 1e-12);
    EXPECT_THROW((void)comparePositions({}, {}), std::invalid_argument);
    EXPECT_THROW((void)comparePositions(truth, {Vec3::Zero()}), std::invalid_argument);
}
