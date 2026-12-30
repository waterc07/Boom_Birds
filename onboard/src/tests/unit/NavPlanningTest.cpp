// A3 导航决策逻辑单元测试：避障/绕行重试、TMF fail-closed、冲击检测、恢复状态机。
// 纯离线 DTO 测试，不依赖 ROS/Gazebo/EGO/图像/设备。
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "navigation/planning/AvoidanceSupervisor.hpp"
#include "navigation/planning/ObstaclePolicy.hpp"
#include "navigation/planning/RecoverySupervisor.hpp"
#include "navigation/planning/ShockDetector.hpp"

using namespace boomBirds;
using namespace boomBirds::navigation;

namespace {

constexpr double kTol = 1.0e-9;

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

ObstacleEvidence guardEvidence(double stamp, bool hasNewFrame, ForwardGuardStatus status,
                               std::optional<double> nearest, std::size_t laneCount,
                               std::vector<Vec2> cloud = {},
                               TmfInputState inputState = TmfInputState::ValidMeasurements) {
    ForwardGuardResult guard;
    guard.status = status;
    guard.inputState = inputState;
    guard.nearestLaneDistanceM = nearest;
    guard.lanePointCount = laneCount;
    guard.reason = toString(status);
    ObstacleEvidence evidence = ObstacleEvidence::fromGuard(guard, at(stamp), hasNewFrame);
    evidence.obstacleCloudEnuM = std::move(cloud);
    return evidence;
}

ObstacleEvidence clearEvidence(double stamp, bool hasNewFrame = true) {
    return guardEvidence(stamp, hasNewFrame, ForwardGuardStatus::Clear, std::nullopt, 0);
}

ObstacleEvidence obstacleEvidence(double stamp, double nearest, std::vector<Vec2> cloud,
                                  bool hasNewFrame = true) {
    const std::size_t laneCount = cloud.empty() ? std::size_t{0} : cloud.size();
    return guardEvidence(stamp, hasNewFrame, ForwardGuardStatus::Obstacle, nearest, laneCount,
                         std::move(cloud));
}

AvoidanceInput makeAvoidInput(double now, const Vec2& position, const Vec2& velocity,
                              double yaw = 0.0) {
    AvoidanceInput input;
    input.now = at(now);
    input.navigation.positionEnuM = Vec3{position.x(), position.y(), 0.6};
    input.navigation.velocityEnuMps = Vec3{velocity.x(), velocity.y(), 0.0};
    input.navigation.yawEnuRad = yaw;
    input.leg.stage = "out";
    input.leg.index = 0;
    input.leg.returning = false;
    input.leg.finalLeg = false;
    input.leg.rtlRequested = false;
    input.leg.holdAngle = false;
    input.leg.turning = false;
    input.leg.goal = Vec2{6.0, 0.0};
    input.leg.approach = Vec2{0.5, 0.0};
    input.leg.home = Vec2{0.0, 0.0};
    input.leg.targetZ = 0.6;
    input.obstacle = clearEvidence(now);
    input.zonesPerSide = 32;
    input.faultActive = false;
    return input;
}

bool hasAvoidEvent(const AvoidanceDecision& decision, AvoidanceEventKind kind) {
    for (const AvoidanceEvent& event : decision.events) {
        if (event.kind == kind) {
            return true;
        }
    }
    return false;
}

bool hasRecoveryEvent(const RecoveryDecision& decision, RecoveryEventKind kind,
                      const std::string& reason = {}) {
    for (const RecoveryEvent& event : decision.events) {
        if (event.kind == kind && (reason.empty() || event.reason == reason)) {
            return true;
        }
    }
    return false;
}

RecoveryGeometry makeGeometry(bool shortRoute = false) {
    RecoveryGeometry geometry;
    geometry.home = Vec2{0.0, 0.0};
    geometry.entry = Vec2{2.0, 0.0};
    geometry.approach = Vec2{0.5, 0.0};
    geometry.dockZ = 0.0;
    geometry.cruiseZ = 0.58;
    geometry.homeYawRad = 0.0;
    geometry.shortRoute = shortRoute;
    return geometry;
}

RecoveryInput baseRecoveryInput(double now, const Vec2& position, const Vec2& velocity = Vec2::Zero(),
                                double z = 0.58) {
    RecoveryInput input;
    input.now = at(now);
    input.navigation.positionEnuM = Vec3{position.x(), position.y(), z};
    input.navigation.velocityEnuMps = Vec3{velocity.x(), velocity.y(), 0.0};
    input.navigation.yawEnuRad = 0.0;
    input.armed = true;
    input.offboard = true;
    input.lastFlow = at(now);
    input.lastAlt = at(now);
    input.lastVio = at(now);
    input.lastFix = at(now);
    input.lastTag = at(now);
    input.lastCoupled = at(now);
    return input;
}

/// 从 Idle 触发 VIO 失锁并推进到 Probe（时间线：1.0 触发/1.3 Settle/1.4 quiet/3.7 Probe）。
RecoveryDecision driveToProbe(RecoverySupervisor& supervisor, const Vec2& position = Vec2{2.5, 0.0}) {
    RecoveryInput trigger = baseRecoveryInput(1.0, position);
    trigger.vioLost = true;
    supervisor.step(trigger);
    supervisor.step(baseRecoveryInput(1.3, position));
    supervisor.step(baseRecoveryInput(1.4, position));
    RecoveryInput ready = baseRecoveryInput(3.7, position);
    ready.probeReady = true;
    return supervisor.step(ready);
}

/// 在 driveToProbe 基础上推进到 BackEntry（probeMinAge 4.9 -> t=8.7）。
RecoveryDecision driveToBackEntry(RecoverySupervisor& supervisor, const Vec2& position = Vec2{2.5, 0.0}) {
    driveToProbe(supervisor, position);
    RecoveryInput relock = baseRecoveryInput(8.7, position);
    relock.relockEvidenceReady = true;
    return supervisor.step(relock);
}

/// 推进到 Home（BackEntry 到点 -> Home）。
RecoveryDecision driveToHome(RecoverySupervisor& supervisor, const Vec2& probePosition = Vec2{2.5, 0.0}) {
    driveToBackEntry(supervisor, probePosition);
    return supervisor.step(baseRecoveryInput(8.8, Vec2{2.0, 0.0}));
}

/// 在 Home 进入 finalLeg 并到点、进入 Align（t=8.9 approach / t=9.0 Align）。
RecoveryDecision driveToAlign(RecoverySupervisor& supervisor) {
    driveToHome(supervisor);
    supervisor.step(baseRecoveryInput(8.9, Vec2{0.5, 0.0}));
    return supervisor.step(baseRecoveryInput(9.0, Vec2{0.01, 0.0}));
}

/// 推进到 Descend（t=9.5）。
RecoveryDecision driveToDescend(RecoverySupervisor& supervisor) {
    driveToAlign(supervisor);
    return supervisor.step(baseRecoveryInput(9.5, Vec2{0.01, 0.0}));
}

/// 推进到 Touch（t=10.1，测距 0.05 m）。
RecoveryDecision driveToTouch(RecoverySupervisor& supervisor) {
    driveToDescend(supervisor);
    supervisor.step(baseRecoveryInput(9.6, Vec2{0.01, 0.0}, Vec2::Zero(), 0.58));
    RecoveryInput nearGround = baseRecoveryInput(10.1, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03);
    nearGround.rangeToGroundM = 0.05;
    return supervisor.step(nearGround);
}

std::vector<ImuSample> makeImuWindow(double now, int count = 31, double hz = 300.0) {
    std::vector<ImuSample> samples;
    samples.reserve(static_cast<std::size_t>(count));
    for (int i = count - 1; i >= 0; --i) {
        ImuSample sample;
        sample.stamp = at(now - static_cast<double>(i) / hz);
        sample.gyroRadps = Vec3::Zero();
        sample.accelMps2 = Vec3{0.0, 0.0, 9.81};
        samples.push_back(sample);
    }
    return samples;
}

}  // namespace

// ===================== ObstaclePolicy / modeLimit =====================

TEST(NavPlanningTest, ModeLimitMatchesLegacyCruiseFormula) {
    const double expected = std::sqrt(0.9 * 0.9 + 2.0 * 3.6 * (2.30 - 0.75)) - 0.9;
    EXPECT_NEAR(cruiseLimitMps(), expected, kTol);
    const double v = cruiseLimitMps();
    // 旧 test_closing_direction_off_camera_axis_and_speed_guard：0.25*v + v²/7.2 <= 1.55。
    EXPECT_LE(0.25 * v + v * v / 7.2, 1.55 + 1.0e-6);
    EXPECT_NEAR(cruiseLimitMps(0.7), 0.0, 1.0e-12);
    EXPECT_DOUBLE_EQ(cruiseLimitMps(std::numeric_limits<double>::quiet_NaN()), 0.0);
    EXPECT_DOUBLE_EQ(cruiseLimitMps(-1.0), 0.0);
    const auto shortRange = modeLimitMps(16);
    const auto longRange = modeLimitMps(32);
    ASSERT_TRUE(shortRange.has_value());
    ASSERT_TRUE(longRange.has_value());
    EXPECT_NEAR(*shortRange, cruiseLimitMps(3.0), kTol);
    EXPECT_NEAR(*longRange, cruiseLimitMps(2.30), kTol);
    EXPECT_GT(*shortRange, *longRange);
    EXPECT_FALSE(modeLimitMps(8).has_value());
    EXPECT_FALSE(modeLimitMps(64).has_value());
}

TEST(NavPlanningTest, TmfUnknownDropoutNoReturnAndStaleAreFailClosed) {
    ObstaclePolicy policy;
    const RuntimeTime now = at(5.0);

    // 无数据。
    {
        ObstacleEvidence evidence;
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_FALSE(result.valid);
        EXPECT_FALSE(result.noEchoConfirmed);
        EXPECT_EQ(result.reason, "tmf_missing");
    }
    // 未来时间戳与超时。
    {
        ObstacleEvidence evidence = clearEvidence(5.001);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "tmf_timestamp_future");
    }
    {
        ObstacleEvidence evidence = clearEvidence(4.799);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "tmf_stale");
    }
    // 丢区/无效帧：旧全零但未确认 noReturn 的帧不能当净空。
    for (const bool headerValid : {true, false}) {
        TmfObservation observation;
        observation.header.valid = headerValid;
        observation.header.sampleTime = now;
        observation.status = TmfFrameStatus::InvalidMeasurement;
        observation.zonesPerSide = 32;
        ObstacleEvidence evidence = ObstacleEvidence::fromTmf(observation, true);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_FALSE(result.noEchoConfirmed);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.reason, headerValid ? "tmf_invalid_measurement" : "tmf_header_invalid");
    }
    // 有回波但缺 Guard 几何评估：无法确认走廊净空 -> fail-closed。
    {
        TmfObservation observation;
        observation.header.valid = true;
        observation.header.sampleTime = now;
        observation.status = TmfFrameStatus::ValidMeasurements;
        ObstacleEvidence evidence = ObstacleEvidence::fromTmf(observation, true);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "tmf_guard_missing");
    }
    // 明确 ConfirmedNoTarget 无 guard 才可放行。
    {
        TmfObservation observation;
        observation.header.valid = true;
        observation.header.sampleTime = now;
        observation.status = TmfFrameStatus::ConfirmedNoTarget;
        ObstacleEvidence evidence = ObstacleEvidence::fromTmf(observation, true);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_FALSE(result.stopRequired);
        EXPECT_TRUE(result.valid);
        EXPECT_TRUE(result.noEchoConfirmed);
        EXPECT_FALSE(result.hasObstacle);
        EXPECT_EQ(result.reason, "confirmed_no_target");
    }
    // Guard 自身错误状态全部保守停机。
    {
        ObstacleEvidence evidence =
            guardEvidence(5.0, true, ForwardGuardStatus::InvalidData, std::nullopt, 0, {},
                          TmfInputState::InvalidMeasurement);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_FALSE(result.valid);
    }
    {
        ObstacleEvidence evidence =
            guardEvidence(5.0, true, ForwardGuardStatus::Stale, std::nullopt, 0, {},
                          TmfInputState::Stale);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "tmf_stale");
    }
    {
        ObstacleEvidence evidence =
            guardEvidence(5.0, true, ForwardGuardStatus::Disabled, std::nullopt, 0);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "guard_disabled");
    }
    {
        ObstacleEvidence evidence =
            guardEvidence(5.0, true, ForwardGuardStatus::Obstacle, std::nullopt, 0);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_TRUE(result.stopRequired);
        EXPECT_EQ(result.reason, "obstacle_without_distance");
    }
    // 正常 Clear / NoTarget / Obstacle 判定。
    {
        const ObstacleAssessment clear = policy.evaluate(clearEvidence(5.0), now);
        EXPECT_FALSE(clear.stopRequired);
        EXPECT_TRUE(clear.valid);
        EXPECT_FALSE(clear.hasObstacle);
        EXPECT_FALSE(clear.noEchoConfirmed);
    }
    {
        ObstacleEvidence evidence =
            guardEvidence(5.0, true, ForwardGuardStatus::NoTarget, std::nullopt, 0, {},
                          TmfInputState::ConfirmedNoTarget);
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_FALSE(result.stopRequired);
        EXPECT_TRUE(result.valid);
        EXPECT_TRUE(result.noEchoConfirmed);
    }
    {
        ObstacleEvidence evidence = obstacleEvidence(5.0, 0.8, {Vec2{0.8, 0.0}});
        const ObstacleAssessment result = policy.evaluate(evidence, now);
        EXPECT_FALSE(result.stopRequired);
        EXPECT_TRUE(result.valid);
        EXPECT_TRUE(result.hasObstacle);
        ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
        EXPECT_NEAR(*result.nearestLaneDistanceM, 0.8, kTol);
        EXPECT_EQ(result.lanePointCount, 1U);
    }
}

// ===================== AvoidanceSupervisor / DetourRetry =====================

TEST(NavPlanningTest, ClearSlowStopRetryDetourFlow) {
    AvoidanceConfig config;
    std::vector<DetourRequest> requests;
    DetourPlanner planner = [&](const DetourRequest& request) {
        requests.push_back(request);
        if (requests.size() == 1) {
            return DetourPlanResult{DetourPlanStatus::NoPath, {}, "no_path"};
        }
        return DetourPlanResult{DetourPlanStatus::Ready, {Vec2{0.7, 0.65}, Vec2{2.0, 0.65}}, "path"};
    };
    AvoidanceSupervisor supervisor(config, planner);

    // Clear 且速度低于 modeLimit：允许 modeLimit。
    AvoidanceDecision decision = supervisor.step(makeAvoidInput(0.0, Vec2{0.0, 0.0}, Vec2{0.5, 0.0}));
    const double limit = *modeLimitMps(32);
    EXPECT_EQ(decision.mode, AvoidanceMode::Clear);
    EXPECT_NEAR(decision.allowedSpeedMps, limit, kTol);
    EXPECT_FALSE(decision.stopTowardBrake);
    EXPECT_TRUE(supervisor.currentPath().empty());

    // Clear 但速度高于 modeLimit：Slow，仍不停止。
    decision = supervisor.step(makeAvoidInput(0.02, Vec2{0.0, 0.0}, Vec2{3.0, 0.0}));
    EXPECT_EQ(decision.mode, AvoidanceMode::Slow);
    EXPECT_NEAR(decision.allowedSpeedMps, limit, kTol);
    EXPECT_FALSE(decision.stopTowardBrake);

    // 首次障碍：必须先制动，不允许在高速时提交规划。
    AvoidanceInput obstacle = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2{1.2, 0.0});
    obstacle.obstacle = obstacleEvidence(0.1, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(obstacle);
    EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_TRUE(decision.stopTowardBrake);
    ASSERT_TRUE(decision.nearestObstacleM.has_value());
    EXPECT_NEAR(*decision.nearestObstacleM, 1.2, kTol);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::Brake));
    EXPECT_TRUE(requests.empty());
    EXPECT_EQ(supervisor.retryFailures(), 0U);

    // 停稳后规划第一次失败：消耗 1 次预算并进入 Retry。
    obstacle = makeAvoidInput(0.2, Vec2{0.0, 0.0}, Vec2::Zero());
    obstacle.obstacle = obstacleEvidence(0.2, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(obstacle);
    EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
    EXPECT_TRUE(decision.stopTowardBrake);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    ASSERT_EQ(requests.size(), 1U);
    // 旧实现制动保持期间逐帧累积障碍点；本测试 .1 与 .2 两帧各贡献一个点。
    ASSERT_EQ(requests[0].cloud.size(), 2U);
    EXPECT_NEAR(requests[0].cloud[0].x(), 1.2, kTol);
    EXPECT_NEAR(requests[0].cloud[1].x(), 1.2, kTol);
    EXPECT_EQ(supervisor.retryFailures(), 1U);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::AttemptFailed));

    // 等待期内即使有新回波也不能反复消耗额度。
    obstacle = makeAvoidInput(0.5, Vec2{0.0, 0.0}, Vec2::Zero());
    obstacle.obstacle = obstacleEvidence(0.5, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(obstacle);
    EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
    EXPECT_TRUE(decision.stopTowardBrake);
    EXPECT_EQ(requests.size(), 1U);
    EXPECT_EQ(supervisor.retryFailures(), 1U);

    // 1 s 延迟后使用失败之后的新回波重试成功：进入 Detour；旧实现本 tick 仍保持制动。
    obstacle = makeAvoidInput(1.2, Vec2{0.0, 0.0}, Vec2::Zero());
    obstacle.obstacle = obstacleEvidence(1.2, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(obstacle);
    EXPECT_EQ(decision.mode, AvoidanceMode::Detour);
    EXPECT_TRUE(decision.stopTowardBrake);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_TRUE(decision.pathUpdated);
    EXPECT_TRUE(decision.turning);
    EXPECT_EQ(decision.path.size(), 2U);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::RetryStarted));
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::Resumed));
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::DetourFound));
    EXPECT_GT(decision.budgetExtensionS, 0.0);
    EXPECT_EQ(requests.size(), 2U);
    EXPECT_NEAR(requests[1].cloud[0].x(), 1.2, kTol);
    ASSERT_EQ(decision.path.size(), 2U);
    EXPECT_NEAR(decision.path[0].x(), 0.7, kTol);
    ASSERT_TRUE(decision.activeWaypoint.has_value());
    EXPECT_NEAR(decision.activeWaypoint->y(), 0.65, kTol);

    // 下一周期放行绕行速度 0.92 m/s。
    obstacle = makeAvoidInput(1.25, Vec2{0.0, 0.0}, Vec2::Zero());
    decision = supervisor.step(obstacle);
    EXPECT_EQ(decision.mode, AvoidanceMode::Detour);
    EXPECT_FALSE(decision.stopTowardBrake);
    EXPECT_NEAR(decision.allowedSpeedMps, 0.92, kTol);
    EXPECT_EQ(supervisor.retryFailures(), 1U);

    // 到点且慢速才出队；第二点走完后恢复原航段。
    AvoidanceInput firstPoint = makeAvoidInput(1.3, Vec2{0.7, 0.65}, Vec2::Zero());
    decision = supervisor.step(firstPoint);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::WaypointReached));
    EXPECT_TRUE(decision.turning);
    EXPECT_FALSE(decision.resumeLeg);
    ASSERT_TRUE(decision.activeWaypoint.has_value());
    EXPECT_NEAR(decision.activeWaypoint->x(), 2.0, kTol);
    AvoidanceInput secondPoint = makeAvoidInput(1.35, Vec2{2.0, 0.65}, Vec2::Zero());
    decision = supervisor.step(secondPoint);
    EXPECT_TRUE(decision.resumeLeg);
    EXPECT_TRUE(decision.turning);
    EXPECT_TRUE(supervisor.currentPath().empty());
    EXPECT_EQ(decision.mode, AvoidanceMode::Clear);
    EXPECT_FALSE(decision.stopTowardBrake);
    EXPECT_NEAR(decision.allowedSpeedMps, limit, kTol);
}

TEST(NavPlanningTest, ObstacleRetreatAndReturnLatched) {
    AvoidanceConfig config;
    int plannerCalls = 0;
    DetourPlanner planner = [&](const DetourRequest&) {
        ++plannerCalls;
        return DetourPlanResult{DetourPlanStatus::NoPath, {}, "no_path"};
    };
    AvoidanceSupervisor supervisor(config, planner);

    // 去程同一障碍：三次无路径后只请求返航（Retreat），不立即闭锁。
    for (int attempt = 0; attempt < 3; ++attempt) {
        const double now = 0.1 + 1.1 * static_cast<double>(attempt);
        AvoidanceInput input = makeAvoidInput(now, Vec2{0.0, 0.0}, Vec2::Zero());
        input.obstacle = obstacleEvidence(now, 1.2, {Vec2{1.2, 0.0}});
        const AvoidanceDecision decision = supervisor.step(input);
        if (attempt < 2) {
            EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
            EXPECT_FALSE(decision.returnRequested);
            EXPECT_FALSE(supervisor.latched());
        } else {
            EXPECT_EQ(decision.mode, AvoidanceMode::Retreat);
            EXPECT_TRUE(decision.returnRequested);
            EXPECT_TRUE(decision.stopTowardBrake);
            EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
            EXPECT_FALSE(decision.latched);
            EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::ReturnRequested));
        }
    }
    EXPECT_EQ(plannerCalls, 3);
    EXPECT_EQ(supervisor.retryFailures(), 3U);
    EXPECT_FALSE(supervisor.latched());

    // 进入返航新航段：旧 DetourRetry.enter 重置预算；再受阻三次则在返航中闭锁。
    for (int attempt = 0; attempt < 3; ++attempt) {
        const double now = 2.5 + 1.1 * static_cast<double>(attempt);
        AvoidanceInput input = makeAvoidInput(now, Vec2{0.0, 0.0}, Vec2::Zero());
        input.leg.stage = "back_entry";
        input.leg.index = 0;
        input.leg.returning = true;
        input.leg.rtlRequested = true;
        input.leg.goal = Vec2{2.0, 0.0};
        input.obstacle = obstacleEvidence(now, 1.0, {Vec2{1.0, 0.0}});
        const AvoidanceDecision decision = supervisor.step(input);
        if (attempt < 2) {
            EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
            EXPECT_FALSE(decision.latched);
            EXPECT_FALSE(supervisor.latched());
        } else {
            EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
            EXPECT_TRUE(decision.latched);
            EXPECT_TRUE(decision.stopTowardBrake);
            EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
            EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::Blocked));
            EXPECT_TRUE(supervisor.latched());
            EXPECT_EQ(supervisor.latchedReason(), "retry_exhausted");
        }
    }
    EXPECT_EQ(plannerCalls, 6);
    EXPECT_EQ(supervisor.retryFailures(), 3U);
    {
        AvoidanceInput after = makeAvoidInput(6.0, Vec2{0.0, 0.0}, Vec2::Zero());
        after.leg.stage = "back_entry";
        after.leg.returning = true;
        after.leg.rtlRequested = true;
        after.leg.goal = Vec2{2.0, 0.0};
        after.obstacle = obstacleEvidence(6.0, 1.0, {Vec2{1.0, 0.0}});
        const AvoidanceDecision decision = supervisor.step(after);
        EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
        EXPECT_TRUE(decision.latched);
        EXPECT_EQ(plannerCalls, 6);
    }
}

TEST(NavPlanningTest, EmptyCloudNeverPlansOrPasses) {
    AvoidanceConfig config;
    int plannerCalls = 0;
    DetourPlanner planner = [&](const DetourRequest&) {
        ++plannerCalls;
        return DetourPlanResult{DetourPlanStatus::Ready, {Vec2{1.0, 1.0}}, "unexpected"};
    };
    AvoidanceSupervisor supervisor(config, planner);
    // Guard 报障碍但没有投影点云：不能把空点云交给规划器，也不能当成净空。
    AvoidanceInput input = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2::Zero());
    input.obstacle = guardEvidence(0.1, true, ForwardGuardStatus::Obstacle, 1.2, 1, {});
    const AvoidanceDecision decision = supervisor.step(input);
    EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
    EXPECT_TRUE(decision.stopTowardBrake);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_EQ(plannerCalls, 0);
    EXPECT_EQ(supervisor.retryFailures(), 1U);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::AttemptFailed));
    for (const AvoidanceEvent& event : decision.events) {
        if (event.kind == AvoidanceEventKind::AttemptFailed) {
            EXPECT_EQ(event.reason, "empty_obstacle_cloud");
        }
    }
}

TEST(NavPlanningTest, TmfDropoutNoReturnStaleAndDuplicateFailClosed) {
    AvoidanceConfig config;
    int plannerCalls = 0;
    DetourPlanner planner = [&](const DetourRequest&) {
        ++plannerCalls;
        return DetourPlanResult{DetourPlanStatus::Ready, {Vec2{1.0, 1.0}}, "unexpected"};
    };
    const double limit = *modeLimitMps(32);
    {
        // 全部 0 但状态 InvalidMeasurement（未确认 noReturn）：不得当净空。
        AvoidanceSupervisor supervisor(config, planner);
        TmfObservation observation;
        observation.header.valid = true;
        observation.header.sampleTime = at(1.0);
        observation.status = TmfFrameStatus::InvalidMeasurement;
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        input.obstacle = ObstacleEvidence::fromTmf(observation, true);
        const AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
        EXPECT_TRUE(decision.stopTowardBrake);
        EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
        EXPECT_EQ(decision.reason, "tmf_invalid_measurement");
        EXPECT_EQ(plannerCalls, 0);
    }
    {
        // 有回波但无 ForwardGuard 几何评估：不能证明走廊净空。
        AvoidanceSupervisor supervisor(config, planner);
        TmfObservation observation;
        observation.header.valid = true;
        observation.header.sampleTime = at(1.0);
        observation.status = TmfFrameStatus::ValidMeasurements;
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        input.obstacle = ObstacleEvidence::fromTmf(observation, true);
        const AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
        EXPECT_EQ(decision.reason, "tmf_guard_missing");
        EXPECT_TRUE(decision.stopTowardBrake);
    }
    {
        // 明确 ConfirmedNoTarget（无 guard）可放行，modeLimit 生效。
        AvoidanceSupervisor supervisor(config, planner);
        TmfObservation observation;
        observation.header.valid = true;
        observation.header.sampleTime = at(1.0);
        observation.status = TmfFrameStatus::ConfirmedNoTarget;
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        input.obstacle = ObstacleEvidence::fromTmf(observation, true);
        const AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Clear);
        EXPECT_FALSE(decision.stopTowardBrake);
        EXPECT_NEAR(decision.allowedSpeedMps, limit, kTol);
        EXPECT_EQ(decision.reason, "confirmed_no_target");
    }
    {
        // 过期帧：fail-closed Stop，不闭锁，可由后续新鲜帧恢复。
        AvoidanceSupervisor supervisor(config, planner);
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        input.obstacle = guardEvidence(0.5, true, ForwardGuardStatus::Stale, std::nullopt, 0, {},
                                       TmfInputState::Stale);
        AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
        EXPECT_EQ(decision.reason, "tmf_stale");
        EXPECT_FALSE(decision.latched);
        EXPECT_FALSE(supervisor.latched());
        input = makeAvoidInput(1.02, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Clear);
    }
    {
        // 无新帧最多保持 200 ms；超过后必须 Stop，旧 Clear 不得续期。
        AvoidanceSupervisor supervisor(config, planner);
        AvoidanceInput first = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        EXPECT_EQ(supervisor.step(first).mode, AvoidanceMode::Clear);
        AvoidanceInput held = makeAvoidInput(0.25, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        held.obstacle = clearEvidence(0.1, false);
        EXPECT_EQ(supervisor.step(held).mode, AvoidanceMode::Clear);
        AvoidanceInput stale = makeAvoidInput(0.31, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        stale.obstacle = clearEvidence(0.1, false);
        const AvoidanceDecision decision = supervisor.step(stale);
        EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
        EXPECT_EQ(decision.reason, "tmf_stale");
        EXPECT_TRUE(decision.stopTowardBrake);
        EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    }
    {
        // 重复新帧：本轮 fail-closed Stop，不刷新时间基准、不闭锁；新时间戳恢复。
        AvoidanceSupervisor supervisor(config, planner);
        AvoidanceInput first = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        EXPECT_EQ(supervisor.step(first).mode, AvoidanceMode::Clear);
        AvoidanceInput duplicate = makeAvoidInput(0.12, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        duplicate.obstacle = clearEvidence(0.1, true);
        AvoidanceDecision decision = supervisor.step(duplicate);
        EXPECT_EQ(decision.mode, AvoidanceMode::Stop);
        EXPECT_EQ(decision.reason, "duplicate_tmf_frame");
        EXPECT_FALSE(decision.latched);
        EXPECT_FALSE(supervisor.latched());
        EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::InputRejected));
        AvoidanceInput fresh = makeAvoidInput(0.14, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        decision = supervisor.step(fresh);
        EXPECT_EQ(decision.mode, AvoidanceMode::Clear);
    }
    {
        // TMF 时间回退闭锁；后续输入不再放行。
        AvoidanceSupervisor supervisor(config, planner);
        EXPECT_EQ(supervisor.step(makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2{0.5, 0.0})).mode,
                  AvoidanceMode::Clear);
        AvoidanceInput rollback = makeAvoidInput(0.2, Vec2{0.0, 0.0}, Vec2{0.5, 0.0});
        rollback.obstacle = clearEvidence(0.05, true);
        AvoidanceDecision decision = supervisor.step(rollback);
        EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
        EXPECT_TRUE(decision.latched);
        EXPECT_EQ(decision.reason, "tmf_time_regression");
        EXPECT_TRUE(supervisor.latched());
        decision = supervisor.step(makeAvoidInput(0.3, Vec2{0.0, 0.0}, Vec2{0.5, 0.0}));
        EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
        EXPECT_EQ(plannerCalls, 0);
    }
}

TEST(NavPlanningTest, TimeRollbackDuplicateAndInvalidInputsLatch) {
    AvoidanceConfig config;
    {
        AvoidanceSupervisor supervisor(config);
        EXPECT_EQ(supervisor.step(makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2::Zero())).mode,
                  AvoidanceMode::Clear);
        const AvoidanceDecision duplicate =
            supervisor.step(makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2::Zero()));
        EXPECT_EQ(duplicate.mode, AvoidanceMode::Latched);
        EXPECT_TRUE(duplicate.latched);
        EXPECT_EQ(duplicate.reason, "non_monotonic_time");
        EXPECT_TRUE(supervisor.latched());
    }
    {
        AvoidanceSupervisor supervisor(config);
        EXPECT_EQ(supervisor.step(makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2::Zero())).mode,
                  AvoidanceMode::Clear);
        const AvoidanceDecision rollback =
            supervisor.step(makeAvoidInput(0.99, Vec2{0.0, 0.0}, Vec2::Zero()));
        EXPECT_EQ(rollback.mode, AvoidanceMode::Latched);
        EXPECT_EQ(rollback.reason, "non_monotonic_time");
    }
    {
        AvoidanceSupervisor supervisor(config);
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2::Zero());
        input.zonesPerSide = 8;
        const AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
        EXPECT_EQ(decision.reason, "invalid_tmf_resolution");
    }
    {
        AvoidanceSupervisor supervisor(config);
        AvoidanceInput input = makeAvoidInput(1.0, Vec2{0.0, 0.0}, Vec2::Zero());
        input.navigation.positionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
        const AvoidanceDecision decision = supervisor.step(input);
        EXPECT_EQ(decision.mode, AvoidanceMode::Latched);
        EXPECT_EQ(decision.reason, "navigation_non_finite");
    }
}

TEST(NavPlanningTest, DetourPendingAsyncAndTimeout) {
    AvoidanceConfig config;
    int plannerCalls = 0;
    DetourPlanner planner = [&](const DetourRequest&) {
        ++plannerCalls;
        return DetourPlanResult{DetourPlanStatus::Pending, {}, "async"};
    };
    AvoidanceSupervisor supervisor(config, planner);
    EXPECT_FALSE(supervisor.detourPending());
    EXPECT_FALSE(supervisor.provideDetourResult(at(0.05), {Vec2{1.0, 1.0}}));
    AvoidanceInput input = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2::Zero());
    input.obstacle = obstacleEvidence(0.1, 1.2, {Vec2{1.2, 0.0}});
    AvoidanceDecision decision = supervisor.step(input);
    EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
    EXPECT_EQ(decision.reason, "detour_pending");
    EXPECT_TRUE(supervisor.detourPending());
    EXPECT_EQ(plannerCalls, 1);

    // 0.45 s 超时：未完成规划按失败计数，不得无限等待。
    input = makeAvoidInput(0.6, Vec2{0.0, 0.0}, Vec2::Zero());
    input.obstacle = obstacleEvidence(0.6, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(input);
    EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
    EXPECT_EQ(decision.reason, "detour_timeout");
    EXPECT_FALSE(supervisor.detourPending());
    EXPECT_EQ(supervisor.retryFailures(), 1U);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::AttemptFailed));

    // 第二次提交后由外部异步交付路径。
    input = makeAvoidInput(1.7, Vec2{0.0, 0.0}, Vec2::Zero());
    input.obstacle = obstacleEvidence(1.7, 1.2, {Vec2{1.2, 0.0}});
    decision = supervisor.step(input);
    EXPECT_EQ(decision.mode, AvoidanceMode::Retry);
    EXPECT_TRUE(supervisor.detourPending());
    EXPECT_EQ(plannerCalls, 2);
    ASSERT_TRUE(supervisor.provideDetourResult(at(1.7), {Vec2{0.7, 0.65}, Vec2{2.0, 0.65}}));
    decision = supervisor.step(makeAvoidInput(1.75, Vec2{0.0, 0.0}, Vec2::Zero()));
    EXPECT_EQ(decision.mode, AvoidanceMode::Detour);
    EXPECT_TRUE(decision.pathUpdated);
    EXPECT_EQ(decision.path.size(), 2U);
    EXPECT_FALSE(supervisor.detourPending());
    EXPECT_EQ(supervisor.retryFailures(), 1U);
}

TEST(NavPlanningTest, DetourWaypointsRetraceOutboundOnReturn) {
    AvoidanceConfig config;
    int plannerCalls = 0;
    DetourPlanner planner = [&](const DetourRequest&) {
        ++plannerCalls;
        return DetourPlanResult{DetourPlanStatus::Ready, {Vec2{1.0, 0.6}, Vec2{2.0, 0.6}}, "path"};
    };
    AvoidanceSupervisor supervisor(config, planner);
    AvoidanceInput input = makeAvoidInput(0.1, Vec2{0.0, 0.0}, Vec2::Zero());
    input.obstacle = obstacleEvidence(0.1, 1.2, {Vec2{1.2, 0.0}});
    AvoidanceDecision decision = supervisor.step(input);
    EXPECT_EQ(decision.mode, AvoidanceMode::Detour);
    EXPECT_EQ(decision.path.size(), 2U);

    decision = supervisor.step(makeAvoidInput(0.15, Vec2{1.0, 0.6}, Vec2::Zero()));
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::WaypointReached));
    ASSERT_TRUE(decision.activeWaypoint.has_value());
    EXPECT_NEAR(decision.activeWaypoint->x(), 2.0, kTol);
    decision = supervisor.step(makeAvoidInput(0.20, Vec2{2.0, 0.6}, Vec2::Zero()));
    EXPECT_TRUE(decision.resumeLeg);
    EXPECT_TRUE(supervisor.currentPath().empty());

    // 返航新航段：反向重走已实际到达的 outbound 中间点，并输出预算延长与事件。
    AvoidanceInput returning = makeAvoidInput(0.25, Vec2{2.5, 0.0}, Vec2::Zero());
    returning.leg.stage = "home";
    returning.leg.index = 0;
    returning.leg.returning = true;
    returning.leg.finalLeg = false;
    returning.leg.rtlRequested = true;
    returning.leg.goal = Vec2{0.0, 0.0};
    returning.leg.approach = Vec2{0.5, 0.0};
    decision = supervisor.step(returning);
    EXPECT_EQ(decision.mode, AvoidanceMode::Detour);
    EXPECT_FALSE(decision.stopTowardBrake);
    EXPECT_NEAR(decision.allowedSpeedMps, 0.92, kTol);
    ASSERT_EQ(decision.path.size(), 2U);
    EXPECT_NEAR(decision.path[0].x(), 2.0, kTol);
    EXPECT_NEAR(decision.path[0].y(), 0.6, kTol);
    EXPECT_NEAR(decision.path[1].x(), 1.0, kTol);
    EXPECT_NEAR(decision.budgetExtensionS, 12.0, kTol);
    EXPECT_TRUE(decision.pathUpdated);
    EXPECT_TRUE(hasAvoidEvent(decision, AvoidanceEventKind::Retrace));
}

TEST(NavPlanningTest, DetourRetryBudgetAndFreshEchoGates) {
    DetourRetry retry(seconds(1.0), 3, milliseconds(200), 4, 0.6);
    EXPECT_TRUE(retry.ready(at(0.0), at(0.0)));
    EXPECT_TRUE(retry.failed(at(1.0), "no_path", 3.0));
    EXPECT_EQ(retry.failures(), 1);
    EXPECT_TRUE(retry.waiting());
    EXPECT_FALSE(retry.exhausted());
    EXPECT_TRUE(retry.noteStarted());

    // ready：需要失败后 1 s 延迟 + 失败之后的新鲜回波（failedAt < stamp <= now, now-stamp <= .2）。
    EXPECT_FALSE(retry.ready(at(1.5), at(1.5)));
    EXPECT_FALSE(retry.ready(at(2.0), at(1.0)));
    EXPECT_FALSE(retry.ready(at(2.0), at(1.5)));
    EXPECT_FALSE(retry.ready(at(2.0), at(2.01)));
    EXPECT_FALSE(retry.ready(at(2.0), at(1.79)));
    EXPECT_TRUE(retry.ready(at(2.0), at(1.8)));
    EXPECT_TRUE(retry.ready(at(2.0), at(1.9)));
    EXPECT_TRUE(retry.ready(at(2.0), at(2.0)));

    // 等待期间即使连续无回波也不清零失败预算；恢复后连续 4 帧 + 目标缩短 0.6 m 才 reset。
    retry.observe(at(1.2), true, 2.9);
    EXPECT_EQ(retry.clearFrames(), 1);
    EXPECT_EQ(retry.failures(), 1);
    retry.observe(at(1.26), true, 1.5);
    retry.observe(at(1.32), true, 1.5);
    retry.observe(at(1.38), true, 1.5);
    EXPECT_EQ(retry.clearFrames(), 4);
    EXPECT_EQ(retry.failures(), 1);  // waiting 时不复位
    EXPECT_TRUE(retry.noteResumed());
    EXPECT_FALSE(retry.waiting());
    EXPECT_FALSE(retry.noteResumed());
    retry.observe(at(1.44), true, 1.4);
    EXPECT_EQ(retry.failures(), 0);  // 连续放行且 remainder 缩短 >= .6 -> reset
    EXPECT_FALSE(retry.waiting());

    // 重复/陈旧采样不推进连续放行窗口。
    EXPECT_TRUE(retry.failed(at(10.0), "path_blocked", 4.0));
    retry.observe(at(10.1), true, 4.0);
    EXPECT_EQ(retry.clearFrames(), 1);
    retry.observe(at(10.1), true, 4.0);
    EXPECT_EQ(retry.clearFrames(), 1);
    retry.observe(at(10.05), true, 4.0);
    EXPECT_EQ(retry.clearFrames(), 1);
    // clearHistory 保留同一受阻事件的失败预算与等待状态，仅清进度。
    retry.clearHistory();
    EXPECT_EQ(retry.failures(), 1);
    EXPECT_EQ(retry.clearFrames(), 0);
    EXPECT_TRUE(retry.waiting());

    // 预算上限 3。
    DetourRetry budget(seconds(1.0), 3, milliseconds(200), 4, 0.6);
    EXPECT_TRUE(budget.failed(at(1.0), "no_path", 3.0));
    EXPECT_TRUE(budget.failed(at(2.2), "no_path", 3.0));
    EXPECT_TRUE(budget.failed(at(3.4), "no_path", 3.0));
    EXPECT_TRUE(budget.exhausted());
    EXPECT_FALSE(budget.failed(at(4.6), "no_path", 3.0));
    EXPECT_FALSE(budget.ready(at(5.0), at(5.0)));
    EXPECT_EQ(budget.failures(), 3);
}

// ===================== ShockDetector =====================

TEST(NavPlanningTest, ShockImpactAndThresholdBoundaries) {
    ShockDetector detector;
    std::vector<ImuSample> window = makeImuWindow(1.0);
    ShockObservation observation = detector.detect(at(1.0), window);
    EXPECT_EQ(observation.event, ShockEvent::None);
    EXPECT_TRUE(observation.quiet);
    EXPECT_TRUE(observation.rangeStable);
    EXPECT_FALSE(observation.turnDetected);
    EXPECT_NEAR(observation.peakAccelMps2, 9.81, 1e-9);
    EXPECT_NEAR(observation.peakSpinRadps, 0.0, 1e-12);
    ASSERT_TRUE(observation.lastSampleStamp.has_value());
    EXPECT_NEAR(observation.lastSampleStamp->seconds(), 1.0, 1e-12);

    // 加速度峰值门 40 m/s²（>=）。
    {
        ShockDetector hit;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{40.0, 0.0, 0.0};
        observation = hit.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::Impact);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
    }
    {
        ShockDetector below;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{39.9, 0.0, 0.0};
        observation = below.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_FALSE(observation.quiet);  // peak >= 15
        EXPECT_FALSE(observation.rangeStable);
    }
    // 角速度门 8 rad/s（>=）；2.5 rad/s 起记录转向，但不等于冲击。
    {
        ShockDetector spinHit;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{8.0, 0.0, 0.0};
        observation = spinHit.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::Impact);
        EXPECT_TRUE(observation.turnDetected);
        EXPECT_TRUE(observation.turnActive);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
    }
    {
        ShockDetector spinBelow;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{7.9, 0.0, 0.0};
        observation = spinBelow.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_TRUE(observation.turnDetected);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
    }
    // 组合门：peak >= 20 且 spin >= 3。
    {
        ShockDetector combo;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{20.0, 0.0, 0.0};
        window.back().gyroRadps = Vec3{3.0, 0.0, 0.0};
        observation = combo.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::Impact);
    }
    {
        ShockDetector comboBelow;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{19.9, 0.0, 0.0};
        window.back().gyroRadps = Vec3{3.0, 0.0, 0.0};
        observation = comboBelow.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    // 回稳门 peak < 15 且 spin < 1.2；测距可用门为滞回放宽阈值。
    {
        ShockDetector quietEdge;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{14.99, 0.0, 0.0};
        observation = quietEdge.detect(at(1.0), window);
        EXPECT_TRUE(observation.quiet);
        EXPECT_TRUE(observation.rangeStable);
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    {
        ShockDetector peakAt15;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{15.0, 0.0, 0.0};
        observation = peakAt15.detect(at(1.0), window);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    {
        // 偏航角速度可超过 quiet 门限（1.2），但横滚/俯仰小 -> 测距仍可用。
        ShockDetector yawScan;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{0.0, 0.0, 1.4};
        observation = yawScan.detect(at(1.0), window);
        EXPECT_FALSE(observation.quiet);
        EXPECT_TRUE(observation.rangeStable);
        EXPECT_FALSE(observation.turnDetected);  // 1.4 rad/s 未达 2.5 转向门
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    {
        // 横滚/俯仰角速度 1.4 -> 超出 0.35 水平门，测距不可用（旧 yaw_scan 对偶测试）。
        ShockDetector rollScan;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{1.4, 0.0, 0.0};
        observation = rollScan.detect(at(1.0), window);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    {
        // spin = 1.2 不满足 quiet（< 1.2），但仍满足 rangeStable 的 spin < 1.8。
        ShockDetector spinAtQuiet;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{0.0, 0.0, 1.2};
        observation = spinAtQuiet.detect(at(1.0), window);
        EXPECT_FALSE(observation.quiet);
        EXPECT_TRUE(observation.rangeStable);
    }
    // 转向边界：spin > 2.5；turnActive 窗口 now - turnAt < 0.18 s。
    {
        ShockDetector turnEdge;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{2.5, 0.0, 0.0};
        observation = turnEdge.detect(at(1.0), window);
        EXPECT_FALSE(observation.turnDetected);
        EXPECT_FALSE(observation.turnActive);
        EXPECT_FALSE(observation.rangeStable);
    }
    {
        ShockDetector turnHit;
        window = makeImuWindow(1.0);
        window.back().gyroRadps = Vec3{2.51, 0.0, 0.0};
        observation = turnHit.detect(at(1.0), window);
        EXPECT_TRUE(observation.turnDetected);
        EXPECT_TRUE(observation.turnActive);
        EXPECT_FALSE(observation.rangeStable);
        const std::vector<ImuSample> empty;
        observation = turnHit.detect(at(1.17), empty);
        EXPECT_TRUE(observation.turnActive);
        observation = turnHit.detect(at(1.18), empty);
        EXPECT_FALSE(observation.turnActive);  // 恰为 0.18 s 不再算近期
    }
    // 旧样本不能重复触发：1.01 时旧窗口 (last=1.0, t-.1] 为空 -> None 且 quiet=false。
    {
        ShockDetector oldSamples;
        window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{-96.0, 0.0, 9.81};
        EXPECT_EQ(oldSamples.detect(at(1.0), window).event, ShockEvent::Impact);
        observation = oldSamples.detect(at(1.01), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
        ASSERT_TRUE(observation.lastSampleStamp.has_value());
        EXPECT_NEAR(observation.lastSampleStamp->seconds(), 1.0, 1e-12);
    }
}

TEST(NavPlanningTest, ShockVibrationWindowAndQuietHold) {
    {
        // 振动：>= 8 样本、跨度 >= 0.045 s、主轴标准差 > 7、符号翻转 >= 5。
        ShockDetector detector;
        std::vector<ImuSample> window = makeImuWindow(1.0, 16, 300.0);
        for (std::size_t i = 0; i < window.size(); ++i) {
            window[i].accelMps2 = Vec3{(i % 2 == 0) ? 10.0 : -10.0, 0.0, 9.81};
        }
        const ShockObservation observation = detector.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::Vibration);
        EXPECT_TRUE(observation.quiet);  // peak ~14 < 15
    }
    {
        // 标准差 6 不足 -> 不报振动；峰值仍安静。
        ShockDetector detector;
        std::vector<ImuSample> window = makeImuWindow(1.0, 16, 300.0);
        for (std::size_t i = 0; i < window.size(); ++i) {
            window[i].accelMps2 = Vec3{(i % 2 == 0) ? 6.0 : -6.0, 0.0, 9.81};
        }
        const ShockObservation observation = detector.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_TRUE(observation.quiet);
    }
    {
        // 时间跨度不足 0.045 s 不判振动（8 样本 @300 Hz = 0.0233 s）。
        ShockDetector detector;
        std::vector<ImuSample> window = makeImuWindow(1.0, 8, 300.0);
        for (std::size_t i = 0; i < window.size(); ++i) {
            window[i].accelMps2 = Vec3{(i % 2 == 0) ? 10.0 : -10.0, 0.0, 9.81};
        }
        const ShockObservation observation = detector.detect(at(1.0), window);
        EXPECT_EQ(observation.event, ShockEvent::None);
    }
    {
        // 回稳窗口：连续 quiet 0.25 s 才 stabilized。
        ShockDetector detector;
        std::vector<ImuSample> window = makeImuWindow(1.0);
        ShockObservation observation = detector.detect(at(1.0), window);
        EXPECT_TRUE(observation.quiet);
        EXPECT_FALSE(observation.stabilized);
        EXPECT_NEAR(observation.quietDurationS, 0.0, 1e-9);
        window = makeImuWindow(1.24);
        observation = detector.detect(at(1.24), window);
        EXPECT_TRUE(observation.quiet);
        EXPECT_FALSE(observation.stabilized);
        EXPECT_NEAR(observation.quietDurationS, 0.24, 1e-9);
        window = makeImuWindow(1.26);
        observation = detector.detect(at(1.26), window);
        EXPECT_TRUE(observation.stabilized);
        EXPECT_NEAR(observation.quietDurationS, 0.26, 1e-9);
    }
    {
        // 不安静样本打断回稳窗口。
        ShockDetector detector;
        std::vector<ImuSample> quiet = makeImuWindow(1.0);
        (void)detector.detect(at(1.0), quiet);
        std::vector<ImuSample> noisy = makeImuWindow(1.2);
        noisy.back().accelMps2 = Vec3{25.0, 0.0, 0.0};  // 非 impact，但破坏 quiet
        ShockObservation observation = detector.detect(at(1.2), noisy);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.stabilized);
        std::vector<ImuSample> again = makeImuWindow(1.26);
        observation = detector.detect(at(1.26), again);
        EXPECT_TRUE(observation.quiet);
        EXPECT_NEAR(observation.quietDurationS, 0.0, 1e-9);
        EXPECT_FALSE(observation.stabilized);
    }
    {
        // 空窗口与非有限 IMU 不得当成安静或冲击。
        ShockDetector detector;
        const std::vector<ImuSample> empty;
        ShockObservation observation = detector.detect(at(1.0), empty);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
        EXPECT_FALSE(observation.lastSampleStamp.has_value());
        std::vector<ImuSample> bad = makeImuWindow(1.0);
        for (ImuSample& sample : bad) {
            sample.accelMps2.x() = std::numeric_limits<double>::quiet_NaN();
        }
        observation = detector.detect(at(1.0), bad);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_FALSE(observation.quiet);
        EXPECT_FALSE(observation.rangeStable);
        EXPECT_FALSE(observation.lastSampleStamp.has_value());
    }
    {
        // reset 清除转向/回稳累计与滑动窗。
        ShockDetector detector;
        std::vector<ImuSample> window = makeImuWindow(1.0);
        window.back().accelMps2 = Vec3{40.0, 0.0, 0.0};
        EXPECT_EQ(detector.detect(at(1.0), window).event, ShockEvent::Impact);
        detector.reset();
        const std::vector<ImuSample> quiet = makeImuWindow(1.1);
        const ShockObservation observation = detector.detect(at(1.1), quiet);
        EXPECT_EQ(observation.event, ShockEvent::None);
        EXPECT_TRUE(observation.quiet);
        EXPECT_FALSE(observation.turnDetected);
        EXPECT_FALSE(observation.turnStamp.has_value());
        EXPECT_FALSE(observation.stabilized);
    }
}

// ===================== RecoverySupervisor =====================

TEST(NavPlanningTest, DockAnchorContract) {
    DockAnchor anchor;
    anchor.centerEnuM = Vec3{1.0, 2.0, 0.1};
    anchor.yawRad = 0.5;
    anchor.dockEnuM = Vec3{0.2, -0.3, 0.15};
    anchor.rangeOffsetFluM = Vec3{0.02, 0.0, 0.05};
    EXPECT_TRUE(validateDockAnchor(anchor).isOk());

    DockAnchor bad = anchor;
    bad.centerEnuM.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(validateDockAnchor(bad).message(), "center");
    bad = anchor;
    bad.dockEnuM.z() = std::numeric_limits<double>::infinity();
    EXPECT_EQ(validateDockAnchor(bad).message(), "dock");
    bad = anchor;
    bad.rangeOffsetFluM.y() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(validateDockAnchor(bad).message(), "rangeOffset");
    bad = anchor;
    bad.yawRad = std::numeric_limits<double>::infinity();
    EXPECT_EQ(validateDockAnchor(bad).message(), "yaw");
    bad = anchor;
    bad.dockEnuM.z() = 0.05;
    bad.centerEnuM.z() = 0.10;
    EXPECT_EQ(validateDockAnchor(bad).message(), "invalid_dock_pose");
}

TEST(NavPlanningTest, RecoveryFullOfflineSequence) {
    RecoverySupervisor supervisor(makeGeometry(false));
    const double slow = supervisor.config().slowSpeedMps;

    RecoveryInput trigger = baseRecoveryInput(1.0, Vec2{2.5, 0.0});
    trigger.vioLost = true;
    RecoveryDecision decision = supervisor.step(trigger);
    EXPECT_EQ(decision.phase, RecoveryPhase::Brake);
    EXPECT_EQ(decision.reason, "vio_lost");
    EXPECT_TRUE(decision.phaseChanged);
    EXPECT_TRUE(decision.requestNavigationReset);
    EXPECT_FALSE(decision.requestReturn);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_NEAR(decision.goal.x(), 2.5, kTol);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::NavigationLost));

    // 制动 0.28 s 后才允许进入 Settle；本 tick 仍为 Brake。
    decision = supervisor.step(baseRecoveryInput(1.1, Vec2{2.5, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Brake);
    decision = supervisor.step(baseRecoveryInput(1.3, Vec2{2.5, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Settle);
    EXPECT_NEAR(decision.allowedSpeedMps, slow, kTol);
    EXPECT_NEAR(decision.goal.x(), 2.5, kTol);

    // Settle 需要 2.25 s 阶段年龄 + 0.40 s 静稳 + 外部 probeReady。
    RecoveryInput ready = baseRecoveryInput(1.4, Vec2{2.5, 0.0});
    ready.probeReady = true;
    decision = supervisor.step(ready);
    EXPECT_EQ(decision.phase, RecoveryPhase::Settle);
    ready = baseRecoveryInput(3.7, Vec2{2.5, 0.0});
    ready.probeReady = true;
    decision = supervisor.step(ready);
    EXPECT_EQ(decision.phase, RecoveryPhase::Probe);
    EXPECT_TRUE(decision.probeActive);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::ProbeStarted));
    EXPECT_NEAR(decision.goal.x(), 2.14, 1e-9);  // hold 2.5 + clamp(home-hold, .36)
    EXPECT_NEAR(decision.allowedSpeedMps, slow, kTol);

    // Probe 内需要外部第二视角/地图证据且阶段年龄 >= 4.9 s。
    RecoveryInput relock = baseRecoveryInput(8.7, Vec2{2.5, 0.0});
    relock.relockEvidenceReady = true;
    decision = supervisor.step(relock);
    EXPECT_EQ(decision.phase, RecoveryPhase::BackEntry);
    EXPECT_NEAR(decision.goal.x(), 2.0, kTol);
    EXPECT_NEAR(decision.allowedSpeedMps, supervisor.config().maxSpeedMps, kTol);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::RelockAccepted, "map_only"));

    // BackEntry 到点且慢速 -> Home；Home 先到进近点再进 finalLeg，末段限速 0.20。
    decision = supervisor.step(baseRecoveryInput(8.8, Vec2{2.0, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Home);
    EXPECT_FALSE(decision.finalLeg);
    EXPECT_NEAR(decision.goal.x(), 0.5, kTol);
    EXPECT_NEAR(decision.allowedSpeedMps, 0.90, kTol);
    decision = supervisor.step(baseRecoveryInput(8.9, Vec2{0.5, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Home);
    EXPECT_TRUE(decision.finalLeg);
    EXPECT_NEAR(decision.goal.x(), 0.0, kTol);
    EXPECT_NEAR(decision.allowedSpeedMps, 0.20, kTol);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::FinalLeg));

    // 落点半径/速度/Tag 新鲜且 finalLeg -> Align；0.45 s 后才允许 Descend。
    decision = supervisor.step(baseRecoveryInput(9.0, Vec2{0.01, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Align);
    EXPECT_NEAR(decision.allowedSpeedMps, slow, kTol);
    decision = supervisor.step(baseRecoveryInput(9.4, Vec2{0.01, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Align);
    decision = supervisor.step(baseRecoveryInput(9.5, Vec2{0.01, 0.0}));
    EXPECT_EQ(decision.phase, RecoveryPhase::Descend);
    EXPECT_NEAR(decision.targetZ, 0.58, kTol);

    // 下降速率 0.17 m/s、地板上方 0.065 m 余量；测距 < 0.055 且落点在半径内 -> Touch。
    decision = supervisor.step(baseRecoveryInput(9.6, Vec2{0.01, 0.0}, Vec2::Zero(), 0.58));
    EXPECT_EQ(decision.phase, RecoveryPhase::Descend);
    EXPECT_NEAR(decision.targetZ, 0.58 - 0.17 * 0.1, kTol);
    RecoveryInput nearGround = baseRecoveryInput(10.1, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03);
    nearGround.rangeToGroundM = 0.05;
    decision = supervisor.step(nearGround);
    EXPECT_EQ(decision.phase, RecoveryPhase::Touch);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::Touchdown));
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_DOUBLE_EQ(decision.targetZ, 0.0);

    // Touch 保持 0.36 s -> Cut；解锁前保持 Cut，上锁 -> Complete。
    decision = supervisor.step(baseRecoveryInput(10.5, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03));
    EXPECT_EQ(decision.phase, RecoveryPhase::Cut);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::Cut));
    RecoveryInput disarmed = baseRecoveryInput(10.6, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03);
    disarmed.armed = false;
    decision = supervisor.step(disarmed);
    EXPECT_EQ(decision.phase, RecoveryPhase::Complete);
    EXPECT_TRUE(decision.phaseChanged);
    EXPECT_FALSE(decision.latched);
    EXPECT_TRUE(supervisor.terminal());
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::Completed));

    // 终态不可重开。
    decision = supervisor.step(baseRecoveryInput(11.0, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03));
    EXPECT_EQ(decision.phase, RecoveryPhase::Complete);
    EXPECT_FALSE(decision.phaseChanged);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
}

TEST(NavPlanningTest, ShockEventLinksToRecoveryWithQuietHoldAndTimeout) {
    RecoverySupervisor supervisor(makeGeometry());
    RecoveryInput impact = baseRecoveryInput(1.0, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    impact.shockImpact = true;
    impact.shockQuiet = true;
    RecoveryDecision decision = supervisor.step(impact);
    EXPECT_EQ(decision.phase, RecoveryPhase::Stabilize);
    EXPECT_EQ(decision.reason, "shock_impact");
    EXPECT_TRUE(decision.requestNavigationReset);
    EXPECT_TRUE(decision.requestReturn);
    EXPECT_DOUBLE_EQ(decision.allowedSpeedMps, 0.0);
    EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::ShockImpact));

    RecoveryInput quiet = baseRecoveryInput(1.1, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    quiet.shockQuiet = true;
    decision = supervisor.step(quiet);
    EXPECT_EQ(decision.phase, RecoveryPhase::Stabilize);
    quiet = baseRecoveryInput(1.36, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    quiet.shockQuiet = true;
    decision = supervisor.step(quiet);
    EXPECT_EQ(decision.phase, RecoveryPhase::Brake);
    EXPECT_EQ(decision.reason, "shock_stabilized");
    EXPECT_NEAR(decision.goal.x(), 2.5, kTol);

    // 冲击后 2 s 内未回稳 -> shock_aiding_timeout 闭锁。
    RecoverySupervisor timeout(makeGeometry());
    RecoveryInput shake = baseRecoveryInput(1.0, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    shake.shockImpact = true;
    shake.shockQuiet = false;
    decision = timeout.step(shake);
    EXPECT_EQ(decision.phase, RecoveryPhase::Stabilize);
    shake = baseRecoveryInput(3.0, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    shake.shockQuiet = false;
    decision = timeout.step(shake);
    EXPECT_EQ(decision.phase, RecoveryPhase::Stabilize);  // 恰为 2 s 仍不超时
    shake = baseRecoveryInput(3.01, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    shake.shockQuiet = false;
    decision = timeout.step(shake);
    EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
    EXPECT_EQ(decision.reason, "shock_aiding_timeout");
    EXPECT_TRUE(decision.latched);
    EXPECT_TRUE(timeout.latched());

    // 回稳期间的流/距样本必须新鲜（<=0.12 s），陈旧会重置回稳计时。
    RecoverySupervisor fresh(makeGeometry());
    RecoveryInput start = baseRecoveryInput(1.0, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    start.shockImpact = true;
    start.shockQuiet = true;
    fresh.step(start);
    RecoveryInput stale = baseRecoveryInput(1.1, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    stale.shockQuiet = true;
    stale.lastFlow = at(0.9);  // age 0.2 > 0.12
    EXPECT_EQ(fresh.step(stale).phase, RecoveryPhase::Stabilize);
    RecoveryInput requiet = baseRecoveryInput(1.2, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    requiet.shockQuiet = true;
    EXPECT_EQ(fresh.step(requiet).phase, RecoveryPhase::Stabilize);
    RecoveryInput still = baseRecoveryInput(1.44, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    still.shockQuiet = true;
    EXPECT_EQ(fresh.step(still).phase, RecoveryPhase::Stabilize);  // quiet 0.24 s < 0.25
    RecoveryInput done = baseRecoveryInput(1.46, Vec2{2.5, 0.0}, Vec2::Zero(), 0.6);
    done.shockQuiet = true;
    EXPECT_EQ(fresh.step(done).phase, RecoveryPhase::Brake);
}

TEST(NavPlanningTest, RecoveryWatchdogsAndTimeRegression) {
    // 制动超时：3 s 内未停稳 -> brake_timeout（恰好 3 s 不超时）。
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput trigger = baseRecoveryInput(1.0, Vec2{2.5, 0.0}, Vec2{0.5, 0.0});
        trigger.vioLost = true;
        EXPECT_EQ(supervisor.step(trigger).phase, RecoveryPhase::Brake);
        EXPECT_EQ(supervisor.step(baseRecoveryInput(4.0, Vec2{2.5, 0.0}, Vec2{0.5, 0.0})).phase,
                  RecoveryPhase::Brake);
        const RecoveryDecision decision =
            supervisor.step(baseRecoveryInput(4.01, Vec2{2.5, 0.0}, Vec2{0.5, 0.0}));
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "brake_timeout");
        EXPECT_TRUE(decision.latched);
    }
    // flow/range 失锁边界：>0.42 s / >0.65 s 才 abort；恰好边界仍允许。
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput trigger = baseRecoveryInput(5.0, Vec2{2.5, 0.0}, Vec2{0.5, 0.0});
        trigger.vioLost = true;
        supervisor.step(trigger);
        RecoveryInput edge = baseRecoveryInput(6.0, Vec2{2.5, 0.0}, Vec2{0.5, 0.0});
        edge.lastFlow = at(5.58);  // age 0.42 s exactly
        EXPECT_EQ(supervisor.step(edge).phase, RecoveryPhase::Brake);
        RecoveryInput lost = baseRecoveryInput(6.001, Vec2{2.5, 0.0}, Vec2{0.5, 0.0});
        lost.lastFlow = at(5.58);  // age 0.421 s
        const RecoveryDecision decision = supervisor.step(lost);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "flow_or_range_lost");
    }
    // 控制权丢失：非 Cut 阶段 armed/offboard 丢失立即 control_lost。
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput trigger = baseRecoveryInput(1.0, Vec2{2.5, 0.0});
        trigger.vioLost = true;
        supervisor.step(trigger);
        RecoveryInput lost = baseRecoveryInput(1.01, Vec2{2.5, 0.0});
        lost.armed = false;
        const RecoveryDecision decision = supervisor.step(lost);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "control_lost");
        EXPECT_TRUE(hasRecoveryEvent(decision, RecoveryEventKind::ControlLost));
    }
    // Settle 无 probeReady 且 8 s 未稳 -> not_stationary。
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput trigger = baseRecoveryInput(1.0, Vec2{2.5, 0.0});
        trigger.vioLost = true;
        supervisor.step(trigger);
        EXPECT_EQ(supervisor.step(baseRecoveryInput(1.3, Vec2{2.5, 0.0})).phase,
                  RecoveryPhase::Settle);
        EXPECT_EQ(supervisor.step(baseRecoveryInput(1.6, Vec2{2.5, 0.0}, Vec2{0.2, 0.0})).phase,
                  RecoveryPhase::Settle);
        const RecoveryDecision decision =
            supervisor.step(baseRecoveryInput(9.31, Vec2{2.5, 0.0}, Vec2{0.2, 0.0}));
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "not_stationary");
    }
    // Probe 12 s 内无重锁证据 -> relock_timeout。
    {
        RecoverySupervisor supervisor(makeGeometry());
        const RecoveryDecision probe = driveToProbe(supervisor);
        ASSERT_EQ(probe.phase, RecoveryPhase::Probe);
        RecoveryInput late = baseRecoveryInput(15.71, Vec2{2.5, 0.0});
        late.relockEvidenceReady = false;
        const RecoveryDecision decision = supervisor.step(late);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "relock_timeout");
    }
    // 时间回退/重复、非有限导航与状态重开保护。
    {
        RecoverySupervisor supervisor(makeGeometry());
        const RecoveryDecision idle = supervisor.step(baseRecoveryInput(1.0, Vec2{2.5, 0.0}));
        EXPECT_EQ(idle.phase, RecoveryPhase::Idle);
        EXPECT_DOUBLE_EQ(idle.allowedSpeedMps, 0.0);
        const RecoveryDecision duplicate =
            supervisor.step(baseRecoveryInput(1.0, Vec2{2.5, 0.0}));
        EXPECT_EQ(duplicate.phase, RecoveryPhase::Abort);
        EXPECT_EQ(duplicate.reason, "time_not_increasing");
        EXPECT_TRUE(supervisor.latched());
    }
    {
        RecoverySupervisor supervisor(makeGeometry());
        EXPECT_EQ(supervisor.step(baseRecoveryInput(1.0, Vec2{2.5, 0.0})).phase, RecoveryPhase::Idle);
        const RecoveryDecision rollback =
            supervisor.step(baseRecoveryInput(0.99, Vec2{2.5, 0.0}));
        EXPECT_EQ(rollback.phase, RecoveryPhase::Abort);
        EXPECT_EQ(rollback.reason, "time_not_increasing");
    }
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput bad = baseRecoveryInput(1.0, Vec2{2.5, 0.0});
        bad.navigation.positionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
        const RecoveryDecision decision = supervisor.step(bad);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "navigation_non_finite");
    }
    {
        RecoverySupervisor supervisor(makeGeometry());
        RecoveryInput input = baseRecoveryInput(1.0, Vec2{2.5, 0.0});
        EXPECT_TRUE(supervisor.beginRecovery(at(1.0), input));
        EXPECT_EQ(supervisor.phase(), RecoveryPhase::Brake);
        EXPECT_FALSE(supervisor.beginRecovery(at(1.1), input));
        const RecoveryDecision decision = supervisor.step(baseRecoveryInput(1.1, Vec2{2.5, 0.0}));
        EXPECT_EQ(decision.phase, RecoveryPhase::Brake);
        EXPECT_EQ(decision.reason, "manual_recovery");
    }
}

TEST(NavPlanningTest, RecoveryReturnAndLandingFailureModes) {
    // 返航 aiding 门是 AND 组：只坏一路不中止，组内全部超时才 return_aiding_lost。
    {
        RecoverySupervisor supervisor(makeGeometry());
        const RecoveryDecision back = driveToBackEntry(supervisor);
        ASSERT_EQ(back.phase, RecoveryPhase::BackEntry);
        RecoveryInput partial = baseRecoveryInput(8.8, Vec2{2.5, 0.0});
        partial.lastFlow = at(8.2);  // flow 超时，但 coupled/fix/tag 仍新鲜
        RecoveryDecision decision = supervisor.step(partial);
        EXPECT_EQ(decision.phase, RecoveryPhase::BackEntry);
        EXPECT_FALSE(decision.abort);
        RecoveryInput lost = baseRecoveryInput(8.9, Vec2{2.5, 0.0});
        lost.lastFlow = at(8.0);
        lost.lastCoupled = at(8.0);
        lost.lastFix = at(8.0);
        lost.lastTag = at(8.0);
        decision = supervisor.step(lost);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "return_aiding_lost");
        EXPECT_TRUE(decision.latched);
    }
    // Home 无 Tag 超过 15 s -> tag_missing。
    {
        RecoverySupervisor supervisor(makeGeometry());
        ASSERT_EQ(driveToHome(supervisor).phase, RecoveryPhase::Home);
        RecoveryInput near = baseRecoveryInput(8.9, Vec2{0.01, 0.0});
        near.lastTag = at(8.0);  // Tag 过期，不满足进近/对准
        RecoveryDecision decision = supervisor.step(near);
        EXPECT_EQ(decision.phase, RecoveryPhase::Home);
        RecoveryInput late = baseRecoveryInput(23.91, Vec2{0.01, 0.0});
        late.lastTag = at(23.0);
        decision = supervisor.step(late);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "tag_missing");
    }
    // Align 6 s 内未满足落点/Tag/速度 -> tag_alignment_timeout。
    {
        RecoverySupervisor supervisor(makeGeometry());
        ASSERT_EQ(driveToAlign(supervisor).phase, RecoveryPhase::Align);
        RecoveryInput late = baseRecoveryInput(15.01, Vec2{0.01, 0.0});
        late.lastTag = at(14.0);
        const RecoveryDecision decision = supervisor.step(late);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "tag_alignment_timeout");
    }
    // Descend 中高于安全高度且 Tag 超时 -> tag_lost。
    {
        RecoverySupervisor supervisor(makeGeometry());
        ASSERT_EQ(driveToDescend(supervisor).phase, RecoveryPhase::Descend);
        RecoveryInput lostTag = baseRecoveryInput(9.6, Vec2{0.01, 0.0}, Vec2::Zero(), 0.50);
        lostTag.lastTag = at(9.0);  // age 0.6 > 0.55；高度 > dockZ + 0.14
        const RecoveryDecision decision = supervisor.step(lostTag);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "tag_lost");
    }
    // Cut 后未自动上锁超过 9 s -> no_auto_disarm（与 Complete 分支区分）。
    {
        RecoverySupervisor supervisor(makeGeometry());
        ASSERT_EQ(driveToTouch(supervisor).phase, RecoveryPhase::Touch);
        EXPECT_EQ(supervisor.step(baseRecoveryInput(10.5, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03)).phase,
                  RecoveryPhase::Cut);
        RecoveryInput armed = baseRecoveryInput(10.6, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03);
        armed.armed = true;
        EXPECT_EQ(supervisor.step(armed).phase, RecoveryPhase::Cut);
        RecoveryInput late = baseRecoveryInput(19.61, Vec2{0.01, 0.0}, Vec2::Zero(), 0.03);
        late.armed = true;
        const RecoveryDecision decision = supervisor.step(late);
        EXPECT_EQ(decision.phase, RecoveryPhase::Abort);
        EXPECT_EQ(decision.reason, "no_auto_disarm");
        EXPECT_TRUE(decision.latched);
    }
}
