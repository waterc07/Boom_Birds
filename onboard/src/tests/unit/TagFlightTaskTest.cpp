#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionTypes.hpp"
#include "mission/tasks/TagFlightTask.hpp"
#include "mission/tasks/TagTaskMath.hpp"

namespace boomBirds {
namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

[[nodiscard]] std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

[[nodiscard]] std::optional<MissionDefinition> loadTagMission(const std::string& name) {
    const std::filesystem::path root = onboardRoot();
    if (root.empty()) {
        return std::nullopt;
    }
    const std::filesystem::path path = root / "config/missions" / (name + ".yaml");
    if (!std::filesystem::exists(path)) {
        return std::nullopt;
    }
    return loadMissionDefinition(path);
}

[[nodiscard]] bool hasAction(const TagTaskOutput& output, TagTaskAction action) {
    return std::find(output.actions.begin(), output.actions.end(), action) != output.actions.end();
}

[[nodiscard]] bool hasPhase(const std::vector<TagTaskPhase>& phases, TagTaskPhase phase) {
    return std::find(phases.begin(), phases.end(), phase) != phases.end();
}

[[nodiscard]] double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

struct Harness {
    TagFlightTask task;
    double t{0.0};
    Vec3 origin;
    Vec3 tag;
    Vec3 position;
    Vec3 velocity{Vec3::Zero()};
    double yaw{0.0};
    double groundZ{0.0};
    bool armed{false};
    bool offboard{false};
    bool nativeLand{false};
    TagLandedState landed{TagLandedState::Ground};
    bool autoArm{true};
    bool followReference{true};
    bool supplyTag{true};
    bool fixIdentityValid{true};
    bool fixRangeValid{true};
    bool fixGroundValid{true};
    std::string fixIdentity{"ID7"};
    double fixStampOffset{0.0};
    std::optional<Vec3> fixTargetOverride;
    std::uint64_t inputSessionId{1};
    double flightStartedAt{-1.0};
    std::vector<TagTaskPhase> phases;
    std::vector<TagTaskAction> actionsSeen;
    int landCount{0};
    int disarmCount{0};
    TagTaskOutput last;
    bool started{false};

    Harness(MissionDefinition mission, Vec3 originIn, Vec3 tagIn, TagTaskRuntimeConfig runtime = {})
        : task(mission, runtime), origin(originIn), tag(tagIn), position(originIn),
          groundZ(originIn.z()) {
        started = task.start(at(0.0), 1);
    }

    [[nodiscard]] RuntimeTime now() const { return at(t); }

    [[nodiscard]] TagTaskInput makeInput() const {
        TagTaskInput input;
        input.now = now();
        input.sessionId = inputSessionId;
        input.connected = true;
        input.armed = armed;
        input.landedKnown = true;
        input.landed = landed;
        input.modeDetail = nativeLand ? "auto:land" : (offboard ? "offboard" : "manual");
        input.alignmentValid = true;
        input.sensorsReady = true;
        input.sending = true;
        input.statusAgeS = 0.0;
        input.poseAgeS = 0.0;
        input.navigationValid = true;
        input.yawValid = true;
        input.positionEnuM = position;
        input.velocityEnuMps = velocity;
        input.yawEnuRad = yaw;
        input.bootEpochKnown = true;
        input.bootEpoch = 0;
        input.landingInputsReady = true;
        input.obstacleClear = true;
        if (supplyTag) {
            const double height = position.z() - groundZ;
            if (height > 0.0 && (position.head<2>() - tag.head<2>()).norm() < 0.3) {
                TagLandingFixInput fix;
                fix.stamp = at(t + fixStampOffset);
                fix.targetEnuM = fixTargetOverride.value_or(tag);
                fix.targetEnuM.z() = groundZ;
                fix.heightM = height;
                fix.source = TagFixSource::Tag;
                fix.yawValid = true;
                fix.identityValid = fixIdentityValid;
                fix.rangeValid = fixRangeValid;
                fix.groundValid = fixGroundValid;
                fix.boardIdentity = fixIdentity;
                input.tagFix = fix;
            }
        }
        return input;
    }

    TagTaskOutput step(double dt) {
        t += dt;
        TagTaskOutput output = task.update(makeInput());
        last = output;
        if (phases.empty() || phases.back() != output.phase) {
            phases.push_back(output.phase);
        }
        bool becameNative = false;
        for (TagTaskAction action : output.actions) {
            actionsSeen.push_back(action);
            switch (action) {
                case TagTaskAction::Arm:
                    if (flightStartedAt < 0.0) {
                        flightStartedAt = t;
                    }
                    if (autoArm) {
                        armed = true;
                        landed = TagLandedState::Air;
                    }
                    break;
                case TagTaskAction::Offboard:
                    offboard = true;
                    break;
                case TagTaskAction::Land:
                    becameNative = true;
                    ++landCount;
                    break;
                case TagTaskAction::Disarm:
                    armed = false;
                    ++disarmCount;
                    break;
                default:
                    break;
            }
        }
        if (becameNative) {
            nativeLand = true;
            offboard = false;
        }
        if (nativeLand && !becameNative) {
            position.z() = std::max(groundZ, position.z() - 0.2 * dt);
            if (position.z() <= groundZ + 0.025) {
                landed = TagLandedState::Ground;
                velocity = Vec3::Zero();
                position.z() = groundZ;
            } else {
                landed = TagLandedState::Air;
                velocity = Vec3{0.0, 0.0, -0.2};
            }
        } else if (!nativeLand && followReference && hasAction(output, TagTaskAction::HoldSetpoint) &&
                   output.reference.header.valid) {
            position = output.reference.targetPositionEnuM;
            velocity = output.reference.targetVelocityEnuMps;
            yaw = output.reference.yawEnuRad;
            if (armed) {
                landed = TagLandedState::Air;
            }
        }
        return output;
    }

    TagTaskOutput runUntil(const std::function<bool(const TagTaskOutput&)>& predicate,
                           double dt = 0.02, int maxSteps = 4000) {
        TagTaskOutput output;
        for (int index = 0; index < maxSteps && !task.stopped(); ++index) {
            output = step(dt);
            if (predicate(output)) {
                return output;
            }
        }
        return output;
    }

    void runToTerminal(double dt = 0.02, int maxSteps = 5000) {
        for (int index = 0; index < maxSteps && !task.stopped(); ++index) {
            (void)step(dt);
        }
    }
};

[[nodiscard]] TagTaskRuntimeConfig routeRuntime() {
    TagTaskRuntimeConfig runtime;
    runtime.flightBudgetS = 60.0;
    runtime.landingReserveS = 14.0;
    return runtime;
}

// ---------------------------------------------------------------------------
// 纯数学 helper 与配置迁移
// ---------------------------------------------------------------------------

TEST(TagFlightTaskTest, MathHelpersMatchLegacyProfiles) {
    const double vmax = 0.3;
    const double amax = 0.3;
    for (double distance : {0.01, 0.8, 1.0, kPi}) {
        const double duration = tagTask::trapezoidDuration(distance, vmax, amax);
        ASSERT_GT(duration, 0.0);
        const int samples = 1000;
        double previousS = -1.0;
        for (int index = 0; index <= samples; ++index) {
            const double elapsed = duration * static_cast<double>(index) / samples;
            const tagTask::ProfileSample sample = tagTask::trapezoidSegment(elapsed, distance, vmax, amax);
            EXPECT_GE(sample.s, previousS);
            previousS = sample.s;
            EXPECT_GE(sample.s, 0.0);
            EXPECT_LE(sample.s, 1.0 + 1.0e-12);
            EXPECT_LE(std::abs(sample.ds * distance), vmax + 1.0e-9);
            EXPECT_LE(std::abs(sample.dds * distance), amax + 1.0e-9);
        }
        EXPECT_NEAR(tagTask::trapezoidSegment(0.0, distance, vmax, amax).s, 0.0, 1.0e-12);
        const tagTask::ProfileSample end = tagTask::trapezoidSegment(duration, distance, vmax, amax);
        EXPECT_NEAR(end.s, 1.0, 1.0e-12);
        EXPECT_NEAR(end.ds, 0.0, 1.0e-12);
    }
    EXPECT_DOUBLE_EQ(tagTask::trapezoidDuration(0.0, vmax, amax), 0.02);
    EXPECT_DOUBLE_EQ(tagTask::trapezoidSegment(0.5, 0.0, vmax, amax).s, 1.0);

    const tagTask::ProfileSample start = tagTask::smoothSegment(0.0, 2.0);
    EXPECT_NEAR(start.s, 0.0, 1.0e-12);
    EXPECT_NEAR(start.ds, 0.0, 1.0e-12);
    const tagTask::ProfileSample end = tagTask::smoothSegment(2.0, 2.0);
    EXPECT_NEAR(end.s, 1.0, 1.0e-12);
    EXPECT_NEAR(end.ds, 0.0, 1.0e-12);
    EXPECT_NEAR(end.dds, 0.0, 1.0e-12);

    EXPECT_EQ(tagTask::consecutiveSamples(std::nullopt, 0, 1.0, 0.15), 1);
    EXPECT_EQ(tagTask::consecutiveSamples(1.0, 1, 1.05, 0.15), 2);
    EXPECT_EQ(tagTask::consecutiveSamples(1.0, 2, 1.05, 0.15), 3);
    EXPECT_EQ(tagTask::consecutiveSamples(1.0, 2, 1.0, 0.15), 1);
    EXPECT_EQ(tagTask::consecutiveSamples(1.0, 2, 1.2, 0.15), 1);
}

TEST(TagFlightTaskTest, ConsumesMigratedMissionTaskPackAndRejectsInvalidConfig) {
    const std::optional<MissionDefinition> takeoff = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(takeoff.has_value());
    const TagTaskConfig config = TagFlightTask::buildConfig(*takeoff);
    EXPECT_DOUBLE_EQ(config.heightM, 0.8);
    EXPECT_DOUBLE_EQ(config.positionToleranceM, 0.08);
    EXPECT_DOUBLE_EQ(config.stableSpeedMps, 0.08);
    EXPECT_DOUBLE_EQ(config.takeoffSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(config.maxSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(config.landingSpeedMps, 0.15);
    EXPECT_DOUBLE_EQ(config.limits.maxAccelerationMps2, 0.3);
    EXPECT_DOUBLE_EQ(config.limits.stageTimeoutS, 8.0);
    EXPECT_DOUBLE_EQ(config.tag.acquireTimeoutS, 3.0);
    EXPECT_DOUBLE_EQ(config.tag.lossTimeoutS, 0.5);
    EXPECT_DOUBLE_EQ(config.landing.finalLandHeightM, 0.35);
    ASSERT_EQ(config.steps.size(), 2U);
    EXPECT_EQ(config.steps[0].action, MissionStepAction::Hold);
    EXPECT_TRUE(config.steps[0].requireTag);
    EXPECT_EQ(config.steps[1].action, MissionStepAction::Land);

    MissionDefinition missing = *takeoff;
    missing.task.reset();
    EXPECT_THROW((void)TagFlightTask::buildConfig(missing), std::invalid_argument);

    MissionDefinition noLand = *takeoff;
    noLand.task->steps.pop_back();
    EXPECT_THROW((void)TagFlightTask::buildConfig(noLand), std::invalid_argument);

    MissionDefinition tooFar = *takeoff;
    tooFar.task->steps[0].action = MissionStepAction::Waypoint;
    tooFar.task->steps[0].forwardM = 5.0;
    tooFar.task->steps[0].leftM = 0.0;
    tooFar.task->steps[0].durationS = 0.0;
    tooFar.task->steps[0].requireTag = false;
    EXPECT_THROW((void)TagFlightTask::buildConfig(tooFar), std::invalid_argument);

    const std::optional<MissionDefinition> turn = loadTagMission("tag_return_turn");
    ASSERT_TRUE(turn.has_value());
    TagTaskRuntimeConfig tight = routeRuntime();
    tight.flightBudgetS = 30.0;
    EXPECT_THROW((void)TagFlightTask::buildConfig(*turn, tight), std::invalid_argument);
    MissionDefinition impossible = *turn;
    impossible.transitSpeedMps = 0.01;
    impossible.takeoffSpeedMps = 0.01;
    EXPECT_THROW((void)TagFlightTask::buildConfig(impossible, routeRuntime()), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 完整路线：hold/move/turn/land、Tag 捕获/对准/下降/原生 Land/接地 disarm
// ---------------------------------------------------------------------------

TEST(TagFlightTaskTest, CompletesAllMigratedTagRoutesInTakeoffFrame) {
    for (const char* nameC : {"tag_takeoff_land", "tag_return_turn", "tag_forward_land"}) {
        const std::string name = nameC;
        const std::optional<MissionDefinition> mission = loadTagMission(name);
        ASSERT_TRUE(mission.has_value()) << name;
        for (double yaw : {0.0, kPi / 2.0, 2.8}) {
            SCOPED_TRACE(name + " yaw=" + std::to_string(yaw));
            const Vec3 origin{2.0, -3.0, 0.4};
            Vec3 tag = origin;
            if (name == "tag_forward_land") {
                tag += Vec3{std::cos(yaw), std::sin(yaw), 0.0};
            }
            Harness harness(*mission, origin, tag, routeRuntime());
            ASSERT_TRUE(harness.started);
            harness.yaw = yaw;
            harness.runToTerminal();
            EXPECT_EQ(harness.task.state(), TagTaskState::Complete)
                << "reason=" << harness.task.reason() << " phase=" << harness.task.phaseName() << " t=" << harness.t;
            EXPECT_EQ(harness.task.sessionState(), TagSessionState::Complete);
            EXPECT_EQ(harness.task.sessionReason(), "landed_disarmed");
            EXPECT_TRUE(harness.task.goalReached());
            EXPECT_EQ(harness.landCount, 1);
            EXPECT_EQ(harness.disarmCount, 1);
            EXPECT_LT(harness.t, 60.0);
            double maxZ = -1.0;
            for (const TagTaskPhase phase : harness.phases) {
                (void)phase;
            }
            EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Hold));
            EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::TagAcquire));
            EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::TagDescend));
            EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Px4FinalLand));
            maxZ = harness.origin.z() + 0.8;
            EXPECT_NEAR(harness.position.z(), 0.4, 0.06);
            EXPECT_NEAR(harness.position.x(), tag.x(), 0.03);
            EXPECT_NEAR(harness.position.y(), tag.y(), 0.03);
            if (name == "tag_return_turn") {
                EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Move));
                EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Turn));
                EXPECT_NEAR(wrap(harness.yaw - (yaw + kPi)), 0.0, 0.01);
            } else if (name == "tag_forward_land") {
                EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Move));
                EXPECT_FALSE(hasPhase(harness.phases, TagTaskPhase::Turn));
                EXPECT_NEAR(wrap(harness.yaw - yaw), 0.0, 0.01);
            } else {
                EXPECT_NEAR(wrap(harness.yaw - yaw), 0.0, 0.01);
            }
            const TagTaskOutput after = harness.task.update(harness.makeInput());
            EXPECT_TRUE(after.actions.empty());
            EXPECT_FALSE(after.reference.header.valid);
            (void)maxZ;
        }
    }
}

TEST(TagFlightTaskTest, HoldRequireTagFailureTimesOutWithoutCompletion) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.supplyTag = false;
    harness.runToTerminal();
    EXPECT_EQ(harness.task.state(), TagTaskState::FaultLatched);
    EXPECT_EQ(harness.task.reason(), "task_stage_timeout");
    EXPECT_FALSE(harness.task.goalReached());
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_GT(harness.landCount, 0);
    EXPECT_TRUE(hasAction(harness.last, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(harness.last, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, TagAcquireTimeoutLatchesAndRequestsLand) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput acquiredPhase = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    ASSERT_EQ(acquiredPhase.phase, TagTaskPhase::TagAcquire);
    harness.supplyTag = false;
    const TagTaskOutput failed = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::FaultLatched;
    });
    EXPECT_EQ(failed.reason, "task_tag_acquire_timeout");
    EXPECT_EQ(harness.task.sessionState(), TagSessionState::FaultLatched);
    EXPECT_EQ(harness.task.sessionReason(), "task_tag_acquire_timeout");
    EXPECT_FALSE(harness.task.goalReached());
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, TagLossDuringDescentStopsDescentAndRequestsLand) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput descending = harness.runUntil([](const TagTaskOutput& output) {
        return output.phase == TagTaskPhase::TagDescend;
    });
    ASSERT_EQ(descending.phase, TagTaskPhase::TagDescend);
    ASSERT_TRUE(descending.goalReached);
    harness.supplyTag = false;
    const TagTaskOutput failed = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::FaultLatched;
    });
    EXPECT_EQ(failed.reason, "task_tag_lost");
    EXPECT_EQ(harness.task.sessionState(), TagSessionState::FaultLatched);
    EXPECT_EQ(harness.task.sessionReason(), "task_tag_lost");
    EXPECT_TRUE(harness.task.goalReached());
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, TagAlignmentNonConvergenceTimesOut) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    // 目标偏移 0.20 m 在 max_tag_correction_m=0.30 内，但保持机体位置不动，无法满足 align_m=0.05。
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.20, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput acquiredPhase = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    ASSERT_EQ(acquiredPhase.phase, TagTaskPhase::TagAcquire);
    harness.followReference = false;
    const TagTaskOutput failed = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::FaultLatched;
    });
    EXPECT_EQ(failed.reason, "task_tag_alignment_timeout");
    EXPECT_FALSE(harness.task.goalReached());
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
}

TEST(TagFlightTaskTest, TagOutsideLandingAreaLatchesImmediately) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput acquiredPhase = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    ASSERT_EQ(acquiredPhase.phase, TagTaskPhase::TagAcquire);
    harness.fixTargetOverride = Vec3{0.8, 0.0, 0.0};
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "task_tag_outside_landing_area");
    EXPECT_FALSE(harness.task.goalReached());
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, ContinuousFinalDescentHandsOffAtReducedFinalHeight) {
    std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    mission->task->limits.continuousFinalDescent = true;
    mission->task->landing.finalLandHeightM = 0.16;
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput handoff = harness.runUntil([](const TagTaskOutput& output) {
        return output.nativeLandStarted;
    });
    ASSERT_TRUE(handoff.nativeLandStarted);
    EXPECT_EQ(handoff.phase, TagTaskPhase::Px4FinalLand);
    EXPECT_TRUE(hasAction(handoff, TagTaskAction::Land));
    EXPECT_TRUE(hasAction(handoff, TagTaskAction::Cancel));
    EXPECT_TRUE(hasAction(handoff, TagTaskAction::DisablePlanner));
    EXPECT_FALSE(hasAction(handoff, TagTaskAction::Disarm));
    harness.runToTerminal();
    EXPECT_EQ(harness.task.state(), TagTaskState::Complete);
    EXPECT_EQ(harness.task.sessionState(), TagSessionState::Complete);
    EXPECT_EQ(harness.landCount, 1);
    EXPECT_EQ(harness.disarmCount, 1);
}

TEST(TagFlightTaskTest, NativeFinalLandWaitsForGroundConfirmThenDisarm) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput handoff = harness.runUntil([](const TagTaskOutput& output) {
        return output.nativeLandStarted;
    });
    ASSERT_TRUE(handoff.nativeLandStarted);
    // 进入 PX4 原生 Land 后，先保持 Air，不得在未接地时请求 disarm/Complete。
    harness.followReference = false;
    bool sawDisarm = false;
    for (int index = 0; index < 400 && !harness.task.stopped(); ++index) {
        const TagTaskOutput output = harness.step(0.02);
        if (hasAction(output, TagTaskAction::Disarm)) {
            sawDisarm = true;
            EXPECT_EQ(harness.landed, TagLandedState::Ground);
            EXPECT_NE(harness.task.state(), TagTaskState::Complete);
        }
    }
    EXPECT_TRUE(sawDisarm);
    EXPECT_EQ(harness.task.state(), TagTaskState::Complete);
    EXPECT_EQ(harness.task.sessionReason(), "landed_disarmed");
    EXPECT_EQ(harness.disarmCount, 1);
}

// ---------------------------------------------------------------------------
// 观测/时间/状态门控与负例
// ---------------------------------------------------------------------------

TEST(TagFlightTaskTest, InvalidTagObservationNeverCapturesHold) {
    enum class Case { Stale, Future, Identity, Range, Ground };
    for (Case testCase : {Case::Stale, Case::Future, Case::Identity, Case::Range, Case::Ground}) {
        SCOPED_TRACE(static_cast<int>(testCase));
        const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
        ASSERT_TRUE(mission.has_value());
        TagTaskRuntimeConfig runtime = routeRuntime();
        runtime.expectedBoardIdentity = "ID7";
        Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, runtime);
        const TagTaskOutput hold = harness.runUntil([](const TagTaskOutput& output) {
            return output.state == TagTaskState::Executing && output.phase == TagTaskPhase::Hold;
        });
        ASSERT_EQ(hold.phase, TagTaskPhase::Hold);
        switch (testCase) {
            case Case::Stale: harness.fixStampOffset = -0.20; break;
            case Case::Future: harness.fixStampOffset = 0.05; break;
            case Case::Identity: harness.fixIdentity = "OTHER"; break;
            case Case::Range: harness.fixRangeValid = false; break;
            case Case::Ground: harness.fixGroundValid = false; break;
        }
        const TagTaskOutput failed = harness.step(8.3);
        EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
        EXPECT_EQ(failed.reason, "task_stage_timeout");
        EXPECT_FALSE(harness.task.goalReached());
        EXPECT_EQ(harness.disarmCount, 0);
        EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
        EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
    }
}

TEST(TagFlightTaskTest, ClockResetAndSessionMismatchLatch) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    {
        TagFlightTask task(*mission, routeRuntime());
        ASSERT_TRUE(task.start(at(1.0), 1));
        TagTaskInput input;
        input.now = at(1.0);
        input.sessionId = 1;
        input.modeDetail = "manual";
        input.armed = false;
        input.landed = TagLandedState::Ground;
        const TagTaskOutput accepted = task.update(input);
        EXPECT_EQ(accepted.state, TagTaskState::HoldReady);
        input.now = at(0.99);
        const TagTaskOutput bad = task.update(input);
        EXPECT_EQ(bad.state, TagTaskState::FaultLatched);
        EXPECT_EQ(bad.reason, "clock_reset");
        EXPECT_EQ(bad.sessionReason, "clock_reset");
        EXPECT_TRUE(hasAction(bad, TagTaskAction::DisablePlanner));
        EXPECT_TRUE(hasAction(bad, TagTaskAction::Cancel));
    }
    {
        Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
        harness.runUntil([](const TagTaskOutput& output) {
            return output.state == TagTaskState::Executing;
        });
        harness.inputSessionId = 99;
        const TagTaskOutput bad = harness.step(0.02);
        EXPECT_EQ(bad.state, TagTaskState::FaultLatched);
        EXPECT_EQ(bad.reason, "session_changed");
        EXPECT_EQ(harness.task.sessionReason(), "session_changed");
        EXPECT_TRUE(hasAction(bad, TagTaskAction::Land));
    }
}

TEST(TagFlightTaskTest, StatusTimeoutLatchesTelemetryStall) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Executing && output.sessionActive;
    });
    TagTaskInput input = harness.makeInput();
    input.statusAgeS = 1.2;  // 旧 Tag session 镜像 status_timeout=1 s（父为 3 s）
    input.now = at(harness.t + 0.02);
    const TagTaskOutput failed = harness.task.update(input);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "status_missing");
    EXPECT_EQ(failed.sessionReason, "telemetry_stall");
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, ManualModeLatchDoesNotRequestLand) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Executing && output.sessionActive;
    });
    harness.offboard = false;  // next observation modeDetail=manual
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "manual_mode");
    EXPECT_EQ(failed.sessionReason, "offboard_lost");
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, UnexpectedDisarmDuringFlightLatchesWithoutDisarmAction) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Executing && output.sessionActive;
    });
    harness.armed = false;
    harness.landed = TagLandedState::Air;
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "landed_or_disarmed");
    EXPECT_EQ(failed.sessionReason, "unexpected_disarm");
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, LandedDuringCaptureIsNotCompletion) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    harness.armed = true;
    harness.landed = TagLandedState::Ground;
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "landing_before_px4_land");
    EXPECT_FALSE(harness.task.goalReached());
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, NativeFinalDisarmBeforeGroundDoesNotComplete) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput handoff = harness.runUntil([](const TagTaskOutput& output) {
        return output.nativeLandStarted;
    });
    ASSERT_TRUE(handoff.nativeLandStarted);
    harness.armed = false;
    harness.landed = TagLandedState::Air;
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_NE(harness.task.state(), TagTaskState::Complete);
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
}

TEST(TagFlightTaskTest, NativeFinalDisarmWithoutGroundConfirmLatchesLandingUnconfirmed) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    const TagTaskOutput handoff = harness.runUntil([](const TagTaskOutput& output) {
        return output.nativeLandStarted;
    });
    ASSERT_TRUE(handoff.nativeLandStarted);
    harness.followReference = false;
    for (int index = 0; index < 400 && harness.landed != TagLandedState::Ground; ++index) {
        (void)harness.step(0.02);
    }
    ASSERT_EQ(harness.landed, TagLandedState::Ground);
    // 再走一拍让 session 镜像看到接地并进入 WAIT_DISARM；此时尚未到 1 s disarm 确认。
    (void)harness.step(0.02);
    ASSERT_EQ(harness.task.sessionState(), TagSessionState::WaitDisarm);
    harness.armed = false;
    harness.landed = TagLandedState::Air;
    const TagTaskOutput failed = harness.step(0.02);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.sessionReason, "landing_unconfirmed");
    EXPECT_EQ(failed.reason, "landed_or_disarmed");
    EXPECT_EQ(harness.disarmCount, 0);
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_NE(harness.task.state(), TagTaskState::Complete);
}

TEST(TagFlightTaskTest, PrecheckUnexpectedArmingAndArmTimeoutLatch) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    {
        TagFlightTask task(*mission, routeRuntime());
        ASSERT_TRUE(task.start(at(0.0), 1));
        TagTaskInput input;
        input.now = at(0.02);
        input.sessionId = 1;
        input.modeDetail = "manual";
        input.armed = true;
        input.landed = TagLandedState::Air;
        input.positionEnuM = Vec3{0.0, 0.0, 0.0};
        const TagTaskOutput failed = task.update(input);
        EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
        EXPECT_EQ(failed.reason, "unexpected_arming");
        EXPECT_FALSE(hasAction(failed, TagTaskAction::Land));
        EXPECT_FALSE(hasAction(failed, TagTaskAction::Arm));
    }
    {
        Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
        harness.autoArm = false;
        const TagTaskOutput armedRequest = harness.runUntil([](const TagTaskOutput& output) {
            return hasAction(output, TagTaskAction::Arm);
        });
        ASSERT_TRUE(hasAction(armedRequest, TagTaskAction::Arm));
        EXPECT_EQ(armedRequest.state, TagTaskState::Takeoff);
        const TagTaskOutput failed = harness.runUntil([](const TagTaskOutput& output) {
            return output.state == TagTaskState::FaultLatched;
        });
        EXPECT_EQ(failed.reason, "arming_not_confirmed");
        EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
        EXPECT_EQ(harness.armed, false);
    }
}

TEST(TagFlightTaskTest, BudgetUsesNativeLandInsteadOfUntaggedDescent) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    TagTaskRuntimeConfig runtime;  // 旧默认 45/14：flightStarted 后 31 s 进入预算
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, runtime);
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Executing && output.sessionActive;
    });
    ASSERT_GT(harness.flightStartedAt, 0.0);
    harness.t = harness.flightStartedAt + 31.0;
    const TagTaskOutput failed = harness.step(0.0);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "mission_time_budget");
    EXPECT_EQ(harness.task.sessionReason(), "task_land_requested");
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_TRUE(hasAction(failed, TagTaskAction::DisablePlanner));
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Cancel));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::HoldSetpoint));
    EXPECT_FALSE(failed.reference.header.valid);
    EXPECT_EQ(harness.disarmCount, 0);
}

TEST(TagFlightTaskTest, LandingOwnsDeadlineAfterRouteBudgetUntilCaptureAndReserve) {
    // 复现旧 test_capture_may_cross_route_deadline_without_early_descent：
    // 旧 AttitudeLifecycle.tick 在 LANDING 时先 return _landingActions，路线预算
    // (flight_budget - landing_reserve) 不得让 TAG_ACQUIRE 提前下降或提前闭锁；
    // 捕获成功也不重置进入 LANDING 时的 landing_reserve 起点。
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    TagTaskRuntimeConfig runtime;  // 旧默认 45/14；这里缩短总预算使路线预算在进入降落之后到期
    // 需满足：进入 LANDING 后、tag_acquire_timeout(3 s) 前跨过路线预算（旧 airborneTask
    // 用 flightStarted=-29 人工把预算起点挪到已过期，此处用真实时间线复现同一关系）。
    runtime.flightBudgetS = 22.0;
    runtime.landingReserveS = 14.0;
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, runtime);
    // hold 步 require_tag=true：进入降落前保持 Tag 可见；进入 LANDING 后再撤掉观测，
    // 以复现旧 airborneTask()/tickClear 中 TAG_ACQUIRE 无 fix 的等待阶段。
    const TagTaskOutput landing = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    ASSERT_EQ(landing.state, TagTaskState::Landing);
    ASSERT_EQ(landing.phase, TagTaskPhase::TagAcquire);
    ASSERT_GT(harness.flightStartedAt, 0.0);
    const double enteredAt = harness.t;
    const double routeDeadlineAt =
        harness.flightStartedAt + runtime.flightBudgetS - runtime.landingReserveS;
    ASSERT_GT(routeDeadlineAt, enteredAt);
    ASSERT_LT(routeDeadlineAt + 0.1, enteredAt + harness.task.config().tag.acquireTimeoutS);
    ASSERT_LT(routeDeadlineAt, enteredAt + runtime.landingReserveS);
    const double holdZ = landing.reference.targetPositionEnuM.z();
    harness.supplyTag = false;

    // 越过路线预算但仍处于 TAG_ACQUIRE：必须保持降落保持点，不得请求 Land/Disarm。
    const TagTaskOutput crossed = harness.step(routeDeadlineAt - harness.t + 0.1);
    EXPECT_EQ(crossed.state, TagTaskState::Landing);
    EXPECT_EQ(crossed.phase, TagTaskPhase::TagAcquire);
    EXPECT_TRUE(crossed.reason.empty());
    EXPECT_TRUE(hasAction(crossed, TagTaskAction::HoldSetpoint));
    EXPECT_FALSE(hasAction(crossed, TagTaskAction::Land));
    EXPECT_NEAR(crossed.reference.targetPositionEnuM.z(), holdZ, 1.0e-9);
    EXPECT_EQ(harness.landCount, 0);
    ASSERT_LT(harness.t, enteredAt + runtime.landingReserveS);

    // 捕获与对准可以跨过路线预算；进入 TAG_DESCEND 而非 mission_time_budget。
    harness.supplyTag = true;
    const TagTaskOutput descending = harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagDescend;
    });
    ASSERT_EQ(descending.state, TagTaskState::Landing);
    ASSERT_EQ(descending.phase, TagTaskPhase::TagDescend);
    EXPECT_GT(harness.t, routeDeadlineAt);
    EXPECT_TRUE(descending.reason.empty());
    EXPECT_FALSE(hasAction(descending, TagTaskAction::Land));
    EXPECT_EQ(harness.landCount, 0);
    ASSERT_LT(harness.t, enteredAt + runtime.landingReserveS);

    // 捕获成功不重置 landing_reserve：到 entered+reserve 即 landing_timeout + Land。
    harness.supplyTag = false;
    harness.followReference = false;
    const TagTaskOutput timeout =
        harness.step(enteredAt + runtime.landingReserveS + 0.1 - harness.t);
    EXPECT_EQ(timeout.state, TagTaskState::FaultLatched);
    EXPECT_EQ(timeout.reason, "landing_timeout");
    EXPECT_TRUE(hasAction(timeout, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(timeout, TagTaskAction::Disarm));
    EXPECT_EQ(harness.landCount, 1);
}

TEST(TagFlightTaskTest, LandingReserveTimeoutLatches) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    TagTaskRuntimeConfig runtime = routeRuntime();
    runtime.landingReserveS = 1.0;
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, runtime);
    harness.runUntil([](const TagTaskOutput& output) {
        return output.state == TagTaskState::Landing && output.phase == TagTaskPhase::TagAcquire;
    });
    harness.supplyTag = false;
    const TagTaskOutput failed = harness.step(1.2);
    EXPECT_EQ(failed.state, TagTaskState::FaultLatched);
    EXPECT_EQ(failed.reason, "landing_timeout");
    EXPECT_TRUE(hasAction(failed, TagTaskAction::Land));
    EXPECT_FALSE(hasAction(failed, TagTaskAction::Disarm));
}

TEST(TagFlightTaskTest, RequestLandAndCancelProduceExpectedActions) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    {
        Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
        harness.runUntil([](const TagTaskOutput& output) {
            return output.state == TagTaskState::Executing && output.sessionActive;
        });
        const TagTaskOutput landed = harness.task.requestLand(at(harness.t));
        EXPECT_EQ(landed.state, TagTaskState::FaultLatched);
        EXPECT_EQ(landed.reason, "task_land_requested");
        EXPECT_EQ(harness.task.sessionReason(), "task_land_requested");
        EXPECT_TRUE(hasAction(landed, TagTaskAction::DisablePlanner));
        EXPECT_TRUE(hasAction(landed, TagTaskAction::Cancel));
        EXPECT_TRUE(hasAction(landed, TagTaskAction::Land));
        EXPECT_FALSE(hasAction(landed, TagTaskAction::HoldSetpoint));
        EXPECT_FALSE(hasAction(landed, TagTaskAction::Disarm));
        EXPECT_FALSE(landed.reference.header.valid);
        const TagTaskOutput repeated = harness.task.requestLand(at(harness.t + 0.02));
        EXPECT_TRUE(repeated.actions.empty());
    }
    {
        Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
        harness.runUntil([](const TagTaskOutput& output) {
            return output.state == TagTaskState::Executing && output.sessionActive;
        });
        const TagTaskOutput cancelled = harness.task.requestCancel(at(harness.t));
        EXPECT_EQ(cancelled.state, TagTaskState::FaultLatched);
        EXPECT_EQ(cancelled.reason, "manual_cancel");
        EXPECT_EQ(harness.task.sessionReason(), "manual_cancel");
        EXPECT_TRUE(hasAction(cancelled, TagTaskAction::Land));
        EXPECT_FALSE(hasAction(cancelled, TagTaskAction::Disarm));
    }
}

TEST(TagFlightTaskTest, RestartOnlyAfterCompleteAndNotAfterFault) {
    const std::optional<MissionDefinition> mission = loadTagMission("tag_takeoff_land");
    ASSERT_TRUE(mission.has_value());
    Harness harness(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    harness.runToTerminal();
    ASSERT_EQ(harness.task.state(), TagTaskState::Complete);
    EXPECT_TRUE(harness.task.start(at(harness.t + 1.0), 2));
    EXPECT_EQ(harness.task.state(), TagTaskState::Precheck);
    EXPECT_EQ(harness.task.sessionState(), TagSessionState::Waiting);
    EXPECT_EQ(harness.task.stageIndex(), -1);
    // Fault 后同一实例不可重新 start，旧会话/旧能力闭锁不自动恢复。
    Harness failing(*mission, Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}, routeRuntime());
    failing.supplyTag = false;
    failing.runToTerminal();
    ASSERT_EQ(failing.task.state(), TagTaskState::FaultLatched);
    EXPECT_FALSE(failing.task.start(at(failing.t + 1.0), 2));
    EXPECT_EQ(failing.task.state(), TagTaskState::FaultLatched);
}

TEST(TagFlightTaskTest, WaypointStepUsesTakeoffFrameOffsets) {
    std::optional<MissionDefinition> mission = loadTagMission("tag_forward_land");
    ASSERT_TRUE(mission.has_value());
    MissionStep hold;
    hold.action = MissionStepAction::Hold;
    hold.durationS = 0.2;
    hold.requireTag = false;
    MissionStep waypoint;
    waypoint.action = MissionStepAction::Waypoint;
    waypoint.forwardM = 0.6;
    waypoint.leftM = 0.25;
    MissionStep land;
    land.action = MissionStepAction::Land;
    mission->task->steps = {hold, waypoint, land};
    const double initialYaw = 0.4;
    const Vec3 origin{0.0, 0.0, 0.0};
    const Vec3 tag = origin + Vec3{0.6 * std::cos(initialYaw) - 0.25 * std::sin(initialYaw),
                                   0.6 * std::sin(initialYaw) + 0.25 * std::cos(initialYaw), 0.0};
    Harness harness(*mission, origin, tag, routeRuntime());
    harness.yaw = initialYaw;
    harness.runToTerminal();
    EXPECT_EQ(harness.task.state(), TagTaskState::Complete);
    EXPECT_TRUE(hasPhase(harness.phases, TagTaskPhase::Move));
    EXPECT_NEAR(harness.position.x(), tag.x(), 0.03);
    EXPECT_NEAR(harness.position.y(), tag.y(), 0.03);
    EXPECT_EQ(harness.landCount, 1);
    EXPECT_EQ(harness.disarmCount, 1);
}

}  // namespace
}  // namespace boomBirds
