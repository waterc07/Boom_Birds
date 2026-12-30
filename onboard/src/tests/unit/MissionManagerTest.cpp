#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/IMissionSource.hpp"
#include "mission/MissionManager.hpp"
#include "mission/MissionSources.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {
namespace {

constexpr double kTakeoffSpeed = 0.31;
constexpr double kTransitSpeed = 0.42;
constexpr double kLandingSpeed = 0.23;
constexpr double kPositionTolerance = 0.10;
constexpr double kSpeedTolerance = 0.15;

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

[[nodiscard]] Waypoint makeWaypoint(double x, double y, double z, double yaw = 0.0,
                                    double hold = 0.0) {
    Waypoint waypoint;
    waypoint.positionEnuM = Vec3{x, y, z};
    waypoint.yawEnuRad = yaw;
    waypoint.holdTimeS = hold;
    return waypoint;
}

[[nodiscard]] MissionDefinition hoverMission() {
    MissionDefinition definition;
    definition.name = "unit_hover";
    definition.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    definition.homeYawEnuRad = 0.25;
    definition.waypoints = {makeWaypoint(0.0, 0.0, 0.8, 0.5, 1.0)};
    definition.positionToleranceM = kPositionTolerance;
    definition.speedToleranceMps = kSpeedTolerance;
    definition.takeoffSpeedMps = kTakeoffSpeed;
    definition.transitSpeedMps = kTransitSpeed;
    definition.landingSpeedMps = kLandingSpeed;
    definition.landAtEnd = true;
    return definition;
}

[[nodiscard]] MissionDefinition transitMission() {
    MissionDefinition definition;
    definition.name = "unit_transit";
    definition.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    definition.homeYawEnuRad = 0.2;
    definition.waypoints = {makeWaypoint(0.0, 0.0, 0.8, 0.1, 0.0),
                            makeWaypoint(1.0, 0.0, 0.8, 0.6, 0.5)};
    definition.positionToleranceM = kPositionTolerance;
    definition.speedToleranceMps = kSpeedTolerance;
    definition.takeoffSpeedMps = kTakeoffSpeed;
    definition.transitSpeedMps = kTransitSpeed;
    definition.landingSpeedMps = kLandingSpeed;
    definition.landAtEnd = true;
    return definition;
}

[[nodiscard]] MissionDefinition secondMission() {
    MissionDefinition definition;
    definition.name = "unit_second";
    definition.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    definition.homeYawEnuRad = -0.4;
    definition.waypoints = {makeWaypoint(2.0, 2.0, 1.0, -1.0, 0.0),
                            makeWaypoint(2.0, 3.0, 1.0, -0.5, 2.0)};
    definition.positionToleranceM = kPositionTolerance;
    definition.speedToleranceMps = kSpeedTolerance;
    definition.takeoffSpeedMps = 0.50;
    definition.transitSpeedMps = 0.60;
    definition.landingSpeedMps = 0.20;
    definition.landAtEnd = true;
    return definition;
}

[[nodiscard]] NavigationState navAt(const Vec3& position,
                                    const Vec3& velocity = Vec3::Zero()) {
    NavigationState state;
    state.positionEnuM = position;
    state.velocityEnuMps = velocity;
    return state;
}

[[nodiscard]] VehicleTelemetry telemetry(bool armed, bool landedKnown = false,
                                         bool landed = false) {
    VehicleTelemetry value;
    value.linkConnected = true;
    value.armed = armed;
    value.landedKnown = landedKnown;
    value.landed = landed;
    value.header.valid = true;
    return value;
}

[[nodiscard]] MissionCommand startCommand(const MissionDefinition& definition) {
    MissionCommand command;
    command.type = MissionCommand::Type::Start;
    command.definition = definition;
    return command;
}

[[nodiscard]] MissionCommand cancelCommand(const std::string& reason = "") {
    MissionCommand command;
    command.type = MissionCommand::Type::Cancel;
    command.reason = reason;
    return command;
}

[[nodiscard]] MissionCommand landCommand(const std::string& reason = "") {
    MissionCommand command;
    command.type = MissionCommand::Type::Land;
    command.reason = reason;
    return command;
}

[[nodiscard]] std::unique_ptr<MissionManager> managerFromConfig(const MissionDefinition& definition) {
    return std::make_unique<MissionManager>(std::make_unique<ConfigMissionSource>(definition));
}

void expectReference(const MissionReference& reference, double nowSeconds, std::uint64_t sequence,
                     const Vec3& target, double yaw, double maxSpeed) {
    EXPECT_TRUE(reference.header.valid);
    EXPECT_EQ(reference.header.sampleTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.receiveTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.publishTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.sequence, sequence);
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.allFinite());
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.isZero(0.0));
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.isZero(0.0));
    EXPECT_NEAR(reference.targetPositionEnuM.x(), target.x(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), target.y(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.z(), target.z(), 1.0e-9);
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
    EXPECT_NEAR(reference.yawEnuRad, yaw, 1.0e-9);
    EXPECT_TRUE(std::isfinite(reference.yawRateRadps));
    EXPECT_NEAR(reference.yawRateRadps, 0.0, 1.0e-12);
    EXPECT_TRUE(reference.yawRequired);
    EXPECT_TRUE(std::isfinite(reference.maxCommandSpeedMps));
    EXPECT_NEAR(reference.maxCommandSpeedMps, maxSpeed, 1.0e-12);
}

void expectNoReference(const MissionReference& reference) {
    EXPECT_FALSE(reference.header.valid);
    // Even an inactive reference must not contain NaN; defaults are finite zeros.
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.allFinite());
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.allFinite());
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
    EXPECT_TRUE(std::isfinite(reference.maxCommandSpeedMps));
}

// ---------------------------------------------------------------------------
// Mission sources
// ---------------------------------------------------------------------------

TEST(MissionSourceTest, ConfigMissionSourceEmitsStartOnlyOnce) {
    ConfigMissionSource source(hoverMission());
    EXPECT_EQ(source.name(), "config");
    EXPECT_EQ(source.status(), MissionSourceState::Ready);
    EXPECT_FALSE(source.reason().empty());

    const auto first = source.poll(at(0.0));
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->type, MissionCommand::Type::Start);
    EXPECT_EQ(first->definition.name, "unit_hover");
    EXPECT_EQ(first->definition.waypoints.size(), 1u);
    EXPECT_FALSE(source.poll(at(0.0)).has_value());
    EXPECT_FALSE(source.poll(at(5.0)).has_value());
    EXPECT_FALSE(source.poll(at(100.0)).has_value());
}

TEST(MissionSourceTest, SimulationMissionSourceSortsByTimeAndKeepsOriginalOrderForTies) {
    std::vector<SimulationMissionSource::TimedCommand> commands;
    const auto add = [&commands](double timeSeconds, MissionCommand::Type type,
                                 const std::string& reason) {
        SimulationMissionSource::TimedCommand timed;
        timed.at = at(timeSeconds);
        timed.command.type = type;
        timed.command.reason = reason;
        timed.command.definition = hoverMission();
        commands.push_back(timed);
    };
    add(2.0, MissionCommand::Type::Cancel, "cancel_at_2");
    add(0.5, MissionCommand::Type::Start, "start_a_at_0_5");
    add(2.0, MissionCommand::Type::Land, "land_at_2");
    add(0.5, MissionCommand::Type::Start, "start_b_at_0_5");
    add(1.0, MissionCommand::Type::Start, "start_at_1");

    SimulationMissionSource source(std::move(commands));
    EXPECT_EQ(source.name(), "simulation");
    EXPECT_EQ(source.status(), MissionSourceState::Ready);
    EXPECT_FALSE(source.poll(at(0.0)).has_value());
    EXPECT_FALSE(source.poll(at(0.49)).has_value());

    const auto first = source.poll(at(0.5));
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->reason, "start_a_at_0_5");
    const auto second = source.poll(at(0.5));
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->reason, "start_b_at_0_5");
    EXPECT_FALSE(source.poll(at(0.5)).has_value());

    const auto third = source.poll(at(1.5));
    ASSERT_TRUE(third.has_value());
    EXPECT_EQ(third->reason, "start_at_1");
    EXPECT_FALSE(source.poll(at(1.5)).has_value());

    const auto fourth = source.poll(at(2.0));
    ASSERT_TRUE(fourth.has_value());
    EXPECT_EQ(fourth->reason, "cancel_at_2");
    EXPECT_EQ(fourth->type, MissionCommand::Type::Cancel);
    const auto fifth = source.poll(at(9.0));
    ASSERT_TRUE(fifth.has_value());
    EXPECT_EQ(fifth->reason, "land_at_2");
    EXPECT_EQ(fifth->type, MissionCommand::Type::Land);
    EXPECT_FALSE(source.poll(at(100.0)).has_value());
}

TEST(MissionSourceTest, DockMissionSourceIsExplicitlyUnavailable) {
    DockMissionSource source;
    EXPECT_EQ(source.name(), "dock");
    EXPECT_EQ(source.status(), MissionSourceState::Unavailable);
    EXPECT_FALSE(source.reason().empty());
    EXPECT_FALSE(source.poll(at(0.0)).has_value());
    EXPECT_FALSE(source.poll(at(100.0)).has_value());
}

TEST(MissionSourceTest, ManagerSurfacesSourceMetadataAndNullSourceIsSafe) {
    MissionManager nullManager(nullptr);
    EXPECT_EQ(nullManager.sourceName(), "none");
    EXPECT_EQ(nullManager.sourceState(), MissionSourceState::NotInitialized);
    EXPECT_FALSE(nullManager.sourceReason().empty());
    expectNoReference(nullManager.update(at(0.0), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(nullManager.state(), MissionState::Idle);

    MissionManager configManager(std::make_unique<ConfigMissionSource>(hoverMission()));
    EXPECT_EQ(configManager.sourceName(), "config");
    EXPECT_EQ(configManager.sourceState(), MissionSourceState::Ready);
    EXPECT_EQ(configManager.sourceReason(), "local config");

    MissionManager dockManager(std::make_unique<DockMissionSource>());
    EXPECT_EQ(dockManager.sourceName(), "dock");
    EXPECT_EQ(dockManager.sourceState(), MissionSourceState::Unavailable);
    expectNoReference(dockManager.update(at(1.0), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(dockManager.state(), MissionState::Idle);
}

// ---------------------------------------------------------------------------
// MissionManager lifecycle
// ---------------------------------------------------------------------------

TEST(MissionManagerTest, HoverLifecycleTakeoffHoldLandingWaitDisarmCompleted) {
    auto manager = managerFromConfig(hoverMission());
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    // t=0: config Start is consumed; Takeoff targets waypoint[0] with the takeoff speed limit.
    auto reference = manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    EXPECT_EQ(manager->missionId(), 1u);
    EXPECT_EQ(manager->lastCommandReason(), "mission_started");
    expectReference(reference, 0.0, 1, waypoint, 0.5, kTakeoffSpeed);

    // Position is inside tolerance but speed is above speed tolerance: not arrived yet.
    reference = manager->update(at(0.5), navAt(waypoint, Vec3{0.0, 0.0, 0.2}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.5, 2, waypoint, 0.5, kTakeoffSpeed);

    // Arrival: position and speed in tolerance -> Hold with hold_since=1.0.
    reference = manager->update(at(1.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 1.0, 3, waypoint, 0.5, kTransitSpeed);

    // Hold must last the full continuous holdTimeS (1.0 s).
    reference = manager->update(at(1.5), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 1.5, 4, waypoint, 0.5, kTransitSpeed);

    // t=2.0: hold complete -> Landing, reference moves to the defined home ground point.
    reference = manager->update(at(2.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 2.0, 5, home, 0.25, kLandingSpeed);

    // Landing waits for telemetry.landedKnown && telemetry.landed.
    reference = manager->update(at(2.5), navAt(home), telemetry(true, true, false), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 2.5, 6, home, 0.25, kLandingSpeed);

    // Touchdown detected -> WaitDisarm (still Active, reference remains valid at home).
    reference = manager->update(at(3.0), navAt(home), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 3.0, 7, home, 0.25, kLandingSpeed);

    // Still armed on the ground: keep waiting.
    reference = manager->update(at(3.5), navAt(home), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 3.5, 8, home, 0.25, kLandingSpeed);

    // Touchdown confirmed and disarmed -> Completed; no reference is emitted after completion.
    reference = manager->update(at(4.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    EXPECT_EQ(manager->phase(), MissionPhase::Completed);
    EXPECT_EQ(manager->missionId(), 1u);
    EXPECT_EQ(manager->reason(), "completed");
    expectNoReference(reference);

    // Terminal mission stays Completed and emits no reference on later cycles.
    reference = manager->update(at(5.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    expectNoReference(reference);
    const MissionStatus status = manager->status();
    EXPECT_EQ(status.state, MissionState::Completed);
    EXPECT_EQ(status.phase, MissionPhase::Completed);
    EXPECT_EQ(status.missionId, 1u);
    EXPECT_EQ(status.reason, "completed");
}

TEST(MissionManagerTest, ArrivalNeedsBothPositionAndSpeedWithinTolerance) {
    MissionDefinition definition = hoverMission();
    definition.waypoints[0].holdTimeS = 0.5;
    auto manager = managerFromConfig(definition);
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);

    manager->update(at(1.0), navAt(waypoint + Vec3{0.11, 0.0, 0.0}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);

    manager->update(at(2.0), navAt(waypoint, Vec3{0.0, 0.16, 0.0}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);

    manager->update(at(3.0), navAt(waypoint + Vec3{0.11, 0.0, 0.0}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);

    // Position just inside tolerance and speed just inside speed tolerance -> arrived.
    const auto reference =
        manager->update(at(4.0), navAt(waypoint + Vec3{0.09, 0.0, 0.0}, Vec3{0.0, 0.14, 0.0}),
                        telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 4.0, 5, waypoint, 0.5, kTransitSpeed);
}

TEST(MissionManagerTest, GuardBlockedFreezesProgressAndHoldsCurrentPosition) {
    auto manager = managerFromConfig(transitMission());
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 firstWaypoint{0.0, 0.0, 0.8};
    const Vec3 secondWaypoint{1.0, 0.0, 0.8};

    // t=0: Start -> Takeoff towards waypoint[0].
    auto reference = manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    expectReference(reference, 0.0, 1, firstWaypoint, 0.1, kTakeoffSpeed);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);

    // t=1.0: reach waypoint[0] (hold 0) -> Transit towards waypoint[1].
    reference = manager->update(at(1.0), navAt(firstWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Transit);
    expectReference(reference, 1.0, 2, secondWaypoint, 0.6, kTransitSpeed);

    // Guard active: progress freezes, reference holds the current navigation position.
    const Vec3 heldPosition{0.4, 0.2, 0.8};
    reference = manager->update(at(1.5), navAt(heldPosition), telemetry(true), true, true);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Transit);
    expectReference(reference, 1.5, 3, heldPosition, 0.6, kTransitSpeed);

    // Even at the target with zero speed, arrival must not advance while guard is blocked.
    reference = manager->update(at(2.0), navAt(secondWaypoint), telemetry(true), true, true);
    EXPECT_EQ(manager->phase(), MissionPhase::Transit);
    expectReference(reference, 2.0, 4, secondWaypoint, 0.6, kTransitSpeed);

    // Guard released: arrival -> Hold with hold_since=2.5.
    reference = manager->update(at(2.5), navAt(secondWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 2.5, 5, secondWaypoint, 0.6, kTransitSpeed);

    // A guard block during Hold restarts the continuous hold timer.
    const Vec3 guardPosition{0.8, 0.1, 0.8};
    reference = manager->update(at(2.7), navAt(guardPosition), telemetry(true), true, true);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 2.7, 6, guardPosition, 0.6, kTransitSpeed);

    // After release the hold timer restarts at 3.2, so the old partial hold does not count.
    reference = manager->update(at(3.2), navAt(guardPosition), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 3.2, 7, secondWaypoint, 0.6, kTransitSpeed);

    reference = manager->update(at(3.6), navAt(secondWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 3.6, 8, secondWaypoint, 0.6, kTransitSpeed);

    reference = manager->update(at(3.8), navAt(secondWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 3.8, 9, home, 0.2, kLandingSpeed);

    // guardBlocked is ignored in Landing: reference remains home, never the current position.
    reference = manager->update(at(4.0), navAt(Vec3{9.0, 9.0, 9.0}), telemetry(true), true, true);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 4.0, 10, home, 0.2, kLandingSpeed);

    // guardBlocked is ignored in WaitDisarm: touchdown still advances to WaitDisarm at home.
    reference = manager->update(at(4.5), navAt(Vec3{9.0, 9.0, 9.0}), telemetry(true, true, true), true, true);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 4.5, 11, home, 0.2, kLandingSpeed);

    // Completed even while guardBlocked is set; terminal reference is invalid.
    reference = manager->update(at(5.0), navAt(Vec3{9.0, 9.0, 9.0}), telemetry(false, true, true), true, true);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    EXPECT_EQ(manager->phase(), MissionPhase::Completed);
    expectNoReference(reference);
}

TEST(MissionManagerTest, SessionInactiveFreezesReferenceAndAllProgress) {
    auto manager = managerFromConfig(hoverMission());
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    // Start is consumed, but sessionActive=false must not advance even when already at the target.
    auto reference = manager->update(at(0.0), navAt(home), telemetry(true), false, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.0, 1, waypoint, 0.5, kTakeoffSpeed);

    reference = manager->update(at(1.0), navAt(waypoint), telemetry(true), false, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 1.0, 2, waypoint, 0.5, kTakeoffSpeed);

    // Session active again: arrival -> Hold with hold_since=2.0.
    reference = manager->update(at(2.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 2.0, 3, waypoint, 0.5, kTransitSpeed);

    // Inactive at 2.8 (which would otherwise complete the 1.0 s hold): timer is reset.
    reference = manager->update(at(2.8), navAt(waypoint), telemetry(true), false, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 2.8, 4, waypoint, 0.5, kTransitSpeed);

    // Active again; the hold restarts at 3.0 and is not complete at 3.9.
    reference = manager->update(at(3.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 3.0, 5, waypoint, 0.5, kTransitSpeed);
    reference = manager->update(at(3.9), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 3.9, 6, waypoint, 0.5, kTransitSpeed);

    reference = manager->update(at(4.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 4.0, 7, home, 0.25, kLandingSpeed);

    // Inactive during Landing: no transition and no unexpected-disarm failure despite armed=false.
    reference = manager->update(at(4.5), navAt(home), telemetry(false, false, false), false, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 4.5, 8, home, 0.25, kLandingSpeed);

    reference = manager->update(at(5.0), navAt(home), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 5.0, 9, home, 0.25, kLandingSpeed);

    reference = manager->update(at(5.5), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    expectNoReference(reference);
}

// ---------------------------------------------------------------------------
// Terminal states, clock, replacement and restart
// ---------------------------------------------------------------------------

TEST(MissionManagerTest, StartIsRejectedWhileActiveAndOldStateDoesNotLeakIntoNewMission) {
    MissionDefinition longHold = hoverMission();
    longHold.waypoints[0].holdTimeS = 10.0;
    auto manager = managerFromConfig(longHold);
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 hoverWaypoint{0.0, 0.0, 0.8};
    const MissionDefinition second = secondMission();
    const Vec3 secondFirst{2.0, 2.0, 1.0};
    const Vec3 secondSecond{2.0, 3.0, 1.0};

    // Mission 1 reaches Hold (holdTimeS=10, so it stays there).
    auto reference = manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    expectReference(reference, 0.0, 1, hoverWaypoint, 0.5, kTakeoffSpeed);
    reference = manager->update(at(1.0), navAt(hoverWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 1.0, 2, hoverWaypoint, 0.5, kTransitSpeed);

    // A new Start during the active mission is rejected and leaves the mission untouched.
    manager->submit(startCommand(second));
    EXPECT_EQ(manager->lastCommandReason(), "mission_already_active");
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    EXPECT_EQ(manager->missionId(), 1u);
    EXPECT_EQ(manager->definition().name, "unit_hover");
    reference = manager->update(at(2.0), navAt(hoverWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 2.0, 3, hoverWaypoint, 0.5, kTransitSpeed);

    // Cancel -> terminal Cancelled; no reference. The consumed config source does not restart it.
    manager->submit(cancelCommand());
    EXPECT_EQ(manager->state(), MissionState::Cancelled);
    EXPECT_EQ(manager->phase(), MissionPhase::Cancelled);
    EXPECT_EQ(manager->reason(), "mission_cancelled");
    EXPECT_EQ(manager->missionId(), 1u);
    EXPECT_EQ(manager->lastCommandReason(), "cancel_command");
    reference = manager->update(at(3.0), navAt(hoverWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Cancelled);
    EXPECT_EQ(manager->phase(), MissionPhase::Cancelled);
    expectNoReference(reference);

    // Start after a terminal state is accepted: missionId increments, phase/index restart fresh.
    manager->submit(startCommand(second));
    EXPECT_EQ(manager->lastCommandReason(), "mission_started");
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    EXPECT_EQ(manager->missionId(), 2u);
    EXPECT_EQ(manager->definition().name, "unit_second");
    reference = manager->update(at(4.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 4.0, 4, secondFirst, -1.0, 0.50);

    // Mission 2 starts at waypoint[0] with its own hold/Timer state; old waypoint index is gone.
    reference = manager->update(at(5.0), navAt(secondFirst), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Transit);
    expectReference(reference, 5.0, 5, secondSecond, -0.5, 0.60);

    reference = manager->update(at(6.0), navAt(secondSecond), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 6.0, 6, secondSecond, -0.5, 0.60);

    // Mission 2 hold_time_s is 2.0: not complete at 7.9, complete at 8.0.
    reference = manager->update(at(7.9), navAt(secondSecond), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 7.9, 7, secondSecond, -0.5, 0.60);
    reference = manager->update(at(8.0), navAt(secondSecond), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 8.0, 8, home, -0.4, 0.20);

    reference = manager->update(at(8.5), navAt(home), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 8.5, 9, home, -0.4, 0.20);
    reference = manager->update(at(9.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    EXPECT_EQ(manager->missionId(), 2u);
    expectNoReference(reference);

    // Restart after Completed: missionId 3, Takeoff (not a leftover Landing/WaitDisarm).
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->lastCommandReason(), "mission_started");
    EXPECT_EQ(manager->missionId(), 3u);
    reference = manager->update(at(10.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 10.0, 10, hoverWaypoint, 0.5, kTakeoffSpeed);

    // fail() from an active mission -> Failed; another Start after Failed is accepted.
    manager->fail("manual_fault");
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->phase(), MissionPhase::Failed);
    EXPECT_EQ(manager->reason(), "manual_fault");
    EXPECT_EQ(manager->missionId(), 3u);
    reference = manager->update(at(10.5), navAt(hoverWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    expectNoReference(reference);

    manager->submit(startCommand(second));
    EXPECT_EQ(manager->missionId(), 4u);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    reference = manager->update(at(10.6), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 10.6, 11, secondFirst, -1.0, 0.50);
}

TEST(MissionManagerTest, CancelTerminalFromIdleAndActiveWithReason) {
    auto manager = std::make_unique<MissionManager>(nullptr);

    // Cancel without a started mission also reaches the terminal Cancelled state.
    manager->submit(cancelCommand("early"));
    EXPECT_EQ(manager->state(), MissionState::Cancelled);
    EXPECT_EQ(manager->phase(), MissionPhase::Cancelled);
    EXPECT_EQ(manager->missionId(), 0u);
    EXPECT_EQ(manager->reason(), "early");
    EXPECT_EQ(manager->lastCommandReason(), "cancel_command");
    expectNoReference(manager->update(at(0.0), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(manager->state(), MissionState::Cancelled);

    // A terminal Cancelled state can still be followed by a new mission.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    EXPECT_EQ(manager->missionId(), 1u);
    auto reference = manager->update(at(0.1), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectReference(reference, 0.1, 1, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);

    manager->submit(cancelCommand("operator_cancel"));
    EXPECT_EQ(manager->state(), MissionState::Cancelled);
    EXPECT_EQ(manager->phase(), MissionPhase::Cancelled);
    EXPECT_EQ(manager->reason(), "operator_cancel");
    EXPECT_EQ(manager->lastCommandReason(), "cancel_command");
    reference = manager->update(at(1.0), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectNoReference(reference);

    // Late Cancel does not rewrite the terminal state.
    manager->submit(cancelCommand("late"));
    EXPECT_EQ(manager->state(), MissionState::Cancelled);
    EXPECT_EQ(manager->reason(), "operator_cancel");
    EXPECT_EQ(manager->lastCommandReason(), "no_active_mission");

    // Restart after Cancelled.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->missionId(), 2u);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    EXPECT_EQ(manager->reason(), "mission_started");
}

TEST(MissionManagerTest, FailIsTerminalStickyAndEmptyReasonDefaultsToFault) {
    auto manager = std::make_unique<MissionManager>(nullptr);
    manager->submit(startCommand(hoverMission()));
    auto reference = manager->update(at(0.0), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectReference(reference, 0.0, 1, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);

    manager->fail("fault_reason");
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->phase(), MissionPhase::Failed);
    EXPECT_EQ(manager->reason(), "fault_reason");
    EXPECT_EQ(manager->missionId(), 1u);

    // Terminal Failed is not overwritten by fail(), Cancel or a late Start rejection.
    manager->fail("second_fault");
    manager->submit(cancelCommand("late_cancel"));
    manager->submit(landCommand());
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->phase(), MissionPhase::Failed);
    EXPECT_EQ(manager->reason(), "fault_reason");
    EXPECT_EQ(manager->lastCommandReason(), "no_active_mission");
    reference = manager->update(at(1.0), navAt(Vec3::Zero()), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    expectNoReference(reference);

    // fail() before any mission latches Failed (missionId stays 0); empty reason becomes "fault".
    MissionManager idleManager(nullptr);
    idleManager.fail("");
    EXPECT_EQ(idleManager.state(), MissionState::Failed);
    EXPECT_EQ(idleManager.phase(), MissionPhase::Failed);
    EXPECT_EQ(idleManager.missionId(), 0u);
    EXPECT_EQ(idleManager.reason(), "fault");
    expectNoReference(idleManager.update(at(0.0), navAt(Vec3::Zero()), telemetry(true), true, false));

    // Failed can be restarted.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->missionId(), 2u);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
}

TEST(MissionManagerTest, NonMonotonicClockFailsActiveMissionAndAllowsRestart) {
    auto manager = managerFromConfig(hoverMission());
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    auto reference = manager->update(at(1.0), navAt(home), telemetry(true), true, false);
    expectReference(reference, 1.0, 1, waypoint, 0.5, kTakeoffSpeed);

    // Equal time is not a rollback.
    reference = manager->update(at(1.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    expectReference(reference, 1.0, 2, waypoint, 0.5, kTakeoffSpeed);

    // Going backwards fails the mission with the required reason.
    reference = manager->update(at(0.5), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->phase(), MissionPhase::Failed);
    EXPECT_EQ(manager->reason(), "clock_non_monotonic");
    EXPECT_EQ(manager->missionId(), 1u);
    expectNoReference(reference);

    // Later valid updates do not clear the terminal failure.
    reference = manager->update(at(2.0), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->reason(), "clock_non_monotonic");
    expectNoReference(reference);
    manager->fail("later_fault");
    EXPECT_EQ(manager->reason(), "clock_non_monotonic");

    // Restart after the clock failure starts missionId 2 with a fresh clock baseline.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->missionId(), 2u);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    reference = manager->update(at(2.1), navAt(home), telemetry(true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 2.1, 3, waypoint, 0.5, kTakeoffSpeed);
}

TEST(MissionManagerTest, IdleClockRollbackFailsWithoutAMission) {
    MissionManager manager(nullptr);
    expectNoReference(manager.update(at(5.0), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(manager.state(), MissionState::Idle);
    expectNoReference(manager.update(at(4.9), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(manager.state(), MissionState::Failed);
    EXPECT_EQ(manager.phase(), MissionPhase::Failed);
    EXPECT_EQ(manager.reason(), "clock_non_monotonic");
    EXPECT_EQ(manager.missionId(), 0u);
    EXPECT_EQ(manager.sourceName(), "none");
}

// ---------------------------------------------------------------------------
// Landing / disarm behavior and land_at_end=false
// ---------------------------------------------------------------------------

TEST(MissionManagerTest, UnexpectedDisarmDuringLandingAndWaitDisarmFails) {
    MissionDefinition quick = hoverMission();
    quick.waypoints[0].holdTimeS = 0.0;
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    auto manager = managerFromConfig(quick);
    manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    auto reference = manager->update(at(1.0), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 1.0, 2, home, 0.25, kLandingSpeed);

    // Disarmed in air / without confirmed touchdown -> Failed("unexpected_disarm").
    reference = manager->update(at(2.0), navAt(waypoint), telemetry(false, true, false), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->phase(), MissionPhase::Failed);
    EXPECT_EQ(manager->reason(), "unexpected_disarm");
    EXPECT_EQ(manager->missionId(), 1u);
    expectNoReference(reference);
    reference = manager->update(at(3.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Failed);
    EXPECT_EQ(manager->reason(), "unexpected_disarm");
    expectNoReference(reference);

    // WaitDisarm: disarmed but touchdown not confirmed -> Failed("unexpected_disarm").
    auto waiting = managerFromConfig(quick);
    waiting->update(at(0.0), navAt(home), telemetry(true), true, false);
    waiting->update(at(1.0), navAt(waypoint), telemetry(true), true, false);
    ASSERT_EQ(waiting->phase(), MissionPhase::Landing);
    reference = waiting->update(at(2.0), navAt(home), telemetry(true, true, true), true, false);
    ASSERT_EQ(waiting->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 2.0, 3, home, 0.25, kLandingSpeed);
    reference = waiting->update(at(3.0), navAt(home), telemetry(false, false, true), true, false);
    EXPECT_EQ(waiting->state(), MissionState::Failed);
    EXPECT_EQ(waiting->reason(), "unexpected_disarm");
    expectNoReference(reference);

    // Landing with armed=false but confirmed touchdown: transition to WaitDisarm, not failure.
    auto disarmedOnGround = managerFromConfig(quick);
    disarmedOnGround->update(at(0.0), navAt(home), telemetry(true), true, false);
    disarmedOnGround->update(at(1.0), navAt(waypoint), telemetry(true), true, false);
    ASSERT_EQ(disarmedOnGround->phase(), MissionPhase::Landing);
    reference = disarmedOnGround->update(at(2.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(disarmedOnGround->state(), MissionState::Active);
    EXPECT_EQ(disarmedOnGround->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 2.0, 3, home, 0.25, kLandingSpeed);
    reference = disarmedOnGround->update(at(3.0), navAt(home), telemetry(false, true, true), true, false);
    EXPECT_EQ(disarmedOnGround->state(), MissionState::Completed);
    EXPECT_EQ(disarmedOnGround->phase(), MissionPhase::Completed);
    expectNoReference(reference);
}

TEST(MissionManagerTest, LandAtEndFalseStaysActiveHoldAndLandCommandEntersLanding) {
    MissionDefinition definition = hoverMission();
    definition.homePositionEnuM = Vec3{0.2, -0.3, 0.0};
    definition.homeYawEnuRad = 0.75;
    definition.waypoints[0].holdTimeS = 0.5;
    definition.landAtEnd = false;
    const Vec3 newHome{0.2, -0.3, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    auto manager = std::make_unique<MissionManager>(nullptr);
    manager->submit(startCommand(definition));
    auto reference = manager->update(at(0.0), navAt(Vec3::Zero()), telemetry(false), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.0, 1, waypoint, 0.5, kTakeoffSpeed);

    reference = manager->update(at(1.0), navAt(waypoint), telemetry(false), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 1.0, 2, waypoint, 0.5, kTransitSpeed);

    // Hold elapses at 1.6: because landAtEnd=false, the mission stays Active/Hold, never Landing.
    reference = manager->update(at(1.6), navAt(waypoint), telemetry(false), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    EXPECT_EQ(manager->reason(), "hold_at_end");
    expectReference(reference, 1.6, 3, waypoint, 0.5, kTransitSpeed);

    reference = manager->update(at(5.0), navAt(waypoint), telemetry(false), true, false);
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Hold);
    expectReference(reference, 5.0, 4, waypoint, 0.5, kTransitSpeed);

    // Land while Active enters Landing immediately; the reference becomes the home ground point.
    manager->submit(landCommand());
    EXPECT_EQ(manager->lastCommandReason(), "land_command");
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    reference = manager->update(at(5.1), navAt(waypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 5.1, 5, newHome, 0.75, kLandingSpeed);

    reference = manager->update(at(5.2), navAt(newHome), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 5.2, 6, newHome, 0.75, kLandingSpeed);
    reference = manager->update(at(5.3), navAt(newHome), telemetry(false, true, true), true, false);
    EXPECT_EQ(manager->state(), MissionState::Completed);
    expectNoReference(reference);

    // Final waypoint with holdTimeS=0 and landAtEnd=false also stays Active/Hold.
    MissionDefinition zeroHold = definition;
    zeroHold.waypoints[0].holdTimeS = 0.0;
    auto zeroManager = std::make_unique<MissionManager>(nullptr);
    zeroManager->submit(startCommand(zeroHold));
    zeroManager->update(at(0.0), navAt(Vec3::Zero()), telemetry(false), true, false);
    reference = zeroManager->update(at(1.0), navAt(waypoint), telemetry(false), true, false);
    EXPECT_EQ(zeroManager->state(), MissionState::Active);
    EXPECT_EQ(zeroManager->phase(), MissionPhase::Hold);
    expectReference(reference, 1.0, 2, waypoint, 0.5, kTransitSpeed);
    reference = zeroManager->update(at(9.0), navAt(waypoint), telemetry(false), true, false);
    EXPECT_EQ(zeroManager->state(), MissionState::Active);
    EXPECT_EQ(zeroManager->phase(), MissionPhase::Hold);
    expectReference(reference, 9.0, 3, waypoint, 0.5, kTransitSpeed);
}

TEST(MissionManagerTest, LandCommandFromTransitEntersLanding) {
    auto manager = managerFromConfig(transitMission());
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 firstWaypoint{0.0, 0.0, 0.8};

    manager->update(at(0.0), navAt(home), telemetry(true), true, false);
    manager->update(at(1.0), navAt(firstWaypoint), telemetry(true), true, false);
    ASSERT_EQ(manager->phase(), MissionPhase::Transit);

    manager->submit(landCommand("operator_land"));
    EXPECT_EQ(manager->lastCommandReason(), "land_command");
    EXPECT_EQ(manager->state(), MissionState::Active);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    auto reference = manager->update(at(1.1), navAt(firstWaypoint), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    expectReference(reference, 1.1, 3, home, 0.2, kLandingSpeed);

    // A Land command while already landing is ignored and does not reset the phase.
    manager->submit(landCommand("again"));
    EXPECT_EQ(manager->lastCommandReason(), "already_landing");
    EXPECT_EQ(manager->phase(), MissionPhase::Landing);
    reference = manager->update(at(1.2), navAt(home), telemetry(true, true, true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::WaitDisarm);
    expectReference(reference, 1.2, 4, home, 0.2, kLandingSpeed);
}

// ---------------------------------------------------------------------------
// Defensive validation, finite outputs, reset
// ---------------------------------------------------------------------------

TEST(MissionManagerTest, InvalidDefinitionsAreRejectedAndReferencesStayFinite) {
    auto manager = std::make_unique<MissionManager>(nullptr);
    const auto expectRejected = [&manager](const MissionDefinition& bad, const std::string& label) {
        manager->submit(startCommand(bad));
        EXPECT_EQ(manager->state(), MissionState::Idle) << label;
        EXPECT_EQ(manager->phase(), MissionPhase::Idle) << label;
        EXPECT_EQ(manager->missionId(), 0u) << label;
        EXPECT_EQ(manager->lastCommandReason().rfind("invalid_mission_definition", 0), 0u) << label;
        expectNoReference(manager->update(at(0.1), navAt(Vec3::Zero()), telemetry(true), true, false));
    };

    MissionDefinition bad = hoverMission();
    bad.waypoints.clear();
    expectRejected(bad, "empty waypoints");
    bad = hoverMission();
    bad.waypoints[0].positionEnuM = Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.8};
    expectRejected(bad, "NaN waypoint");
    bad = hoverMission();
    bad.homePositionEnuM = Vec3{0.0, std::numeric_limits<double>::infinity(), 0.0};
    expectRejected(bad, "infinite home");
    bad = hoverMission();
    bad.positionToleranceM = 0.0;
    expectRejected(bad, "zero position tolerance");
    bad = hoverMission();
    bad.speedToleranceMps = -0.1;
    expectRejected(bad, "negative speed tolerance");
    bad = hoverMission();
    bad.takeoffSpeedMps = std::numeric_limits<double>::quiet_NaN();
    expectRejected(bad, "NaN takeoff speed");
    bad = hoverMission();
    bad.waypoints[0].holdTimeS = -1.0;
    expectRejected(bad, "negative hold time");

    // A valid Start still works after rejected Starts.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->missionId(), 1u);
    EXPECT_EQ(manager->state(), MissionState::Active);
    auto reference = manager->update(at(0.2), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectReference(reference, 0.2, 1, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);

    // Non-finite navigation data must never leak into the reference or trigger false arrival.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    reference = manager->update(at(0.3), navAt(Vec3{nan, nan, nan}, Vec3{nan, 0.0, 0.0}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.3, 2, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);

    // Guard hold with non-finite navigation position falls back to the finite phase target.
    reference = manager->update(at(0.4), navAt(Vec3{nan, nan, nan}), telemetry(true), true, true);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.4, 3, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);

    // Arrival with finite position but non-finite velocity is not accepted.
    reference = manager->update(at(0.5), navAt(Vec3{0.0, 0.0, 0.8}, Vec3{nan, 0.0, 0.0}), telemetry(true), true, false);
    EXPECT_EQ(manager->phase(), MissionPhase::Takeoff);
    expectReference(reference, 0.5, 4, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);
}

TEST(MissionManagerTest, ResetClearsMissionIdSequenceAndState) {
    auto manager = std::make_unique<MissionManager>(nullptr);
    manager->submit(startCommand(hoverMission()));
    auto reference = manager->update(at(0.0), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectReference(reference, 0.0, 1, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);
    EXPECT_EQ(manager->missionId(), 1u);

    manager->reset();
    EXPECT_EQ(manager->state(), MissionState::Idle);
    EXPECT_EQ(manager->phase(), MissionPhase::Idle);
    EXPECT_EQ(manager->missionId(), 0u);
    EXPECT_TRUE(manager->reason().empty());
    EXPECT_TRUE(manager->lastCommandReason().empty());
    EXPECT_TRUE(manager->definition().name.empty());
    const MissionStatus status = manager->status();
    EXPECT_EQ(status.state, MissionState::Idle);
    EXPECT_EQ(status.phase, MissionPhase::Idle);
    EXPECT_EQ(status.missionId, 0u);
    expectNoReference(manager->update(at(0.1), navAt(Vec3::Zero()), telemetry(true), true, false));
    EXPECT_EQ(manager->state(), MissionState::Idle);

    // After reset, Start works again from missionId 1 and reference sequence 1.
    manager->submit(startCommand(hoverMission()));
    EXPECT_EQ(manager->missionId(), 1u);
    reference = manager->update(at(0.2), navAt(Vec3::Zero()), telemetry(true), true, false);
    expectReference(reference, 0.2, 1, Vec3{0.0, 0.0, 0.8}, 0.5, kTakeoffSpeed);
}

}  // namespace
}  // namespace boomBirds
