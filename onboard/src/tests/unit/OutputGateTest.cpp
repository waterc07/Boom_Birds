#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "flight/OutputGate.hpp"
#include "tests/support/FakeCommandSink.hpp"

using namespace boomBirds;
using boomBirds::test::FakeCommandSink;

namespace {
int failures = 0;

#define CHECK(condition)                                                                     \
    do {                                                                                     \
        if (!(condition)) {                                                                  \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: " #condition "\n";   \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                             \
    do {                                                                                     \
        const double a_ = static_cast<double>(actual);                                        \
        const double e_ = static_cast<double>(expected);                                      \
        if (!(std::abs(a_ - e_) <= (tolerance))) {                                            \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK_NEAR failed: " #actual       \
                      << "=" << a_ << " expected " << e_ << "\n";                            \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

#define CHECK_NEAR_ZERO(actual) CHECK_NEAR((actual), 0.0, 1e-12)

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

config::OutputGateConfig makeConfig(
    config::OutputAuthorization authorization = config::OutputAuthorization::DryRun,
    bool hardwareVerified = false) {
    config::OutputGateConfig config;
    config.authorization = authorization;
    config.hardwareVerified = hardwareVerified;
    config.maxCommandAge = milliseconds(60);
    config.futureTolerance = milliseconds(30);
    config.maxTelemetryAge = milliseconds(150);
    config.maxNavigationAge = milliseconds(150);
    config.minPrestream = seconds(2.0);
    config.requirePrestream = true;
    config.requireOffboardReadback = true;
    config.expectedProducerId = 1;
    return config;
}

SinkCapabilities recordingCaps() {
    return SinkCapabilities{SinkKind::Recording, true, false, true};
}

VelocityCommand makePrestream(double stamp, std::uint64_t sequence, std::uint64_t sessionId,
                              double validForSeconds = 0.1) {
    VelocityCommand command;
    command.header.valid = true;
    command.header.sampleTime = at(stamp);
    command.header.sequence = sequence;
    command.header.sessionId = sessionId;
    command.producerId = 1;
    command.yawRequired = true;
    command.purpose = CommandPurpose::Prestream;
    command.validUntil = at(stamp + validForSeconds);
    return command;
}

VelocityCommand makeFlight(double stamp, std::uint64_t sequence, std::uint64_t sessionId,
                           double validForSeconds = 0.1) {
    VelocityCommand command = makePrestream(stamp, sequence, sessionId, validForSeconds);
    command.purpose = CommandPurpose::Flight;
    command.velocityEnuMps = Vec3{0.1, 0.0, 0.0};
    return command;
}

VehicleTelemetry makeTelemetry(double stamp, bool armed = false, bool offboard = false,
                               bool landedKnown = true, bool landed = true, bool link = true,
                               std::uint64_t epoch = 0, std::uint64_t px4RestartEpoch = 0,
                               std::uint64_t frameResetEpoch = 0) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = at(stamp);
    telemetry.header.epoch = epoch;
    telemetry.linkConnected = link;
    telemetry.armed = armed;
    telemetry.offboard = offboard;
    telemetry.landedKnown = landedKnown;
    telemetry.landed = landed;
    telemetry.px4RestartEpoch = px4RestartEpoch;
    telemetry.frameResetEpoch = frameResetEpoch;
    return telemetry;
}

NavigationState makeNavigation(double stamp, std::uint64_t epoch = 0) {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = at(stamp);
    navigation.header.epoch = epoch;
    return navigation;
}

struct StandardGate {
    std::shared_ptr<FakeCommandSink> sink;
    OutputGate gate;
    FlightSession session;
    StandardGate(config::OutputGateConfig config, std::uint64_t sessionId, SinkCapabilities caps)
        : sink(std::make_shared<FakeCommandSink>("fake-command-sink", caps)),
          gate(config, sink),
          session(sessionId) {}
    explicit StandardGate(config::OutputGateConfig config)
        : StandardGate(config, 42, recordingCaps()) {}
    StandardGate() : StandardGate(makeConfig()) {}
};

bool sendPrestreamOk(StandardGate& fixture, double stamp, std::uint64_t sequence) {
    const VelocityCommand command = makePrestream(stamp, sequence, fixture.session.sessionId());
    if (fixture.gate.accept(command, fixture.session, at(stamp)).kind != OutputDecisionKind::Accepted) {
        return false;
    }
    return fixture.gate
               .transmit(makeTelemetry(stamp), makeNavigation(stamp), fixture.session, at(stamp))
               .kind == OutputDecisionKind::Sent;
}

void checkRejected(const OutputDecision& decision, const std::string& expectedReason, int line) {
    if (decision.kind != OutputDecisionKind::Rejected) {
        std::cerr << "line " << line << " expected Rejected, got kind "
                  << static_cast<int>(decision.kind) << "\n";
        ++failures;
    }
    if (!decision.latched) {
        std::cerr << "line " << line << " expected latched=true\n";
        ++failures;
    }
    if (decision.reason != expectedReason) {
        std::cerr << "line " << line << " expected reason " << expectedReason << ", got "
                  << decision.reason << "\n";
        ++failures;
    }
}

#define CHECK_REJECTED(decision, expectedReason)                                         \
    do {                                                                                  \
        checkRejected((decision), (expectedReason), __LINE__);                            \
    } while (false)

void testAcceptAndOverwrite() {
    {
        StandardGate fixture;
        CHECK(fixture.gate.sinkName() == "fake-command-sink");
        CHECK(fixture.gate.acceptedCount() == 0);
        CHECK(fixture.gate.sentCount() == 0);
        CHECK(fixture.gate.rejectedCount() == 0);
        CHECK(fixture.gate.overwrittenCount() == 0);
        const OutputDecision first =
            fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0));
        CHECK(first.kind == OutputDecisionKind::Accepted);
        CHECK(!first.latched);
        const OutputDecision second =
            fixture.gate.accept(makePrestream(1.0, 2, 42), fixture.session, at(1.0));
        CHECK(second.kind == OutputDecisionKind::Accepted);
        CHECK(fixture.gate.acceptedCount() == 2);
        CHECK(fixture.gate.overwrittenCount() == 1);
        const OutputDecision third =
            fixture.gate.accept(makePrestream(1.0, 3, 42), fixture.session, at(1.0));
        CHECK(third.kind == OutputDecisionKind::Accepted);
        CHECK(fixture.gate.acceptedCount() == 3);
        CHECK(fixture.gate.overwrittenCount() == 2);
        const OutputDecision sent = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                          fixture.session, at(1.0));
        CHECK(sent.kind == OutputDecisionKind::Sent);
        CHECK(!sent.latched);
        CHECK(fixture.gate.sentCount() == 1);
        CHECK(fixture.gate.rejectedCount() == 0);
        const std::vector<VelocityCommand> recorded = fixture.sink->sentCommands();
        CHECK(recorded.size() == 1);
        CHECK(!recorded.empty() && recorded.front().header.sequence == 3);
        // Only the newest command is sent; the overwritten candidates are never replayed.
        const OutputDecision idle = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                          fixture.session, at(1.0));
        CHECK(idle.kind == OutputDecisionKind::Idle);
        CHECK(fixture.gate.sentCount() == 1);
        CHECK(fixture.sink->sendCalls() == 1);
        CHECK(fixture.sink->closeCalls() == 0);
    }
    {
        // No pending command -> Idle, no send, no latch.
        StandardGate fixture;
        const OutputDecision idle = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                          fixture.session, at(1.0));
        CHECK(idle.kind == OutputDecisionKind::Idle);
        CHECK(!idle.latched);
        CHECK(!fixture.gate.stopped());
        CHECK(fixture.sink->sendCalls() == 0);
    }
}

void testAcceptLightweightChecks() {
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.header.valid = false;
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)),
                       "command_invalid_header");
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.rejectedCount() == 1);
    }
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.producerId = 2;
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)), "producer_mismatch");
    }
    {
        StandardGate fixture;
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 43), fixture.session, at(1.0)),
                       "session_mismatch");
    }
    {
        StandardGate fixture;
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.061)),
                       "command_stale");
    }
    {
        StandardGate fixture;
        const OutputDecision boundary =
            fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.06));
        CHECK(boundary.kind == OutputDecisionKind::Accepted);  // exactly maxCommandAge
    }
    {
        StandardGate fixture;
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.031, 1, 42), fixture.session, at(1.0)),
                       "command_timestamp_future");
    }
    {
        StandardGate fixture;
        const OutputDecision boundary =
            fixture.gate.accept(makePrestream(1.03, 1, 42), fixture.session, at(1.0));
        CHECK(boundary.kind == OutputDecisionKind::Accepted);  // exactly futureTolerance
    }
    {
        StandardGate fixture;
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42, 0.0), fixture.session, at(1.0)),
                       "command_expired");
    }
    {
        StandardGate fixture;
        const OutputDecision boundary = fixture.gate.accept(
            makePrestream(1.0, 1, 42, 0.001), fixture.session, at(1.0));
        CHECK(boundary.kind == OutputDecisionKind::Accepted);
    }
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 5, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 5, 42), fixture.session, at(1.0)),
                       "sequence_not_increasing");
    }
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 5, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 4, 42), fixture.session, at(1.0)),
                       "sequence_not_increasing");
    }
    {
        StandardGate fixture;
        SinkCapabilities noYaw = recordingCaps();
        noYaw.supportsYaw = false;
        fixture.sink->setCapabilities(noYaw);
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)),
                       "yaw_unsupported");
    }
    {
        StandardGate fixture;
        SinkCapabilities noYaw = recordingCaps();
        noYaw.supportsYaw = false;
        fixture.sink->setCapabilities(noYaw);
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.yawRequired = false;
        CHECK(fixture.gate.accept(command, fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
    }
    {
        StandardGate fixture;
        SinkCapabilities noPrestream = recordingCaps();
        noPrestream.supportsPrestream = false;
        fixture.sink->setCapabilities(noPrestream);
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)),
                       "prestream_unsupported");
    }
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.velocityEnuMps = Vec3{0.01, 0.0, 0.0};
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)),
                       "prestream_nonzero_command");
    }
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.accelerationEnuMps2 = Vec3{0.0, 0.01, 0.0};
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)),
                       "prestream_nonzero_command");
    }
    {
        StandardGate fixture;
        fixture.session.observeControl(true, true, false, false);
        CHECK(fixture.session.active());
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)),
                       "prestream_requires_waiting");
    }
    {
        StandardGate fixture;
        CHECK_REJECTED(fixture.gate.accept(makeFlight(1.0, 1, 42), fixture.session, at(1.0)),
                       "flight_requires_active");
    }
    {
        StandardGate fixture;
        fixture.session.observeControl(true, true, false, false);
        CHECK(fixture.gate.accept(makeFlight(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
    }
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.purpose = static_cast<CommandPurpose>(9);
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)),
                       "unknown_command_purpose");
    }
    {
        StandardGate fixture;
        VelocityCommand command = makeFlight(1.0, 1, 42);
        command.velocityEnuMps = Vec3{std::nan(""), 0.0, 0.0};
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)), "command_non_finite");
    }
    {
        StandardGate fixture;
        VelocityCommand command = makePrestream(1.0, 1, 42);
        command.vioToPx4YawOffsetRad = std::nan("");
        CHECK_REJECTED(fixture.gate.accept(command, fixture.session, at(1.0)), "command_non_finite");
    }
    {
        StandardGate fixture;
        fixture.session.fail("mission_abort");
        CHECK(fixture.session.stopped());
        CHECK_REJECTED(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)),
                       "session_terminal");
    }
}

void testWaitingPrestreamPrerequisites() {
    struct Case {
        const char* name;
        std::function<void(VehicleTelemetry&, double)> mutate;
    };
    const std::vector<Case> cases = {
        {"telemetry_stale", [](VehicleTelemetry& t, double now) { t.header.sampleTime = at(now - 0.2); }},
        {"telemetry_invalid", [](VehicleTelemetry& t, double) { t.header.valid = false; }},
        {"telemetry_future", [](VehicleTelemetry& t, double now) { t.header.sampleTime = at(now + 0.001); }},
        {"link_disconnected", [](VehicleTelemetry& t, double) { t.linkConnected = false; }},
        {"unexpected_armed", [](VehicleTelemetry& t, double) { t.armed = true; }},
        {"offboard_active", [](VehicleTelemetry& t, double) { t.offboard = true; }},
        {"not_landed", [](VehicleTelemetry& t, double) { t.landed = false; }},
        {"landed_unknown", [](VehicleTelemetry& t, double) { t.landedKnown = false; }},
    };
    for (const Case& item : cases) {
        StandardGate fixture;
        const double now = 1.0;
        CHECK(fixture.gate.accept(makePrestream(now, 1, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        VehicleTelemetry telemetry = makeTelemetry(now);
        item.mutate(telemetry, now);
        const OutputDecision waiting = fixture.gate.transmit(telemetry, makeNavigation(now),
                                                              fixture.session, at(now));
        if (waiting.kind != OutputDecisionKind::Waiting) {
            std::cerr << "case " << item.name << ": expected Waiting, got "
                      << static_cast<int>(waiting.kind) << " reason=" << waiting.reason << "\n";
        }
        CHECK(waiting.kind == OutputDecisionKind::Waiting);
        CHECK(!waiting.latched);
        CHECK(!waiting.reason.empty());
        CHECK(!fixture.gate.stopped());
        CHECK(fixture.gate.sentCount() == 0);
        CHECK(fixture.gate.rejectedCount() == 0);
        CHECK(fixture.sink->sendCalls() == 0);
        // Waiting consumes the candidate; a second transmit without accept is Idle.
        CHECK(fixture.gate
                  .transmit(telemetry, makeNavigation(now), fixture.session, at(now))
                  .kind == OutputDecisionKind::Idle);
        // Once prerequisites hold, a fresh candidate is sent and prestream starts.
        CHECK(fixture.gate.accept(makePrestream(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision sent = fixture.gate.transmit(makeTelemetry(now), makeNavigation(now),
                                                          fixture.session, at(now));
        CHECK(sent.kind == OutputDecisionKind::Sent);
        CHECK(fixture.gate.sentCount() == 1);
        CHECK(fixture.sink->sentCommands().size() == 1);
    }
}

void testWaitingDoesNotRecordPrestreamStart() {
    StandardGate fixture;
    // At t=0 telemetry is not grounded (armed): Waiting must not record prestream start.
    CHECK(fixture.gate.accept(makePrestream(0.0, 1, 42), fixture.session, at(0.0)).kind ==
          OutputDecisionKind::Accepted);
    const OutputDecision waiting = fixture.gate.transmit(makeTelemetry(0.0, true, false, false, false),
                                                          makeNavigation(0.0), fixture.session, at(0.0));
    CHECK(waiting.kind == OutputDecisionKind::Waiting);
    CHECK(fixture.gate.sentCount() == 0);
    // Actual first send at t=0.05 must be the one used for the prestream timer.
    CHECK(sendPrestreamOk(fixture, 0.05, 2));
    fixture.session.observeControl(true, true, false, false);
    CHECK(fixture.session.active());
    // Flight sample time 2.049 is 1.999 s after the actual start (0.05), though 2.049 s after t=0.0.
    const double now = 2.049;
    CHECK(fixture.gate.accept(makeFlight(now, 3, 42), fixture.session, at(now)).kind ==
          OutputDecisionKind::Accepted);
    const OutputDecision rejected = fixture.gate.transmit(
        makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
    CHECK_REJECTED(rejected, "prestream_incomplete");
    CHECK(fixture.sink->sentCommands().size() == 1);
}

void testPrestreamLostAfterStart() {
    struct Case {
        const char* name;
        std::function<void(VehicleTelemetry&, double)> mutate;
        const char* expectedCause;
    };
    const std::vector<Case> cases = {
        {"telemetry_stale", [](VehicleTelemetry& t, double now) { t.header.sampleTime = at(now - 0.2); },
         "telemetry_stale"},
        {"link_disconnected", [](VehicleTelemetry& t, double) { t.linkConnected = false; },
         "link_disconnected"},
        {"unexpected_armed", [](VehicleTelemetry& t, double) { t.armed = true; }, "unexpected_armed"},
        {"offboard_active", [](VehicleTelemetry& t, double) { t.offboard = true; }, "offboard_active"},
        {"not_landed", [](VehicleTelemetry& t, double) { t.landed = false; }, "not_landed"},
        {"landed_unknown", [](VehicleTelemetry& t, double) { t.landedKnown = false; }, "not_landed"},
        {"clock_epoch_changed", [](VehicleTelemetry& t, double) { t.header.epoch = 1; },
         "clock_epoch_changed"},
        {"frame_reset_epoch_changed", [](VehicleTelemetry& t, double) { t.frameResetEpoch = 1; },
         "frame_reset_epoch_changed"},
        {"px4_restart_epoch_changed", [](VehicleTelemetry& t, double) { t.px4RestartEpoch = 1; },
         "px4_restart_epoch_changed"},
    };
    for (const Case& item : cases) {
        StandardGate fixture;
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        const double now = 1.02;
        CHECK(fixture.gate.accept(makePrestream(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        VehicleTelemetry telemetry = makeTelemetry(now);
        item.mutate(telemetry, now);
        const OutputDecision rejected = fixture.gate.transmit(telemetry, makeNavigation(now),
                                                              fixture.session, at(now));
        const std::string expected = std::string("prestream_prerequisites_lost:") + item.expectedCause;
        if (rejected.reason != expected) {
            std::cerr << "case " << item.name << ": expected " << expected << ", got " << rejected.reason
                      << "\n";
        }
        CHECK_REJECTED(rejected, expected);
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.stopReason() == expected);
        CHECK(fixture.sink->sendCalls() == 1);
        CHECK(fixture.gate.sentCount() == 1);
        CHECK(fixture.gate.rejectedCount() == 1);
        CHECK(fixture.sink->closeCalls() == 0);
        // After loss the gate is permanently latched and never sends again.
        CHECK(fixture.gate.accept(makePrestream(now, 3, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Rejected);
        CHECK(fixture.gate
                  .transmit(makeTelemetry(now), makeNavigation(now), fixture.session, at(now))
                  .kind == OutputDecisionKind::Rejected);
        CHECK(fixture.sink->sendCalls() == 1);
    }
}

void testFlightHappyPathAndPrestreamTiming() {
    {
        StandardGate fixture;
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        fixture.session.observeControl(true, true, false, false);
        CHECK(fixture.session.active());
        const double now = 3.0;  // command.sampleTime - prestreamStarted == 2.0 s exactly
        CHECK(fixture.gate.accept(makeFlight(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision sent = fixture.gate.transmit(
            makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK(sent.kind == OutputDecisionKind::Sent);
        CHECK(!sent.latched);
        CHECK(fixture.gate.sentCount() == 2);
        const std::vector<VelocityCommand> recorded = fixture.sink->sentCommands();
        CHECK(recorded.size() == 2);
        CHECK(recorded.size() == 2 && recorded[0].purpose == CommandPurpose::Prestream);
        CHECK(recorded.size() == 2 && recorded[1].purpose == CommandPurpose::Flight);
        CHECK(recorded.size() == 2 && recorded[1].header.sequence == 2);
        // Another flight frame 20 ms later is accepted within the same epoch/prestream.
        const double later = 3.02;
        CHECK(fixture.gate.accept(makeFlight(later, 3, 42), fixture.session, at(later)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision sent2 = fixture.gate.transmit(
            makeTelemetry(later, true, true, false, false), makeNavigation(later), fixture.session,
            at(later));
        CHECK(sent2.kind == OutputDecisionKind::Sent);
        CHECK(fixture.gate.sentCount() == 3);
    }
    {
        // Prestream elapsed time uses command.sampleTime, not transmit now.
        StandardGate fixture;
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        fixture.session.observeControl(true, true, false, false);
        const double now = 3.0;
        // sampleTime 2.955 -> age 45 ms (accepted), elapsed 1.955 s -> rejected.
        CHECK(fixture.gate.accept(makeFlight(2.955, 2, 42, 0.2), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "prestream_incomplete");
        CHECK(fixture.sink->sentCommands().size() == 1);
    }
    {
        // requirePrestream=false allows Flight without a prestream; first send records epochs.
        config::OutputGateConfig config = makeConfig();
        config.requirePrestream = false;
        StandardGate fixture(config);
        fixture.session.observeControl(true, true, false, false);
        const double now = 1.0;
        CHECK(fixture.gate.accept(makeFlight(now, 1, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision sent = fixture.gate.transmit(
            makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK(sent.kind == OutputDecisionKind::Sent);
        CHECK(fixture.gate.sentCount() == 1);
        const double later = 1.04;
        CHECK(fixture.gate.accept(makeFlight(later, 2, 42), fixture.session, at(later)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(later, true, true, false, false, true, 0, 0, 1), makeNavigation(later),
            fixture.session, at(later));
        CHECK_REJECTED(rejected, "frame_reset_epoch_changed");
        CHECK(fixture.sink->sentCommands().size() == 1);
    }
    {
        // Fixture with requirePrestream=false must still reject missing prestream when required.
        StandardGate fixture;
        fixture.session.observeControl(true, true, false, false);
        const double now = 1.0;
        CHECK(fixture.gate.accept(makeFlight(now, 1, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "prestream_missing");
        CHECK(fixture.sink->sendCalls() == 0);
    }
}

void testGatePreservesYawOffset() {
    StandardGate fixture;
    CHECK(sendPrestreamOk(fixture, 1.0, 1));
    fixture.session.observeControl(true, true, false, false);
    const double now = 3.0;
    VelocityCommand command = makeFlight(now, 2, 42);
    command.vioToPx4YawOffsetRad = 0.25;
    CHECK(fixture.gate.accept(command, fixture.session, at(now)).kind == OutputDecisionKind::Accepted);
    const OutputDecision sent = fixture.gate.transmit(
        makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
    CHECK(sent.kind == OutputDecisionKind::Sent);
    const std::vector<VelocityCommand> recorded = fixture.sink->sentCommands();
    CHECK(recorded.size() == 2);
    if (recorded.size() == 2) {
        CHECK(recorded[0].purpose == CommandPurpose::Prestream);
        CHECK_NEAR_ZERO(recorded[0].vioToPx4YawOffsetRad);
        CHECK_NEAR(recorded[1].vioToPx4YawOffsetRad, 0.25, 1e-12);
    }
}

void testFlightPrerequisites() {
    struct Case {
        const char* name;
        std::function<void(VehicleTelemetry&, NavigationState&, double)> mutate;
        const char* expectedReason;
    };
    const std::vector<Case> cases = {
        {"telemetry_stale",
         [](VehicleTelemetry& t, NavigationState&, double now) { t.header.sampleTime = at(now - 0.2); },
         "telemetry_stale"},
        {"telemetry_invalid", [](VehicleTelemetry& t, NavigationState&, double) { t.header.valid = false; },
         "telemetry_stale"},
        {"telemetry_future",
         [](VehicleTelemetry& t, NavigationState&, double now) { t.header.sampleTime = at(now + 0.001); },
         "telemetry_stale"},
        {"navigation_stale",
         [](VehicleTelemetry&, NavigationState& n, double now) { n.header.sampleTime = at(now - 0.2); },
         "navigation_stale"},
        {"navigation_invalid", [](VehicleTelemetry&, NavigationState& n, double) { n.header.valid = false; },
         "navigation_stale"},
        {"navigation_future",
         [](VehicleTelemetry&, NavigationState& n, double now) { n.header.sampleTime = at(now + 0.001); },
         "navigation_stale"},
        {"link_disconnected", [](VehicleTelemetry& t, NavigationState&, double) { t.linkConnected = false; },
         "link_disconnected"},
        {"unexpected_disarm", [](VehicleTelemetry& t, NavigationState&, double) { t.armed = false; },
         "unexpected_disarm"},
        {"offboard_lost", [](VehicleTelemetry& t, NavigationState&, double) { t.offboard = false; },
         "offboard_lost"},
        {"clock_epoch_changed", [](VehicleTelemetry& t, NavigationState&, double) { t.header.epoch = 1; },
         "clock_epoch_changed"},
        {"frame_reset_epoch_changed", [](VehicleTelemetry& t, NavigationState&, double) { t.frameResetEpoch = 1; },
         "frame_reset_epoch_changed"},
        {"px4_restart_epoch_changed",
         [](VehicleTelemetry& t, NavigationState&, double) { t.px4RestartEpoch = 1; },
         "px4_restart_epoch_changed"},
    };
    for (const Case& item : cases) {
        StandardGate fixture;
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        fixture.session.observeControl(true, true, false, false);
        const double now = 3.0;
        CHECK(fixture.gate.accept(makeFlight(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        VehicleTelemetry telemetry = makeTelemetry(now, true, true, false, false);
        NavigationState navigation = makeNavigation(now);
        item.mutate(telemetry, navigation, now);
        const OutputDecision rejected =
            fixture.gate.transmit(telemetry, navigation, fixture.session, at(now));
        if (rejected.reason != item.expectedReason) {
            std::cerr << "case " << item.name << ": expected " << item.expectedReason << ", got "
                      << rejected.reason << "\n";
        }
        CHECK_REJECTED(rejected, item.expectedReason);
        CHECK(fixture.sink->sentCommands().size() == 1);
        CHECK(fixture.gate.sentCount() == 1);
        CHECK(fixture.gate.stopped());
        CHECK(fixture.sink->closeCalls() == 0);
    }
    {
        // requireOffboardReadback=false permits Flight without offboard readback.
        config::OutputGateConfig config = makeConfig();
        config.requireOffboardReadback = false;
        StandardGate fixture(config);
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        fixture.session.observeControl(true, true, false, false);
        const double now = 3.0;
        CHECK(fixture.gate.accept(makeFlight(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision sent = fixture.gate.transmit(
            makeTelemetry(now, true, false, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK(sent.kind == OutputDecisionKind::Sent);
        CHECK(fixture.gate.sentCount() == 2);
    }
    {
        // Losing the session between accept and transmit clears the slot and latches.
        StandardGate fixture;
        CHECK(sendPrestreamOk(fixture, 1.0, 1));
        fixture.session.observeControl(true, true, false, false);
        const double now = 3.0;
        CHECK(fixture.gate.accept(makeFlight(now, 2, 42), fixture.session, at(now)).kind ==
              OutputDecisionKind::Accepted);
        fixture.session.fail("mission_abort");
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now, true, true, false, false), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "session_terminal");
        CHECK(fixture.sink->sentCommands().size() == 1);
        CHECK(fixture.sink->sendCalls() == 1);
    }
}

void testTransmitCommonRejections() {
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42, 0.2), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const double now = 1.061;
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "command_stale");
        CHECK(fixture.sink->sendCalls() == 0);
        CHECK(fixture.gate.sentCount() == 0);
    }
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42, 0.02), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const double now = 1.03;
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "command_expired");
        CHECK(fixture.sink->sendCalls() == 0);
    }
    {
        StandardGate fixture;
        // Accepted within the +30 ms future tolerance; transmit clock is 2 ms earlier -> -32 ms.
        CHECK(fixture.gate.accept(makePrestream(1.03, 1, 42, 0.2), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const double now = 0.998;
        const OutputDecision rejected = fixture.gate.transmit(
            makeTelemetry(now), makeNavigation(now), fixture.session, at(now));
        CHECK_REJECTED(rejected, "command_timestamp_future");
        CHECK(fixture.sink->sendCalls() == 0);
    }
    {
        // Capability re-checked at transmit: yaw support removed after accept.
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        SinkCapabilities noYaw = recordingCaps();
        noYaw.supportsYaw = false;
        fixture.sink->setCapabilities(noYaw);
        const OutputDecision rejected =
            fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0));
        CHECK_REJECTED(rejected, "yaw_unsupported");
        CHECK(fixture.sink->sendCalls() == 0);
    }
    {
        // Sink Status error latches; no retry of the failed command.
        StandardGate fixture;
        fixture.sink->setFailure(true, "link write failed");
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision rejected =
            fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0));
        CHECK_REJECTED(rejected, "sink_send_failed:link write failed");
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.stopReason() == "sink_send_failed:link write failed");
        CHECK(fixture.sink->sendCalls() == 1);
        CHECK(fixture.sink->failedCalls() == 1);
        CHECK(fixture.sink->sentCommands().empty());
        CHECK(fixture.gate.sentCount() == 0);
        CHECK(fixture.gate.rejectedCount() == 1);
        CHECK(fixture.sink->closeCalls() == 0);
        const OutputDecision again = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                            fixture.session, at(1.0));
        CHECK(again.kind == OutputDecisionKind::Rejected);
        CHECK(fixture.sink->sendCalls() == 1);
        CHECK(fixture.gate.sentCount() == 0);
    }
    {
        // A throwing sink is converted to a latched rejection; no exception escapes.
        StandardGate fixture;
        fixture.sink->setOnSend([](const VelocityCommand&) { throw std::runtime_error("boom"); });
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision rejected =
            fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0));
        CHECK_REJECTED(rejected, "sink_send_failed:sink_exception:boom");
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.sentCount() == 0);
        CHECK(fixture.sink->sendCalls() == 1);
    }
}

void testAuthorizationMatrix() {
    struct Case {
        config::OutputAuthorization authorization;
        bool hardwareVerified;
        SinkKind kind;
        bool isRealHardware;
        bool expectSent;
    };
    const std::vector<Case> cases = {
        {config::OutputAuthorization::DryRun, false, SinkKind::Recording, false, true},
        {config::OutputAuthorization::DryRun, true, SinkKind::Recording, false, true},
        {config::OutputAuthorization::DryRun, false, SinkKind::Simulation, false, false},
        {config::OutputAuthorization::DryRun, false, SinkKind::Mavros, true, false},
        {config::OutputAuthorization::DryRun, true, SinkKind::Recording, true, false},
        {config::OutputAuthorization::SimulationOnly, false, SinkKind::Simulation, false, true},
        {config::OutputAuthorization::SimulationOnly, false, SinkKind::Recording, false, false},
        {config::OutputAuthorization::SimulationOnly, false, SinkKind::Mavros, true, false},
        {config::OutputAuthorization::SimulationOnly, false, SinkKind::Simulation, true, false},
        {config::OutputAuthorization::RealHardware, true, SinkKind::Mavros, true, true},
        {config::OutputAuthorization::RealHardware, false, SinkKind::Mavros, true, false},
        {config::OutputAuthorization::RealHardware, true, SinkKind::Mavros, false, false},
        {config::OutputAuthorization::RealHardware, true, SinkKind::Simulation, false, false},
        {config::OutputAuthorization::RealHardware, false, SinkKind::Simulation, false, false},
        {config::OutputAuthorization::RealHardware, true, SinkKind::Recording, false, false},
    };
    for (const Case& item : cases) {
        const config::OutputGateConfig config = makeConfig(item.authorization, item.hardwareVerified);
        const SinkCapabilities caps{item.kind, true, item.isRealHardware, true};
        StandardGate fixture(config, 42, caps);
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        const OutputDecision decision = fixture.gate.transmit(
            makeTelemetry(1.0), makeNavigation(1.0), fixture.session, at(1.0));
        if (item.expectSent) {
            CHECK(decision.kind == OutputDecisionKind::Sent);
            CHECK(!decision.latched);
            CHECK(fixture.sink->sentCommands().size() == 1);
            CHECK(fixture.sink->sendCalls() == 1);
            CHECK(fixture.gate.sentCount() == 1);
            CHECK(fixture.gate.rejectedCount() == 0);
            CHECK(!fixture.gate.stopped());
        } else {
            CHECK_REJECTED(decision, "output_unauthorized");
            CHECK(fixture.gate.stopped());
            CHECK(fixture.gate.stopReason() == "output_unauthorized");
            CHECK(fixture.sink->sendCalls() == 0);
            CHECK(fixture.sink->sentCommands().empty());
            CHECK(fixture.gate.sentCount() == 0);
            CHECK(fixture.gate.rejectedCount() == 1);
        }
        CHECK(fixture.sink->closeCalls() == 0);
    }
}

void testCancelCloseAndSharedSink() {
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        fixture.gate.cancel("manual_abort");
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.stopReason() == "manual_abort");
        CHECK(fixture.sink->closeCalls() == 0);
        CHECK(fixture.sink->sendCalls() == 0);
        const OutputDecision transmit = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                              fixture.session, at(1.0));
        CHECK(transmit.kind == OutputDecisionKind::Rejected);
        CHECK(transmit.latched);
        const OutputDecision accept =
            fixture.gate.accept(makePrestream(1.0, 2, 42), fixture.session, at(1.0));
        CHECK(accept.kind == OutputDecisionKind::Rejected);
        CHECK(accept.latched);
        fixture.gate.close();  // does not overwrite the first stop reason
        CHECK(fixture.gate.stopReason() == "manual_abort");
        CHECK(fixture.sink->closeCalls() == 0);
        CHECK(fixture.sink->sendCalls() == 0);
    }
    {
        StandardGate fixture;
        CHECK(fixture.gate.accept(makePrestream(1.0, 1, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Accepted);
        fixture.gate.close();
        CHECK(fixture.gate.stopped());
        CHECK(fixture.gate.stopReason() == "closed");
        CHECK(fixture.sink->closeCalls() == 0);
        const OutputDecision transmit = fixture.gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                              fixture.session, at(1.0));
        CHECK(transmit.kind == OutputDecisionKind::Rejected);
        CHECK(fixture.gate.accept(makePrestream(1.0, 2, 42), fixture.session, at(1.0)).kind ==
              OutputDecisionKind::Rejected);
        CHECK(fixture.sink->sendCalls() == 0);
        CHECK(fixture.sink->closeCalls() == 0);
    }
    {
        // Sink is application-owned: gate destruction/close never closes it, and a new
        // gate for the next session can reuse the same shared sink.
        auto sink = std::make_shared<FakeCommandSink>("shared-sink", recordingCaps());
        {
            OutputGate gate(makeConfig(), sink);
            FlightSession session(1);
            CHECK(gate.accept(makePrestream(1.0, 1, 1), session, at(1.0)).kind ==
                  OutputDecisionKind::Accepted);
            CHECK(gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), session, at(1.0)).kind ==
                  OutputDecisionKind::Sent);
            gate.close();
            CHECK(gate.stopped());
        }
        CHECK(sink->closeCalls() == 0);
        CHECK(sink->sentCommands().size() == 1);
        {
            OutputGate gate(makeConfig(), sink);
            FlightSession session(2);
            CHECK(gate.sinkName() == "shared-sink");
            CHECK(gate.accept(makePrestream(1.0, 1, 2), session, at(1.0)).kind ==
                  OutputDecisionKind::Accepted);
            CHECK(gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), session, at(1.0)).kind ==
                  OutputDecisionKind::Sent);
        }
        CHECK(sink->sentCommands().size() == 2);
        CHECK(sink->closeCalls() == 0);
        sink->close();
        CHECK(sink->closeCalls() == 1);
    }
}

void testCancelDuringBlockingSend() {
    std::mutex mutex;
    std::condition_variable condition;
    bool entered = false;
    bool release = false;
    auto sink = std::make_shared<FakeCommandSink>("blocking-sink", recordingCaps());
    sink->setOnSend([&](const VelocityCommand&) {
        std::unique_lock<std::mutex> lock(mutex);
        entered = true;
        condition.notify_all();
        condition.wait(lock, [&] { return release; });
    });
    OutputGate gate(makeConfig(), sink);
    FlightSession session(42);
    CHECK(gate.accept(makePrestream(1.0, 1, 42), session, at(1.0)).kind ==
          OutputDecisionKind::Accepted);
    OutputDecision result;
    std::thread sender([&] {
        result = gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), session, at(1.0));
    });
    {
        std::unique_lock<std::mutex> lock(mutex);
        condition.wait(lock, [&] { return entered; });
    }
    // Cancel while sink->send is in progress: returns without closing the shared sink,
    // the already-issued command cannot be retracted, and no later command can be sent.
    CHECK(gate.sendInFlight());  // committed send is observable while sink->send is blocked
    gate.cancel("concurrent_cancel");
    CHECK(gate.stopped());
    CHECK(gate.stopReason() == "concurrent_cancel");
    CHECK(gate.sendInFlight());  // cancel() does not wait for / retract a committed send
    CHECK(sink->closeCalls() == 0);
    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    condition.notify_all();
    sender.join();
    CHECK(result.kind == OutputDecisionKind::Sent);  // already delivered to sink
    CHECK(result.latched);
    CHECK(result.reason == "concurrent_cancel");
    CHECK(!gate.sendInFlight());
    CHECK(gate.sentCount() == 1);
    CHECK(sink->sentCommands().size() == 1);
    const OutputDecision acceptAfter =
        gate.accept(makePrestream(1.0, 2, 42), session, at(1.0));
    CHECK(acceptAfter.kind == OutputDecisionKind::Rejected);
    const OutputDecision transmitAfter = gate.transmit(makeTelemetry(1.0), makeNavigation(1.0),
                                                       session, at(1.0));
    CHECK(transmitAfter.kind == OutputDecisionKind::Rejected);
    CHECK(sink->sendCalls() == 1);
    CHECK(gate.sentCount() == 1);
    CHECK(sink->closeCalls() == 0);
}

void testConcurrentAcceptCancel() {
    auto sink = std::make_shared<FakeCommandSink>("stress-sink", recordingCaps());
    OutputGate gate(makeConfig(), sink);
    FlightSession session(42);
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    std::vector<std::thread> acceptors;
    for (int i = 0; i < 4; ++i) {
        acceptors.emplace_back([&] {
            ++ready;
            while (!go.load()) {
                std::this_thread::yield();
            }
            for (int k = 0; k < 300; ++k) {
                // Same sequence from all workers: at most one can be accepted; others reject.
                (void)gate.accept(makePrestream(1.0, 1, 42), session, at(1.0));
            }
        });
    }
    std::thread canceller([&] {
        ++ready;
        while (!go.load()) {
            std::this_thread::yield();
        }
        for (int k = 0; k < 50; ++k) {
            std::this_thread::yield();
        }
        gate.cancel("stress_cancel");
    });
    std::thread transmitter([&] {
        ++ready;
        while (!go.load()) {
            std::this_thread::yield();
        }
        for (int k = 0; k < 300; ++k) {
            if (gate.stopped()) {
                break;
            }
            // Armed telemetry keeps prestream in Waiting if a candidate is observed, so
            // this thread never drives a successful send during the stress run.
            (void)gate.transmit(makeTelemetry(1.0, true, false, false, false), makeNavigation(1.0),
                                session, at(1.0));
        }
    });
    while (ready.load() < 6) {
        std::this_thread::yield();
    }
    go.store(true);
    for (std::thread& thread : acceptors) {
        thread.join();
    }
    canceller.join();
    transmitter.join();
    CHECK(gate.stopped());
    CHECK(gate.acceptedCount() <= 1);
    CHECK(gate.rejectedCount() >= 1);
    CHECK(gate.overwrittenCount() == 0);
    CHECK(gate.sentCount() == 0);
    CHECK(sink->sendCalls() == 0);
    CHECK(sink->closeCalls() == 0);
    // A new accept/transmit after the race remains rejected and sends nothing.
    CHECK(gate.accept(makePrestream(1.0, 2, 42), session, at(1.0)).kind ==
          OutputDecisionKind::Rejected);
    CHECK(gate.transmit(makeTelemetry(1.0), makeNavigation(1.0), session, at(1.0)).kind ==
          OutputDecisionKind::Rejected);
    CHECK(sink->sendCalls() == 0);
}


void testDiscardPendingPrestream() {
    auto sink = std::make_shared<FakeCommandSink>("discard-sink", recordingCaps());
    OutputGate gate(makeConfig(), sink);
    FlightSession waiting(7);
    CHECK(gate.accept(makePrestream(1.0, 1, 7), waiting, at(1.0)).kind == OutputDecisionKind::Accepted);

    // 会话进入 Executing：旧预流候选应被丢弃，而不是在 transmit 时触发 prestream_requires_waiting。
    FlightSession active(7);
    const VehicleTelemetry armed = makeTelemetry(1.0, true, true, false, false);
    CHECK(active.begin(armed));
    CHECK(active.state() == FlightState::Executing);
    CHECK(gate.discardPendingPrestream());
    CHECK(!gate.stopped());
    CHECK(gate.prestreamDiscardedCount() == 1);
    CHECK(gate.overwrittenCount() == 0);  // prestream discard uses its own counter
    const OutputDecision decision = gate.transmit(armed, makeNavigation(1.0), active, at(1.0));
    CHECK(decision.kind == OutputDecisionKind::Idle);
    CHECK(!gate.stopped());
    CHECK(gate.sentCount() == 0);
    CHECK(sink->sendCalls() == 0);

    // 非 Prestream 候选不受影响。
    FlightSession active2(9);
    CHECK(active2.begin(armed));
    CHECK(gate.accept(makeFlight(1.0, 3, 9), active2, at(1.0)).kind == OutputDecisionKind::Accepted);
    CHECK(!gate.discardPendingPrestream());
    CHECK(!gate.stopped());
    CHECK(gate.prestreamDiscardedCount() == 1);

    // R4-04 残余：从未成功发送过 prestream 即进入 active 时，丢弃 pending prestream 后
    // 首个 Flight 仍以 prestream_missing fail-closed（不伪造预流已完成）。
    auto sink2 = std::make_shared<FakeCommandSink>("discard-sink2", recordingCaps());
    OutputGate gate2(makeConfig(), sink2);
    FlightSession waiting2(11);
    CHECK(gate2.accept(makePrestream(1.0, 1, 11), waiting2, at(1.0)).kind ==
          OutputDecisionKind::Accepted);
    FlightSession active3(11);
    CHECK(active3.begin(armed));
    CHECK(gate2.discardPendingPrestream());
    CHECK(gate2.prestreamDiscardedCount() == 1);
    CHECK(gate2.accept(makeFlight(1.0, 2, 11), active3, at(1.0)).kind ==
          OutputDecisionKind::Accepted);
    const OutputDecision flight = gate2.transmit(armed, makeNavigation(1.0), active3, at(1.0));
    CHECK(flight.kind == OutputDecisionKind::Rejected);
    CHECK(flight.reason == "prestream_missing");
    CHECK(flight.latched);
    CHECK(gate2.stopped());
    CHECK(sink2->sendCalls() == 0);
}

}  // namespace

int main() {
    testAcceptAndOverwrite();
    testAcceptLightweightChecks();
    testWaitingPrestreamPrerequisites();
    testWaitingDoesNotRecordPrestreamStart();
    testPrestreamLostAfterStart();
    testFlightHappyPathAndPrestreamTiming();
    testGatePreservesYawOffset();
    testFlightPrerequisites();
    testTransmitCommonRejections();
    testAuthorizationMatrix();
    testCancelCloseAndSharedSink();
    testCancelDuringBlockingSend();
    testConcurrentAcceptCancel();
    testDiscardPendingPrestream();
    if (failures != 0) {
        std::cerr << "OutputGateTest FAILED: " << failures << " checks\n";
        return 1;
    }
    std::cout << "OutputGateTest PASS\n";
    return 0;
}
