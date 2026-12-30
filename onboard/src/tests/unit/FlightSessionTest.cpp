#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "flight/FlightSession.hpp"

using namespace boomBirds;

namespace {
int failures = 0;

#define CHECK(condition)                                                                     \
    do {                                                                                     \
        if (!(condition)) {                                                                  \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: " #condition "\n";   \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

VehicleTelemetry makeTelemetry(double stamp, bool valid = true, std::uint64_t epoch = 0,
                               bool armed = false, bool offboard = false,
                               bool landedKnown = true, bool landed = true) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = valid;
    telemetry.header.sampleTime = at(stamp);
    telemetry.header.epoch = epoch;
    telemetry.armed = armed;
    telemetry.offboard = offboard;
    telemetry.landedKnown = landedKnown;
    telemetry.landed = landed;
    telemetry.linkConnected = true;
    return telemetry;
}

void enterExecuting(FlightSession& session, double start = 1.0) {
    CHECK(session.begin(makeTelemetry(start)));
    CHECK(session.state() == FlightState::Waiting);
    CHECK(session.begin(makeTelemetry(start + 0.02, true, 0, true, true, false, false)));
    CHECK(session.state() == FlightState::Executing);
    CHECK(session.phase() == "takeoff");
}

void testInitialAndBeginValidation() {
    FlightSession session(77);
    CHECK(session.sessionId() == 77);
    CHECK(session.state() == FlightState::Waiting);
    CHECK(session.phase() == "boot");
    CHECK(session.reason().empty());
    CHECK(!session.stopped());
    CHECK(!session.active());
    CHECK(!session.lastStamp().has_value());
    CHECK(session.transitions().empty());

    // Default telemetry header.valid=false -> telemetry_invalid, latched.
    CHECK(!session.begin(VehicleTelemetry{}));
    CHECK(session.state() == FlightState::FaultLatched);
    CHECK(session.reason() == "telemetry_invalid");
    CHECK(session.stopped());
    CHECK(!session.active());
    CHECK(!session.begin(makeTelemetry(1.0)));
    CHECK(session.reason() == "telemetry_invalid");
    CHECK(session.transitions().size() == 1);
    CHECK(session.transitions().back().state == FlightState::FaultLatched);
    CHECK(session.transitions().back().reason == "telemetry_invalid");

    // First valid sample in WAITING is accepted and becomes the baseline.
    FlightSession waiting(1);
    CHECK(waiting.begin(makeTelemetry(1.0)));
    CHECK(waiting.state() == FlightState::Waiting);
    CHECK(waiting.lastStamp().has_value());
    CHECK(waiting.lastStamp()->seconds() == 1.0);
    CHECK(waiting.transitions().empty());
}

void testStampFailures() {
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(!session.begin(makeTelemetry(1.0)));
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(!session.begin(makeTelemetry(0.99)));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        VehicleTelemetry negative = makeTelemetry(1.0);
        negative.header.sampleTime = RuntimeTime::fromNanoseconds(-1);
        CHECK(!session.begin(negative));
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0, true, 0)));
        CHECK(!session.begin(makeTelemetry(1.04, true, 1)));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(session.begin(makeTelemetry(1.15)));  // exactly 150 ms is accepted
        CHECK(session.state() == FlightState::Waiting);
        CHECK(!session.begin(makeTelemetry(1.301)));
        CHECK(session.reason() == "telemetry_stall");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(!session.begin(makeTelemetry(1.151)));
        CHECK(session.reason() == "telemetry_stall");
    }
}

void testCheckStampStandalone() {
    {
        FlightSession session;
        CHECK(session.checkStamp(at(1.0), 0));
        CHECK(session.lastStamp().has_value());
        CHECK(!session.checkStamp(at(1.0), 0));  // duplicate timestamp latches clock_reset
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.checkStamp(at(1.0), 0));
        CHECK(session.checkStamp(at(1.04), 0));
        CHECK(!session.checkStamp(at(1.04), 0));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.checkStamp(at(1.0), 0));
        CHECK(!session.checkStamp(at(0.99), 0));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.checkStamp(at(1.0), 0));
        CHECK(!session.checkStamp(at(1.04), 1));  // epoch change
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0, true, 3)));
        CHECK(!session.checkStamp(at(1.04), 4));
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(!session.checkStamp(RuntimeTime::fromNanoseconds(-5), 0));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(!session.checkStamp(RuntimeTime::fromNanoseconds(-1), 0));
        CHECK(session.reason() == "clock_reset");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(session.checkStamp(at(1.15), 0));
        CHECK(!session.checkStamp(at(1.301), 0));
        CHECK(session.reason() == "telemetry_stall");
    }
    {
        FlightSession session;
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(!session.begin(makeTelemetry(1.0)));  // duplicate frame through begin
        CHECK(session.reason() == "clock_reset");
    }
    {
        // Replay/stream entry may pre-validate with checkStamp() then hand the same frame to begin().
        FlightSession session;
        CHECK(session.checkStamp(at(1.0), 0));
        CHECK(session.begin(makeTelemetry(1.0)));
        CHECK(session.state() == FlightState::Waiting);
        CHECK(!session.begin(makeTelemetry(1.0)));  // second delivery of same frame
        CHECK(session.reason() == "clock_reset");
    }
}

void testFutureTimestamp() {
    {
        FlightSession session;
        VehicleTelemetry telemetry = makeTelemetry(1.031);
        telemetry.header.receiveTime = at(1.0);
        CHECK(!session.begin(telemetry));
        CHECK(session.state() == FlightState::FaultLatched);
        CHECK(session.reason() == "telemetry_timestamp_future");
    }
    {
        FlightSession session;
        VehicleTelemetry telemetry = makeTelemetry(1.03);
        telemetry.header.receiveTime = at(1.0);
        CHECK(session.begin(telemetry));  // exactly 30 ms is allowed
        CHECK(session.state() == FlightState::Waiting);
    }
    {
        FlightSession session;
        VehicleTelemetry telemetry = makeTelemetry(10.0);
        telemetry.header.receiveTime = RuntimeTime{};  // zero receiveTime is unknown, skip check
        CHECK(session.begin(telemetry));
        CHECK(session.state() == FlightState::Waiting);
    }
}

void testControlTransitions() {
    FlightSession session;
    session.observeControl(true, false, false, false);  // armed only while WAITING
    CHECK(session.state() == FlightState::Waiting);
    session.observeControl(false, true, false, false);  // offboard only while WAITING
    CHECK(session.state() == FlightState::Waiting);
    session.observeControl(false, false, true, true);
    CHECK(session.state() == FlightState::Waiting);
    session.observeControl(true, true, false, false);
    CHECK(session.state() == FlightState::Executing);
    CHECK(session.phase() == "takeoff");
    CHECK(session.active());
    const std::size_t count = session.transitions().size();
    session.observeControl(true, true, false, false);  // no duplicate
    CHECK(session.transitions().size() == count);

    // Executing: mode loss and disarm are faults.
    FlightSession loss;
    enterExecuting(loss);
    loss.observeControl(true, false, false, false);
    CHECK(loss.state() == FlightState::FaultLatched);
    CHECK(loss.reason() == "offboard_lost");

    FlightSession disarm;
    enterExecuting(disarm);
    disarm.observeControl(false, true, false, false);
    CHECK(disarm.state() == FlightState::FaultLatched);
    CHECK(disarm.reason() == "unexpected_disarm");

    // Recovering also rejects offboard loss, nativeLand only applies to LANDING/WAIT_DISARM.
    FlightSession recovering;
    enterExecuting(recovering);
    recovering.trackPhase("settle");
    CHECK(recovering.state() == FlightState::Recovering);
    recovering.observeControl(true, false, false, false, true);
    CHECK(recovering.state() == FlightState::FaultLatched);
    CHECK(recovering.reason() == "offboard_lost");

    FlightSession recoverDisarm;
    enterExecuting(recoverDisarm);
    recoverDisarm.trackPhase("probe");
    recoverDisarm.observeControl(false, true, false, false);
    CHECK(recoverDisarm.reason() == "unexpected_disarm");
}

void testNativeLandAndWaitDisarm() {
    FlightSession session;
    enterExecuting(session);
    session.trackPhase("descend");
    CHECK(session.state() == FlightState::Landing);
    CHECK(session.phase() == "descend");
    session.observeControl(true, false, false, false, true);
    CHECK(session.state() == FlightState::Landing);  // native land tolerated in LANDING
    session.observeControl(true, false, false, false, false);
    CHECK(session.state() == FlightState::FaultLatched);
    CHECK(session.reason() == "offboard_lost");

    FlightSession cut;
    enterExecuting(cut);
    cut.trackPhase("cut");
    CHECK(cut.state() == FlightState::WaitDisarm);
    CHECK(cut.phase() == "cut");
    cut.observeControl(true, false, true, true, true);  // native land tolerated in WAIT_DISARM
    CHECK(cut.state() == FlightState::WaitDisarm);
    cut.observeControl(true, false, true, true, false);
    CHECK(cut.state() == FlightState::FaultLatched);
    CHECK(cut.reason() == "offboard_lost");

    // WAIT_DISARM: disarm without confirmed landing is a fault.
    {
        FlightSession session2;
        enterExecuting(session2);
        session2.trackPhase("cut");
        session2.observeControl(false, false, false, true);
        CHECK(session2.state() == FlightState::FaultLatched);
        CHECK(session2.reason() == "landing_unconfirmed");
    }
    {
        FlightSession session2;
        enterExecuting(session2);
        session2.trackPhase("cut");
        session2.observeControl(false, false, true, false);
        CHECK(session2.state() == FlightState::FaultLatched);
        CHECK(session2.reason() == "landing_unconfirmed");
    }
    {
        FlightSession session2;
        enterExecuting(session2);
        session2.trackPhase("cut");
        session2.observeControl(false, false, true, true);
        CHECK(session2.state() == FlightState::Complete);
        CHECK(session2.phase() == "complete");
        CHECK(session2.reason() == "landed_disarmed");
        CHECK(session2.stopped());
        CHECK(!session2.active());
    }
    // Disarmed while LANDING (before cut) is unexpected_disarm, not completion.
    {
        FlightSession session2;
        enterExecuting(session2);
        session2.trackPhase("align");
        session2.observeControl(false, true, true, true);
        CHECK(session2.state() == FlightState::FaultLatched);
        CHECK(session2.reason() == "unexpected_disarm");
    }
}

void testTrackPhaseMapping() {
    FlightSession session;
    enterExecuting(session);
    const std::vector<std::string> recovery = {"brake", "settle", "probe", "stabilize"};
    for (const std::string& phase : recovery) {
        session.trackPhase(phase);
        CHECK(session.state() == FlightState::Recovering);
        CHECK(session.phase() == phase);
    }
    session.trackPhase("out");
    CHECK(session.state() == FlightState::Executing);
    CHECK(session.phase() == "out");
    for (const std::string phase : {"align", "descend", "touch", "land"}) {
        session.trackPhase(phase);
        CHECK(session.state() == FlightState::Landing);
        CHECK(session.phase() == phase);
    }
    session.trackPhase("attack");
    CHECK(session.state() == FlightState::Executing);
    CHECK(session.phase() == "attack");

    // taskPhase direct mapping and WAIT_DISARM guard.
    FlightSession direct;
    enterExecuting(direct);
    direct.taskPhase("custom", true, false);
    CHECK(direct.state() == FlightState::Landing);
    direct.taskPhase("custom2", false, false);
    CHECK(direct.state() == FlightState::Executing);
    direct.taskPhase("cut", false, true);
    CHECK(direct.state() == FlightState::WaitDisarm);
    CHECK(direct.phase() == "cut");
    direct.taskPhase("land_after_cut", false, false);  // no-op while WAIT_DISARM
    CHECK(direct.state() == FlightState::WaitDisarm);
    CHECK(direct.phase() == "cut");

    // After cut, any non-cut phase is an unexpected rollback and latches.
    FlightSession rollback;
    enterExecuting(rollback);
    rollback.trackPhase("cut");
    rollback.trackPhase("descend");
    CHECK(rollback.state() == FlightState::FaultLatched);
    CHECK(rollback.reason() == "unexpected_phase_after_touch");

    FlightSession rollback2;
    enterExecuting(rollback2);
    rollback2.trackPhase("cut");
    rollback2.trackPhase("cut");  // repeated cut is harmless
    CHECK(rollback2.state() == FlightState::WaitDisarm);
}

void testCancelAndTerminalLatch() {
    // Cancel while WAITING still latches permanently.
    FlightSession waiting;
    waiting.cancel();
    CHECK(waiting.state() == FlightState::FaultLatched);
    CHECK(waiting.reason() == "mission_cancelled");
    CHECK(waiting.stopped());
    CHECK(!waiting.begin(makeTelemetry(1.0)));
    waiting.observeControl(true, true, false, false);
    CHECK(waiting.state() == FlightState::FaultLatched);
    CHECK(waiting.transitions().size() == 1);

    // Cancel while executing uses current phase and custom reason.
    FlightSession active;
    enterExecuting(active);
    active.cancel("mission_abort");
    CHECK(active.state() == FlightState::FaultLatched);
    CHECK(active.phase() == "takeoff");
    CHECK(active.reason() == "mission_abort");

    // Terminal COMPLETE ignores every later message and cancellation.
    FlightSession completed;
    enterExecuting(completed);
    completed.trackPhase("cut");
    completed.observeControl(false, false, true, true);
    CHECK(completed.state() == FlightState::Complete);
    const std::size_t count = completed.transitions().size();
    completed.cancel("late_cancel");
    completed.fail("late_fail");
    completed.observeControl(true, true, false, false);
    completed.taskPhase("out");
    completed.trackPhase("brake");
    CHECK(!completed.begin(makeTelemetry(2.0)));
    CHECK(completed.state() == FlightState::Complete);
    CHECK(completed.reason() == "landed_disarmed");
    CHECK(completed.transitions().size() == count);

    // Terminal FAULT ignores later messages.
    FlightSession faulted;
    enterExecuting(faulted);
    faulted.observeControl(true, false, false, false);
    CHECK(faulted.reason() == "offboard_lost");
    const std::size_t faultCount = faulted.transitions().size();
    faulted.observeControl(true, true, false, false);
    faulted.taskPhase("out");
    faulted.trackPhase("brake");
    faulted.cancel("again");
    CHECK(!faulted.begin(makeTelemetry(2.0)));
    CHECK(faulted.state() == FlightState::FaultLatched);
    CHECK(faulted.reason() == "offboard_lost");
    CHECK(faulted.transitions().size() == faultCount);

    FlightSession emptyFail;
    emptyFail.fail("");
    CHECK(emptyFail.reason() == "fault");
}

void testTransitionsDeduplicatedAndStamped() {
    FlightSession session;
    CHECK(session.begin(makeTelemetry(1.0)));
    CHECK(session.begin(makeTelemetry(1.04)));
    CHECK(session.transitions().empty());  // WAITING with no state change records nothing
    CHECK(session.begin(makeTelemetry(1.06, true, 0, true, true, false, false)));
    CHECK(session.transitions().size() == 1);
    CHECK(session.transitions().back().state == FlightState::Executing);
    CHECK(session.transitions().back().phase == "takeoff");
    CHECK(session.transitions().back().reason.empty());
    CHECK(std::abs(session.transitions().back().stamp.seconds() - 1.06) < 1e-12);

    session.trackPhase("brake", "shock");
    CHECK(session.state() == FlightState::Recovering);
    CHECK(session.reason() == "shock");
    const std::size_t count = session.transitions().size();
    session.trackPhase("brake", "shock");  // identical tuple -> no duplicate
    CHECK(session.transitions().size() == count);
    session.trackPhase("brake", "vio_lost");  // same state/phase, different reason -> event
    CHECK(session.transitions().size() == count + 1);
    CHECK(session.transitions().back().reason == "vio_lost");
    session.trackPhase("brake", "vio_lost");
    CHECK(session.transitions().size() == count + 1);

    // begin() return value reflects a fault observed during the same frame.
    FlightSession loss;
    enterExecuting(loss);
    const std::size_t before = loss.transitions().size();
    VehicleTelemetry offboardLost = makeTelemetry(1.06, true, 0, true, false, false, false);
    CHECK(!loss.begin(offboardLost));
    CHECK(loss.state() == FlightState::FaultLatched);
    CHECK(loss.reason() == "offboard_lost");
    CHECK(loss.transitions().size() == before + 1);
    CHECK(std::abs(loss.transitions().back().stamp.seconds() - 1.06) < 1e-12);
}

}  // namespace

int main() {
    testInitialAndBeginValidation();
    testStampFailures();
    testCheckStampStandalone();
    testFutureTimestamp();
    testControlTransitions();
    testNativeLandAndWaitDisarm();
    testTrackPhaseMapping();
    testCancelAndTerminalLatch();
    testTransitionsDeduplicatedAndStamped();
    if (failures != 0) {
        std::cerr << "FlightSessionTest FAILED: " << failures << " checks\n";
        return 1;
    }
    std::cout << "FlightSessionTest PASS\n";
    return 0;
}
