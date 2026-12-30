#include "flight/FlightSession.hpp"

#include <stdexcept>
#include <utility>

namespace boomBirds {

namespace {

constexpr RuntimeTime kNoPrecheckedStamp = RuntimeTime::fromNanoseconds(-1);

}  // namespace

FlightSession::FlightSession(std::uint64_t sessionId, Duration telemetryStall, Duration futureTolerance)
    : sessionId_(sessionId), telemetryStall_(telemetryStall), futureTolerance_(futureTolerance) {
    if (telemetryStall_ < ZERO_DURATION || futureTolerance_ < ZERO_DURATION) {
        throw std::invalid_argument("FlightSession: telemetryStall/futureTolerance must be non-negative");
    }
}

void FlightSession::transition(FlightState state, const std::string& phase, const std::string& reason) {
    if (stopped()) {
        return;
    }
    if (state == state_ && phase == phase_ && reason == reason_) {
        return;
    }
    state_ = state;
    phase_ = phase;
    reason_ = reason;
    transitions_.push_back(Transition{lastStamp_.value_or(lastEventTime_), state_, phase_, reason_});
}

bool FlightSession::checkStamp(RuntimeTime stamp, std::uint64_t epoch) {
    if (stopped()) {
        return false;
    }
    if (stamp.nanoseconds() < 0) {
        fail("clock_reset");
        return false;
    }
    if (lastEpoch_.has_value() && epoch != *lastEpoch_) {
        fail("clock_reset");
        return false;
    }
    if (lastStamp_.has_value()) {
        if (stamp <= *lastStamp_) {
            fail("clock_reset");
            return false;
        }
        if (stamp - *lastStamp_ > telemetryStall_) {
            fail("telemetry_stall");
            return false;
        }
    }
    // 校验成功推进时间/代际基准；lastEventTime_ 标记“本帧已经过 checkStamp 预校验”，
    // 使回放入口在 checkStamp() 后紧接 begin() 时不会被误判为重复帧。
    lastStamp_ = stamp;
    lastEpoch_ = epoch;
    lastEventTime_ = stamp;
    return true;
}

bool FlightSession::begin(const VehicleTelemetry& telemetry, bool nativeLand) {
    if (stopped()) {
        return false;
    }
    const DataHeader& header = telemetry.header;
    if (!header.valid) {
        fail("telemetry_invalid");
        return false;
    }
    const RuntimeTime stamp = header.sampleTime;
    // receiveTime 非零时才具备本机接收基准；sampleTime 领先超过 30 ms 视为未来时间戳。
    if (header.receiveTime.nanoseconds() != 0 &&
        stamp - header.receiveTime > futureTolerance_) {
        if (stamp.nanoseconds() >= 0) {
            lastStamp_ = stamp;
        }
        fail("telemetry_timestamp_future");
        return false;
    }
    const bool prechecked =
        lastStamp_.has_value() && lastEpoch_.has_value() && *lastStamp_ == stamp &&
        *lastEpoch_ == header.epoch && lastEventTime_ == stamp;
    if (!prechecked) {
        if (stamp.nanoseconds() < 0) {
            fail("clock_reset");
            return false;
        }
        if (lastEpoch_.has_value() && header.epoch != *lastEpoch_) {
            fail("clock_reset");
            return false;
        }
        if (lastStamp_.has_value() && stamp <= *lastStamp_) {
            fail("clock_reset");
            return false;
        }
        if (lastStamp_.has_value() && stamp - *lastStamp_ > telemetryStall_) {
            fail("telemetry_stall");
            return false;
        }
        lastStamp_ = stamp;
        lastEpoch_ = header.epoch;
    }
    lastEventTime_ = kNoPrecheckedStamp;
    observeControl(telemetry.armed, telemetry.offboard, telemetry.landedKnown, telemetry.landed, nativeLand);
    return !stopped();
}

void FlightSession::observeControl(bool armed, bool offboard, bool landedKnown, bool landed,
                                   bool nativeLand) {
    if (stopped()) {
        return;
    }
    if (!active()) {
        if (armed && offboard) {
            transition(FlightState::Executing, "takeoff");
        }
        return;
    }
    if (!armed) {
        if (state_ != FlightState::WaitDisarm) {
            fail("unexpected_disarm");
            return;
        }
        if (!(landedKnown && landed)) {
            fail("landing_unconfirmed");
            return;
        }
        transition(FlightState::Complete, "complete", "landed_disarmed");
        return;
    }
    const bool nativeLandAllowed =
        nativeLand && (state_ == FlightState::Landing || state_ == FlightState::WaitDisarm);
    if (!offboard && !nativeLandAllowed) {
        fail("offboard_lost");
    }
}

void FlightSession::taskPhase(const std::string& phase, bool landing, bool waitingDisarm) {
    if (waitingDisarm) {
        transition(FlightState::WaitDisarm, phase);
        return;
    }
    if (state_ == FlightState::WaitDisarm) {
        return;
    }
    transition(landing ? FlightState::Landing : FlightState::Executing, phase);
}

void FlightSession::trackPhase(const std::string& phase, const std::string& reason) {
    if (state_ == FlightState::WaitDisarm && phase != "cut") {
        fail("unexpected_phase_after_touch");
        return;
    }
    if (phase == "cut") {
        taskPhase(phase, false, true);
        return;
    }
    if (phase == "brake" || phase == "settle" || phase == "probe" || phase == "stabilize") {
        transition(FlightState::Recovering, phase, reason);
        return;
    }
    const bool landing = phase == "align" || phase == "descend" || phase == "touch" || phase == "land";
    taskPhase(phase, landing, false);
}

void FlightSession::fail(const std::string& reason) {
    if (stopped()) {
        return;
    }
    transition(FlightState::FaultLatched, phase_, reason.empty() ? "fault" : reason);
}

void FlightSession::cancel(const std::string& reason) {
    if (stopped()) {
        return;
    }
    fail(reason.empty() ? "mission_cancelled" : reason);
}

}  // namespace boomBirds
