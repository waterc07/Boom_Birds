#pragma once

#include <cstdint>
#include <string>

#include "common/types/Time.hpp"
#include "config/ProjectConfig.hpp"

namespace boomBirds {

/// 飞行会话状态。终态 Complete/FaultLatched 不可由后续消息重新激活。
enum class FlightState : std::uint8_t {
    Waiting = 0,
    Executing = 1,
    Recovering = 2,
    Landing = 3,
    WaitDisarm = 4,
    Complete = 5,
    FaultLatched = 6,
};

[[nodiscard]] inline const char* toString(FlightState state) {
    switch (state) {
        case FlightState::Waiting: return "WAITING";
        case FlightState::Executing: return "EXECUTING";
        case FlightState::Recovering: return "RECOVERING";
        case FlightState::Landing: return "LANDING";
        case FlightState::WaitDisarm: return "WAIT_DISARM";
        case FlightState::Complete: return "COMPLETE";
        case FlightState::FaultLatched: return "FAULT_LATCHED";
    }
    return "UNKNOWN";
}

}  // namespace boomBirds
