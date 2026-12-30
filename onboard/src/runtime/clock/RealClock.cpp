#include "runtime/clock/RealClock.hpp"

namespace boomBirds {

RealClock::RealClock() : anchor_(SteadyTime::now()) {}

RuntimeTime RealClock::now() const {
    return RuntimeTime{SteadyTime::now() - anchor_};
}

std::uint64_t RealClock::epoch() const { return kEpoch; }

std::string RealClock::name() const { return "real"; }

SteadyTime RealClock::steadyNow() const { return SteadyTime::now(); }

std::chrono::system_clock::time_point RealClock::wallNow() const {
    return std::chrono::system_clock::now();
}

}  // namespace boomBirds
