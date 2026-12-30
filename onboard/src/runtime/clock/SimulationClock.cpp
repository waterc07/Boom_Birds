#include "runtime/clock/SimulationClock.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace boomBirds {
namespace {

void validateNonNegative(Duration duration, const char* what) {
    if (duration < ZERO_DURATION) {
        throw std::invalid_argument(std::string(what) + " must not be negative");
    }
}

void addTotalSaturated(Duration& total, Duration amount) {
    const std::int64_t maximum = std::numeric_limits<std::int64_t>::max();
    if (amount.count() > maximum - total.count()) {
        total = Duration{maximum};
    } else {
        total += amount;
    }
}

RuntimeTime addChecked(RuntimeTime base, std::int64_t deltaNs) {
    const std::int64_t current = base.nanoseconds();
    if ((deltaNs > 0 && current > std::numeric_limits<std::int64_t>::max() - deltaNs) ||
        (deltaNs < 0 && current < std::numeric_limits<std::int64_t>::min() - deltaNs)) {
        throw std::overflow_error("SimulationClock time overflow");
    }
    return RuntimeTime::fromNanoseconds(current + deltaNs);
}

}  // namespace

SimulationClock::SimulationClock(RuntimeTime initialTime)
    : initialTime_(initialTime), now_(initialTime) {}

RuntimeTime SimulationClock::now() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return now_;
}

std::uint64_t SimulationClock::epoch() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return epoch_;
}

std::string SimulationClock::name() const { return "simulation"; }

void SimulationClock::advance(Duration duration) {
    validateNonNegative(duration, "SimulationClock::advance duration");
    std::lock_guard<std::mutex> lock(mutex_);
    if (paused_) {
        ++ignoredAdvanceCount_;
        return;
    }
    now_ = addChecked(now_, duration.count());
    addTotalSaturated(totalAdvanced_, duration);
    ++advanceCount_;
}

void SimulationClock::advanceByWall(Duration wallDelta) {
    validateNonNegative(wallDelta, "SimulationClock::advanceByWall wallDelta");
    std::lock_guard<std::mutex> lock(mutex_);
    if (paused_) {
        ++ignoredAdvanceCount_;
        return;
    }
    const long double scaled = static_cast<long double>(wallDelta.count()) * static_cast<long double>(rate_);
    if (!std::isfinite(scaled) || scaled < 0.0L ||
        scaled > static_cast<long double>(std::numeric_limits<std::int64_t>::max())) {
        throw std::overflow_error("SimulationClock::advanceByWall scaled duration out of range");
    }
    const long double rounded = std::round(scaled);
    if (!std::isfinite(rounded) || rounded < 0.0L ||
        rounded > static_cast<long double>(std::numeric_limits<std::int64_t>::max())) {
        throw std::overflow_error("SimulationClock::advanceByWall scaled duration out of range");
    }
    const auto scaledNs = static_cast<std::int64_t>(rounded);
    now_ = addChecked(now_, scaledNs);
    addTotalSaturated(totalAdvanced_, Duration{scaledNs});
    ++advanceCount_;
}

void SimulationClock::setPaused(bool paused) {
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = paused;
}

void SimulationClock::setRate(double rate) {
    if (!std::isfinite(rate) || !(rate > 0.0)) {
        throw std::invalid_argument("SimulationClock::setRate requires a finite rate > 0");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    rate_ = rate;
}

void SimulationClock::jumpTo(RuntimeTime target) {
    std::lock_guard<std::mutex> lock(mutex_);
    now_ = target;
    ++epoch_;
    ++jumpCount_;
}

void SimulationClock::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    now_ = initialTime_;
    paused_ = false;
    rate_ = kDefaultRate;
    ++epoch_;
    ++resetCount_;
}

bool SimulationClock::isPaused() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return paused_;
}

double SimulationClock::rate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return rate_;
}

RuntimeTime SimulationClock::initialTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialTime_;
}

Duration SimulationClock::totalAdvanced() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return totalAdvanced_;
}

std::uint64_t SimulationClock::advanceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return advanceCount_;
}

std::uint64_t SimulationClock::ignoredAdvanceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ignoredAdvanceCount_;
}

std::uint64_t SimulationClock::jumpCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return jumpCount_;
}

std::uint64_t SimulationClock::resetCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resetCount_;
}

}  // namespace boomBirds
