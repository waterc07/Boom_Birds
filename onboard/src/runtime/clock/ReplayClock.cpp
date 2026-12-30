#include "runtime/clock/ReplayClock.hpp"

#include <stdexcept>
#include <string>

namespace boomBirds {

ReplayClock::ReplayClock(RuntimeTime initialTime, std::uint64_t initialEpoch)
    : initialTime_(initialTime),
      now_(initialTime),
      initialEpoch_(initialEpoch),
      epoch_(initialEpoch) {
    if (initialEpoch_ < kInitialEpoch) {
        throw std::invalid_argument("ReplayClock: initialEpoch must be >= 1, got " +
                                    std::to_string(initialEpoch_));
    }
}

RuntimeTime ReplayClock::now() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return now_;
}

std::uint64_t ReplayClock::epoch() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return epoch_;
}

std::string ReplayClock::name() const { return "replay"; }

bool ReplayClock::tryAdvanceTo(RuntimeTime target) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (target < now_) {
        ++rejectedAdvanceCount_;
        return false;
    }
    if (target > now_) {
        now_ = target;
        dataAvailable_ = false;
    }
    ++acceptedAdvanceCount_;
    return true;
}

void ReplayClock::advanceTo(RuntimeTime target) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (target < now_) {
        ++rejectedAdvanceCount_;
        throw std::invalid_argument("ReplayClock::advanceTo rejects backward time: target=" +
                                    std::to_string(target.nanoseconds()) +
                                    " current=" + std::to_string(now_.nanoseconds()));
    }
    if (target > now_) {
        now_ = target;
        dataAvailable_ = false;
    }
    ++acceptedAdvanceCount_;
}

void ReplayClock::jumpTo(RuntimeTime target) {
    std::lock_guard<std::mutex> lock(mutex_);
    now_ = target;
    dataAvailable_ = false;
    ++epoch_;
    ++jumpCount_;
}

void ReplayClock::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    now_ = initialTime_;
    dataAvailable_ = false;
    ++epoch_;
    ++resetCount_;
}

void ReplayClock::reanchorTo(RuntimeTime target, std::uint64_t newEpoch) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (newEpoch <= epoch_) {
        throw std::invalid_argument("ReplayClock::reanchorTo requires newEpoch > current epoch: newEpoch=" +
                                    std::to_string(newEpoch) +
                                    " current=" + std::to_string(epoch_));
    }
    if (newEpoch < kInitialEpoch) {
        throw std::invalid_argument("ReplayClock::reanchorTo requires newEpoch >= 1");
    }
    now_ = target;
    epoch_ = newEpoch;
    dataAvailable_ = false;
    ++reanchorCount_;
}

RuntimeTime ReplayClock::initialTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialTime_;
}

std::uint64_t ReplayClock::initialEpoch() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialEpoch_;
}

bool ReplayClock::dataAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dataAvailable_;
}

void ReplayClock::setDataAvailable(bool available) {
    std::lock_guard<std::mutex> lock(mutex_);
    dataAvailable_ = available;
}

std::uint64_t ReplayClock::acceptedAdvanceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return acceptedAdvanceCount_;
}

std::uint64_t ReplayClock::rejectedAdvanceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return rejectedAdvanceCount_;
}

std::uint64_t ReplayClock::jumpCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return jumpCount_;
}

std::uint64_t ReplayClock::resetCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resetCount_;
}

std::uint64_t ReplayClock::reanchorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return reanchorCount_;
}

ReplayClock::Snapshot ReplayClock::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Snapshot result;
    result.now = now_;
    result.epoch = epoch_;
    result.dataAvailable = dataAvailable_;
    result.acceptedAdvanceCount = acceptedAdvanceCount_;
    result.rejectedAdvanceCount = rejectedAdvanceCount_;
    result.jumpCount = jumpCount_;
    result.resetCount = resetCount_;
    result.reanchorCount = reanchorCount_;
    return result;
}

}  // namespace boomBirds
