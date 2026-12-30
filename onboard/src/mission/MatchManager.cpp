#include "mission/MatchManager.hpp"

#include <cmath>

namespace boomBirds {
namespace {

constexpr const char* kDisabledReason = "disabled_by_config";
constexpr const char* kNotInitializedReason = "not_initialized";

}  // namespace

MatchManager::MatchManager(MatchConfig config) : config_(config) {
    if (!config_.enabled) {
        state_ = ModuleState::DisabledByConfig;
        reason_ = kDisabledReason;
    } else {
        state_ = ModuleState::NotInitialized;
        reason_ = kNotInitializedReason;
    }
}

void MatchManager::initialize() {
    if (!config_.enabled) {
        return;
    }
    if (state_ == ModuleState::Fault) {
        return;
    }
    state_ = ModuleState::Ok;
    reason_.clear();
}

void MatchManager::update(const MatchSample& sample, RuntimeTime now, Duration staleAfter) {
    if (!config_.enabled) {
        return;
    }
    if (state_ == ModuleState::Fault || state_ == ModuleState::NotInitialized ||
        state_ == ModuleState::DisabledByConfig) {
        return;
    }
    if (!sample.valid) {
        state_ = ModuleState::Fault;
        reason_ = "invalid_match_sample";
        return;
    }
    if (!std::isfinite(sample.remainingTimeS)) {
        state_ = ModuleState::Fault;
        reason_ = "non_finite_remaining_time";
        return;
    }
    const Duration age = now - sample.header.sampleTime;
    if (age < ZERO_DURATION) {
        state_ = ModuleState::Fault;
        reason_ = "future_match_sample";
        return;
    }
    if (age > staleAfter) {
        // Stale: keep the last accepted phase and remaining time; do not overwrite values.
        state_ = ModuleState::Stale;
        reason_ = "stale_match_sample";
        return;
    }
    phase_ = sample.phase;
    remainingTimeS_ = sample.remainingTimeS;
    state_ = ModuleState::Ok;
    reason_.clear();
}

void MatchManager::reportFault(const std::string& reason) {
    if (!config_.enabled) {
        return;
    }
    if (state_ == ModuleState::Fault) {
        return;  // keep the first latched fault reason
    }
    state_ = ModuleState::Fault;
    reason_ = reason.empty() ? "match_fault" : reason;
}

MatchStatus MatchManager::status() const {
    return MatchStatus{state_, phase_, remainingTimeS_, reason_};
}

}  // namespace boomBirds
