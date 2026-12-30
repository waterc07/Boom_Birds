#include "mission/EnergyManager.hpp"

#include <cmath>

namespace boomBirds {
namespace {

constexpr const char* kDisabledReason = "disabled_by_config";
constexpr const char* kNotInitializedReason = "not_initialized";

}  // namespace

EnergyManager::EnergyManager(EnergyConfig config) : config_(config) {
    if (!config_.enabled) {
        state_ = ModuleState::DisabledByConfig;
        reason_ = kDisabledReason;
    } else {
        state_ = ModuleState::NotInitialized;
        reason_ = kNotInitializedReason;
    }
}

void EnergyManager::initialize() {
    // DisabledByConfig comes only from configuration; a latched Fault is never cleared by init.
    if (!config_.enabled) {
        return;
    }
    if (state_ == ModuleState::Fault) {
        return;
    }
    state_ = ModuleState::Ok;
    reason_.clear();
}

void EnergyManager::update(const EnergySample& sample, RuntimeTime now, Duration staleAfter) {
    // Configuration-disabled modules ignore all runtime inputs and stay DisabledByConfig.
    if (!config_.enabled) {
        return;
    }
    // Fault is latched and NotInitialized is only left through initialize().
    if (state_ == ModuleState::Fault || state_ == ModuleState::NotInitialized ||
        state_ == ModuleState::DisabledByConfig) {
        return;
    }
    if (!sample.valid) {
        state_ = ModuleState::Fault;
        reason_ = "invalid_energy_sample";
        return;
    }
    if (!std::isfinite(sample.remainingEnergyJ)) {
        state_ = ModuleState::Fault;
        reason_ = "non_finite_remaining_energy";
        return;
    }
    if (sample.remainingEnergyJ < 0.0) {
        state_ = ModuleState::Fault;
        reason_ = "negative_remaining_energy";
        return;
    }
    const Duration age = now - sample.header.sampleTime;
    if (age < ZERO_DURATION) {
        // Future timestamp: cannot be a fresh measurement in this time base.
        state_ = ModuleState::Fault;
        reason_ = "future_energy_sample";
        return;
    }
    if (age > staleAfter) {
        // Stale sample is a runtime condition, not a fault: keep the last accepted value.
        state_ = ModuleState::Stale;
        reason_ = "stale_energy_sample";
        return;
    }
    remainingEnergyJ_ = sample.remainingEnergyJ;
    state_ = ModuleState::Ok;
    reason_.clear();
}

void EnergyManager::reportFault(const std::string& reason) {
    if (!config_.enabled) {
        return;
    }
    if (state_ == ModuleState::Fault) {
        return;  // keep the first latched fault reason
    }
    state_ = ModuleState::Fault;
    reason_ = reason.empty() ? "energy_fault" : reason;
}

EnergyStatus EnergyManager::status() const {
    return EnergyStatus{state_, remainingEnergyJ_, reason_};
}

}  // namespace boomBirds
