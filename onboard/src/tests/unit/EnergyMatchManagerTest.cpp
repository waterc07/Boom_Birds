#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "common/types/DataHeader.hpp"
#include "common/types/Time.hpp"
#include "mission/EnergyManager.hpp"
#include "mission/MatchManager.hpp"
#include "mission/ModuleState.hpp"

namespace boomBirds {
namespace {

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

[[nodiscard]] EnergySample energySample(double energyJ, double sampleSeconds, bool valid = true,
                                        bool headerValid = true) {
    EnergySample sample;
    sample.header.sampleTime = at(sampleSeconds);
    sample.header.valid = headerValid;
    sample.remainingEnergyJ = energyJ;
    sample.valid = valid;
    return sample;
}

[[nodiscard]] MatchSample matchSample(MatchPhase phase, double remainingSeconds, double sampleSeconds,
                                      bool valid = true, bool headerValid = true) {
    MatchSample sample;
    sample.header.sampleTime = at(sampleSeconds);
    sample.header.valid = headerValid;
    sample.phase = phase;
    sample.remainingTimeS = remainingSeconds;
    sample.valid = valid;
    return sample;
}

constexpr Duration kStaleAfter = milliseconds(100);

// ---------------------------------------------------------------------------
// EnergyManager
// ---------------------------------------------------------------------------

TEST(EnergyManagerTest, DisabledByConfigIgnoresInitializeUpdateAndFault) {
    EnergyManager manager;
    EXPECT_FALSE(manager.enabledByConfig());
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::DisabledByConfig);
    EXPECT_FALSE(status.remainingEnergyJ.has_value());
    EXPECT_FALSE(status.reason.empty());

    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::DisabledByConfig);

    manager.update(energySample(100.0, 10.0), at(10.05), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::DisabledByConfig);
    EXPECT_FALSE(status.remainingEnergyJ.has_value());

    manager.update(energySample(-5.0, 10.0, false), at(10.05), kStaleAfter);
    manager.update(energySample(50.0, 12.0), at(10.0), kStaleAfter);
    manager.reportFault("should_not_latch");
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::DisabledByConfig);
    EXPECT_EQ(status.reason, "disabled_by_config");
    EXPECT_FALSE(status.remainingEnergyJ.has_value());
}

TEST(EnergyManagerTest, EnabledStaysNotInitializedUntilInitialize) {
    EnergyManager manager(EnergyConfig{true});
    EXPECT_TRUE(manager.enabledByConfig());
    EXPECT_EQ(manager.status().state, ModuleState::NotInitialized);

    // Runtime updates before initialize() must not initialize, latch a fault or store a value.
    manager.update(energySample(100.0, 10.0), at(10.05), kStaleAfter);
    manager.update(energySample(-1.0, 10.0, false), at(10.05), kStaleAfter);
    manager.update(energySample(50.0, 12.0), at(10.0), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::NotInitialized);
    EXPECT_FALSE(status.remainingEnergyJ.has_value());

    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Ok);
    manager.update(energySample(100.0, 10.0), at(10.05), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 100.0);
}

TEST(EnergyManagerTest, FreshIsOkStaleIsStaleAndStaleDoesNotOverwriteValue) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();

    manager.update(energySample(100.0, 10.0), at(10.05), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 100.0);
    EXPECT_TRUE(status.reason.empty());

    // Boundary: age == staleAfter is still fresh.
    manager.update(energySample(90.0, 10.0), at(10.1), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 90.0);

    // Stale: state becomes Stale and the last accepted value is not overwritten.
    manager.update(energySample(5.0, 10.0), at(10.11), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 90.0);
    EXPECT_FALSE(status.reason.empty());

    manager.update(energySample(1.0, 10.0), at(20.0), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 90.0);

    // A fresh valid sample recovers Stale -> Ok and updates the value.
    manager.update(energySample(80.0, 10.95), at(11.0), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 80.0);
    EXPECT_TRUE(status.reason.empty());
}

TEST(EnergyManagerTest, StaleFirstSampleLeavesRemainingUnset) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();
    manager.update(energySample(42.0, 1.0), at(5.0), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    EXPECT_FALSE(status.remainingEnergyJ.has_value());
    EXPECT_FALSE(status.reason.empty());

    manager.update(energySample(43.0, 4.95), at(5.0), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 43.0);
}

TEST(EnergyManagerTest, InvalidNegativeNonFiniteAndFutureSamplesFaultAndLatch) {
    const auto expectFault = [](const EnergySample& sample, RuntimeTime now, const char* label) {
        SCOPED_TRACE(label);
        EnergyManager manager(EnergyConfig{true});
        manager.initialize();
        manager.update(sample, now, kStaleAfter);
        EnergyStatus status = manager.status();
        EXPECT_EQ(status.state, ModuleState::Fault);
        EXPECT_FALSE(status.reason.empty());
        EXPECT_NE(status.state, ModuleState::DisabledByConfig);

        // Fresh valid samples, reportFault and initialize() never clear a latched fault.
        manager.update(energySample(50.0, now.seconds()), now, kStaleAfter);
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
        manager.reportFault("late_fault");
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
        manager.initialize();
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
    };

    expectFault(energySample(50.0, 10.0, false), at(10.05), "sample.valid=false");
    expectFault(energySample(-1.0, 10.0), at(10.05), "negative energy");
    expectFault(energySample(-0.001, 10.0), at(10.05), "slightly negative energy");
    expectFault(energySample(std::numeric_limits<double>::quiet_NaN(), 10.0), at(10.05), "NaN energy");
    expectFault(energySample(std::numeric_limits<double>::infinity(), 10.0), at(10.05), "+inf energy");
    expectFault(energySample(-std::numeric_limits<double>::infinity(), 10.0), at(10.05), "-inf energy");
    expectFault(energySample(50.0, 10.5), at(10.0), "future sample timestamp");
}

TEST(EnergyManagerTest, FaultPreservesLastAcceptedValueAndReason) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();
    manager.update(energySample(55.0, 10.0), at(10.05), kStaleAfter);
    ASSERT_EQ(manager.status().state, ModuleState::Ok);

    manager.update(energySample(-3.0, 10.06), at(10.07), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_EQ(status.reason, "negative_remaining_energy");
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 55.0);

    manager.update(energySample(70.0, 10.1), at(10.1), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_EQ(status.reason, "negative_remaining_energy");
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 55.0);
}

TEST(EnergyManagerTest, ReportFaultLatchesCustomReasonAndSurvivesFreshSamplesAndInitialize) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();
    manager.update(energySample(42.0, 10.0), at(10.01), kStaleAfter);
    ASSERT_EQ(manager.status().state, ModuleState::Ok);

    manager.reportFault("thermal_limit");
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_EQ(status.reason, "thermal_limit");
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 42.0);

    // The first fault reason stays latched.
    manager.reportFault("second_fault");
    EXPECT_EQ(manager.status().reason, "thermal_limit");
    manager.update(energySample(99.0, 10.01), at(10.02), kStaleAfter);
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    EXPECT_EQ(manager.status().reason, "thermal_limit");
    EXPECT_DOUBLE_EQ(*manager.status().remainingEnergyJ, 42.0);
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    EXPECT_EQ(manager.status().reason, "thermal_limit");

    EnergyManager other(EnergyConfig{true});
    other.initialize();
    other.reportFault("");
    EXPECT_EQ(other.status().state, ModuleState::Fault);
    EXPECT_EQ(other.status().reason, "energy_fault");
}

TEST(EnergyManagerTest, ReportFaultBeforeInitializeStillLatchesFault) {
    EnergyManager manager(EnergyConfig{true});
    EXPECT_EQ(manager.status().state, ModuleState::NotInitialized);
    manager.reportFault("early_fault");
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    EXPECT_EQ(manager.status().reason, "early_fault");
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    manager.update(energySample(50.0, 10.0), at(10.01), kStaleAfter);
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
}

TEST(EnergyManagerTest, SampleValidityUsesSampleValidNotHeaderValid) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();
    manager.update(energySample(60.0, 10.0, true, false), at(10.01), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    ASSERT_TRUE(status.remainingEnergyJ.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingEnergyJ, 60.0);

    manager.update(energySample(60.0, 10.0, false, true), at(10.01), kStaleAfter);
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
}

TEST(EnergyManagerTest, StaleFollowedByInvalidSampleFaultsAndDoesNotBecomeDisabled) {
    EnergyManager manager(EnergyConfig{true});
    manager.initialize();
    manager.update(energySample(10.0, 1.0), at(5.0), kStaleAfter);
    ASSERT_EQ(manager.status().state, ModuleState::Stale);
    manager.update(energySample(10.0, 1.0, false), at(5.0), kStaleAfter);
    EnergyStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_NE(status.state, ModuleState::DisabledByConfig);
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
}

// ---------------------------------------------------------------------------
// MatchManager
// ---------------------------------------------------------------------------

TEST(MatchManagerTest, DisabledByConfigIgnoresInitializeUpdateAndFault) {
    MatchManager manager;
    EXPECT_FALSE(manager.enabledByConfig());
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::DisabledByConfig);
    EXPECT_EQ(status.phase, MatchPhase::Unknown);
    EXPECT_FALSE(status.remainingTimeS.has_value());
    EXPECT_FALSE(status.reason.empty());

    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::DisabledByConfig);
    manager.update(matchSample(MatchPhase::Running, 120.0, 10.0), at(10.05), kStaleAfter);
    manager.update(matchSample(MatchPhase::Finished, std::numeric_limits<double>::quiet_NaN(), 10.0, false),
                   at(10.05), kStaleAfter);
    manager.reportFault("should_not_latch");
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::DisabledByConfig);
    EXPECT_EQ(status.reason, "disabled_by_config");
    EXPECT_EQ(status.phase, MatchPhase::Unknown);
    EXPECT_FALSE(status.remainingTimeS.has_value());
}

TEST(MatchManagerTest, EnabledStaysNotInitializedUntilInitialize) {
    MatchManager manager(MatchConfig{true});
    EXPECT_TRUE(manager.enabledByConfig());
    EXPECT_EQ(manager.status().state, ModuleState::NotInitialized);

    manager.update(matchSample(MatchPhase::Running, 120.0, 10.0), at(10.05), kStaleAfter);
    manager.update(matchSample(MatchPhase::Running, -1.0, 10.0, false), at(10.05), kStaleAfter);
    manager.update(matchSample(MatchPhase::Finished, 0.0, 10.5), at(10.0), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::NotInitialized);
    EXPECT_EQ(status.phase, MatchPhase::Unknown);
    EXPECT_FALSE(status.remainingTimeS.has_value());

    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Ok);
    manager.update(matchSample(MatchPhase::Running, 120.0, 10.0), at(10.05), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 120.0);
}

TEST(MatchManagerTest, FreshIsOkStaleDoesNotOverwritePhaseOrRemainingTime) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();

    manager.update(matchSample(MatchPhase::Running, 120.0, 10.0), at(10.05), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 120.0);
    EXPECT_TRUE(status.reason.empty());

    // Boundary: age == staleAfter is still fresh.
    manager.update(matchSample(MatchPhase::Finished, 0.0, 10.0), at(10.1), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Finished);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 0.0);

    // Stale: state Stale; phase and remaining time are not overwritten.
    manager.update(matchSample(MatchPhase::Idle, 30.0, 10.0), at(10.11), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    EXPECT_EQ(status.phase, MatchPhase::Finished);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 0.0);
    EXPECT_FALSE(status.reason.empty());

    manager.update(matchSample(MatchPhase::Idle, 1.0, 10.0), at(20.0), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    EXPECT_EQ(status.phase, MatchPhase::Finished);
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 0.0);

    // A fresh valid sample recovers Stale -> Ok and updates phase/remaining.
    manager.update(matchSample(MatchPhase::Running, 45.0, 10.95), at(11.0), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 45.0);
}

TEST(MatchManagerTest, StaleFirstSampleLeavesPhaseUnknownAndRemainingUnset) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();
    manager.update(matchSample(MatchPhase::Running, 120.0, 10.0), at(10.5), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Stale);
    EXPECT_EQ(status.phase, MatchPhase::Unknown);
    EXPECT_FALSE(status.remainingTimeS.has_value());

    manager.update(matchSample(MatchPhase::Running, 119.0, 10.45), at(10.5), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 119.0);
}

TEST(MatchManagerTest, InvalidNonFiniteAndFutureSamplesFaultAndLatch) {
    const auto expectFault = [](const MatchSample& sample, RuntimeTime now, const char* label) {
        SCOPED_TRACE(label);
        MatchManager manager(MatchConfig{true});
        manager.initialize();
        // Establish known values first so we can verify a fault does not overwrite them.
        manager.update(matchSample(MatchPhase::Running, 100.0, 10.0), at(10.01), kStaleAfter);
        ASSERT_EQ(manager.status().state, ModuleState::Ok);

        manager.update(sample, now, kStaleAfter);
        MatchStatus status = manager.status();
        EXPECT_EQ(status.state, ModuleState::Fault);
        EXPECT_FALSE(status.reason.empty());
        EXPECT_EQ(status.phase, MatchPhase::Running);
        ASSERT_TRUE(status.remainingTimeS.has_value());
        EXPECT_DOUBLE_EQ(*status.remainingTimeS, 100.0);
        EXPECT_NE(status.state, ModuleState::DisabledByConfig);

        // Fresh samples, reportFault and initialize() never clear a latched fault.
        manager.update(matchSample(MatchPhase::Finished, 12.0, now.seconds()), now, kStaleAfter);
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
        EXPECT_EQ(manager.status().phase, MatchPhase::Running);
        EXPECT_DOUBLE_EQ(*manager.status().remainingTimeS, 100.0);
        manager.reportFault("late_fault");
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
        manager.initialize();
        EXPECT_EQ(manager.status().state, ModuleState::Fault);
    };

    expectFault(matchSample(MatchPhase::Finished, 12.0, 10.0, false), at(10.05), "sample.valid=false");
    expectFault(matchSample(MatchPhase::Finished, std::numeric_limits<double>::quiet_NaN(), 10.0),
                at(10.05), "NaN remaining time");
    expectFault(matchSample(MatchPhase::Finished, std::numeric_limits<double>::infinity(), 10.0),
                at(10.05), "+inf remaining time");
    expectFault(matchSample(MatchPhase::Finished, -std::numeric_limits<double>::infinity(), 10.0),
                at(10.05), "-inf remaining time");
    expectFault(matchSample(MatchPhase::Finished, 12.0, 10.5), at(10.0), "future sample timestamp");
}

TEST(MatchManagerTest, NegativeRemainingTimeIsFiniteAndAccepted) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();
    manager.update(matchSample(MatchPhase::Running, -5.0, 10.0), at(10.01), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, -5.0);
}

TEST(MatchManagerTest, ReportFaultLatchesCustomReasonAndKeepsLastPhaseAndTime) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();
    manager.update(matchSample(MatchPhase::Running, 100.0, 10.0), at(10.01), kStaleAfter);
    ASSERT_EQ(manager.status().state, ModuleState::Ok);

    manager.reportFault("match_comm_lost");
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_EQ(status.reason, "match_comm_lost");
    EXPECT_EQ(status.phase, MatchPhase::Running);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 100.0);

    manager.reportFault("second_fault");
    EXPECT_EQ(manager.status().reason, "match_comm_lost");
    manager.update(matchSample(MatchPhase::Finished, 8.0, 10.02), at(10.03), kStaleAfter);
    status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_EQ(status.phase, MatchPhase::Running);
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 100.0);
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);

    MatchManager other(MatchConfig{true});
    other.initialize();
    other.reportFault("");
    EXPECT_EQ(other.status().state, ModuleState::Fault);
    EXPECT_EQ(other.status().reason, "match_fault");
}

TEST(MatchManagerTest, ReportFaultBeforeInitializeStillLatchesFault) {
    MatchManager manager(MatchConfig{true});
    EXPECT_EQ(manager.status().state, ModuleState::NotInitialized);
    manager.reportFault("early_fault");
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    EXPECT_EQ(manager.status().reason, "early_fault");
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    manager.update(matchSample(MatchPhase::Running, 50.0, 10.0), at(10.01), kStaleAfter);
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
}

TEST(MatchManagerTest, SampleValidityUsesSampleValidNotHeaderValidAndPhasePropagates) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();
    manager.update(matchSample(MatchPhase::Idle, 5.0, 10.0, true, false), at(10.01), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Ok);
    EXPECT_EQ(status.phase, MatchPhase::Idle);
    ASSERT_TRUE(status.remainingTimeS.has_value());
    EXPECT_DOUBLE_EQ(*status.remainingTimeS, 5.0);

    manager.update(matchSample(MatchPhase::Finished, 0.0, 10.02), at(10.03), kStaleAfter);
    EXPECT_EQ(manager.status().phase, MatchPhase::Finished);
    manager.update(matchSample(MatchPhase::Running, 90.0, 10.04), at(10.05), kStaleAfter);
    EXPECT_EQ(manager.status().phase, MatchPhase::Running);

    manager.update(matchSample(MatchPhase::Finished, 90.0, 10.06, false, true), at(10.07), kStaleAfter);
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
    EXPECT_EQ(manager.status().phase, MatchPhase::Running);
}

TEST(MatchManagerTest, StaleFollowedByInvalidSampleFaultsAndDoesNotBecomeDisabled) {
    MatchManager manager(MatchConfig{true});
    manager.initialize();
    manager.update(matchSample(MatchPhase::Running, 10.0, 1.0), at(5.0), kStaleAfter);
    ASSERT_EQ(manager.status().state, ModuleState::Stale);
    manager.update(matchSample(MatchPhase::Running, 10.0, 1.0, false), at(5.0), kStaleAfter);
    MatchStatus status = manager.status();
    EXPECT_EQ(status.state, ModuleState::Fault);
    EXPECT_NE(status.state, ModuleState::DisabledByConfig);
    manager.initialize();
    EXPECT_EQ(manager.status().state, ModuleState::Fault);
}

}  // namespace
}  // namespace boomBirds
