#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "flight/ControlIngress.hpp"
#include "flight/LandingEkfHeight.hpp"
#include "flight/LandingEkfProjection.hpp"
#include "flight/LandingEkfReference.hpp"
#include "flight/Px4Target.hpp"
#include "flight/TelemetryBudget.hpp"

namespace boomBirds::legacy {
namespace {

constexpr double kPi = 3.14159265358979323846;

template <typename Fn>
std::string invalidArgumentMessage(Fn&& fn) {
    try {
        fn();
    } catch (const std::invalid_argument& error) {
        return error.what();
    } catch (...) {
        return "<other-exception>";
    }
    return {};
}

std::array<double, 4> canonicalizeWxyz(std::array<double, 4> value) {
    std::size_t dominant = 0;
    for (std::size_t index = 1; index < value.size(); ++index) {
        if (std::fabs(value[index]) > std::fabs(value[dominant])) {
            dominant = index;
        }
    }
    if (value[dominant] < 0.0) {
        for (double& component : value) {
            component = -component;
        }
    }
    return value;
}

std::array<double, 4> canonicalWxyz(const Quaternion& q) {
    return canonicalizeWxyz({q.w(), q.x(), q.y(), q.z()});
}

void expectAttitudeTarget(const AttitudeTarget& actual, double stamp,
                          std::array<double, 4> expectedWxyz, double thrust,
                          std::optional<double> yawRate) {
    EXPECT_DOUBLE_EQ(actual.stamp, stamp);
    const std::array<double, 4> got = canonicalWxyz(actual.quaternionWxyz);
    const std::array<double, 4> want = canonicalizeWxyz(expectedWxyz);
    for (std::size_t index = 0; index < want.size(); ++index) {
        EXPECT_NEAR(got[index], want[index], 1.0e-12) << "component " << index;
    }
    EXPECT_DOUBLE_EQ(actual.thrust, thrust);
    if (yawRate.has_value()) {
        ASSERT_TRUE(actual.yawRate.has_value());
        EXPECT_DOUBLE_EQ(*actual.yawRate, *yawRate);
    } else {
        EXPECT_FALSE(actual.yawRate.has_value());
    }
}

// ---------------------------------------------------------------------------
// telemetry_budget.py
// ---------------------------------------------------------------------------

// pymavlink 2.4.49 development 方言的 unpacker.size（旧 test_telemetry_budget.py 的同源输入）。
const TelemetryPayloadSizes kMavlinkSizes{
    {0, 9},   {1, 31},  {2, 12},  {30, 28}, {32, 28}, {84, 53}, {85, 51}, {105, 63},
    {111, 16}, {132, 39}, {147, 54}, {230, 42}, {245, 2}, {331, 233}, {436, 9},
};

const TelemetryStream* findStream(const std::vector<TelemetryStream>& streams, int messageId) {
    for (const TelemetryStream& stream : streams) {
        if (stream.messageId == messageId) {
            return &stream;
        }
    }
    return nullptr;
}

TEST(TelemetryBudgetTest, ObservationIntervalsMatchLegacyGold) {
    const TelemetryIntervals companion{{30, 50000.0}, {32, 500000.0}, {245, 1000000.0},
                                       {436, 1000000.0}, {331, 1000000.0}};
    EXPECT_EQ(observationIntervals(), companion);

    TelemetryIntervals companionSih = companion;
    companionSih[30] = 20000.0;
    companionSih[32] = 20000.0;
    EXPECT_EQ(observationIntervals("companion_attitude", true), companionSih);

    TelemetryIntervals companionEkf = companion;
    companionEkf[331] = 50000.0;
    companionEkf[230] = 50000.0;
    EXPECT_EQ(observationIntervals("companion_attitude", false, false, true), companionEkf);

    const TelemetryIntervals companionPlatform{{30, 50000.0}, {32, 50000.0}, {85, 50000.0},
                                               {230, 100000.0}, {245, 1000000.0},
                                               {331, 1000000.0}, {436, 1000000.0}};
    EXPECT_EQ(observationIntervals("companion_attitude", false, true), companionPlatform);
    // platform 后 ekf 的 min(230, 50000) 生效：230 回落到 50 ms。
    TelemetryIntervals companionPlatformEkf = companionPlatform;
    companionPlatformEkf[331] = 50000.0;
    companionPlatformEkf[230] = 50000.0;
    EXPECT_EQ(observationIntervals("companion_attitude", false, true, true), companionPlatformEkf);

    const TelemetryIntervals px4Velocity{{30, 20000.0}, {32, 50000.0}, {230, 50000.0},
                                         {245, 200000.0}, {331, 100000.0}, {436, 100000.0}};
    EXPECT_EQ(observationIntervals("px4_velocity"), px4Velocity);
    TelemetryIntervals px4Platform = px4Velocity;
    px4Platform[85] = 50000.0;
    px4Platform[230] = 100000.0;
    EXPECT_EQ(observationIntervals("px4_velocity", false, true), px4Platform);

    const TelemetryIntervals unknownDefault{{30, 20000.0}, {32, 20000.0}, {245, 1000000.0},
                                            {436, 100000.0}, {331, 100000.0}};
    EXPECT_EQ(observationIntervals("unknown_mode"), unknownDefault);
    TelemetryIntervals unknownEkf = unknownDefault;
    unknownEkf[331] = 50000.0;
    unknownEkf[230] = 50000.0;
    EXPECT_EQ(observationIntervals("unknown_mode", false, false, true), unknownEkf);
}

TEST(TelemetryBudgetTest, CompanionAttitudeBudgetGoldVectors) {
    const TelemetryBudgetReport low = budgetReport(115200.0, 8000.0, kMavlinkSizes);
    EXPECT_EQ(low.status, "BUDGET_INSUFFICIENT");
    EXPECT_DOUBLE_EQ(low.baud, 115200.0);
    EXPECT_DOUBLE_EQ(low.mavRateBytesPerSecond, 8000.0);
    EXPECT_FALSE(low.signedFrames);
    EXPECT_DOUBLE_EQ(low.reserve, 0.2);
    EXPECT_DOUBLE_EQ(low.requiredMaxBytesPerSecond, 12099.0);
    EXPECT_DOUBLE_EQ(low.usableBytesPerSecond, 6400.0);
    EXPECT_FALSE(low.uplink.has_value());
    EXPECT_EQ(low.limitations,
              "Full payload upper bound; verify actual frames, all other streams and source timestamps on device.");
    ASSERT_EQ(low.streams.size(), 13U);
    EXPECT_EQ(low.streams.front().messageId, 0);
    EXPECT_EQ(low.streams.back().messageId, 436);
    ASSERT_NE(findStream(low.streams, 105), nullptr);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 105)->requestedHz, 50.0);
    EXPECT_EQ(findStream(low.streams, 105)->maxFrameBytes, 75);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 105)->bytesPerSecond, 3750.0);
    ASSERT_NE(findStream(low.streams, 331), nullptr);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 331)->requestedHz, 20.0);
    EXPECT_EQ(findStream(low.streams, 331)->maxFrameBytes, 245);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 331)->bytesPerSecond, 4900.0);
    ASSERT_NE(findStream(low.streams, 230), nullptr);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 230)->requestedHz, 20.0);
    EXPECT_EQ(findStream(low.streams, 230)->maxFrameBytes, 54);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 230)->bytesPerSecond, 1080.0);
    ASSERT_NE(findStream(low.streams, 32), nullptr);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 32)->requestedHz, 2.0);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 32)->bytesPerSecond, 80.0);
    ASSERT_NE(findStream(low.streams, 245), nullptr);
    EXPECT_EQ(findStream(low.streams, 245)->maxFrameBytes, 14);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 245)->bytesPerSecond, 14.0);
    ASSERT_NE(findStream(low.streams, 436), nullptr);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 436)->requestedHz, 1.0);
    EXPECT_EQ(findStream(low.streams, 436)->maxFrameBytes, 21);
    EXPECT_DOUBLE_EQ(findStream(low.streams, 436)->bytesPerSecond, 21.0);

    const TelemetryBudgetReport ok = budgetReport(230400.0, 16000.0, kMavlinkSizes);
    EXPECT_EQ(ok.status, "BUDGET_OK_UNVERIFIED");
    EXPECT_DOUBLE_EQ(ok.requiredMaxBytesPerSecond, 12099.0);
    EXPECT_DOUBLE_EQ(ok.usableBytesPerSecond, 12800.0);
    EXPECT_EQ(budgetReport(230400.0, 8000.0, kMavlinkSizes).status, "BUDGET_INSUFFICIENT");
}

TEST(TelemetryBudgetTest, PlatformAndSigningOverheadAreAccountedFor) {
    const TelemetryBudgetReport basic = budgetReport(230400.0, 16000.0, kMavlinkSizes);
    const TelemetryBudgetReport platform =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, true);
    const TelemetryBudgetReport signedReport =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, true, true);
    EXPECT_DOUBLE_EQ(basic.requiredMaxBytesPerSecond, 12099.0);
    EXPECT_DOUBLE_EQ(platform.requiredMaxBytesPerSecond, 14079.0);
    EXPECT_DOUBLE_EQ(signedReport.requiredMaxBytesPerSecond, 16497.0);
    EXPECT_LT(basic.requiredMaxBytesPerSecond, platform.requiredMaxBytesPerSecond);
    EXPECT_LT(platform.requiredMaxBytesPerSecond, signedReport.requiredMaxBytesPerSecond);
    EXPECT_EQ(basic.status, "BUDGET_OK_UNVERIFIED");
    EXPECT_EQ(platform.status, "BUDGET_INSUFFICIENT");
    EXPECT_EQ(signedReport.status, "BUDGET_INSUFFICIENT");
    EXPECT_DOUBLE_EQ(platform.usableBytesPerSecond, 12800.0);
    EXPECT_EQ(findStream(basic.streams, 85), nullptr);
    ASSERT_NE(findStream(platform.streams, 85), nullptr);
    EXPECT_DOUBLE_EQ(findStream(platform.streams, 85)->requestedHz, 20.0);
    EXPECT_EQ(findStream(platform.streams, 85)->maxFrameBytes, 63);
    EXPECT_DOUBLE_EQ(findStream(platform.streams, 85)->bytesPerSecond, 1260.0);
    ASSERT_NE(findStream(signedReport.streams, 85), nullptr);
    EXPECT_EQ(findStream(signedReport.streams, 85)->maxFrameBytes, 76);
    EXPECT_DOUBLE_EQ(findStream(signedReport.streams, 85)->bytesPerSecond, 1520.0);
    EXPECT_TRUE(signedReport.signedFrames);
    EXPECT_EQ(observationIntervals("companion_attitude")[331], 1000000.0);
    EXPECT_EQ(observationIntervals("companion_attitude", true)[32], 20000.0);
    EXPECT_EQ(observationIntervals("companion_attitude", false, false, true)[331], 50000.0);
}

TEST(TelemetryBudgetTest, Px4VelocityModeAccountsForUplinkSeparately) {
    const TelemetryBudgetReport report =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, false, false, 0.2, "px4_velocity");
    EXPECT_EQ(report.status, "BUDGET_OK_UNVERIFIED");
    EXPECT_DOUBLE_EQ(report.requiredMaxBytesPerSecond, 11814.0);
    EXPECT_DOUBLE_EQ(report.usableBytesPerSecond, 12800.0);
    ASSERT_TRUE(report.uplink.has_value());
    EXPECT_DOUBLE_EQ(report.uplink->requiredMaxBytesPerSecond, 16081.0);
    EXPECT_DOUBLE_EQ(report.uplink->usableBytesPerSecond, 18432.0);
    ASSERT_EQ(report.uplink->streams.size(), 4U);
    EXPECT_EQ(report.uplink->streams[0].messageId, 331);
    EXPECT_DOUBLE_EQ(report.uplink->streams[0].requestedHz, 50.0);
    EXPECT_EQ(report.uplink->streams[0].maxFrameBytes, 245);
    EXPECT_DOUBLE_EQ(report.uplink->streams[0].bytesPerSecond, 12250.0);
    EXPECT_EQ(report.uplink->streams[1].messageId, 84);
    EXPECT_EQ(report.uplink->streams[1].maxFrameBytes, 65);
    EXPECT_DOUBLE_EQ(report.uplink->streams[1].bytesPerSecond, 3250.0);
    EXPECT_EQ(report.uplink->streams[2].messageId, 111);
    EXPECT_EQ(report.uplink->streams[2].maxFrameBytes, 28);
    EXPECT_DOUBLE_EQ(report.uplink->streams[2].bytesPerSecond, 560.0);
    EXPECT_EQ(report.uplink->streams[3].messageId, 0);
    EXPECT_EQ(report.uplink->streams[3].maxFrameBytes, 21);
    EXPECT_DOUBLE_EQ(report.uplink->streams[3].bytesPerSecond, 21.0);

    const TelemetryBudgetReport low =
        budgetReport(115200.0, 8000.0, kMavlinkSizes, false, false, 0.2, "px4_velocity");
    EXPECT_EQ(low.status, "BUDGET_INSUFFICIENT");
    ASSERT_TRUE(low.uplink.has_value());
    EXPECT_DOUBLE_EQ(low.uplink->usableBytesPerSecond, 9216.0);
    EXPECT_DOUBLE_EQ(low.uplink->requiredMaxBytesPerSecond, 16081.0);

    // 下行容量足够（12000 >= 11814）但上行不足（16081 > 12000）时仍必须判为不足。
    const TelemetryBudgetReport uplinkLimited =
        budgetReport(150000.0, 30000.0, kMavlinkSizes, false, false, 0.2, "px4_velocity");
    EXPECT_EQ(uplinkLimited.status, "BUDGET_INSUFFICIENT");
    EXPECT_DOUBLE_EQ(uplinkLimited.requiredMaxBytesPerSecond, 11814.0);
    EXPECT_DOUBLE_EQ(uplinkLimited.usableBytesPerSecond, 12000.0);
    ASSERT_TRUE(uplinkLimited.uplink.has_value());
    EXPECT_DOUBLE_EQ(uplinkLimited.uplink->usableBytesPerSecond, 12000.0);
    EXPECT_DOUBLE_EQ(uplinkLimited.uplink->requiredMaxBytesPerSecond, 16081.0);

    const TelemetryBudgetReport platform =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, true, false, 0.2, "px4_velocity");
    EXPECT_EQ(platform.status, "BUDGET_OK_UNVERIFIED");
    EXPECT_DOUBLE_EQ(platform.requiredMaxBytesPerSecond, 12534.0);
    EXPECT_DOUBLE_EQ(platform.usableBytesPerSecond, 12800.0);
}

TEST(TelemetryBudgetTest, InvalidBudgetInputsAreRejected) {
    const auto errorFor = [](double baud, double rate, double reserve) {
        return invalidArgumentMessage([&] {
            (void)budgetReport(baud, rate, kMavlinkSizes, false, false, reserve);
        });
    };
    const std::vector<std::tuple<double, double, double>> invalid{
        {0.0, 8000.0, 0.2},
        {115200.0, 0.0, 0.2},
        {115200.0, 8000.0, 1.0},
        {115200.0, 8000.0, -0.1},
        {std::numeric_limits<double>::quiet_NaN(), 8000.0, 0.2},
        {115200.0, std::numeric_limits<double>::quiet_NaN(), 0.2},
        {115200.0, 8000.0, std::numeric_limits<double>::quiet_NaN()},
        {std::numeric_limits<double>::infinity(), 8000.0, 0.2},
        {115200.0, std::numeric_limits<double>::infinity(), 0.2},
        {115200.0, 8000.0, std::numeric_limits<double>::infinity()},
    };
    for (const auto& [baud, rate, reserve] : invalid) {
        EXPECT_EQ(errorFor(baud, rate, reserve),
                  "baud/mavRate must be positive; reserve must be in [0,1)");
    }
    EXPECT_EQ(errorFor(115200.0, 8000.0, 0.999).empty(), true);
    EXPECT_EQ(errorFor(115200.0, 8000.0, 0.0).empty(), true);
}

TEST(TelemetryBudgetTest, MissingPayloadSizesAndCapacityBoundaries) {
    TelemetryPayloadSizes no331 = kMavlinkSizes;
    no331.erase(331);
    EXPECT_EQ(invalidArgumentMessage([&] { (void)budgetReport(230400.0, 16000.0, no331); }),
              "missing_payload_size:331");
    TelemetryPayloadSizes no84 = kMavlinkSizes;
    no84.erase(84);
    EXPECT_EQ(invalidArgumentMessage([&] {
                  (void)budgetReport(230400.0, 16000.0, no84, false, false, 0.2, "px4_velocity");
              }),
              "missing_payload_size:84");

    const TelemetryBudgetReport reserveZero =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, false, false, 0.0);
    EXPECT_DOUBLE_EQ(reserveZero.usableBytesPerSecond, 16000.0);
    EXPECT_EQ(reserveZero.status, "BUDGET_OK_UNVERIFIED");

    const TelemetryBudgetReport mavRateLimited =
        budgetReport(230400.0, 1000.0, kMavlinkSizes);
    EXPECT_DOUBLE_EQ(mavRateLimited.usableBytesPerSecond, 800.0);
    EXPECT_EQ(mavRateLimited.status, "BUDGET_INSUFFICIENT");

    const TelemetryBudgetReport baudLimited = budgetReport(10000.0, 100000.0, kMavlinkSizes);
    EXPECT_DOUBLE_EQ(baudLimited.usableBytesPerSecond, 800.0);
    EXPECT_EQ(baudLimited.status, "BUDGET_INSUFFICIENT");

    const TelemetryBudgetReport halfReserve =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, false, false, 0.5);
    EXPECT_DOUBLE_EQ(halfReserve.usableBytesPerSecond, 8000.0);
    EXPECT_EQ(halfReserve.status, "BUDGET_INSUFFICIENT");

    // 16000 * 0.75 = 12000 < 12099：0.25 reserve 不足；0.24 -> 12160 足够。
    const TelemetryBudgetReport quarterReserve =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, false, false, 0.25);
    EXPECT_DOUBLE_EQ(quarterReserve.usableBytesPerSecond, 12000.0);
    EXPECT_EQ(quarterReserve.status, "BUDGET_INSUFFICIENT");
    const TelemetryBudgetReport reserve24 =
        budgetReport(230400.0, 16000.0, kMavlinkSizes, false, false, 0.24);
    EXPECT_DOUBLE_EQ(reserve24.usableBytesPerSecond, 12160.0);
    EXPECT_EQ(reserve24.status, "BUDGET_OK_UNVERIFIED");
}

// ---------------------------------------------------------------------------
// rmuc2027_flight_core.py: limit / px4Target / AttitudeTarget / groundTarget
// ---------------------------------------------------------------------------

TEST(Px4TargetTest, Px4TargetMatchesLegacyGoldVectors) {
    struct Case {
        double stamp;
        std::array<double, 4> control;
        std::optional<double> yawFeed;
        double offset;
        std::array<double, 4> wxyz;
        double thrust;
        std::optional<double> rate;
    };
    const std::vector<Case> cases{
        {2.12, {0.21, -0.06, 0.87, 0.32}, 0.5, 0.0,
         {0.900144892712218, 0.10757451340290021, -0.01709475038267718, -0.4217519006472794},
         0.32, -0.5},
        {1.0, {0.0, 0.0, 0.0, 0.3}, std::nullopt, 0.0, {1.0, 0.0, 0.0, 0.0}, 0.3, std::nullopt},
        {1.0, {0.21, -0.06, 0.87, 0.32}, std::nullopt, 1.9407963267948967,
         {0.8565478209654471, 0.07488154743369665, 0.07910284620955073, 0.5044415961980409},
         0.32, std::nullopt},
        {1.0, {0.21, -0.06, 0.87, 0.0}, std::nullopt, 0.0,
         {0.900144892712218, 0.10757451340290021, -0.01709475038267718, -0.4217519006472794},
         0.0, std::nullopt},
        {1.0, {0.21, -0.06, 0.87, 0.78}, std::nullopt, 0.0,
         {0.900144892712218, 0.10757451340290021, -0.01709475038267718, -0.4217519006472794},
         0.78, std::nullopt},
        {5.5, {0.3, 0.2, -2.8, 0.5}, 1.25, -0.4,
         {0.3425938995803828, 0.14588335173772704, 0.10281714785806398, 0.9223752499728113},
         0.5, -1.25},
        {5.5, {-0.3, -0.2, 2.8, 0.5}, -1.25, 0.4,
         {0.3704039314749553, 0.03812426906608708, 0.1743555514346388, -0.9115632777487233},
         0.5, 1.25},
        {0.0, {0.0, 0.0, 3.141592653589793, 0.3}, 0.0, 0.0,
         {6.123233995736766e-17, 0.0, 0.0, -1.0}, 0.3, 0.0},
    };
    for (const Case& item : cases) {
        const AttitudeTarget actual = px4Target(item.stamp, item.control, item.yawFeed, item.offset);
        expectAttitudeTarget(actual, item.stamp, item.wxyz, item.thrust, item.rate);
    }
    // 显式参数重载与数组重载等价；yawFeed 取负。
    const AttitudeTarget explicitForm = px4Target(2.12, 0.21, -0.06, 0.87, 0.32, 0.5, 0.0);
    expectAttitudeTarget(explicitForm, 2.12,
                         {0.900144892712218, 0.10757451340290021, -0.01709475038267718,
                          -0.4217519006472794},
                         0.32, -0.5);
}

TEST(Px4TargetTest, Px4TargetValidatesInputsThrustBoundsAndYawFeed) {
    const auto errorFor = [](double stamp, std::array<double, 4> control,
                             std::optional<double> yawFeed = std::nullopt,
                             double offset = 0.0) {
        return invalidArgumentMessage(
            [&] { (void)px4Target(stamp, control, yawFeed, offset); });
    };
    const std::array<double, 4> good{0.21, -0.06, 0.87, 0.32};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ(errorFor(nan, good), "invalid attitude target");
    EXPECT_EQ(errorFor(inf, good), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {nan, 0.0, 0.0, 0.3}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, inf, 0.0, 0.3}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, 0.0, nan, 0.3}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, 0.0, 0.0, nan}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, 0.0, 0.0, -0.01}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, 0.0, 0.0, 0.7801}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, {0.0, 0.0, 0.0, inf}), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, good, std::nullopt, nan), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, good, std::nullopt, inf), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, good, nan), "invalid attitude target");
    EXPECT_EQ(errorFor(1.0, good, inf), "invalid attitude target");

    // 闭区间边界 0 与 0.78 必须接受；无 yawFeed 时 yawRate=nullopt，有 yawFeed 时取负。
    const AttitudeTarget zero = px4Target(1.0, {0.0, 0.0, 0.0, 0.0});
    EXPECT_DOUBLE_EQ(zero.thrust, 0.0);
    EXPECT_FALSE(zero.yawRate.has_value());
    const AttitudeTarget maximum = px4Target(1.0, {0.0, 0.0, 0.0, 0.78});
    EXPECT_DOUBLE_EQ(maximum.thrust, 0.78);
    const AttitudeTarget feed = px4Target(1.0, {0.1, 0.2, 0.3, 0.4}, 0.5);
    ASSERT_TRUE(feed.yawRate.has_value());
    EXPECT_DOUBLE_EQ(*feed.yawRate, -0.5);
    const AttitudeTarget feedZero = px4Target(1.0, {0.0, 0.0, 0.0, 0.3}, 0.0);
    ASSERT_TRUE(feedZero.yawRate.has_value());
    EXPECT_DOUBLE_EQ(*feedZero.yawRate, 0.0);
    const AttitudeTarget negativeFeed = px4Target(1.0, {0.0, 0.0, 0.0, 0.3}, -1.25);
    ASSERT_TRUE(negativeFeed.yawRate.has_value());
    EXPECT_DOUBLE_EQ(*negativeFeed.yawRate, 1.25);
}

TEST(Px4TargetTest, GroundTargetDerivesCurrentYawAtZeroThrust) {
    const Matrix3 identity = Matrix3::Identity();
    const Matrix3 yaw30 = Eigen::AngleAxisd(0.3, Vec3::UnitZ()).toRotationMatrix();
    const Matrix3 yawPi = Eigen::AngleAxisd(kPi, Vec3::UnitZ()).toRotationMatrix();
    const Matrix3 yawNeg120 = Eigen::AngleAxisd(-2.1, Vec3::UnitZ()).toRotationMatrix();
    const Quaternion rpyQuaternion =
        rotationFromYaw(0.7) * Quaternion{Eigen::AngleAxisd{-0.2, Vec3::UnitY()}} *
        Quaternion{Eigen::AngleAxisd{0.1, Vec3::UnitX()}};
    const Matrix3 rpy = rpyQuaternion.toRotationMatrix();
    struct Case {
        Matrix3 rotation;
        std::array<double, 4> wxyz;
    };
    const std::vector<Case> cases{
        {identity, {1.0, 0.0, 0.0, 0.0}},
        {yaw30, {0.9887710779360422, 0.0, 0.0, -0.14943813247359924}},
        {yawPi, {6.123233995736766e-17, 0.0, 0.0, -1.0}},
        {yawNeg120, {0.49757104789172696, 0.0, 0.0, 0.867423225594017}},
        {rpy, {0.9393727128473789, 0.0, 0.0, -0.34289780745545134}},
    };
    for (const Case& item : cases) {
        const AttitudeTarget target = groundTarget(3.25, item.rotation);
        expectAttitudeTarget(target, 3.25, item.wxyz, 0.0, std::nullopt);
    }
    // 只取当前 yaw；与直接 px4Target(0,0,atan2(R10,R00),0) 一致。
    const AttitudeTarget direct =
        px4Target(2.0, 0.0, 0.0, std::atan2(rpy(1, 0), rpy(0, 0)), 0.0);
    expectAttitudeTarget(groundTarget(2.0, rpy), 2.0,
                         {direct.quaternionWxyz.w(), direct.quaternionWxyz.x(),
                          direct.quaternionWxyz.y(), direct.quaternionWxyz.z()},
                         0.0, std::nullopt);
    Matrix3 invalid = Matrix3::Identity();
    invalid(1, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(invalidArgumentMessage([&] { (void)groundTarget(1.0, invalid); }),
              "invalid attitude target");
}

TEST(Px4TargetTest, LimitVectorMatchesLegacyScaling) {
    struct Case {
        Vec3 input;
        double maximum;
        Vec3 expected;
    };
    const std::vector<Case> cases{
        {Vec3{3.0, 4.0, 0.0}, 1.0, Vec3{0.6, 0.8, 0.0}},
        {Vec3{0.0, 0.0, 0.0}, 0.5, Vec3{0.0, 0.0, 0.0}},
        {Vec3{0.3, -0.4, 0.0}, 0.2, Vec3{0.12, -0.16, 0.0}},
        {Vec3{0.5, 0.0, 0.0}, 0.5, Vec3{0.5, 0.0, 0.0}},
        {Vec3{0.5001, 0.0, 0.0}, 0.5, Vec3{0.5, 0.0, 0.0}},
        {Vec3{1.0, 2.0, 3.0}, 10.0, Vec3{1.0, 2.0, 3.0}},
        {Vec3{1.0, 2.0, 3.0}, 0.1,
         Vec3{0.02672612419124244, 0.05345224838248488, 0.08017837257372731}},
    };
    for (const Case& item : cases) {
        const Vec3 actual = limitVector(item.input, item.maximum);
        EXPECT_NEAR(actual.x(), item.expected.x(), 1.0e-15);
        EXPECT_NEAR(actual.y(), item.expected.y(), 1.0e-15);
        EXPECT_NEAR(actual.z(), item.expected.z(), 1.0e-15);
    }
    const Vec3 bounded = limitVector(Vec3{3.0, 4.0, 0.0}, 1.0);
    EXPECT_NEAR(bounded.norm(), 1.0, 1.0e-15);
    const Vec3 untouched = limitVector(Vec3{0.2, -0.3, 0.1}, 10.0);
    EXPECT_EQ(untouched.x(), 0.2);
    EXPECT_EQ(untouched.y(), -0.3);
    EXPECT_EQ(untouched.z(), 0.1);
    // 旧 limit 不做有限性校验：NaN/inf 传播而不是静默变成 0（调用方必须拒绝非有限目标）。
    const Vec3 nan = limitVector(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 1.0);
    EXPECT_TRUE(std::isnan(nan.x()));
    const Vec3 infinite =
        limitVector(Vec3{std::numeric_limits<double>::infinity(), 0.0, 0.0}, 1.0);
    EXPECT_TRUE(std::isnan(infinite.x()));
}

// ---------------------------------------------------------------------------
// control_protocol.py: Command / ControlIngress
// ---------------------------------------------------------------------------

ControlIngress makeIngress(int& counter) {
    return ControlIngress(0.2, 0.03, [&counter] { return "sess-" + std::to_string(++counter); });
}

ControlCommand makeCommand(const std::string& session, std::int64_t trajectoryId,
                           std::int64_t sequence, double stamp, double validFor,
                           CommandKind kind = CommandKind::Hold) {
    ControlCommand command;
    command.sessionId = session;
    command.trajectoryId = trajectoryId;
    command.sequence = sequence;
    command.stamp = stamp;
    command.validFor = validFor;
    command.kind = kind;
    return command;
}

TEST(ControlIngressTest, RejectsInvalidConstruction) {
    EXPECT_EQ(invalidArgumentMessage([] { ControlIngress ingress(0.0); }), "max_ttl");
    EXPECT_EQ(invalidArgumentMessage([] { ControlIngress ingress(-0.1); }), "max_ttl");
    EXPECT_EQ(invalidArgumentMessage([] {
                  ControlIngress ingress(std::numeric_limits<double>::quiet_NaN());
              }),
              "max_ttl");
    EXPECT_EQ(invalidArgumentMessage([] {
                  ControlIngress ingress(std::numeric_limits<double>::infinity());
              }),
              "max_ttl");
    EXPECT_EQ(invalidArgumentMessage([] { ControlIngress ingress(0.2, 0.0); }),
              "future_tolerance");
    EXPECT_EQ(invalidArgumentMessage([] { ControlIngress ingress(0.2, -0.1); }),
              "future_tolerance");
    EXPECT_EQ(invalidArgumentMessage([] {
                  ControlIngress ingress(0.2, std::numeric_limits<double>::quiet_NaN());
              }),
              "future_tolerance");
    EXPECT_EQ(invalidArgumentMessage([] {
                  ControlIngress ingress(0.2, std::numeric_limits<double>::infinity());
              }),
              "future_tolerance");
    // 两个都非法时先报 max_ttl（旧构造顺序）。
    EXPECT_EQ(invalidArgumentMessage([] { ControlIngress ingress(0.0, 0.0); }), "max_ttl");
}

TEST(ControlIngressTest, SessionLifecycleAndUuidFormat) {
    ControlIngress ingress;
    EXPECT_TRUE(ingress.session().empty());
    EXPECT_EQ(ingress.reason(), "no_session");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_EQ(ingress.sequence(), 0);
    EXPECT_EQ(ingress.trajectory(), 0);
    EXPECT_EQ(ingress.retired(), 0);
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_LT(ingress.deadline(), 0.0);
    EXPECT_FALSE(ingress.lastRos().has_value());
    EXPECT_EQ(ingress.receive(makeCommand("any", 1, 1, 10.0, 0.2), 10.0, 20.0).reason,
              "old_session");
    EXPECT_FALSE(ingress.active(10.0, 20.0).has_value());

    const std::string first = ingress.openSession();
    ASSERT_EQ(first.size(), 36U);
    EXPECT_EQ(first[8], '-');
    EXPECT_EQ(first[13], '-');
    EXPECT_EQ(first[18], '-');
    EXPECT_EQ(first[23], '-');
    EXPECT_EQ(first[14], '4');
    EXPECT_TRUE(first[19] == '8' || first[19] == '9' || first[19] == 'a' || first[19] == 'b');
    EXPECT_EQ(ingress.reason(), "no_command");
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_LT(ingress.deadline(), 0.0);
    EXPECT_FALSE(ingress.lastRos().has_value());
    const std::string second = ingress.openSession();
    EXPECT_NE(first, second);
    EXPECT_EQ(ingress.session(), second);

    int counter = 0;
    ControlIngress deterministic = makeIngress(counter);
    EXPECT_EQ(deterministic.openSession(), "sess-1");
    EXPECT_EQ(deterministic.openSession(), "sess-2");
    EXPECT_EQ(counter, 2);
}

TEST(ControlIngressTest, AcceptsCommandAndConsumesTtlOnQueuedDelay) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    ControlCommand command = makeCommand(session, 1, 1, 10.0, 0.2, CommandKind::Hold);
    command.landing = true;
    command.frame = "global";
    command.position = Vec3{1.0, 2.0, 3.0};
    command.velocity = Vec3{0.1, 0.2, 0.3};
    command.acceleration = Vec3{0.0, 0.0, 0.1};
    command.yaw = 1.2;
    command.yawRate = -0.3;
    command.groundZWorldM = -0.05;
    const IngressDecision decision = ingress.receive(command, 10.15, 20.0);
    ASSERT_TRUE(decision.accepted);
    EXPECT_EQ(decision.reason, "accepted");
    EXPECT_EQ(ingress.reason(), "accepted");
    EXPECT_EQ(ingress.sequence(), 1);
    EXPECT_EQ(ingress.trajectory(), 1);
    EXPECT_EQ(ingress.retired(), 0);
    ASSERT_TRUE(ingress.current().has_value());
    EXPECT_EQ(ingress.current()->landing, true);
    EXPECT_EQ(ingress.current()->frame, "global");
    EXPECT_EQ(ingress.current()->position.x(), 1.0);
    EXPECT_EQ(ingress.current()->yawRate, -0.3);
    // 网络/队列耗时 0.15 s 已消耗有效期：只把剩余 0.05 s 转到单调时钟，deadline=20.05。
    EXPECT_DOUBLE_EQ(ingress.deadline(), 20.05);
    ASSERT_TRUE(ingress.lastRos().has_value());
    EXPECT_DOUBLE_EQ(*ingress.lastRos(), 10.15);
    ASSERT_TRUE(ingress.active(10.16, 20.049).has_value());
    const std::optional<ControlCommand> expired = ingress.active(10.16, 20.05);
    EXPECT_FALSE(expired.has_value());
    EXPECT_EQ(ingress.reason(), "expired");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_DOUBLE_EQ(*ingress.lastRos(), 10.16);
}

TEST(ControlIngressTest, LandingCommandStillExpiresAndCancelRetiresIt) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    ControlCommand landingHold = makeCommand(session, 1, 1, 10.0, 0.1, CommandKind::Hold);
    landingHold.landing = true;
    ControlCommand executeLanding = landingHold;
    executeLanding.kind = CommandKind::Execute;
    const IngressDecision rejected = ingress.receive(executeLanding, 10.0, 20.0);
    EXPECT_FALSE(rejected.accepted);
    EXPECT_EQ(rejected.reason, "invalid_landing_command");
    EXPECT_TRUE(ingress.receive(landingHold, 10.0, 20.0).accepted);
    EXPECT_FALSE(ingress.active(10.11, 20.11).has_value());
    EXPECT_EQ(ingress.reason(), "expired");

    const ControlCommand next = makeCommand(session, 2, 2, 11.0, 0.1, CommandKind::Hold);
    EXPECT_TRUE(ingress.receive(next, 11.0, 21.0).accepted);
    const ControlCommand cancel = makeCommand(session, 2, 3, 0.0, 0.0, CommandKind::Cancel);
    const IngressDecision cancelled = ingress.receive(cancel, 11.0, 21.0);
    EXPECT_TRUE(cancelled.accepted);
    EXPECT_EQ(cancelled.reason, "cancelled");
    EXPECT_EQ(ingress.reason(), "cancelled");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_FALSE(ingress.receive(makeCommand(session, 2, 4, 11.0, 0.1, CommandKind::Hold), 11.0, 21.0)
                     .accepted);
    EXPECT_EQ(ingress.reason(), "cancelled");
}

TEST(ControlIngressTest, RejectsInvalidValidityAndExpiryBoundaries) {
    const auto resultFor = [](double rosNow, double stamp, double validFor,
                              const std::string& frame = "global") {
        int counter = 0;
        ControlIngress ingress = makeIngress(counter);
        const std::string session = ingress.openSession();
        ControlCommand command = makeCommand(session, 1, 1, stamp, validFor, CommandKind::Hold);
        command.frame = frame;
        return ingress.receive(command, rosNow, 20.0);
    };
    // 旧条件：-future_tolerance <= rosNow - stamp < valid_for，下界含、上界不含。
    EXPECT_TRUE(resultFor(9.97, 10.0, 0.2).accepted);
    EXPECT_EQ(resultFor(9.969, 10.0, 0.2).reason, "expired");
    // 用二进制精确的 0.125 s 测严格上界（0.2 的二进制舍入会让 10.2-10.0 < 0.2）。
    EXPECT_TRUE(resultFor(10.124, 10.0, 0.125).accepted);
    EXPECT_EQ(resultFor(10.125, 10.0, 0.125).reason, "expired");
    EXPECT_EQ(resultFor(10.0, 10.0, 0.0).reason, "invalid_validity");
    EXPECT_EQ(resultFor(10.0, 10.0, -0.01).reason, "invalid_validity");
    EXPECT_EQ(resultFor(10.0, 10.0, 0.2001).reason, "invalid_validity");
    EXPECT_EQ(resultFor(10.0, 10.0, 0.2, "").reason, "invalid_validity");
    EXPECT_TRUE(resultFor(10.0, 10.0, 0.2).accepted);
}

TEST(ControlIngressTest, EnforcesSequenceAndTrajectoryRetirement) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    EXPECT_TRUE(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_EQ(ingress.receive(makeCommand(session, 2, 1, 10.0, 0.2), 10.0, 20.0).reason,
              "unordered");
    EXPECT_EQ(ingress.receive(makeCommand(session, 2, 0, 10.0, 0.2), 10.0, 20.0).reason,
              "unordered");
    EXPECT_EQ(ingress.receive(makeCommand(session, 0, 2, 10.0, 0.2), 10.0, 20.0).reason,
              "invalid_trajectory");
    EXPECT_EQ(ingress.receive(makeCommand(session, -1, 2, 10.0, 0.2), 10.0, 20.0).reason,
              "invalid_trajectory");
    // 同一 trajectory 的高序号命令接受，序号可跳跃。
    EXPECT_TRUE(ingress.receive(makeCommand(session, 1, 10, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_TRUE(ingress.receive(makeCommand(session, 2, 11, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_EQ(ingress.retired(), 1);
    EXPECT_EQ(ingress.trajectory(), 2);
    // trajectory 1 已退役；trajectory 2 仍可继续。
    EXPECT_EQ(ingress.receive(makeCommand(session, 1, 12, 10.0, 0.2), 10.0, 20.0).reason,
              "retired_trajectory");
    EXPECT_TRUE(ingress.receive(makeCommand(session, 2, 12, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_TRUE(ingress.receive(makeCommand(session, 3, 13, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_EQ(ingress.retired(), 2);
    EXPECT_EQ(ingress.receive(makeCommand(session, 2, 14, 10.0, 0.2), 10.0, 20.0).reason,
              "retired_trajectory");
    EXPECT_EQ(ingress.sequence(), 13);
    EXPECT_EQ(ingress.trajectory(), 3);
}

TEST(ControlIngressTest, ValidatesKindLandingAndNonFiniteFields) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    EXPECT_EQ(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2,
                                             static_cast<CommandKind>(9)),
                              10.0, 20.0)
                  .reason,
              "unknown_command");
    EXPECT_EQ(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2, CommandKind::Execute),
                              10.0, 20.0)
                  .accepted,
              true);
    EXPECT_EQ(ingress.sequence(), 1);

    const auto nonFiniteError = [&](const std::function<void(ControlCommand&)>& mutate,
                                    double rosNow, double monoNow) {
        ControlCommand command = makeCommand(session, 2, 2, 10.0, 0.2, CommandKind::Execute);
        mutate(command);
        return ingress.receive(command, rosNow, monoNow).reason;
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.stamp = std::numeric_limits<double>::quiet_NaN(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.validFor = std::numeric_limits<double>::quiet_NaN(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.groundZWorldM = std::numeric_limits<double>::infinity(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.yaw = std::numeric_limits<double>::quiet_NaN(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.yawRate = std::numeric_limits<double>::infinity(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.position.x() = std::numeric_limits<double>::quiet_NaN(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.velocity.y() = std::numeric_limits<double>::infinity(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand& c) { c.acceleration.z() = std::numeric_limits<double>::quiet_NaN(); }, 10.0, 20.0),
              "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand&) {}, nan, 20.0), "nonfinite");
    EXPECT_EQ(nonFiniteError([](ControlCommand&) {}, 10.0, inf), "nonfinite");
    // 拒绝不改变已接受状态/序号。
    EXPECT_EQ(ingress.sequence(), 1);
    EXPECT_TRUE(ingress.current().has_value());
    EXPECT_EQ(ingress.reason(), "accepted");

    ControlCommand landingExecute = makeCommand(session, 2, 2, 10.0, 0.2, CommandKind::Execute);
    landingExecute.landing = true;
    EXPECT_EQ(ingress.receive(landingExecute, 10.0, 20.0).reason, "invalid_landing_command");
    ControlCommand landingHold = makeCommand(session, 2, 2, 10.0, 0.2, CommandKind::Hold);
    landingHold.landing = true;
    EXPECT_TRUE(ingress.receive(landingHold, 10.0, 20.0).accepted);
    EXPECT_EQ(ingress.sequence(), 2);
}

TEST(ControlIngressTest, CancelFormsBarrierEvenWithInvalidFields) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    ControlCommand first = makeCommand(session, 1, 1, 10.0, 0.2, CommandKind::Hold);
    first.landing = true;
    EXPECT_TRUE(ingress.receive(first, 10.0, 20.0).accepted);

    ControlCommand cancel = makeCommand(session, 2, 2, std::nan(""), 0.0, CommandKind::Cancel);
    cancel.landing = true;
    cancel.position = Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    cancel.groundZWorldM = std::numeric_limits<double>::quiet_NaN();
    cancel.yaw = std::numeric_limits<double>::quiet_NaN();
    const IngressDecision decision = ingress.receive(cancel, 10.0, 20.0);
    EXPECT_TRUE(decision.accepted);
    EXPECT_EQ(decision.reason, "cancelled");
    EXPECT_EQ(ingress.sequence(), 2);
    EXPECT_EQ(ingress.retired(), 2);
    EXPECT_EQ(ingress.trajectory(), 1);
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_DOUBLE_EQ(*ingress.lastRos(), 10.0);
    EXPECT_FALSE(ingress.active(10.0, 20.0).has_value());
    // 被取消触及的 trajectory 2 与更旧 trajectory 都不得复用。
    EXPECT_EQ(ingress.receive(makeCommand(session, 2, 3, 10.0, 0.2), 10.0, 20.0).reason,
              "retired_trajectory");
    EXPECT_TRUE(ingress.receive(makeCommand(session, 3, 3, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_EQ(ingress.trajectory(), 3);
    EXPECT_EQ(ingress.retired(), 2);

    // CANCEL 仍需 session/序号/trajectory 合法；landing/非有限字段不参与取消校验。
    EXPECT_EQ(ingress.receive(makeCommand("other", 4, 4, 0.0, 0.0, CommandKind::Cancel), 10.0, 20.0)
                  .reason,
              "old_session");
    EXPECT_EQ(ingress.receive(makeCommand(session, 4, 3, 0.0, 0.0, CommandKind::Cancel), 10.0, 20.0)
                  .reason,
              "unordered");
    EXPECT_EQ(ingress.receive(makeCommand(session, 0, 4, 0.0, 0.0, CommandKind::Cancel), 10.0, 20.0)
                  .reason,
              "invalid_trajectory");
    EXPECT_EQ(ingress.receive(makeCommand(session, 1, 4, 0.0, 0.0, CommandKind::Cancel), 10.0, 20.0)
                  .accepted,
              true);
}

TEST(ControlIngressTest, ManualCancelCloseAndOpenSessionSemantics) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    EXPECT_TRUE(ingress.receive(makeCommand(session, 2, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    ingress.cancel("custom_cancel");
    EXPECT_EQ(ingress.reason(), "custom_cancel");
    EXPECT_EQ(ingress.retired(), 2);
    EXPECT_EQ(ingress.trajectory(), 2);
    EXPECT_EQ(ingress.sequence(), 1);
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_EQ(ingress.session(), session);
    EXPECT_FALSE(ingress.active(10.0, 20.0).has_value());
    EXPECT_EQ(ingress.reason(), "custom_cancel");
    EXPECT_EQ(ingress.receive(makeCommand(session, 2, 2, 10.0, 0.2), 10.0, 20.0).reason,
              "retired_trajectory");
    EXPECT_TRUE(ingress.receive(makeCommand(session, 3, 2, 10.0, 0.2), 10.0, 20.0).accepted);

    ingress.close("shutdown");
    EXPECT_TRUE(ingress.session().empty());
    EXPECT_EQ(ingress.reason(), "shutdown");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_EQ(ingress.receive(makeCommand(session, 4, 3, 10.0, 0.2), 10.0, 20.0).reason,
              "old_session");
    EXPECT_FALSE(ingress.active(10.0, 20.0).has_value());

    const std::string reopened = ingress.openSession();
    EXPECT_EQ(reopened, "sess-2");
    EXPECT_EQ(ingress.reason(), "no_command");
    EXPECT_EQ(ingress.sequence(), 0);
    EXPECT_EQ(ingress.trajectory(), 0);
    EXPECT_EQ(ingress.retired(), 0);
    EXPECT_FALSE(ingress.lastRos().has_value());
    EXPECT_TRUE(std::isinf(ingress.deadline()));
    EXPECT_FALSE(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_TRUE(ingress.receive(makeCommand(reopened, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
}

TEST(ControlIngressTest, ClockResetOnReceiveAndActivePaths) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    EXPECT_TRUE(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);

    // 过期检查先于时钟回退：同一 stamp 的迟到命令报 expired，而不是 clock_reset。
    const IngressDecision expiredFirst =
        ingress.receive(makeCommand(session, 2, 2, 10.0, 0.2), 9.96, 20.0);
    EXPECT_FALSE(expiredFirst.accepted);
    EXPECT_EQ(expiredFirst.reason, "expired");
    EXPECT_EQ(ingress.session(), session);
    EXPECT_EQ(ingress.reason(), "accepted");

    // stamp 跟随 rosNow 使有效期检查通过，随后触发 ros 时钟回退（9.96 < 10.0 - 0.03）。
    const IngressDecision clockReset =
        ingress.receive(makeCommand(session, 2, 2, 9.96, 0.2), 9.96, 20.0);
    EXPECT_FALSE(clockReset.accepted);
    EXPECT_EQ(clockReset.reason, "clock_reset");
    EXPECT_TRUE(ingress.session().empty());
    EXPECT_EQ(ingress.reason(), "clock_reset");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_EQ(ingress.retired(), 1);
    EXPECT_EQ(ingress.sequence(), 1);
    EXPECT_EQ(ingress.receive(makeCommand(session, 3, 3, 9.96, 0.2), 9.96, 20.0).reason,
              "old_session");

    // active 路径：rosNow 回退触发 close('clock_reset')，随后 lastRos 仍被更新。
    int secondCounter = 0;
    ControlIngress second = makeIngress(secondCounter);
    const std::string secondSession = second.openSession();
    EXPECT_TRUE(second.receive(makeCommand(secondSession, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_FALSE(second.active(9.96, 20.01).has_value());
    EXPECT_EQ(second.reason(), "clock_reset");
    EXPECT_TRUE(second.session().empty());
    EXPECT_TRUE(second.lastRos().has_value());
    EXPECT_DOUBLE_EQ(*second.lastRos(), 9.96);
    EXPECT_EQ(second.receive(makeCommand(secondSession, 2, 2, 9.96, 0.2), 9.96, 20.01).reason,
              "old_session");
}

TEST(ControlIngressTest, ActiveExpiresOnMonotonicRosDeadlineAndNonFiniteClocks) {
    int counter = 0;
    ControlIngress ingress = makeIngress(counter);
    const std::string session = ingress.openSession();
    EXPECT_TRUE(ingress.receive(makeCommand(session, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    ASSERT_TRUE(ingress.active(10.05, 20.199).has_value());
    EXPECT_FALSE(ingress.active(10.05, 20.2).has_value());
    EXPECT_EQ(ingress.reason(), "expired");
    EXPECT_FALSE(ingress.current().has_value());
    EXPECT_DOUBLE_EQ(*ingress.lastRos(), 10.05);

    // rosNow 到达 stamp+valid_for 也过期，即使单调钟仍在 deadline 前。
    int rosCounter = 0;
    ControlIngress rosExpiry = makeIngress(rosCounter);
    const std::string rosSession = rosExpiry.openSession();
    EXPECT_TRUE(rosExpiry.receive(makeCommand(rosSession, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    ASSERT_TRUE(rosExpiry.active(10.199, 20.1).has_value());
    EXPECT_FALSE(rosExpiry.active(10.2, 20.1).has_value());
    EXPECT_EQ(rosExpiry.reason(), "expired");

    // 非有限 active 时钟：取消当前命令并返回空，lastRos 按旧实现写入 NaN。
    int nanCounter = 0;
    ControlIngress nonFinite = makeIngress(nanCounter);
    const std::string nanSession = nonFinite.openSession();
    EXPECT_TRUE(nonFinite.receive(makeCommand(nanSession, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_FALSE(nonFinite.active(std::numeric_limits<double>::quiet_NaN(), 20.0).has_value());
    EXPECT_EQ(nonFinite.reason(), "expired");
    EXPECT_TRUE(std::isnan(*nonFinite.lastRos()));
    EXPECT_FALSE(nonFinite.active(10.0, 20.0).has_value());
    EXPECT_DOUBLE_EQ(*nonFinite.lastRos(), 10.0);

    int monoCounter = 0;
    ControlIngress nonFiniteMono = makeIngress(monoCounter);
    const std::string monoSession = nonFiniteMono.openSession();
    EXPECT_TRUE(
        nonFiniteMono.receive(makeCommand(monoSession, 1, 1, 10.0, 0.2), 10.0, 20.0).accepted);
    EXPECT_FALSE(nonFiniteMono.active(10.0, std::numeric_limits<double>::infinity()).has_value());
    EXPECT_EQ(nonFiniteMono.reason(), "expired");
    EXPECT_DOUBLE_EQ(*nonFiniteMono.lastRos(), 10.0);
}

// ---------------------------------------------------------------------------
// landing_ekf_reference.py / landing_ekf_height.py / landing_ekf_projection.py
// ---------------------------------------------------------------------------

LandingEkfReference makeReference() {
    return LandingEkfReference(0.2, 0.05, 0.15, 12.0, 0.5, 1.0);
}

EkfReferenceSample makeReferenceSample(double t = 1.0, double x = 10.0, double y = 20.0) {
    EkfReferenceSample sample;
    sample.stamp = t;
    sample.positionNedXy = Vec2{x, y};
    sample.horizontalPositionValid = true;
    sample.constantPositionMode = false;
    sample.positionAccuracyM = 0.03;
    sample.epoch = 4;
    sample.resetCounter = 5;
    return sample;
}

VisualReference makeVisual(double t = 1.0, double errorX = 0.1, double errorY = -0.2) {
    VisualReference visual;
    visual.stamp = t;
    visual.errorNedXy = Vec2{errorX, errorY};
    return visual;
}

LandingEkfHeight makeHeightReference() {
    return LandingEkfHeight(0.2, 0.05, 0.4, 12.0, 1.0, 2.0);
}

EkfReferenceSample makeHeightSample(double t = 1.0, double z = -0.5) {
    EkfReferenceSample sample;
    sample.stamp = t;
    sample.positionNedXy = Vec2{0.0, 0.0};
    sample.horizontalPositionValid = true;
    sample.constantPositionMode = false;
    sample.positionAccuracyM = 0.1;
    sample.epoch = 0;
    sample.resetCounter = 0;
    sample.positionNedZ = z;
    sample.velocityNedZ = 0.1;
    sample.verticalPositionValid = true;
    sample.verticalAccuracyM = 0.15;
    return sample;
}

EkfLandingProjection makeProjection() {
    return EkfLandingProjection(LandingEkfReference(0.2, 0.05, 0.2, 12.0, 1.0, 2.0));
}

EkfReferenceSample makeProjectionEkf(double t = 1.0, double x = 10.0, double y = 20.0,
                                     std::int64_t reset = 0) {
    EkfReferenceSample sample;
    sample.stamp = t;
    sample.positionNedXy = Vec2{x, y};
    sample.horizontalPositionValid = true;
    sample.constantPositionMode = false;
    sample.positionAccuracyM = 0.04;
    sample.epoch = 1;
    sample.resetCounter = reset;
    return sample;
}

FeatureWorldSample makeFeature(double t = 1.0, double vehicleT = 1.0, double targetX = 3.2,
                               double targetY = -1.1, double vehicleX = 3.0,
                               double vehicleY = -1.0, double yaw = 0.0) {
    FeatureWorldSample feature;
    feature.stamp = t;
    feature.vehicleStamp = vehicleT;
    feature.targetWorldXy = Vec2{targetX, targetY};
    feature.vehicleWorldXy = Vec2{vehicleX, vehicleY};
    feature.worldToEnuYawRad = yaw;
    return feature;
}

TEST(LandingEkfReferenceTest, ValidatesPositiveLimits) {
    const auto referenceError = [](const std::array<double, 6>& values) {
        return invalidArgumentMessage([&] {
            LandingEkfReference reference(values[0], values[1], values[2], values[3], values[4],
                                          values[5]);
        });
    };
    const std::array<double, 6> good{0.2, 0.05, 0.15, 12.0, 0.5, 1.0};
    EXPECT_TRUE(referenceError(good).empty());
    const std::vector<double> invalid{0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::infinity()};
    for (std::size_t index = 0; index < good.size(); ++index) {
        for (const double bad : invalid) {
            std::array<double, 6> values = good;
            values[index] = bad;
            EXPECT_EQ(referenceError(values), "reference_limits") << "index " << index;
        }
    }
}

TEST(LandingEkfHeightTest, ValidatesPositiveLimits) {
    const auto heightError = [](const std::array<double, 6>& values) {
        return invalidArgumentMessage([&] {
            LandingEkfHeight height(values[0], values[1], values[2], values[3], values[4],
                                    values[5]);
        });
    };
    const std::array<double, 6> good{0.2, 0.05, 0.4, 12.0, 1.0, 2.0};
    EXPECT_TRUE(heightError(good).empty());
    const std::vector<double> invalid{0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::infinity()};
    for (std::size_t index = 0; index < good.size(); ++index) {
        for (const double bad : invalid) {
            std::array<double, 6> values = good;
            values[index] = bad;
            EXPECT_EQ(heightError(values), "height_reference_limits") << "index " << index;
        }
    }
}

TEST(LandingEkfHeightTest, RangeToEkfPreservesGroundReference) {
    LandingEkfHeight height = makeHeightReference();
    EXPECT_EQ(height.mode(), "range");
    EXPECT_EQ(height.reason(), "unseeded");
    const std::optional<double> anchored = height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52);
    ASSERT_TRUE(anchored.has_value());
    EXPECT_DOUBLE_EQ(*anchored, 0.52);
    EXPECT_EQ(height.mode(), "range");
    EXPECT_EQ(height.reason(), "range");
    const std::optional<double> continued = height.step(1.1, makeHeightSample(1.1, -0.49));
    ASSERT_TRUE(continued.has_value());
    EXPECT_NEAR(*continued, 0.51, 1.0e-12);
    EXPECT_EQ(height.mode(), "ekf");
    EXPECT_EQ(height.reason(), "ekf");
    // mode 已是 ekf：后续 range 参数被忽略，不能被迟到的测距重新锚定。
    const std::optional<double> ignoredRange =
        height.step(1.2, makeHeightSample(1.2, -0.48), 1.2, 1.4);
    ASSERT_TRUE(ignoredRange.has_value());
    EXPECT_NEAR(*ignoredRange, 0.50, 1.0e-12);
    EXPECT_EQ(height.mode(), "ekf");
    EXPECT_EQ(height.reason(), "ekf");
}

TEST(LandingEkfHeightTest, RangeReanchorsOnlyWhileRangeModeRemainsValid) {
    LandingEkfHeight height = makeHeightReference();
    ASSERT_NEAR(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).value_or(-1.0), 0.52, 1e-12);
    // 模式仍为 range 时，有效测距每次都重新锚定并原样返回 range_height。
    const std::optional<double> reanchored = height.step(1.1, makeHeightSample(1.1, -0.49), 1.1, 0.50);
    ASSERT_TRUE(reanchored.has_value());
    EXPECT_DOUBLE_EQ(*reanchored, 0.50);
    EXPECT_EQ(height.mode(), "range");
    const std::optional<double> afterReanchor = height.step(1.2, makeHeightSample(1.2, -0.48));
    ASSERT_TRUE(afterReanchor.has_value());
    EXPECT_NEAR(*afterReanchor, 0.49, 1.0e-12);
    EXPECT_EQ(height.mode(), "ekf");
}

TEST(LandingEkfHeightTest, HeightAcceptsVerticalEvidenceWithoutHorizontalAid) {
    LandingEkfHeight height = makeHeightReference();
    EkfReferenceSample sample = makeHeightSample(1.0, -0.5);
    sample.horizontalPositionValid = false;
    sample.constantPositionMode = true;
    sample.positionNedXy = Vec2{std::numeric_limits<double>::quiet_NaN(), 0.0};
    const std::optional<double> anchored = height.step(1.0, sample, 1.0, 0.52);
    ASSERT_TRUE(anchored.has_value());
    EXPECT_DOUBLE_EQ(*anchored, 0.52);
    EXPECT_EQ(height.mode(), "range");
    // 后续 EKF 高度只校验垂直字段；水平无效不参与旧 height 判定。
    EXPECT_NEAR(height.step(1.1, makeHeightSample(1.1, -0.49)).value_or(-1.0), 0.51, 1e-12);
}

TEST(LandingEkfHeightTest, InvalidVerticalStatesFailSticky) {
    struct Mutation {
        std::function<void(EkfReferenceSample&)> apply;
        const char* reason;
    };
    const std::vector<Mutation> mutations{
        {[](EkfReferenceSample& s) { s.verticalPositionValid = false; }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.verticalAccuracyM = 0.5; }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.verticalAccuracyM = 0.0; }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.verticalAccuracyM.reset(); }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.positionNedZ.reset(); }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.velocityNedZ.reset(); }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.positionNedZ = std::numeric_limits<double>::quiet_NaN(); },
         "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.velocityNedZ = 2.0; }, "ekf_vertical_invalid"},
        {[](EkfReferenceSample& s) { s.resetCounter = 1; }, "ekf_vertical_reset"},
        {[](EkfReferenceSample& s) { s.epoch = 1; }, "ekf_vertical_reset"},
        {[](EkfReferenceSample& s) { s.positionNedZ = 0.0; }, "ekf_vertical_jump"},
    };
    for (const Mutation& mutation : mutations) {
        LandingEkfHeight height = makeHeightReference();
        ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
        EkfReferenceSample sample = makeHeightSample(1.1, -0.49);
        mutation.apply(sample);
        EXPECT_FALSE(height.step(1.1, sample).has_value()) << mutation.reason;
        EXPECT_EQ(height.mode(), "failed");
        EXPECT_EQ(height.reason(), mutation.reason);
        // failed 为闭锁态：后续有效样本不再返回高度。
        EXPECT_FALSE(height.step(1.2, makeHeightSample(1.2, -0.48)).has_value());
        height.reset();
        EXPECT_EQ(height.mode(), "range");
        EXPECT_EQ(height.reason(), "unseeded");
        const std::optional<double> recovered =
            height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52);
        ASSERT_TRUE(recovered.has_value());
        EXPECT_DOUBLE_EQ(*recovered, 0.52);
    }
    // 空样本与非有限 now 也走 ekf_vertical_invalid。
    LandingEkfHeight height = makeHeightReference();
    EXPECT_FALSE(height.step(1.0, std::nullopt, 1.0, 0.52).has_value());
    EXPECT_EQ(height.reason(), "ekf_vertical_invalid");
}

TEST(LandingEkfHeightTest, MissingAnchorAndBadRangePairNeverInventHeight) {
    LandingEkfHeight height = makeHeightReference();
    EXPECT_FALSE(height.step(1.0, makeHeightSample(1.0, -0.5)).has_value());
    EXPECT_EQ(height.reason(), "height_anchor_missing");
    EXPECT_EQ(height.mode(), "failed");

    height.reset();
    // 首帧 range 配对偏斜 0.1 s > 0.05 s：不得建立锚点。
    EXPECT_FALSE(height.step(1.0, makeHeightSample(1.0, -0.5), 0.9, 0.52).has_value());
    EXPECT_EQ(height.reason(), "height_anchor_missing");

    height.reset();
    EXPECT_FALSE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.0).has_value());
    EXPECT_EQ(height.reason(), "height_anchor_missing");

    height.reset();
    EXPECT_FALSE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 2.5).has_value());
    EXPECT_EQ(height.reason(), "height_anchor_missing");

    // 已有锚点时坏配对不覆盖锚点，退回 EKF 位移继续（旧注释：bad pair is not a new anchor）。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    const std::optional<double> fallback =
        height.step(1.1, makeHeightSample(1.1, -0.49), 1.0, 0.52);
    ASSERT_TRUE(fallback.has_value());
    EXPECT_NEAR(*fallback, 0.51, 1.0e-12);
    EXPECT_EQ(height.mode(), "ekf");
    EXPECT_EQ(height.reason(), "ekf");
}

TEST(LandingEkfHeightTest, AnchorExpiryJumpReorderAndBounds) {
    LandingEkfHeight height = makeHeightReference();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    EXPECT_FALSE(height.step(13.1, makeHeightSample(13.1, -0.5)).has_value());
    EXPECT_EQ(height.reason(), "height_anchor_expired");
    EXPECT_EQ(height.mode(), "failed");

    // 边界：now - anchor.stamp == maxDuration 仍可用。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    const std::optional<double> atLimit = height.step(13.0, makeHeightSample(13.0, -0.5));
    ASSERT_TRUE(atLimit.has_value());
    EXPECT_NEAR(*atLimit, 0.52, 1.0e-12);

    // 同一时间戳 z 变化：dt==0 && dz>0 => jump。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    EXPECT_FALSE(height.step(1.0, makeHeightSample(1.0, -0.4)).has_value());
    EXPECT_EQ(height.reason(), "ekf_vertical_jump");

    // 垂直速度超限：|dz/dt| > maxSpeed => jump。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    EXPECT_FALSE(height.step(1.1, makeHeightSample(1.1, -0.3)).has_value());
    EXPECT_EQ(height.reason(), "ekf_vertical_jump");

    // 样本 stamp 回退 => ekf_vertical_reset。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    ASSERT_TRUE(height.step(1.2, makeHeightSample(1.2, -0.5)).has_value());
    EXPECT_FALSE(height.step(1.2, makeHeightSample(1.1, -0.5)).has_value());
    EXPECT_EQ(height.reason(), "ekf_vertical_reset");

    // height == 0 越下界（dt 0.6 s、dz 0.52 m，速度 0.867 <= 1，不先触发 jump）。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    EXPECT_FALSE(height.step(1.6, makeHeightSample(1.6, 0.02)).has_value());
    EXPECT_EQ(height.reason(), "height_out_of_bounds");

    // height 2.02 m > maxHeight 2 m 越上界。
    height.reset();
    ASSERT_TRUE(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).has_value());
    EXPECT_FALSE(height.step(2.6, makeHeightSample(2.6, -2.0)).has_value());
    EXPECT_EQ(height.reason(), "height_out_of_bounds");
    EXPECT_EQ(height.mode(), "failed");

    // reset 是唯一解除 failed 的方式。
    height.reset();
    EXPECT_EQ(height.mode(), "range");
    EXPECT_EQ(height.reason(), "unseeded");
    EXPECT_NEAR(height.step(1.0, makeHeightSample(1.0, -0.5), 1.0, 0.52).value_or(-1.0), 0.52, 1e-12);
}

TEST(LandingEkfReferenceTest, CheckAndVisualValidReasons) {
    const LandingEkfReference reference = makeReference();
    EXPECT_EQ(reference.check(std::numeric_limits<double>::quiet_NaN(), makeReferenceSample()),
              "sample_missing");
    EXPECT_EQ(reference.check(1.0, std::nullopt), "sample_missing");
    EkfReferenceSample sample = makeReferenceSample();
    sample.horizontalPositionValid = false;
    EXPECT_EQ(reference.check(1.0, sample), "estimator_unavailable");
    sample = makeReferenceSample();
    sample.constantPositionMode = true;
    EXPECT_EQ(reference.check(1.0, sample), "estimator_unavailable");
    sample = makeReferenceSample();
    sample.epoch = -1;
    EXPECT_EQ(reference.check(1.0, sample), "estimator_unavailable");
    sample = makeReferenceSample();
    sample.resetCounter = -1;
    EXPECT_EQ(reference.check(1.0, sample), "estimator_unavailable");
    sample = makeReferenceSample();
    sample.positionAccuracyM = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(reference.check(1.0, sample), "sample_invalid");
    sample = makeReferenceSample();
    sample.positionNedXy.x() = std::numeric_limits<double>::infinity();
    EXPECT_EQ(reference.check(1.0, sample), "sample_invalid");
    EXPECT_EQ(reference.check(1.1, makeReferenceSample(0.85, 10.0, 20.0)), "position_stale");
    EXPECT_EQ(reference.check(1.0, makeReferenceSample(1.1, 10.0, 20.0)), "position_stale");
    sample = makeReferenceSample();
    sample.positionAccuracyM = 0.2;
    EXPECT_EQ(reference.check(1.0, sample), "position_accuracy");
    sample.positionAccuracyM = 0.0;
    EXPECT_EQ(reference.check(1.0, sample), "position_accuracy");
    EXPECT_EQ(reference.check(1.0, makeReferenceSample()), "ok");

    EXPECT_TRUE(reference.visualValid(1.0, makeVisual(1.0)));
    EXPECT_FALSE(reference.visualValid(1.0, std::nullopt));
    EXPECT_FALSE(reference.visualValid(1.0, makeVisual(0.79)));
    EXPECT_FALSE(reference.visualValid(1.0, makeVisual(1.1)));
    EXPECT_FALSE(reference.visualValid(std::numeric_limits<double>::quiet_NaN(), makeVisual(1.0)));
    VisualReference badVisual = makeVisual(1.0);
    badVisual.errorNedXy.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(reference.visualValid(1.0, badVisual));
    badVisual = makeVisual(1.0);
    badVisual.stamp = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(reference.visualValid(1.0, badVisual));
}

TEST(LandingEkfReferenceTest, SelectorLatchesEkfForRemainderEvenWhenVisionReturns) {
    LandingReferenceSelector selector(makeReference());
    EXPECT_EQ(selector.mode(), "visual");
    EXPECT_EQ(selector.reason(), "waiting_for_visual");
    const std::optional<Vec2> first =
        selector.step(1.0, makeVisual(1.0, 0.1, -0.2), makeReferenceSample(1.0, 10.0, 20.0));
    ASSERT_TRUE(first.has_value());
    EXPECT_NEAR(first->x(), 0.1, 1.0e-12);
    EXPECT_NEAR(first->y(), -0.2, 1.0e-12);
    EXPECT_EQ(selector.mode(), "visual");
    EXPECT_EQ(selector.reason(), "visual");

    const std::optional<Vec2> coasting =
        selector.step(1.1, std::nullopt, makeReferenceSample(1.1, 10.02, 19.97));
    ASSERT_TRUE(coasting.has_value());
    EXPECT_NEAR(coasting->x(), 0.08, 1.0e-12);
    EXPECT_NEAR(coasting->y(), -0.17, 1.0e-12);
    EXPECT_EQ(selector.mode(), "ekf");
    EXPECT_EQ(selector.reason(), "ekf");

    // 视觉回来后也不能重新接管。
    const std::optional<Vec2> returned =
        selector.step(1.2, makeVisual(1.2, 0.4, 0.4), makeReferenceSample(1.2, 10.03, 19.96));
    ASSERT_TRUE(returned.has_value());
    EXPECT_NEAR(returned->x(), 0.07, 1.0e-12);
    EXPECT_NEAR(returned->y(), -0.16, 1.0e-12);
    EXPECT_EQ(selector.mode(), "ekf");
    const std::optional<Vec2> coasted =
        selector.step(2.0, std::nullopt, makeReferenceSample(2.0, 10.03, 19.96));
    ASSERT_TRUE(coasted.has_value());
    EXPECT_NEAR(coasted->x(), 0.07, 1.0e-12);
    EXPECT_NEAR(coasted->y(), -0.16, 1.0e-12);
    EXPECT_EQ(selector.mode(), "ekf");
}

TEST(LandingEkfReferenceTest, EvidenceLossRevokesAnchorWithReasonAndStickyFailure) {
    struct Mutation {
        std::function<void(EkfReferenceSample&)> apply;
        const char* reason;
    };
    const std::vector<Mutation> mutations{
        {[](EkfReferenceSample& s) { s.horizontalPositionValid = false; },
         "estimator_unavailable"},
        {[](EkfReferenceSample& s) { s.constantPositionMode = true; }, "estimator_unavailable"},
        {[](EkfReferenceSample& s) { s.positionAccuracyM = 0.2; }, "position_accuracy"},
        {[](EkfReferenceSample& s) { s.positionAccuracyM = 0.0; }, "position_accuracy"},
        {[](EkfReferenceSample& s) { s.epoch = 5; }, "estimator_reset"},
        {[](EkfReferenceSample& s) { s.resetCounter = 6; }, "estimator_reset"},
        {[](EkfReferenceSample& s) { s.positionNedXy.x() = std::numeric_limits<double>::quiet_NaN(); },
         "sample_invalid"},
        {[](EkfReferenceSample& s) { s.positionNedXy = Vec2{11.0, 20.0}; }, "position_jump"},
    };
    for (const Mutation& mutation : mutations) {
        LandingReferenceSelector selector(makeReference());
        ASSERT_TRUE(selector.step(1.0, makeVisual(1.0), makeReferenceSample(1.0)).has_value());
        EkfReferenceSample sample = makeReferenceSample(1.1);
        mutation.apply(sample);
        EXPECT_FALSE(selector.step(1.1, std::nullopt, sample).has_value());
        EXPECT_EQ(selector.reason(), mutation.reason);
        EXPECT_EQ(selector.mode(), "failed");
        // failed 后视觉回归也不能解除，必须 reset()。
        EXPECT_FALSE(selector.step(1.2, makeVisual(1.2), makeReferenceSample(1.2)).has_value());
        selector.reset();
        EXPECT_EQ(selector.mode(), "visual");
        EXPECT_EQ(selector.reason(), "waiting_for_visual");
        const std::optional<Vec2> recovered =
            selector.step(1.2, makeVisual(1.2), makeReferenceSample(1.2));
        ASSERT_TRUE(recovered.has_value());
        EXPECT_NEAR(recovered->x(), 0.1, 1.0e-12);
        EXPECT_NEAR(recovered->y(), -0.2, 1.0e-12);
    }
}

TEST(LandingEkfReferenceTest, SeedRequiresSynchronizedVisualAndEstimator) {
    LandingEkfReference reference = makeReference();
    EXPECT_FALSE(reference.seed(1.0, makeVisual(0.9), makeReferenceSample(1.0)));
    EXPECT_EQ(reference.reason(), "visual_pair_invalid");
    EXPECT_FALSE(reference.hasAnchor());

    EkfReferenceSample invalidEstimator = makeReferenceSample(1.0);
    invalidEstimator.horizontalPositionValid = false;
    EXPECT_FALSE(reference.seed(1.0, makeVisual(1.0), invalidEstimator));
    EXPECT_EQ(reference.reason(), "estimator_unavailable");

    EXPECT_FALSE(reference.seed(1.0, makeVisual(1.0), std::nullopt));
    EXPECT_EQ(reference.reason(), "sample_missing");
    EXPECT_FALSE(reference.seed(1.0, std::nullopt, makeReferenceSample(1.0)));
    EXPECT_EQ(reference.reason(), "visual_pair_invalid");
    EXPECT_FALSE(reference.seed(1.0, makeVisual(0.79), makeReferenceSample(1.0)));
    EXPECT_EQ(reference.reason(), "visual_pair_invalid");

    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_EQ(reference.reason(), "anchored");
    EXPECT_TRUE(reference.hasAnchor());
    // seed 总是先 reset：失败的 seed 会撤销之前的锚点。
    EXPECT_FALSE(reference.seed(1.0, makeVisual(0.9), makeReferenceSample(1.0)));
    EXPECT_EQ(reference.reason(), "visual_pair_invalid");
    EXPECT_FALSE(reference.hasAnchor());
}

TEST(LandingEkfReferenceTest, UnpairedVisualAndStaleVisualSwitchBehavior) {
    // 视觉仍有效但 EKF 样本缺失：返回视觉误差，不保留旧锚点/不切 EKF。
    LandingReferenceSelector selector(makeReference());
    ASSERT_TRUE(selector.step(1.0, makeVisual(1.0), makeReferenceSample(1.0)).has_value());
    const std::optional<Vec2> visualOnly = selector.step(1.1, makeVisual(1.1), std::nullopt);
    ASSERT_TRUE(visualOnly.has_value());
    EXPECT_NEAR(visualOnly->x(), 0.1, 1.0e-12);
    EXPECT_EQ(selector.mode(), "visual");
    EXPECT_FALSE(selector.step(1.2, std::nullopt, makeReferenceSample(1.2)).has_value());
    EXPECT_EQ(selector.mode(), "failed");
    EXPECT_EQ(selector.reason(), "sample_missing");

    // 视觉过期（0.21 s > 0.20 s）切 EKF；EKF 之后 reset 失败保持 failed 直到 reset。
    LandingReferenceSelector stale(makeReference());
    ASSERT_TRUE(stale.step(1.0, makeVisual(1.0), makeReferenceSample(1.0)).has_value());
    const std::optional<Vec2> coasted =
        stale.step(1.21, makeVisual(1.0), makeReferenceSample(1.21));
    ASSERT_TRUE(coasted.has_value());
    EXPECT_NEAR(coasted->x(), 0.1, 1.0e-12);
    EXPECT_NEAR(coasted->y(), -0.2, 1.0e-12);
    EXPECT_EQ(stale.mode(), "ekf");
    EkfReferenceSample resetSample = makeReferenceSample(1.3);
    resetSample.resetCounter = 6;
    EXPECT_FALSE(stale.step(1.3, std::nullopt, resetSample).has_value());
    EXPECT_EQ(stale.reason(), "estimator_reset");
    EXPECT_FALSE(stale.step(1.4, makeVisual(1.4), makeReferenceSample(1.4)).has_value());
    stale.reset();
    EXPECT_EQ(stale.mode(), "visual");
    EXPECT_EQ(stale.reason(), "waiting_for_visual");
    const std::optional<Vec2> recovered =
        stale.step(1.4, makeVisual(1.4), makeReferenceSample(1.4));
    ASSERT_TRUE(recovered.has_value());
    EXPECT_NEAR(recovered->x(), 0.1, 1.0e-12);
    EXPECT_EQ(stale.mode(), "visual");
}

TEST(LandingEkfReferenceTest, FreshnessReorderLifetimeJumpAndDisplacementBoundary) {
    LandingEkfReference reference = makeReference();
    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(1.1, makeReferenceSample(0.85)).has_value());
    EXPECT_EQ(reference.reason(), "position_stale");

    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(1.1, makeReferenceSample(0.99)).has_value());
    EXPECT_EQ(reference.reason(), "sample_reordered");

    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(1.05, makeReferenceSample(1.0, 10.01, 20.0)).has_value());
    EXPECT_EQ(reference.reason(), "position_jump");

    // dt=0.05 s、位移 0.06 m => 1.2 m/s > maxSpeed 1.0。
    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(1.05, makeReferenceSample(1.05, 10.06, 20.0)).has_value());
    EXPECT_EQ(reference.reason(), "position_jump");

    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(13.1, makeReferenceSample(13.1)).has_value());
    EXPECT_EQ(reference.reason(), "reference_expired");

    // 位移恰为 maxDisplacement=0.5 且速度 0.5/0.6<1：允许；误差 = 锚点误差 - 位移。
    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    const std::optional<Vec2> moved =
        reference.update(1.6, makeReferenceSample(1.6, 10.5, 20.0));
    ASSERT_TRUE(moved.has_value());
    EXPECT_NEAR(moved->x(), 0.1 - 0.5, 1.0e-12);
    EXPECT_NEAR(moved->y(), -0.2, 1.0e-12);

    ASSERT_TRUE(reference.seed(1.0, makeVisual(1.0), makeReferenceSample(1.0)));
    EXPECT_FALSE(reference.update(2.0, makeReferenceSample(2.0, 10.51, 20.0)).has_value());
    EXPECT_EQ(reference.reason(), "position_jump");
}

TEST(LandingEkfReferenceTest, SyntheticCoastToTouchdownContinuesUntilGround) {
    for (const double lossHeight : {0.441, 0.145}) {
        LandingReferenceSelector selector(makeReference());
        double t = 1.0;
        double x = 0.04;
        double y = -0.03;
        double height = lossHeight;
        const std::optional<Vec2> initial =
            selector.step(t, makeVisual(t, -x, -y), makeReferenceSample(t, x, y));
        ASSERT_TRUE(initial.has_value());
        EXPECT_NEAR(initial->x(), -x, 1.0e-12);
        EXPECT_NEAR(initial->y(), -y, 1.0e-12);
        EXPECT_EQ(selector.mode(), "visual");
        int loops = 0;
        while (height > 0.0) {
            t += 0.05;
            const std::optional<Vec2> error =
                selector.step(t, std::nullopt, makeReferenceSample(t, x, y));
            ASSERT_TRUE(error.has_value());
            EXPECT_EQ(selector.mode(), "ekf");
            EXPECT_NEAR(error->x(), -x, 1.0e-9);
            EXPECT_NEAR(error->y(), -y, 1.0e-9);
            x += 0.6 * error->x() * 0.05;
            y += 0.6 * error->y() * 0.05;
            height = std::max(0.0, height - 0.08 * 0.05);
            ++loops;
            ASSERT_LT(loops, 200);
        }
        EXPECT_LT(std::fabs(x), 0.04);
        EXPECT_LT(std::fabs(y), 0.03);
    }
}

TEST(EkfLandingProjectionTest, FeatureToEkfUsesRotationAndIndependentOrigins) {
    struct Case {
        double yaw;
        Vec2 moveNed;
        Vec2 expectedWorld;
        Vec2 expectedVelocity;
    };
    const std::vector<Case> cases{
        {0.0, Vec2{0.02, 0.03}, Vec2{0.03, 0.02}, Vec2{0.2, 0.1}},
        {kPi / 2.0, Vec2{0.02, 0.03}, Vec2{0.02, -0.03}, Vec2{0.1, -0.2}},
        {-kPi / 2.0, Vec2{0.02, 0.03}, Vec2{-0.02, 0.03}, Vec2{-0.1, 0.2}},
    };
    for (const Case& item : cases) {
        EkfLandingProjection projection = makeProjection();
        const FeatureWorldSample feature = makeFeature(1.0, 1.0, 3.2, -1.1, 3.0, -1.0, item.yaw);
        const std::optional<LandingWorldFeedback> first =
            projection.step(1.0, feature, makeProjectionEkf(1.0), Vec2{0.1, 0.2});
        ASSERT_TRUE(first.has_value());
        EXPECT_EQ(first->source, "visual");
        EXPECT_DOUBLE_EQ(first->stamp, 1.0);
        EXPECT_NEAR(first->targetWorldXy.x(), 3.2, 1.0e-12);
        EXPECT_NEAR(first->targetWorldXy.y(), -1.1, 1.0e-12);
        EXPECT_NEAR(first->positionWorldXy.x(), 3.0, 1.0e-12);
        EXPECT_NEAR(first->positionWorldXy.y(), -1.0, 1.0e-12);
        EXPECT_NEAR(first->velocityWorldXy.x(), item.expectedVelocity.x(), 1.0e-12);
        EXPECT_NEAR(first->velocityWorldXy.y(), item.expectedVelocity.y(), 1.0e-12);

        const std::optional<LandingWorldFeedback> second = projection.step(
            1.1, std::nullopt,
            makeProjectionEkf(1.1, 10.0 + item.moveNed.x(), 20.0 + item.moveNed.y()),
            Vec2{0.1, 0.2});
        ASSERT_TRUE(second.has_value());
        EXPECT_EQ(second->source, "ekf");
        EXPECT_NEAR(second->positionWorldXy.x(), 3.0 + item.expectedWorld.x(), 1.0e-12);
        EXPECT_NEAR(second->positionWorldXy.y(), -1.0 + item.expectedWorld.y(), 1.0e-12);
        EXPECT_NEAR(second->targetWorldXy.x(), 3.2, 1.0e-12);
        EXPECT_NEAR(second->targetWorldXy.y(), -1.1, 1.0e-12);
        EXPECT_NEAR(second->velocityWorldXy.x(), item.expectedVelocity.x(), 1.0e-12);
        EXPECT_NEAR(second->velocityWorldXy.y(), item.expectedVelocity.y(), 1.0e-12);

        // 视觉重新出现（且目标变化）也不能移动冻结目标或切回视觉。
        const FeatureWorldSample returned =
            makeFeature(1.2, 1.2, 30.0, 30.0, 3.0, -1.0, item.yaw);
        const std::optional<LandingWorldFeedback> third = projection.step(
            1.2, returned,
            makeProjectionEkf(1.2, 10.0 + item.moveNed.x(), 20.0 + item.moveNed.y()),
            Vec2{0.1, 0.2});
        ASSERT_TRUE(third.has_value());
        EXPECT_EQ(third->source, "ekf");
        EXPECT_NEAR(third->targetWorldXy.x(), 3.2, 1.0e-12);
        EXPECT_NEAR(third->targetWorldXy.y(), -1.1, 1.0e-12);
    }
}

TEST(EkfLandingProjectionTest, EkfResetRevokesProjectionAndFailureIsSticky) {
    EkfLandingProjection projection = makeProjection();
    const FeatureWorldSample feature = makeFeature(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    ASSERT_TRUE(projection.step(1.0, feature, makeProjectionEkf(1.0), Vec2{0.0, 0.0}).has_value());
    EXPECT_EQ(projection.reason(), "visual");
    EXPECT_FALSE(
        projection.step(1.1, std::nullopt, makeProjectionEkf(1.1, 10.0, 20.0, 1), Vec2{0.0, 0.0})
            .has_value());
    EXPECT_EQ(projection.reason(), "estimator_reset");
    EXPECT_EQ(projection.mode(), "failed");
    EXPECT_FALSE(projection
                     .step(1.2, makeFeature(1.2, 1.2, 0.0, 0.0, 0.0, 0.0, 0.0),
                           makeProjectionEkf(1.2), Vec2{0.0, 0.0})
                     .has_value());
    EXPECT_EQ(projection.reason(), "estimator_reset");
    projection.reset();
    EXPECT_EQ(projection.reason(), "unseeded");
    EXPECT_EQ(projection.mode(), "visual");
    const std::optional<LandingWorldFeedback> recovered = projection.step(
        1.2, makeFeature(1.2, 1.2, 0.0, 0.0, 0.0, 0.0, 0.0), makeProjectionEkf(1.2),
        Vec2{0.0, 0.0});
    ASSERT_TRUE(recovered.has_value());
    EXPECT_EQ(recovered->source, "visual");
}

TEST(EkfLandingProjectionTest, UnsynchronizedOrMissingEvidenceNeverSeeds) {
    EkfLandingProjection projection = makeProjection();
    const FeatureWorldSample unsynchronized =
        makeFeature(1.0, 0.9, 0.0, 0.0, 0.0, 0.0, 0.0);
    EXPECT_FALSE(projection.step(1.0, unsynchronized, makeProjectionEkf(1.0), Vec2{0.0, 0.0})
                     .has_value());
    EXPECT_EQ(projection.reason(), "feature_pose_pair_invalid");
    projection.reset();
    EXPECT_FALSE(projection
                     .step(1.0, makeFeature(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0), std::nullopt,
                           Vec2{0.0, 0.0})
                     .has_value());
    EXPECT_EQ(projection.reason(), "ekf_sample_missing");
    EXPECT_EQ(projection.mode(), "failed");
}

TEST(EkfLandingProjectionTest, FeaturePairValidationCoversClockSkewAndYaw) {
    struct Case {
        double now;
        FeatureWorldSample feature;
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<Case> cases;
    cases.push_back({1.0, makeFeature(1.01, 1.0)});   // feature.stamp 未来
    cases.push_back({1.0, makeFeature(0.7, 0.7)});    // 0.3 s > maxAge 0.2 s
    cases.push_back({1.0, makeFeature(1.0, 0.7)});    // vehicle_stamp 过期
    cases.push_back({1.0, makeFeature(1.0, 1.01)});   // vehicle_stamp 未来
    cases.push_back({1.0, makeFeature(1.0, 0.94)});   // 偏斜 0.06 s > 0.05 s
    cases.push_back({1.0, makeFeature(1.0, 1.0, 3.2, -1.1, 3.0, -1.0, nan)});  // yaw 非有限
    cases.push_back({nan, makeFeature(1.0, 1.0)});    // now 非有限
    for (const Case& item : cases) {
        EkfLandingProjection projection = makeProjection();
        EXPECT_FALSE(projection.step(item.now, item.feature, makeProjectionEkf(1.0), Vec2{0.0, 0.0})
                         .has_value());
        EXPECT_EQ(projection.reason(), "feature_pose_pair_invalid");
        EXPECT_EQ(projection.mode(), "failed");
    }
}

TEST(EkfLandingProjectionTest, VelocityLimitInvalidVectorsAndBoundary) {
    const FeatureWorldSample feature = makeFeature(1.0, 1.0, 3.2, -1.1, 3.0, -1.0, 0.0);
    {
        EkfLandingProjection projection = makeProjection();
        EXPECT_FALSE(projection.step(1.0, feature, makeProjectionEkf(1.0), Vec2{2.0001, 0.0})
                         .has_value());
        EXPECT_EQ(projection.reason(), "ekf_velocity_limit");
        EXPECT_EQ(projection.mode(), "failed");
    }
    {
        EkfLandingProjection projection = makeProjection();
        const std::optional<LandingWorldFeedback> boundary =
            projection.step(1.0, feature, makeProjectionEkf(1.0), Vec2{2.0, 0.0});
        ASSERT_TRUE(boundary.has_value());
        EXPECT_EQ(boundary->source, "visual");
        EXPECT_NEAR(boundary->velocityWorldXy.x(), 0.0, 1.0e-12);
        EXPECT_NEAR(boundary->velocityWorldXy.y(), 2.0, 1.0e-12);
    }
    {
        EkfLandingProjection projection = makeProjection();
        EXPECT_FALSE(projection.step(1.0, feature, makeProjectionEkf(1.0),
                                     Vec2{std::numeric_limits<double>::quiet_NaN(), 0.0})
                         .has_value());
        EXPECT_EQ(projection.reason(), "invalid_vector");
    }
    {
        EkfLandingProjection projection = makeProjection();
        const FeatureWorldSample badTarget =
            makeFeature(1.0, 1.0, std::numeric_limits<double>::quiet_NaN(), -1.1, 3.0, -1.0, 0.0);
        EXPECT_FALSE(projection.step(1.0, badTarget, makeProjectionEkf(1.0), Vec2{0.0, 0.0})
                         .has_value());
        EXPECT_EQ(projection.reason(), "invalid_vector");
    }
    {
        EkfLandingProjection projection = makeProjection();
        const FeatureWorldSample badVehicle = makeFeature(
            1.0, 1.0, 3.2, -1.1, 3.0, std::numeric_limits<double>::infinity(), 0.0);
        EXPECT_FALSE(projection.step(1.0, badVehicle, makeProjectionEkf(1.0), Vec2{0.0, 0.0})
                         .has_value());
        EXPECT_EQ(projection.reason(), "invalid_vector");
    }
}

TEST(EkfLandingProjectionTest, DelayedFeaturePairPropagatesToLatestEkfTime) {
    EkfLandingProjection projection = makeProjection();
    const FeatureWorldSample feature = makeFeature(1.0, 1.0, 3.2, -1.1, 3.0, -1.0, 0.0);
    const std::optional<LandingWorldFeedback> delayed = projection.step(
        1.1, feature, makeProjectionEkf(1.1, 10.02, 20.03), Vec2{0.1, 0.2},
        makeProjectionEkf(1.0, 10.0, 20.0));
    ASSERT_TRUE(delayed.has_value());
    EXPECT_EQ(delayed->source, "visual");
    EXPECT_NEAR(delayed->positionWorldXy.x(), 3.03, 1.0e-12);
    EXPECT_NEAR(delayed->positionWorldXy.y(), -0.98, 1.0e-12);
    EXPECT_NEAR(delayed->targetWorldXy.x(), 3.2, 1.0e-12);
    EXPECT_NEAR(delayed->targetWorldXy.y(), -1.1, 1.0e-12);
    const std::optional<LandingWorldFeedback> coasted =
        projection.step(1.12, std::nullopt, makeProjectionEkf(1.12, 10.02, 20.03), Vec2{0.1, 0.2});
    ASSERT_TRUE(coasted.has_value());
    EXPECT_EQ(coasted->source, "ekf");
    EXPECT_NEAR(coasted->targetWorldXy.x(), 3.2, 1.0e-12);
    EXPECT_NEAR(coasted->targetWorldXy.y(), -1.1, 1.0e-12);
}

TEST(EkfLandingProjectionTest, ResetBetweenFeaturePairAndLatestSampleIsRejected) {
    EkfLandingProjection projection = makeProjection();
    const FeatureWorldSample feature = makeFeature(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    EXPECT_FALSE(projection
                     .step(1.1, feature, makeProjectionEkf(1.1, 10.0, 20.0, 1), Vec2{0.0, 0.0},
                           makeProjectionEkf(1.0, 10.0, 20.0, 0))
                     .has_value());
    EXPECT_EQ(projection.reason(), "estimator_reset");
    EXPECT_EQ(projection.mode(), "failed");
}

TEST(EkfLandingProjectionTest, SeedAndLatestUpdateFailuresResetProjection) {
    const FeatureWorldSample feature = makeFeature(1.0, 1.0, 3.2, -1.1, 3.0, -1.0, 0.0);
    {
        EkfLandingProjection projection = makeProjection();
        EkfReferenceSample paired = makeProjectionEkf(1.0, 10.0, 20.0, 0);
        paired.constantPositionMode = true;
        EXPECT_FALSE(projection
                         .step(1.1, feature, makeProjectionEkf(1.1, 10.02, 20.03), Vec2{0.1, 0.2},
                               paired)
                         .has_value());
        EXPECT_EQ(projection.reason(), "estimator_unavailable");
        EXPECT_EQ(projection.mode(), "failed");
    }
    {
        EkfLandingProjection projection = makeProjection();
        EkfReferenceSample latestInvalid = makeProjectionEkf(1.1, 10.02, 20.03, 0);
        latestInvalid.positionNedXy.x() = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(projection
                         .step(1.1, feature, latestInvalid, Vec2{0.1, 0.2},
                               makeProjectionEkf(1.0, 10.0, 20.0, 0))
                         .has_value());
        EXPECT_EQ(projection.reason(), "sample_invalid");
        EXPECT_EQ(projection.mode(), "failed");
        projection.reset();
        EXPECT_EQ(projection.reason(), "unseeded");
        EXPECT_EQ(projection.mode(), "visual");
        const std::optional<LandingWorldFeedback> recovered = projection.step(
            1.1, makeFeature(1.1, 1.1, 3.2, -1.1, 3.0, -1.0, 0.0),
            makeProjectionEkf(1.1, 10.0, 20.0), Vec2{0.0, 0.0});
        ASSERT_TRUE(recovered.has_value());
        EXPECT_EQ(recovered->source, "visual");
    }
}

}  // namespace
}  // namespace boomBirds::legacy
