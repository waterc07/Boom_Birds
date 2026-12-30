#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/MissionTypes.hpp"
#include "navigation/trajectory/Guidance.hpp"
#include "navigation/trajectory/PathTiming.hpp"
#include "navigation/trajectory/RoutePlan.hpp"

namespace boomBirds {
namespace {

using navigation::buildReturnLegs;
using navigation::cruiseLimit;
using navigation::cruiseMiddle;
using navigation::homeForTeam;
using navigation::kHomeEnuXM;
using navigation::kHomeEnuYM;
using navigation::kHomeEnuZM;
using navigation::loadRoutePackageFile;
using navigation::loadWaypointPlanFile;
using navigation::makePathMissionReference;
using navigation::modeLimit;
using navigation::obstacleSpeed;
using navigation::parseRoutePackageJson;
using navigation::parseWaypointPlanJson;
using navigation::PathField;
using navigation::PathReferenceOptions;
using navigation::PathSamples;
using navigation::ReturnLeg;
using navigation::ReturnMode;
using navigation::RouteError;
using navigation::RouteGuidanceMode;
using navigation::routePlanFromMissionDefinition;
using navigation::routePlanFromWaypointPlan;
using navigation::RoutePlan;
using navigation::RouteTask;
using navigation::RouteWaypoint;
using navigation::ShadowVolumeOptions;
using navigation::toMissionDefinition;
using navigation::TrajectoryError;
using navigation::TrajectoryPhase;
using navigation::TrajectoryReferencePlayer;
using navigation::TrajectoryState;
using navigation::validateRoutePlan;
using navigation::WaypointPlan;
using navigation::WaypointPlanRouteOptions;
using navigation::WaypointPlanPoint;

constexpr double kPi = 3.14159265358979323846;
constexpr double kHomeYaw135Rad = 135.0 * kPi / 180.0;

std::atomic<std::uint64_t> gTempCounter{0};

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

[[nodiscard]] PathSamples makePath(std::vector<double> t, std::vector<Vec3> p, std::vector<Vec3> v,
                                   std::vector<Vec3> a) {
    PathSamples path;
    path.t = std::move(t);
    path.p = std::move(p);
    path.v = std::move(v);
    path.a = std::move(a);
    return path;
}

[[nodiscard]] PathSamples goldenTurnPath() {
    return makePath({0.0, 0.5, 1.0}, {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}},
                    {Vec3{0.75, 0, 0}, Vec3{2.0, 0, 0}, Vec3{0, 0, 0}},
                    {Vec3{1.0, 0.5, 0}, Vec3{2.0, 2.6, 0}, Vec3{0, 0, 0}});
}

void expectPathNear(const PathSamples& actual, const PathSamples& expected, double tolerance) {
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(actual.t[i], expected.t[i], tolerance) << "t[" << i << "]";
        for (int axis = 0; axis < 3; ++axis) {
            EXPECT_NEAR(actual.p[i][axis], expected.p[i][axis], tolerance) << "p[" << i << "][" << axis << "]";
            EXPECT_NEAR(actual.v[i][axis], expected.v[i][axis], tolerance) << "v[" << i << "][" << axis << "]";
            EXPECT_NEAR(actual.a[i][axis], expected.a[i][axis], tolerance) << "a[" << i << "][" << axis << "]";
        }
    }
}

template <typename Callable>
void expectThrowTrajectory(const Callable& callable, const std::string& label) {
    SCOPED_TRACE(label);
    EXPECT_THROW(callable(), TrajectoryError);
}

template <typename Callable>
void expectThrowRoute(const Callable& callable, const std::string& label) {
    SCOPED_TRACE(label);
    EXPECT_THROW(callable(), RouteError);
}

class TempTextFile {
public:
    TempTextFile(const std::string& name, const std::string& content) {
        static const std::uint64_t runId = static_cast<std::uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        const std::string fileName = "bb_nav_traj_" + std::to_string(runId) + "_" +
                                     std::to_string(gTempCounter.fetch_add(1)) + "_" + name;
        path_ = std::filesystem::temp_directory_path() / fileName;
        std::ofstream output(path_, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw std::runtime_error("cannot create temp JSON file");
        }
        output << content;
        output.close();
    }
    ~TempTextFile() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }
    TempTextFile(const TempTextFile&) = delete;
    TempTextFile& operator=(const TempTextFile&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

[[nodiscard]] std::string replaceOnce(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        return {};
    }
    text.replace(position, from.size(), to);
    return text;
}

[[nodiscard]] std::string legacyPlanJson() {
    return R"json({
  "name": "东线双点",
  "team": "blue",
  "points": [
    {"x": -1.4, "y": 4.0, "h": 0.58, "speed": 1.56, "hold": 0.0},
    {"x": 1.6, "y": 4.0, "h": 0.58, "speed": 1.56, "hold": 0.0, "yaw": 270}
  ],
  "fault": 2,
  "gap": 2.2
})json";
}

[[nodiscard]] std::string routePackageJson() {
    return R"json({
  "schema": "boom-birds.route.v1",
  "terrain": "27uc",
  "mission": {
    "name": "uc",
    "team": "red",
    "tmf_size": 16,
    "radar_board": true,
    "points": [{"x": 1.0, "y": 2.0, "h": 0.5, "speed": 1.0, "hold": 0.0}]
  },
  "guidance": "waypoints"
})json";
}

void expectPlanRejected(const std::string& json, const std::string& expectedPart, const std::string& label) {
    SCOPED_TRACE(label);
    ASSERT_FALSE(json.empty());
    try {
        (void)parseWaypointPlanJson(json);
        ADD_FAILURE() << "expected RouteError";
    } catch (const RouteError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find(expectedPart), std::string::npos) << message;
    }
}

void expectRouteRejected(const std::string& json, const std::string& expectedPart, const std::string& label) {
    SCOPED_TRACE(label);
    ASSERT_FALSE(json.empty());
    try {
        (void)parseRoutePackageJson(json);
        ADD_FAILURE() << "expected RouteError";
    } catch (const RouteError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find(expectedPart), std::string::npos) << message;
    }
}

// ---------------------------------------------------------------------------
// Path timing: golden values computed by running the legacy Python module.
// ---------------------------------------------------------------------------

TEST(NavTrajectoryTest, SamplePathClampsAndInterpolatesLikeLegacy) {
    const PathSamples path = makePath(
        {0.0, 1.0, 2.0},
        {Vec3{0, 0, 1}, Vec3{1, 0, 2}, Vec3{1, 1, 3}},
        {Vec3{0, 0, 0}, Vec3{1, 0, 0.5}, Vec3{0, 1, -0.5}},
        {Vec3{0, 0, 0}, Vec3{0.5, 0, 0}, Vec3{0, 0.5, 0}});
    const auto expectSample = [&path](double t, Vec2 expectedPosition, Vec2 expectedVelocity) {
        const Vec2 position = navigation::samplePath(path, t, PathField::Position);
        const Vec2 velocity = navigation::samplePath(path, t, PathField::Velocity);
        EXPECT_NEAR(position.x(), expectedPosition.x(), 1.0e-12) << t;
        EXPECT_NEAR(position.y(), expectedPosition.y(), 1.0e-12) << t;
        EXPECT_NEAR(velocity.x(), expectedVelocity.x(), 1.0e-12) << t;
        EXPECT_NEAR(velocity.y(), expectedVelocity.y(), 1.0e-12) << t;
    };
    expectSample(-5.0, Vec2{0, 0}, Vec2{0, 0});
    expectSample(0.0, Vec2{0, 0}, Vec2{0, 0});
    expectSample(0.25, Vec2{0.25, 0}, Vec2{0.25, 0});
    expectSample(0.5, Vec2{0.5, 0}, Vec2{0.5, 0});
    expectSample(1.25, Vec2{1.0, 0.25}, Vec2{0.75, 0.25});
    expectSample(2.0, Vec2{1.0, 1.0}, Vec2{0.0, 1.0});
    expectSample(10.0, Vec2{1.0, 1.0}, Vec2{0.0, 1.0});

    const Vec3 position3d = navigation::samplePathVector(path, 1.25, PathField::Position);
    EXPECT_NEAR(position3d.x(), 1.0, 1e-12);
    EXPECT_NEAR(position3d.y(), 0.25, 1e-12);
    EXPECT_NEAR(position3d.z(), 2.25, 1e-12);
    const Vec3 velocity3d = navigation::samplePathVector(path, 1.25, PathField::Velocity);
    EXPECT_NEAR(velocity3d.z(), 0.25, 1e-12);
    const Vec3 acceleration3d = navigation::samplePathVector(path, 0.25, PathField::Acceleration);
    EXPECT_NEAR(acceleration3d.x(), 0.125, 1e-12);
    EXPECT_NEAR(acceleration3d.y(), 0.0, 1e-12);
}

TEST(NavTrajectoryTest, SamplePathRejectsNonFiniteAndInvalidPaths) {
    const PathSamples base = goldenTurnPath();
    expectThrowTrajectory([&] { (void)navigation::samplePath(base, std::numeric_limits<double>::quiet_NaN(), PathField::Position); }, "NaN sample time");
    expectThrowTrajectory([&] { (void)navigation::samplePath(base, std::numeric_limits<double>::infinity(), PathField::Position); }, "infinite sample time");
    {
        PathSamples bad = base;
        bad.t = {0.0, 2.0, 1.0};
        expectThrowTrajectory([&] { (void)navigation::samplePath(bad, 0.5, PathField::Position); }, "decreasing time");
    }
    {
        PathSamples bad = base;
        bad.t = {0.0, 1.0, 1.0};
        expectThrowTrajectory([&] { (void)navigation::samplePath(bad, 0.5, PathField::Position); }, "duplicate time");
    }
    {
        PathSamples bad = base;
        bad.t[1] = std::numeric_limits<double>::infinity();
        expectThrowTrajectory([&] { (void)bad.validate(); }, "infinite time");
    }
    {
        PathSamples bad = base;
        bad.p[1].y() = std::numeric_limits<double>::quiet_NaN();
        expectThrowTrajectory([&] { (void)navigation::samplePath(bad, 0.5, PathField::Position); }, "NaN position");
    }
    {
        PathSamples bad = base;
        bad.v[2].z() = std::numeric_limits<double>::infinity();
        expectThrowTrajectory([&] { (void)bad.validate(); }, "infinite velocity");
    }
    {
        PathSamples bad = base;
        bad.a[0].x() = std::numeric_limits<double>::quiet_NaN();
        expectThrowTrajectory([&] { (void)bad.validate(); }, "NaN acceleration");
    }
    {
        PathSamples bad = base;
        bad.t.pop_back();
        expectThrowTrajectory([&] { (void)bad.validate(); }, "size mismatch");
    }
    {
        PathSamples empty;
        expectThrowTrajectory([&] { (void)empty.validate(); }, "empty path");
    }
    {
        PathSamples single;
        single.t = {0.0};
        single.p = {Vec3::Zero()};
        single.v = {Vec3::Zero()};
        single.a = {Vec3::Zero()};
        expectThrowTrajectory([&] { (void)navigation::samplePath(single, 0.0, PathField::Position); }, "one sample");
    }
}

TEST(NavTrajectoryTest, CruiseAndModeSpeedLimitsMatchLegacyGolden) {
    EXPECT_NEAR(cruiseLimit(), 2.5597687784012386, 1.0e-12);
    EXPECT_NEAR(modeLimit(32), 2.5597687784012386, 1.0e-12);
    EXPECT_NEAR(modeLimit(16), 3.224318125460256, 1.0e-12);
    EXPECT_NEAR(modeLimit(), modeLimit(32), 1.0e-15);
    EXPECT_NEAR(cruiseLimit(3.0), modeLimit(16), 1.0e-12);
    EXPECT_DOUBLE_EQ(cruiseLimit(0.7), 0.0);
    EXPECT_DOUBLE_EQ(cruiseLimit(0.0), 0.0);
    expectThrowTrajectory([] { (void)modeLimit(8); }, "modeLimit 8");
    expectThrowTrajectory([] { (void)modeLimit(24); }, "modeLimit 24");
    expectThrowTrajectory([] { (void)cruiseLimit(std::numeric_limits<double>::quiet_NaN()); }, "NaN range");

    EXPECT_NEAR(obstacleSpeed(16, false), modeLimit(16), 1.0e-12);
    EXPECT_NEAR(obstacleSpeed(32, false), modeLimit(32), 1.0e-12);
    EXPECT_DOUBLE_EQ(obstacleSpeed(16, true), 2.295);
    EXPECT_DOUBLE_EQ(obstacleSpeed(32, true), 2.295);
    EXPECT_DOUBLE_EQ(obstacleSpeed(navigation::ObstacleOptions{16, true}), 2.295);
    for (const double speed : {modeLimit(32), obstacleSpeed(32, true)}) {
        EXPECT_LE(0.25 * speed + speed * speed / 7.2, 1.55 + 1.0e-12);
    }
    const double speed16 = modeLimit(16);
    EXPECT_LE(0.25 * speed16 + speed16 * speed16 / 7.2, 2.25 + 1.0e-12);
}

TEST(NavTrajectoryTest, RetimeTurnKeepsGeometryAndMatchesLegacyGolden) {
    const PathSamples original = goldenTurnPath();
    const auto adjusted = navigation::retimeTurn(original);
    ASSERT_TRUE(adjusted.has_value());
    ASSERT_EQ(adjusted->size(), 3u);
    EXPECT_NEAR(adjusted->t[0], 0.0, 0.0);
    EXPECT_NEAR(adjusted->t[1], 0.624390243902439, 1.0e-12);
    EXPECT_NEAR(adjusted->t[2], 1.248780487804878, 1.0e-12);
    EXPECT_NEAR(adjusted->v[0].x(), 0.6005859375, 1.0e-12);
    EXPECT_NEAR(adjusted->v[1].x(), 1.6015625, 1.0e-12);
    EXPECT_NEAR(adjusted->a[0].x(), 0.6412506103515625, 1.0e-12);
    EXPECT_NEAR(adjusted->a[0].y(), 0.32062530517578125, 1.0e-12);
    EXPECT_NEAR(adjusted->a[1].x(), 1.282501220703125, 1.0e-12);
    EXPECT_NEAR(adjusted->a[1].y(), 1.6672515869140625, 1.0e-12);
    for (std::size_t i = 0; i < original.size(); ++i) {
        EXPECT_DOUBLE_EQ(adjusted->p[i].x(), original.p[i].x());
        EXPECT_DOUBLE_EQ(adjusted->p[i].y(), original.p[i].y());
        EXPECT_DOUBLE_EQ(adjusted->p[i].z(), original.p[i].z());
    }
    for (std::size_t i = 0; i < adjusted->size(); ++i) {
        const Vec3 demand = 0.94 * adjusted->a[i] + 1.2 * adjusted->v[i];
        EXPECT_LE(std::hypot(demand.x(), demand.y()), 3.50 + 1.0e-12);
    }
    const auto again = navigation::retimeTurn(*adjusted);
    ASSERT_TRUE(again.has_value());
    expectPathNear(*again, *adjusted, 1.0e-12);
    PathSamples feasible = original;
    feasible.v[1] = Vec3{0.2, 0.0, 0.0};
    feasible.a[0] = Vec3{0.1, 0.0, 0.0};
    feasible.a[1] = Vec3{0.2, 0.0, 0.0};
    const auto same = navigation::retimeTurn(feasible);
    ASSERT_TRUE(same.has_value());
    expectPathNear(*same, feasible, 0.0);
    PathSamples infeasible = makePath({0.0, 1.0}, {Vec3{0, 0, 0}, Vec3{1, 0, 0}},
                                      {Vec3{1.0e6, 0, 0}, Vec3{1.0e6, 0, 0}},
                                      {Vec3{0, 0, 0}, Vec3{0, 0, 0}});
    EXPECT_FALSE(navigation::retimeTurn(infeasible).has_value());
    PathSamples bad = original;
    bad.t = {0.0, 1.0, 0.5};
    expectThrowTrajectory([&] { (void)navigation::retimeTurn(bad); }, "non-monotonic retimeTurn");
}

TEST(NavTrajectoryTest, RetimeDockLimitsTerminalSpeedAndMatchesLegacyGolden) {
    std::vector<double> times;
    std::vector<Vec3> p;
    std::vector<Vec3> v;
    std::vector<Vec3> a;
    for (int i = 0; i <= 50; ++i) {
        const double t = 0.04 * i;
        times.push_back(t);
        p.push_back(Vec3{1.2 * t, 0.0, 0.0});
        v.push_back(Vec3{1.2, 0.0, 0.0});
        a.push_back(Vec3::Zero());
    }
    const PathSamples original = makePath(times, p, v, a);
    const auto adjusted = navigation::retimeDock(original);
    ASSERT_TRUE(adjusted.has_value());
    ASSERT_EQ(adjusted->size(), original.size());
    EXPECT_NEAR(adjusted->t.back(), 3.701333988106467, 1.0e-9);
    EXPECT_NEAR(adjusted->t[0], 0.0, 0.0);
    EXPECT_NEAR(adjusted->t[1], 0.04, 1.0e-12);
    EXPECT_NEAR(adjusted->t[48], 3.1844947799686527, 1.0e-9);
    EXPECT_NEAR(adjusted->t[49], 3.4375601795971353, 1.0e-9);
    EXPECT_LE(adjusted->v.back().norm(), 0.180001);
    EXPECT_NEAR(adjusted->v.back().x(), 0.18000000000000002, 1.0e-9);
    EXPECT_NEAR(adjusted->v[0].x(), 1.2, 1.0e-12);
    EXPECT_NEAR(adjusted->v[1].x(), 1.2, 1.0e-12);
    EXPECT_NEAR(adjusted->a[25].x(), -0.45070183866093233, 1.0e-9);
    EXPECT_NEAR(adjusted->a[50].x(), 0.0, 1.0e-9);
    for (std::size_t i = 0; i < original.size(); ++i) {
        EXPECT_DOUBLE_EQ(adjusted->p[i].x(), original.p[i].x());
        EXPECT_DOUBLE_EQ(adjusted->p[i].y(), original.p[i].y());
        EXPECT_DOUBLE_EQ(adjusted->p[i].z(), original.p[i].z());
        const Vec3 thrust = 0.94 * adjusted->a[i] + 1.2 * adjusted->v[i];
        EXPECT_LE(std::hypot(thrust.x(), thrust.y()), 3.50 + 1.0e-9);
    }
    for (std::size_t i = 1; i < original.size(); ++i) {
        const double oldStep = original.t[i] - original.t[i - 1];
        const double newStep = adjusted->t[i] - adjusted->t[i - 1];
        EXPECT_GT(newStep, 0.0);
        EXPECT_GE(newStep, oldStep - 1.0e-8);
    }
    PathSamples slow = original;
    for (Vec3& velocity : slow.v) {
        velocity = Vec3{0.18, 0.0, 0.0};
    }
    const auto slowAdjusted = navigation::retimeDock(slow);
    ASSERT_TRUE(slowAdjusted.has_value());
    expectPathNear(*slowAdjusted, slow, 0.0);
    PathSamples bad = original;
    bad.t.assign(bad.t.size(), 0.0);
    expectThrowTrajectory([&] { (void)navigation::retimeDock(bad); }, "zero-diff retimeDock");
    bad = original;
    bad.t[10] = bad.t[9];
    expectThrowTrajectory([&] { (void)navigation::retimeDock(bad); }, "duplicate time retimeDock");
}

TEST(NavTrajectoryTest, CruiseMiddleAcceleratesMiddleWithinLimitsAndMatchesLegacyGolden) {
    std::vector<double> times;
    std::vector<Vec3> p;
    std::vector<Vec3> v;
    std::vector<Vec3> a;
    for (int i = 0; i <= 150; ++i) {
        const double t = 0.04 * i;
        times.push_back(t);
        p.push_back(Vec3{0.6 * t, 0.0, 0.0});
        v.push_back(Vec3{0.6, 0.0, 0.0});
        a.push_back(Vec3::Zero());
    }
    const PathSamples original = makePath(times, p, v, a);
    const PathSamples adjusted = cruiseMiddle(original, 1.1);
    EXPECT_NEAR(adjusted.t.back(), 4.74341649025257, 1.0e-9);
    EXPECT_LT(adjusted.t.back(), original.t.back());
    EXPECT_NEAR(adjusted.t[1], 0.03999473836519745, 1.0e-12);
    EXPECT_NEAR(adjusted.t[2], 0.07996845600268715, 1.0e-12);
    EXPECT_NEAR(adjusted.t[3], 0.11990023513901729, 1.0e-12);
    EXPECT_NEAR(adjusted.v[1].x(), 0.6001578905822055, 1.0e-12);
    EXPECT_NEAR(adjusted.v.back().x(), 0.6, 1.0e-12);
    EXPECT_NEAR(adjusted.a.back().x(), 0.0, 1.0e-12);
    EXPECT_NEAR(adjusted.a[0].x(), 0.0, 1.0e-12);
    for (std::size_t i = 0; i < original.size(); ++i) {
        EXPECT_DOUBLE_EQ(adjusted.p[i].x(), original.p[i].x());
        EXPECT_DOUBLE_EQ(adjusted.p[i].y(), original.p[i].y());
        EXPECT_LE(std::hypot(adjusted.v[i].x(), adjusted.v[i].y()), 1.1 + 1.0e-12);
        EXPECT_LE(std::hypot(adjusted.a[i].x(), adjusted.a[i].y()), 3.50 + 1.0e-12);
        const Vec3 thrust = 0.94 * adjusted.a[i] + 1.2 * adjusted.v[i];
        EXPECT_LE(std::hypot(thrust.x(), thrust.y()), 3.50 + 1.0e-12);
    }
    for (std::size_t i = 1; i < adjusted.size(); ++i) {
        EXPECT_GT(adjusted.t[i], adjusted.t[i - 1]);
    }
    const PathSamples tooTight = cruiseMiddle(original, 0.64);
    expectPathNear(tooTight, original, 0.0);
    PathSamples shortPath = makePath({0.0, 1.0, 2.0}, {Vec3{0, 0, 0}, Vec3{0.6, 0, 0}, Vec3{1.2, 0, 0}},
                                     {Vec3{0.6, 0, 0}, Vec3{0.6, 0, 0}, Vec3{0.6, 0, 0}},
                                     {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()});
    expectPathNear(cruiseMiddle(shortPath, 1.1), shortPath, 0.0);
    expectThrowTrajectory([&] { (void)cruiseMiddle(original, 0.0); }, "zero vmax");
    expectThrowTrajectory([&] { (void)cruiseMiddle(original, std::numeric_limits<double>::quiet_NaN()); }, "NaN vmax");
}

TEST(NavTrajectoryTest, LegClockCompensatesAlongTrackLag) {
    const PathSamples path = makePath({0.0, 1.0, 2.0}, {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{2, 0, 0}},
                                      {Vec3{1, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 0, 0}},
                                      {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()});
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.04, Vec2{0.3, 0.0}), 0.964, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.1, Vec2{0.3, 0.0}), 0.91, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.04, Vec2{1.0, 0.4}), 1.0, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.04, Vec2{1.1, 0.0}), 1.0, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.04, Vec2{0.96, 0.0}), 1.0, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, 0.0, Vec2{0.3, 0.0}), 1.0, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(path, 1.0, -0.04, Vec2{0.3, 0.0}), 1.0, 1.0e-12);
    PathSamples slow = path;
    slow.v.assign(slow.v.size(), Vec3{0.2, 0.0, 0.0});
    EXPECT_NEAR(navigation::legClock(slow, 1.0, 0.04, Vec2{0.3, 0.0}), 1.0, 1.0e-12);
    EXPECT_NEAR(navigation::legClock(PathSamples{}, 1.0, 0.04, Vec2{0.3, 0.0}), 1.0, 1.0e-12);
    expectThrowTrajectory([&] { (void)navigation::legClock(path, std::numeric_limits<double>::quiet_NaN(), 0.04, Vec2{0.3, 0.0}); }, "NaN age");
    expectThrowTrajectory([&] { (void)navigation::legClock(path, 1.0, 0.04, Vec2{std::numeric_limits<double>::quiet_NaN(), 0.0}); }, "NaN position");
}

TEST(NavTrajectoryTest, LateralClearancePadsOnlyMidcourseAndMatchesLegacyGolden) {
    const Vec2 start{1.0, -1.0};
    const Vec2 goal{1.0, 2.0};
    const std::vector<Vec2> cloud{{1.0, -0.85}, {1.0, 0.0}, {1.0, 1.8}, {1.8, 0.6}};
    const std::vector<Vec2> enlarged = navigation::lateralClearance(cloud, start, goal);
    ASSERT_EQ(enlarged.size(), 10u);
    for (std::size_t i = 0; i < cloud.size(); ++i) {
        EXPECT_DOUBLE_EQ(enlarged[i].x(), cloud[i].x());
        EXPECT_DOUBLE_EQ(enlarged[i].y(), cloud[i].y());
    }
    const double expectedX[] = {0.79, 0.86, 0.93, 1.07, 1.14, 1.21};
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(enlarged[4 + i].x(), expectedX[i], 1.0e-12);
        EXPECT_NEAR(enlarged[4 + i].y(), 0.0, 1.0e-12);
    }
    EXPECT_EQ(navigation::lateralClearance(cloud, start, start), cloud);
    EXPECT_TRUE(navigation::lateralClearance(std::vector<Vec2>{}, start, goal).empty());
    std::vector<Vec2> shifted = cloud;
    for (Vec2& point : shifted) {
        point += Vec2{1.0, 1.0};
    }
    EXPECT_EQ(navigation::lateralClearance(shifted, Vec2{0.0, 0.0}, Vec2{0.0, 3.0}), shifted);
    std::vector<Vec2> badCloud = cloud;
    badCloud[1].x() = std::numeric_limits<double>::quiet_NaN();
    expectThrowTrajectory([&] { (void)navigation::lateralClearance(badCloud, start, goal); }, "NaN cloud");
}

TEST(NavTrajectoryTest, ShadowVolumeMatchesLegacyNoSweepGolden) {
    const std::vector<Vec2> cloud{{1.0, 0.08}, {1.1, 0.01}, {1.2, 0.11}, {3.0, 1.5}};
    const Vec2 origin{0.0, 0.0};
    const Vec2 axis{1.0, 0.0};
    const std::vector<Vec2> basic = navigation::shadowVolume(cloud, origin, axis, 4.0, {});
    ASSERT_EQ(basic.size(), 446u);
    for (std::size_t i = 0; i < cloud.size(); ++i) {
        EXPECT_DOUBLE_EQ(basic[i].x(), cloud[i].x());
        EXPECT_DOUBLE_EQ(basic[i].y(), cloud[i].y());
    }
    double minX = 1e9;
    double maxX = -1e9;
    double minY = 1e9;
    double maxY = -1e9;
    for (std::size_t i = cloud.size(); i < basic.size(); ++i) {
        minX = std::min(minX, basic[i].x());
        maxX = std::max(maxX, basic[i].x());
        minY = std::min(minY, basic[i].y());
        maxY = std::max(maxY, basic[i].y());
    }
    EXPECT_NEAR(minX, 1.0, 1.0e-12);
    EXPECT_NEAR(maxX, 2.75, 1.0e-12);
    EXPECT_NEAR(minY, -0.4850000000000001, 1.0e-12);
    EXPECT_NEAR(maxY, 0.635, 1.0e-12);
    EXPECT_NEAR(basic[4].x(), 1.0, 1.0e-12);
    EXPECT_NEAR(basic[4].y(), 0.635, 1.0e-12);
    EXPECT_NEAR(basic.back().x(), 2.75, 1.0e-12);
    EXPECT_NEAR(basic.back().y(), -0.4850000000000001, 1.0e-12);
    std::vector<Vec2> shifted = cloud;
    for (Vec2& point : shifted) {
        point += Vec2{1.0, 1.0};
    }
    EXPECT_EQ(navigation::shadowVolume(shifted, origin, axis, 4.0, {}), shifted);

    const std::vector<Vec2> previous{{0.0, 0.0}, {0.0, 1.0}};
    const std::vector<Vec2> withPrevious =
        navigation::shadowVolume(cloud, origin, axis, 4.0, ShadowVolumeOptions{&previous, nullptr});
    ASSERT_EQ(withPrevious.size(), 446u);
    double previousMinY = 1e9;
    double previousMaxY = -1e9;
    for (std::size_t i = cloud.size(); i < withPrevious.size(); ++i) {
        previousMinY = std::min(previousMinY, withPrevious[i].y());
        previousMaxY = std::max(previousMaxY, withPrevious[i].y());
    }
    EXPECT_NEAR(previousMinY, -0.635, 1.0e-12);
    EXPECT_NEAR(previousMaxY, 0.48500000000000004, 1.0e-12);
    EXPECT_NEAR(withPrevious[4].x(), 1.0, 1.0e-12);
    EXPECT_NEAR(withPrevious[4].y(), 0.48500000000000004, 1.0e-12);
    EXPECT_NEAR(withPrevious.back().x(), 2.75, 1.0e-12);
    EXPECT_NEAR(withPrevious.back().y(), -0.635, 1.0e-12);
}

TEST(NavTrajectoryTest, ShadowVolumeSweepSideAndPreviousWideningMatchLegacyGolden) {
    const Vec2 origin{0.9, 1.0};
    const Vec2 unit{-0.6, 0.8};
    const Vec2 normal{0.8, 0.6};
    std::vector<Vec2> cloud;
    for (const Vec2& local : {Vec2{0.72, 0.0}, Vec2{1.0, 0.04}, Vec2{1.28, -0.04}}) {
        cloud.push_back(origin + local.x() * unit + local.y() * normal);
    }
    std::vector<Vec2> sweep;
    for (int alongIndex = 0; alongIndex < 10; ++alongIndex) {
        for (int acrossIndex = 0; acrossIndex < 8; ++acrossIndex) {
            const double along = 0.4 + 0.1 * alongIndex;
            const double across = 0.5 + 0.05 * acrossIndex;
            sweep.push_back(origin + along * unit - across * normal);
        }
    }
    const std::vector<Vec2> previous{origin, origin + unit + normal};
    const std::vector<Vec2> widened = navigation::shadowVolume(
        cloud, origin, unit, 3.76, ShadowVolumeOptions{&previous, &sweep});
    ASSERT_EQ(widened.size(), 481u);
    for (std::size_t i = 0; i < cloud.size(); ++i) {
        EXPECT_DOUBLE_EQ(widened[i].x(), cloud[i].x());
        EXPECT_DOUBLE_EQ(widened[i].y(), cloud[i].y());
    }
    const auto localX = [&](std::size_t i) { return (widened[i] - origin).dot(unit); };
    const auto localY = [&](std::size_t i) { return (widened[i] - origin).dot(normal); };
    double locMinX = 1e9;
    double locMaxX = -1e9;
    double locMinY = 1e9;
    double locMaxY = -1e9;
    for (std::size_t i = cloud.size(); i < widened.size(); ++i) {
        locMinX = std::min(locMinX, localX(i));
        locMaxX = std::max(locMaxX, localX(i));
        locMinY = std::min(locMinY, localY(i));
        locMaxY = std::max(locMaxY, localY(i));
    }
    EXPECT_NEAR(locMinX, 0.72, 1.0e-12);
    EXPECT_NEAR(locMaxX, 2.47, 1.0e-12);
    EXPECT_NEAR(locMinY, -0.635, 1.0e-12);
    EXPECT_NEAR(locMaxY, 0.625, 1.0e-12);
    EXPECT_NEAR(localX(cloud.size()), 0.72, 1.0e-12);
    EXPECT_NEAR(localY(cloud.size()), -0.635, 1.0e-12);
    EXPECT_NEAR(localX(widened.size() - 1), 2.47, 1.0e-12);
    EXPECT_NEAR(localY(widened.size() - 1), 0.625, 1.0e-12);

    const std::vector<Vec2> cloudBasic{{1.0, 0.08}, {1.1, 0.01}, {1.2, 0.11}, {3.0, 1.5}};
    const Vec2 axis{1.0, 0.0};
    std::vector<Vec2> sweepOnly;
    for (int alongIndex = 0; alongIndex < 10; ++alongIndex) {
        for (int acrossIndex = 0; acrossIndex < 8; ++acrossIndex) {
            sweepOnly.push_back(Vec2{0.4 + 0.1 * alongIndex, 0.5 + 0.05 * acrossIndex});
        }
    }
    const std::vector<Vec2> merged = navigation::shadowVolume(
        cloudBasic, Vec2{0.0, 0.0}, axis, 4.0, ShadowVolumeOptions{nullptr, &sweepOnly});
    ASSERT_EQ(merged.size(), 576u);
    double minY = 1e9;
    double maxY = -1e9;
    for (std::size_t i = cloudBasic.size(); i < merged.size(); ++i) {
        minY = std::min(minY, merged[i].y());
        maxY = std::max(maxY, merged[i].y());
    }
    EXPECT_NEAR(minY, -0.53, 1.0e-12);
    EXPECT_NEAR(maxY, 0.94, 1.0e-12);
    EXPECT_NEAR(merged[4].x(), 1.0, 1.0e-12);
    EXPECT_NEAR(merged[4].y(), 0.94, 1.0e-12);
    EXPECT_NEAR(merged.back().x(), 2.75, 1.0e-12);
    EXPECT_NEAR(merged.back().y(), -0.53, 1.0e-12);
}

TEST(NavTrajectoryTest, ShadowVolumeRejectsInvalidInputs) {
    const std::vector<Vec2> cloud{{1.0, 0.08}};
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(cloud, Vec2{0, 0}, Vec2{2.0, 0.0}, 4.0, {}); }, "non-unit direction");
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(cloud, Vec2{0, 0}, Vec2{1.0, 0.0}, 0.0, {}); }, "zero length");
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(cloud, Vec2{0, 0}, Vec2{1.0, 0.0}, -1.0, {}); }, "negative length");
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(cloud, Vec2{0, 0}, Vec2{1.0, 0.0}, std::numeric_limits<double>::quiet_NaN(), {}); }, "NaN length");
    const std::vector<Vec2> emptyPrevious;
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(cloud, Vec2{0, 0}, Vec2{1.0, 0.0}, 4.0, ShadowVolumeOptions{&emptyPrevious, nullptr}); }, "empty previous");
    std::vector<Vec2> badCloud = cloud;
    badCloud[0].y() = std::numeric_limits<double>::infinity();
    expectThrowTrajectory([&] { (void)navigation::shadowVolume(badCloud, Vec2{0, 0}, Vec2{1.0, 0.0}, 4.0, {}); }, "infinite cloud");
}

TEST(NavTrajectoryTest, AbruptTurnMatchesLegacyGolden) {
    const auto line = [](Vec2 direction) {
        return makePath({0.0, 1.0}, {Vec3{0, 0, 0}, Vec3{1, 0, 0}},
                        {Vec3{direction.x(), direction.y(), 0.0}, Vec3{direction.x(), direction.y(), 0.0}},
                        {Vec3::Zero(), Vec3::Zero()});
    };
    const PathSamples previous = line(Vec2{1.0, 0.0});
    EXPECT_FALSE(navigation::abruptTurn(line(Vec2{0.8, 0.1}), previous, 0.0, 0.0));
    EXPECT_FALSE(navigation::abruptTurn(line(Vec2{0.02, 0.01}), previous, 0.0, 0.0));
    EXPECT_TRUE(navigation::abruptTurn(line(Vec2{0.1, 0.8}), previous, 0.0, 0.0));
    EXPECT_TRUE(navigation::abruptTurn(line(Vec2{-1.0, 0.0}), previous, 0.0, 0.0));
    expectThrowTrajectory([&] { (void)navigation::abruptTurn(previous, previous, std::numeric_limits<double>::quiet_NaN(), 0.0); }, "NaN age");
    PathSamples bad = previous;
    bad.t = {0.0, 0.0};
    expectThrowTrajectory([&] { (void)navigation::abruptTurn(bad, previous, 0.0, 0.0); }, "non-monotonic previous");
}


[[nodiscard]] Waypoint makeWaypoint(double x, double y, double z, double yaw, double hold) {
    Waypoint waypoint;
    waypoint.positionEnuM = Vec3{x, y, z};
    waypoint.yawEnuRad = yaw;
    waypoint.holdTimeS = hold;
    return waypoint;
}

[[nodiscard]] MissionDefinition hoverDefinition() {
    MissionDefinition definition;
    definition.name = "hover_unit";
    definition.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    definition.homeYawEnuRad = 0.25;
    definition.waypoints = {makeWaypoint(0.0, 0.0, 0.8, 0.5, 1.0)};
    definition.positionToleranceM = 0.10;
    definition.speedToleranceMps = 0.15;
    definition.takeoffSpeedMps = 0.31;
    definition.transitSpeedMps = 0.42;
    definition.landingSpeedMps = 0.23;
    definition.landAtEnd = true;
    return definition;
}

[[nodiscard]] MissionDefinition transitDefinition() {
    MissionDefinition definition;
    definition.name = "transit_unit";
    definition.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    definition.homeYawEnuRad = 0.2;
    definition.waypoints = {makeWaypoint(0.0, 0.0, 0.8, 0.1, 0.0), makeWaypoint(1.0, 0.0, 0.8, 0.6, 0.5)};
    definition.positionToleranceM = 0.10;
    definition.speedToleranceMps = 0.15;
    definition.takeoffSpeedMps = 0.31;
    definition.transitSpeedMps = 0.42;
    definition.landingSpeedMps = 0.23;
    definition.landAtEnd = true;
    return definition;
}

[[nodiscard]] NavigationState navAt(const Vec3& position, double yaw = 0.0,
                                    const Vec3& velocity = Vec3::Zero()) {
    NavigationState state;
    state.positionEnuM = position;
    state.yawEnuRad = yaw;
    state.velocityEnuMps = velocity;
    return state;
}

[[nodiscard]] VehicleTelemetry telemetry(bool armed, bool landedKnown = false, bool landed = false) {
    VehicleTelemetry value;
    value.linkConnected = true;
    value.armed = armed;
    value.landedKnown = landedKnown;
    value.landed = landed;
    value.header.valid = true;
    return value;
}

void expectPlayerReference(const MissionReference& reference, double nowSeconds, std::uint64_t sequence,
                           const Vec3& target, double expectedYaw, double expectedSpeed, bool docking) {
    EXPECT_TRUE(reference.header.valid);
    EXPECT_EQ(reference.header.sampleTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.receiveTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.publishTime.nanoseconds(), at(nowSeconds).nanoseconds());
    EXPECT_EQ(reference.header.sequence, sequence);
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.isZero(0.0));
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.isZero(0.0));
    EXPECT_NEAR(reference.targetPositionEnuM.x(), target.x(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), target.y(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.z(), target.z(), 1.0e-9);
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
    EXPECT_NEAR(reference.yawEnuRad, wrapAngleRad(expectedYaw), 1.0e-9);
    EXPECT_NEAR(reference.yawRateRadps, 0.0, 1.0e-12);
    EXPECT_TRUE(reference.yawRequired);
    EXPECT_NEAR(reference.maxCommandSpeedMps, expectedSpeed, 1.0e-12);
    EXPECT_EQ(reference.docking, docking);
}

void expectInvalidPlayerReference(const MissionReference& reference) {
    EXPECT_FALSE(reference.header.valid);
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.allFinite());
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.allFinite());
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
    EXPECT_TRUE(std::isfinite(reference.maxCommandSpeedMps));
}

// ---------------------------------------------------------------------------
// Legacy waypoint plan / route package parsing and validation.
// ---------------------------------------------------------------------------

TEST(NavTrajectoryTest, ParsesLegacyWaypointPlanAndLoadsFile) {
    const WaypointPlan plan = parseWaypointPlanJson(legacyPlanJson());
    EXPECT_EQ(plan.name, "东线双点");
    EXPECT_EQ(plan.team, "blue");
    EXPECT_EQ(plan.faultIndex, 2);
    EXPECT_DOUBLE_EQ(plan.gapS, 2.2);
    EXPECT_FALSE(plan.radarBoard);
    EXPECT_FALSE(plan.tmfSize.has_value());
    EXPECT_FALSE(plan.obstacle);
    ASSERT_EQ(plan.points.size(), 2u);
    EXPECT_DOUBLE_EQ(plan.points[0].xM, -1.4);
    EXPECT_DOUBLE_EQ(plan.points[0].yM, 4.0);
    EXPECT_DOUBLE_EQ(plan.points[0].heightM, 0.58);
    EXPECT_DOUBLE_EQ(plan.points[0].speedMps, 1.56);
    EXPECT_DOUBLE_EQ(plan.points[0].holdTimeS, 0.0);
    EXPECT_FALSE(plan.points[0].yawDeg.has_value());
    EXPECT_DOUBLE_EQ(plan.points[1].xM, 1.6);
    ASSERT_TRUE(plan.points[1].yawDeg.has_value());
    EXPECT_DOUBLE_EQ(*plan.points[1].yawDeg, -90.0);

    TempTextFile file("legacy_plan.json", legacyPlanJson());
    const WaypointPlan loaded = loadWaypointPlanFile(file.path());
    EXPECT_EQ(loaded.name, plan.name);
    ASSERT_EQ(loaded.points.size(), 2u);
    EXPECT_DOUBLE_EQ(loaded.points[1].yawDeg.value(), -90.0);

    const std::filesystem::path missing =
        std::filesystem::temp_directory_path() /
        ("bb_nav_traj_missing_" + std::to_string(gTempCounter.fetch_add(1)) + ".json");
    bool threw = false;
    std::string message;
    try {
        (void)loadWaypointPlanFile(missing);
    } catch (const RouteError& error) {
        threw = true;
        message = error.what();
    }
    EXPECT_TRUE(threw);
    EXPECT_NE(message.find(missing.string()), std::string::npos) << message;

    TempTextFile malformed("bad.json", "{\"name\":");
    bool malformedThrew = false;
    message.clear();
    try {
        (void)loadWaypointPlanFile(malformed.path());
    } catch (const RouteError& error) {
        malformedThrew = true;
        message = error.what();
    }
    EXPECT_TRUE(malformedThrew);
    EXPECT_NE(message.find(malformed.path().string()), std::string::npos) << message;
    EXPECT_NE(message.find("invalid JSON"), std::string::npos) << message;
}

TEST(NavTrajectoryTest, LegacyWaypointPlanRejectsInvalidFields) {
    const std::string base = legacyPlanJson();
    const auto mutate = [&base](const std::string& from, const std::string& to) {
        return replaceOnce(base, from, to);
    };
    expectPlanRejected(mutate("\"fault\": 2", "\"fault\": -1"), "fault", "fault -1");
    expectPlanRejected(mutate("\"fault\": 2", "\"fault\": 3"), "fault", "fault beyond last point");
    expectPlanRejected(mutate("\"fault\": 2", "\"fault\": 1.0"), "fault", "fault is not an integer literal");
    expectPlanRejected(mutate("\"fault\": 2", "\"fault\": true"), "fault", "fault boolean");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 0.2"), "gap", "gap too small");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 6.01"), "gap", "gap too large");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": \"2.2\""), "gap", "gap string");
    expectPlanRejected(mutate("\"x\": -1.4", "\"x\": -14.0"), "points[0].x", "x out of bounds");
    expectPlanRejected(mutate("\"x\": -1.4", "\"x\": false"), "points[0].x", "x boolean");
    expectPlanRejected(mutate("\"y\": 4.0", "\"y\": -7.41"), "points[0].y", "y out of bounds");
    expectPlanRejected(mutate("\"h\": 0.58", "\"h\": 0.199"), "points[0].h", "first height below AGL");
    expectPlanRejected(mutate("\"h\": 0.58", "\"h\": 0.851"), "points[0].h", "height above max");
    expectPlanRejected(mutate("\"speed\": 1.56", "\"speed\": 0.499"), "points[0].speed", "speed too small");
    expectPlanRejected(mutate("\"speed\": 1.56", "\"speed\": 3.376"), "points[0].speed", "speed too large");
    expectPlanRejected(mutate("\"hold\": 0.0", "\"hold\": -0.01"), "points[0].hold", "negative hold");
    expectPlanRejected(mutate("\"hold\": 0.0", "\"hold\": 5.01"), "points[0].hold", "hold too large");
    expectPlanRejected(mutate("\"yaw\": 270", "\"yaw\": 360.01"), "points[1].yaw", "yaw out of range");
    expectPlanRejected(mutate("\"yaw\": 270", "\"yaw\": true"), "points[1].yaw", "yaw boolean");
    expectPlanRejected(mutate("\"hold\": 0.0, \"yaw\": 270", "\"hold\": 0.0, \"yaw\": 270, \"extra\": 1"),
                       "points[1].extra", "unknown waypoint key");
    expectPlanRejected(mutate("\"x\": -1.4, ", ""), "points[0].x", "missing x");
    expectPlanRejected(mutate("{\"x\": -1.4, \"y\": 4.0, \"h\": 0.58, \"speed\": 1.56, \"hold\": 0.0}", "42"),
                       "points[0]", "point not an object");
    expectPlanRejected(mutate("\"name\": \"东线双点\"", "\"name\": \"\""), "name", "empty name");
    expectPlanRejected(mutate("\"name\": \"东线双点\"", "\"name\": \"a\\nb\""), "name", "control character in name");
    {
        std::string longName;
        for (int i = 0; i < 33; ++i) {
            longName.push_back('x');
        }
        expectPlanRejected(mutate("\"name\": \"东线双点\"", "\"name\": \"" + longName + "\""), "name", "name too long");
    }
    {
        std::string longUnicodeName;
        for (int i = 0; i < 32; ++i) {
            longUnicodeName += "边";
        }
        const std::string json = mutate("\"name\": \"东线双点\"", "\"name\": \"" + longUnicodeName + "\"");
        const WaypointPlan parsed = parseWaypointPlanJson(json);
        EXPECT_EQ(parsed.name, longUnicodeName);
        expectPlanRejected(mutate("\"name\": \"东线双点\"", "\"name\": \"" + longUnicodeName + "边\""),
                           "name", "33 Unicode code points");
    }
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 2.2, \"extra\": 1"), "extra", "unknown root key");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 2.2, \"moving\": 1"), "moving", "simulation-only moving");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 2.2, \"observe\": \"base\""), "observe", "observation plan");
    expectPlanRejected(mutate("\"gap\": 2.2", "\"gap\": 2.2, \"gap\": 2.2"), "duplicate", "duplicate key");
    expectPlanRejected(base + " trailing", "trailing", "trailing data");
    expectPlanRejected("{\"name\":", "invalid JSON", "malformed JSON");
    expectPlanRejected(replaceOnce(base, ",\n  \"gap\": 2.2", ""), "gap", "missing gap");
    expectPlanRejected(replaceOnce(base, ",\n  \"fault\": 2", ""), "fault", "missing fault");

    const auto twoPointPlan = [](const std::string& secondX, const std::string& secondSpeed) {
        return std::string(R"json({"name":"p","points":[{"x":0.0,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":)json") +
               secondX + R"json(,"y":0.0,"h":0.58,"speed":)json" + secondSpeed +
               R"json(,"hold":0.0}],"fault":2,"gap":2.2})json";
    };
    expectPlanRejected(twoPointPlan("2.4", "0.9"), "fault", "fault leg too short");
    expectPlanRejected(twoPointPlan("2.5", "0.84"), "fault", "fault leg too slow");
    const WaypointPlan validFault = parseWaypointPlanJson(twoPointPlan("2.5", "0.85"));
    EXPECT_EQ(validFault.faultIndex, 2);

    const std::string nearHome = R"json({"name":"p","points":[{"x":1.0,"y":1.0,"h":0.58,"speed":1.0,"hold":0.0}],"fault":0,"gap":2.2})json";
    expectPlanRejected(nearHome, "spacing", "first leg closer than 0.25 m");
    const std::string tooMany = R"json({"name":"p","points":[{"x":0.0,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":0.25,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":0.5,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":0.75,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":1.0,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":1.25,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":1.5,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":1.75,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":2.0,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":2.25,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":2.5,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":2.75,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0},{"x":3.0,"y":0.0,"h":0.58,"speed":1.0,"hold":0.0}],"fault":0,"gap":2.2})json";
    expectPlanRejected(tooMany, "1 to 12", "13 waypoints");
}

TEST(NavTrajectoryTest, ParsesRoutePackageGuidanceModesAndRejectsUnsupported) {
    const RouteTask task = parseRoutePackageJson(routePackageJson());
    EXPECT_EQ(task.terrain, "27uc");
    EXPECT_EQ(task.name, "uc");
    EXPECT_EQ(task.team, "red");
    EXPECT_EQ(task.tmfSize, 16);
    EXPECT_TRUE(task.radarBoard);
    EXPECT_EQ(task.guidance, RouteGuidanceMode::Waypoints);
    ASSERT_EQ(task.points.size(), 1u);
    EXPECT_DOUBLE_EQ(task.points[0].xM, 1.0);

    const std::string base = routePackageJson();
    const auto mutate = [&base](const std::string& from, const std::string& to) {
        return replaceOnce(base, from, to);
    };
    {
        const RouteTask moving = parseRoutePackageJson(mutate("\"guidance\": \"waypoints\"", "\"guidance\": \"moving\""));
        EXPECT_EQ(moving.guidance, RouteGuidanceMode::Moving);
        const RouteTask crossing = parseRoutePackageJson(mutate("\"guidance\": \"waypoints\"", "\"guidance\": \"crossing\""));
        EXPECT_EQ(crossing.guidance, RouteGuidanceMode::Crossing);
        const RouteTask manual = parseRoutePackageJson(mutate("\"guidance\": \"waypoints\"", "\"guidance\": \"manual\""));
        EXPECT_EQ(manual.guidance, RouteGuidanceMode::Manual);
        const RouteTask defaulted = parseRoutePackageJson(
            replaceOnce(base, ",\n  \"guidance\": \"waypoints\"", ""));
        EXPECT_EQ(defaulted.guidance, RouteGuidanceMode::Waypoints);
        const RouteTask withRequirements = parseRoutePackageJson(
            mutate("\"guidance\": \"waypoints\"", "\"requirements\": {\"frame\": 27}, \"guidance\": \"waypoints\""));
        EXPECT_EQ(withRequirements.guidance, RouteGuidanceMode::Waypoints);
        EXPECT_EQ(withRequirements.team, "red");
    }
    expectRouteRejected(mutate("boom-birds.route.v1", "boom-birds.route.v2"), "schema", "bad schema");
    expectRouteRejected(mutate("\"terrain\": \"27uc\"", "\"terrain\": \"flat\""), "flat", "flat terrain unmigrated");
    expectRouteRejected(mutate("\"terrain\": \"27uc\"", "\"terrain\": \"moon\""), "terrain", "unknown terrain");
    expectRouteRejected(replaceOnce(base, "  \"terrain\": \"27uc\",\n", ""), "terrain", "missing terrain");
    expectRouteRejected(mutate("\"guidance\": \"waypoints\"", "\"guidance\": \"glide\""), "guidance", "bad guidance");
    expectRouteRejected(mutate("\"guidance\": \"waypoints\"", "\"guidance\": \"waypoints\", \"extra\": 1"), "extra", "unknown root key");
    expectRouteRejected(mutate("\"name\": \"uc\",", "\"name\": \"uc\", \"extra\": 1,"), "mission.extra", "unknown mission key");
    expectRouteRejected(mutate("\"name\": \"uc\",", "\"name\": \"uc\", \"observe\": \"base\","), "observe", "observe route");
    expectRouteRejected(mutate("\"name\": \"uc\",", "\"name\": \"uc\", \"attack\": true,"), "attack", "attack route");
    expectRouteRejected(mutate("\"name\": \"uc\",", "\"name\": \"uc\", \"editable\": true,"), "editable", "editable route");
    expectRouteRejected(mutate("\"team\": \"red\",", "\"team\": \"green\","), "team", "bad team");
    expectRouteRejected(replaceOnce(base, "    \"team\": \"red\",\n", ""), "team", "missing team");
    expectRouteRejected(mutate("\"tmf_size\": 16", "\"tmf_size\": 8"), "tmf_size", "bad tmf size");
    expectRouteRejected(mutate("\"tmf_size\": 16", "\"tmf_size\": 16.0"), "tmf_size", "non-integer tmf size");
    expectRouteRejected(replaceOnce(base, "    \"tmf_size\": 16,\n", ""), "tmf_size", "missing tmf size");
    expectRouteRejected(mutate("\"radar_board\": true", "\"radar_board\": \"yes\""), "radar_board", "non-bool radar board");
    expectRouteRejected(mutate("\"name\": \"uc\"", "\"name\": \"\""), "name", "empty name");
    expectRouteRejected(mutate("\"x\": 1.0", "\"x\": -14.0"), "points[0].x", "point x out of bounds");
    expectRouteRejected(mutate("\"x\": 1.0, \"y\": 2.0", "\"x\": -0.8, \"y\": -1.0"), "spacing", "point too close to red home");
}

TEST(NavTrajectoryTest, RoutePlanConversionsAndReturnLegs) {
    const MissionDefinition hover = hoverDefinition();
    const RoutePlan hoverRoute = routePlanFromMissionDefinition(hover);
    EXPECT_EQ(hoverRoute.name, hover.name);
    EXPECT_DOUBLE_EQ(hoverRoute.homePositionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(hoverRoute.homeYawEnuRad, 0.25);
    EXPECT_NEAR(hoverRoute.takeoffSpeedMps, 0.31, 0.0);
    EXPECT_NEAR(hoverRoute.landingSpeedMps, 0.23, 0.0);
    EXPECT_NEAR(hoverRoute.returnSpeedMps, 0.42, 0.0);
    EXPECT_EQ(hoverRoute.returnMode, ReturnMode::DirectToHome);
    ASSERT_EQ(hoverRoute.waypoints.size(), 1u);
    EXPECT_NEAR(hoverRoute.waypoints[0].speedMps, 0.42, 0.0);
    ASSERT_TRUE(hoverRoute.waypoints[0].yawEnuRad.has_value());
    EXPECT_NEAR(*hoverRoute.waypoints[0].yawEnuRad, 0.5, 0.0);
    EXPECT_TRUE(buildReturnLegs(hoverRoute).empty());

    std::string reason;
    const auto roundTrip = toMissionDefinition(hoverRoute, reason);
    ASSERT_TRUE(roundTrip.has_value()) << reason;
    EXPECT_EQ(roundTrip->name, hover.name);
    EXPECT_DOUBLE_EQ(roundTrip->homeYawEnuRad, 0.25);
    EXPECT_NEAR(roundTrip->transitSpeedMps, 0.42, 0.0);
    ASSERT_EQ(roundTrip->waypoints.size(), 1u);
    EXPECT_NEAR(roundTrip->waypoints[0].yawEnuRad, 0.5, 0.0);
    EXPECT_DOUBLE_EQ(roundTrip->waypoints[0].holdTimeS, 1.0);

    MissionDefinition noLand = transitDefinition();
    noLand.landAtEnd = false;
    const RoutePlan noLandRoute = routePlanFromMissionDefinition(noLand);
    const auto noLandRoundTrip = toMissionDefinition(noLandRoute, reason);
    ASSERT_TRUE(noLandRoundTrip.has_value()) << reason;
    EXPECT_FALSE(noLandRoundTrip->landAtEnd);
    ASSERT_EQ(noLandRoundTrip->waypoints.size(), 2u);
    EXPECT_NEAR(noLandRoundTrip->waypoints[1].yawEnuRad, 0.6, 0.0);

    // 旧 waypoint plan -> 绝对 ENU 路线（home=蓝方 P01，homeYaw=135°），逆序返航 + 进近点。
    const WaypointPlan plan = parseWaypointPlanJson(legacyPlanJson());
    WaypointPlanRouteOptions options;
    options.homePositionEnuM = homeForTeam("blue");
    options.homeYawEnuRad = kHomeYaw135Rad;
    options.landingSpeedMps = 0.25;
    const RoutePlan legacyRoute = routePlanFromWaypointPlan(plan, options);
    const Vec3 home = homeForTeam("blue");
    EXPECT_NEAR(home.x(), kHomeEnuXM, 0.0);
    EXPECT_NEAR(home.y(), kHomeEnuYM, 0.0);
    EXPECT_NEAR(home.z(), kHomeEnuZM, 0.0);
    ASSERT_EQ(legacyRoute.waypoints.size(), 2u);
    EXPECT_NEAR(legacyRoute.waypoints[0].positionEnuM.x(), -1.4, 1.0e-12);
    EXPECT_NEAR(legacyRoute.waypoints[0].positionEnuM.y(), 4.0, 1.0e-12);
    EXPECT_NEAR(legacyRoute.waypoints[0].positionEnuM.z(), home.z() + 0.58, 1.0e-12);
    EXPECT_FALSE(legacyRoute.waypoints[0].yawEnuRad.has_value());
    ASSERT_TRUE(legacyRoute.waypoints[1].yawEnuRad.has_value());
    EXPECT_NEAR(*legacyRoute.waypoints[1].yawEnuRad, -kPi / 2.0, 1.0e-12);
    EXPECT_EQ(legacyRoute.returnMode, ReturnMode::ReverseWaypoints);
    EXPECT_NEAR(legacyRoute.takeoffSpeedMps, 1.56, 0.0);
    EXPECT_NEAR(legacyRoute.returnSpeedMps, 1.52, 0.0);
    const Vec2 approach{home.x() + 1.25 * std::cos(kHomeYaw135Rad),
                        home.y() + 1.25 * std::sin(kHomeYaw135Rad)};
    ASSERT_TRUE(legacyRoute.approachPointEnuM.has_value());
    EXPECT_NEAR(legacyRoute.approachPointEnuM->x(), approach.x(), 1.0e-12);
    EXPECT_NEAR(legacyRoute.approachPointEnuM->y(), approach.y(), 1.0e-12);

    const std::vector<ReturnLeg> returnLegs = buildReturnLegs(legacyRoute);
    ASSERT_EQ(returnLegs.size(), 2u);
    EXPECT_FALSE(returnLegs[0].approach);
    EXPECT_NEAR(returnLegs[0].targetPositionEnuM.x(), legacyRoute.waypoints[0].positionEnuM.x(), 1.0e-12);
    EXPECT_NEAR(returnLegs[0].targetPositionEnuM.y(), legacyRoute.waypoints[0].positionEnuM.y(), 1.0e-12);
    EXPECT_NEAR(returnLegs[0].speedMps, 1.52, 1.0e-12);
    EXPECT_TRUE(returnLegs[1].approach);
    EXPECT_NEAR(returnLegs[1].targetPositionEnuM.x(), approach.x(), 1.0e-12);
    EXPECT_NEAR(returnLegs[1].targetPositionEnuM.y(), approach.y(), 1.0e-12);
    EXPECT_NEAR(returnLegs[1].targetPositionEnuM.z(), legacyRoute.waypoints[0].positionEnuM.z(), 1.0e-12);
    EXPECT_NEAR(returnLegs[1].speedMps, 0.46, 1.0e-12);

    // 红方 P01 关于原点中心对称；单航点旧任务只有进近段。
    EXPECT_NEAR(homeForTeam("red").x(), -kHomeEnuXM, 0.0);
    EXPECT_NEAR(homeForTeam("red").y(), -kHomeEnuYM, 0.0);
    EXPECT_NEAR(homeForTeam("red").z(), kHomeEnuZM, 0.0);
    expectThrowRoute([] { (void)homeForTeam("green"); }, "invalid team home");
    WaypointPlan single;
    single.name = "single";
    single.points = {WaypointPlanPoint{1.0, 0.0, 0.58, 1.0, 0.0, std::nullopt}};
    single.faultIndex = 0;
    single.gapS = 1.0;
    single.team = "blue";
    const RoutePlan singleRoute = routePlanFromWaypointPlan(single, options);
    ASSERT_EQ(singleRoute.waypoints.size(), 1u);
    const std::vector<ReturnLeg> singleReturn = buildReturnLegs(singleRoute);
    ASSERT_EQ(singleReturn.size(), 1u);
    EXPECT_TRUE(singleReturn[0].approach);

    // 旧任务路线无法无损映射到 MissionDefinition：显式说明原因，不静默丢信息。
    const auto legacyToDefinition = toMissionDefinition(legacyRoute, reason);
    EXPECT_FALSE(legacyToDefinition.has_value());
    EXPECT_NE(reason.find("reverse-waypoint"), std::string::npos) << reason;
    RoutePlan custom = hoverRoute;
    custom.waypoints[0].yawEnuRad.reset();
    EXPECT_FALSE(toMissionDefinition(custom, reason).has_value());
    EXPECT_NE(reason.find("yaw"), std::string::npos) << reason;
    custom = hoverRoute;
    custom.waypoints.push_back(RouteWaypoint{Vec3{1, 0, 0.8}, 0.1, 0.5, 0.0});
    custom.waypoints[0].speedMps = 0.6;
    EXPECT_FALSE(toMissionDefinition(custom, reason).has_value());
    EXPECT_NE(reason.find("speeds"), std::string::npos) << reason;
    custom = hoverRoute;
    custom.approachPointEnuM = Vec2{0.0, 0.0};
    EXPECT_FALSE(toMissionDefinition(custom, reason).has_value());
    EXPECT_NE(reason.find("approach"), std::string::npos) << reason;
    custom = hoverRoute;
    custom.returnMode = ReturnMode::ReverseWaypoints;
    EXPECT_FALSE(toMissionDefinition(custom, reason).has_value());
    EXPECT_NE(reason.find("return"), std::string::npos) << reason;
}

TEST(NavTrajectoryTest, RoutePlanValidationRejectsInvalidValues) {
    const RoutePlan base = routePlanFromMissionDefinition(hoverDefinition());
    const auto expectInvalid = [&base](const RoutePlan& plan, const std::string& label) {
        expectThrowRoute([&] { validateRoutePlan(plan); }, label);
        expectThrowRoute([&] { (void)buildReturnLegs(plan); }, label + " buildReturnLegs");
    };
    {
        RoutePlan plan = base;
        plan.homePositionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
        expectInvalid(plan, "NaN home");
    }
    {
        RoutePlan plan = base;
        plan.homeYawEnuRad = std::numeric_limits<double>::infinity();
        expectInvalid(plan, "infinite home yaw");
    }
    {
        RoutePlan plan = base;
        plan.waypoints.clear();
        expectInvalid(plan, "empty waypoints");
    }
    {
        RoutePlan plan = base;
        for (int i = 0; i < 12; ++i) {
            plan.waypoints.push_back(plan.waypoints.front());
        }
        expectInvalid(plan, "too many waypoints");
    }
    {
        RoutePlan plan = base;
        plan.waypoints[0].positionEnuM.z() = std::numeric_limits<double>::quiet_NaN();
        expectInvalid(plan, "NaN waypoint position");
    }
    {
        RoutePlan plan = base;
        plan.waypoints[0].yawEnuRad = std::numeric_limits<double>::infinity();
        expectInvalid(plan, "infinite waypoint yaw");
    }
    {
        RoutePlan plan = base;
        plan.waypoints[0].speedMps = 0.0;
        expectInvalid(plan, "zero waypoint speed");
    }
    {
        RoutePlan plan = base;
        plan.waypoints[0].holdTimeS = -0.1;
        expectInvalid(plan, "negative hold");
    }
    {
        RoutePlan plan = base;
        plan.positionToleranceM = 0.0;
        expectInvalid(plan, "zero position tolerance");
    }
    {
        RoutePlan plan = base;
        plan.speedToleranceMps = -0.1;
        expectInvalid(plan, "negative speed tolerance");
    }
    {
        RoutePlan plan = base;
        plan.takeoffSpeedMps = 0.0;
        expectInvalid(plan, "zero takeoff speed");
    }
    {
        RoutePlan plan = base;
        plan.landingSpeedMps = -0.2;
        expectInvalid(plan, "negative landing speed");
    }
    {
        RoutePlan plan = base;
        plan.returnSpeedMps = 0.0;
        expectInvalid(plan, "zero return speed");
    }
    {
        RoutePlan plan = base;
        plan.yawToleranceRad = 0.0;
        expectInvalid(plan, "zero yaw tolerance");
    }
    {
        RoutePlan plan = base;
        plan.approachPointEnuM = Vec2{std::numeric_limits<double>::quiet_NaN(), 0.0};
        expectInvalid(plan, "NaN approach");
    }
    expectThrowRoute([&] { (void)TrajectoryReferencePlayer(RoutePlan{}); }, "player rejects empty route");
    MissionDefinition invalidDefinition = hoverDefinition();
    invalidDefinition.waypoints.clear();
    expectThrowRoute([&] { (void)routePlanFromMissionDefinition(invalidDefinition); }, "empty mission definition");
    invalidDefinition = hoverDefinition();
    invalidDefinition.homeYawEnuRad = std::numeric_limits<double>::quiet_NaN();
    expectThrowRoute([&] { (void)routePlanFromMissionDefinition(invalidDefinition); }, "NaN mission home yaw");
}

// ---------------------------------------------------------------------------
// Path reference generation and TrajectoryReferencePlayer.
// ---------------------------------------------------------------------------

TEST(NavTrajectoryTest, PathMissionReferenceSamplesPositionVelocityAccelerationAndYaw) {
    const PathSamples path = makePath(
        {0.0, 1.0, 2.0},
        {Vec3{0, 0, 1}, Vec3{1, 0, 2}, Vec3{1, 1, 3}},
        {Vec3{0, 0, 0}, Vec3{1, 0, 0.5}, Vec3{0, 1, -0.5}},
        {Vec3{0, 0, 0}, Vec3{0.5, 0, 0}, Vec3{0, 0.5, 0}});
    PathReferenceOptions options;
    options.maxCommandSpeedMps = 0.8;
    options.docking = true;
    const MissionReference reference = makePathMissionReference(path, 0.5, at(5.0), 7, options);
    EXPECT_TRUE(reference.header.valid);
    EXPECT_EQ(reference.header.sampleTime.nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(reference.header.receiveTime.nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(reference.header.publishTime.nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(reference.header.sequence, 7u);
    EXPECT_NEAR(reference.targetPositionEnuM.x(), 0.5, 1.0e-12);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), 0.0, 1.0e-12);
    EXPECT_NEAR(reference.targetPositionEnuM.z(), 1.5, 1.0e-12);
    EXPECT_NEAR(reference.targetVelocityEnuMps.x(), 0.5, 1.0e-12);
    EXPECT_NEAR(reference.targetVelocityEnuMps.y(), 0.0, 1.0e-12);
    EXPECT_NEAR(reference.targetVelocityEnuMps.z(), 0.25, 1.0e-12);
    EXPECT_NEAR(reference.targetAccelerationEnuMps2.x(), 0.25, 1.0e-12);
    EXPECT_NEAR(reference.targetAccelerationEnuMps2.y(), 0.0, 1.0e-12);
    EXPECT_TRUE(reference.yawRequired);
    EXPECT_NEAR(reference.yawEnuRad, 0.0, 1.0e-12);
    EXPECT_NEAR(reference.maxCommandSpeedMps, 0.8, 0.0);
    EXPECT_TRUE(reference.docking);

    // 显式航向：3π/2 归一化到 -π/2。
    options.yawEnuRad = 3.0 * kPi / 2.0;
    options.docking = false;
    const MissionReference yawed = makePathMissionReference(path, 0.5, at(5.0), 8, options);
    EXPECT_TRUE(yawed.yawRequired);
    EXPECT_NEAR(yawed.yawEnuRad, -kPi / 2.0, 1.0e-12);
    EXPECT_FALSE(yawed.docking);

    // 采样越界夹到端点；静止且无显式航向时 yawRequired=false，不伪造航向。
    const MissionReference atEnd = makePathMissionReference(path, 10.0, at(6.0), 9, PathReferenceOptions{0.0, false, std::nullopt});
    EXPECT_NEAR(atEnd.targetPositionEnuM.x(), 1.0, 1.0e-12);
    EXPECT_NEAR(atEnd.targetPositionEnuM.y(), 1.0, 1.0e-12);
    EXPECT_NEAR(atEnd.targetPositionEnuM.z(), 3.0, 1.0e-12);
    EXPECT_NEAR(atEnd.targetVelocityEnuMps.y(), 1.0, 1.0e-12);
    EXPECT_TRUE(atEnd.yawRequired);
    EXPECT_NEAR(atEnd.yawEnuRad, kPi / 2.0, 1.0e-12);

    const PathSamples stationary = makePath({0.0, 1.0}, {Vec3{1, 2, 3}, Vec3{1, 2, 3}},
                                            {Vec3::Zero(), Vec3::Zero()}, {Vec3::Zero(), Vec3::Zero()});
    const MissionReference still = makePathMissionReference(stationary, 0.5, at(1.0), 1, {});
    EXPECT_TRUE(still.header.valid);
    EXPECT_FALSE(still.yawRequired);
    EXPECT_TRUE(std::isfinite(still.yawEnuRad));
    EXPECT_TRUE(still.targetVelocityEnuMps.isZero(0.0));
    EXPECT_TRUE(still.targetAccelerationEnuMps2.isZero(0.0));
    EXPECT_DOUBLE_EQ(still.maxCommandSpeedMps, 0.0);
    EXPECT_FALSE(still.docking);
    const MissionReference beforeStart = makePathMissionReference(path, -5.0, at(0.0), 2, {});
    EXPECT_NEAR(beforeStart.targetPositionEnuM.z(), 1.0, 1.0e-12);
    EXPECT_FALSE(beforeStart.yawRequired);

    // maxCommandSpeedMps 作为任务级限速字段原样携带，不重采样路径速度/加速度。
    PathReferenceOptions slowLimit;
    slowLimit.maxCommandSpeedMps = 0.3;
    const MissionReference limited = makePathMissionReference(path, 0.5, at(5.0), 3, slowLimit);
    EXPECT_NEAR(limited.targetVelocityEnuMps.x(), 0.5, 1.0e-12);
    EXPECT_NEAR(limited.maxCommandSpeedMps, 0.3, 1.0e-12);

    expectThrowTrajectory([&] { (void)makePathMissionReference(path, std::numeric_limits<double>::quiet_NaN(), at(0.0), 1, {}); }, "NaN age");
    expectThrowTrajectory([&] { (void)makePathMissionReference(path, 0.5, at(0.0), 1, PathReferenceOptions{-1.0, false, std::nullopt}); }, "negative max speed");
    expectThrowTrajectory([&] { (void)makePathMissionReference(path, 0.5, at(0.0), 1, PathReferenceOptions{std::numeric_limits<double>::quiet_NaN(), false, std::nullopt}); }, "NaN max speed");
    expectThrowTrajectory([&] { (void)makePathMissionReference(path, 0.5, at(0.0), 1, PathReferenceOptions{0.0, false, std::numeric_limits<double>::quiet_NaN()}); }, "NaN explicit yaw");
    PathSamples bad = path;
    bad.t = {0.0, 2.0, 1.0};
    expectThrowTrajectory([&] { (void)makePathMissionReference(bad, 0.5, at(0.0), 1, {}); }, "non-monotonic path reference");
}

TEST(NavTrajectoryTest, PlayerHoverLifecycleProducesMissionReferences) {
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(hoverDefinition()));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};
    EXPECT_EQ(player.state(), TrajectoryState::Idle);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Idle);
    player.begin(at(0.0));
    EXPECT_EQ(player.state(), TrajectoryState::Active);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);

    auto reference = player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
    expectPlayerReference(reference, 0.0, 1, waypoint, 0.5, 0.31, false);

    // 位置到达但速度超容差：尚未到达。
    reference = player.update(at(0.5), navAt(waypoint, 0.5, Vec3{0.0, 0.0, 0.2}), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.5, 2, waypoint, 0.5, 0.31, false);

    reference = player.update(at(1.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 1.0, 3, waypoint, 0.5, 0.42, false);
    reference = player.update(at(1.5), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 1.5, 4, waypoint, 0.5, 0.42, false);

    reference = player.update(at(2.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    EXPECT_TRUE(player.docking());
    expectPlayerReference(reference, 2.0, 5, home, 0.25, 0.23, true);

    reference = player.update(at(2.5), navAt(home, 0.25), telemetry(true, true, false), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 2.5, 6, home, 0.25, 0.23, true);

    reference = player.update(at(3.0), navAt(home, 0.25), telemetry(true, true, true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 3.0, 7, home, 0.25, 0.23, true);

    reference = player.update(at(3.5), navAt(home, 0.25), telemetry(false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    EXPECT_EQ(player.state(), TrajectoryState::Completed);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Completed);
    EXPECT_EQ(player.reason(), "completed");
    EXPECT_FALSE(player.docking());
    EXPECT_EQ(player.referenceSequence(), 7u);
    expectInvalidPlayerReference(reference);

    reference = player.update(at(4.0), navAt(home, 0.25), telemetry(false, true, true), true, false);
    EXPECT_EQ(player.state(), TrajectoryState::Completed);
    expectInvalidPlayerReference(reference);
}

TEST(NavTrajectoryTest, PlayerRequiresYawAlignmentWhenWaypointYawIsDefined) {
    MissionDefinition quick = hoverDefinition();
    quick.waypoints[0].holdTimeS = 0.0;
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(quick));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};
    player.begin(at(0.0));
    (void)player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
    auto reference = player.update(at(1.0), navAt(waypoint, 0.0), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 1.0, 2, waypoint, 0.5, 0.31, false);
    reference = player.update(at(2.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 2.0, 3, home, 0.25, 0.23, true);

    // 旧 plan 的可选 yaw 为空：到达不检查航向，且航向参考跟随航迹方向。
    RoutePlan route;
    route.name = "optional_yaw";
    route.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    route.homeYawEnuRad = 0.0;
    route.waypoints = {RouteWaypoint{Vec3{0.0, 0.0, 1.0}, std::nullopt, 0.5, 0.0},
                       RouteWaypoint{Vec3{1.0, 0.0, 1.0}, std::nullopt, 0.5, 0.0}};
    route.takeoffSpeedMps = 0.5;
    route.landingSpeedMps = 0.2;
    route.returnSpeedMps = 0.5;
    TrajectoryReferencePlayer optional(route);
    optional.begin(at(0.0));
    (void)optional.update(at(0.0), navAt(home, 1.2), telemetry(true), true, false);
    auto optionalReference = optional.update(at(1.0), navAt(Vec3{0.0, 0.0, 1.0}, 1.2), telemetry(true), true, false);
    EXPECT_EQ(optional.phase(), TrajectoryPhase::Transit);
    expectPlayerReference(optionalReference, 1.0, 2, Vec3{1.0, 0.0, 1.0}, 0.0, 0.5, false);
    optionalReference = optional.update(at(2.0), navAt(Vec3{1.0, 0.0, 1.0}, 1.2), telemetry(true), true, false);
    EXPECT_EQ(optional.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(optionalReference, 2.0, 3, Vec3{0.0, 0.0, 0.0}, 0.0, 0.2, true);
}

TEST(NavTrajectoryTest, PlayerGuardBlockedFreezesProgressAndHoldsCurrentPosition) {
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(transitDefinition()));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 firstWaypoint{0.0, 0.0, 0.8};
    const Vec3 secondWaypoint{1.0, 0.0, 0.8};
    player.begin(at(0.0));
    auto reference = player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
    expectPlayerReference(reference, 0.0, 1, firstWaypoint, 0.1, 0.31, false);
    reference = player.update(at(1.0), navAt(firstWaypoint, 0.1), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Transit);
    expectPlayerReference(reference, 1.0, 2, secondWaypoint, 0.6, 0.42, false);

    const Vec3 guardPosition{0.4, 0.2, 0.8};
    reference = player.update(at(1.5), navAt(guardPosition, 0.6), telemetry(true), true, true);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Transit);
    expectPlayerReference(reference, 1.5, 3, guardPosition, 0.6, 0.42, false);
    reference = player.update(at(2.0), navAt(secondWaypoint, 0.6), telemetry(true), true, true);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Transit);
    expectPlayerReference(reference, 2.0, 4, secondWaypoint, 0.6, 0.42, false);
    reference = player.update(at(2.5), navAt(secondWaypoint, 0.6), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 2.5, 5, secondWaypoint, 0.6, 0.42, false);

    const Vec3 holdGuardPosition{0.8, 0.1, 0.8};
    reference = player.update(at(2.7), navAt(holdGuardPosition, 0.6), telemetry(true), true, true);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 2.7, 6, holdGuardPosition, 0.6, 0.42, false);
    reference = player.update(at(3.2), navAt(holdGuardPosition, 0.6), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 3.2, 7, secondWaypoint, 0.6, 0.42, false);
    reference = player.update(at(3.6), navAt(secondWaypoint, 0.6), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 3.6, 8, secondWaypoint, 0.6, 0.42, false);
    reference = player.update(at(3.8), navAt(secondWaypoint, 0.6), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 3.8, 9, home, 0.2, 0.23, true);

    // Landing/WaitDisarm 忽略 guardBlocked，目标始终为 home（不被当前 nav 位置覆盖）。
    reference = player.update(at(4.0), navAt(Vec3{9.0, 9.0, 9.0}, 0.0), telemetry(true), true, true);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 4.0, 10, home, 0.2, 0.23, true);
    reference = player.update(at(4.5), navAt(Vec3{9.0, 9.0, 9.0}, 0.0), telemetry(true, true, true), true, true);
    EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 4.5, 11, home, 0.2, 0.23, true);
    reference = player.update(at(5.0), navAt(Vec3{9.0, 9.0, 9.0}, 0.0), telemetry(false, true, true), true, true);
    EXPECT_TRUE(player.completed());
    expectInvalidPlayerReference(reference);
}

TEST(NavTrajectoryTest, PlayerSessionInactiveFreezesReferenceAndAllProgress) {
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(hoverDefinition()));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};
    player.begin(at(0.0));
    auto reference = player.update(at(0.0), navAt(home, 0.0), telemetry(true), false, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.0, 1, waypoint, 0.5, 0.31, false);
    reference = player.update(at(1.0), navAt(waypoint, 0.5), telemetry(true), false, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 1.0, 2, waypoint, 0.5, 0.31, false);
    reference = player.update(at(2.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 2.0, 3, waypoint, 0.5, 0.42, false);
    reference = player.update(at(2.5), navAt(waypoint, 0.5), telemetry(true), false, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 2.5, 4, waypoint, 0.5, 0.42, false);
    reference = player.update(at(3.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 3.0, 5, waypoint, 0.5, 0.42, false);
    reference = player.update(at(3.9), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 3.9, 6, waypoint, 0.5, 0.42, false);
    reference = player.update(at(4.0), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 4.0, 7, home, 0.25, 0.23, true);
    // Inactive during Landing: no transition and no unexpected_disarm failure.
    reference = player.update(at(4.5), navAt(home, 0.25), telemetry(false, false, false), false, false);
    EXPECT_EQ(player.state(), TrajectoryState::Active);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 4.5, 8, home, 0.25, 0.23, true);
    reference = player.update(at(5.0), navAt(home, 0.25), telemetry(true, true, true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 5.0, 9, home, 0.25, 0.23, true);
    reference = player.update(at(5.5), navAt(home, 0.25), telemetry(false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    expectInvalidPlayerReference(reference);
}

TEST(NavTrajectoryTest, PlayerLandAtEndFalseStaysActiveHoldAndRequestLandEntersLanding) {
    MissionDefinition definition = hoverDefinition();
    definition.waypoints[0].holdTimeS = 0.5;
    definition.landAtEnd = false;
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(definition));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};
    player.begin(at(0.0));
    (void)player.update(at(0.0), navAt(home, 0.0), telemetry(false), true, false);
    auto reference = player.update(at(1.0), navAt(waypoint, 0.5), telemetry(false), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    expectPlayerReference(reference, 1.0, 2, waypoint, 0.5, 0.42, false);
    reference = player.update(at(1.6), navAt(waypoint, 0.5), telemetry(false), true, false);
    EXPECT_EQ(player.state(), TrajectoryState::Active);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    EXPECT_EQ(player.reason(), "hold_at_end");
    expectPlayerReference(reference, 1.6, 3, waypoint, 0.5, 0.42, false);
    reference = player.update(at(5.0), navAt(waypoint, 0.5), telemetry(false), true, false);
    EXPECT_EQ(player.state(), TrajectoryState::Active);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Hold);
    EXPECT_FALSE(player.docking());
    expectPlayerReference(reference, 5.0, 4, waypoint, 0.5, 0.42, false);

    player.requestLand();
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    reference = player.update(at(5.1), navAt(waypoint, 0.5), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    expectPlayerReference(reference, 5.1, 5, home, 0.25, 0.23, true);
    reference = player.update(at(5.2), navAt(home, 0.25), telemetry(true, true, true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 5.2, 6, home, 0.25, 0.23, true);
    reference = player.update(at(5.3), navAt(home, 0.25), telemetry(false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    expectInvalidPlayerReference(reference);
    player.requestLand();
    EXPECT_EQ(player.phase(), TrajectoryPhase::Completed);
}

TEST(NavTrajectoryTest, PlayerUnexpectedDisarmAndLandingConfirmationOrdering) {
    MissionDefinition quick = hoverDefinition();
    quick.waypoints[0].holdTimeS = 0.0;
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};

    {
        TrajectoryReferencePlayer player(routePlanFromMissionDefinition(quick));
        player.begin(at(0.0));
        (void)player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
        auto reference = player.update(at(1.0), navAt(waypoint, 0.5), telemetry(true), true, false);
        EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
        expectPlayerReference(reference, 1.0, 2, home, 0.25, 0.23, true);
        reference = player.update(at(2.0), navAt(waypoint, 0.5), telemetry(false, true, false), true, false);
        EXPECT_TRUE(player.failed());
        EXPECT_EQ(player.state(), TrajectoryState::Failed);
        EXPECT_EQ(player.phase(), TrajectoryPhase::Failed);
        EXPECT_EQ(player.reason(), "unexpected_disarm");
        EXPECT_FALSE(player.docking());
        expectInvalidPlayerReference(reference);
        reference = player.update(at(3.0), navAt(home, 0.25), telemetry(false, true, true), true, false);
        EXPECT_EQ(player.state(), TrajectoryState::Failed);
        EXPECT_EQ(player.reason(), "unexpected_disarm");
        expectInvalidPlayerReference(reference);
    }
    {
        TrajectoryReferencePlayer player(routePlanFromMissionDefinition(quick));
        player.begin(at(0.0));
        (void)player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
        (void)player.update(at(1.0), navAt(waypoint, 0.5), telemetry(true), true, false);
        auto reference = player.update(at(2.0), navAt(home, 0.25), telemetry(true, true, true), true, false);
        ASSERT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
        expectPlayerReference(reference, 2.0, 3, home, 0.25, 0.23, true);
        reference = player.update(at(3.0), navAt(home, 0.25), telemetry(false, false, true), true, false);
        EXPECT_TRUE(player.failed());
        EXPECT_EQ(player.reason(), "unexpected_disarm");
        expectInvalidPlayerReference(reference);
    }
    {
        TrajectoryReferencePlayer player(routePlanFromMissionDefinition(quick));
        player.begin(at(0.0));
        (void)player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
        (void)player.update(at(1.0), navAt(waypoint, 0.5), telemetry(true), true, false);
        auto reference = player.update(at(2.0), navAt(home, 0.25), telemetry(false, true, true), true, false);
        EXPECT_EQ(player.state(), TrajectoryState::Active);
        EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
        EXPECT_TRUE(player.docking());
        expectPlayerReference(reference, 2.0, 3, home, 0.25, 0.23, true);
        reference = player.update(at(3.0), navAt(home, 0.25), telemetry(false, true, true), true, false);
        EXPECT_TRUE(player.completed());
        expectInvalidPlayerReference(reference);
    }
}

TEST(NavTrajectoryTest, PlayerReturnViaWaypointsUsesApproachAndDockingSemantics) {
    const WaypointPlan plan = parseWaypointPlanJson(legacyPlanJson());
    WaypointPlanRouteOptions options;
    options.homePositionEnuM = homeForTeam("blue");
    options.homeYawEnuRad = kHomeYaw135Rad;
    options.returnSpeedMps = 1.52;
    TrajectoryReferencePlayer player(routePlanFromWaypointPlan(plan, options));
    const Vec3 home = homeForTeam("blue");
    // 旧 plan 的 x/y 是场地绝对 ENU；h 相对 HOME[2]。
    const Vec3 firstWaypoint{-1.4, 4.0, home.z() + 0.58};
    const Vec3 secondWaypoint{1.6, 4.0, home.z() + 0.58};
    const Vec2 approach{home.x() + 1.25 * std::cos(kHomeYaw135Rad),
                        home.y() + 1.25 * std::sin(kHomeYaw135Rad)};
    const Vec3 approachPoint{approach.x(), approach.y(), firstWaypoint.z()};

    player.begin(at(0.0));
    auto reference = player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.0, 1, firstWaypoint,
                          std::atan2(firstWaypoint.y() - home.y(), firstWaypoint.x() - home.x()), 1.56, false);
    reference = player.update(at(1.0), navAt(firstWaypoint, 0.0), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Transit);
    EXPECT_FALSE(player.returning());
    expectPlayerReference(reference, 1.0, 2, secondWaypoint, -kPi / 2.0, 1.56, false);
    reference = player.update(at(2.0), navAt(secondWaypoint, -kPi / 2.0), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Return);
    EXPECT_TRUE(player.returning());
    expectPlayerReference(reference, 2.0, 3, firstWaypoint, kPi, 1.52, false);
    reference = player.update(at(3.0), navAt(firstWaypoint, 0.0), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Return);
    EXPECT_FALSE(player.docking());
    expectPlayerReference(reference, 3.0, 4, approachPoint, kHomeYaw135Rad, 0.46, false);
    reference = player.update(at(4.0), navAt(approachPoint, kHomeYaw135Rad), telemetry(true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Landing);
    EXPECT_TRUE(player.docking());
    expectPlayerReference(reference, 4.0, 5, home, kHomeYaw135Rad, 0.25, true);
    reference = player.update(at(4.5), navAt(home, kHomeYaw135Rad), telemetry(true, true, true), true, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 4.5, 6, home, kHomeYaw135Rad, 0.25, true);
    reference = player.update(at(5.0), navAt(home, kHomeYaw135Rad), telemetry(false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    expectInvalidPlayerReference(reference);
}

TEST(NavTrajectoryTest, PlayerClockLifecycleFailResetAndFiniteOutputs) {
    TrajectoryReferencePlayer player(routePlanFromMissionDefinition(hoverDefinition()));
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 waypoint{0.0, 0.0, 0.8};
    expectInvalidPlayerReference(player.update(at(0.0), navAt(home), telemetry(true), true, false));
    EXPECT_EQ(player.state(), TrajectoryState::Idle);

    player.begin(at(1.0));
    auto reference = player.update(at(0.9), navAt(home), telemetry(true), true, false);
    EXPECT_TRUE(player.failed());
    EXPECT_EQ(player.phase(), TrajectoryPhase::Failed);
    EXPECT_EQ(player.reason(), "clock_non_monotonic");
    expectInvalidPlayerReference(reference);
    player.fail("later_fault");
    EXPECT_EQ(player.reason(), "clock_non_monotonic");
    player.reset();
    EXPECT_EQ(player.state(), TrajectoryState::Idle);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Idle);
    EXPECT_EQ(player.referenceSequence(), 0u);
    EXPECT_TRUE(player.reason().empty());

    player.begin(at(0.0));
    reference = player.update(at(0.0), navAt(home, 0.0), telemetry(true), true, false);
    expectPlayerReference(reference, 0.0, 1, waypoint, 0.5, 0.31, false);
    player.fail("manual_fault");
    EXPECT_TRUE(player.failed());
    EXPECT_EQ(player.reason(), "manual_fault");
    EXPECT_EQ(player.phase(), TrajectoryPhase::Failed);
    expectInvalidPlayerReference(player.update(at(1.0), navAt(home, 0.0), telemetry(true), true, false));
    player.requestLand();
    EXPECT_EQ(player.phase(), TrajectoryPhase::Failed);
    player.reset();
    player.begin(at(0.2));
    reference = player.update(at(0.2), navAt(home, 0.0), telemetry(true), true, false);
    expectPlayerReference(reference, 0.2, 1, waypoint, 0.5, 0.31, false);
    EXPECT_EQ(player.phase(), TrajectoryPhase::Takeoff);

    // Guard + 非有限导航不得向参考传播 NaN；位置回退为有限阶段目标。
    TrajectoryReferencePlayer guarded(routePlanFromMissionDefinition(hoverDefinition()));
    guarded.begin(at(0.0));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    reference = guarded.update(at(0.0), navAt(home, 0.0), telemetry(true), true, true);
    expectPlayerReference(reference, 0.0, 1, home, 0.5, 0.31, false);
    reference = guarded.update(at(0.5), navAt(Vec3{nan, nan, nan}, nan), telemetry(true), true, true);
    EXPECT_EQ(guarded.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.5, 2, waypoint, 0.5, 0.31, false);
    reference = guarded.update(at(1.0), navAt(Vec3{nan, nan, nan}, nan), telemetry(true), true, false);
    EXPECT_EQ(guarded.phase(), TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 1.0, 3, waypoint, 0.5, 0.31, false);
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
    EXPECT_TRUE(std::isfinite(reference.maxCommandSpeedMps));
}

}  // namespace
}  // namespace boomBirds
