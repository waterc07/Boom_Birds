#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <unistd.h>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionManager.hpp"
#include "mission/MissionSources.hpp"
#include "navigation/trajectory/RoutePlan.hpp"

namespace {

namespace fs = std::filesystem;
using namespace boomBirds;

constexpr double kPi = 3.14159265358979323846;
constexpr double kHomeX = 0.898025661574556;
constexpr double kHomeY = 1.0253048821881345;
constexpr double kHomeZ = 1.8418814352245665;
constexpr double kHomeYaw = 135.0 * kPi / 180.0;

fs::path onboardRoot() { return BB_ONBOARD_SOURCE_DIR; }
fs::path fixturePath() { return onboardRoot() / "tests/fixtures/missions/legacy_route_hover.json"; }

class TempDir {
public:
    TempDir() {
        static int counter = 0;
        path_ = fs::temp_directory_path() /
                ("bb_route_mission_test_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(counter++));
        std::error_code error;
        fs::remove_all(path_, error);
        fs::create_directories(path_, error);
    }
    ~TempDir() {
        std::error_code error;
        fs::remove_all(path_, error);
    }
    const fs::path& path() const { return path_; }

private:
    fs::path path_;
};

void writeText(const fs::path& path, const std::string& text) {
    std::ofstream output(path, std::ios::binary);
    output << text;
}

RuntimeTime at(double seconds) { return RuntimeTime::fromSeconds(seconds); }

NavigationState navigationAt(const Vec3& position, double yaw, RuntimeTime now) {
    NavigationState navigation;
    navigation.header.epoch = 1;
    navigation.header.valid = true;
    navigation.header.sampleTime = now;
    navigation.positionEnuM = position;
    navigation.velocityEnuMps = Vec3::Zero();
    navigation.yawEnuRad = yaw;
    navigation.attitudeBodyFluToWorldEnu =
        Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    return navigation;
}

VehicleTelemetry telemetryAt(RuntimeTime now, bool armed, bool landedKnown, bool landed) {
    VehicleTelemetry telemetry;
    telemetry.header.epoch = 1;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = now;
    telemetry.armed = armed;
    telemetry.offboard = armed;
    telemetry.landedKnown = landedKnown;
    telemetry.landed = landed;
    telemetry.linkConnected = true;
    return telemetry;
}

const std::string kLegacyPlan = R"({
  "name": "tmp_route",
  "fault": 0,
  "gap": 2.2,
  "team": "blue",
  "tmf_size": 32,
  "points": [
    {"x": 1.198025661574556, "y": 1.0253048821881345, "h": 0.6, "speed": 0.5, "hold": 0.0, "yaw": 0.0},
    {"x": 1.198025661574556, "y": 1.3253048821881345, "h": 0.6, "speed": 0.5, "hold": 0.25, "yaw": 0.0}
  ]
})";

}  // namespace

TEST(RouteMissionDispatchTest, LoadsLegacyWaypointJsonAsAbsoluteRoutePlan) {
    ASSERT_TRUE(fs::exists(fixturePath()));
    const MissionDefinition definition = loadMissionDefinition(fixturePath());
    ASSERT_NE(definition.route, nullptr);
    EXPECT_EQ(definition.name, "legacy-route-hover");
    EXPECT_NEAR(definition.homePositionEnuM.x(), kHomeX, 1.0e-12);
    EXPECT_NEAR(definition.homePositionEnuM.y(), kHomeY, 1.0e-12);
    EXPECT_NEAR(definition.homePositionEnuM.z(), kHomeZ, 1.0e-12);
    EXPECT_NEAR(definition.homeYawEnuRad, kHomeYaw, 1.0e-12);
    ASSERT_EQ(definition.waypoints.size(), 2u);
    // 旧 plan 的 x/y 是场地绝对 ENU 水平坐标；h 相对 HOME[2]。
    EXPECT_NEAR(definition.waypoints[0].positionEnuM.x(), 1.198025661574556, 1.0e-12);
    EXPECT_NEAR(definition.waypoints[0].positionEnuM.y(), 1.0253048821881345, 1.0e-12);
    EXPECT_NEAR(definition.waypoints[0].positionEnuM.z(), kHomeZ + 0.6, 1.0e-12);
    EXPECT_NEAR(definition.waypoints[1].positionEnuM.y(), 1.3253048821881345, 1.0e-12);
    ASSERT_NE(definition.route, nullptr);
    EXPECT_NEAR(definition.route->takeoffSpeedMps, 0.5, 0.0);
    EXPECT_EQ(definition.route->returnMode, navigation::ReturnMode::ReverseWaypoints);
    ASSERT_TRUE(definition.route->approachPointEnuM.has_value());
    EXPECT_NEAR(definition.route->approachPointEnuM->x(), kHomeX + 1.25 * std::cos(kHomeYaw), 1.0e-12);
    EXPECT_NEAR(definition.route->approachPointEnuM->y(), kHomeY + 1.25 * std::sin(kHomeYaw), 1.0e-12);
    EXPECT_NEAR(definition.route->landingSpeedMps, 0.25, 0.0);
}

TEST(RouteMissionDispatchTest, LoadsRoutePackageJsonAndRejectsUnsupportedGuidance) {
    TempDir directory;
    const fs::path package = directory.path() / "route.json";
    writeText(package, R"({
  "schema": "boom-birds.route.v1",
  "terrain": "27uc",
  "guidance": "waypoints",
  "mission": {
    "name": "route_pkg",
    "team": "blue",
    "tmf_size": 32,
    "points": [
      {"x": 1.198025661574556, "y": 1.0253048821881345, "h": 0.6, "speed": 0.5, "hold": 0.0},
      {"x": 1.198025661574556, "y": 1.3253048821881345, "h": 0.6, "speed": 0.5, "hold": 0.0}
    ]
  }
})");
    const MissionDefinition definition = loadMissionDefinition(package);
    ASSERT_NE(definition.route, nullptr);
    EXPECT_EQ(definition.name, "route_pkg");
    EXPECT_EQ(definition.waypoints.size(), 2u);

    const fs::path moving = directory.path() / "moving.json";
    writeText(moving, R"({
  "schema": "boom-birds.route.v1",
  "terrain": "27uc",
  "guidance": "moving",
  "mission": {"name": "mv", "team": "blue", "tmf_size": 32, "points": [{"x": 1.2, "y": 1.0, "h": 0.6, "speed": 0.5, "hold": 0.0}, {"x": 1.2, "y": 1.4, "h": 0.6, "speed": 0.5, "hold": 0.0}]}
})");
    EXPECT_THROW(loadMissionDefinition(moving), MissionConfigError);
}

TEST(RouteMissionDispatchTest, RejectsSimulationOnlyAndInvalidRoutePlans) {
    TempDir directory;
    const fs::path fault = directory.path() / "fault.json";
    // 合法 fault=1 路段（≥2.5 m、≥0.85 m/s），但新路线执行器不迁故障注入：必须显式拒绝。
    writeText(fault, R"({
  "name": "fault_plan", "fault": 1, "gap": 2.2, "team": "blue",
  "points": [
    {"x": -1.4, "y": 4.0, "h": 0.58, "speed": 1.2, "hold": 0.0},
    {"x": 1.6, "y": 4.0, "h": 0.58, "speed": 1.2, "hold": 0.0}
  ]
})");
    try {
        (void)loadMissionDefinition(fault);
        FAIL() << "fault route must be rejected";
    } catch (const MissionConfigError& error) {
        EXPECT_NE(std::string(error.what()).find("simulation-only"), std::string::npos) << error.what();
    }

    const fs::path outOfBounds = directory.path() / "oob.json";
    writeText(outOfBounds, R"({"name": "oob", "fault": 0, "gap": 2.2, "points": [{"x": 20.0, "y": 0.0, "h": 0.6, "speed": 0.5, "hold": 0.0}]})");
    EXPECT_THROW(loadMissionDefinition(outOfBounds), MissionConfigError);

    const fs::path broken = directory.path() / "broken.json";
    writeText(broken, "{not json");
    EXPECT_THROW(loadMissionDefinition(broken), MissionConfigError);

    EXPECT_THROW(loadMissionDefinition(directory.path() / "missing.json"), MissionConfigError);

    // 迁移的旧任务 YAML 路径保持原样。
    const MissionDefinition yaml = loadMissionDefinition(onboardRoot() / "config/missions/hover.yaml");
    EXPECT_EQ(yaml.route, nullptr);
    EXPECT_EQ(yaml.waypoints.size(), 1u);
}

TEST(RouteMissionDispatchTest, MissionManagerDelegatesRouteLifecycleAndReturnLegs) {
    const MissionDefinition definition = loadMissionDefinition(fixturePath());
    ASSERT_NE(definition.route, nullptr);
    MissionManager manager(std::make_unique<ConfigMissionSource>(definition));
    const Vec3 home{kHomeX, kHomeY, kHomeZ};
    const Vec3 wp0{1.198025661574556, 1.0253048821881345, kHomeZ + 0.6};
    const Vec3 wp1{1.198025661574556, 1.3253048821881345, kHomeZ + 0.6};
    const Vec2 approach{kHomeX + 1.25 * std::cos(kHomeYaw), kHomeY + 1.25 * std::sin(kHomeYaw)};
    const Vec3 approachPoint{approach.x(), approach.y(), wp0.z()};

    // 0) Start（ConfigMissionSource 首次 poll）：Takeoff -> 第一个航点，速度上限=首点速度。
    MissionReference reference = manager.update(at(0.0), navigationAt(home, 0.0, at(0.0)),
                                               telemetryAt(at(0.0), true, false, false), true, false);
    EXPECT_EQ(manager.state(), MissionState::Active);
    EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
    EXPECT_TRUE(reference.header.valid);
    // 远目标（home->wp0 0.67 m）按 0.55 m lookahead 夹取，避免触发控制器 max_position_error_m 门限。
    {
        const Vec3 toWaypoint = wp0 - home;
        const Vec3 lookahead = home + toWaypoint * (0.55 / toWaypoint.norm());
        EXPECT_NEAR(reference.targetPositionEnuM.x(), lookahead.x(), 1.0e-12);
        EXPECT_NEAR(reference.targetPositionEnuM.z(), lookahead.z(), 1.0e-12);
        EXPECT_NEAR(reference.targetVelocityEnuMps.norm(), 0.0, 0.0);
        EXPECT_NEAR(reference.targetAccelerationEnuMps2.norm(), 0.0, 0.0);
    }
    EXPECT_NEAR(reference.maxCommandSpeedMps, 0.5, 0.0);
    EXPECT_FALSE(reference.docking);

    // 1) 到达首点（yaw 已定义=0，需航向对准）-> Transit 去第二点。
    reference = manager.update(at(0.1), navigationAt(wp0, kHomeYaw, at(0.1)),
                               telemetryAt(at(0.1), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Transit);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), wp1.y(), 1.0e-12);

    // 2) 到达第二点并 Hold 0.25 s。
    reference = manager.update(at(0.2), navigationAt(wp1, kHomeYaw, at(0.2)),
                               telemetryAt(at(0.2), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Hold);
    reference = manager.update(at(0.3), navigationAt(wp1, kHomeYaw, at(0.3)),
                               telemetryAt(at(0.3), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Hold);

    // 3) Hold 完成 -> 旧式逆序返航：先回 wp0，reason=return 映射到 Transit；不触发 docking。
    reference = manager.update(at(0.46), navigationAt(wp1, kHomeYaw, at(0.46)),
                               telemetryAt(at(0.46), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Transit);
    EXPECT_EQ(manager.reason(), "return");
    EXPECT_NEAR(reference.targetPositionEnuM.x(), wp0.x(), 1.0e-12);
    EXPECT_NEAR(reference.maxCommandSpeedMps, 0.5, 1.0e-12);
    EXPECT_FALSE(reference.docking);

    // 4) 到达 wp0 -> 进近点（高度=首点高度、限速 0.46、航向=homeYaw）。
    reference = manager.update(at(0.6), navigationAt(wp0, kHomeYaw, at(0.6)),
                               telemetryAt(at(0.6), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Transit);
    EXPECT_EQ(manager.reason(), "return");
    // 进近点距 wp0 约 1.48 m：控制器目标为沿视线的 0.55 m lookahead，但 yaw/限速仍为进近段语义。
    {
        const Vec3 toApproach = approachPoint - wp0;
        const Vec3 lookahead = wp0 + toApproach * (0.55 / toApproach.norm());
        EXPECT_NEAR(reference.targetPositionEnuM.x(), lookahead.x(), 1.0e-12);
        EXPECT_NEAR(reference.targetPositionEnuM.y(), lookahead.y(), 1.0e-12);
        EXPECT_NEAR(reference.targetPositionEnuM.z(), lookahead.z(), 1.0e-12);
    }
    EXPECT_NEAR(reference.maxCommandSpeedMps, 0.46, 1.0e-12);
    EXPECT_NEAR(reference.yawEnuRad, kHomeYaw, 1.0e-12);

    // 5) 到达进近点 -> Landing（目标 home，docking=true，限速=landingSpeed）。
    reference = manager.update(at(0.7), navigationAt(approachPoint, kHomeYaw, at(0.7)),
                               telemetryAt(at(0.7), true, false, false), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::Landing);
    EXPECT_TRUE(reference.docking);
    // 进近点距 home 1.25 m：目标同样夹到 0.55 m lookahead；docking/限速保持 landing 语义。
    {
        const Vec3 toHome = home - approachPoint;
        const Vec3 lookahead = approachPoint + toHome * (0.55 / toHome.norm());
        EXPECT_NEAR(reference.targetPositionEnuM.x(), lookahead.x(), 1.0e-12);
        EXPECT_NEAR(reference.targetPositionEnuM.y(), lookahead.y(), 1.0e-12);
        EXPECT_NEAR(reference.targetPositionEnuM.z(), lookahead.z(), 1.0e-12);
    }
    EXPECT_NEAR(reference.maxCommandSpeedMps, 0.25, 1.0e-12);

    // 6) 接地上锁 -> WaitDisarm；随后 disarm -> Completed，参考失效。
    reference = manager.update(at(0.8), navigationAt(home, kHomeYaw, at(0.8)),
                               telemetryAt(at(0.8), true, true, true), true, false);
    EXPECT_EQ(manager.phase(), MissionPhase::WaitDisarm);
    EXPECT_TRUE(reference.docking);
    reference = manager.update(at(0.9), navigationAt(home, kHomeYaw, at(0.9)),
                               telemetryAt(at(0.9), false, true, true), true, false);
    EXPECT_EQ(manager.state(), MissionState::Completed);
    EXPECT_EQ(manager.phase(), MissionPhase::Completed);
    EXPECT_FALSE(reference.header.valid);

    // 终态锁存：后续 update 不重写状态。
    reference = manager.update(at(1.0), navigationAt(wp1, 0.0, at(1.0)),
                               telemetryAt(at(1.0), true, false, false), true, false);
    EXPECT_EQ(manager.state(), MissionState::Completed);
    EXPECT_FALSE(reference.header.valid);
}

TEST(RouteMissionDispatchTest, MissionManagerRouteLandCancelAndGuardBlock) {
    const MissionDefinition definition = loadMissionDefinition(fixturePath());
    const Vec3 home{kHomeX, kHomeY, kHomeZ};

    // Land 命令：立即切 Landing，目标 home、docking=true；sessionActive=false 冻结转换。
    {
        MissionManager manager(std::make_unique<ConfigMissionSource>(definition));
        (void)manager.update(at(0.0), navigationAt(home, 0.0, at(0.0)),
                             telemetryAt(at(0.0), true, false, false), true, false);
        MissionCommand land;
        land.type = MissionCommand::Type::Land;
        land.reason = "test_land";
        manager.submit(land);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        const MissionReference reference =
            manager.update(at(0.1), navigationAt(home, kHomeYaw, at(0.1)),
                           telemetryAt(at(0.1), true, false, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        EXPECT_TRUE(reference.docking);
        EXPECT_NEAR(reference.targetPositionEnuM.x(), home.x(), 1.0e-12);
        // sessionActive=false 时即使已 landed 也不进入 WaitDisarm。
        const MissionReference frozen =
            manager.update(at(0.2), navigationAt(home, kHomeYaw, at(0.2)),
                           telemetryAt(at(0.2), true, true, true), false, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        EXPECT_TRUE(frozen.header.valid);
    }

    // Cancel：活动任务取消并锁存；无新参考。
    {
        MissionManager manager(std::make_unique<ConfigMissionSource>(definition));
        (void)manager.update(at(0.0), navigationAt(home, 0.0, at(0.0)),
                             telemetryAt(at(0.0), true, false, false), true, false);
        MissionCommand cancel;
        cancel.type = MissionCommand::Type::Cancel;
        cancel.reason = "operator_cancel";
        manager.submit(cancel);
        EXPECT_EQ(manager.state(), MissionState::Cancelled);
        const MissionReference reference =
            manager.update(at(0.1), navigationAt(home, 0.0, at(0.1)),
                           telemetryAt(at(0.1), true, false, false), true, false);
        EXPECT_EQ(manager.state(), MissionState::Cancelled);
        EXPECT_FALSE(reference.header.valid);
    }

    // guardBlocked：非降落阶段参考位置保持当前导航位置，目标不再前进；解除后恢复。
    {
        MissionManager manager(std::make_unique<ConfigMissionSource>(definition));
        const MissionReference blocked =
            manager.update(at(0.0), navigationAt(home, 0.0, at(0.0)),
                           telemetryAt(at(0.0), true, false, false), true, true);
        EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
        EXPECT_NEAR(blocked.targetPositionEnuM.x(), home.x(), 1.0e-12);
        EXPECT_NEAR(blocked.targetPositionEnuM.y(), home.y(), 1.0e-12);
        EXPECT_NEAR(blocked.targetPositionEnuM.z(), home.z(), 1.0e-12);
        const MissionReference resumed =
            manager.update(at(0.1), navigationAt(home, 0.0, at(0.1)),
                           telemetryAt(at(0.1), true, false, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
        EXPECT_GT(resumed.targetPositionEnuM.x(), home.x() + 0.2);
    }
}