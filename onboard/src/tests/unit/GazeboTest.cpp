#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "common/types/Geometry.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/gazebo/GazeboConfig.hpp"
#include "simulation/gazebo/GazeboEvaluation.hpp"
#include "simulation/gazebo/GazeboMatrix.hpp"
#include "simulation/gazebo/GazeboReachability.hpp"

namespace boomBirds::gazebo {
namespace {

namespace fs = std::filesystem;

constexpr double kBaselineM = 0.0676718;

class TempDir {
public:
    TempDir() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = fs::temp_directory_path() / ("bb_gazebo_test_" + std::to_string(static_cast<long long>(stamp)));
        fs::create_directories(path_);
    }
    ~TempDir() {
        std::error_code error;
        fs::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    [[nodiscard]] const fs::path& path() const { return path_; }

private:
    fs::path path_;
};

std::string readText(const fs::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        return {};
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

void writeText(const fs::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(output.is_open()) << path;
    output << content;
    output.flush();
    ASSERT_TRUE(output.good()) << path;
}

std::string replaceFirst(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position != std::string::npos) {
        text.replace(position, from.size(), to);
    }
    return text;
}

fs::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

fs::path scenarioPath(const std::string& name) { return onboardRoot() / "config" / "scenarios" / name; }

std::string stripCmakeComments(const std::string& text) {
    std::istringstream input(text);
    std::ostringstream output;
    std::string line;
    while (std::getline(input, line)) {
        const std::size_t comment = line.find('#');
        if (comment != std::string::npos) {
            line.erase(comment);
        }
        output << line << '\n';
    }
    return output.str();
}

template <typename Action>
void forArange(double start, double stop, double step, Action&& action) {
    for (int index = 0;; ++index) {
        const double value = start + static_cast<double>(index) * step;
        if (value >= stop) {
            break;
        }
        action(value);
    }
}

PoseSample makePose(double timeS, const Vec3& position, const Quaternion& orientation = Quaternion::Identity()) {
    return PoseSample{timeS, position, orientation};
}

std::string worldSdfText(double frontWallX, const MotionProfile& profile) {
    std::ostringstream text;
    text.precision(17);
    text << "<sdf><world><model name=\"front_wall\"><pose>" << frontWallX << " 0 0</pose></model>";
    text << "<model name=\"bb_rig\"><plugin name=\"boom_birds::SensorMotion\"><amplitudes>";
    for (std::size_t index = 0; index < 6; ++index) {
        if (index != 0) {
            text << ' ';
        }
        text << profile.amplitudes[index];
    }
    text << "</amplitudes><frequencies>";
    for (std::size_t index = 0; index < 6; ++index) {
        if (index != 0) {
            text << ' ';
        }
        text << profile.frequencies[index];
    }
    text << "</frequencies></plugin></model></world></sdf>";
    return text.str();
}

MatrixRunEvidence makeMatrixRun(const SensorRigConfig& rig, const std::string& scene, const std::string& motion,
                                const MotionProfile& profile) {
    MatrixRunEvidence run;
    run.manifestScene = scene;
    run.manifestMotionProfile = motion;
    run.worldSdfText = worldSdfText(scene == "range_3m" ? 3.2 : 5.0, profile);
    run.selectedInputTopics = {"/boom_birds/stereo/left_raw", "/boom_birds/imu"};
    run.processExits = {{"openvins", 0}, {"depth", 0}, {"playback", 0}};
    run.evaluationPass = true;
    run.visualUpdatesObserved = true;
    run.fingerprintMatches = true;
    run.calibrationMatches = true;
    run.geometry = makeMatrixGeometry(rig.rig, 0, "disabled baseline");
    run.estimatorProfileKey = "noiseless|low-parallax|budget|5";
    run.gatesFingerprint = "gates-v1";
    return run;
}

// ============================================================================
// 配置、几何与场景校验
// ============================================================================

TEST(GazeboConfigTest, LoadsLegacySensorRigContract) {
    const SensorRigConfig config = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    EXPECT_EQ(config.schemaVersion, 1);
    EXPECT_EQ(config.rig.camera.width, 640);
    EXPECT_EQ(config.rig.camera.height, 480);
    EXPECT_DOUBLE_EQ(config.rig.camera.fx, 420.0);
    EXPECT_DOUBLE_EQ(config.rig.camera.fy, 420.0);
    EXPECT_DOUBLE_EQ(config.rig.camera.cx, 319.5);
    EXPECT_DOUBLE_EQ(config.rig.camera.cy, 239.5);
    EXPECT_DOUBLE_EQ(config.rig.baselineM, 0.0676718);
    EXPECT_NEAR(config.rig.leftCameraPositionFluM.x(), 0.1, 1e-15);
    EXPECT_NEAR(config.rig.leftCameraPositionFluM.y(), kBaselineM / 2.0, 1e-15);
    EXPECT_DOUBLE_EQ(config.rig.leftCameraPositionFluM.z(), 0.0);
    EXPECT_TRUE(config.rig.cameraToImuRotation.isApprox(defaultCameraToImuRotation(), 1e-15));
    EXPECT_DOUBLE_EQ(config.rig.imageRateHz, 20.0);
    EXPECT_DOUBLE_EQ(config.rig.depthRateHz, 10.0);
    EXPECT_DOUBLE_EQ(config.rig.imuRateHz, 200.0);
    EXPECT_DOUBLE_EQ(config.rig.gravityMps2, 9.81);
    EXPECT_DOUBLE_EQ(config.rig.realTimeFactorTarget, 0.2);
    EXPECT_DOUBLE_EQ(config.rig.cameraClipNearM, 0.1);
    EXPECT_DOUBLE_EQ(config.rig.cameraClipFarM, 15.0);
    EXPECT_EQ(config.rig.groundTruthRole, "evaluation only");
    EXPECT_EQ(config.motion.startS, 5.0);
    EXPECT_EQ(config.motion.stopS, 40.0);
    EXPECT_EQ(config.motion.rampS, 2.0);
    const MotionProfile& nominal = findMotionProfile(config.motion, "nominal");
    EXPECT_EQ(nominal.amplitudes, (std::array<double, 6>{0.35, 0.28, 0.16, 0.04, 0.05, 0.10}));
    EXPECT_EQ(nominal.frequencies, (std::array<double, 6>{0.9, 0.8, 1.2, 0.7, 0.5, 0.4}));
    EXPECT_EQ(findMotionProfile(config.motion, "gentle").amplitudes[0], 0.18);
    EXPECT_EQ(findMotionProfile(config.motion, "static").amplitudes[2], 0.0);
    EXPECT_DOUBLE_EQ(config.gates.imageRateMinHz, 19.0);
    EXPECT_DOUBLE_EQ(config.gates.imuRateMinHz, 195.0);
    EXPECT_DOUBLE_EQ(config.gates.initMaxS, 15.0);
    EXPECT_EQ(config.gates.poseMinCount, 300U);
    EXPECT_DOUBLE_EQ(config.gates.poseCoverageMin, 0.90);
    EXPECT_DOUBLE_EQ(config.gates.positionRmseMaxM, 0.15);
    EXPECT_DOUBLE_EQ(config.gates.endpointErrorMaxM, 0.20);
    EXPECT_DOUBLE_EQ(config.gates.orientationP95MaxDeg, 5.0);
    EXPECT_EQ(config.gates.depthPairMinCount, 100U);
    EXPECT_DOUBLE_EQ(config.gates.depthMedianAbsMaxM, 0.10);
    EXPECT_DOUBLE_EQ(config.gates.depthP95AbsMaxM, 0.30);
    EXPECT_DOUBLE_EQ(config.gates.depthValidMinRatio, 0.40);
    EXPECT_TRUE(config.gates.requireVisualUpdates);
    EXPECT_NE(std::find(config.isolation.truthTopics.begin(), config.isolation.truthTopics.end(),
                        std::string(kTruthOdometryTopic)),
              config.isolation.truthTopics.end());
    EXPECT_NE(std::find(config.isolation.truthTopics.begin(), config.isolation.truthTopics.end(),
                        std::string(kTruthDepthTopic)),
              config.isolation.truthTopics.end());
    for (const std::string& input : config.isolation.playbackInputTopics) {
        EXPECT_EQ(std::find(config.isolation.truthTopics.begin(), config.isolation.truthTopics.end(), input),
                  config.isolation.truthTopics.end());
    }
}

TEST(GazeboConfigTest, RejectsInvalidRigConfigsWithKeyContext) {
    const std::string original = readText(scenarioPath("gazebo_sensor_rig.yaml"));
    ASSERT_FALSE(original.empty());
    TempDir temp;
    {
        const std::string bad = replaceFirst(original, "baseline_m: 0.0676718", "baseline_m: -0.1");
        const fs::path file = temp.path() / "bad_baseline.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadSensorRigConfig(file), GazeboConfigError);
        try {
            (void)loadSensorRigConfig(file);
        } catch (const GazeboConfigError& error) {
            EXPECT_NE(std::string(error.what()).find("stereo.baseline_m"), std::string::npos);
        }
    }
    {
        const std::string bad = original + "\nunexpected_top_level: 1\n";
        const fs::path file = temp.path() / "unknown.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadSensorRigConfig(file), GazeboConfigError);
    }
    {
        const std::string bad = std::string(original).replace(original.find("schema: 1"), 9, "schema: 2");
        const fs::path file = temp.path() / "schema.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadSensorRigConfig(file), GazeboConfigError);
    }
    {
        const std::string bad = original + "\n  - /gazebo/evaluation/odometry\n";
        const fs::path file = temp.path() / "badYaml.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadSensorRigConfig(file), GazeboConfigError);
    }
    SensorRig nonOrthonormal;
    nonOrthonormal.cameraToImuRotation = Matrix3::Identity() * 2.0;
    EXPECT_THROW(validateSensorRig(nonOrthonormal), std::invalid_argument);
    SensorRig badClip;
    badClip.cameraClipFarM = badClip.cameraClipNearM;
    EXPECT_THROW(validateSensorRig(badClip), std::invalid_argument);
}

TEST(GazeboGeometryTest, MatchesLegacyOpticalAxesBaselineAndPositiveDisparity) {
    const Matrix3 rotation = defaultCameraToImuRotation();
    EXPECT_TRUE((rotation.transpose() * rotation).isApprox(Matrix3::Identity(), 1e-15));
    EXPECT_NEAR(rotation.determinant(), 1.0, 1e-15);
    EXPECT_TRUE((rotation.transpose() * Vec3{1.0, 0.0, 0.0}).isApprox(Vec3{0.0, 0.0, 1.0}, 1e-15));
    EXPECT_TRUE((rotation.transpose() * Vec3{0.0, -1.0, 0.0}).isApprox(Vec3{1.0, 0.0, 0.0}, 1e-15));
    const Vec3 cameraSeparation = rotation.transpose() * Vec3{0.0, -kBaselineM, 0.0};
    EXPECT_TRUE(cameraSeparation.isApprox(Vec3{kBaselineM, 0.0, 0.0}, 1e-15));
    const Vec3 point{0.2, 0.1, 3.0};
    EXPECT_GT(420.0 * point.x() / point.z(), 420.0 * (point.x() - kBaselineM) / point.z());

    CameraIntrinsics camera;
    const StereoProjection projection = projectStereoPixel(camera, kBaselineM, point);
    EXPECT_NEAR(projection.leftU, camera.fx * point.x() / point.z() + camera.cx, 1e-12);
    EXPECT_NEAR(projection.rightU, camera.fx * (point.x() - kBaselineM) / point.z() + camera.cx, 1e-12);
    EXPECT_NEAR(projection.disparityPx, camera.fx * kBaselineM / point.z(), 1e-12);
    EXPECT_GT(projection.disparityPx, 0.0);
    const std::array<double, 9> k = cameraInfoK(camera);
    EXPECT_DOUBLE_EQ(k[0], 420.0);
    EXPECT_DOUBLE_EQ(k[2], 319.5);
    EXPECT_DOUBLE_EQ(k[4], 420.0);
    EXPECT_DOUBLE_EQ(k[5], 239.5);
    const std::array<double, 12> leftP = cameraInfoP(camera, kBaselineM, false);
    const std::array<double, 12> rightP = cameraInfoP(camera, kBaselineM, true);
    EXPECT_DOUBLE_EQ(leftP[3], 0.0);
    EXPECT_NEAR(rightP[3], -420.0 * kBaselineM, 1e-15);
    EXPECT_THROW((void)projectStereoPixel(camera, kBaselineM, Vec3{0.0, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW((void)cameraInfoP(camera, 0.0, false), std::invalid_argument);
}

TEST(GazeboGeometryTest, MotionProfileUsesLegacyRampAndWindowing) {
    const SensorRigConfig config = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    const MotionProfile& nominal = findMotionProfile(config.motion, "nominal");
    const auto at = [&](double timeS) { return rigMotionVelocity(timeS, nominal, config.motion); };
    for (double timeS : {0.0, 4.99, 5.0, 40.0, 45.0}) {
        const std::array<double, 6> velocity = at(timeS);
        for (double value : velocity) {
            EXPECT_DOUBLE_EQ(value, 0.0);
        }
    }
    const std::array<double, 6> atSeven = at(7.0);
    EXPECT_NEAR(atSeven[0], nominal.amplitudes[0] * std::sin(nominal.frequencies[0] * 2.0), 1e-15);
    EXPECT_NEAR(atSeven[3], nominal.amplitudes[3] * std::sin(nominal.frequencies[3] * 2.0), 1e-15);
    const std::array<double, 6> atRamp = at(5.5);
    EXPECT_NEAR(atRamp[0], 0.25 * nominal.amplitudes[0] * std::sin(nominal.frequencies[0] * 0.5), 1e-15);
    const std::array<double, 6> atTail = at(39.5);
    EXPECT_NEAR(atTail[2], 0.25 * nominal.amplitudes[2] * std::sin(nominal.frequencies[2] * 34.5), 1e-15);
    const MotionProfile& staticProfile = findMotionProfile(config.motion, "static");
    for (double value : rigMotionVelocity(20.0, staticProfile, config.motion)) {
        EXPECT_DOUBLE_EQ(value, 0.0);
    }
    EXPECT_THROW((void)rigMotionVelocity(std::numeric_limits<double>::quiet_NaN(), nominal, config.motion),
                 std::invalid_argument);
    EXPECT_THROW((void)findMotionProfile(config.motion, "missing"), std::invalid_argument);
}

TEST(GazeboConfigTest, LoadsLegacySyntheticScenesAndForestProfiles) {
    const SceneCatalog catalog = loadSceneCatalog(scenarioPath("gazebo_scenes.yaml"));
    ASSERT_EQ(catalog.scenes.size(), 2U);
    const auto findScene = [&catalog](const std::string& name) -> const SyntheticScene& {
        const auto found = std::find_if(catalog.scenes.begin(), catalog.scenes.end(),
                                        [&name](const SyntheticScene& scene) { return scene.name == name; });
        EXPECT_NE(found, catalog.scenes.end());
        return *found;
    };
    const SyntheticScene& nearScene = findScene("range_3m");
    EXPECT_DOUBLE_EQ(nearScene.frontWallPoseXM, 3.2);
    ASSERT_NE(nearScene.findBox("front_wall"), nullptr);
    EXPECT_DOUBLE_EQ(nearScene.findBox("front_wall")->centerWorldM.x(), 3.2);
    EXPECT_DOUBLE_EQ(nearScene.findBox("front_wall")->sizeM.z(), 5.0);
    ASSERT_NE(nearScene.findBox("floor"), nullptr);
    EXPECT_DOUBLE_EQ(nearScene.findBox("floor")->centerWorldM.z(), -0.05);
    ASSERT_NE(nearScene.findBox("obstacle_0"), nullptr);
    EXPECT_DOUBLE_EQ(nearScene.findBox("obstacle_0")->centerWorldM.x(), 2.2);
    EXPECT_EQ(nearScene.rigPoseWorldXyzRpy, (std::array<double, 6>{0.0, 0.0, 1.5, 0.0, 0.0, 0.0}));
    const SyntheticScene& farScene = findScene("range_5m");
    EXPECT_DOUBLE_EQ(farScene.frontWallPoseXM, 5.0);
    ASSERT_NE(farScene.findBox("obstacle_1"), nullptr);
    EXPECT_DOUBLE_EQ(farScene.findBox("obstacle_1")->centerWorldM.y(), -1.5);

    ASSERT_EQ(catalog.forestProfiles.size(), 2U);
    const auto reference = std::find_if(catalog.forestProfiles.begin(), catalog.forestProfiles.end(),
                                        [](const ForestProfile& profile) { return profile.name == "reference_30m"; });
    ASSERT_NE(reference, catalog.forestProfiles.end());
    EXPECT_EQ(reference->forestObsNum, 20);
    EXPECT_EQ(reference->forestCircleNum, 20);
    EXPECT_DOUBLE_EQ(reference->forestXSize, 40.0);
    EXPECT_DOUBLE_EQ(reference->forestCenterX, 0.0);
    const auto dense = std::find_if(catalog.forestProfiles.begin(), catalog.forestProfiles.end(),
                                    [](const ForestProfile& profile) { return profile.name == "dense"; });
    ASSERT_NE(dense, catalog.forestProfiles.end());
    EXPECT_EQ(dense->forestObsNum, 250);
    EXPECT_EQ(dense->forestCircleNum, 250);
    EXPECT_DOUBLE_EQ(dense->forestXSize, 26.0);
    EXPECT_DOUBLE_EQ(dense->forestCenterX, 15.0);

    const std::string original = readText(scenarioPath("gazebo_scenes.yaml"));
    ASSERT_FALSE(original.empty());
    TempDir temp;
    {
        const std::string bad = replaceFirst(original, "front_wall_pose_x_m: 3.2", "front_wall_pose_x_m: 3.3");
        ASSERT_NE(bad, original);
        const fs::path file = temp.path() / "mismatch.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadSceneCatalog(file), GazeboConfigError);
    }
}

TEST(GazeboConfigTest, ValidatesArenaScenariosGoalsAndFaultCases) {
    const ArenaConfig arena = loadArenaConfig(scenarioPath("gazebo_arena.yaml"));
    EXPECT_EQ(arena.schemaVersion, 1);
    EXPECT_EQ(arena.status, "planning_only");
    EXPECT_FALSE(arena.executionEnabled);
    EXPECT_EQ(arena.worldName, "rmuc2027_arena");
    EXPECT_EQ(arena.worldFrame, "arena_world");
    EXPECT_EQ(arena.units, "m");
    EXPECT_EQ(arena.modelUri, "model://rmuc2027_terrain");
    EXPECT_TRUE(fs::exists(arena.worldFile));
    EXPECT_TRUE(fs::exists(arena.assetSource));
    EXPECT_DOUBLE_EQ(arena.boundsMinM.x(), -14.00249672);
    EXPECT_DOUBLE_EQ(arena.boundsMaxM.x(), 14.00249672);
    EXPECT_EQ(arena.modelFiles, 82);
    EXPECT_EQ(arena.visualTriangles, 3494668);
    EXPECT_EQ(arena.collisionTriangles, 803446);

    const ArenaScenarioCatalog scenarios = loadArenaScenarios(scenarioPath("gazebo_arena_scenarios.yaml"));
    EXPECT_EQ(scenarios.status, "planning_only");
    EXPECT_FALSE(scenarios.executionEnabled);
    ASSERT_EQ(scenarios.cases.size(), 10U);
    std::set<std::string> ids;
    for (const ArenaScenario& scenario : scenarios.cases) {
        EXPECT_TRUE(ids.insert(scenario.id).second);
        EXPECT_FALSE(scenario.executionEnabled);
    }
    const auto byId = [&scenarios](const std::string& id) -> const ArenaScenario& {
        const auto found = std::find_if(scenarios.cases.begin(), scenarios.cases.end(),
                                        [&id](const ArenaScenario& scenario) { return scenario.id == id; });
        EXPECT_NE(found, scenarios.cases.end());
        return *found;
    };
    const ArenaScenario& yaw90 = byId("S03_yaw90");
    ASSERT_EQ(yaw90.candidateGoalsArenaXyzM.size(), 1U);
    EXPECT_NEAR(yaw90.candidateGoalsArenaXyzM[0].x(), -11.0, 1e-12);
    EXPECT_NEAR(yaw90.candidateGoalsArenaXyzM[0].y(), -2.5, 1e-12);
    const ArenaScenario& returnCase = byId("S05_return");
    EXPECT_EQ(returnCase.candidateGoalsArenaXyzM.size(), 3U);
    EXPECT_EQ(returnCase.goalOffsetsStartFluM.size(), 3U);
    const ArenaScenario& obstacle = byId("S04_obstacle");
    EXPECT_EQ(obstacle.expectedDirectSegment, "intersects_collision_surface");
    EXPECT_TRUE(obstacle.referenceBypassEvidence.find("S04_reference_bypass") != std::string::npos);
    const ArenaScenario& depthLoss = byId("S06_depth_loss");
    ASSERT_TRUE(depthLoss.fault.has_value());
    EXPECT_EQ(depthLoss.fault->type, "depth_stop");
    EXPECT_EQ(depthLoss.baseCase, "S01_forward");
    EXPECT_TRUE(byId("S00_static").candidateGoalsArenaXyzM.empty());

    const std::vector<Vec3> goals =
        bindLocalGoals(Vec3{10.0, 20.0, 3.0}, kPi / 2.0, {Vec3{2.0, 0.0, 0.0}, Vec3{0.0, 0.0, 0.0}});
    ASSERT_EQ(goals.size(), 2U);
    EXPECT_NEAR(goals[0].x(), 10.0, 1e-12);
    EXPECT_NEAR(goals[0].y(), 22.0, 1e-12);
    EXPECT_NEAR(goals[0].z(), 3.0, 1e-12);
    EXPECT_NEAR(goals[1].x(), 10.0, 1e-12);
    EXPECT_NEAR(goals[1].y(), 20.0, 1e-12);
    EXPECT_THROW(bindLocalGoals(Vec3::Zero(), 0.0, {Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}}),
                 std::invalid_argument);

    const std::string original = readText(scenarioPath("gazebo_arena_scenarios.yaml"));
    ASSERT_FALSE(original.empty());
    TempDir temp;
    {
        const std::string bad = replaceFirst(original,
            "reference_hold_pose_arena_xyz_yaw: [-11.0, -4.5, 1.5, 1.5707963267948966]",
            "reference_hold_pose_arena_xyz_yaw: [-11.0, -4.5, 1.5, 0.0]");
        ASSERT_NE(bad, original);
        const fs::path file = temp.path() / "goal_mismatch.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadArenaScenarios(file), GazeboConfigError);
    }
    {
        const std::string bad = replaceFirst(original, "execution_enabled: false", "execution_enabled: true");
        ASSERT_NE(bad, original);
        const fs::path file = temp.path() / "execution.yaml";
        writeText(file, bad);
        EXPECT_THROW(loadArenaScenarios(file), GazeboConfigError);
    }
}

TEST(GazeboConfigTest, LoadsAirframeCatalogWithLegacyMassesAndAssets) {
    const AirframeCatalog catalog = loadAirframeCatalog(scenarioPath("gazebo_airframes.yaml"));
    ASSERT_EQ(catalog.airframes.size(), 2U);
    const auto findAirframe = [&catalog](const std::string& id) -> const AirframeSpec& {
        const auto found = std::find_if(catalog.airframes.begin(), catalog.airframes.end(),
                                        [&id](const AirframeSpec& airframe) { return airframe.id == id; });
        EXPECT_NE(found, catalog.airframes.end());
        return *found;
    };
    const AirframeSpec& light = findAirframe("175g");
    EXPECT_EQ(light.modelName, "aircraft_175g");
    EXPECT_EQ(light.assetsEnv, "BB_GAZEBO_175G_ASSETS");
    EXPECT_DOUBLE_EQ(light.massKg, 0.175);
    ASSERT_TRUE(light.sihClearanceM.has_value());
    EXPECT_DOUBLE_EQ(*light.sihClearanceM, 0.002);
    EXPECT_FALSE(light.thrustN.has_value());
    const AirframeSpec& heavy = findAirframe("340g");
    EXPECT_EQ(heavy.modelName, "aircraft_340g");
    EXPECT_DOUBLE_EQ(heavy.massKg, 0.34);
    ASSERT_TRUE(heavy.thrustN.has_value());
    EXPECT_DOUBLE_EQ(*heavy.thrustN, 1.495514125);
    ASSERT_TRUE(heavy.torqueRatio.has_value());
    EXPECT_DOUBLE_EQ(*heavy.torqueRatio, 0.016);
}

// ============================================================================
// 场景点云可达性（旧 test_scene_reachability.py 数值向量）
// ============================================================================

GridSpec defaultGrid() { return GridSpec{0.1, Vec3{2.0, 2.0, 2.0}, 0.0, 0.1, 1.9}; }

TEST(GazeboReachabilityTest, OpenSceneConnectsExactGoal) {
    const ReachabilityResult result =
        checkReachability({Vec3{0.0, 0.8, 0.8}}, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3);
    EXPECT_EQ(result.verdict, ReachabilityVerdict::Reachable);
    EXPECT_EQ(toString(result.verdict), "REACHABLE");
    ASSERT_TRUE(result.reachable6.has_value());
    ASSERT_TRUE(result.reachable26.has_value());
    EXPECT_TRUE(*result.reachable6);
    EXPECT_TRUE(*result.reachable26);
    EXPECT_TRUE(*result.toleranceReachable6);
    EXPECT_TRUE(*result.toleranceReachable26);
    EXPECT_EQ(result.pointCount, 1U);
    EXPECT_EQ(result.pointsInsideMap, 1U);
    EXPECT_TRUE(result.startFree);
    EXPECT_TRUE(result.goalFree);
}

TEST(GazeboReachabilityTest, SolidWallDisconnectsFreeEndpoints) {
    std::vector<Vec3> wall;
    forArange(-1.0, 1.0, 0.1, [&](double y) {
        forArange(0.0, 2.0, 0.1, [&](double z) { wall.emplace_back(0.0, y, z); });
    });
    const ReachabilityResult result =
        checkReachability(wall, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3);
    EXPECT_TRUE(result.startFree);
    EXPECT_TRUE(result.goalFree);
    EXPECT_EQ(result.verdict, ReachabilityVerdict::Disconnected);
    EXPECT_FALSE(*result.toleranceReachable26);
}

TEST(GazeboReachabilityTest, OccupiedGoalIsNotRelocatedToToleranceBall) {
    const ReachabilityResult result =
        checkReachability({Vec3{0.7, 0.0, 0.8}}, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3);
    EXPECT_EQ(result.verdict, ReachabilityVerdict::GoalOccupied);
    EXPECT_FALSE(result.reachable6.has_value());
    EXPECT_FALSE(result.toleranceReachable6.has_value());
    // 占用起点同样直接返回 START_OCCUPIED。
    const ReachabilityResult startOccupied =
        checkReachability({Vec3{-0.7, 0.0, 0.8}}, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3);
    EXPECT_EQ(startOccupied.verdict, ReachabilityVerdict::StartOccupied);
}

TEST(GazeboReachabilityTest, InflationClosesAGap) {
    std::vector<Vec3> wall;
    forArange(-1.0, 1.0, 0.1, [&](double y) {
        if (std::abs(y) > 0.12) {
            forArange(0.0, 2.0, 0.1, [&](double z) { wall.emplace_back(0.0, y, z); });
        }
    });
    const GridSpec clear{0.1, Vec3{2.0, 2.0, 2.0}, 0.0, 0.0, 1.9};
    EXPECT_EQ(checkReachability(wall, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, clear, 0.3).verdict,
              ReachabilityVerdict::Reachable);
    const GridSpec blocked{0.1, Vec3{2.0, 2.0, 2.0}, 0.0, 0.3, 1.9};
    EXPECT_EQ(checkReachability(wall, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, blocked, 0.3).verdict,
              ReachabilityVerdict::Disconnected);
}

TEST(GazeboReachabilityTest, CeilingPreventsFlyingOverWall) {
    std::vector<Vec3> wall;
    forArange(-1.0, 1.0, 0.1, [&](double y) {
        forArange(0.0, 1.3, 0.1, [&](double z) { wall.emplace_back(0.0, y, z); });
    });
    EXPECT_EQ(checkReachability(wall, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3).verdict,
              ReachabilityVerdict::Reachable);
    const GridSpec low{0.1, Vec3{2.0, 2.0, 2.0}, 0.0, 0.1, 1.4};
    EXPECT_EQ(checkReachability(wall, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, low, 0.3).verdict,
              ReachabilityVerdict::Disconnected);
}

TEST(GazeboReachabilityTest, DiagonalContactIsNotAdmittedAsCorridor) {
    const GridSpec spec{1.0, Vec3{2.0, 2.0, 1.0}, 0.0, 0.0, -1.0};
    const ReachabilityResult result = checkReachability({Vec3{-0.5, 0.5, 0.5}, Vec3{0.5, -0.5, 0.5}},
                                                        Vec3{-0.5, -0.5, 0.5}, Vec3{0.5, 0.5, 0.5}, spec, 0.0);
    EXPECT_EQ(result.verdict, ReachabilityVerdict::CornerOnly);
    EXPECT_TRUE(*result.reachable26);
    EXPECT_FALSE(*result.reachable6);
    // 容差 0 时目标体素中心到目标点盒距离为 0，仍在容差球内；6 邻域不可达、26 邻域可达。
    EXPECT_FALSE(*result.toleranceReachable6);
    EXPECT_TRUE(*result.toleranceReachable26);
}

TEST(GazeboReachabilityTest, RejectsInvalidCloudAndOutsideStart) {
    EXPECT_THROW(checkReachability({}, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3),
                 std::invalid_argument);
    EXPECT_THROW(checkReachability({Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}},
                                   Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8}, defaultGrid(), 0.3),
                 std::invalid_argument);
    EXPECT_THROW(checkReachability({Vec3{0.0, 0.0, 0.0}}, Vec3{-2.0, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8},
                                   defaultGrid(), 0.3),
                 std::invalid_argument);
    EXPECT_THROW(checkReachability({Vec3{0.0, 0.0, 0.0}}, Vec3{-0.7, 0.0, 0.8}, Vec3{0.7, 0.0, 0.8},
                                   defaultGrid(), -0.1),
                 std::invalid_argument);
    const GridSpec huge{0.01, Vec3{100.0, 100.0, 100.0}, 0.0, 0.0, -1.0};
    EXPECT_THROW((void)huge.shape(), std::invalid_argument);
}

// ============================================================================
// 位姿/IMU/深度/任务评价
// ============================================================================

TEST(GazeboEvaluationTest, FirstPoseAlignmentDoesNotFitScale) {
    std::vector<PoseSample> truth;
    std::vector<PoseSample> estimate;
    const double rotationAngle = 0.4;
    const Quaternion inverseRotation = rotationFromYaw(-rotationAngle);
    const Vec3 offset{3.0, 2.0, 1.0};
    for (int index = 0; index <= 100; ++index) {
        const double timeS = static_cast<double>(index) * 0.1;
        const Vec3 position{0.1 * timeS, 0.1 * std::sin(timeS), 0.0};
        truth.push_back(makePose(timeS, position));
        estimate.push_back(makePose(timeS, inverseRotation * (position - offset), inverseRotation));
    }
    PoseErrors result = evaluatePoseErrors(truth, estimate);
    EXPECT_EQ(result.samples, 101U);
    EXPECT_LT(result.positionRmseM, 1e-12);
    EXPECT_LT(result.orientationP95Deg, 1e-10);
    EXPECT_NEAR(result.yawAlignmentRad, rotationAngle, 1e-12);
    EXPECT_FALSE(result.scaleFitted);
    EXPECT_NEAR(result.firstOutputSimS, 0.0, 1e-15);
    EXPECT_GT(result.referenceTravelM, 0.9);
    EXPECT_NEAR(result.maxPoseGapSimS, 0.1, 1e-12);
    EXPECT_EQ(result.errorByTimeWindow.size(), 3U);
    ASSERT_FALSE(result.trajectory.empty());
    EXPECT_NEAR(result.trajectory.front().positionErrorM, 0.0, 1e-12);
    std::vector<PoseSample> scaled = estimate;
    for (PoseSample& sample : scaled) {
        sample.positionEnuM *= 2.0;
    }
    result = evaluatePoseErrors(truth, scaled);
    EXPECT_GT(result.positionRmseM, 0.5);
    EXPECT_FALSE(result.scaleFitted);
}

TEST(GazeboEvaluationTest, PoseGatesApplyLegacyThresholdsAndCoverage) {
    std::vector<PoseSample> truth;
    std::vector<PoseSample> estimate;
    std::vector<double> imageStamps;
    for (int index = 0; index < 301; ++index) {
        const double timeS = static_cast<double>(index) * 0.1;
        const Vec3 position{timeS, 0.0, 1.0};
        truth.push_back(makePose(timeS, position));
        estimate.push_back(makePose(timeS, position));
        imageStamps.push_back(timeS);
    }
    const PoseErrors errors = evaluatePoseErrors(truth, estimate);
    SensorGates gates = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml")).gates;
    PoseGateContext context;
    context.initialSimS = 0.0;
    context.imageStampsS = imageStamps;
    PoseGateResult gate = evaluatePoseGates(errors, gates, context, true);
    EXPECT_TRUE(gate.pass) << (gate.failures.empty() ? "" : gate.failures.front());
    EXPECT_DOUBLE_EQ(gate.firstPoseElapsedSimS, 0.0);
    EXPECT_DOUBLE_EQ(gate.poseCoverage, 1.0);
    EXPECT_TRUE(gate.visualUpdatesObserved);
    gate = evaluatePoseGates(errors, gates, context, false);
    EXPECT_FALSE(gate.pass);
    EXPECT_NE(std::find(gate.failures.begin(), gate.failures.end(), "visual updates not observed"),
              gate.failures.end());
    context.initialSimS = -20.0;
    gate = evaluatePoseGates(errors, gates, context, true);
    EXPECT_FALSE(gate.pass);
    EXPECT_GT(gate.firstPoseElapsedSimS, gates.initMaxS);
}

TEST(GazeboEvaluationTest, ImuConsistencyRejectsVelocityOnlyMotion) {
    std::vector<PoseSample> truth;
    std::vector<ImuSample> imu;
    for (int index = 0; index <= 2000; ++index) {
        const double t = static_cast<double>(index) * 0.01;
        const Vec3 position{0.2 * std::sin(t), 0.3 * std::cos(t), 1.5 + 0.1 * std::sin(2.0 * t)};
        truth.push_back(makePose(t, position));
    }
    for (int index = 0; index <= 4000; ++index) {
        const double u = static_cast<double>(index) * 0.005;
        const Vec3 accel{-0.2 * std::sin(u), -0.3 * std::cos(u), 9.81 - 0.4 * std::sin(2.0 * u)};
        imu.push_back(ImuSample{u, accel, Vec3::Zero()});
    }
    ImuTruthCheck result = checkImuTruth(truth, imu);
    EXPECT_TRUE(result.passCheck) << result.accelErrorP95Mps2 << " / " << result.gyroErrorP95Radps;
    EXPECT_LE(result.accelErrorP95Mps2, 0.05);
    EXPECT_LE(result.gyroErrorP95Radps, 0.02);
    EXPECT_GT(result.measuredWorldAccelRangeMps2.maxCoeff(), 0.05);
    EXPECT_GT(result.truthPositionRangeM.z(), 0.01);
    for (ImuSample& sample : imu) {
        sample.linearAccelerationMps2 = Vec3{0.0, 0.0, 9.81};
    }
    result = checkImuTruth(truth, imu);
    EXPECT_FALSE(result.passCheck);
    EXPECT_FALSE(checkImuTruth({truth[0], truth[1]}, imu).passCheck);
}

TEST(GazeboEvaluationTest, EstimatorDiagnosticsDistinguishPropagationAndVisualUpdates) {
    const std::string initial = "[TIME]: seconds for MSCKF update (0 feats)\n[ZUPT]: accepted\n";
    EstimatorDiagnostics diagnostics = parseEstimatorDiagnostics(initial, false);
    EXPECT_TRUE(diagnostics.available);
    EXPECT_FALSE(diagnostics.initializationSuccess);
    EXPECT_EQ(diagnostics.zuptAccepted, 1U);
    EXPECT_EQ(diagnostics.zuptRejected, 0U);
    EXPECT_EQ(diagnostics.msckfUpdateFrames, 1U);
    EXPECT_EQ(diagnostics.msckfNonzeroUpdateFrames, 0U);
    EXPECT_EQ(diagnostics.msckfUpdatedFeaturesTotal, 0U);
    EXPECT_FALSE(diagnostics.finalAccelBiasMps2.has_value());
    const std::string expanded = initial +
        "\x1b[32msuccessful initialization\x1b[0m\n"
        "[TIME]: seconds for MSCKF update (4 feats)\n"
        "bg = 0.01,0,0 | ba = 0,0.02,0\n"
        "[ZUPT]: rejected\n";
    diagnostics = parseEstimatorDiagnostics(expanded, true);
    EXPECT_TRUE(diagnostics.available);
    EXPECT_TRUE(diagnostics.initializationSuccess);
    EXPECT_EQ(diagnostics.zuptAccepted, 1U);
    EXPECT_EQ(diagnostics.zuptRejected, 1U);
    EXPECT_EQ(diagnostics.msckfUpdateFrames, 2U);
    EXPECT_EQ(diagnostics.msckfNonzeroUpdateFrames, 1U);
    EXPECT_EQ(diagnostics.msckfUpdatedFeaturesTotal, 4U);
    EXPECT_EQ(diagnostics.msckfLast100NonzeroFrames, 1U);
    ASSERT_TRUE(diagnostics.finalGyroBiasRadS.has_value());
    ASSERT_TRUE(diagnostics.finalAccelBiasMps2.has_value());
    EXPECT_TRUE(diagnostics.finalGyroBiasRadS->isApprox(Vec3{0.01, 0.0, 0.0}, 1e-15));
    EXPECT_TRUE(diagnostics.finalAccelBiasMps2->isApprox(Vec3{0.0, 0.02, 0.0}, 1e-15));
    EXPECT_TRUE(diagnostics.stateFileExists);
    const EstimatorDiagnostics missing = loadEstimatorDiagnostics("/nonexistent/bb-openvins.log", false);
    EXPECT_FALSE(missing.available);
}

TEST(GazeboEvaluationTest, DepthResidualsCountRangeBinsContractsAndValidity) {
    const SensorGates gates = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml")).gates;
    // 用 10 帧 + 对应门限验证聚合/分桶；默认门限 100 帧另作对照（避免 Debug 下 100*35200 像素用例过慢）。
    SensorGates testGates = gates;
    testGates.depthPairMinCount = 10;
    DepthEvidence evidence;
    evidence.outputFrames = 10;
    evidence.unmatchedOutputStamps = 0;
    DepthFrame frame;
    frame.observedRoiM.assign(kDepthRoiPixels, 5.05F);
    frame.expectedRoiM.assign(kDepthRoiPixels, 5.0F);
    evidence.matchedFrames.assign(10, frame);
    DepthEvaluation result = evaluateDepth(evidence, gates);
    EXPECT_FALSE(result.pass);  // 默认 depth_pair_min_count=100，10 帧不足。
    result = evaluateDepth(evidence, testGates);
    EXPECT_TRUE(result.pass);
    EXPECT_TRUE(result.contractsPass);
    ASSERT_EQ(result.matchedFrames, 10U);
    EXPECT_EQ(result.outputFrames, 10U);
    EXPECT_EQ(result.roi, (std::vector<int>{40, 200, 60, 280}));
    ASSERT_TRUE(result.medianAbsoluteErrorM.has_value());
    EXPECT_NEAR(*result.medianAbsoluteErrorM, static_cast<double>(5.05F) - 5.0, 1e-12);
    EXPECT_NEAR(*result.p95AbsoluteErrorM, static_cast<double>(5.05F) - 5.0, 1e-12);
    EXPECT_NEAR(*result.meanValidRatio, 1.0, 1e-12);
    EXPECT_NEAR(*result.medianSignedErrorM, static_cast<double>(5.05F) - 5.0, 1e-12);
    ASSERT_EQ(result.errorByReferenceRange.size(), 1U);
    EXPECT_DOUBLE_EQ(result.errorByReferenceRange[0].minM, 4.0);
    EXPECT_DOUBLE_EQ(result.errorByReferenceRange[0].maxM, 6.0);
    EXPECT_EQ(result.errorByReferenceRange[0].pixels, 10U * kDepthRoiPixels);
    EXPECT_NEAR(result.errorByReferenceRange[0].medianAbsoluteErrorM, static_cast<double>(5.05F) - 5.0, 1e-12);

    DepthEvidence invalidContract = evidence;
    invalidContract.matchedFrames[0].contract.encoding = "16UC1";
    result = evaluateDepth(invalidContract, testGates);
    EXPECT_FALSE(result.contractsPass);
    EXPECT_FALSE(result.pass);

    // 单帧边界：NaN 真值/越界真值不计目标；NaN 观测计目标但不算有效；只有 1 帧时按门限不足判失败。
    DepthEvidence one;
    one.outputFrames = 3;
    one.unmatchedOutputStamps = 2;
    DepthFrame edge;
    edge.observedRoiM.assign(kDepthRoiPixels, std::numeric_limits<float>::quiet_NaN());
    edge.expectedRoiM.assign(kDepthRoiPixels, std::numeric_limits<float>::quiet_NaN());
    edge.expectedRoiM[0] = 0.1F;
    edge.expectedRoiM[1] = 20.0F;
    edge.expectedRoiM[2] = 5.0F;
    edge.observedRoiM[2] = 5.2F;
    one.matchedFrames.push_back(edge);
    SensorGates relaxed = gates;
    relaxed.depthPairMinCount = 0;
    result = evaluateDepth(one, relaxed);
    EXPECT_FALSE(result.pass);  // 唯一有效观测误差 0.2 > 中位门限 0.10。
    ASSERT_TRUE(result.meanValidRatio.has_value());
    EXPECT_NEAR(*result.meanValidRatio, 1.0, 1e-12);
    EXPECT_EQ(result.unmatchedOutputStamps, 2U);
    EXPECT_THROW((void)evaluateDepth(DepthEvidence{0, 0, {DepthFrame{}}}, gates), std::invalid_argument);
}

TEST(GazeboEvaluationTest, MissionTruthCountsArrivalCollisionTrajectoryAndGateScore) {
    std::vector<PoseSample> truth;
    std::vector<PoseSample> estimate;
    for (int index = 0; index <= 20; ++index) {
        const double timeS = static_cast<double>(index) * 0.1;
        const Vec3 position{timeS, 0.0, 1.0};
        truth.push_back(makePose(timeS, position));
        estimate.push_back(makePose(timeS, position));
    }
    const SensorGates gates = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml")).gates;
    MissionEvaluationSpec spec;
    spec.arrivalRadiusM = 0.35;
    MissionEvaluation result = evaluateMissionTruth(truth, estimate, Vec3{2.0, 0.0, 1.0}, spec, gates);
    EXPECT_EQ(result.samples, 21U);
    EXPECT_TRUE(result.arrivalAchieved);
    ASSERT_TRUE(result.arrivalTimeS.has_value());
    EXPECT_NEAR(*result.arrivalTimeS, 1.7, 1e-12);
    EXPECT_NEAR(result.finalGoalDistanceM, 0.0, 1e-15);
    EXPECT_NEAR(result.minGoalDistanceM, 0.0, 1e-15);
    EXPECT_TRUE(result.collisionFree);
    EXPECT_EQ(result.collisionSamples, 0U);
    EXPECT_TRUE(result.trajectoryGatePassed);
    EXPECT_TRUE(result.passed);
    EXPECT_EQ(result.gateScore, 1.0);
    EXPECT_TRUE(result.failedGates.empty());

    spec.obstacles.push_back(NamedBox{"box", Vec3{1.0, 0.0, 1.0}, Vec3{0.2, 0.2, 0.2}});
    result = evaluateMissionTruth(truth, estimate, Vec3{2.0, 0.0, 1.0}, spec, gates);
    EXPECT_FALSE(result.collisionFree);
    EXPECT_GT(result.collisionSamples, 0U);
    EXPECT_FALSE(result.passed);
    EXPECT_EQ(result.failedGates, (std::vector<std::string>{"collision"}));
    EXPECT_NEAR(result.gateScore, 2.0 / 3.0, 1e-12);

    std::vector<PoseSample> wrongEstimate = estimate;
    for (PoseSample& sample : wrongEstimate) {
        // 常数平移会被首位置对齐消掉；必须使用不可被对齐掩盖的尺度/轨迹误差。
        sample.positionEnuM *= 0.5;
    }
    spec.obstacles.clear();
    result = evaluateMissionTruth(truth, wrongEstimate, Vec3{5.0, 0.0, 1.0}, spec, gates);
    EXPECT_FALSE(result.arrivalAchieved);
    EXPECT_FALSE(result.trajectoryGatePassed);
    EXPECT_EQ(result.failedGates, (std::vector<std::string>{"arrival", "trajectory"}));
    EXPECT_NEAR(result.gateScore, 1.0 / 3.0, 1e-12);
    EXPECT_FALSE(result.passed);
    EXPECT_THROW(evaluateMissionTruth({}, estimate, Vec3{0.0, 0.0, 1.0}, MissionEvaluationSpec{}, gates),
                 std::invalid_argument);
}

// ============================================================================
// 四组场景 matrix 汇总与真值隔离
// ============================================================================

TEST(GazeboMatrixTest, RejectsMissingCombinationsAndTruthWhitelistContamination) {
    const SensorRigConfig rig = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    MatrixRunEvidence run = makeMatrixRun(rig, "range_3m", "nominal", findMotionProfile(rig.motion, "nominal"));
    run.visualUpdatesObserved = false;
    MatrixSummary summary = summarizeMatrix({run}, rig.motion.profiles);
    EXPECT_FALSE(summary.passMatrix);
    ASSERT_EQ(summary.runs.size(), 1U);
    EXPECT_FALSE(summary.runs[0].passCase);
    EXPECT_TRUE(summary.runs[0].truthIsolated);
    const auto hasError = [&summary](const std::string& needle) {
        return std::any_of(summary.errors.begin(), summary.errors.end(),
                           [&needle](const std::string& error) { return error.find(needle) != std::string::npos; });
    };
    EXPECT_TRUE(hasError("missing combinations"));
    run.selectedInputTopics = {"/gazebo/evaluation/odometry"};
    summary = summarizeMatrix({run}, rig.motion.profiles);
    EXPECT_FALSE(summary.passMatrix);
    EXPECT_FALSE(summary.runs[0].truthIsolated);
    EXPECT_FALSE(summary.runs[0].passCase);
    EXPECT_TRUE(hasError("evaluation truth"));
    run.selectedInputTopics.clear();
    summary = summarizeMatrix({run}, rig.motion.profiles);
    EXPECT_FALSE(summary.runs[0].truthIsolated);
    EXPECT_TRUE(hasError("missing playback input whitelist"));
}

TEST(GazeboMatrixTest, AcceptsCompleteNoiselessFourCombinationMatrix) {
    const SensorRigConfig rig = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    std::vector<MatrixRunEvidence> runs;
    for (const char* scene : {"range_3m", "range_5m"}) {
        for (const char* motion : {"nominal", "gentle"}) {
            runs.push_back(makeMatrixRun(rig, scene, motion, findMotionProfile(rig.motion, motion)));
        }
    }
    MatrixSummary summary = summarizeMatrix(runs, rig.motion.profiles);
    EXPECT_TRUE(summary.passMatrix) << (summary.errors.empty() ? "" : summary.errors.front());
    EXPECT_TRUE(summary.errors.empty());
    EXPECT_EQ(summary.combinations, 4U);
    ASSERT_EQ(summary.runs.size(), 4U);
    for (const MatrixRunResult& row : summary.runs) {
        EXPECT_TRUE(row.passCase);
        EXPECT_TRUE(row.truthIsolated);
        EXPECT_TRUE(row.exitOk);
        EXPECT_TRUE(row.visualOk);
        EXPECT_TRUE(row.caseMatchesManifest);
    }
}

TEST(GazeboMatrixTest, RejectsGeometryGateProfileNoiseAndManifestMismatches) {
    const SensorRigConfig rig = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    std::vector<MatrixRunEvidence> runs;
    for (const char* scene : {"range_3m", "range_5m"}) {
        for (const char* motion : {"nominal", "gentle"}) {
            runs.push_back(makeMatrixRun(rig, scene, motion, findMotionProfile(rig.motion, motion)));
        }
    }
    const auto hasError = [](const MatrixSummary& summary, const std::string& needle) {
        return std::any_of(summary.errors.begin(), summary.errors.end(),
                           [&needle](const std::string& error) { return error.find(needle) != std::string::npos; });
    };
    {
        auto changed = runs;
        changed[1].geometry.seed = 7;
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "sensor geometry, seed, noise or rates differ"));
    }
    {
        auto changed = runs;
        changed[2].gatesFingerprint = "gates-v2";
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "acceptance gates differ"));
    }
    {
        auto changed = runs;
        changed[0].estimatorProfileKey = "imu|source|fullres|3";
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "runs use different estimator/depth profiles"));
    }
    {
        auto changed = runs;
        changed[0].geometry = makeMatrixGeometry(rig.rig, 0, "nominal noise");
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "matrix requires noiseless baseline"));
    }
    {
        auto changed = runs;
        changed[0].manifestMotionProfile = "gentle";
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "manifest does not match saved world"));
    }
    {
        auto changed = runs;
        changed[0].processExits["playback"] = 1;
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_FALSE(summary.runs[0].exitOk);
        EXPECT_FALSE(summary.runs[0].passCase);
    }
    {
        auto changed = runs;
        changed[0].worldSdfText = "<sdf><world></world></sdf>";
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_TRUE(hasError(summary, "saved world case error"));
    }
    {
        auto changed = runs;
        changed[0].visualUpdatesObserved = false;
        const MatrixSummary summary = summarizeMatrix(changed, rig.motion.profiles);
        EXPECT_FALSE(summary.passMatrix);
        EXPECT_FALSE(summary.runs[0].passCase);
    }
}

TEST(GazeboMatrixTest, InfersMotionCaseFromSavedSdfAndRejectsUnknownProfile) {
    const SensorRigConfig rig = loadSensorRigConfig(scenarioPath("gazebo_sensor_rig.yaml"));
    const MotionProfile& gentle = findMotionProfile(rig.motion, "gentle");
    const MatrixCaseKey key = inferMatrixCaseFromSdf(worldSdfText(5.0, gentle), rig.motion.profiles);
    EXPECT_EQ(key.scene, "range_5m");
    EXPECT_EQ(key.motionProfile, "gentle");
    EXPECT_THROW(inferMatrixCaseFromSdf(worldSdfText(4.0, gentle), rig.motion.profiles), std::invalid_argument);
    std::string mutated = worldSdfText(3.2, gentle);
    const std::size_t pos = mutated.find("<amplitudes>");
    ASSERT_NE(pos, std::string::npos);
    mutated.replace(pos + 12, 4, "9.99");
    EXPECT_THROW(inferMatrixCaseFromSdf(mutated, rig.motion.profiles), std::invalid_argument);
}

TEST(GazeboIsolationTest, EvaluationTypesAreNotPartOfBusinessPayload) {
    static_assert(!std::is_constructible_v<SimulationPayload, PoseSample>);
    static_assert(!std::is_constructible_v<SimulationPayload, PoseErrors>);
    static_assert(!std::is_constructible_v<SimulationPayload, MatrixGeometry>);
    static_assert(!std::is_constructible_v<SimulationPayload, ReachabilityResult>);
    static_assert(!std::is_constructible_v<SimulationPayload, MissionEvaluation>);
    SUCCEED();
}

TEST(GazeboIsolationTest, BuildGraphKeepsSimulationAndTruthOutOfCoreBinaries) {
    const std::string cmake = stripCmakeComments(readText(onboardRoot() / "CMakeLists.txt"));
    ASSERT_FALSE(cmake.empty());
    EXPECT_NE(cmake.find("\"simulation/gazebo/*.cpp\""), std::string::npos);
    const std::size_t simStart = cmake.find("bb_collect_sources(BB_SIM_SOURCES");
    const std::size_t appStart = cmake.find("add_library(bb_app_core");
    ASSERT_NE(simStart, std::string::npos);
    ASSERT_NE(appStart, std::string::npos);
    const std::string simBlock = cmake.substr(simStart, cmake.find("target_link_libraries(bb_sim_core", simStart) - simStart);
    EXPECT_NE(simBlock.find("simulation/gazebo/*.cpp"), std::string::npos);
    const std::size_t appEnd = cmake.find("if(BB_SIM_APP_SOURCES)", appStart);
    ASSERT_NE(appEnd, std::string::npos);
    const std::string appBlock = cmake.substr(appStart, appEnd - appStart);
    EXPECT_EQ(appBlock.find("bb_sim_core"), std::string::npos);
    EXPECT_EQ(appBlock.find("bb_sim_app"), std::string::npos);
    // bb_core/bb_onboard 走 bb_app_core；只有 bb_core_sim 走 bb_sim_app（含仿真/评价）。
    EXPECT_NE(appBlock.find("target_link_libraries(bb_app_core PUBLIC"), std::string::npos);
    const std::size_t exeStart = cmake.find("foreach(_exe IN LISTS BB_MAIN_SOURCES)");
    ASSERT_NE(exeStart, std::string::npos);
    const std::string exeBlock = cmake.substr(exeStart);
    EXPECT_NE(exeBlock.find("if(_name STREQUAL \"bb_core_sim\" AND TARGET bb_sim_app)"), std::string::npos);
    EXPECT_NE(exeBlock.find("target_link_libraries(${_name} PRIVATE bb_sim_app)"), std::string::npos);
    EXPECT_NE(exeBlock.find("target_link_libraries(${_name} PRIVATE bb_app_core)"), std::string::npos);
}

}  // namespace
}  // namespace boomBirds::gazebo
