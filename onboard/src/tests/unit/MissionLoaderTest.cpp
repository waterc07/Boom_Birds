#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "mission/MissionLoader.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {
namespace {

std::atomic<std::uint64_t> gTempCounter{0};

class TempMissionFile {
public:
    TempMissionFile(const std::string& name, const std::string& content) {
        static const std::uint64_t runId = static_cast<std::uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        const std::string fileName = "bb_mission_loader_" + std::to_string(runId) + "_" +
                                     std::to_string(gTempCounter.fetch_add(1)) + "_" + name;
        path_ = std::filesystem::temp_directory_path() / fileName;
        std::ofstream output(path_, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw std::runtime_error("cannot create temp mission file: " + path_.string());
        }
        output << content;
        output.close();
        if (!output) {
            throw std::runtime_error("cannot write temp mission file: " + path_.string());
        }
    }

    ~TempMissionFile() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }

    TempMissionFile(const TempMissionFile&) = delete;
    TempMissionFile& operator=(const TempMissionFile&) = delete;

    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

struct LoadFailure {
    bool threw{false};
    bool configError{false};
    std::string message;
    std::string path;
};

[[nodiscard]] std::string validYaml() {
    return std::string(
        "schema: 1\n"
        "name: test_mission\n"
        "home_position_enu_m: [0.1, -0.2, 0.0]\n"
        "home_yaw_enu_rad: 0.25\n"
        "position_tolerance_m: 0.08\n"
        "speed_tolerance_mps: 0.12\n"
        "takeoff_speed_mps: 0.30\n"
        "transit_speed_mps: 0.45\n"
        "landing_speed_mps: 0.20\n"
        "land_at_end: true\n"
        "waypoints:\n"
        "  - position_enu_m: [0.0, 0.0, 0.8]\n"
        "    yaw_enu_rad: 0.5\n"
        "    hold_time_s: 1.5\n"
        "  - position_enu_m: [1.0, 2.0, 0.9]\n"
        "    yaw_enu_rad: -1.0\n"
        "    hold_time_s: 0.0\n");
}

[[nodiscard]] std::string replaceOnce(std::string yaml, const std::string& from,
                                      const std::string& to) {
    const std::size_t position = yaml.find(from);
    if (position == std::string::npos) {
        return {};
    }
    yaml.replace(position, from.size(), to);
    return yaml;
}

[[nodiscard]] LoadFailure loadFailure(const std::string& yaml,
                                      const std::string& name = "mission.yaml") {
    TempMissionFile file(name, yaml);
    LoadFailure failure;
    failure.path = file.path().string();
    try {
        const MissionDefinition definition = loadMissionDefinition(file.path());
        (void)definition;
    } catch (const MissionConfigError& error) {
        failure.threw = true;
        failure.configError = true;
        failure.message = error.what();
    } catch (const std::exception& error) {
        failure.threw = true;
        failure.message = error.what();
    } catch (...) {
        failure.threw = true;
    }
    return failure;
}

void expectRejected(const std::string& yaml, const std::string& expectedKeyPart,
                    const std::string& label) {
    SCOPED_TRACE(label);
    const LoadFailure failure = loadFailure(yaml);
    EXPECT_TRUE(failure.threw) << "expected MissionConfigError";
    EXPECT_TRUE(failure.configError) << "threw the wrong exception type";
    if (!failure.message.empty()) {
        EXPECT_NE(failure.message.find(failure.path), std::string::npos) << failure.message;
        EXPECT_NE(failure.message.find(expectedKeyPart), std::string::npos) << failure.message;
    }
}

[[nodiscard]] std::filesystem::path findMissionConfigDirectory() {
    return std::filesystem::path(BB_ONBOARD_SOURCE_DIR) / "config" / "missions";
}

constexpr double kPiOverTwo = 1.5707963267948966;

// ---------------------------------------------------------------------------
// Success paths
// ---------------------------------------------------------------------------

TEST(MissionLoaderTest, LoadsCompleteMissionDefinitionFromTempFile) {
    TempMissionFile file("valid.yaml", validYaml());
    const MissionDefinition definition = loadMissionDefinition(file.path());

    EXPECT_EQ(definition.name, "test_mission");
    EXPECT_DOUBLE_EQ(definition.homePositionEnuM.x(), 0.1);
    EXPECT_DOUBLE_EQ(definition.homePositionEnuM.y(), -0.2);
    EXPECT_DOUBLE_EQ(definition.homePositionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(definition.homeYawEnuRad, 0.25);
    EXPECT_DOUBLE_EQ(definition.positionToleranceM, 0.08);
    EXPECT_DOUBLE_EQ(definition.speedToleranceMps, 0.12);
    EXPECT_DOUBLE_EQ(definition.takeoffSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(definition.transitSpeedMps, 0.45);
    EXPECT_DOUBLE_EQ(definition.landingSpeedMps, 0.20);
    EXPECT_TRUE(definition.landAtEnd);
    ASSERT_EQ(definition.waypoints.size(), 2u);

    EXPECT_DOUBLE_EQ(definition.waypoints[0].positionEnuM.x(), 0.0);
    EXPECT_DOUBLE_EQ(definition.waypoints[0].positionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(definition.waypoints[0].positionEnuM.z(), 0.8);
    EXPECT_DOUBLE_EQ(definition.waypoints[0].yawEnuRad, 0.5);
    EXPECT_DOUBLE_EQ(definition.waypoints[0].holdTimeS, 1.5);

    EXPECT_DOUBLE_EQ(definition.waypoints[1].positionEnuM.x(), 1.0);
    EXPECT_DOUBLE_EQ(definition.waypoints[1].positionEnuM.y(), 2.0);
    EXPECT_DOUBLE_EQ(definition.waypoints[1].positionEnuM.z(), 0.9);
    EXPECT_DOUBLE_EQ(definition.waypoints[1].yawEnuRad, -1.0);
    EXPECT_DOUBLE_EQ(definition.waypoints[1].holdTimeS, 0.0);
}

TEST(MissionLoaderTest, SupportsLandAtEndFalseZeroHoldAndTrimsName) {
    TempMissionFile noLand("no_land.yaml",
                           replaceOnce(validYaml(), "land_at_end: true", "land_at_end: false"));
    const MissionDefinition definition = loadMissionDefinition(noLand.path());
    EXPECT_FALSE(definition.landAtEnd);
    ASSERT_EQ(definition.waypoints.size(), 2u);
    EXPECT_DOUBLE_EQ(definition.waypoints[1].holdTimeS, 0.0);

    TempMissionFile blankName("trim.yaml",
                              replaceOnce(validYaml(), "name: test_mission",
                                          "name: \"  trimmed mission  \""));
    const MissionDefinition trimmed = loadMissionDefinition(blankName.path());
    EXPECT_EQ(trimmed.name, "trimmed mission");
}

TEST(MissionLoaderTest, LoadsProvidedHoverAndWaypointConfigurations) {
    const std::filesystem::path directory = findMissionConfigDirectory();
    if (directory.empty()) {
        GTEST_SKIP() << "onboard/config/missions not reachable from "
                     << std::filesystem::current_path();
    }

    const MissionDefinition hover = loadMissionDefinition(directory / "hover.yaml");
    EXPECT_EQ(hover.name, "hover");
    EXPECT_DOUBLE_EQ(hover.homePositionEnuM.x(), 0.0);
    EXPECT_DOUBLE_EQ(hover.homePositionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(hover.homePositionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(hover.homeYawEnuRad, 0.0);
    EXPECT_DOUBLE_EQ(hover.positionToleranceM, 0.08);
    EXPECT_DOUBLE_EQ(hover.speedToleranceMps, 0.12);
    EXPECT_DOUBLE_EQ(hover.takeoffSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(hover.transitSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(hover.landingSpeedMps, 0.25);
    EXPECT_EQ(hover.px4SimLandingSpeedMps, 0.30);
    EXPECT_TRUE(hover.landAtEnd);
    ASSERT_EQ(hover.waypoints.size(), 1u);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].positionEnuM.x(), 0.0);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].positionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].positionEnuM.z(), 0.8);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].yawEnuRad, 0.0);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].holdTimeS, 2.0);

    const MissionDefinition waypoint = loadMissionDefinition(directory / "waypoint.yaml");
    EXPECT_EQ(waypoint.name, "waypoint");
    EXPECT_DOUBLE_EQ(waypoint.homePositionEnuM.x(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.homePositionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.homePositionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.homeYawEnuRad, 0.0);
    EXPECT_DOUBLE_EQ(waypoint.positionToleranceM, 0.10);
    EXPECT_DOUBLE_EQ(waypoint.speedToleranceMps, 0.15);
    EXPECT_DOUBLE_EQ(waypoint.takeoffSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(waypoint.transitSpeedMps, 0.30);
    EXPECT_DOUBLE_EQ(waypoint.landingSpeedMps, 0.25);
    EXPECT_FALSE(waypoint.px4SimLandingSpeedMps);
    EXPECT_TRUE(waypoint.landAtEnd);
    ASSERT_EQ(waypoint.waypoints.size(), 3u);
    // 交付航点均须落在速度控制器 max_position_error_m=1.0 m 的位置门内（F-01）。
    EXPECT_DOUBLE_EQ(waypoint.waypoints[0].positionEnuM.x(), 0.5);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[0].positionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[0].positionEnuM.z(), 0.80);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[0].yawEnuRad, 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[0].holdTimeS, 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[1].positionEnuM.x(), 0.5);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[1].positionEnuM.y(), 0.5);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[1].positionEnuM.z(), 0.80);
    EXPECT_NEAR(waypoint.waypoints[1].yawEnuRad, kPi * 0.25, 1.0e-15);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[1].holdTimeS, 1.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[2].positionEnuM.x(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[2].positionEnuM.y(), 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[2].positionEnuM.z(), 0.80);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[2].yawEnuRad, 0.0);
    EXPECT_DOUBLE_EQ(waypoint.waypoints[2].holdTimeS, 1.0);
}

// ---------------------------------------------------------------------------
// Rejection paths
// ---------------------------------------------------------------------------

TEST(MissionLoaderTest, RejectsUnknownKeysAtRootAndInWaypoints) {
    expectRejected(validYaml() + "extra_key: 1\n", "extra_key", "unknown root key");
    const std::string unknownWaypoint =
        replaceOnce(validYaml(), "    hold_time_s: 1.5", "    hold_time_s: 1.5\n    surprise: 1");
    expectRejected(unknownWaypoint, "waypoints[0].surprise", "unknown waypoint key");
    expectRejected(replaceOnce(validYaml(), "name: test_mission", "name: test_mission\nmystery: 2"),
                   "mystery", "second unknown root key");
}

TEST(MissionLoaderTest, RejectsDuplicateKeysAtRootAndInWaypoints) {
    expectRejected(replaceOnce(validYaml(), "name: test_mission", "name: test_mission\nname: other"),
                   "name", "duplicate root key");
    expectRejected(replaceOnce(validYaml(), "    hold_time_s: 0.0",
                               "    hold_time_s: 0.0\n    yaw_enu_rad: 0.7"),
                   "waypoints[1].yaw_enu_rad", "duplicate waypoint key");
}

TEST(MissionLoaderTest, RejectsSchemaErrors) {
    expectRejected(replaceOnce(validYaml(), "schema: 1", "schema: 2"), "schema", "schema 2");
    expectRejected(replaceOnce(validYaml(), "schema: 1", "schema: 0"), "schema", "schema 0");
    expectRejected(replaceOnce(validYaml(), "schema: 1", "schema: one"), "schema", "schema non-integer");
    expectRejected(replaceOnce(validYaml(), "schema: 1", "schema: [1]"), "schema", "schema sequence");
    expectRejected(replaceOnce(validYaml(), "schema: 1\n", ""), "schema", "missing schema");
    expectRejected(replaceOnce(validYaml(), "schema: 1", "schema: 1.0"), "schema", "fractional schema");
}

TEST(MissionLoaderTest, RejectsWaypointStructureErrors) {
    const std::string yaml = validYaml();
    const std::string prefix = yaml.substr(0, yaml.find("waypoints:"));
    ASSERT_FALSE(prefix.empty());

    expectRejected(prefix, "waypoints", "missing waypoints key");
    expectRejected(prefix + "waypoints: []\n", "waypoints", "empty waypoint list");
    expectRejected(prefix + "waypoints: {}\n", "waypoints", "waypoints mapping instead of sequence");
    expectRejected(prefix + "waypoints: 3\n", "waypoints", "waypoints scalar");

    const std::string firstWaypointBlock =
        "  - position_enu_m: [0.0, 0.0, 0.8]\n"
        "    yaw_enu_rad: 0.5\n"
        "    hold_time_s: 1.5";
    expectRejected(replaceOnce(yaml, firstWaypointBlock, "  - 42"), "waypoints[0]",
                   "waypoint scalar instead of mapping");
    expectRejected(replaceOnce(yaml, firstWaypointBlock, "  - [0.0, 0.0, 0.8]"), "waypoints[0]",
                   "waypoint sequence instead of mapping");
    expectRejected(replaceOnce(yaml, "    yaw_enu_rad: 0.5\n", ""), "waypoints[0].yaw_enu_rad",
                   "missing waypoint yaw");
    expectRejected(replaceOnce(yaml, firstWaypointBlock,
                               "  - yaw_enu_rad: 0.5\n    hold_time_s: 1.5"),
                   "waypoints[0].position_enu_m", "missing waypoint position");
    expectRejected(replaceOnce(yaml, "    hold_time_s: 1.5\n", ""), "waypoints[0].hold_time_s",
                   "missing waypoint hold time");
    expectRejected(replaceOnce(yaml, "  - position_enu_m: [0.0, 0.0, 0.8]",
                               "  - position_enu_m: [0.0, 0.8]"),
                   "waypoints[0].position_enu_m", "short waypoint position");
    expectRejected(replaceOnce(yaml, "  - position_enu_m: [0.0, 0.0, 0.8]",
                               "  - position_enu_m: not_a_list"),
                   "waypoints[0].position_enu_m", "scalar waypoint position");
}

TEST(MissionLoaderTest, RejectsMissingRequiredKeys) {
    const std::string yaml = validYaml();
    expectRejected(replaceOnce(yaml, "name: test_mission\n", ""), "name", "missing name");
    expectRejected(replaceOnce(yaml, "home_position_enu_m: [0.1, -0.2, 0.0]\n", ""),
                   "home_position_enu_m", "missing home position");
    expectRejected(replaceOnce(yaml, "home_yaw_enu_rad: 0.25\n", ""), "home_yaw_enu_rad",
                   "missing home yaw");
    expectRejected(replaceOnce(yaml, "position_tolerance_m: 0.08\n", ""), "position_tolerance_m",
                   "missing position tolerance");
    expectRejected(replaceOnce(yaml, "speed_tolerance_mps: 0.12\n", ""), "speed_tolerance_mps",
                   "missing speed tolerance");
    expectRejected(replaceOnce(yaml, "takeoff_speed_mps: 0.30\n", ""), "takeoff_speed_mps",
                   "missing takeoff speed");
    expectRejected(replaceOnce(yaml, "transit_speed_mps: 0.45\n", ""), "transit_speed_mps",
                   "missing transit speed");
    expectRejected(replaceOnce(yaml, "landing_speed_mps: 0.20\n", ""), "landing_speed_mps",
                   "missing landing speed");
    expectRejected(replaceOnce(yaml, "land_at_end: true\n", ""), "land_at_end",
                   "missing land_at_end");
}

TEST(MissionLoaderTest, RejectsInvalidFieldValuesWithFileAndKeyInMessage) {
    const std::string yaml = validYaml();
    const auto mutated = [&yaml](const std::string& from, const std::string& to) {
        return replaceOnce(yaml, from, to);
    };

    expectRejected(mutated("name: test_mission", "name: \"\""), "name", "empty name");
    expectRejected(mutated("name: test_mission", "name: \"   \""), "name", "whitespace name");
    expectRejected(mutated("name: test_mission", "name: [a, b]"), "name", "non-scalar name");

    expectRejected(mutated("home_position_enu_m: [0.1, -0.2, 0.0]", "home_position_enu_m: not_a_list"),
                   "home_position_enu_m", "home not a sequence");
    expectRejected(mutated("home_position_enu_m: [0.1, -0.2, 0.0]", "home_position_enu_m: [0.1, -0.2]"),
                   "home_position_enu_m", "home with two components");
    expectRejected(mutated("home_position_enu_m: [0.1, -0.2, 0.0]", "home_position_enu_m: [0.1, .nan, 0.0]"),
                   "home_position_enu_m[1]", "NaN home component");
    expectRejected(mutated("home_position_enu_m: [0.1, -0.2, 0.0]", "home_position_enu_m: [0.1, 0.0, .inf]"),
                   "home_position_enu_m[2]", "infinite home component");
    expectRejected(mutated("home_position_enu_m: [0.1, -0.2, 0.0]",
                           "home_position_enu_m: [0.1, 0.0, none]"),
                   "home_position_enu_m[2]", "non-numeric home component");
    expectRejected(mutated("home_yaw_enu_rad: 0.25", "home_yaw_enu_rad: .inf"), "home_yaw_enu_rad",
                   "infinite home yaw");
    expectRejected(mutated("home_yaw_enu_rad: 0.25", "home_yaw_enu_rad: .nan"), "home_yaw_enu_rad",
                   "NaN home yaw");

    expectRejected(mutated("position_tolerance_m: 0.08", "position_tolerance_m: 0.0"),
                   "position_tolerance_m", "zero position tolerance");
    expectRejected(mutated("position_tolerance_m: 0.08", "position_tolerance_m: -0.01"),
                   "position_tolerance_m", "negative position tolerance");
    expectRejected(mutated("position_tolerance_m: 0.08", "position_tolerance_m: .nan"),
                   "position_tolerance_m", "NaN position tolerance");
    expectRejected(mutated("speed_tolerance_mps: 0.12", "speed_tolerance_mps: 0.0"),
                   "speed_tolerance_mps", "zero speed tolerance");
    expectRejected(mutated("speed_tolerance_mps: 0.12", "speed_tolerance_mps: -0.01"),
                   "speed_tolerance_mps", "negative speed tolerance");
    expectRejected(mutated("speed_tolerance_mps: 0.12", "speed_tolerance_mps: .inf"),
                   "speed_tolerance_mps", "infinite speed tolerance");

    expectRejected(mutated("takeoff_speed_mps: 0.30", "takeoff_speed_mps: 0.0"), "takeoff_speed_mps",
                   "zero takeoff speed");
    expectRejected(mutated("takeoff_speed_mps: 0.30", "takeoff_speed_mps: -0.1"), "takeoff_speed_mps",
                   "negative takeoff speed");
    expectRejected(mutated("transit_speed_mps: 0.45", "transit_speed_mps: 0.0"), "transit_speed_mps",
                   "zero transit speed");
    expectRejected(mutated("transit_speed_mps: 0.45", "transit_speed_mps: .nan"), "transit_speed_mps",
                   "NaN transit speed");
    expectRejected(mutated("landing_speed_mps: 0.20", "landing_speed_mps: 0.0"), "landing_speed_mps",
                   "zero landing speed");
    expectRejected(mutated("landing_speed_mps: 0.20", "landing_speed_mps: -0.2"), "landing_speed_mps",
                   "negative landing speed");

    expectRejected(mutated("land_at_end: true", "land_at_end: maybe"), "land_at_end",
                   "non-boolean land_at_end");
    expectRejected(mutated("land_at_end: true", "land_at_end: 1"), "land_at_end",
                   "numeric land_at_end");
    expectRejected(mutated("land_at_end: true", "land_at_end: [true]"), "land_at_end",
                   "sequence land_at_end");

    expectRejected(mutated("    yaw_enu_rad: 0.5", "    yaw_enu_rad: .inf"), "waypoints[0].yaw_enu_rad",
                   "infinite waypoint yaw");
    expectRejected(mutated("    yaw_enu_rad: 0.5", "    yaw_enu_rad: .nan"), "waypoints[0].yaw_enu_rad",
                   "NaN waypoint yaw");
    expectRejected(mutated("    hold_time_s: 1.5", "    hold_time_s: -0.01"), "waypoints[0].hold_time_s",
                   "negative hold time");
    expectRejected(mutated("    hold_time_s: 1.5", "    hold_time_s: .nan"), "waypoints[0].hold_time_s",
                   "NaN hold time");
    expectRejected(mutated("  - position_enu_m: [0.0, 0.0, 0.8]", "  - position_enu_m: [0.0, 0.0, .nan]"),
                   "waypoints[0].position_enu_m[2]", "NaN waypoint position");
    expectRejected(mutated("  - position_enu_m: [0.0, 0.0, 0.8]", "  - position_enu_m: [0.0, 0.0, high]"),
                   "waypoints[0].position_enu_m[2]", "non-numeric waypoint position");
}

TEST(MissionLoaderTest, MissingFileAndMalformedYamlThrowMissionConfigError) {
    const std::filesystem::path missing =
        std::filesystem::temp_directory_path() / "bb_mission_missing_file_does_not_exist_7103.yaml";
    std::error_code error;
    std::filesystem::remove(missing, error);
    bool threw = false;
    bool configError = false;
    std::string message;
    try {
        (void)loadMissionDefinition(missing);
    } catch (const MissionConfigError& exception) {
        threw = true;
        configError = true;
        message = exception.what();
    } catch (const std::exception& exception) {
        threw = true;
        message = exception.what();
    }
    EXPECT_TRUE(threw);
    EXPECT_TRUE(configError);
    EXPECT_NE(message.find(missing.string()), std::string::npos) << message;

    const std::vector<std::pair<std::string, std::string>> malformed = {
        {"schema: [1\n", "unclosed flow sequence"},
        {"schema: 1\nname: \"unterminated\n", "unterminated quoted string"},
        {"schema: 1\nname: test\n  bad: [\n", "malformed indentation/flow"},
    };
    for (const auto& [yaml, label] : malformed) {
        SCOPED_TRACE(label);
        const LoadFailure failure = loadFailure(yaml, "malformed.yaml");
        EXPECT_TRUE(failure.threw) << yaml;
        EXPECT_TRUE(failure.configError) << yaml;
        EXPECT_NE(failure.message.find(failure.path), std::string::npos) << failure.message;
    }

    // Root type errors are validation errors and also name the document root as the key.
    expectRejected("- a\n- b\n", "<root>", "sequence document root");
    expectRejected("just a scalar\n", "<root>", "scalar document root");
    expectRejected("", "<root>", "empty document");
    expectRejected("# only a comment\n", "<root>", "comment-only document");
    expectRejected("null\n", "<root>", "null document root");
}

}  // namespace
}  // namespace boomBirds
