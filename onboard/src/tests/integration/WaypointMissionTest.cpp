#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/SimulationDriver.hpp"
#include "config/ConfigLoader.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "mission/MissionLoader.hpp"

namespace {

using namespace boomBirds;
namespace fs = std::filesystem;

fs::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::string readText(const fs::path& path) {
    std::ifstream stream(path, std::ios::binary);
    std::ostringstream content;
    content << stream.rdbuf();
    return content.str();
}

long long firstIntAfter(const std::string& text, const std::string& needle) {
    const std::size_t position = text.find(needle);
    if (position == std::string::npos) {
        return -1;
    }
    std::size_t cursor = position + needle.size();
    while (cursor < text.size() && (text[cursor] == ' ' || text[cursor] == '\t')) {
        ++cursor;
    }
    std::size_t end = cursor;
    while (end < text.size() && std::isdigit(static_cast<unsigned char>(text[end]))) {
        ++end;
    }
    if (end == cursor) {
        return -1;
    }
    return std::stoll(text.substr(cursor, end - cursor));
}

// F-01 回归：交付航点每一段都必须在速度控制器位置误差门（max_position_error_m）内，
// 包括起飞首段与返航落地段；否则控制器会拒绝并（修复后）闭锁。
TEST(WaypointMissionTest, EveryLegIsInsideVelocityPositionGate) {
    const config::ApplicationConfig config = config::loadApplicationConfig(
        onboardRoot() / "config/runtime/simulation.yaml", config::ApplicationMode::Simulation);
    const MissionDefinition mission =
        loadMissionDefinition(onboardRoot() / "config/missions/waypoint.yaml");
    ASSERT_FALSE(mission.waypoints.empty());
    const double gate = config.algorithm.velocity.maxPositionErrorM;
    Vec3 previous = mission.homePositionEnuM;
    for (const Waypoint& waypoint : mission.waypoints) {
        const double leg = (waypoint.positionEnuM - previous).norm();
        EXPECT_LT(leg, gate) << "waypoint leg " << previous.transpose() << " -> "
                             << waypoint.positionEnuM.transpose();
        previous = waypoint.positionEnuM;
    }
    EXPECT_LT((mission.homePositionEnuM - previous).norm(), gate) << "landing leg back to home";
}

// F-01 端到端：waypoint.yaml 必须完整起飞、巡航、降落、上锁并退出 0。
TEST(WaypointMissionTest, WaypointMissionCompletesInSimulation) {
    const fs::path temp = fs::temp_directory_path() /
                          ("bb_waypoint_sim_" + std::to_string(static_cast<long long>(::getpid())));
    std::error_code ec;
    fs::remove_all(temp, ec);
    fs::create_directories(temp / "runtime", ec);
    fs::create_directory_symlink(onboardRoot() / "config/scenarios", temp / "scenarios", ec);
    ASSERT_FALSE(ec) << ec.message();

    std::string yaml = readText(onboardRoot() / "config/runtime/simulation.yaml");
    const std::string calibration = "calibration_file: " +
                                    (onboardRoot() / "config/calibration/tof_cad_reference.yaml").string();
    const std::string mission = "mission_file: " +
                                (onboardRoot() / "config/missions/waypoint.yaml").string();
    const auto replaceOnce = [&yaml](const std::string& from, const std::string& to) {
        const std::size_t position = yaml.find(from);
        ASSERT_NE(position, std::string::npos) << from;
        yaml.replace(position, from.size(), to);
    };
    replaceOnce("calibration_file: ../calibration/tof_cad_reference.yaml", calibration);
    replaceOnce("mission_file: ../missions/hover.yaml", mission);
    const fs::path configPath = temp / "runtime" / "sim_waypoint.yaml";
    {
        std::ofstream out(configPath, std::ios::binary);
        out << yaml;
    }

    app::CommonOptions options;
    options.mode = config::ApplicationMode::Simulation;
    options.configPath = configPath.string();
    options.outputDir = (temp / "out").string();
    options.durationS = 90.0;
    const int exitCode = app::runSimulation(options);
    const std::string summary = readText(temp / "out" / "simulation-summary.json");
    ASSERT_FALSE(summary.empty()) << "simulation summary missing; exitCode=" << exitCode;
    EXPECT_EQ(exitCode, 0) << summary;
    EXPECT_NE(summary.find("\"session\": \"COMPLETE\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"mission\": {\"state\": \"completed\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"exitReason\": \"all_criteria_met\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"invalidVelocityCommands\": 0"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"missionDefinition\": {\"name\": \"waypoint\""), std::string::npos)
        << summary;
    const long long gateSent = firstIntAfter(summary, "\"gateSent\": ");
    EXPECT_GT(gateSent, 100) << summary;
    EXPECT_EQ(firstIntAfter(summary, "\"gateAccepted\": "), gateSent) << summary;

    const ReplayFile replay = loadReplayFile(temp / "out" / "replay.jsonl");
    EXPECT_GT(replay.events.size(), 1000u);
    EXPECT_EQ(replay.metadata.missionName, "waypoint");

    fs::remove_all(temp, ec);
}


// G-01/G-10：混合回波（有命中 + 无丢区）场景必须能完成；当前 2 m 盒体位于 hover
// 目标航段之外，因此 Guard 应为 Clear 且不阻塞，而不是 coverage 失败。
TEST(WaypointMissionTest, ObstacleScenarioKeepsMixedEchoFramesValidAndCompletes) {
    const fs::path temp = fs::temp_directory_path() /
                          ("bb_obstacle_sim_" + std::to_string(static_cast<long long>(::getpid())));
    std::error_code ec;
    fs::remove_all(temp, ec);
    fs::create_directories(temp, ec);

    app::CommonOptions options;
    options.mode = config::ApplicationMode::Simulation;
    options.configPath = (onboardRoot() / "config/runtime/simulation.yaml").string();
    options.scenarioPath = (onboardRoot() / "config/scenarios/obstacle.yaml").string();
    options.outputDir = (temp / "out").string();
    options.durationS = 30.0;
    const int exitCode = app::runSimulation(options);
    const std::string summary = readText(temp / "out" / "simulation-summary.json");
    ASSERT_FALSE(summary.empty()) << "simulation summary missing; exitCode=" << exitCode;
    EXPECT_EQ(exitCode, 0) << summary;
    EXPECT_NE(summary.find("\"session\": \"COMPLETE\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"mission\": {\"state\": \"completed\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"invalidVelocityCommands\": 0"), std::string::npos) << summary;
    // Guard 必须使用混合回波的 Target 分区（lanePointCount>0 / nearest 有值），而不是 coverage 阻塞。
    EXPECT_NE(summary.find("\"status\": \"clear\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"blocked\": false"), std::string::npos) << summary;
    const long long lanePoints = firstIntAfter(summary, "\"lanePointCount\": ");
    EXPECT_GT(lanePoints, 0) << summary;
    EXPECT_EQ(summary.find("\"reason\": \"insufficient_valid_zone_coverage\""), std::string::npos);

    fs::remove_all(temp, ec);
}

}  // namespace
