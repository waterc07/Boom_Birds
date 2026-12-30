#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <unistd.h>

#include "application/CommandLine.hpp"
#include "config/ConfigLoader.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionManager.hpp"
#include "mission/MissionSources.hpp"
#include "mission/MissionTypes.hpp"

namespace {

using namespace boomBirds;

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::filesystem::path repoRoot() {
    return onboardRoot().parent_path();
}

std::filesystem::path missionPath(const std::string& name) {
    return onboardRoot() / "config/missions" / (name + ".yaml");
}

std::filesystem::path legacyTaskPath(const std::string& name) {
    return repoRoot() / "companion/ros2_ws/src/boom_birds_bringup/config/flight_tasks" / (name + ".yaml");
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    std::ostringstream content;
    content << input.rdbuf();
    return content.str();
}

class TempFile {
public:
    TempFile(const std::string& name, const std::string& content) {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("bb_task_config_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(counter++) + "_" + name);
        std::ofstream output(path_, std::ios::binary | std::ios::trunc);
        output << content;
        output.close();
    }

    ~TempFile() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }

    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;

    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string replaceOnce(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        return {};
    }
    text.replace(position, from.size(), to);
    return text;
}

struct LoadFailure {
    bool threw{false};
    bool configError{false};
    std::string message;
    std::filesystem::path path;
};

LoadFailure loadTextFailure(const std::string& content) {
    TempFile file("mutated.yaml", content);
    LoadFailure failure;
    failure.path = file.path();
    try {
        (void)loadMissionDefinition(file.path());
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

void expectRejected(const std::string& content, const std::string& keyPart, const std::string& label) {
    SCOPED_TRACE(label);
    const LoadFailure failure = loadTextFailure(content);
    EXPECT_TRUE(failure.threw) << "expected MissionConfigError for " << keyPart;
    EXPECT_TRUE(failure.configError) << "wrong exception type";
    if (!failure.message.empty()) {
        EXPECT_NE(failure.message.find(failure.path.string()), std::string::npos) << failure.message;
        EXPECT_NE(failure.message.find(keyPart), std::string::npos) << failure.message;
    }
}

// ---------------------------------------------------------------------------
// 旧任务包字段 → 新 mission 映射的独立参考实现（与 README 的映射表一致，用于对照 old YAML 与迁移 YAML）。
// 只实现旧 flight_tasks 中实际出现的动作语义；遇到未覆盖动作直接失败，避免测试静默放宽。
// ---------------------------------------------------------------------------
struct ExpectedWaypoint {
    Vec3 positionEnuM{Vec3::Zero()};
    double yawEnuRad{0.0};
    double holdTimeS{0.0};
};

std::vector<ExpectedWaypoint> mapLegacySteps(const YAML::Node& legacy) {
    const double heightM = legacy["height_m"].as<double>();
    double x = 0.0;
    double y = 0.0;
    double yawDeg = 0.0;
    std::vector<ExpectedWaypoint> waypoints;
    for (const YAML::Node& step : legacy["steps"]) {
        const std::string action = step["action"].as<std::string>();
        if (action == "hold") {
            const double durationS = step["duration_s"].as<double>();
            if (waypoints.empty()) {
                waypoints.push_back(ExpectedWaypoint{Vec3{x, y, heightM}, yawDeg * kPi / 180.0, durationS});
            } else {
                waypoints.back().holdTimeS = durationS;
            }
        } else if (action == "move") {
            x += step["forward_m"].as<double>();
            const double yawRad = yawDeg * kPi / 180.0;
            if (!waypoints.empty() && (waypoints.back().positionEnuM - Vec3{x, y, heightM}).norm() < 1.0e-12 &&
                std::fabs(waypoints.back().yawEnuRad - yawRad) < 1.0e-12) {
                continue;  // move forward 0 且朝向不变：不新增航点
            }
            waypoints.push_back(ExpectedWaypoint{Vec3{x, y, heightM}, yawRad, 0.0});
        } else if (action == "turn") {
            yawDeg += step["yaw_deg"].as<double>();
            if (waypoints.empty()) {
                ADD_FAILURE() << "legacy task turns before any waypoint; mapping rule undefined";
                return {};
            }
            waypoints.back().yawEnuRad = yawDeg * kPi / 180.0;  // 转向合并为当前航点目标 yaw
        } else if (action == "waypoint") {
            x = step["forward_m"].as<double>();
            y = step["left_m"].as<double>();
            waypoints.push_back(ExpectedWaypoint{Vec3{x, y, heightM}, yawDeg * kPi / 180.0, 0.0});
        } else if (action == "land") {
            break;
        } else {
            ADD_FAILURE() << "unexpected legacy action: " << action;
            return {};
        }
    }
    return waypoints;
}

const std::vector<std::string> kMigratedTasks = {"tag_takeoff_land", "tag_forward_land", "tag_return_turn"};

// ---------------------------------------------------------------------------
// 迁移配置加载与航点/限速映射
// ---------------------------------------------------------------------------

TEST(MissionTaskConfigTest, LoadsMigratedTaskPacksWithMappedWaypointsAndLimits) {
    struct Expected {
        std::string name;
        std::vector<ExpectedWaypoint> waypoints;
        std::vector<MissionStepAction> actions;
    };
    const std::vector<Expected> expected = {
        {"tag_takeoff_land", {{Vec3{0.0, 0.0, 0.80}, 0.0, 1.0}}, {MissionStepAction::Hold, MissionStepAction::Land}},
        {"tag_forward_land",
         {{Vec3{0.0, 0.0, 0.80}, 0.0, 1.0}, {Vec3{1.0, 0.0, 0.80}, 0.0, 0.0}},
         {MissionStepAction::Hold, MissionStepAction::Move, MissionStepAction::Land}},
        {"tag_return_turn",
         {{Vec3{0.0, 0.0, 0.80}, 0.0, 1.0}, {Vec3{1.0, 0.0, 0.80}, kPi, 0.0}},
         {MissionStepAction::Hold, MissionStepAction::Move, MissionStepAction::Turn, MissionStepAction::Move,
          MissionStepAction::Land}},
    };

    for (std::size_t index = 0; index < kMigratedTasks.size(); ++index) {
        SCOPED_TRACE(kMigratedTasks[index]);
        const MissionDefinition mission = loadMissionDefinition(missionPath(kMigratedTasks[index]));
        const Expected& want = expected[index];
        EXPECT_EQ(mission.name, want.name);
        EXPECT_DOUBLE_EQ(mission.homePositionEnuM.x(), 0.0);
        EXPECT_DOUBLE_EQ(mission.homePositionEnuM.y(), 0.0);
        EXPECT_DOUBLE_EQ(mission.homePositionEnuM.z(), 0.0);
        EXPECT_DOUBLE_EQ(mission.homeYawEnuRad, 0.0);
        EXPECT_DOUBLE_EQ(mission.positionToleranceM, 0.08);
        EXPECT_DOUBLE_EQ(mission.speedToleranceMps, 0.08);
        EXPECT_DOUBLE_EQ(mission.takeoffSpeedMps, 0.30);
        EXPECT_DOUBLE_EQ(mission.transitSpeedMps, 0.30);
        EXPECT_DOUBLE_EQ(mission.landingSpeedMps, 0.15);
        EXPECT_TRUE(mission.landAtEnd);

        ASSERT_TRUE(mission.task.has_value()) << "migrated task pack must carry the optional task block";
        const MissionTaskPack& pack = *mission.task;
        EXPECT_EQ(pack.kind, "tag_landing");
        EXPECT_EQ(pack.source, "flight_tasks/" + want.name + ".yaml");

        // 飞行包线（旧字段原值）
        EXPECT_DOUBLE_EQ(pack.limits.maxAccelerationMps2, 0.3);
        EXPECT_DOUBLE_EQ(pack.limits.maxYawRateRadps, 0.8);
        EXPECT_DOUBLE_EQ(pack.limits.maxYawAccelerationRadps2, 0.8);
        EXPECT_DOUBLE_EQ(pack.limits.yawToleranceRad, 0.1);
        EXPECT_DOUBLE_EQ(pack.limits.settleS, 0.6);
        EXPECT_DOUBLE_EQ(pack.limits.stageTimeoutS, 8.0);
        EXPECT_DOUBLE_EQ(pack.limits.maxRadiusM, 1.5);
        EXPECT_DOUBLE_EQ(pack.limits.ceilingMarginM, 0.3);
        EXPECT_FALSE(pack.limits.continuousFinalDescent);

        // 旧 Tag / 末段降落参数（仅保留/校验，不参与当前执行）
        EXPECT_DOUBLE_EQ(pack.tag.timeoutS, 0.15);
        EXPECT_DOUBLE_EQ(pack.tag.acquireTimeoutS, 3.0);
        EXPECT_DOUBLE_EQ(pack.tag.lossTimeoutS, 0.5);
        EXPECT_DOUBLE_EQ(pack.tag.alignM, 0.05);
        EXPECT_DOUBLE_EQ(pack.tag.alignS, 0.5);
        EXPECT_DOUBLE_EQ(pack.tag.maxCorrectionM, 0.3);
        EXPECT_DOUBLE_EQ(pack.tag.maxGroundErrorM, 0.15);
        EXPECT_DOUBLE_EQ(pack.landing.maxXySpeedMps, 0.1);
        EXPECT_DOUBLE_EQ(pack.landing.flareHeightM, 0.4);
        EXPECT_DOUBLE_EQ(pack.landing.flareSpeedMps, 0.08);
        EXPECT_DOUBLE_EQ(pack.landing.finalLandHeightM, 0.35);
        EXPECT_DOUBLE_EQ(pack.landing.finalLandConfirmS, 0.5);
        EXPECT_DOUBLE_EQ(pack.landing.finalLandTimeoutS, 8.0);

        ASSERT_EQ(mission.waypoints.size(), want.waypoints.size());
        for (std::size_t wp = 0; wp < want.waypoints.size(); ++wp) {
            EXPECT_NEAR(mission.waypoints[wp].positionEnuM.x(), want.waypoints[wp].positionEnuM.x(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[wp].positionEnuM.y(), want.waypoints[wp].positionEnuM.y(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[wp].positionEnuM.z(), want.waypoints[wp].positionEnuM.z(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[wp].yawEnuRad, want.waypoints[wp].yawEnuRad, 1.0e-12);
            EXPECT_NEAR(mission.waypoints[wp].holdTimeS, want.waypoints[wp].holdTimeS, 1.0e-12);
        }

        ASSERT_EQ(pack.steps.size(), want.actions.size());
        for (std::size_t step = 0; step < want.actions.size(); ++step) {
            EXPECT_EQ(pack.steps[step].action, want.actions[step]);
        }
        EXPECT_EQ(pack.steps.front().action, MissionStepAction::Hold);
        EXPECT_DOUBLE_EQ(pack.steps.front().durationS, 1.0);
        EXPECT_EQ(pack.steps.front().requireTag, want.name != "tag_forward_land");
        EXPECT_EQ(pack.steps.back().action, MissionStepAction::Land);
        if (want.name == "tag_return_turn") {
            EXPECT_DOUBLE_EQ(pack.steps[2].yawDeg, 180.0);
            EXPECT_DOUBLE_EQ(pack.steps[3].forwardM, 0.0);
        }
        if (want.name == "tag_forward_land") {
            EXPECT_DOUBLE_EQ(pack.steps[1].forwardM, 1.0);
        }
        EXPECT_EQ(toString(pack.steps.back().action), std::string("land"));
    }
}

TEST(MissionTaskConfigTest, MigratedMissionParityAgainstLegacyFlightTaskFiles) {
    const std::set<std::string> legacyKeys = {
        "name", "schema", "height_m", "max_speed_m_s", "max_accel_m_s2", "max_yaw_rate_rad_s",
        "max_yaw_accel_rad_s2", "position_tolerance_m", "yaw_tolerance_rad", "stable_speed_m_s", "settle_s",
        "stage_timeout_s", "tag_timeout_s", "tag_acquire_timeout_s", "tag_loss_timeout_s", "tag_align_m",
        "tag_align_s", "max_tag_correction_m", "max_tag_ground_error_m", "max_radius_m", "ceiling_margin_m",
        "landing_speed_m_s", "max_landing_xy_m_s", "flare_height_m", "flare_speed_m_s", "final_land_height_m",
        "final_land_confirm_s", "final_land_timeout_s", "steps",
    };
    for (const std::string& name : kMigratedTasks) {
        SCOPED_TRACE(name);
        const std::filesystem::path legacyFile = legacyTaskPath(name);
        if (!std::filesystem::exists(legacyFile)) {
            GTEST_SKIP() << "legacy task file not reachable: " << legacyFile;
        }
        const YAML::Node legacy = YAML::LoadFile(legacyFile.string());
        const MissionDefinition mission = loadMissionDefinition(missionPath(name));
        ASSERT_TRUE(mission.task.has_value());
        const MissionTaskPack& pack = *mission.task;

        // 旧任务包 29 个键全部有明确去向（映射到顶层/task 段/仅校验保留），不得静默丢弃。
        std::set<std::string> actualKeys;
        for (auto it = legacy.begin(); it != legacy.end(); ++it) {
            actualKeys.insert(it->first.as<std::string>());
        }
        EXPECT_EQ(actualKeys, legacyKeys);

        // schema/name/速度/容差/降落速度
        EXPECT_EQ(legacy["schema"].as<int>(), 1);
        EXPECT_EQ(mission.name, legacy["name"].as<std::string>());
        EXPECT_DOUBLE_EQ(mission.positionToleranceM, legacy["position_tolerance_m"].as<double>());
        EXPECT_DOUBLE_EQ(mission.speedToleranceMps, legacy["stable_speed_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(mission.takeoffSpeedMps, legacy["max_speed_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(mission.transitSpeedMps, legacy["max_speed_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(mission.landingSpeedMps, legacy["landing_speed_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(mission.waypoints.front().positionEnuM.z(), legacy["height_m"].as<double>());
        EXPECT_TRUE(mission.landAtEnd);

        // limits
        EXPECT_DOUBLE_EQ(pack.limits.maxAccelerationMps2, legacy["max_accel_m_s2"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.maxYawRateRadps, legacy["max_yaw_rate_rad_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.maxYawAccelerationRadps2, legacy["max_yaw_accel_rad_s2"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.yawToleranceRad, legacy["yaw_tolerance_rad"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.settleS, legacy["settle_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.stageTimeoutS, legacy["stage_timeout_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.maxRadiusM, legacy["max_radius_m"].as<double>());
        EXPECT_DOUBLE_EQ(pack.limits.ceilingMarginM, legacy["ceiling_margin_m"].as<double>());

        // tag
        EXPECT_DOUBLE_EQ(pack.tag.timeoutS, legacy["tag_timeout_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.acquireTimeoutS, legacy["tag_acquire_timeout_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.lossTimeoutS, legacy["tag_loss_timeout_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.alignM, legacy["tag_align_m"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.alignS, legacy["tag_align_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.maxCorrectionM, legacy["max_tag_correction_m"].as<double>());
        EXPECT_DOUBLE_EQ(pack.tag.maxGroundErrorM, legacy["max_tag_ground_error_m"].as<double>());

        // landing
        EXPECT_DOUBLE_EQ(pack.landing.maxXySpeedMps, legacy["max_landing_xy_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.landing.flareHeightM, legacy["flare_height_m"].as<double>());
        EXPECT_DOUBLE_EQ(pack.landing.flareSpeedMps, legacy["flare_speed_m_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.landing.finalLandHeightM, legacy["final_land_height_m"].as<double>());
        EXPECT_DOUBLE_EQ(pack.landing.finalLandConfirmS, legacy["final_land_confirm_s"].as<double>());
        EXPECT_DOUBLE_EQ(pack.landing.finalLandTimeoutS, legacy["final_land_timeout_s"].as<double>());

        // steps 逐字段对照
        const YAML::Node legacySteps = legacy["steps"];
        ASSERT_EQ(pack.steps.size(), legacySteps.size());
        for (std::size_t index = 0; index < pack.steps.size(); ++index) {
            const YAML::Node& legacyStep = legacySteps[index];
            const MissionStep& step = pack.steps[index];
            const std::string action = legacyStep["action"].as<std::string>();
            EXPECT_EQ(toString(step.action), action);
            if (action == "hold") {
                EXPECT_DOUBLE_EQ(step.durationS, legacyStep["duration_s"].as<double>());
                EXPECT_EQ(step.requireTag, legacyStep["require_tag"].as<bool>());
            } else if (action == "move") {
                EXPECT_DOUBLE_EQ(step.forwardM, legacyStep["forward_m"].as<double>());
            } else if (action == "turn") {
                EXPECT_DOUBLE_EQ(step.yawDeg, legacyStep["yaw_deg"].as<double>());
            } else if (action == "waypoint") {
                EXPECT_DOUBLE_EQ(step.forwardM, legacyStep["forward_m"].as<double>());
                EXPECT_DOUBLE_EQ(step.leftM, legacyStep["left_m"].as<double>());
            }
        }

        // 独立重算 waypoints 并与迁移 YAML 的航点逐项对照（含 yaw/hold）。
        const std::vector<ExpectedWaypoint> mapped = mapLegacySteps(legacy);
        ASSERT_EQ(mission.waypoints.size(), mapped.size());
        for (std::size_t index = 0; index < mapped.size(); ++index) {
            EXPECT_NEAR(mission.waypoints[index].positionEnuM.x(), mapped[index].positionEnuM.x(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[index].positionEnuM.y(), mapped[index].positionEnuM.y(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[index].positionEnuM.z(), mapped[index].positionEnuM.z(), 1.0e-12);
            EXPECT_NEAR(mission.waypoints[index].yawEnuRad, mapped[index].yawEnuRad, 1.0e-12);
            EXPECT_NEAR(mission.waypoints[index].holdTimeS, mapped[index].holdTimeS, 1.0e-12);
        }
    }
}

TEST(MissionTaskConfigTest, PureWaypointMissionsRemainTaskless) {
    const MissionDefinition hover = loadMissionDefinition(missionPath("hover"));
    EXPECT_FALSE(hover.task.has_value());
    EXPECT_EQ(hover.name, "hover");
    ASSERT_EQ(hover.waypoints.size(), 1u);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].positionEnuM.z(), 0.8);
    EXPECT_DOUBLE_EQ(hover.waypoints[0].holdTimeS, 2.0);
    EXPECT_DOUBLE_EQ(hover.landingSpeedMps, 0.25);

    const MissionDefinition waypoint = loadMissionDefinition(missionPath("waypoint"));
    EXPECT_FALSE(waypoint.task.has_value());
    EXPECT_EQ(waypoint.name, "waypoint");
    ASSERT_EQ(waypoint.waypoints.size(), 3u);
    EXPECT_NEAR(waypoint.waypoints[1].yawEnuRad, kPi * 0.25, 1.0e-15);
}

// ---------------------------------------------------------------------------
// 非法/缺失字段拒绝（对齐旧 loadTask 规则 + 新映射一致性）
// ---------------------------------------------------------------------------

TEST(MissionTaskConfigTest, RejectsInvalidTaskPackStructureAndValues) {
    const std::string returnYaml = readText(missionPath("tag_return_turn"));
    ASSERT_FALSE(returnYaml.empty());
    const std::string forwardYaml = readText(missionPath("tag_forward_land"));
    ASSERT_FALSE(forwardYaml.empty());
    const std::string takeoffYaml = readText(missionPath("tag_takeoff_land"));
    ASSERT_FALSE(takeoffYaml.empty());
    ASSERT_NE(returnYaml, forwardYaml);

    // 未知键 / 重复键（task 各层）
    expectRejected(replaceOnce(returnYaml, "  kind: tag_landing\n", "  kind: tag_landing\n  extra_task_key: 1\n"),
                   "task.extra_task_key", "unknown task key");
    expectRejected(replaceOnce(returnYaml, "    max_accel_m_s2: 0.3\n", "    max_accel_m_s2: 0.3\n    mystery: 1\n"),
                   "task.limits.mystery", "unknown limits key");
    expectRejected(replaceOnce(returnYaml, "    timeout_s: 0.15\n", "    timeout_s: 0.15\n    surprise: 1\n"),
                   "task.tag.surprise", "unknown tag key");
    expectRejected(replaceOnce(returnYaml, "    flare_height_m: 0.4\n", "    flare_height_m: 0.4\n    extra: 1\n"),
                   "task.landing.extra", "unknown landing key");
    expectRejected(replaceOnce(returnYaml, "  kind: tag_landing\n", "  kind: tag_landing\n  kind: tag_landing\n"),
                   "task.kind", "duplicate task key");

    // 缺失键 / 类型 / 空值
    expectRejected(replaceOnce(returnYaml, "  kind: tag_landing\n", ""), "task.kind", "missing task.kind");
    expectRejected(replaceOnce(returnYaml, "  source: flight_tasks/tag_return_turn.yaml\n", ""), "task.source",
                   "missing task.source");
    expectRejected(replaceOnce(returnYaml, "  kind: tag_landing", "  kind: planner_task"), "task.kind",
                   "unsupported task kind");
    expectRejected(replaceOnce(returnYaml, "  source: flight_tasks/tag_return_turn.yaml", "  source: \"   \""),
                   "task.source", "blank task source");
    expectRejected(replaceOnce(returnYaml, "  tag:\n", "  tags:\n"), "task.tags", "renamed tag block");
    expectRejected(replaceOnce(returnYaml, "  limits:\n", "  limitz:\n"), "task.limitz",
                   "renamed limits block");
    expectRejected(replaceOnce(returnYaml, "    max_accel_m_s2: 0.3\n", ""), "task.limits.max_accel_m_s2",
                   "missing limits key");
    expectRejected(replaceOnce(returnYaml, "    timeout_s: 0.15\n", ""), "task.tag.timeout_s", "missing tag key");
    expectRejected(replaceOnce(returnYaml, "    flare_height_m: 0.4\n", ""), "task.landing.flare_height_m",
                   "missing landing key");
    expectRejected(replaceOnce(returnYaml, "    max_radius_m: 1.5", "    max_radius_m: 1.5\n    max_radius_m: 1.6"),
                   "task.limits.max_radius_m", "duplicate limits key");

    // 数值范围（旧 loadTask: 全部有限且 > 0）
    expectRejected(replaceOnce(returnYaml, "    max_accel_m_s2: 0.3", "    max_accel_m_s2: .nan"),
                   "task.limits.max_accel_m_s2", "NaN accel");
    expectRejected(replaceOnce(returnYaml, "    max_yaw_rate_rad_s: 0.8", "    max_yaw_rate_rad_s: .inf"),
                   "task.limits.max_yaw_rate_rad_s", "inf yaw rate");
    expectRejected(replaceOnce(returnYaml, "    settle_s: 0.6", "    settle_s: 0.0"), "task.limits.settle_s",
                   "zero settle");
    expectRejected(replaceOnce(returnYaml, "    stage_timeout_s: 8.0", "    stage_timeout_s: -1.0"),
                   "task.limits.stage_timeout_s", "negative stage timeout");
    expectRejected(replaceOnce(returnYaml, "    align_m: 0.05", "    align_m: 0.0"), "task.tag.align_m",
                   "zero align distance");
    expectRejected(replaceOnce(returnYaml, "    max_ground_error_m: 0.15", "    max_ground_error_m: -0.01"),
                   "task.tag.max_ground_error_m", "negative ground error");
    expectRejected(replaceOnce(returnYaml, "    max_xy_speed_mps: 0.1", "    max_xy_speed_mps: 0.0"),
                   "task.landing.max_xy_speed_mps", "zero landing xy speed");
    expectRejected(replaceOnce(returnYaml, "    final_land_confirm_s: 0.5", "    final_land_confirm_s: .nan"),
                   "task.landing.final_land_confirm_s", "NaN final confirm");

    // 旧 loadTask 边界关系
    expectRejected(replaceOnce(returnYaml, "    flare_height_m: 0.4", "    flare_height_m: 0.8"),
                   "task.landing.flare_height_m", "flare height must be below height_m");
    expectRejected(replaceOnce(returnYaml, "    flare_speed_mps: 0.08", "    flare_speed_mps: 0.16"),
                   "task.landing.flare_speed_mps", "flare speed above landing speed");
    expectRejected(replaceOnce(returnYaml, "    align_m: 0.05", "    align_m: 0.3"), "task.tag.align_m",
                   "align distance must be less than max correction");
    expectRejected(replaceOnce(returnYaml, "    yaw_tolerance_rad: 0.1", "    yaw_tolerance_rad: 3.141592653589793"),
                   "task.limits.yaw_tolerance_rad", "yaw tolerance >= pi");
    expectRejected(replaceOnce(returnYaml, "    final_land_height_m: 0.35", "    final_land_height_m: 0.4"),
                   "task.landing.final_land_height_m", "final height must be below flare height");

    // steps：末尾 land、动作集合、字段集合、半径
    expectRejected(replaceOnce(forwardYaml, "    - {action: land}\n", ""), "task.steps[1].action",
                   "missing final land step");
    expectRejected(replaceOnce(forwardYaml, "    - {action: land}", "    - {action: planner}"), "task.steps[2]",
                   "unknown final action");
    expectRejected(replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}\n    - {action: land}\n",
                               "    - {action: hold, duration_s: 1.0, require_tag: false}\n"),
                   "task.steps[1].action", "move/land replaced without final land");
    expectRejected(replaceOnce(forwardYaml, "    - {action: land}", "    - {action: hold, duration_s: 0.0, require_tag: false}"),
                   "task.steps[2].action", "last step not land");
    expectRejected(replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}",
                               "    - {action: move, forward_m: 2.0}"),
                   "task.steps[1].forward_m", "move radius exceeded");
    expectRejected(replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}",
                               "    - {action: move, forward_m: 1.0, extra: 1}"),
                   "task.steps[1].extra", "unknown step field");
    expectRejected(replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}",
                               "    - {action: move, forward_m: .nan}"),
                   "task.steps[1].forward_m", "non-finite move");
    expectRejected(replaceOnce(returnYaml, "    - {action: hold, duration_s: 1.0, require_tag: true}",
                               "    - {action: hold, duration_s: 1.0}"),
                   "task.steps[0].require_tag", "hold missing require_tag");
    expectRejected(replaceOnce(returnYaml, "    - {action: hold, duration_s: 1.0, require_tag: true}",
                               "    - {action: hold, duration_s: -0.1, require_tag: true}"),
                   "task.steps[0].duration_s", "negative hold duration");
    expectRejected(replaceOnce(returnYaml, "    - {action: turn, yaw_deg: 180.0}",
                               "    - {action: turn, yaw_deg: .inf}"),
                   "task.steps[2].yaw_deg", "non-finite turn");
    expectRejected(replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}",
                               "    - {action: waypoint, forward_m: 1.1, left_m: 1.1}"),
                   "task.steps[1]", "waypoint radius exceeded");
    expectRejected(replaceOnce(returnYaml, "    - {action: move, forward_m: 0.0}",
                               "    - {action: land}\n    - {action: move, forward_m: 0.0}"),
                   "task.steps[3].action", "land before final step");

    // 可选 continuous_final_descent：布尔校验
    expectRejected(replaceOnce(returnYaml, "    ceiling_margin_m: 0.3\n",
                               "    ceiling_margin_m: 0.3\n    continuous_final_descent: maybe\n"),
                   "task.limits.continuous_final_descent", "non-boolean continuous_final_descent");

    // 映射一致性：航点高度层 / 首航点高于 home
    expectRejected(replaceOnce(forwardYaml, "  - position_enu_m: [1.0, 0.0, 0.80]",
                               "  - position_enu_m: [1.0, 0.0, 0.70]"),
                   "waypoints[1].position_enu_m", "waypoint off task height layer");
    expectRejected(replaceOnce(forwardYaml, "  - position_enu_m: [0.0, 0.0, 0.80]",
                               "  - position_enu_m: [0.0, 0.0, 0.00]"),
                   "waypoints[0].position_enu_m", "first waypoint not above home");
    const std::string hoverYaml = readText(missionPath("hover"));
    ASSERT_FALSE(hoverYaml.empty());
    expectRejected(hoverYaml + "task: null\n", "task", "task null explicitly rejected");
    expectRejected(replaceOnce(returnYaml, "  steps:\n", "  stepz:\n"), "task.stepz", "renamed steps block");
}

TEST(MissionTaskConfigTest, AcceptsOptionalContinuousFinalDescentAndWaypointStep) {
    const std::string returnYaml = readText(missionPath("tag_return_turn"));
    TempFile continuous(
        "continuous.yaml",
        replaceOnce(returnYaml, "    ceiling_margin_m: 0.3\n",
                    "    ceiling_margin_m: 0.3\n    continuous_final_descent: true\n"));
    const MissionDefinition withFlag = loadMissionDefinition(continuous.path());
    ASSERT_TRUE(withFlag.task.has_value());
    EXPECT_TRUE(withFlag.task->limits.continuousFinalDescent);

    // 旧 waypoint 动作（隔离仿真用）在半径内可解析；当前迁移文件未使用，但 loader 支持并保留语义。
    const std::string forwardYaml = readText(missionPath("tag_forward_land"));
    TempFile waypointStep(
        "waypoint_step.yaml",
        replaceOnce(forwardYaml, "    - {action: move, forward_m: 1.0}",
                    "    - {action: waypoint, forward_m: 1.0, left_m: 0.0}"));
    const MissionDefinition withWaypoint = loadMissionDefinition(waypointStep.path());
    ASSERT_TRUE(withWaypoint.task.has_value());
    ASSERT_EQ(withWaypoint.task->steps.size(), 3u);
    EXPECT_EQ(withWaypoint.task->steps[1].action, MissionStepAction::Waypoint);
    EXPECT_DOUBLE_EQ(withWaypoint.task->steps[1].forwardM, 1.0);
    EXPECT_DOUBLE_EQ(withWaypoint.task->steps[1].leftM, 0.0);
}

// ---------------------------------------------------------------------------
// MissionManager 阶段 / 航点 / 限速（直接用迁移后的 MissionDefinition 驱动）
// ---------------------------------------------------------------------------

NavigationState navAt(const Vec3& positionEnuM) {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.epoch = 1;
    navigation.positionEnuM = positionEnuM;
    navigation.velocityEnuMps = Vec3::Zero();
    navigation.yawEnuRad = 0.0;
    navigation.attitudeBodyFluToWorldEnu = rotationFromYaw(0.0);
    return navigation;
}

VehicleTelemetry telemetryFor(bool armed, bool landed) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.epoch = 1;
    telemetry.linkConnected = true;
    telemetry.armed = armed;
    telemetry.offboard = armed;
    telemetry.landedKnown = true;
    telemetry.landed = landed;
    return telemetry;
}

void expectReference(const MissionReference& reference, const Vec3& target, double yaw, double maxSpeed,
                     const std::string& label) {
    SCOPED_TRACE(label);
    EXPECT_TRUE(reference.header.valid);
    EXPECT_NEAR(reference.targetPositionEnuM.x(), target.x(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), target.y(), 1.0e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.z(), target.z(), 1.0e-9);
    EXPECT_NEAR(reference.yawEnuRad, yaw, 1.0e-9);
    EXPECT_DOUBLE_EQ(reference.maxCommandSpeedMps, maxSpeed);
    EXPECT_TRUE(reference.targetVelocityEnuMps.isZero(0.0));
}

TEST(MissionTaskConfigTest, MissionManagerRunsMigratedPhasesWithCorrectTargetsAndSpeedCaps) {
    const Vec3 home{0.0, 0.0, 0.0};
    const Vec3 cruise{0.0, 0.0, 0.8};
    const Vec3 forwardPoint{1.0, 0.0, 0.8};

    // ---- tag_takeoff_land: Takeoff -> Hold -> Landing -> WaitDisarm -> Completed ----
    {
        SCOPED_TRACE("tag_takeoff_land");
        const MissionDefinition mission = loadMissionDefinition(missionPath("tag_takeoff_land"));
        MissionManager manager(std::make_unique<ConfigMissionSource>(mission));
        ASSERT_EQ(manager.state(), MissionState::Idle);

        MissionReference reference = manager.update(RuntimeTime::fromSeconds(1.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.state(), MissionState::Active);
        EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
        expectReference(reference, cruise, 0.0, 0.30, "takeoff");

        reference = manager.update(RuntimeTime::fromSeconds(2.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Hold);
        expectReference(reference, cruise, 0.0, 0.30, "hold");

        reference = manager.update(RuntimeTime::fromSeconds(3.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        expectReference(reference, home, 0.0, 0.15, "landing after hold 1.0 s");

        reference = manager.update(RuntimeTime::fromSeconds(4.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::WaitDisarm);
        expectReference(reference, home, 0.0, 0.15, "wait disarm");
        EXPECT_TRUE(reference.docking);

        reference = manager.update(RuntimeTime::fromSeconds(5.0), navAt(home), telemetryFor(false, true), true, false);
        EXPECT_EQ(manager.state(), MissionState::Completed);
        EXPECT_EQ(manager.phase(), MissionPhase::Completed);
        EXPECT_FALSE(reference.header.valid);
    }

    // ---- tag_forward_land: Takeoff -> Hold -> Transit(1 m) -> Landing(home) -> Completed ----
    {
        SCOPED_TRACE("tag_forward_land");
        const MissionDefinition mission = loadMissionDefinition(missionPath("tag_forward_land"));
        MissionManager manager(std::make_unique<ConfigMissionSource>(mission));

        MissionReference reference = manager.update(RuntimeTime::fromSeconds(1.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
        expectReference(reference, cruise, 0.0, 0.30, "takeoff");

        reference = manager.update(RuntimeTime::fromSeconds(2.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Hold);
        expectReference(reference, cruise, 0.0, 0.30, "hold");

        reference = manager.update(RuntimeTime::fromSeconds(3.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Transit);
        expectReference(reference, forwardPoint, 0.0, 0.30, "transit to forward waypoint");

        // 未到航点前不推进阶段（位置容差 0.08 m / 速度容差 0.08 m/s）
        reference = manager.update(RuntimeTime::fromSeconds(3.5), navAt(Vec3{0.5, 0.0, 0.8}),
                                   telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Transit);
        expectReference(reference, forwardPoint, 0.0, 0.30, "mid-transit");

        reference = manager.update(RuntimeTime::fromSeconds(4.0), navAt(forwardPoint), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        expectReference(reference, home, 0.0, 0.15, "landing back at home");

        reference = manager.update(RuntimeTime::fromSeconds(5.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::WaitDisarm);
        reference = manager.update(RuntimeTime::fromSeconds(6.0), navAt(home), telemetryFor(false, true), true, false);
        EXPECT_EQ(manager.state(), MissionState::Completed);
        EXPECT_FALSE(reference.header.valid);
    }

    // ---- tag_return_turn: Takeoff -> Hold -> Transit(yaw pi) -> Landing(home yaw 0) -> Completed ----
    {
        SCOPED_TRACE("tag_return_turn");
        const MissionDefinition mission = loadMissionDefinition(missionPath("tag_return_turn"));
        MissionManager manager(std::make_unique<ConfigMissionSource>(mission));

        MissionReference reference = manager.update(RuntimeTime::fromSeconds(1.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Takeoff);
        expectReference(reference, cruise, 0.0, 0.30, "takeoff");

        reference = manager.update(RuntimeTime::fromSeconds(2.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Hold);
        expectReference(reference, cruise, 0.0, 0.30, "hold");

        reference = manager.update(RuntimeTime::fromSeconds(3.0), navAt(cruise), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Transit);
        expectReference(reference, forwardPoint, kPi, 0.30, "transit with yaw pi");

        reference = manager.update(RuntimeTime::fromSeconds(4.0), navAt(forwardPoint), telemetryFor(true, false), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::Landing);
        expectReference(reference, home, 0.0, 0.15, "landing home yaw 0");

        reference = manager.update(RuntimeTime::fromSeconds(5.0), navAt(home), telemetryFor(true, true), true, false);
        EXPECT_EQ(manager.phase(), MissionPhase::WaitDisarm);
        reference = manager.update(RuntimeTime::fromSeconds(6.0), navAt(home), telemetryFor(false, true), true, false);
        EXPECT_EQ(manager.state(), MissionState::Completed);
        EXPECT_FALSE(reference.header.valid);
    }
}

TEST(MissionTaskConfigTest, MigratedTaskSpeedCapsStayWithinLegacyTaskLimits) {
    // 限速不变量：各阶段 maxCommandSpeedMps 不超过旧任务 max_speed_m_s=0.3，landing 为旧 landing_speed=0.15。
    for (const std::string& name : kMigratedTasks) {
        SCOPED_TRACE(name);
        const MissionDefinition mission = loadMissionDefinition(missionPath(name));
        ASSERT_TRUE(mission.task.has_value());
        const MissionTaskPack& pack = *mission.task;
        EXPECT_LE(mission.takeoffSpeedMps, 0.30 + 1.0e-12);
        EXPECT_LE(mission.transitSpeedMps, 0.30 + 1.0e-12);
        EXPECT_DOUBLE_EQ(mission.landingSpeedMps, 0.15);
        EXPECT_LE(pack.landing.flareSpeedMps, mission.landingSpeedMps);
        EXPECT_LE(pack.landing.maxXySpeedMps, mission.landingSpeedMps);
        EXPECT_LE(pack.landing.finalLandHeightM, 0.8);
        EXPECT_GT(pack.limits.stageTimeoutS, 0.0);
    }
}

// ---------------------------------------------------------------------------
// --mission / ConfigLoader 覆盖行为
// ---------------------------------------------------------------------------

TEST(MissionTaskConfigTest, MissionOverrideReplacesConfigMissionFile) {
    const std::filesystem::path configPath = onboardRoot() / "config/runtime/simulation.yaml";
    const std::filesystem::path overridePath = missionPath("tag_takeoff_land");
    ASSERT_TRUE(std::filesystem::exists(configPath));
    ASSERT_TRUE(std::filesystem::exists(overridePath));

    config::ApplicationConfig baseline =
        config::loadApplicationConfig(configPath, config::ApplicationMode::Simulation);
    EXPECT_EQ(baseline.missionFile, missionPath("hover").lexically_normal().string());

    config::ApplicationConfig overridden =
        config::loadApplicationConfig(configPath, config::ApplicationMode::Simulation, overridePath);
    EXPECT_EQ(overridden.missionFile, overridePath.lexically_normal().string());
    EXPECT_EQ(overridden.missionSource, config::MissionSourceKind::Config);
    // 其它字段不受覆盖影响（mode/输出授权/标定）
    EXPECT_EQ(overridden.mode, config::ApplicationMode::Simulation);
    EXPECT_EQ(overridden.output.authorization, config::OutputAuthorization::SimulationOnly);
    EXPECT_EQ(overridden.configPath, baseline.configPath);
    EXPECT_EQ(overridden.calibrationFile, baseline.calibrationFile);

    bool hasMission = false;
    const MissionDefinition mission = app::loadConfiguredMission(overridden, hasMission);
    EXPECT_TRUE(hasMission);
    EXPECT_EQ(mission.name, "tag_takeoff_land");
    ASSERT_TRUE(mission.task.has_value());

    // 连续加载两次，第二次不继承第一次的覆盖。
    const config::ApplicationConfig restored =
        config::loadApplicationConfig(configPath, config::ApplicationMode::Simulation);
    EXPECT_EQ(restored.missionFile, missionPath("hover").lexically_normal().string());
}

TEST(MissionTaskConfigTest, MissionOverrideSatisfiesMissingMissionFileAndRejectsDock) {
    const std::filesystem::path simulationYaml = onboardRoot() / "config/runtime/simulation.yaml";
    const std::string original = readText(simulationYaml);
    ASSERT_FALSE(original.empty());
    const std::string calibrationLine = "calibration_file: ../calibration/tof_cad_reference.yaml";
    ASSERT_NE(original.find(calibrationLine), std::string::npos);
    std::string absoluteCalibration = replaceOnce(
        original, calibrationLine,
        "calibration_file: " + (onboardRoot() / "config/calibration/tof_cad_reference.yaml").lexically_normal().string());
    ASSERT_FALSE(absoluteCalibration.empty());

    // 1) mission_source=config 且 YAML 缺 mission_file：--mission 覆盖可满足必填要求。
    const std::string noMission = replaceOnce(absoluteCalibration, "mission_file: ../missions/hover.yaml\n", "");
    ASSERT_FALSE(noMission.empty());
    TempFile missingMissionFile("no_mission.yaml", noMission);
    {
        try {
            (void)config::loadApplicationConfig(missingMissionFile.path(), config::ApplicationMode::Simulation);
            FAIL() << "missing mission_file without --mission override must be rejected";
        } catch (const config::ConfigError& error) {
            EXPECT_NE(std::string(error.what()).find("mission_file"), std::string::npos) << error.what();
        }
    }
    {
        const config::ApplicationConfig config = config::loadApplicationConfig(
            missingMissionFile.path(), config::ApplicationMode::Simulation, missionPath("tag_forward_land"));
        EXPECT_EQ(config.missionFile, missionPath("tag_forward_land").lexically_normal().string());
        bool hasMission = false;
        const MissionDefinition mission = app::loadConfiguredMission(config, hasMission);
        EXPECT_TRUE(hasMission);
        EXPECT_EQ(mission.name, "tag_forward_land");
    }

    // 2) mission_source=dock 不消费 mission_file：--mission 必须显式报错而不是静默忽略。
    const std::string dockYaml = replaceOnce(absoluteCalibration, "mission_source: config", "mission_source: dock");
    ASSERT_FALSE(dockYaml.empty());
    TempFile dockFile("dock.yaml", dockYaml);
    {
        try {
            (void)config::loadApplicationConfig(dockFile.path(), config::ApplicationMode::Simulation,
                                                missionPath("tag_takeoff_land"));
            FAIL() << "--mission with mission_source=dock must be rejected";
        } catch (const config::ConfigError& error) {
            const std::string message = error.what();
            EXPECT_NE(message.find("mission_source"), std::string::npos) << message;
            EXPECT_NE(message.find("dock"), std::string::npos) << message;
        }
    }
    {
        const config::ApplicationConfig dock = config::loadApplicationConfig(dockFile.path(), config::ApplicationMode::Simulation);
        EXPECT_EQ(dock.missionSource, config::MissionSourceKind::Dock);
    }

    // 3) 缺失/无效 mission 文件由 MissionLoader 报错（ConfigLoader 不检查存在性）。
    {
        const std::filesystem::path missing = std::filesystem::temp_directory_path() /
                                              "bb_mission_override_does_not_exist_9417.yaml";
        std::error_code error;
        std::filesystem::remove(missing, error);
        const config::ApplicationConfig config =
            config::loadApplicationConfig(simulationYaml, config::ApplicationMode::Simulation, missing);
        EXPECT_EQ(config.missionFile, missing.lexically_normal().string());
        bool hasMission = false;
        EXPECT_THROW(app::loadConfiguredMission(config, hasMission), MissionConfigError);
    }
}

TEST(MissionTaskConfigTest, CommandLineMissionOptionParsingAndOverrideApplication) {
    const std::filesystem::path config = onboardRoot() / "config/runtime/simulation.yaml";
    const std::filesystem::path mission = missionPath("tag_return_turn");
    {
        const app::CommandLineParseResult parsed = app::parseCoreCommandLine(
            {"--mode", "simulation", "--config", config.string(), "--mission", mission.string()});
        ASSERT_TRUE(parsed.ok) << parsed.error;
        EXPECT_EQ(parsed.options.missionPath, mission.lexically_normal().string());
        const config::ApplicationConfig loaded =
            config::loadApplicationConfig(parsed.options.configPath, parsed.options.mode, parsed.options.missionPath);
        EXPECT_EQ(loaded.missionFile, mission.lexically_normal().string());
    }
    {
        // 不传 --mission 时保留 YAML 默认值。
        const app::CommandLineParseResult parsed = app::parseCoreCommandLine(
            {"--mode", "simulation", "--config", config.string()});
        ASSERT_TRUE(parsed.ok) << parsed.error;
        EXPECT_TRUE(parsed.options.missionPath.empty());
        const auto loaded = config::loadApplicationConfig(parsed.options.configPath, parsed.options.mode,
                                                         parsed.options.missionPath);
        EXPECT_EQ(loaded.missionFile, missionPath("hover").lexically_normal().string());
    }
    // --mission 适用于 onboard/replay 模式参数解析（映射到 config.missionFile；dock 在 ConfigLoader 拒绝）。
    for (const char* mode : {"onboard", "replay"}) {
        const app::CommandLineParseResult parsed = app::parseCoreCommandLine(
            {"--mode", mode, "--config", "/tmp/bb_cfg.yaml", "--mission", "/tmp/bb_mission.yaml"});
        ASSERT_TRUE(parsed.ok) << parsed.error;
        EXPECT_EQ(parsed.options.missionPath, "/tmp/bb_mission.yaml");
    }
    // 错误路径
    const app::CommandLineParseResult missingValue =
        app::parseCoreCommandLine({"--mode", "simulation", "--config", "/tmp/c.yaml", "--mission"});
    EXPECT_FALSE(missingValue.ok);
    EXPECT_NE(missingValue.error.find("--mission"), std::string::npos);
    const app::CommandLineParseResult emptyValue =
        app::parseCoreCommandLine({"--mode", "simulation", "--config", "/tmp/c.yaml", "--mission", ""});
    EXPECT_FALSE(emptyValue.ok);
    EXPECT_NE(emptyValue.error.find("--mission"), std::string::npos);
    const app::CommandLineParseResult duplicate =
        app::parseCoreCommandLine({"--mode", "simulation", "--config", "/tmp/c.yaml", "--mission", "/tmp/a.yaml",
                                   "--mission", "/tmp/b.yaml"});
    EXPECT_FALSE(duplicate.ok);
    EXPECT_NE(duplicate.error.find("--mission"), std::string::npos);
    // --help 文本必须说明 --mission
    EXPECT_NE(app::coreUsageText("bb_core").find("--mission"), std::string::npos);
    EXPECT_NE(app::coreUsageText("bb_core_sim").find("--mission"), std::string::npos);
}

}  // namespace
