#include "mission/MissionLoader.hpp"

#include <yaml-cpp/yaml.h>

#include "navigation/trajectory/RoutePlan.hpp"

#include <fstream>
#include <memory>
#include <sstream>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <exception>
#include <set>
#include <string>
#include <utility>

namespace boomBirds {
namespace {

const std::set<std::string> kRootKeys = {
    "schema",          "name",              "home_position_enu_m", "home_yaw_enu_rad",
    "position_tolerance_m", "speed_tolerance_mps", "takeoff_speed_mps", "transit_speed_mps",
    "landing_speed_mps", "px4_sim_landing_speed_mps", "land_at_end",       "waypoints",           "task",
};

const std::set<std::string> kWaypointKeys = {
    "position_enu_m", "yaw_enu_rad", "hold_time_s",
};

// 可选 task 段（旧 flight_tasks/*.yaml 任务包迁移）。键集合严格封闭：未知/重复/缺失键均报错。
const std::set<std::string> kTaskKeys = {"kind", "source", "limits", "tag", "landing", "steps"};
const std::set<std::string> kTaskLimitKeys = {
    "max_accel_m_s2", "max_yaw_rate_rad_s", "max_yaw_accel_rad_s2", "yaw_tolerance_rad",
    "settle_s", "stage_timeout_s", "max_radius_m", "ceiling_margin_m", "continuous_final_descent",
};
const std::set<std::string> kTaskTagKeys = {
    "timeout_s", "acquire_timeout_s", "loss_timeout_s", "align_m", "align_s",
    "max_correction_m", "max_ground_error_m",
};
const std::set<std::string> kTaskLandingKeys = {
    "max_xy_speed_mps", "flare_height_m", "flare_speed_mps",
    "final_land_height_m", "final_land_confirm_s", "final_land_timeout_s",
};

[[noreturn]] void fail(const std::string& file, const std::string& key, const std::string& message) {
    throw MissionConfigError(file + ": " + key + ": " + message);
}

[[nodiscard]] std::string joinPath(const std::string& prefix, const std::string& key) {
    return prefix.empty() ? key : prefix + "." + key;
}

[[nodiscard]] std::string trim(std::string value) {
    const auto notSpace = [](unsigned char character) { return std::isspace(character) == 0; };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
    value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
    return value;
}

[[nodiscard]] std::string lower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return value;
}

void validateKeys(const YAML::Node& map, const std::string& prefix,
                  const std::set<std::string>& allowed, const std::string& file) {
    std::set<std::string> seen;
    for (auto it = map.begin(); it != map.end(); ++it) {
        std::string key;
        try {
            key = it->first.as<std::string>();
        } catch (const YAML::Exception&) {
            fail(file, prefix.empty() ? "<key>" : prefix, "mapping key must be a string");
        }
        const std::string path = joinPath(prefix, key.empty() ? "<empty>" : key);
        if (!seen.insert(key).second) {
            fail(file, path, "duplicate key");
        }
        if (allowed.find(key) == allowed.end()) {
            fail(file, path, "unknown key");
        }
    }
}

[[nodiscard]] YAML::Node requireKey(const YAML::Node& map, const std::string& key,
                                    const std::string& prefix, const std::string& file) {
    const std::string path = joinPath(prefix, key);
    const YAML::Node node = map[key];
    if (!node || node.IsNull()) {
        fail(file, path, "missing required key");
    }
    return node;
}

[[nodiscard]] double parseFinite(const YAML::Node& node, const std::string& path,
                                 const std::string& file) {
    if (!node.IsScalar()) {
        fail(file, path, "expected a finite number");
    }
    double value = 0.0;
    try {
        value = node.as<double>();
    } catch (const YAML::Exception& error) {
        fail(file, path, std::string("expected a number (") + error.what() + ")");
    }
    if (!std::isfinite(value)) {
        fail(file, path, "must be finite");
    }
    return value;
}

[[nodiscard]] double parsePositive(const YAML::Node& node, const std::string& path,
                                   const std::string& file) {
    const double value = parseFinite(node, path, file);
    if (!(value > 0.0)) {
        fail(file, path, "must be greater than 0");
    }
    return value;
}

[[nodiscard]] double parseNonNegative(const YAML::Node& node, const std::string& path,
                                      const std::string& file) {
    const double value = parseFinite(node, path, file);
    if (!(value >= 0.0)) {
        fail(file, path, "must be greater than or equal to 0");
    }
    return value;
}

[[nodiscard]] long long parseInteger(const YAML::Node& node, const std::string& path,
                                     const std::string& file) {
    if (!node.IsScalar()) {
        fail(file, path, "expected integer 1");
    }
    try {
        return node.as<long long>();
    } catch (const YAML::Exception& error) {
        fail(file, path, std::string("expected integer 1 (") + error.what() + ")");
    }
}

[[nodiscard]] bool parseBoolean(const YAML::Node& node, const std::string& path,
                                const std::string& file) {
    if (!node.IsScalar()) {
        fail(file, path, "expected a boolean (true/false)");
    }
    std::string scalar;
    try {
        scalar = lower(trim(node.as<std::string>()));
    } catch (const YAML::Exception&) {
        fail(file, path, "expected a boolean (true/false)");
    }
    if (scalar == "true" || scalar == "yes" || scalar == "on") {
        return true;
    }
    if (scalar == "false" || scalar == "no" || scalar == "off") {
        return false;
    }
    fail(file, path, "expected a boolean (true/false), got '" + scalar + "'");
}

[[nodiscard]] std::string parseName(const YAML::Node& node, const std::string& path,
                                    const std::string& file) {
    if (!node.IsScalar()) {
        fail(file, path, "expected a non-empty string");
    }
    std::string value;
    try {
        value = node.as<std::string>();
    } catch (const YAML::Exception& error) {
        fail(file, path, std::string("expected a string (") + error.what() + ")");
    }
    value = trim(std::move(value));
    if (value.empty()) {
        fail(file, path, "must not be empty");
    }
    return value;
}

[[nodiscard]] Vec3 parseVec3(const YAML::Node& node, const std::string& path,
                             const std::string& file) {
    if (!node.IsSequence()) {
        fail(file, path, "expected a sequence of 3 finite numbers");
    }
    if (node.size() != 3) {
        fail(file, path, "expected exactly 3 finite numbers");
    }
    const double x = parseFinite(node[0], path + "[0]", file);
    const double y = parseFinite(node[1], path + "[1]", file);
    const double z = parseFinite(node[2], path + "[2]", file);
    return Vec3{x, y, z};
}

/// 读取旧任务包字段的共用严格正数解析：错误键前缀固定为 task.*，便于与旧 YAML 字段对照。
[[nodiscard]] double requirePositiveKey(const YAML::Node& map, const std::string& prefix,
                                        const char* key, const std::string& file) {
    const std::string path = prefix + "." + key;
    return parsePositive(requireKey(map, key, prefix, file), path, file);
}

/// 解析 mission YAML 的可选 task 段（旧 flight_tasks/*.yaml 迁移载荷）并做跨字段一致性校验。
/// 校验规则忠实移植旧 loadTask：全部包线/标签/末段参数必须有限且 > 0；flare_height < height_m、
/// flare_speed <= landing_speed_mps、tag_align_m < max_tag_correction_m、yaw_tolerance < pi、
/// final_land_height_m < flare_height_m；steps 末尾必须恰为 {"action":"land"}；hold/move/turn/waypoint
/// 字段集合精确匹配且 move/waypoint 半径 < max_radius_m。另做新旧映射一致性校验：
/// 任务包航点必须都在 height_m 高度层（相对 home），避免 waypoints 与 task.steps 静默漂移。
[[nodiscard]] MissionTaskPack parseTaskPack(const YAML::Node& node, const std::string& file,
                                            const Vec3& homePosition, const std::vector<Waypoint>& waypoints,
                                            double landingSpeedMps) {
    const std::string prefix = "task";
    if (!node.IsMap()) {
        fail(file, prefix, "expected a mapping");
    }
    validateKeys(node, prefix, kTaskKeys, file);

    MissionTaskPack pack;
    pack.kind = parseName(requireKey(node, "kind", prefix, file), prefix + ".kind", file);
    if (pack.kind != "tag_landing") {
        fail(file, prefix + ".kind",
             "unsupported task kind '" + pack.kind + "' (expected 'tag_landing')");
    }
    pack.source = parseName(requireKey(node, "source", prefix, file), prefix + ".source", file);

    const std::string limitsPrefix = prefix + ".limits";
    const YAML::Node limits = requireKey(node, "limits", prefix, file);
    if (!limits.IsMap()) {
        fail(file, limitsPrefix, "expected a mapping");
    }
    validateKeys(limits, limitsPrefix, kTaskLimitKeys, file);
    TaskLimits& parsedLimits = pack.limits;
    parsedLimits.maxAccelerationMps2 = requirePositiveKey(limits, limitsPrefix, "max_accel_m_s2", file);
    parsedLimits.maxYawRateRadps = requirePositiveKey(limits, limitsPrefix, "max_yaw_rate_rad_s", file);
    parsedLimits.maxYawAccelerationRadps2 =
        requirePositiveKey(limits, limitsPrefix, "max_yaw_accel_rad_s2", file);
    parsedLimits.yawToleranceRad = requirePositiveKey(limits, limitsPrefix, "yaw_tolerance_rad", file);
    parsedLimits.settleS = requirePositiveKey(limits, limitsPrefix, "settle_s", file);
    parsedLimits.stageTimeoutS = requirePositiveKey(limits, limitsPrefix, "stage_timeout_s", file);
    parsedLimits.maxRadiusM = requirePositiveKey(limits, limitsPrefix, "max_radius_m", file);
    parsedLimits.ceilingMarginM = requirePositiveKey(limits, limitsPrefix, "ceiling_margin_m", file);
    const YAML::Node continuous = limits["continuous_final_descent"];
    parsedLimits.continuousFinalDescent =
        (continuous && !continuous.IsNull())
            ? parseBoolean(continuous, limitsPrefix + ".continuous_final_descent", file)
            : false;

    const std::string tagPrefix = prefix + ".tag";
    const YAML::Node tag = requireKey(node, "tag", prefix, file);
    if (!tag.IsMap()) {
        fail(file, tagPrefix, "expected a mapping");
    }
    validateKeys(tag, tagPrefix, kTaskTagKeys, file);
    TagLandingParameters& parsedTag = pack.tag;
    parsedTag.timeoutS = requirePositiveKey(tag, tagPrefix, "timeout_s", file);
    parsedTag.acquireTimeoutS = requirePositiveKey(tag, tagPrefix, "acquire_timeout_s", file);
    parsedTag.lossTimeoutS = requirePositiveKey(tag, tagPrefix, "loss_timeout_s", file);
    parsedTag.alignM = requirePositiveKey(tag, tagPrefix, "align_m", file);
    parsedTag.alignS = requirePositiveKey(tag, tagPrefix, "align_s", file);
    parsedTag.maxCorrectionM = requirePositiveKey(tag, tagPrefix, "max_correction_m", file);
    parsedTag.maxGroundErrorM = requirePositiveKey(tag, tagPrefix, "max_ground_error_m", file);

    const std::string landingPrefix = prefix + ".landing";
    const YAML::Node landing = requireKey(node, "landing", prefix, file);
    if (!landing.IsMap()) {
        fail(file, landingPrefix, "expected a mapping");
    }
    validateKeys(landing, landingPrefix, kTaskLandingKeys, file);
    TaskLandingParameters& parsedLanding = pack.landing;
    parsedLanding.maxXySpeedMps = requirePositiveKey(landing, landingPrefix, "max_xy_speed_mps", file);
    parsedLanding.flareHeightM = requirePositiveKey(landing, landingPrefix, "flare_height_m", file);
    parsedLanding.flareSpeedMps = requirePositiveKey(landing, landingPrefix, "flare_speed_mps", file);
    parsedLanding.finalLandHeightM =
        requirePositiveKey(landing, landingPrefix, "final_land_height_m", file);
    parsedLanding.finalLandConfirmS =
        requirePositiveKey(landing, landingPrefix, "final_land_confirm_s", file);
    parsedLanding.finalLandTimeoutS =
        requirePositiveKey(landing, landingPrefix, "final_land_timeout_s", file);

    // steps：与旧 loadTask 相同，最后一步必须是恰好 {"action":"land"}；其余动作字段集合精确。
    const std::string stepsPrefix = prefix + ".steps";
    const YAML::Node steps = requireKey(node, "steps", prefix, file);
    if (!steps.IsSequence()) {
        fail(file, stepsPrefix, "expected a sequence of steps");
    }
    if (steps.size() == 0) {
        fail(file, stepsPrefix, "must contain at least one step");
    }
    const std::size_t lastIndex = steps.size() - 1;
    pack.steps.reserve(steps.size());
    for (std::size_t index = 0; index < steps.size(); ++index) {
        const std::string stepPrefix = stepsPrefix + "[" + std::to_string(index) + "]";
        const YAML::Node step = steps[index];
        if (!step || step.IsNull() || !step.IsMap()) {
            fail(file, stepPrefix, "expected a mapping");
        }
        const std::string action =
            parseName(requireKey(step, "action", stepPrefix, file), stepPrefix + ".action", file);
        MissionStep parsed;
        if (action == "land") {
            validateKeys(step, stepPrefix, {"action"}, file);
            if (index != lastIndex) {
                fail(file, stepPrefix + ".action",
                     "land action is only allowed as the final step");
            }
            parsed.action = MissionStepAction::Land;
        } else if (index == lastIndex) {
            fail(file, stepPrefix + ".action",
                 "final step must be exactly {\"action\": \"land\"}");
        } else if (action == "hold") {
            validateKeys(step, stepPrefix, {"action", "duration_s", "require_tag"}, file);
            parsed.action = MissionStepAction::Hold;
            parsed.durationS = parseNonNegative(requireKey(step, "duration_s", stepPrefix, file),
                                                stepPrefix + ".duration_s", file);
            parsed.requireTag =
                parseBoolean(requireKey(step, "require_tag", stepPrefix, file),
                             stepPrefix + ".require_tag", file);
        } else if (action == "move") {
            validateKeys(step, stepPrefix, {"action", "forward_m"}, file);
            parsed.action = MissionStepAction::Move;
            parsed.forwardM = parseFinite(requireKey(step, "forward_m", stepPrefix, file),
                                          stepPrefix + ".forward_m", file);
            if (!(std::fabs(parsed.forwardM) < parsedLimits.maxRadiusM)) {
                fail(file, stepPrefix + ".forward_m",
                     "abs(forward_m) must be less than task.limits.max_radius_m");
            }
        } else if (action == "turn") {
            validateKeys(step, stepPrefix, {"action", "yaw_deg"}, file);
            parsed.action = MissionStepAction::Turn;
            parsed.yawDeg = parseFinite(requireKey(step, "yaw_deg", stepPrefix, file),
                                        stepPrefix + ".yaw_deg", file);
        } else if (action == "waypoint") {
            validateKeys(step, stepPrefix, {"action", "forward_m", "left_m"}, file);
            parsed.action = MissionStepAction::Waypoint;
            parsed.forwardM = parseFinite(requireKey(step, "forward_m", stepPrefix, file),
                                          stepPrefix + ".forward_m", file);
            parsed.leftM = parseFinite(requireKey(step, "left_m", stepPrefix, file),
                                       stepPrefix + ".left_m", file);
            if (!(std::hypot(parsed.forwardM, parsed.leftM) < parsedLimits.maxRadiusM)) {
                fail(file, stepPrefix,
                     "hypot(forward_m, left_m) must be less than task.limits.max_radius_m");
            }
        } else {
            fail(file, stepPrefix + ".action",
                 "unknown action '" + action + "' (expected hold|move|turn|waypoint|land)");
        }
        pack.steps.push_back(parsed);
    }

    // 新旧映射一致性校验：height_m 映射为首航点相对 home 的 z；所有航点必须在同一高度层。
    const double cruiseHeightM = waypoints.front().positionEnuM.z() - homePosition.z();
    if (!(cruiseHeightM > 0.0)) {
        fail(file, "waypoints[0].position_enu_m",
             "task pack requires the first waypoint above home (height_m > 0)");
    }
    for (std::size_t index = 0; index < waypoints.size(); ++index) {
        const double expectedZ = homePosition.z() + cruiseHeightM;
        if (std::fabs(waypoints[index].positionEnuM.z() - expectedZ) > 1.0e-9) {
            fail(file, "waypoints[" + std::to_string(index) + "].position_enu_m",
                 "task pack waypoints must all stay at height_m above home");
        }
    }

    // 边界关系与旧 loadTask 一致（错误定位到新任务包字段）。
    if (!(parsedLanding.flareHeightM < cruiseHeightM)) {
        fail(file, landingPrefix + ".flare_height_m",
             "must be less than height_m (first waypoint height above home)");
    }
    if (parsedLanding.flareSpeedMps > landingSpeedMps) {
        fail(file, landingPrefix + ".flare_speed_mps",
             "must not exceed landing_speed_mps");
    }
    if (!(parsedTag.alignM < parsedTag.maxCorrectionM)) {
        fail(file, tagPrefix + ".align_m", "must be less than task.tag.max_correction_m");
    }
    if (!(parsedLimits.yawToleranceRad < kPi)) {
        fail(file, limitsPrefix + ".yaw_tolerance_rad", "must be less than pi");
    }
    if (!(parsedLanding.finalLandHeightM < parsedLanding.flareHeightM)) {
        fail(file, landingPrefix + ".final_land_height_m",
             "must be less than task.landing.flare_height_m");
    }
    return pack;
}

[[nodiscard]] MissionDefinition parseMissionFile(const std::filesystem::path& path) {
    const std::string file = path.string();
    YAML::Node root;
    try {
        root = YAML::LoadFile(file);
    } catch (const YAML::Exception& error) {
        throw MissionConfigError(file + ": <file>: failed to load mission YAML: " + error.what());
    } catch (const std::exception& error) {
        throw MissionConfigError(file + ": <file>: failed to load mission YAML: " + error.what());
    }
    if (!root || root.IsNull()) {
        fail(file, "<root>", "document is empty; expected a mapping");
    }
    if (!root.IsMap()) {
        fail(file, "<root>", "expected a mapping at document root");
    }
    validateKeys(root, "", kRootKeys, file);

    const long long schema = parseInteger(requireKey(root, "schema", "", file), "schema", file);
    if (schema != 1) {
        fail(file, "schema", "unsupported schema version " + std::to_string(schema) + " (expected 1)");
    }

    MissionDefinition definition;
    definition.name = parseName(requireKey(root, "name", "", file), "name", file);
    definition.homePositionEnuM =
        parseVec3(requireKey(root, "home_position_enu_m", "", file), "home_position_enu_m", file);
    definition.homeYawEnuRad =
        parseFinite(requireKey(root, "home_yaw_enu_rad", "", file), "home_yaw_enu_rad", file);
    definition.positionToleranceM = parsePositive(
        requireKey(root, "position_tolerance_m", "", file), "position_tolerance_m", file);
    definition.speedToleranceMps = parsePositive(
        requireKey(root, "speed_tolerance_mps", "", file), "speed_tolerance_mps", file);
    definition.takeoffSpeedMps = parsePositive(
        requireKey(root, "takeoff_speed_mps", "", file), "takeoff_speed_mps", file);
    definition.transitSpeedMps = parsePositive(
        requireKey(root, "transit_speed_mps", "", file), "transit_speed_mps", file);
    definition.landingSpeedMps = parsePositive(
        requireKey(root, "landing_speed_mps", "", file), "landing_speed_mps", file);
    if (root["px4_sim_landing_speed_mps"]) {
        if (root["task"]) {
            fail(file, "px4_sim_landing_speed_mps", "cannot override a task pack landing profile");
        }
        definition.px4SimLandingSpeedMps =
            parsePositive(root["px4_sim_landing_speed_mps"], "px4_sim_landing_speed_mps", file);
    }
    definition.landAtEnd =
        parseBoolean(requireKey(root, "land_at_end", "", file), "land_at_end", file);

    const YAML::Node waypoints = requireKey(root, "waypoints", "", file);
    if (!waypoints.IsSequence()) {
        fail(file, "waypoints", "expected a sequence of waypoints");
    }
    if (waypoints.size() == 0) {
        fail(file, "waypoints", "must contain at least one waypoint");
    }
    definition.waypoints.reserve(waypoints.size());
    for (std::size_t index = 0; index < waypoints.size(); ++index) {
        const std::string prefix = "waypoints[" + std::to_string(index) + "]";
        const YAML::Node node = waypoints[index];
        if (!node || node.IsNull()) {
            fail(file, prefix, "expected a mapping");
        }
        if (!node.IsMap()) {
            fail(file, prefix, "expected a mapping");
        }
        validateKeys(node, prefix, kWaypointKeys, file);
        Waypoint waypoint;
        waypoint.positionEnuM = parseVec3(requireKey(node, "position_enu_m", prefix, file),
                                          prefix + ".position_enu_m", file);
        waypoint.yawEnuRad = parseFinite(requireKey(node, "yaw_enu_rad", prefix, file),
                                         prefix + ".yaw_enu_rad", file);
        waypoint.holdTimeS = parseNonNegative(requireKey(node, "hold_time_s", prefix, file),
                                              prefix + ".hold_time_s", file);
        definition.waypoints.push_back(waypoint);
    }

    // 可选 task 段（旧任务包）：仅当 YAML 显式给出 task 时解析；null 明确拒绝，避免静默忽略。
    const YAML::Node taskNode = root["task"];
    if (taskNode.IsDefined()) {
        if (taskNode.IsNull()) {
            fail(file, "task", "must be a mapping when present (omit the key for pure waypoint missions)");
        }
        definition.task = parseTaskPack(taskNode, file, definition.homePositionEnuM, definition.waypoints,
                                        definition.landingSpeedMps);
    }
    return definition;
}

}  // namespace

namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] navigation::WaypointPlanRouteOptions routeOptionsForTeam(const std::string& team) {
    navigation::WaypointPlanRouteOptions options;
    options.homePositionEnuM = navigation::homeForTeam(team);
    // 27UC 库位朝向：蓝方 135°；红方按 180° 中心对称反向（旧 _approaches 对红方用 angle-180）。
    options.homeYawEnuRad = (team == "blue" ? 135.0 : -45.0) * kPi / 180.0;
    options.landingSpeedMps = 0.25;
    options.positionToleranceM = 0.10;
    options.speedToleranceMps = 0.15;
    options.yawToleranceRad = navigation::kYawArrivalToleranceRad;
    options.returnSpeedMps = navigation::kReturnWaypointSpeedCapMps;
    options.approachDistanceM = 1.25;
    return options;
}

[[nodiscard]] MissionDefinition missionFromRoutePlan(const navigation::RoutePlan& route) {
    MissionDefinition definition;
    definition.name = route.name;
    definition.homePositionEnuM = route.homePositionEnuM;
    definition.homeYawEnuRad = route.homeYawEnuRad;
    definition.positionToleranceM = route.positionToleranceM;
    definition.speedToleranceMps = route.speedToleranceMps;
    definition.takeoffSpeedMps = route.takeoffSpeedMps;
    definition.transitSpeedMps = route.waypoints.empty() ? 0.3 : route.waypoints.front().speedMps;
    definition.landingSpeedMps = route.landingSpeedMps;
    definition.landAtEnd = route.landAtEnd;
    definition.waypoints.reserve(route.waypoints.size());
    for (const navigation::RouteWaypoint& routeWaypoint : route.waypoints) {
        Waypoint waypoint;
        waypoint.positionEnuM = routeWaypoint.positionEnuM;
        // MissionDefinition 的 waypoint.yaw 仅用于状态/兼容；执行以 route 的“可选 yaw”语义为准。
        waypoint.yawEnuRad = routeWaypoint.yawEnuRad.has_value() ? *routeWaypoint.yawEnuRad
                                                                 : route.homeYawEnuRad;
        waypoint.holdTimeS = routeWaypoint.holdTimeS;
        definition.waypoints.push_back(waypoint);
    }
    definition.route = std::make_shared<const navigation::RoutePlan>(route);
    return definition;
}

/// 旧 27UC mission.json / boom-birds.route.v1 JSON → 可执行路线任务。
/// 仅迁移 waypoints 制导；fault/gap/obstacle 等仿真专用注入与 moving/crossing/manual 明确拒绝。
[[nodiscard]] MissionDefinition loadRouteJsonMission(const std::filesystem::path& path) {
    const std::string file = path.string();
    try {
        std::ifstream stream(path, std::ios::binary);
        if (!stream) {
            throw MissionConfigError(file + ": cannot open mission file");
        }
        std::ostringstream buffer;
        buffer << stream.rdbuf();
        const std::string text = buffer.str();
        if (text.size() > 1024 * 1024) {
            throw MissionConfigError(file + ": mission JSON exceeds 1 MiB");
        }
        navigation::RoutePlan route;
        if (text.find("boom-birds.route.v1") != std::string::npos) {
            const navigation::RouteTask task = navigation::parseRoutePackageJson(text);
            if (task.guidance != navigation::RouteGuidanceMode::Waypoints) {
                throw MissionConfigError(file +
                                         ": guidance mode is not migrated for route execution (only waypoints)");
            }
            navigation::WaypointPlan plan;
            plan.name = task.name;
            plan.points = task.points;
            plan.team = task.team;
            plan.tmfSize = task.tmfSize;
            plan.radarBoard = task.radarBoard;
            // route.v1 无 fault/gap 字段；旧 WaypointPlan 校验要求 gap∈[0.25,6]（fault=0 时不消费），
            // 填合法未使用值以复用同一转换（fault 保持 0）。
            plan.faultIndex = 0;
            plan.gapS = 0.25;
            route = navigation::routePlanFromWaypointPlan(plan, routeOptionsForTeam(task.team));
        } else {
            const navigation::WaypointPlan plan = navigation::parseWaypointPlanJson(text);
            if (plan.faultIndex != 0 || plan.obstacle) {
                throw MissionConfigError(
                    file + ": fault-injection/obstacle route-plan features are simulation-only and not supported by "
                           "the C++ route executor");
            }
            route = navigation::routePlanFromWaypointPlan(plan, routeOptionsForTeam(plan.team));
        }
        return missionFromRoutePlan(route);
    } catch (const MissionConfigError&) {
        throw;
    } catch (const std::exception& error) {
        throw MissionConfigError(file + ": route plan: " + error.what());
    }
}

}  // namespace

MissionDefinition loadMissionDefinition(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    if (extension == ".json") {
        return loadRouteJsonMission(path);
    }
    return parseMissionFile(path);
}

}  // namespace boomBirds
