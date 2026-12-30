#include "config/ConfigLoader.hpp"

#include <yaml-cpp/yaml.h>

#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>

#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"

namespace boomBirds::config {
namespace {

using Path = std::filesystem::path;

constexpr long long kMaxDurationMs = 3'600'000;
constexpr long long kMaxUint32 = static_cast<long long>(std::numeric_limits<std::uint32_t>::max());

[[noreturn]] void fail(const Path& file, std::string_view key, const std::string& detail) {
    throw ConfigError("config error [file=" + file.string() + "] [key=" + std::string(key) + "]: " + detail);
}

std::string joinKey(std::string_view prefix, std::string_view key) {
    if (prefix.empty()) {
        return std::string(key);
    }
    return std::string(prefix) + "." + std::string(key);
}

std::string indexKey(std::string_view key, std::size_t index) {
    return std::string(key) + "[" + std::to_string(index) + "]";
}

std::string_view trimView(std::string_view value) {
    constexpr std::string_view kWhitespace = " \t\r\n";
    const auto first = value.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(kWhitespace);
    return value.substr(first, last - first + 1);
}

Path normalizeAbsolute(const Path& path) {
    std::error_code error;
    Path absolute = std::filesystem::absolute(path, error);
    if (error) {
        absolute = path;
    }
    return absolute.lexically_normal();
}

Path resolveFromConfigDir(const Path& configDir, const std::string& raw) {
    const Path value(raw);
    if (value.is_absolute()) {
        return value.lexically_normal();
    }
    return (configDir / value).lexically_normal();
}

YAML::Node loadYamlFile(const Path& file) {
    std::error_code error;
    if (!std::filesystem::is_regular_file(file, error)) {
        fail(file, "<root>", "file does not exist or is not a regular file");
    }
    try {
        return YAML::LoadFile(file.string());
    } catch (const YAML::Exception& exception) {
        fail(file, "<root>", std::string("failed to parse YAML: ") + exception.what());
    }
}

void requireRootMapping(const YAML::Node& root, const Path& file) {
    if (!root.IsMap()) {
        fail(file, "<root>", "expected the document root to be a mapping");
    }
}

void checkKeys(const YAML::Node& map, const Path& file, std::string_view prefix,
               std::initializer_list<std::string_view> allowed) {
    std::set<std::string> seen;
    for (const auto& entry : map) {
        if (!entry.first.IsScalar()) {
            fail(file, prefix.empty() ? std::string("<root>") : std::string(prefix), "mapping keys must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            fail(file, joinKey(prefix, key), "duplicate key");
        }
        bool known = false;
        for (const std::string_view candidate : allowed) {
            if (candidate == std::string_view(key)) {
                known = true;
                break;
            }
        }
        if (!known) {
            std::string allowedText;
            for (const std::string_view candidate : allowed) {
                if (!allowedText.empty()) {
                    allowedText += ", ";
                }
                allowedText += candidate;
            }
            fail(file, joinKey(prefix, key), "unknown key (allowed keys: " + allowedText + ")");
        }
    }
}

YAML::Node requireKey(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const YAML::Node node = map[std::string(key)];
    if (!node.IsDefined()) {
        fail(file, joinKey(prefix, key), "missing required key");
    }
    return node;
}

YAML::Node optionalKey(const YAML::Node& map, std::string_view key) {
    return map[std::string(key)];
}

std::string readScalarString(const YAML::Node& node, const Path& file, const std::string& key) {
    if (!node.IsDefined() || !node.IsScalar()) {
        fail(file, key, "expected a string scalar");
    }
    return node.Scalar();
}

bool readBool(const YAML::Node& node, const Path& file, const std::string& key) {
    const std::string raw = readScalarString(node, file, key);
    if (raw == "true") {
        return true;
    }
    if (raw == "false") {
        return false;
    }
    fail(file, key, "expected boolean 'true' or 'false', got '" + raw + "'");
}

long long readInteger(const YAML::Node& node, const Path& file, const std::string& key) {
    const std::string raw = readScalarString(node, file, key);
    long long value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (result.ec != std::errc{} || result.ptr != end) {
        fail(file, key, "expected an integer, got '" + raw + "'");
    }
    return value;
}

double readFiniteDouble(const YAML::Node& node, const Path& file, const std::string& key) {
    const std::string raw = readScalarString(node, file, key);
    double value = 0.0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, std::chars_format::general);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) {
        fail(file, key, "expected a finite number, got '" + raw + "'");
    }
    return value;
}

std::string formatDouble(double value) {
    std::ostringstream stream;
    stream << value;
    return stream.str();
}

std::string doubleRangeText(double minValue, bool minInclusive, double maxValue, bool maxInclusive) {
    return std::string(minInclusive ? "[" : "(") + formatDouble(minValue) + ", " + formatDouble(maxValue) +
           (maxInclusive ? "]" : ")");
}

double readDoubleRange(const YAML::Node& node, const Path& file, const std::string& key, double minValue,
                       bool minInclusive, double maxValue, bool maxInclusive) {
    const double value = readFiniteDouble(node, file, key);
    const bool tooSmall = minInclusive ? value < minValue : value <= minValue;
    const bool tooLarge = maxInclusive ? value > maxValue : value >= maxValue;
    if (tooSmall || tooLarge) {
        fail(file, key, "value " + formatDouble(value) + " is out of range (expected " +
                            doubleRangeText(minValue, minInclusive, maxValue, maxInclusive) + ")");
    }
    return value;
}

long long readIntegerRange(const YAML::Node& node, const Path& file, const std::string& key, long long minValue,
                           long long maxValue, std::string_view unit = {}) {
    const long long value = readInteger(node, file, key);
    if (value < minValue || value > maxValue) {
        std::string message = "value " + std::to_string(value) + " is out of range (expected [" +
                              std::to_string(minValue) + ", " + std::to_string(maxValue) + "]";
        if (!unit.empty()) {
            message += " " + std::string(unit);
        }
        message += ")";
        fail(file, key, message);
    }
    return value;
}

std::string readChoice(const YAML::Node& node, const Path& file, const std::string& key,
                       std::initializer_list<std::string_view> allowed) {
    const std::string raw = readScalarString(node, file, key);
    for (const std::string_view candidate : allowed) {
        if (candidate == std::string_view(raw)) {
            return raw;
        }
    }
    std::string allowedText;
    for (const std::string_view candidate : allowed) {
        if (!allowedText.empty()) {
            allowedText += ", ";
        }
        allowedText += candidate;
    }
    fail(file, key, "invalid value '" + raw + "' (expected one of: " + allowedText + ")");
}

Vec3 parseVec3(const YAML::Node& node, const Path& file, const std::string& key, bool ranged, double minValue,
               bool minInclusive, double maxValue, bool maxInclusive) {
    if (!node.IsSequence()) {
        fail(file, key, "expected a sequence of 3 finite numbers");
    }
    if (node.size() != 3) {
        fail(file, key, "expected a sequence of 3 finite numbers, got " + std::to_string(node.size()) + " elements");
    }
    Vec3 value;
    for (std::size_t index = 0; index < 3; ++index) {
        const std::string componentKey = indexKey(key, index);
        const double component =
            ranged ? readDoubleRange(node[index], file, componentKey, minValue, minInclusive, maxValue, maxInclusive)
                   : readFiniteDouble(node[index], file, componentKey);
        value[static_cast<Eigen::Index>(index)] = component;
    }
    return value;
}

std::string readStringField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    return readScalarString(requireKey(map, file, prefix, key), file, joinKey(prefix, key));
}

std::string readNonEmptyStringField(const YAML::Node& map, const Path& file, std::string_view prefix,
                                    std::string_view key) {
    const std::string path = joinKey(prefix, key);
    const std::string value = readScalarString(requireKey(map, file, prefix, key), file, path);
    if (trimView(value).empty()) {
        fail(file, path, "must not be empty");
    }
    return value;
}

bool readBoolField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    return readBool(requireKey(map, file, prefix, key), file, joinKey(prefix, key));
}

long long readIntegerRangeField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                                long long minValue, long long maxValue, std::string_view unit = {}) {
    return readIntegerRange(requireKey(map, file, prefix, key), file, joinKey(prefix, key), minValue, maxValue, unit);
}

Duration readDurationField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                           long long minValueMs, long long maxValueMs) {
    return milliseconds(readIntegerRangeField(map, file, prefix, key, minValueMs, maxValueMs, "ms"));
}

double readDoubleRangeField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                            double minValue, bool minInclusive, double maxValue, bool maxInclusive) {
    return readDoubleRange(requireKey(map, file, prefix, key), file, joinKey(prefix, key), minValue, minInclusive,
                           maxValue, maxInclusive);
}

std::string readChoiceField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                            std::initializer_list<std::string_view> allowed) {
    return readChoice(requireKey(map, file, prefix, key), file, joinKey(prefix, key), allowed);
}

Vec3 readVec3FiniteField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const std::string path = joinKey(prefix, key);
    return parseVec3(requireKey(map, file, prefix, key), file, path, false, 0.0, false, 0.0, false);
}

Vec3 readVec3RangeField(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                        double minValue, bool minInclusive, double maxValue, bool maxInclusive) {
    const std::string path = joinKey(prefix, key);
    return parseVec3(requireKey(map, file, prefix, key), file, path, true, minValue, minInclusive, maxValue,
                     maxInclusive);
}

YAML::Node readMappingField(const YAML::Node& parent, const Path& file, std::string_view prefix, std::string_view key,
                            std::initializer_list<std::string_view> allowed) {
    const std::string path = joinKey(prefix, key);
    const YAML::Node node = requireKey(parent, file, prefix, key);
    if (!node.IsMap()) {
        fail(file, path, "expected a mapping");
    }
    checkKeys(node, file, path, allowed);
    return node;
}

void validateSchemaVersion(const YAML::Node& map, const Path& file) {
    const YAML::Node node = requireKey(map, file, "", "schema");
    const long long schema = readInteger(node, file, "schema");
    if (schema != static_cast<long long>(kConfigSchemaVersion)) {
        fail(file, "schema", "unsupported schema version " + std::to_string(schema) + " (expected " +
                                 std::to_string(static_cast<long long>(kConfigSchemaVersion)) + ")");
    }
}

ApplicationMode parseMode(const std::string& raw) {
    if (raw == "onboard") {
        return ApplicationMode::Onboard;
    }
    if (raw == "simulation") {
        return ApplicationMode::Simulation;
    }
    return ApplicationMode::Replay;
}

TmfEncoding parseTmfEncoding(const std::string& raw) {
    if (raw == "slant_mm") {
        return TmfEncoding::SlantMillimeters;
    }
    if (raw == "axial_mm") {
        return TmfEncoding::AxialMillimeters;
    }
    return TmfEncoding::AxialMeters;
}

OutputAuthorization parseAuthorization(const std::string& raw) {
    if (raw == "dry_run") {
        return OutputAuthorization::DryRun;
    }
    if (raw == "simulation_only") {
        return OutputAuthorization::SimulationOnly;
    }
    return OutputAuthorization::RealHardware;
}

MissionSourceKind parseMissionSource(const std::string& raw) {
    if (raw == "config") {
        return MissionSourceKind::Config;
    }
    if (raw == "simulation") {
        return MissionSourceKind::Simulation;
    }
    return MissionSourceKind::Dock;
}

void validateOutputSafetyGates(const ApplicationConfig& config, const Path& configPath, const std::string& label) {
    auto failGate = [&](std::string_view key, std::string detail) {
        fail(configPath, key, label + " authorization requires " + std::move(detail));
    };
    if (!config.output.requirePrestream) {
        failGate("output.require_prestream", "require_prestream: true (2 s zero-velocity prestream)");
    }
    if (!config.output.requireOffboardReadback) {
        failGate("output.require_offboard_readback", "require_offboard_readback: true");
    }
    if (config.output.minPrestream < milliseconds(2000)) {
        failGate("output.min_prestream_ms", "output.min_prestream_ms >= 2000");
    }
    if (!config.algorithm.guard.enabled) {
        failGate("algorithm.guard.enabled",
                 "algorithm.guard.enabled: true (forward TMF guard cannot be disabled)");
    }
    if (config.algorithm.guard.minimumValidZoneRatio < 0.25) {
        failGate("algorithm.guard.minimum_valid_zone_ratio",
                 "algorithm.guard.minimum_valid_zone_ratio >= 0.25");
    }
    // 不允许通过放大超时/有效期让明显过期数据继续被当作新鲜（G-03）。
    const Duration kMaxSafetyWindow = milliseconds(1000);
    if (config.algorithm.timing.telemetryTimeout > kMaxSafetyWindow) {
        failGate("algorithm.timing.telemetry_timeout_ms",
                 "algorithm.timing.telemetry_timeout_ms <= 1000");
    }
    if (config.algorithm.timing.navigationTimeout > kMaxSafetyWindow) {
        failGate("algorithm.timing.navigation_timeout_ms",
                 "algorithm.timing.navigation_timeout_ms <= 1000");
    }
    if (config.algorithm.timing.tmfFreshness > kMaxSafetyWindow) {
        failGate("algorithm.timing.tmf_freshness_ms", "algorithm.timing.tmf_freshness_ms <= 1000");
    }
    if (config.output.maxCommandAge > kMaxSafetyWindow) {
        failGate("output.max_command_age_ms", "output.max_command_age_ms <= 1000");
    }
    if (config.output.maxTelemetryAge > kMaxSafetyWindow) {
        failGate("output.max_telemetry_age_ms", "output.max_telemetry_age_ms <= 1000");
    }
    if (config.output.maxNavigationAge > kMaxSafetyWindow) {
        failGate("output.max_navigation_age_ms", "output.max_navigation_age_ms <= 1000");
    }
    // 不允许把运动/位置/倾角门放大到失去保护意义的范围（G-09）。
    if (config.algorithm.velocity.maxVelocityMps > 5.0) {
        failGate("algorithm.velocity.max_velocity_mps",
                 "algorithm.velocity.max_velocity_mps <= 5.0");
    }
    if (config.algorithm.velocity.maxCommandVelocityMps > 2.0) {
        failGate("algorithm.velocity.max_command_velocity_mps",
                 "algorithm.velocity.max_command_velocity_mps <= 2.0");
    }
    if (config.algorithm.velocity.maxAccelerationMps2 > 5.0) {
        failGate("algorithm.velocity.max_acceleration_mps2",
                 "algorithm.velocity.max_acceleration_mps2 <= 5.0");
    }
    if (config.algorithm.velocity.maxPositionErrorM > 2.0) {
        failGate("algorithm.velocity.max_position_error_m",
                 "algorithm.velocity.max_position_error_m <= 2.0");
    }
    if (config.algorithm.velocity.maxTiltRad > 0.7853981633974483) {
        failGate("algorithm.velocity.max_tilt_rad", "algorithm.velocity.max_tilt_rad <= 45 deg");
    }
}

}  // namespace

OdometryConfig readOdometry(const YAML::Node& sensor, const Path& file) {
    OdometryConfig config;
    if (!sensor["odometry"]) {
        return config;
    }
    constexpr auto prefix = "sensor.odometry";
    const auto node = readMappingField(sensor, file, "sensor", "odometry",
        {"source", "topic", "world_frame", "child_frame", "body_origin_in_imu_m", "body_to_imu_wxyz"});
    const auto source = readChoiceField(node, file, prefix, "source", {"ego_enu", "body_flu", "openvins_imu"});
    config.topic = readNonEmptyStringField(node, file, prefix, "topic");
    config.worldFrame = readNonEmptyStringField(node, file, prefix, "world_frame");
    config.childFrame = readNonEmptyStringField(node, file, prefix, "child_frame");
    if (config.topic.front() != '/' || config.worldFrame == config.childFrame) {
        fail(file, prefix, "expected absolute topic and distinct world/child frames");
    }
    if (source == "openvins_imu") {
        config.source = OdometrySource::OpenVinsImu;
        config.bodyOriginInImuM = readVec3FiniteField(node, file, prefix, "body_origin_in_imu_m");
        const auto q = requireKey(node, file, prefix, "body_to_imu_wxyz");
        constexpr auto key = "sensor.odometry.body_to_imu_wxyz";
        if (!q.IsSequence() || q.size() != 4) {
            fail(file, key, "expected a unit quaternion [w, x, y, z]");
        }
        Quaternion rotation{readFiniteDouble(q[0], file, key), readFiniteDouble(q[1], file, key),
                            readFiniteDouble(q[2], file, key), readFiniteDouble(q[3], file, key)};
        if (std::abs(rotation.norm() - 1.0) > 1e-6) {
            fail(file, key, "expected unit quaternion");
        }
        config.bodyToImu = rotation.normalized();
    } else {
        if (node["body_origin_in_imu_m"] || node["body_to_imu_wxyz"]) {
            fail(file, prefix, "T_I_B applies only to openvins_imu");
        }
        if (source == "body_flu") {
            config.source = OdometrySource::BodyFlu;
        }
    }
    return config;
}

void loadCalibration(ApplicationConfig& config, const std::filesystem::path& path) {
    const Path file = normalizeAbsolute(path);
    YAML::Node root = loadYamlFile(file);
    requireRootMapping(root, file);
    checkKeys(root, file, "", {"schema", "tof_mount"});
    validateSchemaVersion(root, file);

    const YAML::Node tofMount =
        readMappingField(root, file, "", "tof_mount", {"offset_body_flu_m", "version", "provenance"});
    const Vec3 offset = readVec3FiniteField(tofMount, file, "tof_mount", "offset_body_flu_m");
    const std::string version = readNonEmptyStringField(tofMount, file, "tof_mount", "version");
    const std::string provenance = readChoiceField(tofMount, file, "tof_mount", "provenance",
                                                   {"measured", "cad_derived_unverified", "simulation_configured"});

    if (config.mode == ApplicationMode::Onboard && config.output.authorization == OutputAuthorization::RealHardware &&
        provenance != "measured") {
        std::string detail = "provenance '" + provenance +
                             "' is not allowed when mode=onboard and output.authorization=real_hardware; "
                             "measured calibration is required";
        if (!config.configPath.empty()) {
            detail += " (application config: " + config.configPath + ")";
        }
        fail(file, "tof_mount.provenance", detail);
    }

    config.sensor.tofMount.offsetBodyFluM = offset;
    config.sensor.tofMount.calibrationVersion = version;
    config.sensor.tofMount.provenance = provenance;
}

ApplicationConfig loadApplicationConfig(const std::filesystem::path& path, ApplicationMode expectedMode,
                                        const std::filesystem::path& missionOverride) {
    const Path configPath = normalizeAbsolute(path);
    const Path configDir = configPath.parent_path();
    YAML::Node root = loadYamlFile(configPath);
    requireRootMapping(root, configPath);
    checkKeys(root, configPath, "",
              {"schema", "mode", "logging", "sensor", "algorithm", "output", "calibration_file", "mission_source",
               "mission_file", "mavros_namespace", "replay_file", "replay_output_directory"});
    validateSchemaVersion(root, configPath);

    ApplicationConfig config;
    config.configPath = configPath.string();
    config.allowRealOutput = false;  // 仅命令行可授权，不从 YAML 读取。

    const std::string modeRaw =
        readChoiceField(root, configPath, "", "mode", {"onboard", "simulation", "replay"});
    config.mode = parseMode(modeRaw);
    if (config.mode != expectedMode) {
        fail(configPath, "mode", "mode '" + modeRaw + "' does not match expected mode '" +
                                     std::string(toString(expectedMode)) + "'");
    }

    const YAML::Node logging =
        readMappingField(root, configPath, "", "logging",
                         {"directory", "queue_capacity", "level", "console", "flush_timeout_ms"});
    config.logging.directory = readNonEmptyStringField(logging, configPath, "logging", "directory");
    config.logging.queueCapacity = static_cast<std::uint32_t>(
        readIntegerRangeField(logging, configPath, "logging", "queue_capacity", 1, kMaxUint32));
    config.logging.level = readChoiceField(logging, configPath, "logging", "level",
                                           {"trace", "debug", "info", "warn", "error", "critical"});
    config.logging.console = readBoolField(logging, configPath, "logging", "console");
    config.logging.flushTimeout =
        readDurationField(logging, configPath, "logging", "flush_timeout_ms", 1, kMaxDurationMs);

    const YAML::Node sensor = readMappingField(root, configPath, "", "sensor", {"tmf", "cameras", "odometry"});
    config.sensor.odometry = readOdometry(sensor, configPath);
    const YAML::Node tmf = readMappingField(
        sensor, configPath, "sensor", "tmf",
        {"zones_per_side", "encoding", "fov_diagonal_deg", "aspect_ratio", "max_slant_range_m", "max_slant_range_16_m"});
    const long long zonesPerSide =
        readIntegerRangeField(tmf, configPath, "sensor.tmf", "zones_per_side", 1, 255);
    if (zonesPerSide != 16 && zonesPerSide != 32) {
        fail(configPath, "sensor.tmf.zones_per_side",
             "unsupported zones_per_side " + std::to_string(zonesPerSide) + " (expected 16 or 32)");
    }
    config.sensor.tmf.zonesPerSide = static_cast<std::uint8_t>(zonesPerSide);
    config.sensor.tmf.encoding = parseTmfEncoding(readChoiceField(
        tmf, configPath, "sensor.tmf", "encoding", {"slant_mm", "axial_mm", "axial_m"}));
    config.sensor.tmf.fovDiagonalDeg =
        readDoubleRangeField(tmf, configPath, "sensor.tmf", "fov_diagonal_deg", 0.0, false, 180.0, false);
    config.sensor.tmf.aspectRatio =
        readDoubleRangeField(tmf, configPath, "sensor.tmf", "aspect_ratio", 0.0, false, 10.0, true);
    config.sensor.tmf.maxSlantRangeM =
        readDoubleRangeField(tmf, configPath, "sensor.tmf", "max_slant_range_m", 0.0, false, 20.0, true);
    config.sensor.tmf.maxSlantRange16M =
        readDoubleRangeField(tmf, configPath, "sensor.tmf", "max_slant_range_16_m", 0.0, false, 20.0, true);

    const YAML::Node cameras = readMappingField(
        sensor, configPath, "sensor", "cameras",
        {"enabled", "front_topic", "down_topic", "tmf_topic", "capture_width", "capture_height", "capture_rate_hz",
         "device_path", "calibration_file", "frame_id"});
    config.sensor.cameras.enabled = readBoolField(cameras, configPath, "sensor.cameras", "enabled");
    config.sensor.cameras.frontTopic =
        readNonEmptyStringField(cameras, configPath, "sensor.cameras", "front_topic");
    config.sensor.cameras.downTopic =
        readNonEmptyStringField(cameras, configPath, "sensor.cameras", "down_topic");
    config.sensor.cameras.tmfTopic = readNonEmptyStringField(cameras, configPath, "sensor.cameras", "tmf_topic");
    config.sensor.cameras.captureWidth =
        static_cast<int>(readIntegerRangeField(cameras, configPath, "sensor.cameras", "capture_width", 1, 8192, "px"));
    config.sensor.cameras.captureHeight =
        static_cast<int>(readIntegerRangeField(cameras, configPath, "sensor.cameras", "capture_height", 1, 8192, "px"));
    config.sensor.cameras.captureRateHz =
        static_cast<int>(readIntegerRangeField(cameras, configPath, "sensor.cameras", "capture_rate_hz", 1, 240, "Hz"));
    config.sensor.cameras.devicePath = readStringField(cameras, configPath, "sensor.cameras", "device_path");

    // 可选相机标定与回退 frame_id（B2 视觉接线）：缺省/空串保持既有行为，不要求标定。
    // 标定内容（schema/provenance/K/D/尺寸）由 VisionApplication 启动时用 loadCameraCalibration 严格校验
    // （bb_config 不链接 bb_perception）；此处只做类型、相对路径解析与存在性校验，避免静默错路径。
    if (const YAML::Node cameraCalibration = optionalKey(cameras, "calibration_file"); cameraCalibration.IsDefined()) {
        const std::string raw =
            readScalarString(cameraCalibration, configPath, "sensor.cameras.calibration_file");
        const std::string text = std::string(trimView(raw));
        if (!text.empty()) {
            const Path cameraCalibrationPath = resolveFromConfigDir(configDir, text);
            std::error_code cameraCalibrationError;
            if (!std::filesystem::is_regular_file(cameraCalibrationPath, cameraCalibrationError)) {
                fail(configPath, "sensor.cameras.calibration_file",
                     "camera calibration file '" + cameraCalibrationPath.string() +
                         "' does not exist or is not a regular file");
            }
            config.sensor.cameras.calibrationFile = cameraCalibrationPath.string();
        }
    }
    if (const YAML::Node cameraFrameId = optionalKey(cameras, "frame_id"); cameraFrameId.IsDefined()) {
        const std::string raw = readScalarString(cameraFrameId, configPath, "sensor.cameras.frame_id");
        const std::string value(trimView(raw));
        if (!value.empty() && value.find_first_of(" \t\r\n") != std::string::npos) {
            fail(configPath, "sensor.cameras.frame_id", "must not contain whitespace");
        }
        config.sensor.cameras.frameId = value;
    }

    const YAML::Node algorithm =
        readMappingField(root, configPath, "", "algorithm", {"velocity", "guard", "timing", "avoidance"});

    // 可选 avoidance 段（旧避障监督运行时接入）；缺省 false，保持既有配置/行为不变。
    if (const YAML::Node avoidance = algorithm["avoidance"]; avoidance.IsDefined()) {
        if (avoidance.IsNull() || !avoidance.IsMap()) {
            fail(configPath, "algorithm.avoidance", "expected a mapping when present");
        }
        checkKeys(avoidance, configPath, "algorithm.avoidance", {"enabled"});
        config.algorithm.avoidance.enabled =
            readBoolField(avoidance, configPath, "algorithm.avoidance", "enabled");
    }

    const YAML::Node velocity = readMappingField(
        algorithm, configPath, "algorithm", "velocity",
        {"kp", "kv", "max_velocity_mps", "max_command_velocity_mps", "max_acceleration_mps2", "max_position_error_m",
         "max_feedback_velocity_error_mps", "max_tilt_rad", "alignment_samples", "alignment_tolerance_rad",
         "alignment_tilt_rad", "reset_position_margin_m", "alignment_stable_speed_mps", "acceleration_feedforward",
         "max_step_gap_s", "initial_step_s"});
    config.algorithm.velocity.kp =
        readVec3RangeField(velocity, configPath, "algorithm.velocity", "kp", 0.0, true, 100.0, true);
    config.algorithm.velocity.kv =
        readVec3RangeField(velocity, configPath, "algorithm.velocity", "kv", 0.0, true, 100.0, true);
    const double maxVelocity = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "max_velocity_mps", 0.0, false, 20.0, true);
    config.algorithm.velocity.maxVelocityMps = maxVelocity;
    config.algorithm.velocity.maxCommandVelocityMps = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "max_command_velocity_mps", 0.0, false, maxVelocity, true);
    config.algorithm.velocity.maxAccelerationMps2 = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "max_acceleration_mps2", 0.0, false, 50.0, true);
    config.algorithm.velocity.maxPositionErrorM = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "max_position_error_m", 0.0, false, 100.0, true);
    config.algorithm.velocity.maxFeedbackVelocityErrorMps = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "max_feedback_velocity_error_mps", 0.0, false, maxVelocity, true);
    const double maxTilt = readDoubleRangeField(velocity, configPath, "algorithm.velocity", "max_tilt_rad", 0.0, false,
                                                kPi * 0.5, false);
    config.algorithm.velocity.maxTiltRad = maxTilt;
    config.algorithm.velocity.alignmentSamples =
        static_cast<int>(readIntegerRangeField(velocity, configPath, "algorithm.velocity", "alignment_samples", 1, 10000));
    const double alignmentTilt = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "alignment_tilt_rad", 0.0, false, kPi * 0.5, false);
    if (alignmentTilt > maxTilt) {
        fail(configPath, "algorithm.velocity.alignment_tilt_rad",
             "value " + formatDouble(alignmentTilt) + " must be <= max_tilt_rad (" + formatDouble(maxTilt) + ")");
    }
    config.algorithm.velocity.alignmentTiltRad = alignmentTilt;
    config.algorithm.velocity.alignmentToleranceRad = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "alignment_tolerance_rad", 0.0, false, alignmentTilt, true);
    config.algorithm.velocity.resetPositionMarginM = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "reset_position_margin_m", 0.0, true, 10.0, true);
    config.algorithm.velocity.alignmentStableSpeedMps = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "alignment_stable_speed_mps", 0.0, false, maxVelocity, true);
    config.algorithm.velocity.accelerationFeedforward =
        readBoolField(velocity, configPath, "algorithm.velocity", "acceleration_feedforward");
    const double maxStepGap = readDoubleRangeField(velocity, configPath, "algorithm.velocity", "max_step_gap_s", 0.0,
                                                   false, 10.0, true);
    config.algorithm.velocity.maxStepGapS = maxStepGap;
    config.algorithm.velocity.initialStepS = readDoubleRangeField(
        velocity, configPath, "algorithm.velocity", "initial_step_s", 0.0, false, maxStepGap, true);

    const YAML::Node guard = readMappingField(
        algorithm, configPath, "algorithm", "guard",
        {"enabled", "stop_on_invalid_tmf", "stop_on_stale_tmf", "minimum_valid_zone_ratio",
         "vertical_half_height_m", "lane_half_width_m",
         "docking_half_width_m", "docking_radius_m", "docking_speed_threshold_mps", "lane_width_slope",
         "lane_width_speed_span_mps", "min_speed_for_dynamic_lane_mps", "reaction_time_s",
         "braking_deceleration_mps2", "stop_margin_m", "min_lane_length_m"});
    config.algorithm.guard.enabled = readBoolField(guard, configPath, "algorithm.guard", "enabled");
    config.algorithm.guard.stopOnInvalidTmf =
        readBoolField(guard, configPath, "algorithm.guard", "stop_on_invalid_tmf");
    config.algorithm.guard.stopOnStaleTmf =
        readBoolField(guard, configPath, "algorithm.guard", "stop_on_stale_tmf");
    if (!config.algorithm.guard.stopOnInvalidTmf) {
        fail(configPath, "algorithm.guard.stop_on_invalid_tmf",
             "stop_on_invalid_tmf must be true: invalid TMF is always blocking (fail-closed); disabling is not "
             "supported");
    }
    if (!config.algorithm.guard.stopOnStaleTmf) {
        fail(configPath, "algorithm.guard.stop_on_stale_tmf",
             "stop_on_stale_tmf must be true: stale TMF is always blocking (fail-closed); disabling is not "
             "supported");
    }
    config.algorithm.guard.minimumValidZoneRatio = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "minimum_valid_zone_ratio", 0.0, false, 1.0, true);
    const double verticalHalfHeight = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "vertical_half_height_m", 0.0, false, 5.0, true);
    config.algorithm.guard.verticalHalfHeightM = verticalHalfHeight;
    const double laneHalfWidth = readDoubleRangeField(guard, configPath, "algorithm.guard", "lane_half_width_m", 0.0,
                                                      false, 5.0, true);
    config.algorithm.guard.laneHalfWidthM = laneHalfWidth;
    config.algorithm.guard.dockingHalfWidthM = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "docking_half_width_m", 0.0, false, laneHalfWidth, true);
    config.algorithm.guard.dockingRadiusM =
        readDoubleRangeField(guard, configPath, "algorithm.guard", "docking_radius_m", 0.0, false, 50.0, true);
    config.algorithm.guard.dockingSpeedThresholdMps = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "docking_speed_threshold_mps", 0.0, false, 20.0, true);
    config.algorithm.guard.laneWidthSlope =
        readDoubleRangeField(guard, configPath, "algorithm.guard", "lane_width_slope", 0.0, true, 5.0, true);
    const double laneWidthSpan = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "lane_width_speed_span_mps", 0.0, false, 20.0, true);
    config.algorithm.guard.laneWidthSpeedSpanMps = laneWidthSpan;
    config.algorithm.guard.minSpeedForDynamicLaneMps = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "min_speed_for_dynamic_lane_mps", 0.0, true, laneWidthSpan, true);
    config.algorithm.guard.reactionTimeS =
        readDoubleRangeField(guard, configPath, "algorithm.guard", "reaction_time_s", 0.0, false, 10.0, true);
    config.algorithm.guard.brakingDecelerationMps2 = readDoubleRangeField(
        guard, configPath, "algorithm.guard", "braking_deceleration_mps2", 0.0, false, 100.0, true);
    config.algorithm.guard.stopMarginM =
        readDoubleRangeField(guard, configPath, "algorithm.guard", "stop_margin_m", 0.0, true, 10.0, true);
    config.algorithm.guard.minLaneLengthM =
        readDoubleRangeField(guard, configPath, "algorithm.guard", "min_lane_length_m", 0.0, false, 20.0, true);
    // F-17：Guard 的停机距离假设不得比速度控制器实际可达减速度更乐观。
    if (config.algorithm.guard.brakingDecelerationMps2 > config.algorithm.velocity.maxAccelerationMps2) {
        fail(configPath, "algorithm.guard.braking_deceleration_mps2",
             "algorithm.guard.braking_deceleration_mps2 must be <= algorithm.velocity.max_acceleration_mps2 "
             "(guard braking assumption must not exceed controller deceleration capability)");
    }

    const YAML::Node timing = readMappingField(
        algorithm, configPath, "algorithm", "timing",
        {"control_period_ms", "background_period_ms", "telemetry_timeout_ms", "navigation_timeout_ms",
         "tmf_freshness_ms", "telemetry_stall_ms", "velocity_feedback_timeout_ms", "command_validity_ms",
         "min_prestream_ms", "startup_timeout_ms", "shutdown_timeout_ms"});
    config.algorithm.timing.controlPeriod =
        readDurationField(timing, configPath, "algorithm.timing", "control_period_ms", 1, 1000);
    config.algorithm.timing.backgroundPeriod =
        readDurationField(timing, configPath, "algorithm.timing", "background_period_ms", 1, kMaxDurationMs);
    config.algorithm.timing.telemetryTimeout =
        readDurationField(timing, configPath, "algorithm.timing", "telemetry_timeout_ms", 1, kMaxDurationMs);
    config.algorithm.timing.navigationTimeout =
        readDurationField(timing, configPath, "algorithm.timing", "navigation_timeout_ms", 1, kMaxDurationMs);
    config.algorithm.timing.tmfFreshness =
        readDurationField(timing, configPath, "algorithm.timing", "tmf_freshness_ms", 1, kMaxDurationMs);
    config.algorithm.timing.telemetryStall =
        readDurationField(timing, configPath, "algorithm.timing", "telemetry_stall_ms", 1, kMaxDurationMs);
    config.algorithm.timing.velocityFeedbackTimeout =
        readDurationField(timing, configPath, "algorithm.timing", "velocity_feedback_timeout_ms", 1, kMaxDurationMs);
    config.algorithm.timing.commandValidity =
        readDurationField(timing, configPath, "algorithm.timing", "command_validity_ms", 1, kMaxDurationMs);
    config.algorithm.timing.minPrestream =
        readDurationField(timing, configPath, "algorithm.timing", "min_prestream_ms", 1, kMaxDurationMs);
    config.algorithm.timing.startupTimeout =
        readDurationField(timing, configPath, "algorithm.timing", "startup_timeout_ms", 1, kMaxDurationMs);
    config.algorithm.timing.shutdownTimeout =
        readDurationField(timing, configPath, "algorithm.timing", "shutdown_timeout_ms", 1, kMaxDurationMs);

    const YAML::Node output = readMappingField(
        root, configPath, "", "output",
        {"authorization", "hardware_verified", "max_command_age_ms", "future_tolerance_ms", "max_telemetry_age_ms",
         "max_navigation_age_ms", "min_prestream_ms", "require_prestream", "require_offboard_readback",
         "expected_producer_id"});
    const std::string authorizationRaw = readChoiceField(
        output, configPath, "output", "authorization", {"dry_run", "simulation_only", "real_hardware"});
    const OutputAuthorization authorization = parseAuthorization(authorizationRaw);
    config.output.hardwareVerified = readBoolField(output, configPath, "output", "hardware_verified");

    if (config.mode == ApplicationMode::Replay && authorization != OutputAuthorization::DryRun) {
        fail(configPath, "output.authorization",
             "authorization '" + authorizationRaw + "' is not allowed in replay mode; replay only allows dry_run");
    }
    if (config.mode == ApplicationMode::Simulation && authorization == OutputAuthorization::RealHardware) {
        fail(configPath, "output.authorization",
             "authorization 'real_hardware' is not allowed in simulation mode; simulation allows dry_run or "
             "simulation_only");
    }
    if (config.mode == ApplicationMode::Onboard && authorization == OutputAuthorization::SimulationOnly) {
        fail(configPath, "output.authorization",
             "authorization 'simulation_only' is not allowed in onboard mode; onboard allows dry_run or "
             "real_hardware");
    }
    if (authorization == OutputAuthorization::RealHardware && !config.output.hardwareVerified) {
        fail(configPath, "output.hardware_verified",
             "real_hardware authorization requires hardware_verified: true; bench/vehicle verification must be "
             "completed first");
    }
    config.output.authorization = authorization;
    config.output.maxCommandAge =
        readDurationField(output, configPath, "output", "max_command_age_ms", 1, kMaxDurationMs);
    config.output.futureTolerance =
        readDurationField(output, configPath, "output", "future_tolerance_ms", 0, kMaxDurationMs);
    config.output.maxTelemetryAge =
        readDurationField(output, configPath, "output", "max_telemetry_age_ms", 1, kMaxDurationMs);
    config.output.maxNavigationAge =
        readDurationField(output, configPath, "output", "max_navigation_age_ms", 1, kMaxDurationMs);
    config.output.minPrestream =
        readDurationField(output, configPath, "output", "min_prestream_ms", 1, kMaxDurationMs);
    config.output.requirePrestream = readBoolField(output, configPath, "output", "require_prestream");
    config.output.requireOffboardReadback =
        readBoolField(output, configPath, "output", "require_offboard_readback");
    config.output.expectedProducerId = static_cast<std::uint32_t>(
        readIntegerRangeField(output, configPath, "output", "expected_producer_id", 1, kMaxUint32));

    // F-12：启动期校验运行时不变量，避免配置可加载但到飞行阶段才失败/静默失效。
    if (!(config.algorithm.velocity.kp.x() > 0.0 && config.algorithm.velocity.kp.y() > 0.0 &&
          config.algorithm.velocity.kp.z() > 0.0)) {
        fail(configPath, "algorithm.velocity.kp",
             "kp components must be > 0 (VelocityController rejects non-positive position gains)");
    }
    if (config.algorithm.velocity.alignmentSamples < 2) {
        fail(configPath, "algorithm.velocity.alignment_samples", "alignment_samples must be >= 2");
    }
    if (config.algorithm.timing.minPrestream != config.output.minPrestream) {
        fail(configPath, "algorithm.timing.min_prestream_ms",
             "algorithm.timing.min_prestream_ms must equal output.min_prestream_ms (duplicate keys must agree)");
    }
    if (config.algorithm.timing.telemetryTimeout > config.output.maxTelemetryAge) {
        fail(configPath, "algorithm.timing.telemetry_timeout_ms",
             "algorithm.timing.telemetry_timeout_ms must be <= output.max_telemetry_age_ms "
             "(control tolerance cannot exceed output gate tolerance)");
    }
    if (config.algorithm.timing.navigationTimeout > config.output.maxNavigationAge) {
        fail(configPath, "algorithm.timing.navigation_timeout_ms",
             "algorithm.timing.navigation_timeout_ms must be <= output.max_navigation_age_ms");
    }

    // real_hardware 下不允许用普通 YAML 关闭安全保护（旧实现硬编码预流与模式回读）。
    if (authorization == OutputAuthorization::RealHardware) {
        validateOutputSafetyGates(config, configPath, "real_hardware");
    }

    const std::string calibrationRaw = readStringField(root, configPath, "", "calibration_file");
    const std::string calibrationText = std::string(trimView(calibrationRaw));
    if (calibrationText.empty()) {
        fail(configPath, "calibration_file", "must not be empty");
    }
    const Path calibrationPath = resolveFromConfigDir(configDir, calibrationText);
    std::error_code calibrationError;
    if (!std::filesystem::is_regular_file(calibrationPath, calibrationError)) {
        fail(configPath, "calibration_file",
             "calibration file '" + calibrationPath.string() + "' does not exist or is not a regular file");
    }
    config.calibrationFile = calibrationPath.string();

    const std::string missionSourceRaw =
        readChoiceField(root, configPath, "", "mission_source", {"config", "simulation", "dock"});
    config.missionSource = parseMissionSource(missionSourceRaw);
    // 命令行 --mission 覆盖优先：不修改 YAML；可补足 mission_source=config 缺失的 mission_file；
    // mission_source=dock 不消费 mission_file，显式拒绝而不是静默忽略。
    const YAML::Node missionNode = optionalKey(root, "mission_file");
    std::string missionRaw;
    if (missionNode.IsDefined()) {
        missionRaw = readScalarString(missionNode, configPath, "mission_file");
    } else if (missionOverride.empty() && config.missionSource == MissionSourceKind::Config) {
        fail(configPath, "mission_file", "missing required key: mission_file is required when mission_source is config");
    }
    const std::string missionText = std::string(trimView(missionRaw));
    if (missionOverride.empty()) {
        if (config.missionSource == MissionSourceKind::Config && missionText.empty()) {
            fail(configPath, "mission_file", "must not be empty when mission_source is config");
        }
        config.missionFile =
            missionText.empty() ? std::string{} : resolveFromConfigDir(configDir, missionText).string();
    } else {
        if (config.missionSource == MissionSourceKind::Dock) {
            fail(configPath, "mission_source", "--mission override is not allowed with mission_source=dock "
                                         "(dock does not use mission_file)");
        }
        config.missionFile = normalizeAbsolute(missionOverride).string();
    }

    const std::string namespaceValue = readNonEmptyStringField(root, configPath, "", "mavros_namespace");
    if (namespaceValue.front() != '/') {
        fail(configPath, "mavros_namespace", "must start with '/'");
    }
    if (namespaceValue.find_first_of(" \t\r\n") != std::string::npos) {
        fail(configPath, "mavros_namespace", "must not contain whitespace");
    }
    config.mavrosNamespace = namespaceValue;

    const YAML::Node replayNode = optionalKey(root, "replay_file");
    std::string replayRaw;
    if (replayNode.IsDefined()) {
        replayRaw = readScalarString(replayNode, configPath, "replay_file");
    } else if (config.mode == ApplicationMode::Replay) {
        fail(configPath, "replay_file", "missing required key: replay_file is required in replay mode");
    }
    const std::string replayText = std::string(trimView(replayRaw));
    if (config.mode == ApplicationMode::Replay && replayText.empty()) {
        fail(configPath, "replay_file", "must not be empty in replay mode");
    }
    config.replayFile = replayText.empty() ? std::string{} : resolveFromConfigDir(configDir, replayText).string();

    const YAML::Node replayDirectoryNode = optionalKey(root, "replay_output_directory");
    std::string replayDirectoryRaw;
    if (replayDirectoryNode.IsDefined()) {
        replayDirectoryRaw = readScalarString(replayDirectoryNode, configPath, "replay_output_directory");
    }
    const std::string replayDirectoryText = std::string(trimView(replayDirectoryRaw));
    config.replayOutputDirectory =
        replayDirectoryText.empty() ? std::string{} : resolveFromConfigDir(configDir, replayDirectoryText).string();

    loadCalibration(config, calibrationPath);
    return config;
}

void validateTestOnlyMavrosConfig(const ApplicationConfig& config) {
    const Path configPath = config.configPath.empty() ? Path("<memory>") : Path(config.configPath);
    if (config.mode != ApplicationMode::Onboard) {
        fail(configPath, "mode", "test-only MAVROS output is only allowed in onboard mode");
    }
    if (!isTestOnlyAuthorization(config.output.authorization)) {
        fail(configPath, "output.authorization",
             "test-only MAVROS validation requires output.authorization=test_only_sitl or test_only_sih");
    }
    const std::string label = toString(config.output.authorization);
    if (config.output.hardwareVerified) {
        fail(configPath, "output.hardware_verified",
             label + " authorization requires hardware_verified: false (real hardware verification is reserved for "
                     "real_hardware)");
    }
    if (config.allowRealOutput) {
        fail(configPath, "allow_real_output",
             label + " forbids --allow-real-output (allowRealOutput)");
    }
    if (config.sensor.tofMount.provenance == "measured") {
        fail(configPath, "tof_mount.provenance",
             label + " authorization forbids measured calibration provenance; measured is reserved for "
                     "real_hardware");
    }
    validateOutputSafetyGates(config, configPath, label);
}

}  // namespace boomBirds::config
