#include "simulation/SimulationScenario.hpp"

#include <yaml-cpp/yaml.h>

#include <charconv>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

using Path = std::filesystem::path;

constexpr long long kMaxLatencyMs = 1'000'000'000LL;
constexpr double kMaxDurationSeconds = 1.0e6;

[[noreturn]] void fail(const Path& file, std::string_view key, const std::string& detail) {
    const std::string keyText = key.empty() ? std::string("<root>") : std::string(key);
    throw SimulationScenarioError("simulation scenario error [file=" + file.string() + "] [key=" + keyText +
                                  "]: " + detail);
}

std::string joinKey(std::string_view prefix, std::string_view key) {
    if (prefix.empty()) {
        return std::string(key);
    }
    return std::string(prefix) + "." + std::string(key);
}

std::string indexKey(std::string_view prefix, std::size_t index) {
    return std::string(prefix) + "[" + std::to_string(index) + "]";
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

void checkKeys(const YAML::Node& map, const Path& file, std::string_view prefix,
               std::initializer_list<std::string_view> allowed) {
    std::set<std::string> seen;
    for (const auto& entry : map) {
        if (!entry.first.IsScalar()) {
            fail(file, prefix, "mapping keys must be scalar strings");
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

std::string readScalarString(const YAML::Node& node, const Path& file, const std::string& key) {
    if (!node.IsDefined() || !node.IsScalar()) {
        fail(file, key, "expected a scalar value");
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

double readNonNegativeDouble(const YAML::Node& node, const Path& file, const std::string& key) {
    const double value = readFiniteDouble(node, file, key);
    if (value < 0.0) {
        fail(file, key, "value must be non-negative");
    }
    return value;
}

double readPositiveDouble(const YAML::Node& node, const Path& file, const std::string& key) {
    const double value = readFiniteDouble(node, file, key);
    if (!(value > 0.0)) {
        fail(file, key, "value must be positive");
    }
    return value;
}

Vec3 parseVec3(const YAML::Node& node, const Path& file, const std::string& key) {
    if (!node.IsSequence()) {
        fail(file, key, "expected a sequence of 3 finite numbers");
    }
    if (node.size() != 3) {
        fail(file, key, "expected a sequence of 3 finite numbers, got " + std::to_string(node.size()) + " elements");
    }
    Vec3 value;
    for (std::size_t index = 0; index < 3; ++index) {
        value[static_cast<Eigen::Index>(index)] = readFiniteDouble(node[index], file, indexKey(key, index));
    }
    return value;
}

Duration toDurationSeconds(double value, const Path& file, const std::string& key) {
    if (value > kMaxDurationSeconds) {
        fail(file, key, "duration is too large (limit " + std::to_string(kMaxDurationSeconds) + " s)");
    }
    const double nanoseconds = value * 1.0e9;
    if (!std::isfinite(nanoseconds) || nanoseconds > static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
        fail(file, key, "duration overflows nanoseconds");
    }
    return Duration{static_cast<std::int64_t>(std::llround(nanoseconds))};
}

Duration toDurationMilliseconds(double value, const Path& file, const std::string& key) {
    if (value > static_cast<double>(kMaxLatencyMs)) {
        fail(file, key, "latency is too large (limit " + std::to_string(kMaxLatencyMs) + " ms)");
    }
    const double nanoseconds = value * 1.0e6;
    if (!std::isfinite(nanoseconds) || nanoseconds > static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
        fail(file, key, "latency overflows nanoseconds");
    }
    return Duration{static_cast<std::int64_t>(std::llround(nanoseconds))};
}

}  // namespace

SimulationScenario loadSimulationScenario(const std::filesystem::path& path) {
    const Path file = normalizeAbsolute(path);
    std::error_code existenceError;
    if (!std::filesystem::is_regular_file(file, existenceError)) {
        fail(file, "<root>", "file does not exist or is not a regular file");
    }
    YAML::Node root;
    try {
        root = YAML::LoadFile(file.string());
    } catch (const YAML::Exception& exception) {
        fail(file, "<root>", std::string("failed to parse YAML: ") + exception.what());
    }
    if (!root.IsMap()) {
        fail(file, "<root>", "expected the document root to be a mapping");
    }
    checkKeys(root, file, "", {"schema", "name", "duration_s", "world", "sensor"});

    const YAML::Node schemaNode = root["schema"];
    if (!schemaNode.IsDefined()) {
        fail(file, "schema", "missing required key");
    }
    const long long schema = readInteger(schemaNode, file, "schema");
    if (schema != 1) {
        fail(file, "schema", "unsupported schema version " + std::to_string(schema) + " (expected 1)");
    }

    SimulationScenario scenario;

    const YAML::Node nameNode = root["name"];
    if (nameNode.IsDefined()) {
        const std::string name = readScalarString(nameNode, file, "name");
        if (trimView(name).empty()) {
            fail(file, "name", "must not be empty");
        }
        scenario.simulation.scenarioName = name;
    }

    const YAML::Node durationNode = root["duration_s"];
    if (durationNode.IsDefined()) {
        scenario.simulation.durationS = readPositiveDouble(durationNode, file, "duration_s");
    }

    const YAML::Node worldNode = root["world"];
    if (worldNode.IsDefined()) {
        if (!worldNode.IsMap()) {
            fail(file, "world", "expected a mapping");
        }
        checkKeys(worldNode, file, "world", {"ground_height_m", "boxes", "ground_tag_enu_m"});
        const YAML::Node groundNode = worldNode["ground_height_m"];
        if (groundNode.IsDefined()) {
            scenario.simulation.groundHeightM = readFiniteDouble(groundNode, file, "world.ground_height_m");
        }
        if (const auto tag = worldNode["ground_tag_enu_m"]) {
            scenario.groundTagEnuM = parseVec3(tag, file, "world.ground_tag_enu_m");
            if (std::abs(scenario.groundTagEnuM->z() - scenario.simulation.groundHeightM) > 1e-6) {
                fail(file, "world.ground_tag_enu_m", "tag must be on the ground plane");
            }
        }
        const YAML::Node boxesNode = worldNode["boxes"];
        if (boxesNode.IsDefined()) {
            if (!boxesNode.IsSequence()) {
                fail(file, "world.boxes", "expected a sequence of boxes");
            }
            for (std::size_t index = 0; index < boxesNode.size(); ++index) {
                const std::string prefix = indexKey("world.boxes", index);
                const YAML::Node boxNode = boxesNode[index];
                if (!boxNode.IsMap()) {
                    fail(file, prefix, "expected a mapping with center_enu_m and size_m");
                }
                checkKeys(boxNode, file, prefix, {"center_enu_m", "size_m"});
                const YAML::Node centerNode = boxNode["center_enu_m"];
                const YAML::Node sizeNode = boxNode["size_m"];
                if (!centerNode.IsDefined()) {
                    fail(file, joinKey(prefix, "center_enu_m"), "missing required key");
                }
                if (!sizeNode.IsDefined()) {
                    fail(file, joinKey(prefix, "size_m"), "missing required key");
                }
                AxisAlignedBox box;
                box.centerEnuM = parseVec3(centerNode, file, joinKey(prefix, "center_enu_m"));
                box.sizeM = parseVec3(sizeNode, file, joinKey(prefix, "size_m"));
                if (!(box.sizeM.x() > 0.0) || !(box.sizeM.y() > 0.0) || !(box.sizeM.z() > 0.0)) {
                    fail(file, joinKey(prefix, "size_m"), "box size must be positive on every axis");
                }
                scenario.boxes.push_back(box);
            }
        }
    }

    const YAML::Node sensorNode = root["sensor"];
    if (sensorNode.IsDefined()) {
        if (!sensorNode.IsMap()) {
            fail(file, "sensor", "expected a mapping");
        }
        checkKeys(sensorNode, file, "sensor",
                  {"seed", "noise_enabled", "nav_position_sigma_m", "nav_velocity_sigma_mps", "nav_yaw_sigma_rad",
                   "tmf_dropout_probability", "telemetry_latency_ms", "tmf_latency_ms", "tmf_jitter_ms",
                   "auto_arm_after_prestream", "auto_arm_prestream_s", "auto_disarm_after_landing_s",
                   "max_plant_acceleration_mps2"});
        const auto field = [&sensorNode](const char* key) { return sensorNode[key]; };

        if (field("seed").IsDefined()) {
            const long long seed = readInteger(field("seed"), file, "sensor.seed");
            if (seed < 0 || seed > static_cast<long long>(std::numeric_limits<std::uint32_t>::max())) {
                fail(file, "sensor.seed", "seed must be in [0, 4294967295]");
            }
            scenario.simulation.seed = static_cast<std::uint32_t>(seed);
        }
        if (field("noise_enabled").IsDefined()) {
            scenario.simulation.noiseEnabled = readBool(field("noise_enabled"), file, "sensor.noise_enabled");
        }
        if (field("nav_position_sigma_m").IsDefined()) {
            scenario.simulation.navPositionSigmaM =
                readNonNegativeDouble(field("nav_position_sigma_m"), file, "sensor.nav_position_sigma_m");
        }
        if (field("nav_velocity_sigma_mps").IsDefined()) {
            scenario.simulation.navVelocitySigmaMps =
                readNonNegativeDouble(field("nav_velocity_sigma_mps"), file, "sensor.nav_velocity_sigma_mps");
        }
        if (field("nav_yaw_sigma_rad").IsDefined()) {
            scenario.simulation.navYawSigmaRad =
                readNonNegativeDouble(field("nav_yaw_sigma_rad"), file, "sensor.nav_yaw_sigma_rad");
        }
        if (field("tmf_dropout_probability").IsDefined()) {
            const double probability = readFiniteDouble(field("tmf_dropout_probability"), file,
                                                        "sensor.tmf_dropout_probability");
            if (probability < 0.0 || probability > 1.0) {
                fail(file, "sensor.tmf_dropout_probability", "value must be in [0, 1]");
            }
            scenario.simulation.tmfDropoutProbability = probability;
        }
        if (field("telemetry_latency_ms").IsDefined()) {
            const double latencyMs = readNonNegativeDouble(field("telemetry_latency_ms"), file,
                                                           "sensor.telemetry_latency_ms");
            scenario.simulation.telemetryLatency =
                toDurationMilliseconds(latencyMs, file, "sensor.telemetry_latency_ms");
        }
        if (field("tmf_latency_ms").IsDefined()) {
            const double latencyMs = readNonNegativeDouble(field("tmf_latency_ms"), file, "sensor.tmf_latency_ms");
            scenario.simulation.tmfLatency = toDurationMilliseconds(latencyMs, file, "sensor.tmf_latency_ms");
        }
        if (field("tmf_jitter_ms").IsDefined()) {
            scenario.simulation.tmfJitterMs =
                readNonNegativeDouble(field("tmf_jitter_ms"), file, "sensor.tmf_jitter_ms");
        }
        if (field("auto_arm_after_prestream").IsDefined()) {
            scenario.simulation.autoArmAfterPrestream =
                readBool(field("auto_arm_after_prestream"), file, "sensor.auto_arm_after_prestream");
        }
        if (field("auto_arm_prestream_s").IsDefined()) {
            const double secondsValue = readNonNegativeDouble(field("auto_arm_prestream_s"), file,
                                                              "sensor.auto_arm_prestream_s");
            scenario.simulation.autoArmPrestream =
                toDurationSeconds(secondsValue, file, "sensor.auto_arm_prestream_s");
        }
        if (field("auto_disarm_after_landing_s").IsDefined()) {
            const double secondsValue = readNonNegativeDouble(field("auto_disarm_after_landing_s"), file,
                                                              "sensor.auto_disarm_after_landing_s");
            scenario.simulation.autoDisarmAfterLanding =
                toDurationSeconds(secondsValue, file, "sensor.auto_disarm_after_landing_s");
        }
        if (field("max_plant_acceleration_mps2").IsDefined()) {
            scenario.simulation.maxPlantAccelerationMps2 =
                readPositiveDouble(field("max_plant_acceleration_mps2"), file,
                                   "sensor.max_plant_acceleration_mps2");
        }
    }

    return scenario;
}

}  // namespace boomBirds
