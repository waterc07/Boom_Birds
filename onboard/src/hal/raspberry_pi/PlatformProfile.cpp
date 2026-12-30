#include "hal/raspberry_pi/PlatformProfile.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "hal/interface/PlatformFactory.hpp"

namespace boomBirds {
namespace {

using Path = std::filesystem::path;

/// 旧实现 rmuc2027_airframe175.py / rmuc2027_airframe340.py 使用的重力常量。
constexpr double kGravityMps2 = 9.80665;
/// 旧 SIH 姿态设定值上限：悬停油门比例必须 < 0.78，否则无法起飞。
constexpr double kMaxSihHoverThrustFraction = 0.78;
/// SIH 水平接触面相对 CAD 库面的合理偏移上限（米）；旧 175 g 值为 0.002 m。
constexpr double kMaxSihClearanceM = 0.05;

[[noreturn]] void fail(const Path& file, std::string_view key, const std::string& detail) {
    throw PlatformProfileError("platform profile error [file=" + file.string() + "] [key=" +
                               std::string(key.empty() ? std::string_view("<root>") : key) + "]: " + detail);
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

std::string trimmed(std::string_view value) { return std::string(trimView(value)); }

/// profile 文件名/键只允许小写字母、数字、下划线，防止路径穿越并保持选择语义稳定。
void validateNameToken(std::string_view name, const Path& file, std::string_view key) {
    if (name.empty() || name.size() > 64) {
        fail(file, key, "name must be 1..64 characters");
    }
    for (const char ch : name) {
        const bool valid = (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_';
        if (!valid) {
            fail(file, key, "name '" + std::string(name) + "' must contain only lowercase letters, digits and '_'");
        }
    }
}

YAML::Node loadYamlFile(const Path& file) {
    std::error_code error;
    const bool isRegular = std::filesystem::is_regular_file(file, error);
    if (error || !isRegular) {
        fail(file, "<root>", "file does not exist or is not a regular file");
    }
    try {
        return YAML::LoadFile(file.string());
    } catch (const YAML::Exception& exception) {
        fail(file, "<root>", std::string("failed to parse YAML: ") + exception.what());
    }
}

void requireMapping(const YAML::Node& node, const Path& file, std::string_view key) {
    if (!node.IsMap()) {
        fail(file, key, "expected a mapping");
    }
}

void checkKeys(const YAML::Node& map, const Path& file, std::string_view prefix,
               std::initializer_list<std::string_view> allowed) {
    std::set<std::string> seen;
    for (const auto& entry : map) {
        if (!entry.first.IsScalar()) {
            fail(file, prefix.empty() ? std::string_view("<root>") : prefix, "mapping keys must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            fail(file, joinKey(prefix, key), "duplicate key");
        }
        const bool known = std::any_of(allowed.begin(), allowed.end(),
                                       [&key](std::string_view candidate) { return candidate == key; });
        if (!known) {
            fail(file, joinKey(prefix, key), "unknown key");
        }
    }
}

YAML::Node requireNode(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const YAML::Node node = map[std::string(key)];
    if (!node || node.IsNull()) {
        fail(file, joinKey(prefix, key), "required key is missing or null");
    }
    return node;
}

std::string requireString(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const YAML::Node node = requireNode(map, file, prefix, key);
    if (!node.IsScalar()) {
        fail(file, joinKey(prefix, key), "expected a scalar string");
    }
    const std::string value = trimmed(node.Scalar());
    if (value.empty()) {
        fail(file, joinKey(prefix, key), "must not be empty");
    }
    return value;
}

std::optional<std::string> optionalString(const YAML::Node& map, const Path& file, std::string_view prefix,
                                          std::string_view key) {
    const YAML::Node node = map[std::string(key)];
    if (!node || node.IsNull()) {
        return std::nullopt;
    }
    if (!node.IsScalar()) {
        fail(file, joinKey(prefix, key), "expected a scalar string");
    }
    const std::string value = trimmed(node.Scalar());
    if (value.empty()) {
        fail(file, joinKey(prefix, key), "must not be empty when present");
    }
    return value;
}

std::int64_t requireInt(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key,
                        std::int64_t minimum = std::numeric_limits<std::int64_t>::min(),
                        std::int64_t maximum = std::numeric_limits<std::int64_t>::max()) {
    const YAML::Node node = requireNode(map, file, prefix, key);
    if (!node.IsScalar()) {
        fail(file, joinKey(prefix, key), "expected an integer");
    }
    const std::string_view text = trimView(node.Scalar());
    std::int64_t value = 0;
    const auto [pointer, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (text.empty() || error != std::errc{} || pointer != text.data() + text.size()) {
        fail(file, joinKey(prefix, key), "expected an integer, got '" + std::string(text) + "'");
    }
    if (value < minimum || value > maximum) {
        fail(file, joinKey(prefix, key), "integer " + std::to_string(value) + " is out of range [" +
                                             std::to_string(minimum) + ", " + std::to_string(maximum) + "]");
    }
    return value;
}

bool requireBool(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const YAML::Node node = requireNode(map, file, prefix, key);
    if (!node.IsScalar()) {
        fail(file, joinKey(prefix, key), "expected true or false");
    }
    const std::string value = trimmed(node.Scalar());
    if (value != "true" && value != "false") {
        fail(file, joinKey(prefix, key), "expected true or false, got '" + value + "'");
    }
    return value == "true";
}

double parseNumberNode(const YAML::Node& node, const Path& file, const std::string& key) {
    if (!node.IsScalar()) {
        fail(file, key, "expected a finite number");
    }
    double value = 0.0;
    try {
        value = node.as<double>();
    } catch (const YAML::Exception&) {
        fail(file, key, "expected a finite number, got '" + node.Scalar() + "'");
    }
    if (!std::isfinite(value)) {
        fail(file, key, "expected a finite number, got '" + node.Scalar() + "'");
    }
    return value;
}

double requireNumber(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    return parseNumberNode(requireNode(map, file, prefix, key), file, joinKey(prefix, key));
}

std::vector<double> requireNumberVector(const YAML::Node& map, const Path& file, std::string_view prefix,
                                        std::string_view key, std::size_t expectedSize) {
    const YAML::Node node = requireNode(map, file, prefix, key);
    const std::string fullKey = joinKey(prefix, key);
    if (!node.IsSequence() || node.size() != expectedSize) {
        fail(file, fullKey, "expected a sequence of " + std::to_string(expectedSize) + " numbers");
    }
    std::vector<double> values;
    values.reserve(expectedSize);
    for (std::size_t index = 0; index < expectedSize; ++index) {
        values.push_back(parseNumberNode(node[index], file, indexKey(fullKey, index)));
    }
    return values;
}

std::vector<std::string> requireStringList(const YAML::Node& map, const Path& file, std::string_view prefix,
                                           std::string_view key, bool allowEmpty) {
    const YAML::Node node = requireNode(map, file, prefix, key);
    const std::string fullKey = joinKey(prefix, key);
    if (!node.IsSequence()) {
        fail(file, fullKey, "expected a sequence of strings");
    }
    std::vector<std::string> values;
    std::set<std::string> seen;
    for (std::size_t index = 0; index < node.size(); ++index) {
        const YAML::Node item = node[index];
        if (!item.IsScalar()) {
            fail(file, indexKey(fullKey, index), "expected a scalar string");
        }
        const std::string value = trimmed(item.Scalar());
        if (value.empty()) {
            fail(file, indexKey(fullKey, index), "must not be empty");
        }
        if (!seen.insert(value).second) {
            fail(file, indexKey(fullKey, index), "duplicate value '" + value + "'");
        }
        values.push_back(value);
    }
    if (!allowEmpty && values.empty()) {
        fail(file, fullKey, "must not be empty");
    }
    return values;
}

RangeBounds requireRange(const YAML::Node& map, const Path& file, std::string_view prefix, std::string_view key) {
    const std::vector<double> values = requireNumberVector(map, file, prefix, key, 2);
    if (values[0] > values[1]) {
        fail(file, joinKey(prefix, key), "minimum " + std::to_string(values[0]) + " exceeds maximum " +
                                             std::to_string(values[1]));
    }
    return RangeBounds{values[0], values[1]};
}

std::string expectedCameraBackend(config::Platform platform) {
    return platform == config::Platform::RaspberryPi5 ? "v4l2" : "unavailable";
}

std::string expectedInferenceBackend(config::Platform platform) {
    return platform == config::Platform::Rk3576 ? "rknn_unavailable" : "none";
}

bool capabilityAvailableFromProbe(std::string_view capability, const PlatformInfo& probe) {
    if (capability == "camera") {
        return probe.cameraCapabilityAvailable;
    }
    if (capability == "inference") {
        return probe.inferenceCapabilityAvailable;
    }
    if (capability == "rknn_sdk") {
        return probe.rknnSdkAvailable;
    }
    if (capability == "rga") {
        return probe.rgaAvailable;
    }
    return false;
}

}  // namespace

PlatformProfile loadPlatformProfile(const Path& platformConfigDir, config::Platform platform) {
    const std::string name = config::platformName(platform);
    if (name == "unknown") {
        throw PlatformProfileError("platform profile error [key=platform]: invalid Platform value " +
                                   std::to_string(static_cast<unsigned int>(platform)));
    }
    const Path file = platformConfigDir / "platforms" / (name + ".yaml");
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    checkKeys(root, file, "", {"schema", "platform", "role", "target_arch", "description", "capabilities", "deployment"});
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    PlatformProfile profile;
    profile.platform = platform;
    profile.name = requireString(root, file, "", "platform");
    if (profile.name != name) {
        fail(file, "platform", "declared platform '" + profile.name + "' does not match requested '" + name + "'");
    }
    profile.role = requireString(root, file, "", "role");
    if (profile.role != "development_simulation" && profile.role != "onboard_target") {
        fail(file, "role", "expected development_simulation or onboard_target, got '" + profile.role + "'");
    }
    profile.targetArch = requireString(root, file, "", "target_arch");
    const std::string expectedArch = platform == config::Platform::LinuxX86_64 ? "x86_64" : "aarch64";
    if (profile.targetArch != expectedArch) {
        fail(file, "target_arch", "platform '" + name + "' must use target_arch '" + expectedArch + "'");
    }
    profile.description = optionalString(root, file, "", "description").value_or("");

    // 目标声明必须与平台兼容：profile 不能把 x86/RK 写成有相机后端，也不能在 Pi 上声明推理可用。
    const YAML::Node capabilities = requireNode(root, file, "", "capabilities");
    requireMapping(capabilities, file, "capabilities");
    checkKeys(capabilities, file, "capabilities",
              {"camera_backend", "inference_backend", "required_for_hardware", "optional_unverified"});
    profile.cameraBackend = requireString(capabilities, file, "capabilities", "camera_backend");
    if (profile.cameraBackend != expectedCameraBackend(platform)) {
        fail(file, "capabilities.camera_backend", "platform '" + name + "' must declare camera_backend '" +
                                                     expectedCameraBackend(platform) + "', got '" +
                                                     profile.cameraBackend + "'");
    }
    profile.inferenceBackend = requireString(capabilities, file, "capabilities", "inference_backend");
    if (profile.inferenceBackend != expectedInferenceBackend(platform)) {
        fail(file, "capabilities.inference_backend", "platform '" + name + "' must declare inference_backend '" +
                                                        expectedInferenceBackend(platform) + "', got '" +
                                                        profile.inferenceBackend + "'");
    }
    profile.requiredForHardware = requireStringList(capabilities, file, "capabilities", "required_for_hardware", true);
    profile.optionalUnverified = requireStringList(capabilities, file, "capabilities", "optional_unverified", true);
    for (const std::string& capability : profile.requiredForHardware) {
        if (capability != "camera") {
            fail(file, "capabilities.required_for_hardware",
                 "unsupported required capability '" + capability +
                     "'; only 'camera' can be required in this build (inference/RKNN/RGA are not integrated)");
        }
        if (profile.cameraBackend == "unavailable") {
            fail(file, "capabilities.required_for_hardware",
                 "cannot require 'camera' when camera_backend is 'unavailable'");
        }
    }
    for (const std::string& capability : profile.optionalUnverified) {
        if (capability != "rknn_sdk" && capability != "rga") {
            fail(file, "capabilities.optional_unverified",
                 "unsupported optional capability '" + capability + "'; expected rknn_sdk or rga");
        }
        if (profile.inferenceBackend != "rknn_unavailable" ||
            platform != config::Platform::Rk3576) {
            fail(file, "capabilities.optional_unverified",
                 "optional RKNN/RGA capabilities only apply to the rk3576 profile");
        }
        if (std::find(profile.requiredForHardware.begin(), profile.requiredForHardware.end(), capability) !=
            profile.requiredForHardware.end()) {
            fail(file, "capabilities.optional_unverified",
                 "capability '" + capability + "' cannot be both required and optional");
        }
    }

    const YAML::Node deployment = requireNode(root, file, "", "deployment");
    requireMapping(deployment, file, "deployment");
    checkKeys(deployment, file, "deployment",
              {"os", "toolchain", "build_packages", "ros_packages", "runtime_packages"});
    profile.os = requireString(deployment, file, "deployment", "os");
    profile.toolchain = requireString(deployment, file, "deployment", "toolchain");
    profile.buildPackages = requireStringList(deployment, file, "deployment", "build_packages", false);
    profile.rosPackages = requireStringList(deployment, file, "deployment", "ros_packages", false);
    profile.runtimePackages = requireStringList(deployment, file, "deployment", "runtime_packages", true);
    profile.sourcePath = file;
    return profile;
}

PlatformResolution resolvePlatformProfile(const Path& platformConfigDir, config::Platform targetPlatform,
                                          const PlatformInfo& probe, const Status& runtimeStatus) {
    PlatformResolution result;
    result.profile = loadPlatformProfile(platformConfigDir, targetPlatform);
    result.probe = probe;
    result.runtimeStatus = runtimeStatus;
    auto addDiagnostic = [&result](std::string message) { result.diagnostics.push_back(std::move(message)); };
    if (!runtimeStatus.isOk()) {
        addDiagnostic("runtime validation failed: " + runtimeStatus.message());
    }
    if (result.profile.cameraBackend != probe.cameraBackend) {
        addDiagnostic("declared camera_backend '" + result.profile.cameraBackend +
                      "' differs from runtime probe '" + probe.cameraBackend + "'");
    }
    if (result.profile.inferenceBackend != probe.inferenceBackend) {
        addDiagnostic("declared inference_backend '" + result.profile.inferenceBackend +
                      "' differs from runtime probe '" + probe.inferenceBackend + "'");
    }
    bool requiredSatisfied = true;
    for (const std::string& capability : result.profile.requiredForHardware) {
        if (!capabilityAvailableFromProbe(capability, probe)) {
            requiredSatisfied = false;
            addDiagnostic("required capability '" + capability + "' is unavailable at runtime");
        }
    }
    for (const std::string& capability : result.profile.optionalUnverified) {
        if (!capabilityAvailableFromProbe(capability, probe)) {
            if (capability == "rknn_sdk") {
                addDiagnostic("optional capability 'rknn_sdk' (RKNN SDK) not detected; RKNN inference remains "
                              "unavailable and unverified (inferenceCapabilityAvailable=false)");
            } else if (capability == "rga") {
                addDiagnostic("optional capability 'rga' (RGA) not detected; RGA remains unavailable and unverified");
            } else {
                addDiagnostic("optional capability '" + capability + "' not detected; remains unavailable/unverified");
            }
        }
    }
    result.runtimeReady = runtimeStatus.isOk() && requiredSatisfied;
    return result;
}

PlatformResolution resolveCurrentPlatformProfile(const Path& platformConfigDir) {
    const auto platform = PlatformFactory::createPlatform();
    return resolvePlatformProfile(platformConfigDir, config::kPlatform, platform->info(), platform->validateRuntime());
}

AirframeProfile loadAirframeProfile(const Path& platformConfigDir, std::string_view name) {
    const Path file = platformConfigDir / "airframes" / (std::string(name) + ".yaml");
    validateNameToken(name, file, "name");
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    AirframeProfile profile;
    profile.sourcePath = file;
    profile.name = requireString(root, file, "", "name");
    if (profile.name != name) {
        fail(file, "name", "declared airframe '" + profile.name + "' does not match requested '" +
                              std::string(name) + "'");
    }
    profile.status = requireString(root, file, "", "status");
    profile.kind = requireString(root, file, "", "kind");
    if (profile.kind == "sih_cad") {
        checkKeys(root, file, "", {"schema", "name", "status", "kind", "assets", "model", "sih_clearance_m"});
        if (profile.status != "current") {
            fail(file, "status", "kind 'sih_cad' requires status 'current'");
        }
        profile.assets = requireString(root, file, "", "assets");
        profile.model = requireString(root, file, "", "model");
        const double clearance = requireNumber(root, file, "", "sih_clearance_m");
        if (clearance < 0.0 || clearance > kMaxSihClearanceM) {
            fail(file, "sih_clearance_m", "must be within [0, 0.05] m (SIH contact offset)");
        }
        profile.sihClearanceM = clearance;
    } else if (profile.kind == "legacy_sih_linear") {
        checkKeys(root, file, "",
                  {"schema", "name", "status", "kind", "assets", "mass_kg", "thrust_n", "torque_ratio"});
        if (profile.status != "legacy_simulation_only") {
            fail(file, "status", "kind 'legacy_sih_linear' requires status 'legacy_simulation_only'");
        }
        profile.assets = requireString(root, file, "", "assets");
        const double mass = requireNumber(root, file, "", "mass_kg");
        const double thrust = requireNumber(root, file, "", "thrust_n");
        const double torque = requireNumber(root, file, "", "torque_ratio");
        if (mass <= 0.0) {
            fail(file, "mass_kg", "must be > 0");
        }
        if (thrust <= 0.0) {
            fail(file, "thrust_n", "must be > 0");
        }
        if (torque < 0.0) {
            fail(file, "torque_ratio", "must be >= 0");
        }
        const double hoverFraction = mass * kGravityMps2 / (4.0 * thrust);
        if (hoverFraction >= kMaxSihHoverThrustFraction) {
            fail(file, "thrust_n", "hover thrust fraction " + std::to_string(hoverFraction) +
                                       " must be < 0.78 (SIH attitude setpoint limit)");
        }
        profile.massKg = mass;
        profile.thrustN = thrust;
        profile.torqueRatio = torque;
    } else {
        fail(file, "kind", "expected sih_cad or legacy_sih_linear, got '" + profile.kind + "'");
    }
    return profile;
}

AirframeProfile loadAirframeProfileForVehicle(const Path& platformConfigDir, std::uint32_t vehicleId) {
    const Path indexFile = platformConfigDir / "airframes" / "index.yaml";
    const YAML::Node root = loadYamlFile(indexFile);
    requireMapping(root, indexFile, "<root>");
    checkKeys(root, indexFile, "", {"schema", "default", "vehicles", "profiles"});
    const std::int64_t schema = requireInt(root, indexFile, "", "schema");
    if (schema != 1) {
        fail(indexFile, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    const YAML::Node profiles = requireNode(root, indexFile, "", "profiles");
    requireMapping(profiles, indexFile, "profiles");
    std::set<std::string> profileNames;
    for (const auto& entry : profiles) {
        if (!entry.first.IsScalar()) {
            fail(indexFile, "profiles", "profile names must be scalar strings");
        }
        const std::string profileName = entry.first.Scalar();
        validateNameToken(profileName, indexFile, "profiles." + profileName);
        if (!profileNames.insert(profileName).second) {
            fail(indexFile, "profiles." + profileName, "duplicate profile");
        }
        if (!entry.second.IsScalar()) {
            fail(indexFile, "profiles." + profileName, "expected a relative YAML path");
        }
        const std::string relative = trimmed(entry.second.Scalar());
        const Path relativePath(relative);
        if (relative.empty() || relativePath.is_absolute() || relative.find("..") != std::string::npos) {
            fail(indexFile, "profiles." + profileName, "must be a relative path without '..'");
        }
        std::error_code statError;
        if (!std::filesystem::is_regular_file(platformConfigDir / relativePath, statError) || statError) {
            fail(indexFile, "profiles." + profileName, "referenced profile file does not exist: " + relative);
        }
    }
    const std::string defaultName = requireString(root, indexFile, "", "default");
    if (profileNames.count(defaultName) == 0) {
        fail(indexFile, "default", "default airframe '" + defaultName + "' is not listed in profiles");
    }
    const YAML::Node vehicles = requireNode(root, indexFile, "", "vehicles");
    requireMapping(vehicles, indexFile, "vehicles");
    std::map<std::uint32_t, std::string> airframeByVehicle;
    for (const auto& entry : vehicles) {
        if (!entry.first.IsScalar()) {
            fail(indexFile, "vehicles", "vehicle ids must be scalar strings");
        }
        const std::string idText = trimmed(entry.first.Scalar());
        std::uint64_t idValue = 0;
        const auto [pointer, parseError] = std::from_chars(idText.data(), idText.data() + idText.size(), idValue);
        if (idText.empty() || parseError != std::errc{} || pointer != idText.data() + idText.size() || idValue == 0 ||
            idValue > std::numeric_limits<std::uint32_t>::max()) {
            fail(indexFile, "vehicles." + idText, "vehicle id must be a positive decimal integer");
        }
        if (airframeByVehicle.count(static_cast<std::uint32_t>(idValue)) != 0) {
            fail(indexFile, "vehicles." + idText, "duplicate vehicle id");
        }
        if (!entry.second.IsScalar()) {
            fail(indexFile, "vehicles." + idText, "expected an airframe profile name");
        }
        const std::string selectedName = trimmed(entry.second.Scalar());
        if (profileNames.count(selectedName) == 0) {
            fail(indexFile, "vehicles." + idText,
                 "airframe profile '" + selectedName + "' is not listed in profiles");
        }
        airframeByVehicle.emplace(static_cast<std::uint32_t>(idValue), selectedName);
    }
    const auto selected = airframeByVehicle.find(vehicleId);
    if (selected == airframeByVehicle.end()) {
        fail(indexFile, "vehicles",
             "vehicle " + std::to_string(vehicleId) + " has no airframe mapping; add verified data before use");
    }
    return loadAirframeProfile(platformConfigDir, selected->second);
}

AirframeProfile loadCurrentAirframeProfile(const Path& platformConfigDir) {
    return loadAirframeProfileForVehicle(platformConfigDir, config::kVehicleId);
}

namespace {

std::optional<std::string> environmentOptional(const char* name) {
    const char* value = std::getenv(name);
    if (value == nullptr) {
        return std::nullopt;
    }
    return std::string(value);
}

std::uint32_t parseSeedText(std::string_view text, const Path& file, std::string_view key, const std::string& origin) {
    const std::string_view value = trimView(text);
    std::uint64_t parsed = 0;
    const auto [pointer, error] = std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (value.empty() || error != std::errc{} || pointer != value.data() + value.size() ||
        parsed > std::numeric_limits<std::uint32_t>::max()) {
        fail(file, key, "invalid " + origin + " seed '" + std::string(value) +
                            "': expected an unsigned 32-bit integer");
    }
    return static_cast<std::uint32_t>(parsed);
}

struct ComputeParamSpec {
    std::string_view name;
    ComputeValueKind kind;
    double minimum{0.0};
    bool exclusiveMinimum{false};
};

/// 旧 compute_profile.py 的 VIO_BUDGET / multi_threading 覆盖键；数值来自旧实现，不新增调参。
constexpr std::array<ComputeParamSpec, 15> kVisionVioSpecs{{
    {"max_cameras", ComputeValueKind::Integer, 1.0, false},
    {"use_stereo", ComputeValueKind::Boolean, 0.0, false},
    {"use_klt", ComputeValueKind::Boolean, 0.0, false},
    {"num_pts", ComputeValueKind::Integer, 1.0, false},
    {"max_clones", ComputeValueKind::Integer, 0.0, false},
    {"max_slam", ComputeValueKind::Integer, 0.0, false},
    {"max_msckf_in_update", ComputeValueKind::Integer, 0.0, false},
    {"num_opencv_threads", ComputeValueKind::Integer, 0.0, false},
    {"track_frequency", ComputeValueKind::Number, 0.0, false},
    {"downsample_cameras", ComputeValueKind::Boolean, 0.0, false},
    {"use_aruco", ComputeValueKind::Boolean, 0.0, false},
    {"save_total_state", ComputeValueKind::Boolean, 0.0, false},
    {"record_timing_information", ComputeValueKind::Boolean, 0.0, false},
    {"multi_threading_subs", ComputeValueKind::Boolean, 0.0, false},
    {"multi_threading_pubs", ComputeValueKind::Boolean, 0.0, false},
}};

/// 旧 tagComputeProfile("balanced"/"basic") 的 VIO 覆盖键。
constexpr std::array<ComputeParamSpec, 11> kTagVioSpecs{{
    {"max_clones", ComputeValueKind::Integer, 0.0, false},
    {"num_pts", ComputeValueKind::Integer, 1.0, false},
    {"max_slam", ComputeValueKind::Integer, 0.0, false},
    {"max_msckf_in_update", ComputeValueKind::Integer, 0.0, false},
    {"multi_threading_subs", ComputeValueKind::Boolean, 0.0, false},
    {"graceful_shutdown", ComputeValueKind::Boolean, 0.0, false},
    {"visual_update_timeout_s", ComputeValueKind::Number, 0.0, false},
    {"stereo_geometry_check", ComputeValueKind::Boolean, 0.0, false},
    {"try_zupt", ComputeValueKind::Boolean, 0.0, false},
    {"init_wait_for_motion", ComputeValueKind::Boolean, 0.0, false},
    {"init_window_time", ComputeValueKind::Number, 0.0, true},
}};
constexpr std::array<ComputeParamSpec, 1> kTagStereoSpecs{{{"rate_hz", ComputeValueKind::Number, 0.0, true}}};
constexpr std::array<ComputeParamSpec, 1> kTagDepthSpecs{{
    {"max_processing_rate_hz", ComputeValueKind::Number, 0.0, false}}};
constexpr std::array<ComputeParamSpec, 1> kTagDownwardSpecs{{
    {"publish_rate_hz", ComputeValueKind::Number, 0.0, true}}};

ComputeValue parseComputeValue(const YAML::Node& node, const ComputeParamSpec& spec, const Path& file,
                               const std::string& key) {
    ComputeValue value;
    value.kind = spec.kind;
    if (!node.IsScalar()) {
        fail(file, key, "expected a scalar value");
    }
    if (spec.kind == ComputeValueKind::Boolean) {
        const std::string text = trimmed(node.Scalar());
        if (text != "true" && text != "false") {
            fail(file, key, "expected true or false, got '" + text + "'");
        }
        value.booleanValue = text == "true";
        return value;
    }
    if (spec.kind == ComputeValueKind::Integer) {
        const std::string_view text = trimView(node.Scalar());
        std::int64_t parsed = 0;
        const auto [pointer, error] = std::from_chars(text.data(), text.data() + text.size(), parsed);
        if (text.empty() || error != std::errc{} || pointer != text.data() + text.size()) {
            fail(file, key, "expected an integer, got '" + std::string(text) + "'");
        }
        const double asDouble = static_cast<double>(parsed);
        if (asDouble < spec.minimum || (spec.exclusiveMinimum && asDouble <= spec.minimum)) {
            fail(file, key, "integer " + std::to_string(parsed) + " is below the allowed minimum");
        }
        value.integerValue = parsed;
        return value;
    }
    const double parsed = parseNumberNode(node, file, key);
    if (parsed < spec.minimum || (spec.exclusiveMinimum && parsed <= spec.minimum)) {
        fail(file, key, "number " + std::to_string(parsed) + " is below the allowed minimum");
    }
    value.numberValue = parsed;
    return value;
}

std::map<std::string, ComputeValue> parseComputeSection(const YAML::Node& section, const Path& file,
                                                        std::string_view prefix,
                                                        std::span<const ComputeParamSpec> specs) {
    requireMapping(section, file, prefix);
    std::map<std::string, ComputeValue> values;
    std::set<std::string> seen;
    for (const auto& entry : section) {
        if (!entry.first.IsScalar()) {
            fail(file, prefix, "parameter names must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            fail(file, joinKey(prefix, key), "duplicate key");
        }
        const auto spec = std::find_if(specs.begin(), specs.end(),
                                       [&key](const ComputeParamSpec& candidate) { return candidate.name == key; });
        const std::string fullKey = joinKey(prefix, key);
        if (spec == specs.end()) {
            fail(file, fullKey, "unknown compute parameter");
        }
        values.emplace(key, parseComputeValue(entry.second, *spec, file, fullKey));
    }
    return values;
}

void requireExactComputeProfiles(const YAML::Node& groupNode, const Path& file, std::string_view groupName,
                                 std::initializer_list<std::string_view> expected) {
    requireMapping(groupNode, file, groupName);
    std::set<std::string> seen;
    for (const auto& entry : groupNode) {
        if (!entry.first.IsScalar()) {
            fail(file, groupName, "profile names must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            fail(file, joinKey(groupName, key), "duplicate profile");
        }
        const bool known = std::any_of(expected.begin(), expected.end(),
                                       [&key](std::string_view candidate) { return candidate == key; });
        if (!known) {
            fail(file, joinKey(groupName, key), "unknown compute profile name");
        }
    }
    for (const std::string_view expectedName : expected) {
        if (seen.count(std::string(expectedName)) == 0) {
            fail(file, groupName, "missing compute profile '" + std::string(expectedName) + "'");
        }
    }
}

}  // namespace

SensorSimulationProfile loadSensorSimulationProfile(const Path& platformConfigDir, std::string_view profileOverride,
                                                    std::optional<std::uint32_t> seedOverride) {
    const Path file = platformConfigDir / "sensors" / "simulation.yaml";
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    checkKeys(root, file, "",
              {"schema", "name", "default_profile", "seed", "factors", "scale_sigma", "flow_bias_rad_s",
               "flow_sigma_rad_s", "imu_bias", "imu_drift", "correlation_s"});
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    SensorSimulationProfile profile;
    profile.sourcePath = file;
    profile.name = requireString(root, file, "", "name");
    if (profile.name != "simulation") {
        fail(file, "name", "expected 'simulation', got '" + profile.name + "'");
    }
    const std::string defaultProfile = requireString(root, file, "", "default_profile");
    const std::uint32_t defaultSeed = static_cast<std::uint32_t>(
        requireInt(root, file, "", "seed", 0, std::numeric_limits<std::uint32_t>::max()));
    const YAML::Node factorsNode = requireNode(root, file, "", "factors");
    requireMapping(factorsNode, file, "factors");
    checkKeys(factorsNode, file, "factors", {"baseline", "nominal", "stress"});
    constexpr std::array<std::string_view, 3> kFactorNames{"baseline", "nominal", "stress"};
    for (const std::string_view factorName : kFactorNames) {
        const double value = requireNumber(factorsNode, file, "factors", factorName);
        if (value < 0.0) {
            fail(file, joinKey("factors", factorName), "must be >= 0");
        }
        profile.factors.emplace(std::string(factorName), value);
    }
    if (profile.factors.at("baseline") != 0.0) {
        fail(file, "factors.baseline", "must be 0.0 (baseline disables sensor errors)");
    }
    if (profile.factors.at("nominal") <= 0.0) {
        fail(file, "factors.nominal", "must be > 0");
    }
    if (profile.factors.find(defaultProfile) == profile.factors.end()) {
        fail(file, "default_profile",
             "unknown factor profile '" + defaultProfile + "'; expected baseline, nominal or stress");
    }
    profile.scaleSigma = requireNumber(root, file, "", "scale_sigma");
    if (profile.scaleSigma < 0.0) {
        fail(file, "scale_sigma", "must be >= 0");
    }
    profile.flowBiasRadS = requireNumber(root, file, "", "flow_bias_rad_s");
    if (profile.flowBiasRadS < 0.0) {
        fail(file, "flow_bias_rad_s", "must be >= 0");
    }
    profile.flowSigmaRadS = requireNumber(root, file, "", "flow_sigma_rad_s");
    if (profile.flowSigmaRadS < 0.0) {
        fail(file, "flow_sigma_rad_s", "must be >= 0");
    }
    const std::vector<double> imuBias = requireNumberVector(root, file, "", "imu_bias", 2);
    for (std::size_t index = 0; index < imuBias.size(); ++index) {
        if (imuBias[index] < 0.0) {
            fail(file, indexKey("imu_bias", index), "must be >= 0");
        }
    }
    profile.imuBias = {imuBias[0], imuBias[1]};
    const std::vector<double> imuDrift = requireNumberVector(root, file, "", "imu_drift", 2);
    for (std::size_t index = 0; index < imuDrift.size(); ++index) {
        if (imuDrift[index] < 0.0) {
            fail(file, indexKey("imu_drift", index), "must be >= 0");
        }
    }
    profile.imuDrift = {imuDrift[0], imuDrift[1]};
    profile.correlationS = requireNumber(root, file, "", "correlation_s");
    if (profile.correlationS <= 0.0) {
        fail(file, "correlation_s", "must be > 0");
    }

    // 旧 SensorErrors.configured()：环境变量覆盖默认档位与 seed；显式参数优先（便于调用方/测试注入）。
    std::string selected = trimmed(profileOverride);
    if (selected.empty()) {
        const auto envProfile = environmentOptional("BB_SENSOR_PROFILE");
        selected = envProfile.has_value() ? trimmed(*envProfile) : defaultProfile;
    }
    if (profile.factors.find(selected) == profile.factors.end()) {
        fail(file, "profile", "unknown sensor profile '" + selected +
                                  "'; expected baseline, nominal or stress");
    }
    std::uint32_t selectedSeed = defaultSeed;
    if (seedOverride.has_value()) {
        selectedSeed = *seedOverride;
    } else if (const auto envSeed = environmentOptional("BB_SENSOR_SEED"); envSeed.has_value()) {
        selectedSeed = parseSeedText(*envSeed, file, "BB_SENSOR_SEED", "BB_SENSOR_SEED");
    }
    profile.selectedProfile = selected;
    profile.seed = selectedSeed;
    profile.factor = profile.factors.at(selected);
    return profile;
}

EnvironmentProfile loadEnvironmentProfile(const Path& platformConfigDir, std::string_view name) {
    const Path file = platformConfigDir / "environments" / (std::string(name) + ".yaml");
    validateNameToken(name, file, "name");
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    EnvironmentProfile profile;
    profile.sourcePath = file;
    profile.name = requireString(root, file, "", "name");
    if (profile.name != name) {
        fail(file, "name", "declared environment '" + profile.name + "' does not match requested '" +
                              std::string(name) + "'");
    }
    profile.kind = requireString(root, file, "", "kind");
    if (profile.kind == "arena") {
        checkKeys(root, file, "", {"schema", "name", "kind", "home_enu_m", "min_agl_m"});
        const std::vector<double> home = requireNumberVector(root, file, "", "home_enu_m", 3);
        profile.homeEnuM = std::array<double, 3>{home[0], home[1], home[2]};
        profile.minAglM = requireNumber(root, file, "", "min_agl_m");
        if (*profile.minAglM <= 0.0) {
            fail(file, "min_agl_m", "must be > 0");
        }
    } else if (profile.kind == "flat") {
        checkKeys(root, file, "",
                  {"schema", "name", "kind", "x_m", "y_m", "height_m", "speed_mps", "hold_s", "yaw_deg"});
        profile.xM = requireRange(root, file, "", "x_m");
        profile.yM = requireRange(root, file, "", "y_m");
        profile.heightM = requireRange(root, file, "", "height_m");
        profile.speedMps = requireRange(root, file, "", "speed_mps");
        profile.holdS = requireRange(root, file, "", "hold_s");
        profile.yawDeg = requireRange(root, file, "", "yaw_deg");
        if (profile.heightM->minValue < 0.0) {
            fail(file, "height_m", "minimum height must be >= 0");
        }
        if (profile.speedMps->minValue <= 0.0) {
            fail(file, "speed_mps", "minimum speed must be > 0");
        }
        if (profile.holdS->minValue < 0.0) {
            fail(file, "hold_s", "minimum hold time must be >= 0");
        }
        if (profile.yawDeg->minValue < -360.0 || profile.yawDeg->maxValue > 360.0) {
            fail(file, "yaw_deg", "yaw bounds must stay within [-360, 360] degrees");
        }
    } else {
        fail(file, "kind", "expected arena or flat, got '" + profile.kind + "'");
    }
    return profile;
}

ComputeProfile loadComputeProfile(const Path& platformConfigDir, ComputeProfileGroup group, std::string_view name) {
    const Path file = platformConfigDir / "compute" / "profiles.yaml";
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    checkKeys(root, file, "", {"schema", "defaults", "vision", "tag"});
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    const YAML::Node defaultsNode = requireNode(root, file, "", "defaults");
    requireMapping(defaultsNode, file, "defaults");
    checkKeys(defaultsNode, file, "defaults", {"vision", "tag"});
    const std::string defaultVision = requireString(defaultsNode, file, "defaults", "vision");
    const std::string defaultTag = requireString(defaultsNode, file, "defaults", "tag");

    const YAML::Node visionNode = requireNode(root, file, "", "vision");
    const YAML::Node tagNode = requireNode(root, file, "", "tag");
    requireExactComputeProfiles(visionNode, file, "vision", {"mono_budget", "calibrated"});
    requireExactComputeProfiles(tagNode, file, "tag", {"configured", "balanced", "basic"});

    std::map<std::string, ComputeProfile> visionProfiles;
    for (const auto& entry : visionNode) {
        const std::string profileName = entry.first.Scalar();
        const std::string prefix = "vision." + profileName;
        const YAML::Node node = entry.second;
        requireMapping(node, file, prefix);
        checkKeys(node, file, prefix, {"require_mono_config", "source_rate_limited_track_frequency", "vio"});
        ComputeProfile profile;
        profile.name = profileName;
        profile.group = ComputeProfileGroup::Vision;
        profile.sourcePath = file;
        profile.requireMonoConfig = requireBool(node, file, prefix, "require_mono_config");
        profile.sourceRateLimitedTrackFrequency =
            requireNumber(node, file, prefix, "source_rate_limited_track_frequency");
        if (profile.sourceRateLimitedTrackFrequency < 0.0) {
            fail(file, prefix + ".source_rate_limited_track_frequency", "must be >= 0");
        }
        profile.vio = parseComputeSection(requireNode(node, file, prefix, "vio"), file, prefix + ".vio",
                                          kVisionVioSpecs);
        visionProfiles.emplace(profileName, std::move(profile));
    }
    std::map<std::string, ComputeProfile> tagProfiles;
    for (const auto& entry : tagNode) {
        const std::string profileName = entry.first.Scalar();
        const std::string prefix = "tag." + profileName;
        const YAML::Node node = entry.second;
        requireMapping(node, file, prefix);
        checkKeys(node, file, prefix,
                  {"source_rate_limited_track_frequency", "vio", "stereo", "depth", "downward"});
        ComputeProfile profile;
        profile.name = profileName;
        profile.group = ComputeProfileGroup::Tag;
        profile.sourcePath = file;
        profile.sourceRateLimitedTrackFrequency =
            requireNumber(node, file, prefix, "source_rate_limited_track_frequency");
        if (profile.sourceRateLimitedTrackFrequency < 0.0) {
            fail(file, prefix + ".source_rate_limited_track_frequency", "must be >= 0");
        }
        profile.vio = parseComputeSection(requireNode(node, file, prefix, "vio"), file, prefix + ".vio",
                                          kTagVioSpecs);
        profile.stereo = parseComputeSection(requireNode(node, file, prefix, "stereo"), file, prefix + ".stereo",
                                             kTagStereoSpecs);
        profile.depth = parseComputeSection(requireNode(node, file, prefix, "depth"), file, prefix + ".depth",
                                            kTagDepthSpecs);
        profile.downward = parseComputeSection(requireNode(node, file, prefix, "downward"), file,
                                               prefix + ".downward", kTagDownwardSpecs);
        tagProfiles.emplace(profileName, std::move(profile));
    }
    if (visionProfiles.count(defaultVision) == 0) {
        fail(file, "defaults.vision",
             "default vision profile '" + defaultVision + "' is not defined");
    }
    if (tagProfiles.count(defaultTag) == 0) {
        fail(file, "defaults.tag", "default tag profile '" + defaultTag + "' is not defined");
    }

    const std::string requested = trimmed(name);
    const std::string groupName = group == ComputeProfileGroup::Vision ? "vision" : "tag";
    const std::string selected = requested.empty()
                                     ? (group == ComputeProfileGroup::Vision ? defaultVision : defaultTag)
                                     : requested;
    const auto& profiles = group == ComputeProfileGroup::Vision ? visionProfiles : tagProfiles;
    const auto found = profiles.find(selected);
    if (found == profiles.end()) {
        const std::string allowed = group == ComputeProfileGroup::Vision ? "mono_budget or calibrated"
                                                                          : "configured, balanced or basic";
        fail(file, groupName, "unknown " + groupName + " compute profile '" + selected + "'; expected " + allowed);
    }
    return found->second;
}

HardwareAdmissionProfile loadHardwareAdmissionProfile(const Path& platformConfigDir) {
    const Path file = platformConfigDir / "hardware" / "admission.yaml";
    const YAML::Node root = loadYamlFile(file);
    requireMapping(root, file, "<root>");
    checkKeys(root, file, "", {"schema", "name", "fcu_url", "files", "extrinsics", "live_admission"});
    const std::int64_t schema = requireInt(root, file, "", "schema");
    if (schema != 1) {
        fail(file, "schema", "expected schema 1, got " + std::to_string(schema));
    }
    HardwareAdmissionProfile profile;
    profile.sourcePath = file;
    profile.name = requireString(root, file, "", "name");
    const YAML::Node fcu = requireNode(root, file, "", "fcu_url");
    requireMapping(fcu, file, "fcu_url");
    checkKeys(fcu, file, "fcu_url", {"allow_empty", "reject_loopback_udp"});
    profile.allowEmptyFcuUrl = requireBool(fcu, file, "fcu_url", "allow_empty");
    profile.rejectLoopbackUdp = requireBool(fcu, file, "fcu_url", "reject_loopback_udp");
    const YAML::Node files = requireNode(root, file, "", "files");
    requireMapping(files, file, "files");
    checkKeys(files, file, "files", {"require_existing", "reject_path_markers"});
    profile.requireExistingFiles = requireBool(files, file, "files", "require_existing");
    profile.rejectPathMarkers = requireStringList(files, file, "files", "reject_path_markers", true);
    const YAML::Node extrinsics = requireNode(root, file, "", "extrinsics");
    requireMapping(extrinsics, file, "extrinsics");
    checkKeys(extrinsics, file, "extrinsics", {"require_origin", "reject_source_markers"});
    profile.requireExtrinsicsOrigin = requireBool(extrinsics, file, "extrinsics", "require_origin");
    profile.rejectExtrinsicsSourceMarkers =
        requireStringList(extrinsics, file, "extrinsics", "reject_source_markers", true);
    const YAML::Node live = requireNode(root, file, "", "live_admission");
    requireMapping(live, file, "live_admission");
    checkKeys(live, file, "live_admission", {"allow_flight_trial_for"});
    profile.allowFlightTrialFor = requireStringList(live, file, "live_admission", "allow_flight_trial_for", false);
    for (const std::string& mode : profile.allowFlightTrialFor) {
        if (mode != "companion_attitude" && mode != "px4_velocity") {
            fail(file, "live_admission.allow_flight_trial_for",
                 "unsupported control mode '" + mode + "'; expected companion_attitude or px4_velocity");
        }
    }
    return profile;
}

HardwareAdmissionResult validateHardwareAdmission(const HardwareAdmissionProfile& profile,
                                                  const HardwareAdmissionRequest& request) {
    const auto reject = [&profile](const std::string& detail) {
        throw PlatformProfileError("hardware admission error [file=" + profile.sourcePath.string() + "]: " + detail);
    };
    const std::string controlMode = trimmed(request.controlMode);
    if (controlMode != "companion_attitude" && controlMode != "px4_velocity") {
        reject("control_mode must be companion_attitude or px4_velocity, got '" + controlMode + "'");
    }
    const std::string fcuUrl = trimmed(request.fcuUrl);
    if (fcuUrl.empty()) {
        if (!profile.allowEmptyFcuUrl) {
            reject("实机入口必须提供实际 fcu_url；SIH 使用单独入口");
        }
    } else if (profile.rejectLoopbackUdp && fcuUrl.rfind("udp://127.0.0.1", 0) == 0) {
        reject("实机入口必须提供实际 fcu_url；SIH 使用单独入口");
    }
    HardwareAdmissionResult result;
    for (const HardwareFileDescriptor& file : request.files) {
        if (trimView(file.label).empty()) {
            reject("hardware file label must not be empty");
        }
        std::error_code statError;
        const bool exists = std::filesystem::is_regular_file(file.path, statError);
        if (profile.requireExistingFiles && (statError || !exists)) {
            reject(file.label + " 不存在: " + file.path.string());
        }
        const std::string pathText = file.path.string();
        for (const std::string& marker : profile.rejectPathMarkers) {
            if (pathText.find(marker) != std::string::npos) {
                reject(file.label + " 是合成配置: " + pathText);
            }
        }
        result.checkedFiles.push_back(file.path);
    }
    const std::string source = trimmed(request.extrinsicsSource);
    const bool sourceRejected =
        source.empty() ||
        std::any_of(profile.rejectExtrinsicsSourceMarkers.begin(), profile.rejectExtrinsicsSourceMarkers.end(),
                    [&source](const std::string& marker) { return source.find(marker) != std::string::npos; });
    if (sourceRejected || (profile.requireExtrinsicsOrigin && !request.hasExtrinsicsOrigin)) {
        reject("实机外参必须给出 T_I_B 和实测 source");
    }
    result.extrinsicsSource = source;
    const bool verified = request.hardwareVerified && !trimView(request.verificationEvidence).empty();
    const bool trial = request.flightTrialAuthorized &&
                       std::find(profile.allowFlightTrialFor.begin(), profile.allowFlightTrialFor.end(),
                                 controlMode) != profile.allowFlightTrialFor.end();
    if (request.live && !(verified || trial)) {
        const std::string label = controlMode == "px4_velocity" ? "速度导引参数" : "姿态控制参数";
        reject(label + "尚未实测确认；只允许 dry-run");
    }
    result.hardwareVerified = verified;
    result.flightTrialAuthorized = trial;
    return result;
}

}  // namespace boomBirds
