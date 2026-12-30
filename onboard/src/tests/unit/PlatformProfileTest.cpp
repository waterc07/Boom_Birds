#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "config/ProjectConfig.hpp"
#include "hal/interface/IPlatform.hpp"
#include "hal/interface/PlatformFactory.hpp"
#include "hal/raspberry_pi/PlatformProfile.hpp"
#include "hal/raspberry_pi/RaspberryPiPlatform.hpp"
#include "hal/rk3576/Rk3576Platform.hpp"

namespace boomBirds {
namespace {

using Path = std::filesystem::path;

Path onboardRoot() { return BB_ONBOARD_SOURCE_DIR; }
Path platformConfigDir() { return onboardRoot() / "config" / "platform"; }

std::string readText(const Path& file) {
    std::ifstream stream(file, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
}

void writeText(const Path& file, const std::string& content) {
    std::error_code error;
    std::filesystem::create_directories(file.parent_path(), error);
    std::ofstream stream(file, std::ios::binary | std::ios::trunc);
    stream << content;
}

bool replaceOnce(const Path& file, const std::string& from, const std::string& to) {
    std::string text = readText(file);
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        return false;
    }
    text.replace(position, from.size(), to);
    writeText(file, text);
    return true;
}

class TempDir {
public:
    TempDir() {
        static std::uint64_t counter = 0;
        const auto stamp = static_cast<std::uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        path_ = std::filesystem::temp_directory_path() /
                ("bb-platform-profile-" + std::to_string(stamp) + "-" + std::to_string(counter++));
        std::error_code error;
        std::filesystem::remove_all(path_, error);
        std::filesystem::create_directories(path_, error);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    [[nodiscard]] const Path& path() const { return path_; }

private:
    Path path_;
};

/// 复制真实 config/platform 到临时目录，用于篡改/缺文件拒绝测试；不修改仓库配置。
Path copyConfigTo(const TempDir& temp) {
    const Path target = temp.path() / "platform";
    std::filesystem::copy(platformConfigDir(), target, std::filesystem::copy_options::recursive);
    return target;
}

class ScopedEnv {
public:
    explicit ScopedEnv(const char* name) : name_(name) {
        const char* value = std::getenv(name);
        if (value != nullptr) {
            hadValue_ = true;
            previous_ = value;
        }
        unsetenv(name);
    }
    ~ScopedEnv() {
        if (hadValue_) {
            setenv(name_.c_str(), previous_.c_str(), 1);
        } else {
            unsetenv(name_.c_str());
        }
    }
    ScopedEnv(const ScopedEnv&) = delete;
    ScopedEnv& operator=(const ScopedEnv&) = delete;
    void set(const std::string& value) { setenv(name_.c_str(), value.c_str(), 1); }
    void clear() { unsetenv(name_.c_str()); }

private:
    std::string name_;
    bool hadValue_{false};
    std::string previous_;
};

std::string profileError(const std::function<void()>& action) {
    try {
        action();
    } catch (const PlatformProfileError& error) {
        return error.what();
    } catch (const std::exception& error) {
        return std::string("UNEXPECTED_EXCEPTION: ") + error.what();
    }
    return {};
}

void expectRejected(const std::function<void()>& action, std::string_view needle) {
    const std::string message = profileError(action);
    EXPECT_FALSE(message.empty()) << "expected PlatformProfileError containing '" << needle << "'";
    EXPECT_EQ(message.rfind("UNEXPECTED_EXCEPTION", 0), std::string::npos) << message;
    EXPECT_NE(message.find(needle), std::string::npos) << "message: " << message;
}

bool containsValue(const std::vector<std::string>& values, std::string_view needle) {
    return std::any_of(values.begin(), values.end(),
                       [needle](const std::string& value) { return value == needle; });
}

bool anyDiagnosticContains(const std::vector<std::string>& diagnostics, std::string_view needle) {
    return std::any_of(diagnostics.begin(), diagnostics.end(),
                       [needle](const std::string& value) { return value.find(needle) != std::string::npos; });
}

void expectInt(const std::map<std::string, ComputeValue>& values, const std::string& key, std::int64_t expected) {
    const auto found = values.find(key);
    ASSERT_NE(found, values.end()) << "missing compute parameter " << key;
    EXPECT_EQ(found->second.kind, ComputeValueKind::Integer) << key;
    EXPECT_EQ(found->second.integerValue, expected) << key;
}

void expectBool(const std::map<std::string, ComputeValue>& values, const std::string& key, bool expected) {
    const auto found = values.find(key);
    ASSERT_NE(found, values.end()) << "missing compute parameter " << key;
    EXPECT_EQ(found->second.kind, ComputeValueKind::Boolean) << key;
    EXPECT_EQ(found->second.booleanValue, expected) << key;
}

void expectNumber(const std::map<std::string, ComputeValue>& values, const std::string& key, double expected) {
    const auto found = values.find(key);
    ASSERT_NE(found, values.end()) << "missing compute parameter " << key;
    EXPECT_EQ(found->second.kind, ComputeValueKind::Number) << key;
    EXPECT_DOUBLE_EQ(found->second.numberValue, expected) << key;
}

}  // namespace

TEST(PlatformProfileTest, CurrentPlatformProfileMatchesCompiledPlatform) {
    const PlatformResolution resolution = resolveCurrentPlatformProfile(platformConfigDir());
    EXPECT_EQ(resolution.profile.platform, config::kPlatform);
    EXPECT_EQ(resolution.profile.name, config::platformName());
    EXPECT_EQ(resolution.probe.compiledPlatform, config::kPlatform);
    if (config::kPlatform == config::Platform::LinuxX86_64) {
        EXPECT_EQ(resolution.profile.role, "development_simulation");
        EXPECT_EQ(resolution.profile.targetArch, "x86_64");
        EXPECT_EQ(resolution.profile.cameraBackend, "unavailable");
        EXPECT_EQ(resolution.profile.inferenceBackend, "none");
        EXPECT_TRUE(resolution.profile.requiredForHardware.empty());
        EXPECT_TRUE(resolution.profile.optionalUnverified.empty());
        EXPECT_TRUE(resolution.runtimeStatus.isOk()) << resolution.runtimeStatus.message();
        EXPECT_TRUE(resolution.runtimeReady);
        EXPECT_TRUE(resolution.diagnostics.empty());
        EXPECT_FALSE(resolution.probe.cameraCapabilityAvailable);
        EXPECT_FALSE(resolution.probe.inferenceCapabilityAvailable);
    }
}

TEST(PlatformProfileTest, PlatformProfilesDeclareDeploymentDependencies) {
    for (const config::Platform platform : {config::Platform::LinuxX86_64, config::Platform::RaspberryPi5,
                                            config::Platform::Rk3576}) {
        const PlatformProfile profile = loadPlatformProfile(platformConfigDir(), platform);
        EXPECT_FALSE(profile.description.empty());
        for (const std::string_view package :
             {"cmake", "ninja-build", "g++", "libeigen3-dev", "libyaml-cpp-dev", "libopencv-dev", "libgtest-dev"}) {
            EXPECT_TRUE(containsValue(profile.buildPackages, package))
                << profile.name << " missing build package " << package;
        }
        for (const std::string_view package :
             {"ros-jazzy-ament-cmake", "ros-jazzy-rclcpp", "ros-jazzy-sensor-msgs", "ros-jazzy-mavros-msgs"}) {
            EXPECT_TRUE(containsValue(profile.rosPackages, package))
                << profile.name << " missing ROS package " << package;
        }
        EXPECT_TRUE(containsValue(profile.runtimePackages, "ros-jazzy-mavros")) << profile.name;
    }
    const PlatformProfile pi = loadPlatformProfile(platformConfigDir(), config::Platform::RaspberryPi5);
    EXPECT_EQ(pi.role, "onboard_target");
    EXPECT_EQ(pi.targetArch, "aarch64");
    EXPECT_EQ(pi.os, "ubuntu-24.04");
    EXPECT_EQ(pi.toolchain, "aarch64-linux-gnu");
    const PlatformProfile rk = loadPlatformProfile(platformConfigDir(), config::Platform::Rk3576);
    EXPECT_EQ(rk.role, "onboard_target");
    EXPECT_EQ(rk.targetArch, "aarch64");
    // RK3576 板卡/系统/工具链未确定：不得声称已选定 Ubuntu 或交叉工具链。
    EXPECT_EQ(rk.os, "tbd");
    EXPECT_EQ(rk.toolchain, "tbd");
}

TEST(PlatformProfileTest, InvalidPlatformAndMissingFilesAreRejected) {
    expectRejected([] { (void)loadPlatformProfile(platformConfigDir(), static_cast<config::Platform>(0)); },
                   "invalid Platform");
    TempDir missing;
    expectRejected([&missing] {
        (void)loadPlatformProfile(missing.path() / "does-not-exist", config::Platform::LinuxX86_64);
    }, "does not exist");
    TempDir temp;
    const Path configDir = copyConfigTo(temp);
    std::filesystem::remove(configDir / "platforms" / "rk3576.yaml");
    expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::Rk3576); }, "does not exist");
}

TEST(PlatformProfileTest, PlatformProfileRejectsMismatchUnknownKeysAndMissingFields) {
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "platforms" / "linux_x86_64.yaml",
                                "platform: linux_x86_64", "platform: rk3576"));
        expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::LinuxX86_64); },
                       "does not match requested");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "platforms" / "linux_x86_64.yaml",
                                "camera_backend: unavailable", "camera_backend: v4l2"));
        expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::LinuxX86_64); },
                       "must declare camera_backend");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "platforms" / "linux_x86_64.yaml", "schema: 1\n",
                                "schema: 1\nextra_key: 1\n"));
        expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::LinuxX86_64); },
                       "unknown key");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "platforms" / "linux_x86_64.yaml",
                                "role: development_simulation\n", ""));
        expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::LinuxX86_64); },
                       "role");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "platforms" / "rk3576.yaml",
                                "inference_backend: rknn_unavailable", "inference_backend: none"));
        expectRejected([&configDir] { (void)loadPlatformProfile(configDir, config::Platform::Rk3576); },
                       "must declare inference_backend");
    }
}

TEST(PlatformProfileTest, RaspberryPiProfileAndProbeReportMissingCamera) {
    const PlatformProfile profile = loadPlatformProfile(platformConfigDir(), config::Platform::RaspberryPi5);
    EXPECT_EQ(profile.role, "onboard_target");
    EXPECT_EQ(profile.targetArch, "aarch64");
    EXPECT_EQ(profile.cameraBackend, "v4l2");
    EXPECT_EQ(profile.inferenceBackend, "none");
    EXPECT_EQ(profile.requiredForHardware, std::vector<std::string>{"camera"});
    EXPECT_TRUE(profile.optionalUnverified.empty());

    RaspberryPiPlatform platform;
    const PlatformInfo probe = platform.info();
    const PlatformResolution resolution =
        resolvePlatformProfile(platformConfigDir(), config::Platform::RaspberryPi5, probe, platform.validateRuntime());
    EXPECT_FALSE(resolution.runtimeStatus.isOk());
    EXPECT_FALSE(resolution.runtimeReady);
    EXPECT_FALSE(resolution.probe.cameraCapabilityAvailable);
    EXPECT_FALSE(resolution.probe.inferenceCapabilityAvailable);
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "runtime validation failed"));
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "declared camera_backend 'v4l2' differs"));
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "required capability 'camera' is unavailable"));
}

TEST(PlatformProfileTest, Rk3576ProfileAndProbeReportMissingRknnAndRga) {
    const PlatformProfile profile = loadPlatformProfile(platformConfigDir(), config::Platform::Rk3576);
    EXPECT_EQ(profile.role, "onboard_target");
    EXPECT_EQ(profile.targetArch, "aarch64");
    EXPECT_EQ(profile.cameraBackend, "unavailable");
    EXPECT_EQ(profile.inferenceBackend, "rknn_unavailable");
    EXPECT_TRUE(profile.requiredForHardware.empty());
    EXPECT_EQ(profile.optionalUnverified, (std::vector<std::string>{"rknn_sdk", "rga"}));

    Rk3576Platform platform;
    const PlatformInfo probe = platform.info();
    const PlatformResolution resolution =
        resolvePlatformProfile(platformConfigDir(), config::Platform::Rk3576, probe, platform.validateRuntime());
    EXPECT_FALSE(resolution.runtimeStatus.isOk());
    EXPECT_FALSE(resolution.runtimeReady);
    EXPECT_FALSE(resolution.probe.cameraCapabilityAvailable);
    EXPECT_FALSE(resolution.probe.inferenceCapabilityAvailable);
    EXPECT_FALSE(resolution.probe.rknnSdkAvailable);
    EXPECT_FALSE(resolution.probe.rgaAvailable);
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "runtime validation failed"));
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "RKNN"));
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "RGA"));
    EXPECT_TRUE(anyDiagnosticContains(resolution.diagnostics, "not detected"));
}

TEST(PlatformProfileTest, SyntheticOkProbeControlsRuntimeReadiness) {
    // 仅用于验证解析器的就绪判定：构造代表目标板的探针数据，不宣称本机具备这些能力。
    PlatformInfo piProbe;
    piProbe.compiledPlatform = config::Platform::RaspberryPi5;
    piProbe.name = "raspberry_pi5";
    piProbe.cameraBackend = "v4l2";
    piProbe.inferenceBackend = "none";
    piProbe.cameraCapabilityAvailable = true;
    const PlatformResolution pi = resolvePlatformProfile(platformConfigDir(), config::Platform::RaspberryPi5, piProbe,
                                                         Status::ok());
    EXPECT_TRUE(pi.runtimeReady);
    EXPECT_TRUE(pi.diagnostics.empty());

    PlatformInfo rkProbe;
    rkProbe.compiledPlatform = config::Platform::Rk3576;
    rkProbe.name = "rk3576";
    rkProbe.cameraBackend = "unavailable";
    rkProbe.inferenceBackend = "rknn_unavailable";
    rkProbe.rknnSdkAvailable = true;
    rkProbe.rgaAvailable = true;
    const PlatformResolution rk =
        resolvePlatformProfile(platformConfigDir(), config::Platform::Rk3576, rkProbe, Status::ok());
    EXPECT_TRUE(rk.runtimeReady);
    EXPECT_TRUE(rk.diagnostics.empty());

    // 可选 RKNN/RGA 缺失只报告，不阻塞平台身份就绪，也不把推理标记为可用。
    PlatformInfo rkNoSdk = rkProbe;
    rkNoSdk.rknnSdkAvailable = false;
    rkNoSdk.rgaAvailable = false;
    const PlatformResolution rkWithoutOptional =
        resolvePlatformProfile(platformConfigDir(), config::Platform::Rk3576, rkNoSdk, Status::ok());
    EXPECT_TRUE(rkWithoutOptional.runtimeReady);
    EXPECT_FALSE(rkWithoutOptional.probe.inferenceCapabilityAvailable);
    EXPECT_TRUE(anyDiagnosticContains(rkWithoutOptional.diagnostics, "RKNN"));
    EXPECT_TRUE(anyDiagnosticContains(rkWithoutOptional.diagnostics, "RGA"));
}

TEST(PlatformProfileTest, AirframeIndexMapsVehicleOneToCurrent175g) {
    const AirframeProfile current = loadCurrentAirframeProfile(platformConfigDir());
    EXPECT_EQ(current.name, "175g");
    EXPECT_EQ(current.status, "current");
    EXPECT_EQ(current.kind, "sih_cad");
    EXPECT_EQ(current.assets, "bb_build/aircraft-175g-20261220-01");
    ASSERT_TRUE(current.model.has_value());
    EXPECT_EQ(*current.model, "aircraft_175g_collision");
    ASSERT_TRUE(current.sihClearanceM.has_value());
    EXPECT_DOUBLE_EQ(*current.sihClearanceM, 0.002);
    EXPECT_FALSE(current.massKg.has_value());
    EXPECT_EQ(loadAirframeProfileForVehicle(platformConfigDir(), 1).name, "175g");
    EXPECT_EQ(loadAirframeProfile(platformConfigDir(), "175g").name, "175g");
    expectRejected([] { (void)loadAirframeProfileForVehicle(platformConfigDir(), 2); },
                   "vehicle 2 has no airframe mapping");
    expectRejected([] { (void)loadAirframeProfile(platformConfigDir(), "missing"); }, "does not exist");
}

TEST(PlatformProfileTest, Legacy340gRemainsExplicitlySelectableAndKeepsOldValues) {
    const AirframeProfile legacy = loadAirframeProfile(platformConfigDir(), "340g");
    EXPECT_EQ(legacy.name, "340g");
    EXPECT_EQ(legacy.status, "legacy_simulation_only");
    EXPECT_EQ(legacy.kind, "legacy_sih_linear");
    EXPECT_EQ(legacy.assets,
              "/mnt/d/Users/Admin/Desktop/G-Master/Boom_Birds/artifacts/outputs/aircraft-340g-gazebo-20261120");
    ASSERT_TRUE(legacy.massKg.has_value());
    ASSERT_TRUE(legacy.thrustN.has_value());
    ASSERT_TRUE(legacy.torqueRatio.has_value());
    EXPECT_DOUBLE_EQ(*legacy.massKg, 0.34);
    EXPECT_DOUBLE_EQ(*legacy.thrustN, 1.495514125);
    EXPECT_DOUBLE_EQ(*legacy.torqueRatio, 0.016);
    EXPECT_FALSE(legacy.model.has_value());
    EXPECT_FALSE(legacy.sihClearanceM.has_value());
    const double hoverFraction = *legacy.massKg * 9.80665 / (4.0 * *legacy.thrustN);
    EXPECT_NEAR(hoverFraction, 0.5573, 1e-3);
    EXPECT_LT(hoverFraction, 0.78);
    // 当前 1 号机仍映射到 175g，不因 340g 可显式加载而改变。
    EXPECT_EQ(loadCurrentAirframeProfile(platformConfigDir()).name, "175g");
}

TEST(PlatformProfileTest, AirframeRejectsInvalidValuesAndBrokenIndex) {
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "airframes" / "175g.yaml", "sih_clearance_m: 0.002",
                                "sih_clearance_m: 0.5"));
        expectRejected([&configDir] { (void)loadAirframeProfile(configDir, "175g"); }, "sih_clearance_m");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "airframes" / "340g.yaml", "mass_kg: 0.34", "mass_kg: 2.0"));
        expectRejected([&configDir] { (void)loadAirframeProfile(configDir, "340g"); }, "hover thrust fraction");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "airframes" / "175g.yaml", "model: aircraft_175g_collision\n", ""));
        expectRejected([&configDir] { (void)loadAirframeProfile(configDir, "175g"); }, "model");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "airframes" / "index.yaml", "\"1\": 175g", "\"1\": missing"));
        expectRejected([&configDir] { (void)loadAirframeProfileForVehicle(configDir, 1); }, "not listed in profiles");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "airframes" / "index.yaml", "\"1\": 175g", "\"2\": 175g"));
        expectRejected([&configDir] { (void)loadAirframeProfileForVehicle(configDir, 1); }, "vehicle 1 has no airframe");
    }
}

TEST(PlatformProfileTest, SensorSimulationProfileDefaultsAndExplicitOverrides) {
    ScopedEnv profileEnv("BB_SENSOR_PROFILE");
    ScopedEnv seedEnv("BB_SENSOR_SEED");
    const SensorSimulationProfile defaults = loadSensorSimulationProfile(platformConfigDir());
    EXPECT_EQ(defaults.name, "simulation");
    EXPECT_EQ(defaults.selectedProfile, "nominal");
    EXPECT_EQ(defaults.seed, 27U);
    EXPECT_DOUBLE_EQ(defaults.factor, 1.0);
    EXPECT_DOUBLE_EQ(defaults.factors.at("baseline"), 0.0);
    EXPECT_DOUBLE_EQ(defaults.factors.at("nominal"), 1.0);
    EXPECT_DOUBLE_EQ(defaults.factors.at("stress"), 3.0);
    EXPECT_DOUBLE_EQ(defaults.scaleSigma, 0.008);
    EXPECT_DOUBLE_EQ(defaults.flowBiasRadS, 0.0015);
    EXPECT_DOUBLE_EQ(defaults.flowSigmaRadS, 0.008);
    EXPECT_DOUBLE_EQ(defaults.imuBias[0], 0.0015);
    EXPECT_DOUBLE_EQ(defaults.imuBias[1], 0.025);
    EXPECT_DOUBLE_EQ(defaults.imuDrift[0], 0.0004);
    EXPECT_DOUBLE_EQ(defaults.imuDrift[1], 0.006);
    EXPECT_DOUBLE_EQ(defaults.correlationS, 60.0);

    const SensorSimulationProfile stress = loadSensorSimulationProfile(platformConfigDir(), "stress", 99);
    EXPECT_EQ(stress.selectedProfile, "stress");
    EXPECT_EQ(stress.seed, 99U);
    EXPECT_DOUBLE_EQ(stress.factor, 3.0);
    const SensorSimulationProfile baseline = loadSensorSimulationProfile(platformConfigDir(), "baseline", 7);
    EXPECT_EQ(baseline.selectedProfile, "baseline");
    EXPECT_EQ(baseline.seed, 7U);
    EXPECT_DOUBLE_EQ(baseline.factor, 0.0);
    const SensorSimulationProfile trimmed = loadSensorSimulationProfile(platformConfigDir(), "  nominal  ", 5);
    EXPECT_EQ(trimmed.selectedProfile, "nominal");
    EXPECT_EQ(trimmed.seed, 5U);
}

TEST(PlatformProfileTest, SensorSimulationProfileEnvironmentOverridesAndRejections) {
    ScopedEnv profileEnv("BB_SENSOR_PROFILE");
    ScopedEnv seedEnv("BB_SENSOR_SEED");
    profileEnv.set("stress");
    seedEnv.set("28");
    const SensorSimulationProfile fromEnv = loadSensorSimulationProfile(platformConfigDir());
    EXPECT_EQ(fromEnv.selectedProfile, "stress");
    EXPECT_EQ(fromEnv.seed, 28U);
    EXPECT_DOUBLE_EQ(fromEnv.factor, 3.0);

    // 显式参数优先于环境变量（含非法环境值），便于调用方显式注入。
    profileEnv.set("bogus");
    seedEnv.set("abc");
    const SensorSimulationProfile explicitWins = loadSensorSimulationProfile(platformConfigDir(), "stress", 7);
    EXPECT_EQ(explicitWins.selectedProfile, "stress");
    EXPECT_EQ(explicitWins.seed, 7U);
    expectRejected([] { (void)loadSensorSimulationProfile(platformConfigDir()); }, "expected baseline, nominal or stress");

    profileEnv.set("nominal");
    seedEnv.set("abc");
    expectRejected([] { (void)loadSensorSimulationProfile(platformConfigDir()); }, "BB_SENSOR_SEED");
    seedEnv.set("4294967296");
    expectRejected([] { (void)loadSensorSimulationProfile(platformConfigDir()); }, "BB_SENSOR_SEED");
    seedEnv.clear();
    expectRejected([] { (void)loadSensorSimulationProfile(platformConfigDir(), "invalid", 1); },
                   "unknown sensor profile");
}

TEST(PlatformProfileTest, SensorProfileRejectsInvalidYaml) {
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "sensors" / "simulation.yaml",
                                "default_profile: nominal", "default_profile: extreme"));
        expectRejected([&configDir] { (void)loadSensorSimulationProfile(configDir); }, "default_profile");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "sensors" / "simulation.yaml", "scale_sigma: 0.008",
                                "scale_sigma: -0.008"));
        expectRejected([&configDir] { (void)loadSensorSimulationProfile(configDir); }, "scale_sigma");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "sensors" / "simulation.yaml", "baseline: 0.0", "baseline: 0.5"));
        expectRejected([&configDir] { (void)loadSensorSimulationProfile(configDir); }, "factors.baseline");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "sensors" / "simulation.yaml", "seed: 27", "seed: -1"));
        expectRejected([&configDir] { (void)loadSensorSimulationProfile(configDir); }, "seed");
    }
}

TEST(PlatformProfileTest, EnvironmentProfilesMatchOldValues) {
    const EnvironmentProfile arena = loadEnvironmentProfile(platformConfigDir(), "27uc");
    EXPECT_EQ(arena.name, "27uc");
    EXPECT_EQ(arena.kind, "arena");
    ASSERT_TRUE(arena.homeEnuM.has_value());
    EXPECT_DOUBLE_EQ((*arena.homeEnuM)[0], 0.898025661574556);
    EXPECT_DOUBLE_EQ((*arena.homeEnuM)[1], 1.0253048821881345);
    EXPECT_DOUBLE_EQ((*arena.homeEnuM)[2], 1.8418814352245665);
    ASSERT_TRUE(arena.minAglM.has_value());
    EXPECT_DOUBLE_EQ(*arena.minAglM, 0.2);
    EXPECT_FALSE(arena.xM.has_value());

    const EnvironmentProfile flat = loadEnvironmentProfile(platformConfigDir(), "flat");
    EXPECT_EQ(flat.name, "flat");
    EXPECT_EQ(flat.kind, "flat");
    EXPECT_FALSE(flat.homeEnuM.has_value());
    ASSERT_TRUE(flat.xM.has_value() && flat.yM.has_value() && flat.heightM.has_value() &&
                flat.speedMps.has_value() && flat.holdS.has_value() && flat.yawDeg.has_value());
    EXPECT_DOUBLE_EQ(flat.xM->minValue, -13.8);
    EXPECT_DOUBLE_EQ(flat.xM->maxValue, 13.8);
    EXPECT_DOUBLE_EQ(flat.yM->minValue, -7.3);
    EXPECT_DOUBLE_EQ(flat.yM->maxValue, 7.3);
    EXPECT_DOUBLE_EQ(flat.heightM->minValue, 0.2);
    EXPECT_DOUBLE_EQ(flat.heightM->maxValue, 4.0);
    EXPECT_DOUBLE_EQ(flat.speedMps->minValue, 0.5);
    EXPECT_DOUBLE_EQ(flat.speedMps->maxValue, 3.0);
    EXPECT_DOUBLE_EQ(flat.holdS->minValue, 0.0);
    EXPECT_DOUBLE_EQ(flat.holdS->maxValue, 10.0);
    EXPECT_DOUBLE_EQ(flat.yawDeg->minValue, -360.0);
    EXPECT_DOUBLE_EQ(flat.yawDeg->maxValue, 360.0);
}

TEST(PlatformProfileTest, EnvironmentProfileRejectsUnknownAndInvalidData) {
    expectRejected([] { (void)loadEnvironmentProfile(platformConfigDir(), "missing"); }, "does not exist");
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "environments" / "flat.yaml", "speed_mps: [0.5, 3.0]",
                                "speed_mps: [3.0, 0.5]"));
        expectRejected([&configDir] { (void)loadEnvironmentProfile(configDir, "flat"); }, "speed_mps");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "environments" / "27uc.yaml", "min_agl_m: 0.2", "min_agl_m: -0.2"));
        expectRejected([&configDir] { (void)loadEnvironmentProfile(configDir, "27uc"); }, "min_agl_m");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "environments" / "flat.yaml", "yaw_deg: [-360.0, 360.0]",
                                "yaw_deg: [-400.0, 400.0]"));
        expectRejected([&configDir] { (void)loadEnvironmentProfile(configDir, "flat"); }, "yaw_deg");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        std::filesystem::remove(configDir / "environments" / "flat.yaml");
        expectRejected([&configDir] { (void)loadEnvironmentProfile(configDir, "flat"); }, "does not exist");
    }
}

TEST(PlatformProfileTest, VisionComputeProfilesMatchOldBudgets) {
    const ComputeProfile budget = loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Vision);
    EXPECT_EQ(budget.name, "mono_budget");
    EXPECT_EQ(budget.group, ComputeProfileGroup::Vision);
    EXPECT_TRUE(budget.requireMonoConfig);
    EXPECT_DOUBLE_EQ(budget.sourceRateLimitedTrackFrequency, 0.0);
    expectInt(budget.vio, "max_cameras", 1);
    expectBool(budget.vio, "use_stereo", false);
    expectBool(budget.vio, "use_klt", true);
    expectInt(budget.vio, "num_pts", 100);
    expectInt(budget.vio, "max_clones", 6);
    expectInt(budget.vio, "max_slam", 0);
    expectInt(budget.vio, "max_msckf_in_update", 20);
    expectInt(budget.vio, "num_opencv_threads", 1);
    expectNumber(budget.vio, "track_frequency", 30.0);
    expectBool(budget.vio, "downsample_cameras", false);
    expectBool(budget.vio, "use_aruco", false);
    expectBool(budget.vio, "save_total_state", false);
    expectBool(budget.vio, "record_timing_information", false);
    expectBool(budget.vio, "multi_threading_subs", false);
    expectBool(budget.vio, "multi_threading_pubs", false);
    EXPECT_EQ(budget.vio.size(), 15U);
    EXPECT_TRUE(budget.stereo.empty());
    EXPECT_TRUE(budget.depth.empty());
    EXPECT_TRUE(budget.downward.empty());

    const ComputeProfile calibrated = loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Vision, "calibrated");
    EXPECT_EQ(calibrated.name, "calibrated");
    EXPECT_FALSE(calibrated.requireMonoConfig);
    EXPECT_DOUBLE_EQ(calibrated.sourceRateLimitedTrackFrequency, 0.0);
    EXPECT_EQ(calibrated.vio.size(), 2U);
    expectBool(calibrated.vio, "multi_threading_subs", false);
    expectBool(calibrated.vio, "multi_threading_pubs", false);
    EXPECT_EQ(calibrated.vio.count("track_frequency"), 0U);
    EXPECT_EQ(calibrated.vio.count("num_pts"), 0U);
}

TEST(PlatformProfileTest, TagComputeProfilesMatchOldDefaults) {
    const ComputeProfile basic = loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Tag);
    EXPECT_EQ(basic.name, "basic");
    EXPECT_EQ(basic.group, ComputeProfileGroup::Tag);
    EXPECT_FALSE(basic.requireMonoConfig);
    EXPECT_DOUBLE_EQ(basic.sourceRateLimitedTrackFrequency, 0.0);
    expectInt(basic.vio, "max_clones", 4);
    expectInt(basic.vio, "num_pts", 80);
    expectInt(basic.vio, "max_slam", 20);
    expectInt(basic.vio, "max_msckf_in_update", 10);
    expectBool(basic.vio, "multi_threading_subs", true);
    expectBool(basic.vio, "graceful_shutdown", true);
    expectNumber(basic.vio, "visual_update_timeout_s", 0.5);
    expectBool(basic.vio, "stereo_geometry_check", true);
    expectBool(basic.vio, "try_zupt", false);
    expectBool(basic.vio, "init_wait_for_motion", false);
    expectNumber(basic.vio, "init_window_time", 6.0);
    EXPECT_EQ(basic.vio.size(), 11U);
    expectNumber(basic.stereo, "rate_hz", 20.0);
    expectNumber(basic.depth, "max_processing_rate_hz", 6.0);
    expectNumber(basic.downward, "publish_rate_hz", 20.0);

    const ComputeProfile balanced = loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Tag, "balanced");
    EXPECT_EQ(balanced.name, "balanced");
    EXPECT_EQ(balanced.vio.size(), 5U);
    expectInt(balanced.vio, "max_clones", 4);
    expectInt(balanced.vio, "max_slam", 20);
    expectBool(balanced.vio, "multi_threading_subs", false);
    EXPECT_EQ(balanced.vio.count("graceful_shutdown"), 0U);
    expectNumber(balanced.stereo, "rate_hz", 10.0);
    expectNumber(balanced.depth, "max_processing_rate_hz", 8.0);
    expectNumber(balanced.downward, "publish_rate_hz", 10.0);

    const ComputeProfile configured = loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Tag, "configured");
    EXPECT_EQ(configured.name, "configured");
    EXPECT_DOUBLE_EQ(configured.sourceRateLimitedTrackFrequency, 0.0);
    EXPECT_TRUE(configured.vio.empty());
    EXPECT_TRUE(configured.stereo.empty());
    EXPECT_TRUE(configured.depth.empty());
    EXPECT_TRUE(configured.downward.empty());
}

TEST(PlatformProfileTest, ComputeProfileRejectsUnknownNamesAndInvalidValues) {
    expectRejected([] { (void)loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Tag, "mono_budget"); },
                   "unknown tag compute profile");
    expectRejected([] { (void)loadComputeProfile(platformConfigDir(), ComputeProfileGroup::Vision, "basic"); },
                   "unknown vision compute profile");
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "compute" / "profiles.yaml", "num_pts: 100", "num_pts: -1"));
        expectRejected([&configDir] { (void)loadComputeProfile(configDir, ComputeProfileGroup::Vision); }, "num_pts");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "compute" / "profiles.yaml", "use_stereo: false", "use_stereo: maybe"));
        expectRejected([&configDir] { (void)loadComputeProfile(configDir, ComputeProfileGroup::Vision); }, "use_stereo");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "compute" / "profiles.yaml", "rate_hz: 20.0", "rate_hz: 0.0"));
        expectRejected([&configDir] { (void)loadComputeProfile(configDir, ComputeProfileGroup::Tag); }, "rate_hz");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "compute" / "profiles.yaml", "init_window_time: 6.0",
                                "init_window_time: 0.0"));
        expectRejected([&configDir] { (void)loadComputeProfile(configDir, ComputeProfileGroup::Tag); },
                       "init_window_time");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        std::filesystem::remove(configDir / "compute" / "profiles.yaml");
        expectRejected([&configDir] { (void)loadComputeProfile(configDir, ComputeProfileGroup::Tag); }, "does not exist");
    }
}

TEST(PlatformProfileTest, HardwareAdmissionMatchesOldLiveGateSemantics) {
    const HardwareAdmissionProfile profile = loadHardwareAdmissionProfile(platformConfigDir());
    EXPECT_EQ(profile.name, "onboard_hardware");
    EXPECT_FALSE(profile.allowEmptyFcuUrl);
    EXPECT_TRUE(profile.rejectLoopbackUdp);
    EXPECT_TRUE(profile.requireExistingFiles);
    EXPECT_TRUE(containsValue(profile.rejectPathMarkers, "boombirds_synthetic"));
    EXPECT_TRUE(containsValue(profile.rejectExtrinsicsSourceMarkers, "TEST-ONLY"));
    EXPECT_TRUE(containsValue(profile.rejectExtrinsicsSourceMarkers, "未注明来源"));
    EXPECT_EQ(profile.allowFlightTrialFor, (std::vector<std::string>{"px4_velocity"}));

    TempDir temp;
    const Path extrinsics = temp.path() / "extrinsics.yaml";
    const Path calibration = temp.path() / "calibration.yaml";
    const Path vioConfig = temp.path() / "estimator.yaml";
    const Path attitude = temp.path() / "attitude.yaml";
    writeText(extrinsics, "T_I_B: identity\nsource: bench measured 2026-12\n");
    writeText(calibration, "schema: 1\nprovenance: measured\n");
    writeText(vioConfig, "schema: 1\n");
    writeText(attitude, "hardware_verified: true\n");
    HardwareAdmissionRequest request;
    request.fcuUrl = "serial:///dev/ttyS1:921600";
    request.controlMode = "companion_attitude";
    request.hardwareVerified = false;
    request.flightTrialAuthorized = false;
    request.extrinsicsSource = "bench measured 2026-12";
    request.hasExtrinsicsOrigin = true;
    request.files = {{"calibration", calibration}, {"extrinsics", extrinsics}, {"vio_config", vioConfig},
                     {"attitude_config", attitude}};

    const HardwareAdmissionResult dryRun = validateHardwareAdmission(profile, request);
    EXPECT_FALSE(dryRun.hardwareVerified);
    EXPECT_FALSE(dryRun.flightTrialAuthorized);
    EXPECT_EQ(dryRun.extrinsicsSource, "bench measured 2026-12");
    EXPECT_EQ(dryRun.checkedFiles.size(), 4U);

    request.live = true;
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "只允许 dry-run");
    const std::string attitudeGate = profileError([&profile, &request] {
        (void)validateHardwareAdmission(profile, request);
    });
    EXPECT_NE(attitudeGate.find("姿态控制参数"), std::string::npos) << attitudeGate;

    // 速度导引参数在 px4_velocity 试飞授权下允许 live；姿态模式不得借用该授权。
    request.controlMode = "px4_velocity";
    request.flightTrialAuthorized = true;
    const HardwareAdmissionResult trial = validateHardwareAdmission(profile, request);
    EXPECT_TRUE(trial.flightTrialAuthorized);
    EXPECT_FALSE(trial.hardwareVerified);
    request.controlMode = "companion_attitude";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "只允许 dry-run");

    // hardware_verified 必须有非空 evidence；空白 evidence 不构成验证。
    request.controlMode = "companion_attitude";
    request.flightTrialAuthorized = false;
    request.hardwareVerified = true;
    request.verificationEvidence = "   ";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "只允许 dry-run");
    request.verificationEvidence = "bench log #1, 2026-12-29";
    const HardwareAdmissionResult verified = validateHardwareAdmission(profile, request);
    EXPECT_TRUE(verified.hardwareVerified);
    EXPECT_FALSE(verified.flightTrialAuthorized);
}

TEST(PlatformProfileTest, HardwareAdmissionRejectsInvalidFcuArtifactsAndSources) {
    const HardwareAdmissionProfile profile = loadHardwareAdmissionProfile(platformConfigDir());
    TempDir temp;
    const Path goodFile = temp.path() / "extrinsics.yaml";
    writeText(goodFile, "T_I_B: identity\n");
    HardwareAdmissionRequest request;
    request.fcuUrl = "serial:///dev/ttyS1:921600";
    request.extrinsicsSource = "bench measured 2026-12";
    request.hasExtrinsicsOrigin = true;
    request.files = {{"extrinsics", goodFile}};
    EXPECT_TRUE(validateHardwareAdmission(profile, request).checkedFiles.size() == 1U);

    request.fcuUrl.clear();
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "fcu_url");
    request.fcuUrl = "udp://127.0.0.1:14550";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "fcu_url");
    request.fcuUrl = "serial:///dev/ttyS1:921600";

    request.files = {{"extrinsics", temp.path() / "missing.yaml"}};
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "不存在");
    const Path synthetic = temp.path() / "boombirds_synthetic_case" / "extrinsics.yaml";
    writeText(synthetic, "T_I_B: identity\n");
    request.files = {{"extrinsics", synthetic}};
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "合成配置");
    request.files = {{"extrinsics", goodFile}};

    request.extrinsicsSource = "TEST-ONLY synthetic calibration";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "T_I_B");
    request.extrinsicsSource = "未注明来源";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "T_I_B");
    request.extrinsicsSource.clear();
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "T_I_B");
    request.extrinsicsSource = "bench measured 2026-12";
    request.hasExtrinsicsOrigin = false;
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "T_I_B");
    request.hasExtrinsicsOrigin = true;

    request.controlMode = "bogus";
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "control_mode");
    request.controlMode = "px4_velocity";
    request.live = true;
    request.flightTrialAuthorized = false;
    expectRejected([&profile, &request] { (void)validateHardwareAdmission(profile, request); }, "速度导引参数");
}

TEST(PlatformProfileTest, HardwareAdmissionRejectsBadConfig) {
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "hardware" / "admission.yaml", "    - px4_velocity",
                                "    - bogus_mode"));
        expectRejected([&configDir] { (void)loadHardwareAdmissionProfile(configDir); }, "unsupported control mode");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        ASSERT_TRUE(replaceOnce(configDir / "hardware" / "admission.yaml", "  allow_empty: false",
                                "  allow_empty: maybe"));
        expectRejected([&configDir] { (void)loadHardwareAdmissionProfile(configDir); }, "allow_empty");
    }
    {
        TempDir temp;
        const Path configDir = copyConfigTo(temp);
        std::filesystem::remove(configDir / "hardware" / "admission.yaml");
        expectRejected([&configDir] { (void)loadHardwareAdmissionProfile(configDir); }, "does not exist");
    }
}

}  // namespace boomBirds
