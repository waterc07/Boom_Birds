// B2 接线：相机配置/标定加载、VisionApplication 启动门槛、Ros2ImageBridge frame_id 语义、CameraFrame 零拷贝与时间映射。
// 非 ROS Debug 构建可运行；仅非 ROS 分支验证“标定通过后仍需 ROS”路径，ROS 构建跳过该启动用例避免创建节点。

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "application/VisionApplication.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "config/ApplicationConfig.hpp"
#include "config/ConfigLoader.hpp"
#include "hal/ros2/Ros2ImageBridge.hpp"
#include "perception/camera/CameraCalibration.hpp"
#include "perception/camera/CameraFrame.hpp"
#include "perception/camera/CameraGeometry.hpp"
#include "perception/camera/CameraTimestamp.hpp"
#include "perception/vision/ImageFrame.hpp"

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
#include <chrono>
#include <mutex>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#endif

using namespace boomBirds;

namespace {

using Int64 = std::int64_t;

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

void writeText(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << content;
}

std::string replaceFirstOrThrow(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        throw std::runtime_error("test config anchor missing: " + from);
    }
    return text.replace(position, from.size(), to);
}

class TempDir {
public:
    explicit TempDir(const std::string& tag) {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("bb_vision_wiring_" + tag + "_" + std::to_string(counter++));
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
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string calibrationYaml(const std::string& provenance, const std::string& version = "test-camera-v1") {
    return "schema: 1\n"
           "camera_calibration:\n"
           "  version: " + version + "\n"
           "  provenance: " + provenance + "\n"
           "  image_size: [1280, 960]\n"
           "  left:\n"
           "    frame_id: cam0\n"
           "    intrinsics: [900.0, 900.0, 640.0, 480.0]\n"
           "    distortion_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
           "  right:\n"
           "    frame_id: cam1\n"
           "    intrinsics: [900.0, 900.0, 640.0, 480.0]\n"
           "    distortion_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
           "  stereo:\n"
           "    baseline_m: 0.067672\n";
}

/// 由交付的 onboard.yaml 派生临时配置：顶层标定/任务改为绝对路径，并在 cameras 块追加可选字段。
std::string onboardConfigText(const std::string& cameraExtraLines) {
    std::string text = readText(onboardRoot() / "config/runtime/onboard.yaml");
    text = replaceFirstOrThrow(text, "calibration_file: ../calibration/tof_cad_reference.yaml",
                               "calibration_file: " + (onboardRoot() / "config/calibration/tof_cad_reference.yaml").string());
    text = replaceFirstOrThrow(text, "mission_file: ../missions/hover.yaml",
                               "mission_file: " + (onboardRoot() / "config/missions/hover.yaml").string());
    if (!cameraExtraLines.empty()) {
        text = replaceFirstOrThrow(text, "    device_path: \"\"\n",
                                   "    device_path: \"\"\n" + cameraExtraLines);
    }
    return text;
}

std::filesystem::path writeOnboardConfig(const TempDir& directory, const std::string& cameraExtraLines,
                                         const std::string& name = "onboard.yaml") {
    const std::filesystem::path path = directory.path() / name;
    writeText(path, onboardConfigText(cameraExtraLines));
    return path;
}

void expectConfigError(const std::filesystem::path& configPath, const std::string& expectedKey,
                       const std::string& expectedDetail = "") {
    try {
        (void)config::loadApplicationConfig(configPath, config::ApplicationMode::Onboard);
        FAIL() << "expected ConfigError for " << configPath;
    } catch (const config::ConfigError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find(expectedKey), std::string::npos) << message;
        if (!expectedDetail.empty()) {
            EXPECT_NE(message.find(expectedDetail), std::string::npos) << message;
        }
    }
}

config::ApplicationConfig manualCameraConfig(const std::string& calibrationFile, const std::string& frameId = {}) {
    config::ApplicationConfig applicationConfig;
    applicationConfig.mode = config::ApplicationMode::Onboard;
    applicationConfig.sensor.cameras.enabled = true;
    applicationConfig.sensor.cameras.calibrationFile = calibrationFile;
    applicationConfig.sensor.cameras.frameId = frameId;
    applicationConfig.configPath = "vision-camera-wiring-test";
    return applicationConfig;
}

ImageFrame makeMonoImage(std::uint32_t width = 640, std::uint32_t height = 480, Int64 sampleTimeNs = 4'900'000'000LL) {
    ImageFrame image;
    image.header.valid = true;
    image.header.sampleTime = RuntimeTime::fromNanoseconds(sampleTimeNs);
    image.header.epoch = 1;
    image.width = width;
    image.height = height;
    image.stride = width;
    image.encoding = PixelEncoding::Mono8;
    auto data = std::make_shared<std::vector<std::uint8_t>>(static_cast<std::size_t>(width) * height, 0x2A);
    image.data = data;
    return image;
}

// ---------------------------------------------------------------- 配置加载

TEST(VisionCameraWiringTest, ConfigLoaderCameraFieldsOptionalAndExistingConfigsUnchanged) {
    TempDir directory("config");
    writeText(directory.path() / "camera.yaml", calibrationYaml("simulation_configured"));
    const std::filesystem::path configuredPath = writeOnboardConfig(
        directory, "    calibration_file: ./camera.yaml\n    frame_id: vision_optical\n");
    const config::ApplicationConfig configured =
        config::loadApplicationConfig(configuredPath, config::ApplicationMode::Onboard);
    const std::filesystem::path expectedCalibration =
        (directory.path() / "camera.yaml").lexically_normal();
    EXPECT_EQ(configured.sensor.cameras.calibrationFile, expectedCalibration.string());
    EXPECT_TRUE(std::filesystem::path(configured.sensor.cameras.calibrationFile).is_absolute());
    EXPECT_EQ(configured.sensor.cameras.frameId, "vision_optical");

    // 缺省不要求标定：未写可选键时保持旧行为。
    const config::ApplicationConfig defaults = config::loadApplicationConfig(
        writeOnboardConfig(directory, "", "onboard_default.yaml"), config::ApplicationMode::Onboard);
    EXPECT_TRUE(defaults.sensor.cameras.calibrationFile.empty());
    EXPECT_TRUE(defaults.sensor.cameras.frameId.empty());

    // 显式空串等价未配置（可选字段）。
    const config::ApplicationConfig explicitEmpty = config::loadApplicationConfig(
        writeOnboardConfig(directory, "    calibration_file: \"\"\n    frame_id: \"\"\n", "onboard_empty.yaml"),
        config::ApplicationMode::Onboard);
    EXPECT_TRUE(explicitEmpty.sensor.cameras.calibrationFile.empty());
    EXPECT_TRUE(explicitEmpty.sensor.cameras.frameId.empty());

    // 三份既有运行配置仍可加载；未配置相机标定/回退 frame_id 时字段为空。
    const config::ApplicationConfig onboard = config::loadApplicationConfig(
        onboardRoot() / "config/runtime/onboard.yaml", config::ApplicationMode::Onboard);
    const config::ApplicationConfig simulation = config::loadApplicationConfig(
        onboardRoot() / "config/runtime/simulation.yaml", config::ApplicationMode::Simulation);
    const config::ApplicationConfig replay = config::loadApplicationConfig(
        onboardRoot() / "config/runtime/replay.yaml", config::ApplicationMode::Replay);
    for (const config::ApplicationConfig* loaded : {&onboard, &simulation, &replay}) {
        EXPECT_TRUE(loaded->sensor.cameras.calibrationFile.empty());
        EXPECT_TRUE(loaded->sensor.cameras.frameId.empty());
    }
}

TEST(VisionCameraWiringTest, ConfigLoaderRejectsInvalidCameraFieldsWithoutRelaxingKnownKeys) {
    TempDir directory("config_bad");
    writeText(directory.path() / "camera.yaml", calibrationYaml("simulation_configured"));
    expectConfigError(writeOnboardConfig(directory, "    calibration_file: ./missing.yaml\n", "config_missing_calibration.yaml"),
                      "sensor.cameras.calibration_file", "does not exist");
    expectConfigError(writeOnboardConfig(directory, "    calibration_file: [./camera.yaml]\n", "list.yaml"),
                      "sensor.cameras.calibration_file", "expected a string scalar");
    expectConfigError(writeOnboardConfig(directory, "    frame_id: \"bad frame\"\n", "space.yaml"),
                      "sensor.cameras.frame_id", "whitespace");
    expectConfigError(writeOnboardConfig(directory, "    frame_id: [cam0]\n", "frame_list.yaml"),
                      "sensor.cameras.frame_id", "expected a string scalar");
    expectConfigError(writeOnboardConfig(directory, "    camera_calibration: ./camera.yaml\n", "unknown.yaml"),
                      "sensor.cameras.camera_calibration", "unknown key");
}

// ---------------------------------------------------------------- 标定加载/门槛

TEST(VisionCameraWiringTest, LoadVisionCameraCalibrationOptionalExplicitAndExample) {
    TempDir directory("calib");
    const std::filesystem::path simulationPath = directory.path() / "simulation.yaml";
    writeText(simulationPath, calibrationYaml("simulation_configured", "sim-wiring-v1"));
    const std::filesystem::path measuredPath = directory.path() / "measured.yaml";
    writeText(measuredPath, calibrationYaml("measured", "measured-wiring-v1"));
    const std::filesystem::path examplePath =
        onboardRoot() / "config/calibration/camera_simulation_reference.yaml";

    std::optional<CameraCalibration> output;
    // 缺省：未配置 → ok + nullopt（保持既有行为，不要求标定）。
    config::ApplicationConfig noCalibration;
    ASSERT_TRUE(loadVisionCameraCalibration(noCalibration, output).isOk());
    EXPECT_FALSE(output.has_value());

    // 显式 simulation_configured + dry_run：加载成功但不宣称 measured。
    config::ApplicationConfig dryRun = manualCameraConfig(simulationPath.string());
    dryRun.output.authorization = config::OutputAuthorization::DryRun;
    const Status dryStatus = loadVisionCameraCalibration(dryRun, output);
    ASSERT_TRUE(dryStatus.isOk()) << dryStatus.message();
    ASSERT_TRUE(output.has_value());
    EXPECT_EQ(output->version, "sim-wiring-v1");
    EXPECT_EQ(output->provenance, CalibrationProvenance::SimulationConfigured);
    EXPECT_FALSE(output->isMeasured());
    EXPECT_EQ(output->left.frameId, "cam0");
    EXPECT_EQ(output->right.frameId, "cam1");
    EXPECT_DOUBLE_EQ(output->baselineM, 0.067672);

    // 仓库示例文件必须可加载、且明确非 measured。
    config::ApplicationConfig exampleConfig = manualCameraConfig(examplePath.string());
    exampleConfig.output.authorization = config::OutputAuthorization::DryRun;
    ASSERT_TRUE(loadVisionCameraCalibration(exampleConfig, output).isOk());
    ASSERT_TRUE(output.has_value());
    EXPECT_EQ(output->version, "simulation-reference-v1");
    EXPECT_EQ(output->provenance, CalibrationProvenance::SimulationConfigured);
    EXPECT_FALSE(output->isMeasured());

    // Onboard + RealHardware：measured 通过；非 measured 明确拒绝。
    config::ApplicationConfig realHardware = manualCameraConfig(measuredPath.string());
    realHardware.output.authorization = config::OutputAuthorization::RealHardware;
    realHardware.output.hardwareVerified = true;
    const Status measuredStatus = loadVisionCameraCalibration(realHardware, output);
    ASSERT_TRUE(measuredStatus.isOk()) << measuredStatus.message();
    ASSERT_TRUE(output.has_value());
    EXPECT_TRUE(output->isMeasured());
    EXPECT_EQ(output->provenance, CalibrationProvenance::Measured);

    config::ApplicationConfig realHardwareSimulation = manualCameraConfig(simulationPath.string());
    realHardwareSimulation.output.authorization = config::OutputAuthorization::RealHardware;
    realHardwareSimulation.output.hardwareVerified = true;
    const Status rejected = loadVisionCameraCalibration(realHardwareSimulation, output);
    EXPECT_FALSE(rejected.isOk());
    EXPECT_FALSE(output.has_value());
    EXPECT_NE(rejected.message().find("camera calibration rejected"), std::string::npos) << rejected.message();
    EXPECT_NE(rejected.message().find("requires provenance=measured"), std::string::npos) << rejected.message();
    EXPECT_NE(rejected.message().find("simulation_configured"), std::string::npos) << rejected.message();
    config::ApplicationConfig realHardwareExample = manualCameraConfig(examplePath.string());
    realHardwareExample.output.authorization = config::OutputAuthorization::RealHardware;
    realHardwareExample.output.hardwareVerified = true;
    EXPECT_FALSE(loadVisionCameraCalibration(realHardwareExample, output).isOk());
    EXPECT_FALSE(output.has_value());

    // Simulation/Replay 模式允许非 measured（不涉及真实输出）。
    config::ApplicationConfig simulationMode = manualCameraConfig(simulationPath.string());
    simulationMode.mode = config::ApplicationMode::Simulation;
    simulationMode.output.authorization = config::OutputAuthorization::SimulationOnly;
    EXPECT_TRUE(loadVisionCameraCalibration(simulationMode, output).isOk());
    config::ApplicationConfig replayMode = manualCameraConfig(simulationPath.string());
    replayMode.mode = config::ApplicationMode::Replay;
    EXPECT_TRUE(loadVisionCameraCalibration(replayMode, output).isOk());
}

TEST(VisionCameraWiringTest, LoadVisionCameraCalibrationRejectsInvalidAndMissingContent) {
    TempDir directory("calib_bad");
    std::optional<CameraCalibration> output;
    config::ApplicationConfig applicationConfig = manualCameraConfig((directory.path() / "missing.yaml").string());
    Status status = loadVisionCameraCalibration(applicationConfig, output);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("does not exist"), std::string::npos) << status.message();

    const std::filesystem::path missingVersion = directory.path() / "missing_version.yaml";
    writeText(missingVersion, replaceFirstOrThrow(calibrationYaml("simulation_configured"), "  version: test-camera-v1\n", ""));
    applicationConfig = manualCameraConfig(missingVersion.string());
    status = loadVisionCameraCalibration(applicationConfig, output);
    EXPECT_FALSE(status.isOk());
    EXPECT_FALSE(output.has_value());
    EXPECT_NE(status.message().find("camera_calibration.version"), std::string::npos) << status.message();

    const std::filesystem::path badSchema = directory.path() / "bad_schema.yaml";
    writeText(badSchema, replaceFirstOrThrow(calibrationYaml("simulation_configured"), "schema: 1", "schema: 9"));
    applicationConfig = manualCameraConfig(badSchema.string());
    status = loadVisionCameraCalibration(applicationConfig, output);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("unsupported schema"), std::string::npos) << status.message();

    const std::filesystem::path badIntrinsics = directory.path() / "bad_intrinsics.yaml";
    writeText(badIntrinsics, replaceFirstOrThrow(calibrationYaml("simulation_configured"),
                                                "[900.0, 900.0, 640.0, 480.0]", "[900.0, 900.0, 640.0]"));
    applicationConfig = manualCameraConfig(badIntrinsics.string());
    status = loadVisionCameraCalibration(applicationConfig, output);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("camera_calibration.left.intrinsics"), std::string::npos)
        << status.message();
}

TEST(VisionCameraWiringTest, RealHardwareConfigRejectsNonMeasuredCameraBeforeRos) {
    TempDir directory("realhw");
    const std::filesystem::path tmfMeasured = directory.path() / "tmf_measured.yaml";
    writeText(tmfMeasured, replaceFirstOrThrow(
                            readText(onboardRoot() / "config/calibration/tof_cad_reference.yaml"),
                            "provenance: cad_derived_unverified", "provenance: measured"));
    writeText(directory.path() / "camera_sim.yaml", calibrationYaml("simulation_configured"));
    writeText(directory.path() / "camera_measured.yaml", calibrationYaml("measured", "measured-realhw-v1"));

    std::string text = readText(onboardRoot() / "config/runtime/onboard.yaml");
    text = replaceFirstOrThrow(text, "calibration_file: ../calibration/tof_cad_reference.yaml",
                               "calibration_file: " + tmfMeasured.string());
    text = replaceFirstOrThrow(text, "mission_file: ../missions/hover.yaml",
                               "mission_file: " + (onboardRoot() / "config/missions/hover.yaml").string());
    text = replaceFirstOrThrow(text, "  authorization: dry_run", "  authorization: real_hardware");
    text = replaceFirstOrThrow(text, "  hardware_verified: false", "  hardware_verified: true");
    text = replaceFirstOrThrow(text, "    device_path: \"\"\n",
                               "    device_path: \"\"\n    calibration_file: ./camera_sim.yaml\n"
                               "    frame_id: vision_optical\n");
    const std::filesystem::path configPath = directory.path() / "real_hw_sim_camera.yaml";
    writeText(configPath, text);
    const config::ApplicationConfig applicationConfig =
        config::loadApplicationConfig(configPath, config::ApplicationMode::Onboard);
    EXPECT_EQ(applicationConfig.output.authorization, config::OutputAuthorization::RealHardware);
    EXPECT_FALSE(applicationConfig.sensor.cameras.calibrationFile.empty());

    const std::filesystem::path outputDirectory = directory.path() / "out";
    VisionApplication application(applicationConfig, outputDirectory);
    const Status status = application.start();
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("camera calibration rejected"), std::string::npos) << status.message();
    EXPECT_NE(status.message().find("requires provenance=measured"), std::string::npos) << status.message();
    EXPECT_NE(status.message().find("simulation_configured"), std::string::npos) << status.message();
    EXPECT_FALSE(std::filesystem::exists(outputDirectory));  // 在校验失败前不创建输出目录/文件/ROS/线程
    EXPECT_FALSE(application.isRunning());
    EXPECT_FALSE(application.hasCameraCalibration());

    // 同一 real_hardware 配置换 measured 标定：标定门槛通过（不在此处 start，避免 ROS 构建中创建节点）。
    std::string measuredText = text;
    measuredText = replaceFirstOrThrow(measuredText, "calibration_file: ./camera_sim.yaml",
                                       "calibration_file: ./camera_measured.yaml");
    writeText(directory.path() / "real_hw_measured_camera.yaml", measuredText);
    const config::ApplicationConfig measuredConfig =
        config::loadApplicationConfig(directory.path() / "real_hw_measured_camera.yaml",
                                      config::ApplicationMode::Onboard);
    std::optional<CameraCalibration> calibration;
    const Status measuredStatus = loadVisionCameraCalibration(measuredConfig, calibration);
    EXPECT_TRUE(measuredStatus.isOk()) << measuredStatus.message();
    ASSERT_TRUE(calibration.has_value());
    EXPECT_TRUE(calibration->isMeasured());
}

// ---------------------------------------------------------------- VisionApplication 启动顺序/日志/摘要

TEST(VisionCameraWiringTest, ApplicationRejectsInvalidCalibrationBeforeRosAndCreatesNoResources) {
    TempDir directory("app_bad");
    const std::filesystem::path simulationPath = directory.path() / "simulation.yaml";
    writeText(simulationPath, calibrationYaml("simulation_configured"));
    config::ApplicationConfig applicationConfig = manualCameraConfig(simulationPath.string());
    applicationConfig.mode = config::ApplicationMode::Onboard;
    applicationConfig.output.authorization = config::OutputAuthorization::RealHardware;
    applicationConfig.output.hardwareVerified = true;
    const std::filesystem::path outputDirectory = directory.path() / "out_measured_required";
    VisionApplication application(applicationConfig, outputDirectory);
    const Status status = application.start();
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("camera calibration rejected"), std::string::npos) << status.message();
    EXPECT_NE(status.message().find("measured"), std::string::npos) << status.message();
    EXPECT_FALSE(std::filesystem::exists(outputDirectory));
    EXPECT_FALSE(application.isRunning());
    EXPECT_FALSE(application.hasCameraCalibration());

    // 内容非法同样在 ROS 桥/线程/输出目录之前失败。
    writeText(simulationPath, replaceFirstOrThrow(calibrationYaml("simulation_configured"), "schema: 1", "schema: 2"));
    applicationConfig.output.authorization = config::OutputAuthorization::DryRun;
    const std::filesystem::path outputDirectoryInvalid = directory.path() / "out_invalid";
    VisionApplication invalidApplication(applicationConfig, outputDirectoryInvalid);
    const Status invalidStatus = invalidApplication.start();
    EXPECT_FALSE(invalidStatus.isOk());
    EXPECT_NE(invalidStatus.message().find("unsupported schema"), std::string::npos) << invalidStatus.message();
    EXPECT_FALSE(std::filesystem::exists(outputDirectoryInvalid));
}

#if !defined(BB_BUILD_ROS2) || !BB_BUILD_ROS2
TEST(VisionCameraWiringTest, NonRosStartRecordsCalibrationMetadataInSummaryAndStillRequiresRos) {
    TempDir directory("summary");
    const std::filesystem::path examplePath =
        onboardRoot() / "config/calibration/camera_simulation_reference.yaml";
    config::ApplicationConfig applicationConfig = manualCameraConfig(examplePath.string(), "vision_optical");
    applicationConfig.output.authorization = config::OutputAuthorization::DryRun;
    const std::filesystem::path outputDirectory = directory.path() / "out";
    VisionApplication application(applicationConfig, outputDirectory);
    const Status status = application.start();
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("requires ROS 2"), std::string::npos) << status.message();
    EXPECT_TRUE(application.hasCameraCalibration());
    const std::string summary = application.summaryJson();
    EXPECT_NE(summary.find("\"cameraCalibration\":{\"configured\":true"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"version\":\"simulation-reference-v1\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"provenance\":\"simulation_configured\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"measured\":false"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"leftFrameId\":\"cam0\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"frameIdFallback\":\"vision_optical\""), std::string::npos) << summary;

    // 未配置标定：仍走既有“需要 ROS”路径，summary 记录未配置且不伪造。
    applicationConfig.sensor.cameras.calibrationFile.clear();
    applicationConfig.sensor.cameras.frameId.clear();
    VisionApplication plainApplication(applicationConfig, directory.path() / "out_plain");
    const Status plainStatus = plainApplication.start();
    EXPECT_FALSE(plainStatus.isOk());
    EXPECT_NE(plainStatus.message().find("requires ROS 2"), std::string::npos) << plainStatus.message();
    EXPECT_FALSE(plainApplication.hasCameraCalibration());
    const std::string plainSummary = plainApplication.summaryJson();
    EXPECT_NE(plainSummary.find("\"cameraCalibration\":{\"configured\":false"), std::string::npos) << plainSummary;
    EXPECT_NE(plainSummary.find("\"frameIdFallback\":\"\""), std::string::npos) << plainSummary;
}
#else
TEST(VisionCameraWiringTest, NonRosStartRecordsCalibrationMetadataInSummaryAndStillRequiresRos) {
    GTEST_SKIP() << "ROS build: start() would initialize a node; covered by isolated loopback smoke";
}
#endif

// ---------------------------------------------------------------- image frame contract / bridge frame_id

TEST(VisionCameraWiringTest, BridgeFrameIdResolutionAndUnframedSemantics) {
    EXPECT_EQ(resolveCameraFrameId("  front_rect  ", "fallback"), "front_rect");
    EXPECT_EQ(resolveCameraFrameId("", "vision_optical"), "vision_optical");
    EXPECT_EQ(resolveCameraFrameId("  ", "vision_optical"), "vision_optical");
    EXPECT_EQ(resolveCameraFrameId("", ""), "");  // 不伪造 frame_id
    EXPECT_EQ(resolveCameraFrameId("  ", "  "), "");

    const ImageFrame image = makeMonoImage(640, 480, 4'900'000'000LL);
    const IncomingImage withFrame = makeIncomingImage(image, ImageSource::Front, "front_rect", "vision_optical",
                                                      10'000'000'000LL);
    ASSERT_TRUE(withFrame.camera.has_value());
    EXPECT_EQ(withFrame.source, ImageSource::Front);
    EXPECT_EQ(withFrame.camera->cameraId, CameraId::Front);
    EXPECT_EQ(withFrame.camera->frameId, "front_rect");
    EXPECT_EQ(withFrame.camera->data.get(), image.data.get());  // 零拷贝共享
    EXPECT_EQ(withFrame.camera->header.sampleTime.nanoseconds(), 4'900'000'000LL);
    EXPECT_EQ(withFrame.camera->stride, image.stride);
    EXPECT_EQ(withFrame.camera->width, 640U);
    EXPECT_EQ(withFrame.camera->height, 480U);
    ASSERT_TRUE(withFrame.camera->sourceStampNs.has_value());
    EXPECT_EQ(*withFrame.camera->sourceStampNs, 10'000'000'000LL);
    EXPECT_TRUE(withFrame.camera->isValid());
    EXPECT_TRUE(withFrame.image.isValid());
    EXPECT_EQ(withFrame.image.data.get(), image.data.get());

    // ROS frame_id 为空 + 配置回退：使用回退，CameraId 按来源（Down）。
    const IncomingImage fallback = makeIncomingImage(image, ImageSource::Down, "", "vision_optical", 10'000'000'000LL);
    ASSERT_TRUE(fallback.camera.has_value());
    EXPECT_EQ(fallback.camera->cameraId, CameraId::Down);
    EXPECT_EQ(fallback.camera->frameId, "vision_optical");
    EXPECT_EQ(fallback.camera->data.get(), image.data.get());

    // 两者皆空：legacy unframed 交付（image 保留、camera=nullopt），不伪造 frame_id。
    const IncomingImage unframed = makeIncomingImage(image, ImageSource::Down, "", "", 10'000'000'000LL);
    EXPECT_FALSE(unframed.camera.has_value());
    EXPECT_TRUE(unframed.image.isValid());
    EXPECT_EQ(unframed.image.data.get(), image.data.get());
    EXPECT_EQ(unframed.source, ImageSource::Down);

    // 无效帧不会产出 CameraFrame（调用方应在桥内先丢弃，不进入队列）。
    ImageFrame invalid = image;
    invalid.header.valid = false;
    const IncomingImage invalidDelivery = makeIncomingImage(invalid, ImageSource::Front, "front_rect", "", std::nullopt);
    EXPECT_FALSE(invalidDelivery.camera.has_value());
    EXPECT_FALSE(invalidDelivery.image.isValid());
}

TEST(VisionCameraWiringTest, TimestampMappingFeedsCameraFrameWithoutFabrication) {
    // sampleTime = runtimeNow - (rosNow - stamp)：10 s 采集、10.1 s 收到、业务 5 s → 4.9 s。
    const ImageStampMapping mapped = mapImageTimestamp(10, 0, 10'100'000'000LL, 5'000'000'000LL);
    ASSERT_EQ(mapped.status, ImageStampStatus::Ok);
    EXPECT_EQ(mapped.sampleTimeNs, 4'900'000'000LL);
    EXPECT_EQ(mapImageTimestamp(0, 0, 10'100'000'000LL, 5'000'000'000LL).status, ImageStampStatus::ZeroTimestamp);
    EXPECT_EQ(mapImageTimestamp(10, 100'000'001U, 10'000'000'000LL, 5'000'000'000LL).status,
              ImageStampStatus::FutureTimestamp);
    EXPECT_EQ(mapImageTimestamp(-1, 0, 10'000'000'000LL, 5'000'000'000LL).status,
              ImageStampStatus::InvalidTimestamp);

    ImageFrame image = makeMonoImage(640, 480, mapped.sampleTimeNs);
    image.header.sequence = 7;
    const IncomingImage delivery =
        makeIncomingImage(image, ImageSource::Down, "down_rect", "", 10'000'000'000LL);
    ASSERT_TRUE(delivery.camera.has_value());
    EXPECT_EQ(delivery.camera->header.sampleTime.nanoseconds(), 4'900'000'000LL);
    EXPECT_EQ(delivery.camera->header.sequence, 7U);
    EXPECT_EQ(delivery.camera->cameraId, CameraId::Down);
    EXPECT_EQ(delivery.camera->frameId, "down_rect");
    ASSERT_TRUE(delivery.camera->sourceStampNs.has_value());
    EXPECT_EQ(*delivery.camera->sourceStampNs, 10'000'000'000LL);

    // 采集/ROS 时间戳 → 业务时域映射（相机模块）与桥映射一致；未来超容差拒绝。
    RuntimeTime runtimeSample;
    const Status mapStatus = mapCameraStampToRuntime(10'000'000'000LL, 10'100'000'000LL, 5'000'000'000LL,
                                                     50'000'000LL, runtimeSample);
    ASSERT_TRUE(mapStatus.isOk()) << mapStatus.message();
    EXPECT_EQ(runtimeSample.nanoseconds(), 4'900'000'000LL);
    EXPECT_FALSE(mapCameraStampToRuntime(10'060'000'000LL, 10'000'000'000LL, 5'000'000'000LL, 50'000'000LL,
                                         runtimeSample)
                     .isOk());
    EXPECT_FALSE(mapCameraStampToRuntime(0, 10'100'000'000LL, 5'000'000'000LL, 50'000'000LL, runtimeSample)
                     .isOk());
}

TEST(VisionCameraWiringTest, CameraFrameConversionAndCalibrationResolutionConsistency) {
    const ImageFrame image = makeMonoImage(640, 480, 2'000'000'000LL);
    CameraFrame camera;
    ASSERT_TRUE(makeCameraFrame(image, CameraId::Front, "front_rect", camera, 3'000'000'000LL).isOk());
    EXPECT_EQ(camera.data.get(), image.data.get());
    EXPECT_EQ(camera.header.sampleTime.nanoseconds(), 2'000'000'000LL);
    EXPECT_EQ(camera.cameraId, CameraId::Front);
    EXPECT_TRUE(camera.isValid());
    ImageFrame roundtrip;
    ASSERT_TRUE(makeImageFrame(camera, roundtrip).isOk());
    EXPECT_EQ(roundtrip.data.get(), image.data.get());
    EXPECT_EQ(roundtrip.header.sampleTime.nanoseconds(), 2'000'000'000LL);

    // 无效帧/空光学帧拒绝，失败不改输出。
    CameraFrame sentinel;
    sentinel.frameId = "keep";
    ImageFrame badHeader = image;
    badHeader.header.valid = false;
    EXPECT_FALSE(makeCameraFrame(badHeader, CameraId::Front, "front_rect", sentinel).isOk());
    EXPECT_EQ(sentinel.frameId, "keep");
    ImageFrame badStride = image;
    badStride.stride = image.width - 1;
    EXPECT_FALSE(makeCameraFrame(badStride, CameraId::Front, "front_rect", sentinel).isOk());
    EXPECT_FALSE(makeCameraFrame(image, CameraId::Front, "   ", sentinel).isOk());
    EXPECT_TRUE(makeCameraFrame(image, CameraId::Front, "front_rect", sentinel).isOk());

    // 标定分辨率/内参一致性：示例 1280x960 标定，自动半分辨率缩放；不缩放物理基线；尺寸不符拒绝。
    TempDir directory("geometry");
    const std::filesystem::path calibrationPath = directory.path() / "camera.yaml";
    writeText(calibrationPath, calibrationYaml("simulation_configured"));
    config::ApplicationConfig applicationConfig = manualCameraConfig(calibrationPath.string());
    std::optional<CameraCalibration> calibration;
    ASSERT_TRUE(loadVisionCameraCalibration(applicationConfig, calibration).isOk());
    ASSERT_TRUE(calibration.has_value());

    const RawCameraInfoResult full = makeRawCameraInfo(*calibration, CameraSide::Left, "cam0", 1280, 960);
    EXPECT_DOUBLE_EQ(full.scale, 1.0);
    EXPECT_DOUBLE_EQ(full.info.intrinsics.fx, 900.0);
    EXPECT_DOUBLE_EQ(full.info.intrinsics.cx, 640.0);
    EXPECT_DOUBLE_EQ(full.baselineM, 0.067672);
    const RawCameraInfoResult half = makeRawCameraInfo(*calibration, CameraSide::Left, "cam0", 640, 480);
    EXPECT_DOUBLE_EQ(half.scale, 0.5);
    EXPECT_DOUBLE_EQ(half.info.intrinsics.fx, 450.0);
    EXPECT_DOUBLE_EQ(half.info.intrinsics.fy, 450.0);
    EXPECT_DOUBLE_EQ(half.info.intrinsics.cx, 320.0);
    EXPECT_DOUBLE_EQ(half.info.intrinsics.cy, 240.0);
    EXPECT_DOUBLE_EQ(half.baselineM, full.baselineM);
    EXPECT_DOUBLE_EQ(half.info.projection(0, 3), 0.0);
    const RawCameraInfoResult halfRight = makeRawCameraInfo(*calibration, CameraSide::Right, "cam1", 640, 480);
    EXPECT_DOUBLE_EQ(halfRight.baselineM, full.baselineM);
    EXPECT_NEAR(halfRight.info.projection(0, 3), -450.0 * 0.067672, 1e-9);
    EXPECT_NO_THROW((void)validateProjectionMatrix(halfRight.info.projection, 640, 480, CameraSide::Right,
                                                   halfRight.baselineM));
    EXPECT_THROW((void)makeRawCameraInfo(*calibration, CameraSide::Left, "cam0", 640, 400), CameraGeometryError);
    EXPECT_THROW((void)makeRawCameraInfo(*calibration, CameraSide::Left, "cam0", 640, 480, 1.0),
                 CameraGeometryError);
    EXPECT_THROW((void)makeRawCameraInfo(*calibration, CameraSide::Left, "", 640, 480), CameraGeometryError);
    Eigen::Matrix<double, 3, 4> wrongBaseline = halfRight.info.projection;
    wrongBaseline(0, 3) *= 0.5;
    EXPECT_FALSE(projectionMatrixValid(wrongBaseline, 640, 480, CameraSide::Right, halfRight.baselineM));
}

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
namespace {

using LoopbackImagePublisher = rclcpp::Publisher<sensor_msgs::msg::Image>;

sensor_msgs::msg::Image makeLoopbackRosImage(std::int64_t stampNs, const std::string& frameId, std::uint8_t fill) {
    sensor_msgs::msg::Image message;
    const std::int64_t seconds = stampNs / 1'000'000'000LL;
    message.header.stamp.sec = static_cast<std::int32_t>(seconds);
    message.header.stamp.nanosec = static_cast<std::uint32_t>(stampNs % 1'000'000'000LL);
    message.header.frame_id = frameId;
    message.height = 48;
    message.width = 64;
    message.encoding = "mono8";
    message.is_bigendian = 0;
    message.step = 64;
    message.data.assign(static_cast<std::size_t>(message.step) * message.height, fill);
    return message;
}

struct LoopbackDelivery {
    ImageSource source{ImageSource::Front};
    bool cameraPresent{false};
    bool cameraValid{false};
    bool sharedPixels{false};
    bool sameHeader{false};
    std::string frameId;
    CameraId cameraId{CameraId::Front};
    std::int64_t sampleTimeNs{0};
    std::optional<std::int64_t> sourceStampNs;
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t stride{0};
    std::uint64_t sequence{0};
};

LoopbackDelivery recordLoopbackDelivery(const IncomingImage& incoming) {
    LoopbackDelivery record;
    record.source = incoming.source;
    record.sampleTimeNs = incoming.image.header.sampleTime.nanoseconds();
    record.width = incoming.image.width;
    record.height = incoming.image.height;
    record.stride = incoming.image.stride;
    record.sequence = incoming.image.header.sequence;
    record.cameraPresent = incoming.camera.has_value();
    if (incoming.camera) {
        const CameraFrame& camera = *incoming.camera;
        record.cameraValid = camera.isValid();
        record.sharedPixels = camera.data.get() == incoming.image.data.get();
        record.sameHeader = camera.header.sampleTime.nanoseconds() == incoming.image.header.sampleTime.nanoseconds();
        record.frameId = camera.frameId;
        record.cameraId = camera.cameraId;
        record.sourceStampNs = camera.sourceStampNs;
    }
    return record;
}

struct LoopbackCapture {
    std::mutex mutex;
    std::vector<LoopbackDelivery> front;
    std::vector<LoopbackDelivery> down;
};

bool waitForLoopbackSubscribers(const rclcpp::Node::SharedPtr& node,
                                const std::vector<LoopbackImagePublisher::SharedPtr>& publishers,
                                int timeoutMs = 8000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node);
        bool ready = !publishers.empty();
        for (const auto& publisher : publishers) {
            if (publisher->get_subscription_count() == 0) {
                ready = false;
                break;
            }
        }
        if (ready) {
            // 匹配刚完成后再等一个稳定窗口，避免首帧在 DDS 发现尾段丢失。
            const auto settle = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
            while (std::chrono::steady_clock::now() < settle) {
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

void publishLoopbackImage(const rclcpp::Node::SharedPtr& node, const LoopbackImagePublisher::SharedPtr& publisher,
                          sensor_msgs::msg::Image message, int settleMs = 140) {
    publisher->publish(message);
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(settleMs);
    while (std::chrono::steady_clock::now() < end) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

void waitLoopbackSettle(const rclcpp::Node::SharedPtr& node, int waitMs) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(waitMs);
    while (std::chrono::steady_clock::now() < end) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

}  // namespace

struct RosLoopbackContext {
    RosLoopbackContext() {
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }
    ~RosLoopbackContext() {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

// 同进程合成图像环回（不依赖进程间 DDS 发现；不连接真实设备/发布者）：
// 1) Ros2ImageBridge：frame_id trim/回退、unframed 交付、零拷贝 CameraFrame、零/未来时间戳丢弃；
// 2) VisionApplication：示例标定 + 回退 frame_id 下的 summary cameraFrames/unframedDelivered 计数。
TEST(VisionCameraWiringTest, RosBridgeAndApplicationSyntheticImageLoopback) {
    TempDir directory("ros_loopback");
    RosLoopbackContext rosContext;
    auto node = std::make_shared<rclcpp::Node>("wiring_loopback_publisher");
    auto clock = std::make_shared<RealClock>();

    // ---------- Phase 1: 配置回退 frame_id + frame_id 去空白 + 零/未来时间戳 + 非单调 sampleTime ----------
    {
        LoopbackCapture capture;
        Ros2ImageBridgeOptions options;
        options.nodeName = "wiring_loopback_a";
        options.frontTopic = "/wiring_loopback_a/front";
        options.downTopic = "/wiring_loopback_a/down";
        options.observationsTopic = "";
        options.frontFrameId = "vision_optical";
        options.downFrameId = "vision_optical";
        options.clock = clock;
        Ros2ImageBridge bridge(
            options,
            [&capture](IncomingImage incoming) {
                LoopbackDelivery delivery = recordLoopbackDelivery(incoming);
                std::lock_guard<std::mutex> lock(capture.mutex);
                capture.front.push_back(std::move(delivery));
            },
            [&capture](IncomingImage incoming) {
                LoopbackDelivery delivery = recordLoopbackDelivery(incoming);
                std::lock_guard<std::mutex> lock(capture.mutex);
                capture.down.push_back(std::move(delivery));
            });
        ASSERT_TRUE(bridge.start().isOk());
        ASSERT_TRUE(bridge.isRunning());
        const auto frontPublisher =
            node->create_publisher<sensor_msgs::msg::Image>(options.frontTopic, rclcpp::SensorDataQoS());
        const auto downPublisher =
            node->create_publisher<sensor_msgs::msg::Image>(options.downTopic, rclcpp::SensorDataQoS());
        ASSERT_TRUE(waitForLoopbackSubscribers(node, {frontPublisher, downPublisher}))
            << "ROS image bridge subscriptions not matched in-process";

        const std::int64_t base = node->now().nanoseconds();
        const auto offsetMs = [base](std::int64_t ms) { return base + ms * 1'000'000LL; };
        const std::int64_t frontStamps[4] = {offsetMs(-100), offsetMs(-10), offsetMs(-40), offsetMs(-200)};
        const std::int64_t downStamps[2] = {offsetMs(-100), offsetMs(-10)};
        // front：显式（带空白）、空→回退、纯空白→回退、显式旧戳（非单调）、零戳、未来戳。
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(frontStamps[0], " front_optical ", 10));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(frontStamps[1], "", 20));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(frontStamps[2], "   ", 30));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(frontStamps[3], "front_optical", 40));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(0, "front_optical", 50));
        const std::int64_t futureStamp = node->now().nanoseconds() + 500'000'000LL;
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(futureStamp, "front_optical", 51));
        // down：显式、空→回退、零戳。
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(downStamps[0], "cam1", 60));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(downStamps[1], "", 70));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(0, "cam1", 80));
        waitLoopbackSettle(node, 600);

        const Ros2ImageBridgeStats stats = bridge.stats();
        EXPECT_EQ(stats.front.received, 6U);
        EXPECT_EQ(stats.front.delivered, 4U);
        EXPECT_EQ(stats.front.deliveredWithoutFrameId, 0U);
        EXPECT_EQ(stats.front.droppedZeroTimestamp, 1U);
        EXPECT_EQ(stats.front.droppedFutureTimestamp, 1U);
        EXPECT_EQ(stats.front.droppedInvalidTimestamp, 0U);
        EXPECT_EQ(stats.front.droppedUnsupportedEncoding, 0U);
        EXPECT_EQ(stats.front.droppedInvalidFrame, 0U);
        EXPECT_EQ(stats.front.handlerErrors, 0U);
        EXPECT_EQ(stats.down.received, 3U);
        EXPECT_EQ(stats.down.delivered, 2U);
        EXPECT_EQ(stats.down.deliveredWithoutFrameId, 0U);
        EXPECT_EQ(stats.down.droppedZeroTimestamp, 1U);
        EXPECT_EQ(stats.down.droppedFutureTimestamp, 0U);
        EXPECT_EQ(stats.down.handlerErrors, 0U);

        std::vector<LoopbackDelivery> front;
        std::vector<LoopbackDelivery> down;
        {
            std::lock_guard<std::mutex> lock(capture.mutex);
            front = capture.front;
            down = capture.down;
        }
        ASSERT_EQ(front.size(), 4U);
        ASSERT_EQ(down.size(), 2U);
        EXPECT_EQ(front[0].frameId, "front_optical");
        EXPECT_EQ(front[1].frameId, "vision_optical");
        EXPECT_EQ(front[2].frameId, "vision_optical");
        EXPECT_EQ(front[3].frameId, "front_optical");
        for (std::size_t index = 0; index < front.size(); ++index) {
            EXPECT_EQ(front[index].source, ImageSource::Front);
            EXPECT_TRUE(front[index].cameraPresent);
            EXPECT_TRUE(front[index].cameraValid);
            EXPECT_TRUE(front[index].sharedPixels);
            EXPECT_TRUE(front[index].sameHeader);
            EXPECT_EQ(front[index].cameraId, CameraId::Front);
            EXPECT_EQ(front[index].width, 64U);
            EXPECT_EQ(front[index].height, 48U);
            EXPECT_EQ(front[index].stride, 64U);
            ASSERT_TRUE(front[index].sourceStampNs.has_value());
            EXPECT_EQ(*front[index].sourceStampNs, frontStamps[index]);
        }
        // sampleTime 按 ROS stamp 映射，旧戳帧确实造成业务时间倒退（仅统计，不丢弃）。
        EXPECT_LT(front[2].sampleTimeNs, front[1].sampleTimeNs);
        EXPECT_LT(front[3].sampleTimeNs, front[2].sampleTimeNs);
        EXPECT_EQ(down[0].frameId, "cam1");
        EXPECT_EQ(down[1].frameId, "vision_optical");
        for (std::size_t index = 0; index < down.size(); ++index) {
            EXPECT_EQ(down[index].source, ImageSource::Down);
            EXPECT_TRUE(down[index].cameraPresent);
            EXPECT_TRUE(down[index].cameraValid);
            EXPECT_TRUE(down[index].sharedPixels);
            EXPECT_EQ(down[index].cameraId, CameraId::Down);
            ASSERT_TRUE(down[index].sourceStampNs.has_value());
            EXPECT_EQ(*down[index].sourceStampNs, downStamps[index]);
        }
        bridge.stop();
        EXPECT_FALSE(bridge.isRunning());
    }

    // ---------- Phase 2: 无回退 frame_id → 两者皆空走 legacy unframed（camera=nullopt），计数可审计 ----------
    {
        LoopbackCapture capture;
        Ros2ImageBridgeOptions options;
        options.nodeName = "wiring_loopback_b";
        options.frontTopic = "/wiring_loopback_b/front";
        options.downTopic = "/wiring_loopback_b/down";
        options.observationsTopic = "";
        options.frontFrameId = "";
        options.downFrameId = "";
        options.clock = clock;
        Ros2ImageBridge bridge(
            options,
            [&capture](IncomingImage incoming) {
                LoopbackDelivery delivery = recordLoopbackDelivery(incoming);
                std::lock_guard<std::mutex> lock(capture.mutex);
                capture.front.push_back(std::move(delivery));
            },
            [&capture](IncomingImage incoming) {
                LoopbackDelivery delivery = recordLoopbackDelivery(incoming);
                std::lock_guard<std::mutex> lock(capture.mutex);
                capture.down.push_back(std::move(delivery));
            });
        ASSERT_TRUE(bridge.start().isOk());
        const auto frontPublisher =
            node->create_publisher<sensor_msgs::msg::Image>(options.frontTopic, rclcpp::SensorDataQoS());
        const auto downPublisher =
            node->create_publisher<sensor_msgs::msg::Image>(options.downTopic, rclcpp::SensorDataQoS());
        ASSERT_TRUE(waitForLoopbackSubscribers(node, {frontPublisher, downPublisher}));
        const std::int64_t base = node->now().nanoseconds();
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(base - 100'000'000LL, "front_rect", 1));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(base - 10'000'000LL, "", 2));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(base - 20'000'000LL, "   ", 3));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(0, "front_rect", 4));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(base - 100'000'000LL, "down_rect", 5));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(base - 10'000'000LL, "", 6));
        waitLoopbackSettle(node, 600);

        const Ros2ImageBridgeStats stats = bridge.stats();
        EXPECT_EQ(stats.front.received, 4U);
        EXPECT_EQ(stats.front.delivered, 3U);
        EXPECT_EQ(stats.front.deliveredWithoutFrameId, 2U);
        EXPECT_EQ(stats.front.droppedZeroTimestamp, 1U);
        EXPECT_EQ(stats.down.received, 2U);
        EXPECT_EQ(stats.down.delivered, 2U);
        EXPECT_EQ(stats.down.deliveredWithoutFrameId, 1U);

        std::vector<LoopbackDelivery> front;
        std::vector<LoopbackDelivery> down;
        {
            std::lock_guard<std::mutex> lock(capture.mutex);
            front = capture.front;
            down = capture.down;
        }
        ASSERT_EQ(front.size(), 3U);
        ASSERT_EQ(down.size(), 2U);
        EXPECT_TRUE(front[0].cameraPresent);
        EXPECT_EQ(front[0].frameId, "front_rect");
        EXPECT_EQ(front[0].cameraId, CameraId::Front);
        EXPECT_TRUE(front[0].sharedPixels);
        EXPECT_FALSE(front[1].cameraPresent);
        EXPECT_FALSE(front[2].cameraPresent);
        // legacy unframed 交付仍保留有效 ImageFrame（像素/尺寸/来源），不伪造 frame_id。
        for (std::size_t index = 1; index < front.size(); ++index) {
            EXPECT_EQ(front[index].source, ImageSource::Front);
            EXPECT_TRUE(front[index].frameId.empty());
            EXPECT_FALSE(front[index].sourceStampNs.has_value());
            EXPECT_EQ(front[index].width, 64U);
            EXPECT_EQ(front[index].height, 48U);
            EXPECT_EQ(front[index].stride, 64U);
        }
        EXPECT_TRUE(down[0].cameraPresent);
        EXPECT_EQ(down[0].frameId, "down_rect");
        EXPECT_EQ(down[0].cameraId, CameraId::Down);
        EXPECT_FALSE(down[1].cameraPresent);
        EXPECT_TRUE(down[1].frameId.empty());
        EXPECT_EQ(down[1].width, 64U);
        bridge.stop();
    }

    // ---------- Phase 3: VisionApplication 端到端 summary（示例标定 + 回退 frame_id） ----------
    {
        writeText(directory.path() / "camera.yaml", calibrationYaml("simulation_configured", "loopback-v1"));
        std::string text = onboardConfigText("    calibration_file: ./camera.yaml\n    frame_id: vision_optical\n");
        text = replaceFirstOrThrow(text, "    front_topic: /boom_birds/front_rect",
                                   "    front_topic: /wiring_loopback_app/front");
        text = replaceFirstOrThrow(text, "    down_topic: /boom_birds/down_rect",
                                   "    down_topic: /wiring_loopback_app/down");
        writeText(directory.path() / "loopback_app.yaml", text);
        const config::ApplicationConfig appConfig =
            config::loadApplicationConfig(directory.path() / "loopback_app.yaml", config::ApplicationMode::Onboard);
        const std::filesystem::path outputDirectory = directory.path() / "out";
        VisionApplication application(appConfig, outputDirectory);
        const Status started = application.start();
        ASSERT_TRUE(started.isOk()) << started.message();
        ASSERT_TRUE(application.isRunning());
        EXPECT_TRUE(application.hasCameraCalibration());

        const auto frontPublisher = node->create_publisher<sensor_msgs::msg::Image>(
            appConfig.sensor.cameras.frontTopic, rclcpp::SensorDataQoS());
        const auto downPublisher = node->create_publisher<sensor_msgs::msg::Image>(
            appConfig.sensor.cameras.downTopic, rclcpp::SensorDataQoS());
        ASSERT_TRUE(waitForLoopbackSubscribers(node, {frontPublisher, downPublisher}));
        const std::int64_t base = node->now().nanoseconds();
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(base - 100'000'000LL, "front_optical", 1));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(base - 10'000'000LL, "", 2));
        publishLoopbackImage(node, frontPublisher, makeLoopbackRosImage(0, "front_optical", 3));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(base - 100'000'000LL, "cam1", 4));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(base - 10'000'000LL, "", 5));
        publishLoopbackImage(node, downPublisher, makeLoopbackRosImage(0, "cam1", 6));
        waitLoopbackSettle(node, 1500);
        application.stop();
        EXPECT_FALSE(application.isRunning());

        const std::string summary = application.summaryJson();
        EXPECT_NE(summary.find("\"cameraCalibration\":{\"configured\":true"), std::string::npos) << summary;
        EXPECT_NE(summary.find("\"version\":\"loopback-v1\""), std::string::npos) << summary;
        EXPECT_NE(summary.find("\"provenance\":\"simulation_configured\""), std::string::npos) << summary;
        EXPECT_NE(summary.find("\"measured\":false"), std::string::npos) << summary;
        EXPECT_NE(summary.find("\"frameIdFallback\":\"vision_optical\""), std::string::npos) << summary;
        EXPECT_NE(summary.find("\"framesReceived\":6,\"framesDropped\":2,\"framesProcessed\":4,\"detections\":0"),
                  std::string::npos)
            << summary;
        EXPECT_NE(summary.find("\"front\":{\"detector\":\"not_configured\",\"status\":\"statistics_only\","
                                "\"message\":\"front detector not configured\",\"framesReceived\":3,"
                                "\"cameraFrames\":2,\"unframedDelivered\":0,\"framesDropped\":1,"
                                "\"framesProcessed\":2"),
                  std::string::npos)
            << summary;
        EXPECT_NE(summary.find("\"down\":{\"detector\":\"april_tag\",\"label\":\"tag36h11\","
                                "\"framesReceived\":3,\"cameraFrames\":2,\"unframedDelivered\":0,"
                                "\"framesDropped\":1,\"framesProcessed\":2"),
                  std::string::npos)
            << summary;
        EXPECT_NE(summary.find("\"dropReasons\":{\"zeroTimestamp\":2,"), std::string::npos) << summary;
        EXPECT_TRUE(std::filesystem::exists(application.detectionsPath()));
        EXPECT_EQ(std::filesystem::file_size(application.detectionsPath()), 0U);
    }
    node.reset();
}
#else
TEST(VisionCameraWiringTest, RosBridgeAndApplicationSyntheticImageLoopback) {
    GTEST_SKIP() << "requires BB_BUILD_ROS2=ON for in-process ROS image loopback";
}
#endif

}  // namespace
