#include "config/ConfigLoader.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "common/types/Time.hpp"

namespace boomBirds::config {
namespace {

using Path = std::filesystem::path;

constexpr const char* kConfigTemplate = R"YAML(schema: 1
mode: @MODE@
logging:
  directory: logs
  queue_capacity: 4096
  level: info
  console: false
  flush_timeout_ms: 2000
sensor:
  tmf:
    zones_per_side: 32
    encoding: slant_mm
    fov_diagonal_deg: 80.0
    aspect_ratio: 1.3333333333333333
    max_slant_range_m: 2.3
    max_slant_range_16_m: 5.0
  cameras:
    enabled: false
    front_topic: /boom_birds/front_rect
    down_topic: /boom_birds/down_rect
    tmf_topic: /boom_birds/tmf_slant_mm
    capture_width: 640
    capture_height: 480
    capture_rate_hz: 20
    device_path: ""
algorithm:
  velocity:
    kp: [2.0, 2.0, 2.0]
    kv: [1.0, 1.0, 1.0]
    max_velocity_mps: 2.0
    max_command_velocity_mps: 0.3
    max_acceleration_mps2: 0.3
    max_position_error_m: 1.0
    max_feedback_velocity_error_mps: 0.3
    max_tilt_rad: 0.3490658504
    alignment_samples: 10
    alignment_tolerance_rad: 0.0872664626
    alignment_tilt_rad: 0.1745329252
    reset_position_margin_m: 0.2
    alignment_stable_speed_mps: 0.15
    acceleration_feedforward: false
    max_step_gap_s: 0.5
    initial_step_s: 0.02
  guard:
    enabled: true
    stop_on_invalid_tmf: true
    stop_on_stale_tmf: true
    minimum_valid_zone_ratio: 0.25
    vertical_half_height_m: 0.165
    lane_half_width_m: 0.14
    docking_half_width_m: 0.116
    docking_radius_m: 1.35
    docking_speed_threshold_mps: 0.8
    lane_width_slope: 0.05
    lane_width_speed_span_mps: 1.4
    min_speed_for_dynamic_lane_mps: 0.35
    reaction_time_s: 0.2
    braking_deceleration_mps2: 0.3
    stop_margin_m: 0.15
    min_lane_length_m: 0.28
  timing:
    control_period_ms: 20
    background_period_ms: 1000
    telemetry_timeout_ms: 150
    navigation_timeout_ms: 150
    tmf_freshness_ms: 200
    telemetry_stall_ms: 150
    velocity_feedback_timeout_ms: 3000
    command_validity_ms: 100
    min_prestream_ms: 2000
    startup_timeout_ms: 10000
    shutdown_timeout_ms: 3000
output:
  authorization: @AUTH@
  hardware_verified: @HW@
  max_command_age_ms: 60
  future_tolerance_ms: 30
  max_telemetry_age_ms: 150
  max_navigation_age_ms: 150
  min_prestream_ms: 2000
  require_prestream: true
  require_offboard_readback: true
  expected_producer_id: 1
calibration_file: "@CAL@"
mission_source: @MISSION_SOURCE@
mission_file: @MISSION@
mavros_namespace: /mavros
replay_file: @REPLAY@
replay_output_directory: @REPLAY_DIR@
)YAML";

struct ConfigOptions {
    std::string mode{"onboard"};
    std::string authorization{"dry_run"};
    std::string hardwareVerified{"false"};
    std::string calibration;
    std::string missionSource{"config"};
    std::string missionFile{"missions/hover.yaml"};
    std::string replayFile{"\"\""};
    std::string replayDirectory{"\"\""};
};

class TempDir {
public:
    TempDir() {
        static std::atomic<int> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("bb_config_loader_test_" + std::to_string(stamp) + "_" + std::to_string(counter.fetch_add(1)));
        std::error_code error;
        std::filesystem::create_directories(path_, error);
        if (error) {
            path_.clear();
        }
    }

    ~TempDir() {
        if (!path_.empty()) {
            std::error_code error;
            std::filesystem::remove_all(path_, error);
        }
    }

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;

    [[nodiscard]] const Path& path() const { return path_; }

private:
    Path path_;
};

void replaceAll(std::string& text, const std::string& from, const std::string& to) {
    std::size_t position = 0;
    while ((position = text.find(from, position)) != std::string::npos) {
        text.replace(position, from.size(), to);
        position += to.size();
    }
}

bool replaceOnce(std::string& text, const std::string& from, const std::string& to) {
    const auto position = text.find(from);
    if (position == std::string::npos) {
        return false;
    }
    text.replace(position, from.size(), to);
    return true;
}

bool removeKeyLine(std::string& text, const std::string& line) {
    const auto position = text.find(line);
    if (position == std::string::npos) {
        return false;
    }
    std::size_t indent = 0;
    while (indent < line.size() && line[indent] == ' ') {
        ++indent;
    }
    text.replace(position, line.size(), line.substr(0, indent) + "# removed");
    return true;
}

Path writeTextFile(const Path& path, const std::string& content) {
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    if (!stream.is_open()) {
        ADD_FAILURE() << "cannot write test file " << path;
        return path;
    }
    stream << content;
    stream.close();
    EXPECT_TRUE(stream.good()) << "failed writing test file " << path;
    return path;
}

std::string renderConfig(const ConfigOptions& options) {
    std::string text = kConfigTemplate;
    replaceAll(text, "@MODE@", options.mode);
    replaceAll(text, "@AUTH@", options.authorization);
    replaceAll(text, "@HW@", options.hardwareVerified);
    replaceAll(text, "@CAL@", options.calibration);
    replaceAll(text, "@MISSION_SOURCE@", options.missionSource);
    replaceAll(text, "@MISSION@", options.missionFile);
    replaceAll(text, "@REPLAY@", options.replayFile);
    replaceAll(text, "@REPLAY_DIR@", options.replayDirectory);
    return text;
}

std::string calibrationYaml(const std::string& provenance, const std::string& version,
                            const std::string& offset) {
    return "schema: 1\n"
           "tof_mount:\n"
           "  offset_body_flu_m: " +
           offset + "\n"
           "  version: " +
           version + "\n"
           "  provenance: " +
           provenance + "\n";
}

std::string defaultCalibrationYaml(const std::string& provenance) {
    return calibrationYaml(provenance, "cad-175g-v1",
                           "[0.05608412694438869, 0.00082871272153067, 0.01911856477543360]");
}

class ConfigLoaderTest : public ::testing::Test {
protected:
    Path ensureCalibration(const std::string& provenance = "cad_derived_unverified") {
        const Path path = temp_.path() / ("calibration_" + provenance + ".yaml");
        if (!std::filesystem::exists(path)) {
            writeTextFile(path, defaultCalibrationYaml(provenance));
        }
        return path;
    }

    Path writeValidConfig(const std::string& name, ConfigOptions options = {}) {
        if (options.calibration.empty()) {
            options.calibration = ensureCalibration().string();
        }
        return writeTextFile(temp_.path() / name, renderConfig(options));
    }

    TempDir temp_;
};

std::string configErrorOf(const std::function<void()>& action) {
    try {
        action();
    } catch (const ConfigError& error) {
        return error.what();
    } catch (const std::exception& error) {
        ADD_FAILURE() << "expected ConfigError, got other exception: " << error.what();
        return {};
    }
    ADD_FAILURE() << "expected ConfigError, but no exception was thrown";
    return {};
}

void expectConfigError(const std::function<void()>& action, const Path& file, const std::string& keyPath,
                       const std::string& extra = {}) {
    const std::string message = configErrorOf(action);
    if (message.empty()) {
        return;
    }
    EXPECT_NE(message.find(file.string()), std::string::npos) << "error message: " << message;
    EXPECT_NE(message.find(keyPath), std::string::npos) << "error message: " << message;
    if (!extra.empty()) {
        EXPECT_NE(message.find(extra), std::string::npos) << "error message: " << message;
    }
}

TEST_F(ConfigLoaderTest, OdometryContractRequiresExplicitRawImuExtrinsics) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    const auto parse = [&](const std::string& extra) {
        auto text = renderConfig(options);
        text.insert(text.find("  tmf:"), "  odometry:\n    source: openvins_imu\n    topic: /vio/raw\n"
                    "    world_frame: world\n    child_frame: imu\n" + extra);
        const auto path = writeTextFile(temp_.path() / "odom.yaml", text);
        return loadApplicationConfig(path, ApplicationMode::Onboard).sensor.odometry;
    };
    EXPECT_THROW(parse(""), ConfigError);
    EXPECT_THROW(parse("    body_origin_in_imu_m: [0,0,0]\n    body_to_imu_wxyz: [2,0,0,0]\n"), ConfigError);
    auto cfg = parse("    body_origin_in_imu_m: [0.1,0,0]\n    body_to_imu_wxyz: [1,0,0,0]\n");
    EXPECT_EQ(cfg.source, OdometrySource::OpenVinsImu);
    EXPECT_EQ(cfg.topic, "/vio/raw");
    EXPECT_DOUBLE_EQ(cfg.bodyOriginInImuM->x(), 0.1);
}

TEST_F(ConfigLoaderTest, LoadsAllFields) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "simulation";
    options.authorization = "simulation_only";
    options.missionSource = "simulation";
    options.missionFile = "\"\"";
    options.replayFile = "../replay_input.jsonl";
    options.replayDirectory = "../replay_out";
    std::string text = renderConfig(options);
    const std::vector<std::pair<std::string, std::string>> replacements = {
        {"queue_capacity: 4096", "queue_capacity: 1234"},
        {"level: info", "level: debug"},
        {"console: false", "console: true"},
        {"flush_timeout_ms: 2000", "flush_timeout_ms: 2500"},
        {"zones_per_side: 32", "zones_per_side: 16"},
        {"encoding: slant_mm", "encoding: axial_m"},
        {"fov_diagonal_deg: 80.0", "fov_diagonal_deg: 75.0"},
        {"aspect_ratio: 1.3333333333333333", "aspect_ratio: 1.5"},
        {"max_slant_range_m: 2.3", "max_slant_range_m: 3.5"},
        {"max_slant_range_16_m: 5.0", "max_slant_range_16_m: 6.0"},
        {"    enabled: false", "    enabled: true"},
        {"front_topic: /boom_birds/front_rect", "front_topic: /test/front"},
        {"down_topic: /boom_birds/down_rect", "down_topic: /test/down"},
        {"tmf_topic: /boom_birds/tmf_slant_mm", "tmf_topic: /test/tmf"},
        {"capture_width: 640", "capture_width: 1280"},
        {"capture_height: 480", "capture_height: 720"},
        {"capture_rate_hz: 20", "capture_rate_hz: 30"},
        {R"(device_path: "")", "device_path: /dev/video0"},
        {"kp: [2.0, 2.0, 2.0]", "kp: [3.0, 3.5, 4.0]"},
        {"kv: [1.0, 1.0, 1.0]", "kv: [1.5, 1.25, 1.0]"},
        {"max_velocity_mps: 2.0", "max_velocity_mps: 2.5"},
        {"max_command_velocity_mps: 0.3", "max_command_velocity_mps: 0.4"},
        {"max_acceleration_mps2: 0.3", "max_acceleration_mps2: 0.5"},
        {"max_position_error_m: 1.0", "max_position_error_m: 1.5"},
        {"max_feedback_velocity_error_mps: 0.3", "max_feedback_velocity_error_mps: 0.35"},
        {"max_tilt_rad: 0.3490658504", "max_tilt_rad: 0.36"},
        {"alignment_samples: 10", "alignment_samples: 12"},
        {"alignment_tolerance_rad: 0.0872664626", "alignment_tolerance_rad: 0.1"},
        {"alignment_tilt_rad: 0.1745329252", "alignment_tilt_rad: 0.2"},
        {"reset_position_margin_m: 0.2", "reset_position_margin_m: 0.25"},
        {"alignment_stable_speed_mps: 0.15", "alignment_stable_speed_mps: 0.2"},
        {"acceleration_feedforward: false", "acceleration_feedforward: true"},
        {"max_step_gap_s: 0.5", "max_step_gap_s: 0.6"},
        {"initial_step_s: 0.02", "initial_step_s: 0.03"},
        {"minimum_valid_zone_ratio: 0.25", "minimum_valid_zone_ratio: 0.4"},
        {"vertical_half_height_m: 0.165", "vertical_half_height_m: 0.18"},
        {"lane_half_width_m: 0.14", "lane_half_width_m: 0.15"},
        {"docking_half_width_m: 0.116", "docking_half_width_m: 0.12"},
        {"docking_radius_m: 1.35", "docking_radius_m: 1.5"},
        {"docking_speed_threshold_mps: 0.8", "docking_speed_threshold_mps: 0.9"},
        {"lane_width_slope: 0.05", "lane_width_slope: 0.06"},
        {"lane_width_speed_span_mps: 1.4", "lane_width_speed_span_mps: 1.6"},
        {"min_speed_for_dynamic_lane_mps: 0.35", "min_speed_for_dynamic_lane_mps: 0.4"},
        {"reaction_time_s: 0.2", "reaction_time_s: 0.25"},
        {"braking_deceleration_mps2: 0.3", "braking_deceleration_mps2: 0.4"},
        {"stop_margin_m: 0.15", "stop_margin_m: 0.2"},
        {"min_lane_length_m: 0.28", "min_lane_length_m: 0.3"},
        {"control_period_ms: 20", "control_period_ms: 25"},
        {"background_period_ms: 1000", "background_period_ms: 500"},
        {"telemetry_timeout_ms: 150", "telemetry_timeout_ms: 180"},
        {"navigation_timeout_ms: 150", "navigation_timeout_ms: 170"},
        {"tmf_freshness_ms: 200", "tmf_freshness_ms: 220"},
        {"telemetry_stall_ms: 150", "telemetry_stall_ms: 160"},
        {"velocity_feedback_timeout_ms: 3000", "velocity_feedback_timeout_ms: 3500"},
        {"command_validity_ms: 100", "command_validity_ms: 120"},
        {"startup_timeout_ms: 10000", "startup_timeout_ms: 12000"},
        {"shutdown_timeout_ms: 3000", "shutdown_timeout_ms: 3500"},
        {"max_command_age_ms: 60", "max_command_age_ms: 70"},
        {"future_tolerance_ms: 30", "future_tolerance_ms: 40"},
        {"max_telemetry_age_ms: 150", "max_telemetry_age_ms: 200"},
        {"max_navigation_age_ms: 150", "max_navigation_age_ms: 180"},
        {"require_prestream: true", "require_prestream: false"},
        {"require_offboard_readback: true", "require_offboard_readback: false"},
        {"expected_producer_id: 1", "expected_producer_id: 7"},
        {"mavros_namespace: /mavros", "mavros_namespace: /test/ns"},
    };
    for (const auto& [from, to] : replacements) {
        ASSERT_TRUE(replaceOnce(text, from, to)) << "template missing: " << from;
    }
    const Path configPath = writeTextFile(temp_.path() / "custom.yaml", text);

    ApplicationConfig config;
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Simulation));

    EXPECT_EQ(config.mode, ApplicationMode::Simulation);
    EXPECT_EQ(config.configPath, configPath.string());
    EXPECT_FALSE(config.allowRealOutput);

    EXPECT_EQ(config.logging.directory, "logs");
    EXPECT_EQ(config.logging.queueCapacity, 1234u);
    EXPECT_EQ(config.logging.level, "debug");
    EXPECT_TRUE(config.logging.console);
    EXPECT_EQ(config.logging.flushTimeout, milliseconds(2500));

    EXPECT_EQ(config.sensor.tmf.zonesPerSide, 16);
    EXPECT_EQ(config.sensor.tmf.encoding, TmfEncoding::AxialMeters);
    EXPECT_DOUBLE_EQ(config.sensor.tmf.fovDiagonalDeg, 75.0);
    EXPECT_DOUBLE_EQ(config.sensor.tmf.aspectRatio, 1.5);
    EXPECT_DOUBLE_EQ(config.sensor.tmf.maxSlantRangeM, 3.5);
    EXPECT_DOUBLE_EQ(config.sensor.tmf.maxSlantRange16M, 6.0);
    EXPECT_TRUE(config.sensor.cameras.enabled);
    EXPECT_EQ(config.sensor.cameras.frontTopic, "/test/front");
    EXPECT_EQ(config.sensor.cameras.downTopic, "/test/down");
    EXPECT_EQ(config.sensor.cameras.tmfTopic, "/test/tmf");
    EXPECT_EQ(config.sensor.cameras.captureWidth, 1280);
    EXPECT_EQ(config.sensor.cameras.captureHeight, 720);
    EXPECT_EQ(config.sensor.cameras.captureRateHz, 30);
    EXPECT_EQ(config.sensor.cameras.devicePath, "/dev/video0");

    EXPECT_TRUE(config.algorithm.velocity.kp.isApprox(Vec3{3.0, 3.5, 4.0}));
    EXPECT_TRUE(config.algorithm.velocity.kv.isApprox(Vec3{1.5, 1.25, 1.0}));
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxVelocityMps, 2.5);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxCommandVelocityMps, 0.4);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxAccelerationMps2, 0.5);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxPositionErrorM, 1.5);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxFeedbackVelocityErrorMps, 0.35);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxTiltRad, 0.36);
    EXPECT_EQ(config.algorithm.velocity.alignmentSamples, 12);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.alignmentToleranceRad, 0.1);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.alignmentTiltRad, 0.2);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.resetPositionMarginM, 0.25);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.alignmentStableSpeedMps, 0.2);
    EXPECT_TRUE(config.algorithm.velocity.accelerationFeedforward);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxStepGapS, 0.6);
    EXPECT_DOUBLE_EQ(config.algorithm.velocity.initialStepS, 0.03);

    EXPECT_TRUE(config.algorithm.guard.enabled);
    EXPECT_TRUE(config.algorithm.guard.stopOnInvalidTmf);
    EXPECT_TRUE(config.algorithm.guard.stopOnStaleTmf);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.minimumValidZoneRatio, 0.4);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.verticalHalfHeightM, 0.18);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.laneHalfWidthM, 0.15);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.dockingHalfWidthM, 0.12);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.dockingRadiusM, 1.5);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.dockingSpeedThresholdMps, 0.9);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.laneWidthSlope, 0.06);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.laneWidthSpeedSpanMps, 1.6);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.minSpeedForDynamicLaneMps, 0.4);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.reactionTimeS, 0.25);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.brakingDecelerationMps2, 0.4);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.stopMarginM, 0.2);
    EXPECT_DOUBLE_EQ(config.algorithm.guard.minLaneLengthM, 0.3);

    EXPECT_EQ(config.algorithm.timing.controlPeriod, milliseconds(25));
    EXPECT_EQ(config.algorithm.timing.backgroundPeriod, milliseconds(500));
    EXPECT_EQ(config.algorithm.timing.telemetryTimeout, milliseconds(180));
    EXPECT_EQ(config.algorithm.timing.navigationTimeout, milliseconds(170));
    EXPECT_EQ(config.algorithm.timing.tmfFreshness, milliseconds(220));
    EXPECT_EQ(config.algorithm.timing.telemetryStall, milliseconds(160));
    EXPECT_EQ(config.algorithm.timing.velocityFeedbackTimeout, milliseconds(3500));
    EXPECT_EQ(config.algorithm.timing.commandValidity, milliseconds(120));
    EXPECT_EQ(config.algorithm.timing.startupTimeout, milliseconds(12000));
    EXPECT_EQ(config.algorithm.timing.shutdownTimeout, milliseconds(3500));

    EXPECT_EQ(config.output.authorization, OutputAuthorization::SimulationOnly);
    EXPECT_FALSE(config.output.hardwareVerified);
    EXPECT_EQ(config.output.maxCommandAge, milliseconds(70));
    EXPECT_EQ(config.output.futureTolerance, milliseconds(40));
    EXPECT_EQ(config.output.maxTelemetryAge, milliseconds(200));
    EXPECT_EQ(config.output.maxNavigationAge, milliseconds(180));
    EXPECT_EQ(config.output.minPrestream, milliseconds(2000));
    EXPECT_FALSE(config.output.requirePrestream);
    EXPECT_FALSE(config.output.requireOffboardReadback);
    EXPECT_EQ(config.output.expectedProducerId, 7u);

    EXPECT_EQ(config.missionSource, MissionSourceKind::Simulation);
    EXPECT_TRUE(config.missionFile.empty());
    EXPECT_EQ(config.mavrosNamespace, "/test/ns");
    EXPECT_TRUE(config.replayFile.empty() == false);
    EXPECT_TRUE(Path(config.replayFile).is_absolute());
    EXPECT_EQ(Path(config.replayFile).filename(), "replay_input.jsonl");
    EXPECT_TRUE(Path(config.replayOutputDirectory).is_absolute());
    EXPECT_EQ(Path(config.replayOutputDirectory).filename(), "replay_out");
    EXPECT_EQ(config.calibrationFile, ensureCalibration().string());
    ASSERT_TRUE(config.sensor.tofMount.offsetBodyFluM.has_value());
    EXPECT_TRUE(config.sensor.tofMount.offsetBodyFluM->isApprox(
        Vec3{0.05608412694438869, 0.00082871272153067, 0.01911856477543360}));
    EXPECT_EQ(config.sensor.tofMount.calibrationVersion, "cad-175g-v1");
    EXPECT_EQ(config.sensor.tofMount.provenance, "cad_derived_unverified");
}

TEST_F(ConfigLoaderTest, LoadsDeliveredRuntimeConfigs) {
    const Path onboardRoot = BB_ONBOARD_SOURCE_DIR;
    const Path expectedCalibration =
        (onboardRoot / "config/calibration/tof_cad_reference.yaml").lexically_normal();
    const Path expectedMission = (onboardRoot / "config/missions/hover.yaml").lexically_normal();
    const Path expectedReplay = (onboardRoot / "tests/fixtures/replay/basic_replay.jsonl").lexically_normal();

    const auto checkCommon = [&](const ApplicationConfig& config, const Path& configPath) {
        EXPECT_EQ(config.configPath, configPath.lexically_normal().string());
        EXPECT_EQ(Path(config.calibrationFile), expectedCalibration);
        EXPECT_TRUE(Path(config.calibrationFile).is_absolute());
        EXPECT_EQ(Path(config.missionFile), expectedMission);
        EXPECT_TRUE(Path(config.missionFile).is_absolute());
        EXPECT_EQ(config.missionSource, MissionSourceKind::Config);
        EXPECT_EQ(config.mavrosNamespace, "/mavros");
        EXPECT_FALSE(config.allowRealOutput);
        ASSERT_TRUE(config.sensor.tofMount.offsetBodyFluM.has_value());
        EXPECT_DOUBLE_EQ(config.sensor.tofMount.offsetBodyFluM->x(), 0.05608412694438869);
        EXPECT_DOUBLE_EQ(config.sensor.tofMount.offsetBodyFluM->y(), 0.00082871272153067);
        EXPECT_DOUBLE_EQ(config.sensor.tofMount.offsetBodyFluM->z(), 0.01911856477543360);
        EXPECT_EQ(config.sensor.tofMount.calibrationVersion, "cad-175g-v1");
        EXPECT_EQ(config.sensor.tofMount.provenance, "cad_derived_unverified");
        EXPECT_EQ(config.logging.queueCapacity, 4096u);
        EXPECT_EQ(config.logging.level, "info");
        EXPECT_FALSE(config.logging.console);
        EXPECT_EQ(config.logging.flushTimeout, milliseconds(2000));
        EXPECT_EQ(config.sensor.tmf.zonesPerSide, 32);
        EXPECT_EQ(config.sensor.tmf.encoding, TmfEncoding::SlantMillimeters);
        EXPECT_EQ(config.sensor.cameras.captureWidth, 640);
        EXPECT_EQ(config.sensor.cameras.captureHeight, 480);
        EXPECT_EQ(config.sensor.cameras.captureRateHz, 20);
        EXPECT_TRUE(config.algorithm.velocity.kp.isApprox(Vec3{2.0, 2.0, 2.0}));
        EXPECT_TRUE(config.algorithm.velocity.kv.isApprox(Vec3{1.0, 1.0, 1.0}));
        EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxVelocityMps, 2.0);
        EXPECT_DOUBLE_EQ(config.algorithm.velocity.maxCommandVelocityMps, 0.3);
        EXPECT_DOUBLE_EQ(config.algorithm.guard.dockingHalfWidthM, 0.116);
        EXPECT_DOUBLE_EQ(config.algorithm.guard.reactionTimeS, 0.2);
        EXPECT_EQ(config.algorithm.timing.controlPeriod, milliseconds(20));
        EXPECT_EQ(config.algorithm.timing.telemetryTimeout, milliseconds(150));
        EXPECT_EQ(config.algorithm.timing.startupTimeout, milliseconds(10000));
        EXPECT_FALSE(config.output.hardwareVerified);
        EXPECT_EQ(config.output.expectedProducerId, 1u);
        EXPECT_EQ(config.output.minPrestream, milliseconds(2000));
    };

    const Path onboardPath = (onboardRoot / "config/runtime/onboard.yaml").lexically_normal();
    ASSERT_TRUE(std::filesystem::is_regular_file(onboardPath)) << onboardPath;
    ApplicationConfig onboard;
    ASSERT_NO_THROW(onboard = loadApplicationConfig(onboardPath, ApplicationMode::Onboard));
    EXPECT_EQ(onboard.mode, ApplicationMode::Onboard);
    EXPECT_EQ(onboard.output.authorization, OutputAuthorization::DryRun);
    EXPECT_TRUE(onboard.replayFile.empty());
    EXPECT_TRUE(onboard.replayOutputDirectory.empty());
    checkCommon(onboard, onboardPath);

    const Path simulationPath = (onboardRoot / "config/runtime/simulation.yaml").lexically_normal();
    ASSERT_TRUE(std::filesystem::is_regular_file(simulationPath)) << simulationPath;
    ApplicationConfig simulation;
    ASSERT_NO_THROW(simulation = loadApplicationConfig(simulationPath, ApplicationMode::Simulation));
    EXPECT_EQ(simulation.mode, ApplicationMode::Simulation);
    EXPECT_EQ(simulation.output.authorization, OutputAuthorization::SimulationOnly);
    EXPECT_TRUE(simulation.replayFile.empty());
    EXPECT_TRUE(simulation.replayOutputDirectory.empty());
    checkCommon(simulation, simulationPath);

    const Path replayPath = (onboardRoot / "config/runtime/replay.yaml").lexically_normal();
    ASSERT_TRUE(std::filesystem::is_regular_file(replayPath)) << replayPath;
    ApplicationConfig replay;
    ASSERT_NO_THROW(replay = loadApplicationConfig(replayPath, ApplicationMode::Replay));
    EXPECT_EQ(replay.mode, ApplicationMode::Replay);
    EXPECT_EQ(replay.output.authorization, OutputAuthorization::DryRun);
    EXPECT_EQ(Path(replay.replayFile), expectedReplay);
    EXPECT_TRUE(Path(replay.replayFile).is_absolute());
    EXPECT_TRUE(replay.replayOutputDirectory.empty());
    checkCommon(replay, replayPath);
}

TEST_F(ConfigLoaderTest, ResolvesRelativePathsAgainstConfigDirectory) {
    const Path runtimeDir = temp_.path() / "configs/runtime";
    const Path calibrationFile = temp_.path() / "configs/calibration/cal.yaml";
    writeTextFile(calibrationFile, defaultCalibrationYaml("cad_derived_unverified"));
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "replay";
    options.authorization = "dry_run";
    options.calibration = "../calibration/cal.yaml";
    options.missionFile = "../missions/hover.yaml";
    options.replayFile = "../../fixtures/replay/basic_replay.jsonl";
    options.replayDirectory = "../out/replay";
    const Path configPath = writeTextFile(runtimeDir / "app.yaml", renderConfig(options));

    ApplicationConfig config;
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Replay));
    EXPECT_TRUE(Path(config.configPath).is_absolute());
    EXPECT_EQ(Path(config.configPath), configPath.lexically_normal());
    EXPECT_EQ(Path(config.calibrationFile), calibrationFile.lexically_normal());
    EXPECT_EQ(Path(config.missionFile), (temp_.path() / "configs/missions/hover.yaml").lexically_normal());
    EXPECT_EQ(Path(config.replayFile), (temp_.path() / "fixtures/replay/basic_replay.jsonl").lexically_normal());
    EXPECT_EQ(Path(config.replayOutputDirectory), (temp_.path() / "configs/out/replay").lexically_normal());
    EXPECT_EQ(config.missionSource, MissionSourceKind::Config);
    EXPECT_EQ(config.output.authorization, OutputAuthorization::DryRun);

    // 绝对路径字段原样规范化，不再拼接配置目录。
    ConfigOptions absoluteOptions;
    absoluteOptions.mode = "replay";
    absoluteOptions.calibration = calibrationFile.string();
    absoluteOptions.missionFile = (temp_.path() / "absolute_mission.yaml").string();
    absoluteOptions.replayFile = (temp_.path() / "absolute_replay.jsonl").string();
    absoluteOptions.replayDirectory = (temp_.path() / "absolute_out").string();
    const Path absoluteConfigPath = writeTextFile(runtimeDir / "absolute.yaml", renderConfig(absoluteOptions));
    ApplicationConfig absoluteConfig;
    ASSERT_NO_THROW(absoluteConfig = loadApplicationConfig(absoluteConfigPath, ApplicationMode::Replay));
    EXPECT_EQ(Path(absoluteConfig.calibrationFile), calibrationFile.lexically_normal());
    EXPECT_EQ(Path(absoluteConfig.missionFile), (temp_.path() / "absolute_mission.yaml").lexically_normal());
    EXPECT_EQ(Path(absoluteConfig.replayFile), (temp_.path() / "absolute_replay.jsonl").lexically_normal());
    EXPECT_EQ(Path(absoluteConfig.replayOutputDirectory), (temp_.path() / "absolute_out").lexically_normal());
}

TEST_F(ConfigLoaderTest, RejectsMissingRequiredKey) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    std::string text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "  queue_capacity: 4096"));
    const Path configPath = writeTextFile(temp_.path() / "missing_queue.yaml", text);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Onboard); }, configPath,
                      "logging.queue_capacity");

    text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "mode: onboard"));
    const Path modePath = writeTextFile(temp_.path() / "missing_mode.yaml", text);
    expectConfigError([&] { loadApplicationConfig(modePath, ApplicationMode::Onboard); }, modePath, "mode");

    text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "  hardware_verified: false"));
    const Path hardwarePath = writeTextFile(temp_.path() / "missing_hardware.yaml", text);
    expectConfigError([&] { loadApplicationConfig(hardwarePath, ApplicationMode::Onboard); }, hardwarePath,
                      "output.hardware_verified");
}

TEST_F(ConfigLoaderTest, RejectsTypeMismatch) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    std::string text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "queue_capacity: 4096", "queue_capacity: many"));
    Path path = writeTextFile(temp_.path() / "bad_queue_type.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "logging.queue_capacity");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "console: false", "console: maybe"));
    path = writeTextFile(temp_.path() / "bad_bool_type.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "logging.console");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "kp: [2.0, 2.0, 2.0]", "kp: [2.0, 2.0]"));
    path = writeTextFile(temp_.path() / "bad_vec_len.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "algorithm.velocity.kp");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "control_period_ms: 20", "control_period_ms: 20.5"));
    path = writeTextFile(temp_.path() / "bad_int_type.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.timing.control_period_ms");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "mode: onboard", "mode: [onboard]"));
    path = writeTextFile(temp_.path() / "bad_mode_type.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "mode");
}

TEST_F(ConfigLoaderTest, RejectsOutOfRangeAndNonFiniteValues) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    const auto expectMutation = [&](const std::string& name, const std::string& from, const std::string& to,
                                    const std::string& keyPath, ApplicationMode mode = ApplicationMode::Onboard) {
        std::string text = renderConfig(options);
        ASSERT_TRUE(replaceOnce(text, from, to)) << from;
        const Path path = writeTextFile(temp_.path() / name, text);
        expectConfigError([&] { loadApplicationConfig(path, mode); }, path, keyPath);
    };

    expectMutation("queue_zero.yaml", "queue_capacity: 4096", "queue_capacity: 0", "logging.queue_capacity");
    expectMutation("control_period_zero.yaml", "control_period_ms: 20", "control_period_ms: 0",
                   "algorithm.timing.control_period_ms");
    expectMutation("control_period_high.yaml", "control_period_ms: 20", "control_period_ms: 1001",
                   "algorithm.timing.control_period_ms");
    expectMutation("telemetry_timeout_zero.yaml", "telemetry_timeout_ms: 150", "telemetry_timeout_ms: 0",
                   "algorithm.timing.telemetry_timeout_ms");
    expectMutation("velocity_feedback_timeout_zero.yaml", "velocity_feedback_timeout_ms: 3000",
                   "velocity_feedback_timeout_ms: 0", "algorithm.timing.velocity_feedback_timeout_ms");
    expectMutation("max_command_age_zero.yaml", "max_command_age_ms: 60", "max_command_age_ms: 0",
                   "output.max_command_age_ms");
    expectMutation("guard_reaction_zero.yaml", "reaction_time_s: 0.2", "reaction_time_s: 0.0",
                   "algorithm.guard.reaction_time_s");
    expectMutation("guard_docking_half_too_wide.yaml", "docking_half_width_m: 0.116", "docking_half_width_m: 0.2",
                   "algorithm.guard.docking_half_width_m");
    expectMutation("guard_braking_exceeds_controller.yaml", "braking_deceleration_mps2: 0.3",
                   "braking_deceleration_mps2: 0.6", "algorithm.guard.braking_deceleration_mps2");
    expectMutation("guard_coverage_zero.yaml", "minimum_valid_zone_ratio: 0.25", "minimum_valid_zone_ratio: 0.0",
                   "algorithm.guard.minimum_valid_zone_ratio");
    expectMutation("guard_coverage_above_one.yaml", "minimum_valid_zone_ratio: 0.25",
                   "minimum_valid_zone_ratio: 1.5", "algorithm.guard.minimum_valid_zone_ratio");
    expectMutation("guard_stop_invalid_false.yaml", "stop_on_invalid_tmf: true", "stop_on_invalid_tmf: false",
                   "algorithm.guard.stop_on_invalid_tmf");
    expectMutation("guard_stop_stale_false.yaml", "stop_on_stale_tmf: true", "stop_on_stale_tmf: false",
                   "algorithm.guard.stop_on_stale_tmf");
    expectMutation("guard_min_speed_too_high.yaml", "min_speed_for_dynamic_lane_mps: 0.35",
                   "min_speed_for_dynamic_lane_mps: 1.5", "algorithm.guard.min_speed_for_dynamic_lane_mps");
    expectMutation("velocity_kp_zero.yaml", "kp: [2.0, 2.0, 2.0]", "kp: [0.0, 2.0, 2.0]", "algorithm.velocity.kp");
    expectMutation("velocity_alignment_samples_one.yaml", "alignment_samples: 10", "alignment_samples: 1",
                   "algorithm.velocity.alignment_samples");
    expectMutation("timing_prestream_mismatch.yaml", "    min_prestream_ms: 2000", "    min_prestream_ms: 1500",
                   "algorithm.timing.min_prestream_ms");
    expectMutation("telemetry_timeout_exceeds_gate.yaml", "telemetry_timeout_ms: 150", "telemetry_timeout_ms: 180",
                   "algorithm.timing.telemetry_timeout_ms");
    expectMutation("velocity_nan.yaml", "max_velocity_mps: 2.0", "max_velocity_mps: .nan",
                   "algorithm.velocity.max_velocity_mps");
    expectMutation("velocity_inf.yaml", "max_acceleration_mps2: 0.3", "max_acceleration_mps2: .inf",
                   "algorithm.velocity.max_acceleration_mps2");
    expectMutation("velocity_command_too_high.yaml", "max_command_velocity_mps: 0.3",
                   "max_command_velocity_mps: 3.0", "algorithm.velocity.max_command_velocity_mps");
    expectMutation("velocity_tilt_too_high.yaml", "max_tilt_rad: 0.3490658504", "max_tilt_rad: 2.0",
                   "algorithm.velocity.max_tilt_rad");
    expectMutation("velocity_alignment_tilt_too_high.yaml", "alignment_tilt_rad: 0.1745329252",
                   "alignment_tilt_rad: 0.5", "algorithm.velocity.alignment_tilt_rad");
    expectMutation("producer_zero.yaml", "expected_producer_id: 1", "expected_producer_id: 0",
                   "output.expected_producer_id");
    expectMutation("level_invalid.yaml", "level: info", "level: verbose", "logging.level");
    expectMutation("namespace_invalid.yaml", "mavros_namespace: /mavros", "mavros_namespace: mavros",
                   "mavros_namespace");
    expectMutation("zones_invalid.yaml", "zones_per_side: 32", "zones_per_side: 8", "sensor.tmf.zones_per_side");
    expectMutation("fov_invalid.yaml", "fov_diagonal_deg: 80.0", "fov_diagonal_deg: 180.0",
                   "sensor.tmf.fov_diagonal_deg");
}

TEST_F(ConfigLoaderTest, RejectsUnknownKeys) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    std::string text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "schema: 1", "schema: 1\nunknown_top: 1"));
    Path path = writeTextFile(temp_.path() / "unknown_top.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "unknown_top");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "  queue_capacity: 4096", "  queue_capacity: 4096\n  extra_field: 1"));
    path = writeTextFile(temp_.path() / "unknown_nested.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "logging.extra_field");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "    kp: [2.0, 2.0, 2.0]", "    kp: [2.0, 2.0, 2.0]\n    extra_gain: 1.0"));
    path = writeTextFile(temp_.path() / "unknown_deep.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.velocity.extra_gain");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "schema: 1", "schema: 1\nallow_real_output: true"));
    path = writeTextFile(temp_.path() / "allow_real_output.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path, "allow_real_output");
}

TEST_F(ConfigLoaderTest, RejectsModeMismatchAndInvalidMode) {
    const Path configPath = writeValidConfig("mode.yaml");
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Simulation); }, configPath, "mode",
                      "onboard");
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Replay); }, configPath, "mode");

    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "flight";
    const Path invalidPath = writeValidConfig("invalid_mode.yaml", options);
    expectConfigError([&] { loadApplicationConfig(invalidPath, ApplicationMode::Onboard); }, invalidPath, "mode");
}

TEST_F(ConfigLoaderTest, RejectsReplayRealHardwareOutput) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "replay";
    options.authorization = "real_hardware";
    options.hardwareVerified = "true";
    options.replayFile = "basic_replay.jsonl";
    const Path configPath = writeValidConfig("replay_real.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Replay); }, configPath,
                      "output.authorization", "real_hardware");

    options.authorization = "simulation_only";
    options.hardwareVerified = "false";
    const Path simulationOnlyPath = writeValidConfig("replay_sim_only.yaml", options);
    expectConfigError([&] { loadApplicationConfig(simulationOnlyPath, ApplicationMode::Replay); }, simulationOnlyPath,
                      "output.authorization", "simulation_only");
}

TEST_F(ConfigLoaderTest, RejectsSimulationRealHardwareOutput) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "simulation";
    options.authorization = "real_hardware";
    options.hardwareVerified = "true";
    const Path configPath = writeValidConfig("simulation_real.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Simulation); }, configPath,
                      "output.authorization", "real_hardware");
}

TEST_F(ConfigLoaderTest, RejectsOnboardSimulationOnlyOutput) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.authorization = "simulation_only";
    const Path configPath = writeValidConfig("onboard_sim_only.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Onboard); }, configPath,
                      "output.authorization", "simulation_only");
}

TEST_F(ConfigLoaderTest, RejectsRealHardwareWithDisabledSafetyGates) {
    ConfigOptions options;
    options.calibration = ensureCalibration("measured").string();
    options.authorization = "real_hardware";
    options.hardwareVerified = "true";

    std::string text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "  require_prestream: true", "  require_prestream: false"));
    Path path = writeTextFile(temp_.path() / "real_no_prestream.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "output.require_prestream");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "  require_offboard_readback: true", "  require_offboard_readback: false"));
    path = writeTextFile(temp_.path() / "real_no_readback.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "output.require_offboard_readback");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "  min_prestream_ms: 2000\n  require_prestream: true",
                           "  min_prestream_ms: 1\n  require_prestream: true"));
    path = writeTextFile(temp_.path() / "real_short_prestream.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "output.min_prestream_ms");

    // real_hardware 不允许用 YAML 关闭唯一前向 TMF 守卫或把覆盖阈值降到近乎失效。
    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "  guard:\n    enabled: true", "  guard:\n    enabled: false"));
    path = writeTextFile(temp_.path() / "real_guard_disabled.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.guard.enabled");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "minimum_valid_zone_ratio: 0.25", "minimum_valid_zone_ratio: 0.1"));
    path = writeTextFile(temp_.path() / "real_weak_coverage.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.guard.minimum_valid_zone_ratio");

    // real_hardware 不允许把安全窗口放大到 1 h（G-03）。
    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "telemetry_timeout_ms: 150", "telemetry_timeout_ms: 3600000"));
    path = writeTextFile(temp_.path() / "real_huge_telemetry_timeout.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.timing.telemetry_timeout_ms");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "max_telemetry_age_ms: 150", "max_telemetry_age_ms: 3600000"));
    path = writeTextFile(temp_.path() / "real_huge_telemetry_age.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "output.max_telemetry_age_ms");

    // G-09：real_hardware 不允许把运动/位置/倾角保护门放大到无保护意义。
    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "max_position_error_m: 1.0", "max_position_error_m: 10.0"));
    path = writeTextFile(temp_.path() / "real_huge_position_error.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.velocity.max_position_error_m");

    text = renderConfig(options);
    ASSERT_TRUE(replaceOnce(text, "max_tilt_rad: 0.3490658504", "max_tilt_rad: 1.4"));
    path = writeTextFile(temp_.path() / "real_huge_tilt.yaml", text);
    expectConfigError([&] { loadApplicationConfig(path, ApplicationMode::Onboard); }, path,
                      "algorithm.velocity.max_tilt_rad");

    // 全部保护开启时 real_hardware + measured 标定应可加载（对照组）。
    text = renderConfig(options);
    path = writeTextFile(temp_.path() / "real_gates_on.yaml", text);
    ApplicationConfig accepted;
    ASSERT_NO_THROW(accepted = loadApplicationConfig(path, ApplicationMode::Onboard));
    EXPECT_EQ(accepted.output.authorization, OutputAuthorization::RealHardware);
    EXPECT_TRUE(accepted.output.requirePrestream);
    EXPECT_TRUE(accepted.output.requireOffboardReadback);
    EXPECT_EQ(accepted.output.minPrestream, milliseconds(2000));
}

TEST_F(ConfigLoaderTest, RejectsRealHardwareWithoutHardwareVerification) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.authorization = "real_hardware";
    options.hardwareVerified = "false";
    const Path configPath = writeValidConfig("real_unverified.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Onboard); }, configPath,
                      "output.hardware_verified", "hardware_verified");
}

TEST_F(ConfigLoaderTest, RejectsOnboardRealHardwareWithUnverifiedCalibration) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.authorization = "real_hardware";
    options.hardwareVerified = "true";
    options.calibration = ensureCalibration("cad_derived_unverified").string();
    const Path configPath = writeValidConfig("real_cad_calibration.yaml", options);
    const Path calibrationPath = ensureCalibration("cad_derived_unverified");
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Onboard); }, calibrationPath,
                      "tof_mount.provenance", "measured");
}

TEST_F(ConfigLoaderTest, AcceptsOnboardRealHardwareWithMeasuredCalibration) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.authorization = "real_hardware";
    options.hardwareVerified = "true";
    options.calibration = ensureCalibration("measured").string();
    const Path configPath = writeValidConfig("real_measured_calibration.yaml", options);
    ApplicationConfig config;
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Onboard));
    EXPECT_EQ(config.output.authorization, OutputAuthorization::RealHardware);
    EXPECT_TRUE(config.output.hardwareVerified);
    // YAML 中的 real_hardware 仍不能代替命令行显式授权。
    EXPECT_FALSE(config.allowRealOutput);
    EXPECT_EQ(config.sensor.tofMount.provenance, "measured");
}

TEST_F(ConfigLoaderTest, RejectsMissingCalibrationFile) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    const Path missing = temp_.path() / "does_not_exist.yaml";
    options.calibration = missing.string();
    const Path configPath = writeValidConfig("missing_calibration.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Onboard); }, configPath,
                      "calibration_file", missing.filename().string());

    std::string text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "calibration_file: \"" + missing.string() + "\""));
    const Path missingKeyPath = writeTextFile(temp_.path() / "missing_calibration_key.yaml", text);
    expectConfigError([&] { loadApplicationConfig(missingKeyPath, ApplicationMode::Onboard); }, missingKeyPath,
                      "calibration_file");
}

TEST_F(ConfigLoaderTest, RejectsInvalidCalibrationContent) {
    const auto expectBadCalibration = [&](const std::string& name, const std::string& content,
                                          const std::string& keyPath, const std::string& extra = {},
                                          ApplicationMode mode = ApplicationMode::Onboard,
                                          const std::string& authorization = "dry_run",
                                          const std::string& hardwareVerified = "false") {
        const Path calibrationPath = writeTextFile(temp_.path() / ("bad_cal_" + name + ".yaml"), content);
        ConfigOptions options;
    options.calibration = ensureCalibration().string();
        options.mode = mode == ApplicationMode::Replay ? "replay" : mode == ApplicationMode::Simulation ? "simulation" : "onboard";
        options.authorization = authorization;
        options.hardwareVerified = hardwareVerified;
        options.calibration = calibrationPath.string();
        if (mode == ApplicationMode::Replay) {
            options.replayFile = "basic_replay.jsonl";
        }
        const Path configPath = writeValidConfig("config_" + name + ".yaml", options);
        expectConfigError([&] { loadApplicationConfig(configPath, mode); }, calibrationPath, keyPath, extra);
    };

    expectBadCalibration("provenance", defaultCalibrationYaml("vendor_guess"), "tof_mount.provenance", "vendor_guess");
    expectBadCalibration("empty_provenance", calibrationYaml("\"\"", "cad-175g-v1", "[0.0, 0.0, 0.0]"),
                         "tof_mount.provenance");
    expectBadCalibration("empty_version", calibrationYaml("cad_derived_unverified", "\"\"", "[0.0, 0.0, 0.0]"),
                         "tof_mount.version");
    expectBadCalibration("nan_offset", calibrationYaml("cad_derived_unverified", "cad-175g-v1", "[.nan, 0.0, 0.0]"),
                         "tof_mount.offset_body_flu_m[0]", "finite");
    expectBadCalibration("short_offset", calibrationYaml("cad_derived_unverified", "cad-175g-v1", "[0.0, 0.0]"),
                         "tof_mount.offset_body_flu_m");
    expectBadCalibration("missing_provenance",
                         R"CAL(schema: 1
tof_mount:
  offset_body_flu_m: [0.0, 0.0, 0.0]
  version: cad-175g-v1
)CAL",
                         "tof_mount.provenance");
    expectBadCalibration("unknown_key",
                         R"CAL(schema: 1
tof_mount:
  offset_body_flu_m: [0.0, 0.0, 0.0]
  version: cad-175g-v1
  provenance: cad_derived_unverified
  extra: 1
)CAL",
                         "tof_mount.extra", "unknown key");
    expectBadCalibration("unknown_root", defaultCalibrationYaml("cad_derived_unverified") + "extra_root: 1\n",
                         "extra_root", "unknown key");
    expectBadCalibration("bad_schema", "schema: 2\ntof_mount:\n  offset_body_flu_m: [0.0, 0.0, 0.0]\n"
                                       "  version: cad-175g-v1\n  provenance: cad_derived_unverified\n",
                         "schema");
    expectBadCalibration("real_hardware_cad", defaultCalibrationYaml("cad_derived_unverified"),
                         "tof_mount.provenance", "measured", ApplicationMode::Onboard, "real_hardware", "true");
}

TEST_F(ConfigLoaderTest, LoadCalibrationStandalone) {
    const Path cadPath = ensureCalibration("cad_derived_unverified");
    const Path measuredPath = ensureCalibration("measured");

    ApplicationConfig config;
    config.mode = ApplicationMode::Onboard;
    config.output.authorization = OutputAuthorization::DryRun;
    ASSERT_NO_THROW(loadCalibration(config, cadPath));
    ASSERT_TRUE(config.sensor.tofMount.offsetBodyFluM.has_value());
    EXPECT_TRUE(config.sensor.tofMount.offsetBodyFluM->isApprox(
        Vec3{0.05608412694438869, 0.00082871272153067, 0.01911856477543360}));
    EXPECT_EQ(config.sensor.tofMount.calibrationVersion, "cad-175g-v1");
    EXPECT_EQ(config.sensor.tofMount.provenance, "cad_derived_unverified");
    EXPECT_TRUE(config.calibrationFile.empty());

    config.output.authorization = OutputAuthorization::RealHardware;
    expectConfigError([&] { loadCalibration(config, cadPath); }, cadPath, "tof_mount.provenance", "measured");
    ASSERT_NO_THROW(loadCalibration(config, measuredPath));
    EXPECT_EQ(config.sensor.tofMount.provenance, "measured");

    const Path missingPath = temp_.path() / "missing_calibration.yaml";
    expectConfigError([&] { loadCalibration(config, missingPath); }, missingPath, "<root>");
}

TEST_F(ConfigLoaderTest, ValidatesMissionSourceAndConditionalMissionFile) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "simulation";
    options.authorization = "simulation_only";
    options.missionSource = "simulation";
    options.missionFile = "\"\"";
    Path configPath = writeValidConfig("mission_simulation.yaml", options);
    ApplicationConfig config;
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Simulation));
    EXPECT_EQ(config.missionSource, MissionSourceKind::Simulation);
    EXPECT_TRUE(config.missionFile.empty());

    options.missionSource = "dock";
    configPath = writeValidConfig("mission_dock.yaml", options);
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Simulation));
    EXPECT_EQ(config.missionSource, MissionSourceKind::Dock);
    EXPECT_TRUE(config.missionFile.empty());

    options.missionSource = "config";
    configPath = writeValidConfig("mission_config_empty.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Simulation); }, configPath,
                      "mission_file", "mission_source is config");

    std::string text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "mission_file: \"\""));
    const Path missingMissionPath = writeTextFile(temp_.path() / "mission_missing_key.yaml", text);
    expectConfigError([&] { loadApplicationConfig(missingMissionPath, ApplicationMode::Simulation); },
                      missingMissionPath, "mission_file");

    options.missionSource = "network";
    configPath = writeValidConfig("mission_invalid_source.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Simulation); }, configPath,
                      "mission_source");
}

TEST_F(ConfigLoaderTest, RequiresReplayFileInReplayMode) {
    ConfigOptions options;
    options.calibration = ensureCalibration().string();
    options.mode = "replay";
    options.replayFile = "\"\"";
    Path configPath = writeValidConfig("replay_empty_file.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Replay); }, configPath,
                      "replay_file", "replay");

    options.replayFile = "\"   \"";
    configPath = writeValidConfig("replay_blank_file.yaml", options);
    expectConfigError([&] { loadApplicationConfig(configPath, ApplicationMode::Replay); }, configPath,
                      "replay_file");

    options.replayFile = "basic_replay.jsonl";
    std::string text = renderConfig(options);
    ASSERT_TRUE(removeKeyLine(text, "replay_file: basic_replay.jsonl"));
    const Path missingReplayPath = writeTextFile(temp_.path() / "replay_missing_file.yaml", text);
    expectConfigError([&] { loadApplicationConfig(missingReplayPath, ApplicationMode::Replay); }, missingReplayPath,
                      "replay_file");

    // 非 replay 模式允许 replay_file 为空或省略，且不检查文件是否存在。
    options.mode = "onboard";
    options.replayFile = "\"\"";
    configPath = writeValidConfig("onboard_empty_replay_file.yaml", options);
    ApplicationConfig config;
    ASSERT_NO_THROW(config = loadApplicationConfig(configPath, ApplicationMode::Onboard));
    EXPECT_TRUE(config.replayFile.empty());
}

}  // namespace
}  // namespace boomBirds::config
