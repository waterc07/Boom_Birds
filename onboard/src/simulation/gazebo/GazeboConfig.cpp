#include "simulation/gazebo/GazeboConfig.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

namespace boomBirds::gazebo {
namespace {

namespace fs = std::filesystem;

constexpr double kRotationTolerance = 1.0e-8;
constexpr double kGoalBindingToleranceM = 1.0e-6;

struct Context {
    fs::path file;

    [[noreturn]] void fail(std::string_view key, const std::string& detail) const {
        const std::string keyText = key.empty() ? std::string("<root>") : std::string(key);
        throw GazeboConfigError("gazebo config error [file=" + file.string() + "] [key=" + keyText + "]: " +
                                detail);
    }
};

std::string joinKey(std::string_view prefix, std::string_view key) {
    if (prefix.empty()) {
        return std::string(key);
    }
    return std::string(prefix) + "." + std::string(key);
}

std::string indexPath(std::string_view prefix, std::size_t index) {
    return std::string(prefix) + "[" + std::to_string(index) + "]";
}

std::string trim(std::string_view value) {
    constexpr std::string_view kWhitespace = " \t\r\n";
    const auto first = value.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(kWhitespace);
    return std::string(value.substr(first, last - first + 1));
}

std::string readFileText(const Context& ctx, const fs::path& path, std::string_view key) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        ctx.fail(key, "cannot open file: " + path.string());
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    if (input.bad()) {
        ctx.fail(key, "failed reading file: " + path.string());
    }
    return buffer.str();
}

void checkMapKeys(const YAML::Node& node, const Context& ctx, std::string_view prefix,
                  std::initializer_list<std::string_view> allowed) {
    if (!node.IsMap()) {
        ctx.fail(prefix, "expected a mapping");
    }
    std::set<std::string> seen;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar()) {
            ctx.fail(prefix, "mapping keys must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            ctx.fail(joinKey(prefix, key), "duplicate key");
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
            ctx.fail(joinKey(prefix, key), "unknown key (allowed keys: " + allowedText + ")");
        }
    }
}

void checkMapKeysNonEmpty(const YAML::Node& node, const Context& ctx, std::string_view prefix) {
    if (!node.IsMap() || node.size() == 0) {
        ctx.fail(prefix, "expected a non-empty mapping");
    }
    std::set<std::string> seen;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar()) {
            ctx.fail(prefix, "mapping keys must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            ctx.fail(joinKey(prefix, key), "duplicate key");
        }
    }
}

YAML::Node requiredField(const YAML::Node& map, const Context& ctx, std::string_view prefix,
                         const std::string& key) {
    const YAML::Node value = map[key];
    if (!value.IsDefined() || value.IsNull()) {
        ctx.fail(joinKey(prefix, key), "missing required key");
    }
    return value;
}

std::string readString(const YAML::Node& node, const Context& ctx, const std::string& key) {
    if (!node.IsScalar()) {
        ctx.fail(key, "expected a scalar string");
    }
    return node.Scalar();
}

bool readBool(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::string raw = readString(node, ctx, key);
    if (raw == "true") {
        return true;
    }
    if (raw == "false") {
        return false;
    }
    ctx.fail(key, "expected boolean 'true' or 'false', got '" + raw + "'");
}

long long readInteger(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::string raw = readString(node, ctx, key);
    long long value = 0;
    const auto result = std::from_chars(raw.data(), raw.data() + raw.size(), value, 10);
    if (result.ec != std::errc{} || result.ptr != raw.data() + raw.size()) {
        ctx.fail(key, "expected an integer, got '" + raw + "'");
    }
    return value;
}

double readFiniteDouble(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::string raw = readString(node, ctx, key);
    double value = 0.0;
    const auto result =
        std::from_chars(raw.data(), raw.data() + raw.size(), value, std::chars_format::general);
    if (result.ec != std::errc{} || result.ptr != raw.data() + raw.size() || !std::isfinite(value)) {
        ctx.fail(key, "expected a finite number, got '" + raw + "'");
    }
    return value;
}

double readNonNegativeDouble(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const double value = readFiniteDouble(node, ctx, key);
    if (value < 0.0) {
        ctx.fail(key, "value must be non-negative");
    }
    return value;
}

double readPositiveDouble(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const double value = readFiniteDouble(node, ctx, key);
    if (!(value > 0.0)) {
        ctx.fail(key, "value must be positive");
    }
    return value;
}

std::vector<double> readDoubleSequence(const YAML::Node& node, const Context& ctx, const std::string& key,
                                       std::optional<std::size_t> expectedSize = std::nullopt) {
    if (!node.IsSequence()) {
        ctx.fail(key, "expected a sequence of finite numbers");
    }
    if (expectedSize.has_value() && node.size() != *expectedSize) {
        ctx.fail(key, "expected " + std::to_string(*expectedSize) + " elements, got " +
                          std::to_string(node.size()));
    }
    std::vector<double> values;
    values.reserve(node.size());
    for (std::size_t index = 0; index < node.size(); ++index) {
        values.push_back(readFiniteDouble(node[index], ctx, indexPath(key, index)));
    }
    return values;
}

Vec3 readVec3(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::vector<double> values = readDoubleSequence(node, ctx, key, 3);
    return Vec3{values[0], values[1], values[2]};
}

std::array<double, 4> readArray4(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::vector<double> values = readDoubleSequence(node, ctx, key, 4);
    return {values[0], values[1], values[2], values[3]};
}

std::array<double, 6> readArray6(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::vector<double> values = readDoubleSequence(node, ctx, key, 6);
    return {values[0], values[1], values[2], values[3], values[4], values[5]};
}

Matrix3 readMatrix3(const YAML::Node& node, const Context& ctx, const std::string& key) {
    if (!node.IsSequence() || node.size() != 3) {
        ctx.fail(key, "expected 3 rows of 3 finite numbers");
    }
    Matrix3 matrix;
    for (std::size_t row = 0; row < 3; ++row) {
        const std::string rowKey = indexPath(key, row);
        if (!node[row].IsSequence() || node[row].size() != 3) {
            ctx.fail(rowKey, "expected 3 finite numbers per row");
        }
        for (std::size_t column = 0; column < 3; ++column) {
            matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                readFiniteDouble(node[row][column], ctx, indexPath(rowKey, column));
        }
    }
    return matrix;
}

std::vector<std::string> readStringList(const YAML::Node& node, const Context& ctx, const std::string& key) {
    if (!node.IsSequence()) {
        ctx.fail(key, "expected a sequence of strings");
    }
    std::vector<std::string> values;
    values.reserve(node.size());
    for (std::size_t index = 0; index < node.size(); ++index) {
        values.push_back(readString(node[index], ctx, indexPath(key, index)));
    }
    return values;
}

fs::path resolveConfigRelativeFile(const YAML::Node& node, const Context& ctx, const std::string& key) {
    const std::string raw = trim(readString(node, ctx, key));
    if (raw.empty()) {
        ctx.fail(key, "path must not be empty");
    }
    std::error_code error;
    fs::path resolved = fs::weakly_canonical(ctx.file.parent_path() / raw, error);
    if (error) {
        resolved = (ctx.file.parent_path() / raw).lexically_normal();
    }
    if (!fs::exists(resolved, error) || error) {
        ctx.fail(key, "path does not exist: " + resolved.string());
    }
    return resolved;
}

void validateFiniteNonEmpty(const std::string& value, const Context& ctx, const std::string& key) {
    if (trim(value).empty()) {
        ctx.fail(key, "value must be non-empty");
    }
}

std::vector<Vec3> readVec3List(const YAML::Node& node, const Context& ctx, const std::string& key) {
    if (!node.IsSequence()) {
        ctx.fail(key, "expected a sequence of 3D vectors");
    }
    std::vector<Vec3> values;
    values.reserve(node.size());
    for (std::size_t index = 0; index < node.size(); ++index) {
        values.push_back(readVec3(node[index], ctx, indexPath(key, index)));
    }
    return values;
}

}  // namespace

Matrix3 defaultCameraToImuRotation() {
    // 光学系 x右/y下/z前 -> 机体系 FLU x前/y左/z上；保持右手系且行列式 +1。
    Matrix3 rotation;
    rotation << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
    return rotation;
}

void validateSensorRig(const SensorRig& rig) {
    auto fail = [](const std::string& detail) { throw std::invalid_argument("SensorRig: " + detail); };
    const CameraIntrinsics& camera = rig.camera;
    if (camera.width <= 0 || camera.height <= 0) {
        fail("camera width/height must be positive");
    }
    if (!std::isfinite(camera.fx) || !std::isfinite(camera.fy) || !(camera.fx > 0.0) || !(camera.fy > 0.0)) {
        fail("camera fx/fy must be finite and positive");
    }
    if (!std::isfinite(camera.cx) || !std::isfinite(camera.cy) || camera.cx < 0.0 ||
        camera.cx >= static_cast<double>(camera.width) || camera.cy < 0.0 ||
        camera.cy >= static_cast<double>(camera.height)) {
        fail("camera principal point must be finite and inside the image");
    }
    if (!std::isfinite(rig.baselineM) || !(rig.baselineM > 0.0)) {
        fail("baseline_m must be finite and positive");
    }
    if (!rig.leftCameraPositionFluM.allFinite()) {
        fail("left camera position must be finite");
    }
    if (!std::isfinite(rig.imageRateHz) || !(rig.imageRateHz > 0.0) || !std::isfinite(rig.depthRateHz) ||
        !(rig.depthRateHz > 0.0) || !std::isfinite(rig.imuRateHz) || !(rig.imuRateHz > 0.0)) {
        fail("camera/depth/IMU rates must be finite and positive");
    }
    if (!std::isfinite(rig.cameraClipNearM) || !std::isfinite(rig.cameraClipFarM) ||
        !(rig.cameraClipNearM > 0.0) || !(rig.cameraClipFarM > rig.cameraClipNearM)) {
        fail("camera clip range must satisfy 0 < near < far");
    }
    if (!std::isfinite(rig.gravityMps2) || !(rig.gravityMps2 > 0.0) || !std::isfinite(rig.realTimeFactorTarget) ||
        !(rig.realTimeFactorTarget > 0.0)) {
        fail("gravity and real-time factor target must be finite and positive");
    }
    if (!rig.cameraToImuRotation.allFinite()) {
        fail("camera_to_imu_rotation must be finite");
    }
    const Matrix3 orthogonality = rig.cameraToImuRotation.transpose() * rig.cameraToImuRotation;
    if (!orthogonality.isApprox(Matrix3::Identity(), kRotationTolerance)) {
        fail("camera_to_imu_rotation must be orthonormal");
    }
    if (std::abs(rig.cameraToImuRotation.determinant() - 1.0) > kRotationTolerance) {
        fail("camera_to_imu_rotation must be a proper rotation (det=+1)");
    }
}

std::array<double, 9> cameraInfoK(const CameraIntrinsics& camera) {
    return {camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy, 0.0, 0.0, 1.0};
}

std::array<double, 12> cameraInfoP(const CameraIntrinsics& camera, double baselineM, bool isRight) {
    if (!std::isfinite(baselineM) || !(baselineM > 0.0)) {
        throw std::invalid_argument("cameraInfoP: baselineM must be finite and positive");
    }
    return {camera.fx, 0.0, camera.cx, isRight ? -camera.fx * baselineM : 0.0,
            0.0, camera.fy, camera.cy, 0.0,
            0.0, 0.0, 1.0, 0.0};
}

StereoProjection projectStereoPixel(const CameraIntrinsics& camera, double baselineM,
                                    const Vec3& pointLeftOpticalM) {
    if (!std::isfinite(baselineM) || !(baselineM > 0.0)) {
        throw std::invalid_argument("projectStereoPixel: baselineM must be finite and positive");
    }
    if (!pointLeftOpticalM.allFinite() || !(pointLeftOpticalM.z() > 0.0)) {
        throw std::invalid_argument("projectStereoPixel: point must be finite and in front of the camera (z>0)");
    }
    // 右目光心在左目 x 轴正向 baseline 处，故右目坐标 x = x_left - baseline。
    const double leftU = camera.fx * pointLeftOpticalM.x() / pointLeftOpticalM.z() + camera.cx;
    const double rightU = camera.fx * (pointLeftOpticalM.x() - baselineM) / pointLeftOpticalM.z() + camera.cx;
    return StereoProjection{leftU, rightU, leftU - rightU};
}

std::array<double, 6> rigMotionVelocity(double timeS, const MotionProfile& profile, const MotionContract& contract) {
    if (!std::isfinite(timeS)) {
        throw std::invalid_argument("rigMotionVelocity: timeS must be finite");
    }
    if (!std::isfinite(contract.startS) || !std::isfinite(contract.stopS) || !std::isfinite(contract.rampS) ||
        !(contract.rampS > 0.0) || !(contract.stopS > contract.startS)) {
        throw std::invalid_argument("rigMotionVelocity: invalid motion window/ramp");
    }
    std::array<double, 6> velocity{};
    if (timeS < contract.startS || timeS >= contract.stopS) {
        return velocity;
    }
    const double localS = timeS - contract.startS;
    const double ramp = std::min({localS / contract.rampS, 1.0, (contract.stopS - timeS) / contract.rampS});
    for (std::size_t index = 0; index < velocity.size(); ++index) {
        velocity[index] = ramp * profile.amplitudes[index] * std::sin(profile.frequencies[index] * localS);
    }
    return velocity;
}

const MotionProfile& findMotionProfile(const MotionContract& contract, std::string_view name) {
    for (const MotionProfile& profile : contract.profiles) {
        if (profile.name == name) {
            return profile;
        }
    }
    throw std::invalid_argument("unknown motion profile: " + std::string(name));
}

const NamedBox* SyntheticScene::findBox(std::string_view boxName) const {
    for (const NamedBox& box : boxes) {
        if (box.name == boxName) {
            return &box;
        }
    }
    return nullptr;
}

std::vector<Vec3> bindLocalGoals(const Vec3& positionArenaM, double yawRad,
                                 const std::vector<Vec3>& offsetsStartFluM) {
    if (!positionArenaM.allFinite() || !std::isfinite(yawRad)) {
        throw std::invalid_argument("bindLocalGoals: finite position and yaw required");
    }
    const double c = std::cos(yawRad);
    const double s = std::sin(yawRad);
    std::vector<Vec3> goals;
    goals.reserve(offsetsStartFluM.size());
    for (const Vec3& offset : offsetsStartFluM) {
        if (!offset.allFinite()) {
            throw std::invalid_argument("bindLocalGoals: finite 3D offsets required");
        }
        goals.emplace_back(positionArenaM.x() + c * offset.x() - s * offset.y(),
                           positionArenaM.y() + s * offset.x() + c * offset.y(),
                           positionArenaM.z() + offset.z());
    }
    return goals;
}

SensorRigConfig loadSensorRigConfig(const std::filesystem::path& path) {
    const Context ctx{path};
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& error) {
        throw GazeboConfigError("gazebo config error [file=" + path.string() + "]: YAML parse failed: " +
                                error.what());
    }
    checkMapKeys(root, ctx, "", {"schema", "camera", "stereo", "rig", "motion", "gates", "isolation"});
    const long long schema = readInteger(requiredField(root, ctx, "", "schema"), ctx, "schema");
    if (schema != 1) {
        ctx.fail("schema", "unsupported schema version (expected 1)");
    }
    SensorRigConfig config;
    config.schemaVersion = 1;
    config.rig.cameraToImuRotation = defaultCameraToImuRotation();

    const YAML::Node camera = requiredField(root, ctx, "", "camera");
    checkMapKeys(camera, ctx, "camera",
                 {"width", "height", "fx", "fy", "cx", "cy", "image_rate_hz", "depth_rate_hz",
                  "clip_near_m", "clip_far_m"});
    const long long width = readInteger(requiredField(camera, ctx, "camera", "width"), ctx, "camera.width");
    const long long height = readInteger(requiredField(camera, ctx, "camera", "height"), ctx, "camera.height");
    if (width <= 0 || width > std::numeric_limits<int>::max() || height <= 0 ||
        height > std::numeric_limits<int>::max()) {
        ctx.fail("camera.width", "camera dimensions must be positive 32-bit integers");
    }
    config.rig.camera.width = static_cast<int>(width);
    config.rig.camera.height = static_cast<int>(height);
    config.rig.camera.fx = readPositiveDouble(requiredField(camera, ctx, "camera", "fx"), ctx, "camera.fx");
    config.rig.camera.fy = readPositiveDouble(requiredField(camera, ctx, "camera", "fy"), ctx, "camera.fy");
    config.rig.camera.cx = readFiniteDouble(requiredField(camera, ctx, "camera", "cx"), ctx, "camera.cx");
    config.rig.camera.cy = readFiniteDouble(requiredField(camera, ctx, "camera", "cy"), ctx, "camera.cy");
    config.rig.imageRateHz =
        readPositiveDouble(requiredField(camera, ctx, "camera", "image_rate_hz"), ctx, "camera.image_rate_hz");
    config.rig.depthRateHz =
        readPositiveDouble(requiredField(camera, ctx, "camera", "depth_rate_hz"), ctx, "camera.depth_rate_hz");
    config.rig.cameraClipNearM =
        readPositiveDouble(requiredField(camera, ctx, "camera", "clip_near_m"), ctx, "camera.clip_near_m");
    config.rig.cameraClipFarM =
        readPositiveDouble(requiredField(camera, ctx, "camera", "clip_far_m"), ctx, "camera.clip_far_m");

    const YAML::Node stereo = requiredField(root, ctx, "", "stereo");
    checkMapKeys(stereo, ctx, "stereo", {"baseline_m", "left_camera_position_flu_m", "camera_to_imu_rotation"});
    config.rig.baselineM =
        readPositiveDouble(requiredField(stereo, ctx, "stereo", "baseline_m"), ctx, "stereo.baseline_m");
    config.rig.leftCameraPositionFluM = readVec3(
        requiredField(stereo, ctx, "stereo", "left_camera_position_flu_m"), ctx, "stereo.left_camera_position_flu_m");
    config.rig.cameraToImuRotation = readMatrix3(
        requiredField(stereo, ctx, "stereo", "camera_to_imu_rotation"), ctx, "stereo.camera_to_imu_rotation");

    const YAML::Node rig = requiredField(root, ctx, "", "rig");
    checkMapKeys(rig, ctx, "rig", {"imu_rate_hz", "gravity_m_s2", "real_time_factor_target", "imu_convention",
                                   "ground_truth_role"});
    config.rig.imuRateHz = readPositiveDouble(requiredField(rig, ctx, "rig", "imu_rate_hz"), ctx, "rig.imu_rate_hz");
    config.rig.gravityMps2 =
        readPositiveDouble(requiredField(rig, ctx, "rig", "gravity_m_s2"), ctx, "rig.gravity_m_s2");
    config.rig.realTimeFactorTarget = readPositiveDouble(requiredField(rig, ctx, "rig", "real_time_factor_target"),
                                                         ctx, "rig.real_time_factor_target");
    config.rig.imuConvention = readString(requiredField(rig, ctx, "rig", "imu_convention"), ctx, "rig.imu_convention");
    config.rig.groundTruthRole =
        readString(requiredField(rig, ctx, "rig", "ground_truth_role"), ctx, "rig.ground_truth_role");
    validateFiniteNonEmpty(config.rig.imuConvention, ctx, "rig.imu_convention");
    validateFiniteNonEmpty(config.rig.groundTruthRole, ctx, "rig.ground_truth_role");

    const YAML::Node motion = requiredField(root, ctx, "", "motion");
    checkMapKeys(motion, ctx, "motion", {"start_s", "stop_s", "ramp_s", "profiles"});
    config.motion.startS = readNonNegativeDouble(requiredField(motion, ctx, "motion", "start_s"), ctx, "motion.start_s");
    config.motion.stopS = readPositiveDouble(requiredField(motion, ctx, "motion", "stop_s"), ctx, "motion.stop_s");
    config.motion.rampS = readPositiveDouble(requiredField(motion, ctx, "motion", "ramp_s"), ctx, "motion.ramp_s");
    if (!(config.motion.stopS > config.motion.startS)) {
        ctx.fail("motion.stop_s", "stop_s must be greater than start_s");
    }
    const YAML::Node profiles = requiredField(motion, ctx, "motion", "profiles");
    checkMapKeysNonEmpty(profiles, ctx, "motion.profiles");
    for (const auto& entry : profiles) {
        const std::string name = entry.first.Scalar();
        const std::string prefix = joinKey("motion.profiles", name);
        validateFiniteNonEmpty(name, ctx, prefix);
        checkMapKeys(entry.second, ctx, prefix, {"amplitudes", "frequencies"});
        MotionProfile profile;
        profile.name = name;
        profile.amplitudes = readArray6(requiredField(entry.second, ctx, prefix, "amplitudes"), ctx, prefix + ".amplitudes");
        profile.frequencies =
            readArray6(requiredField(entry.second, ctx, prefix, "frequencies"), ctx, prefix + ".frequencies");
        config.motion.profiles.push_back(std::move(profile));
    }

    const YAML::Node gates = requiredField(root, ctx, "", "gates");
    checkMapKeys(gates, ctx, "gates",
                 {"image_rate_min_hz", "imu_rate_min_hz", "init_max_s", "pose_min_count", "pose_coverage_min",
                  "position_rmse_max_m", "endpoint_error_max_m", "orientation_p95_max_deg", "depth_pair_min_count",
                  "depth_median_abs_max_m", "depth_p95_abs_max_m", "depth_valid_min_ratio", "require_visual_updates"});
    SensorGates& g = config.gates;
    g.imageRateMinHz = readPositiveDouble(requiredField(gates, ctx, "gates", "image_rate_min_hz"), ctx, "gates.image_rate_min_hz");
    g.imuRateMinHz = readPositiveDouble(requiredField(gates, ctx, "gates", "imu_rate_min_hz"), ctx, "gates.imu_rate_min_hz");
    g.initMaxS = readPositiveDouble(requiredField(gates, ctx, "gates", "init_max_s"), ctx, "gates.init_max_s");
    const long long poseMinCount =
        readInteger(requiredField(gates, ctx, "gates", "pose_min_count"), ctx, "gates.pose_min_count");
    if (poseMinCount < 0) {
        ctx.fail("gates.pose_min_count", "pose_min_count must be non-negative");
    }
    g.poseMinCount = static_cast<std::size_t>(poseMinCount);
    g.poseCoverageMin = readFiniteDouble(requiredField(gates, ctx, "gates", "pose_coverage_min"), ctx, "gates.pose_coverage_min");
    if (g.poseCoverageMin < 0.0 || g.poseCoverageMin > 1.0) {
        ctx.fail("gates.pose_coverage_min", "pose_coverage_min must be in [0,1]");
    }
    g.positionRmseMaxM =
        readPositiveDouble(requiredField(gates, ctx, "gates", "position_rmse_max_m"), ctx, "gates.position_rmse_max_m");
    g.endpointErrorMaxM =
        readPositiveDouble(requiredField(gates, ctx, "gates", "endpoint_error_max_m"), ctx, "gates.endpoint_error_max_m");
    g.orientationP95MaxDeg = readPositiveDouble(requiredField(gates, ctx, "gates", "orientation_p95_max_deg"), ctx,
                                                "gates.orientation_p95_max_deg");
    const long long depthPairMinCount =
        readInteger(requiredField(gates, ctx, "gates", "depth_pair_min_count"), ctx, "gates.depth_pair_min_count");
    if (depthPairMinCount < 0) {
        ctx.fail("gates.depth_pair_min_count", "depth_pair_min_count must be non-negative");
    }
    g.depthPairMinCount = static_cast<std::size_t>(depthPairMinCount);
    g.depthMedianAbsMaxM =
        readPositiveDouble(requiredField(gates, ctx, "gates", "depth_median_abs_max_m"), ctx, "gates.depth_median_abs_max_m");
    g.depthP95AbsMaxM =
        readPositiveDouble(requiredField(gates, ctx, "gates", "depth_p95_abs_max_m"), ctx, "gates.depth_p95_abs_max_m");
    g.depthValidMinRatio = readFiniteDouble(requiredField(gates, ctx, "gates", "depth_valid_min_ratio"), ctx,
                                            "gates.depth_valid_min_ratio");
    if (g.depthValidMinRatio < 0.0 || g.depthValidMinRatio > 1.0) {
        ctx.fail("gates.depth_valid_min_ratio", "depth_valid_min_ratio must be in [0,1]");
    }
    g.requireVisualUpdates = readBool(requiredField(gates, ctx, "gates", "require_visual_updates"), ctx,
                                      "gates.require_visual_updates");

    const YAML::Node isolation = requiredField(root, ctx, "", "isolation");
    checkMapKeys(isolation, ctx, "isolation", {"truth_topics", "playback_input_topics"});
    config.isolation.truthTopics =
        readStringList(requiredField(isolation, ctx, "isolation", "truth_topics"), ctx, "isolation.truth_topics");
    config.isolation.playbackInputTopics = readStringList(
        requiredField(isolation, ctx, "isolation", "playback_input_topics"), ctx, "isolation.playback_input_topics");
    if (config.isolation.truthTopics.empty() || config.isolation.playbackInputTopics.empty()) {
        ctx.fail("isolation", "truth_topics and playback_input_topics must be non-empty");
    }
    const auto hasDuplicate = [](const std::vector<std::string>& values) {
        std::set<std::string> seen;
        for (const std::string& value : values) {
            if (!seen.insert(value).second) {
                return true;
            }
        }
        return false;
    };
    if (hasDuplicate(config.isolation.truthTopics) || hasDuplicate(config.isolation.playbackInputTopics)) {
        ctx.fail("isolation", "topic lists must not contain duplicates");
    }
    const auto contains = [](const std::vector<std::string>& values, std::string_view target) {
        return std::find(values.begin(), values.end(), target) != values.end();
    };
    if (!contains(config.isolation.truthTopics, kTruthOdometryTopic) ||
        !contains(config.isolation.truthTopics, kTruthDepthTopic)) {
        ctx.fail("isolation.truth_topics", "truth topics must include the evaluation odometry and depth topics");
    }
    for (const std::string& inputTopic : config.isolation.playbackInputTopics) {
        if (contains(config.isolation.truthTopics, inputTopic)) {
            ctx.fail("isolation.playback_input_topics", "playback whitelist includes evaluation truth: " + inputTopic);
        }
    }
    try {
        validateSensorRig(config.rig);
    } catch (const std::invalid_argument& error) {
        ctx.fail("rig", error.what());
    }
    return config;
}

SceneCatalog loadSceneCatalog(const std::filesystem::path& path) {
    const Context ctx{path};
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& error) {
        throw GazeboConfigError("gazebo config error [file=" + path.string() + "]: YAML parse failed: " +
                                error.what());
    }
    checkMapKeys(root, ctx, "", {"schema", "scenes", "forest_profiles"});
    if (readInteger(requiredField(root, ctx, "", "schema"), ctx, "schema") != 1) {
        ctx.fail("schema", "unsupported schema version (expected 1)");
    }
    SceneCatalog catalog;
    const YAML::Node scenes = requiredField(root, ctx, "", "scenes");
    checkMapKeysNonEmpty(scenes, ctx, "scenes");
    for (const auto& entry : scenes) {
        const std::string sceneName = entry.first.Scalar();
        const std::string prefix = joinKey("scenes", sceneName);
        validateFiniteNonEmpty(sceneName, ctx, prefix);
        checkMapKeys(entry.second, ctx, prefix, {"front_wall_pose_x_m", "rig_pose_world_xyz_rpy", "boxes"});
        SyntheticScene scene;
        scene.name = sceneName;
        scene.frontWallPoseXM = readPositiveDouble(requiredField(entry.second, ctx, prefix, "front_wall_pose_x_m"), ctx,
                                                   prefix + ".front_wall_pose_x_m");
        scene.rigPoseWorldXyzRpy = readArray6(requiredField(entry.second, ctx, prefix, "rig_pose_world_xyz_rpy"), ctx,
                                              prefix + ".rig_pose_world_xyz_rpy");
        const YAML::Node boxes = requiredField(entry.second, ctx, prefix, "boxes");
        if (!boxes.IsSequence() || boxes.size() == 0) {
            ctx.fail(prefix + ".boxes", "expected a non-empty sequence of boxes");
        }
        std::set<std::string> names;
        for (std::size_t index = 0; index < boxes.size(); ++index) {
            const std::string boxPrefix = indexPath(prefix + ".boxes", index);
            const YAML::Node box = boxes[index];
            checkMapKeys(box, ctx, boxPrefix, {"name", "center_world_m", "size_m"});
            NamedBox item;
            item.name = readString(requiredField(box, ctx, boxPrefix, "name"), ctx, boxPrefix + ".name");
            validateFiniteNonEmpty(item.name, ctx, boxPrefix + ".name");
            if (!names.insert(item.name).second) {
                ctx.fail(boxPrefix + ".name", "duplicate box name: " + item.name);
            }
            item.centerWorldM = readVec3(requiredField(box, ctx, boxPrefix, "center_world_m"), ctx, boxPrefix + ".center_world_m");
            item.sizeM = readVec3(requiredField(box, ctx, boxPrefix, "size_m"), ctx, boxPrefix + ".size_m");
            if (!(item.sizeM.x() > 0.0) || !(item.sizeM.y() > 0.0) || !(item.sizeM.z() > 0.0)) {
                ctx.fail(boxPrefix + ".size_m", "box size must be positive on every axis");
            }
            scene.boxes.push_back(std::move(item));
        }
        const NamedBox* floor = scene.findBox("floor");
        const NamedBox* frontWall = scene.findBox("front_wall");
        if (floor == nullptr) {
            ctx.fail(prefix + ".boxes", "scene must contain a floor box");
        }
        if (frontWall == nullptr) {
            ctx.fail(prefix + ".boxes", "scene must contain a front_wall box");
        }
        if (std::abs(frontWall->centerWorldM.x() - scene.frontWallPoseXM) > 1.0e-9) {
            ctx.fail(prefix + ".front_wall_pose_x_m", "front_wall box center x must equal front_wall_pose_x_m");
        }
        catalog.scenes.push_back(std::move(scene));
    }

    const YAML::Node forests = requiredField(root, ctx, "", "forest_profiles");
    checkMapKeysNonEmpty(forests, ctx, "forest_profiles");
    for (const auto& entry : forests) {
        const std::string name = entry.first.Scalar();
        const std::string prefix = joinKey("forest_profiles", name);
        validateFiniteNonEmpty(name, ctx, prefix);
        checkMapKeys(entry.second, ctx, prefix,
                     {"forest_obs_num", "forest_circle_num", "forest_x_size", "forest_center_x"});
        ForestProfile profile;
        profile.name = name;
        const long long obsNum = readInteger(requiredField(entry.second, ctx, prefix, "forest_obs_num"), ctx,
                                             prefix + ".forest_obs_num");
        const long long circleNum = readInteger(requiredField(entry.second, ctx, prefix, "forest_circle_num"), ctx,
                                                prefix + ".forest_circle_num");
        if (obsNum < 0 || circleNum < 0 || obsNum > std::numeric_limits<int>::max() ||
            circleNum > std::numeric_limits<int>::max()) {
            ctx.fail(prefix + ".forest_obs_num", "forest counts must be non-negative 32-bit integers");
        }
        profile.forestObsNum = static_cast<int>(obsNum);
        profile.forestCircleNum = static_cast<int>(circleNum);
        profile.forestXSize = readPositiveDouble(requiredField(entry.second, ctx, prefix, "forest_x_size"), ctx,
                                                 prefix + ".forest_x_size");
        profile.forestCenterX = readFiniteDouble(requiredField(entry.second, ctx, prefix, "forest_center_x"), ctx,
                                                 prefix + ".forest_center_x");
        catalog.forestProfiles.push_back(std::move(profile));
    }
    return catalog;
}

ArenaConfig loadArenaConfig(const std::filesystem::path& path) {
    const Context ctx{path};
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& error) {
        throw GazeboConfigError("gazebo config error [file=" + path.string() + "]: YAML parse failed: " +
                                error.what());
    }
    checkMapKeys(root, ctx, "",
                 {"schema_version", "status", "execution_enabled", "world_file", "world_name", "world_frame",
                  "units", "model_uri", "asset_source", "collision_bounds_m", "geometry", "limits"});
    ArenaConfig config;
    const long long schema = readInteger(requiredField(root, ctx, "", "schema_version"), ctx, "schema_version");
    if (schema != 1) {
        ctx.fail("schema_version", "unsupported arena schema");
    }
    config.schemaVersion = 1;
    config.status = readString(requiredField(root, ctx, "", "status"), ctx, "status");
    if (config.status != "planning_only") {
        ctx.fail("status", "arena config must remain planning_only");
    }
    config.executionEnabled = readBool(requiredField(root, ctx, "", "execution_enabled"), ctx, "execution_enabled");
    if (config.executionEnabled) {
        ctx.fail("execution_enabled", "arena execution is not migrated; execution_enabled must be false");
    }
    config.worldFile = resolveConfigRelativeFile(requiredField(root, ctx, "", "world_file"), ctx, "world_file");
    config.worldName = readString(requiredField(root, ctx, "", "world_name"), ctx, "world_name");
    config.worldFrame = readString(requiredField(root, ctx, "", "world_frame"), ctx, "world_frame");
    config.units = readString(requiredField(root, ctx, "", "units"), ctx, "units");
    config.modelUri = readString(requiredField(root, ctx, "", "model_uri"), ctx, "model_uri");
    config.assetSource = resolveConfigRelativeFile(requiredField(root, ctx, "", "asset_source"), ctx, "asset_source");
    validateFiniteNonEmpty(config.worldName, ctx, "world_name");
    validateFiniteNonEmpty(config.worldFrame, ctx, "world_frame");
    validateFiniteNonEmpty(config.modelUri, ctx, "model_uri");
    if (config.units != "m") {
        ctx.fail("units", "arena units must be 'm'");
    }
    const YAML::Node bounds = requiredField(root, ctx, "", "collision_bounds_m");
    checkMapKeys(bounds, ctx, "collision_bounds_m", {"min", "max"});
    config.boundsMinM = readVec3(requiredField(bounds, ctx, "collision_bounds_m", "min"), ctx, "collision_bounds_m.min");
    config.boundsMaxM = readVec3(requiredField(bounds, ctx, "collision_bounds_m", "max"), ctx, "collision_bounds_m.max");
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
        if (!(config.boundsMinM[axis] < config.boundsMaxM[axis])) {
            ctx.fail("collision_bounds_m", "min must be strictly less than max on every axis");
        }
    }
    const YAML::Node geometry = requiredField(root, ctx, "", "geometry");
    checkMapKeys(geometry, ctx, "geometry", {"visual_triangles", "collision_triangles", "model_files"});
    config.visualTriangles = readInteger(requiredField(geometry, ctx, "geometry", "visual_triangles"), ctx,
                                          "geometry.visual_triangles");
    config.collisionTriangles = readInteger(requiredField(geometry, ctx, "geometry", "collision_triangles"), ctx,
                                             "geometry.collision_triangles");
    config.modelFiles = readInteger(requiredField(geometry, ctx, "geometry", "model_files"), ctx, "geometry.model_files");
    if (config.visualTriangles <= 0 || config.collisionTriangles <= 0 || config.modelFiles <= 0) {
        ctx.fail("geometry", "triangle and model file counts must be positive");
    }
    const std::vector<std::string> limits =
        readStringList(requiredField(root, ctx, "", "limits"), ctx, "limits");
    if (limits.empty()) {
        ctx.fail("limits", "limits must be non-empty");
    }
    const std::string worldText = readFileText(ctx, config.worldFile, "world_file");
    if (worldText.find("world name=\"" + config.worldName + "\"") == std::string::npos) {
        ctx.fail("world_file", "world SDF does not declare world_name: " + config.worldName);
    }
    if (worldText.find(config.modelUri) == std::string::npos) {
        ctx.fail("model_uri", "world SDF does not reference model_uri: " + config.modelUri);
    }
    return config;
}

ArenaScenarioCatalog loadArenaScenarios(const std::filesystem::path& path) {
    const Context ctx{path};
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& error) {
        throw GazeboConfigError("gazebo config error [file=" + path.string() + "]: YAML parse failed: " +
                                error.what());
    }
    checkMapKeys(root, ctx, "",
                 {"schema_version", "status", "execution_enabled", "map_config", "goal_binding",
                  "geometry_screening", "execution_prerequisites", "cases"});
    if (readInteger(requiredField(root, ctx, "", "schema_version"), ctx, "schema_version") != 1) {
        ctx.fail("schema_version", "unsupported scenario schema");
    }
    ArenaScenarioCatalog catalog;
    catalog.status = readString(requiredField(root, ctx, "", "status"), ctx, "status");
    if (catalog.status != "planning_only") {
        ctx.fail("status", "scenario catalog must remain planning_only");
    }
    catalog.executionEnabled = readBool(requiredField(root, ctx, "", "execution_enabled"), ctx, "execution_enabled");
    if (catalog.executionEnabled) {
        ctx.fail("execution_enabled", "scenario execution is not migrated; execution_enabled must be false");
    }
    const std::string mapConfig = trim(readString(requiredField(root, ctx, "", "map_config"), ctx, "map_config"));
    catalog.mapConfig = mapConfig;
    if (mapConfig.empty()) {
        ctx.fail("map_config", "map_config must be non-empty");
    }
    std::error_code error;
    const fs::path mapPath = fs::weakly_canonical(path.parent_path() / mapConfig, error);
    if (error || !fs::exists(mapPath)) {
        ctx.fail("map_config", "map config does not exist: " + mapPath.string());
    }
    const YAML::Node goalBinding = requiredField(root, ctx, "", "goal_binding");
    checkMapKeys(goalBinding, ctx, "goal_binding",
                 {"world_coordinates_role", "runtime_reference", "formula", "return_reference", "forbidden"});
    catalog.goalBindingFormula =
        readString(requiredField(goalBinding, ctx, "goal_binding", "formula"), ctx, "goal_binding.formula");
    validateFiniteNonEmpty(catalog.goalBindingFormula, ctx, "goal_binding.formula");
    for (const char* key : {"world_coordinates_role", "runtime_reference", "return_reference", "forbidden"}) {
        if (goalBinding[key].IsDefined()) {
            validateFiniteNonEmpty(readString(goalBinding[key], ctx, joinKey("goal_binding", key)), ctx,
                                   joinKey("goal_binding", key));
        }
    }
    const YAML::Node screening = requiredField(root, ctx, "", "geometry_screening");
    checkMapKeys(screening, ctx, "geometry_screening", {"probe_radius_m", "sample_spacing_m", "report", "scope"});
    readPositiveDouble(requiredField(screening, ctx, "geometry_screening", "probe_radius_m"), ctx,
                       "geometry_screening.probe_radius_m");
    readPositiveDouble(requiredField(screening, ctx, "geometry_screening", "sample_spacing_m"), ctx,
                       "geometry_screening.sample_spacing_m");
    for (const char* key : {"report", "scope"}) {
        if (screening[key].IsDefined()) {
            validateFiniteNonEmpty(readString(screening[key], ctx, joinKey("geometry_screening", key)), ctx,
                                   joinKey("geometry_screening", key));
        }
    }
    catalog.executionPrerequisites =
        readStringList(requiredField(root, ctx, "", "execution_prerequisites"), ctx, "execution_prerequisites");
    const YAML::Node cases = requiredField(root, ctx, "", "cases");
    if (!cases.IsSequence() || cases.size() == 0) {
        ctx.fail("cases", "expected a non-empty sequence of cases");
    }
    std::set<std::string> ids;
    for (std::size_t index = 0; index < cases.size(); ++index) {
        const std::string prefix = indexPath("cases", index);
        const YAML::Node node = cases[index];
        checkMapKeys(node, ctx, prefix,
                     {"id", "kind", "stage", "objective", "reference_hold_pose_arena_xyz_yaw",
                      "candidate_goals_arena_xyz_m", "goal_offsets_start_flu_m", "execution_enabled", "result",
                      "expected_direct_segment", "reference_bypass_evidence_only", "base_case", "fault"});
        ArenaScenario scenario;
        scenario.id = readString(requiredField(node, ctx, prefix, "id"), ctx, prefix + ".id");
        validateFiniteNonEmpty(scenario.id, ctx, prefix + ".id");
        if (!ids.insert(scenario.id).second) {
            ctx.fail(prefix + ".id", "duplicate arena scenario id: " + scenario.id);
        }
        scenario.kind = readString(requiredField(node, ctx, prefix, "kind"), ctx, prefix + ".kind");
        scenario.stage = readString(requiredField(node, ctx, prefix, "stage"), ctx, prefix + ".stage");
        scenario.objective = readString(requiredField(node, ctx, prefix, "objective"), ctx, prefix + ".objective");
        validateFiniteNonEmpty(scenario.kind, ctx, prefix + ".kind");
        validateFiniteNonEmpty(scenario.stage, ctx, prefix + ".stage");
        validateFiniteNonEmpty(scenario.objective, ctx, prefix + ".objective");
        scenario.referenceHoldPoseArenaXyzYaw = readArray4(
            requiredField(node, ctx, prefix, "reference_hold_pose_arena_xyz_yaw"), ctx,
            prefix + ".reference_hold_pose_arena_xyz_yaw");
        scenario.candidateGoalsArenaXyzM = readVec3List(
            requiredField(node, ctx, prefix, "candidate_goals_arena_xyz_m"), ctx, prefix + ".candidate_goals_arena_xyz_m");
        scenario.goalOffsetsStartFluM = readVec3List(
            requiredField(node, ctx, prefix, "goal_offsets_start_flu_m"), ctx, prefix + ".goal_offsets_start_flu_m");
        scenario.executionEnabled = readBool(requiredField(node, ctx, prefix, "execution_enabled"), ctx,
                                             prefix + ".execution_enabled");
        if (scenario.executionEnabled) {
            ctx.fail(prefix + ".execution_enabled", "arena scenario execution is not migrated; must be false");
        }
        if (scenario.candidateGoalsArenaXyzM.size() != scenario.goalOffsetsStartFluM.size()) {
            ctx.fail(prefix + ".candidate_goals_arena_xyz_m", "candidate goal count must equal goal offset count");
        }
        const Vec3 referencePosition{scenario.referenceHoldPoseArenaXyzYaw[0],
                                     scenario.referenceHoldPoseArenaXyzYaw[1],
                                     scenario.referenceHoldPoseArenaXyzYaw[2]};
        std::vector<Vec3> predicted;
        try {
            predicted = bindLocalGoals(referencePosition, scenario.referenceHoldPoseArenaXyzYaw[3],
                                       scenario.goalOffsetsStartFluM);
        } catch (const std::invalid_argument& bindingError) {
            ctx.fail(prefix + ".reference_hold_pose_arena_xyz_yaw", bindingError.what());
        }
        for (std::size_t goalIndex = 0; goalIndex < predicted.size(); ++goalIndex) {
            if ((predicted[goalIndex] - scenario.candidateGoalsArenaXyzM[goalIndex]).cwiseAbs().maxCoeff() >
                kGoalBindingToleranceM) {
                ctx.fail(indexPath(prefix + ".candidate_goals_arena_xyz_m", goalIndex),
                         "arena/local goal mismatch for case " + scenario.id);
            }
        }
        if (node["result"].IsDefined()) {
            scenario.result = readString(node["result"], ctx, prefix + ".result");
        }
        if (node["expected_direct_segment"].IsDefined()) {
            scenario.expectedDirectSegment =
                readString(node["expected_direct_segment"], ctx, prefix + ".expected_direct_segment");
        }
        if (node["reference_bypass_evidence_only"].IsDefined()) {
            scenario.referenceBypassEvidence =
                readString(node["reference_bypass_evidence_only"], ctx, prefix + ".reference_bypass_evidence_only");
        }
        if (node["base_case"].IsDefined()) {
            scenario.baseCase = readString(node["base_case"], ctx, prefix + ".base_case");
        }
        if (node["fault"].IsDefined()) {
            const YAML::Node faultNode = node["fault"];
            checkMapKeys(faultNode, ctx, prefix + ".fault", {"type", "trigger"});
            ArenaFault fault;
            fault.type = readString(requiredField(faultNode, ctx, prefix + ".fault", "type"), ctx, prefix + ".fault.type");
            fault.trigger =
                readString(requiredField(faultNode, ctx, prefix + ".fault", "trigger"), ctx, prefix + ".fault.trigger");
            validateFiniteNonEmpty(fault.type, ctx, prefix + ".fault.type");
            validateFiniteNonEmpty(fault.trigger, ctx, prefix + ".fault.trigger");
            scenario.fault = std::move(fault);
        }
        catalog.cases.push_back(std::move(scenario));
    }
    for (const ArenaScenario& scenario : catalog.cases) {
        if (!scenario.baseCase.empty()) {
            if (scenario.baseCase == scenario.id || ids.find(scenario.baseCase) == ids.end()) {
                ctx.fail("cases", "base_case of " + scenario.id + " must name another existing case");
            }
        }
        if (scenario.kind == "fault" && !scenario.fault.has_value()) {
            ctx.fail("cases", "fault case " + scenario.id + " requires a fault block");
        }
        if (scenario.fault.has_value() && scenario.baseCase.empty()) {
            ctx.fail("cases", "fault case " + scenario.id + " requires base_case");
        }
    }
    return catalog;
}

AirframeCatalog loadAirframeCatalog(const std::filesystem::path& path) {
    const Context ctx{path};
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& error) {
        throw GazeboConfigError("gazebo config error [file=" + path.string() + "]: YAML parse failed: " +
                                error.what());
    }
    checkMapKeys(root, ctx, "", {"schema", "airframes"});
    if (readInteger(requiredField(root, ctx, "", "schema"), ctx, "schema") != 1) {
        ctx.fail("schema", "unsupported airframe schema (expected 1)");
    }
    AirframeCatalog catalog;
    const YAML::Node airframes = requiredField(root, ctx, "", "airframes");
    checkMapKeysNonEmpty(airframes, ctx, "airframes");
    for (const auto& entry : airframes) {
        const std::string id = entry.first.Scalar();
        const std::string prefix = joinKey("airframes", id);
        validateFiniteNonEmpty(id, ctx, prefix);
        checkMapKeys(entry.second, ctx, prefix,
                     {"model_name", "assets_env", "assets_default", "mass_kg", "thrust_n", "torque_ratio",
                      "sih_clearance_m", "source_config"});
        AirframeSpec airframe;
        airframe.id = id;
        airframe.modelName = readString(requiredField(entry.second, ctx, prefix, "model_name"), ctx, prefix + ".model_name");
        airframe.assetsEnv = readString(requiredField(entry.second, ctx, prefix, "assets_env"), ctx, prefix + ".assets_env");
        airframe.assetsDefault =
            readString(requiredField(entry.second, ctx, prefix, "assets_default"), ctx, prefix + ".assets_default");
        validateFiniteNonEmpty(airframe.modelName, ctx, prefix + ".model_name");
        validateFiniteNonEmpty(airframe.assetsEnv, ctx, prefix + ".assets_env");
        validateFiniteNonEmpty(airframe.assetsDefault, ctx, prefix + ".assets_default");
        airframe.massKg = readPositiveDouble(requiredField(entry.second, ctx, prefix, "mass_kg"), ctx, prefix + ".mass_kg");
        if (entry.second["thrust_n"].IsDefined()) {
            airframe.thrustN = readPositiveDouble(entry.second["thrust_n"], ctx, prefix + ".thrust_n");
        }
        if (entry.second["torque_ratio"].IsDefined()) {
            airframe.torqueRatio = readNonNegativeDouble(entry.second["torque_ratio"], ctx, prefix + ".torque_ratio");
        }
        if (entry.second["sih_clearance_m"].IsDefined()) {
            airframe.sihClearanceM = readNonNegativeDouble(entry.second["sih_clearance_m"], ctx, prefix + ".sih_clearance_m");
        }
        if (entry.second["source_config"].IsDefined()) {
            airframe.sourceConfig = readString(entry.second["source_config"], ctx, prefix + ".source_config");
        }
        catalog.airframes.push_back(std::move(airframe));
    }
    return catalog;
}

}  // namespace boomBirds::gazebo
