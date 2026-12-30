#include "perception/camera/CameraCalibration.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "perception/camera/CameraGeometry.hpp"

namespace boomBirds {
namespace {

using Path = std::filesystem::path;

[[noreturn]] void fail(const std::string& source, std::string_view key, const std::string& detail) {
    throw CameraCalibrationError("camera calibration error [file=" + source + "] [key=" + std::string(key) +
                                 "]: " + detail);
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

void requireMapping(const YAML::Node& node, const std::string& source, std::string_view key) {
    if (!node.IsMap()) {
        fail(source, key, "expected a mapping");
    }
}

/// 与 ConfigLoader 相同口径：拒绝未知键、非标量键与重复键。
void checkKeys(const YAML::Node& map, const std::string& source, std::string_view prefix,
               std::initializer_list<std::string_view> allowed) {
    std::set<std::string> seen;
    for (const auto& entry : map) {
        if (!entry.first.IsScalar()) {
            fail(source, prefix.empty() ? std::string("<root>") : std::string(prefix),
                 "mapping keys must be scalar strings");
        }
        const std::string key = entry.first.Scalar();
        if (!seen.insert(key).second) {
            fail(source, joinKey(prefix, key), "duplicate key");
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
            fail(source, joinKey(prefix, key), "unknown key (allowed keys: " + allowedText + ")");
        }
    }
}

YAML::Node requireKey(const YAML::Node& map, const std::string& source, std::string_view prefix,
                      std::string_view key) {
    const YAML::Node node = map[std::string(key)];
    if (!node.IsDefined()) {
        fail(source, joinKey(prefix, key), "missing required key");
    }
    return node;
}

std::string readScalarString(const YAML::Node& node, const std::string& source, const std::string& key) {
    if (!node.IsDefined() || !node.IsScalar()) {
        fail(source, key, "expected a scalar string");
    }
    return node.Scalar();
}

std::string readNonEmptyString(const YAML::Node& node, const std::string& source, const std::string& key) {
    const std::string value = readScalarString(node, source, key);
    if (trimView(value).empty()) {
        fail(source, key, "must not be empty");
    }
    return trimView(value).empty() ? value : std::string(trimView(value));
}

long long readInteger(const YAML::Node& node, const std::string& source, const std::string& key) {
    const std::string raw = readScalarString(node, source, key);
    long long value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (result.ec != std::errc{} || result.ptr != end) {
        fail(source, key, "expected an integer, got '" + raw + "'");
    }
    return value;
}

double readFiniteDouble(const YAML::Node& node, const std::string& source, const std::string& key) {
    const std::string raw = readScalarString(node, source, key);
    double value = 0.0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, std::chars_format::general);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) {
        fail(source, key, "expected a finite number, got '" + raw + "'");
    }
    return value;
}

long long readIntegerRange(const YAML::Node& node, const std::string& source, const std::string& key,
                           long long minValue, long long maxValue) {
    const long long value = readInteger(node, source, key);
    if (value < minValue || value > maxValue) {
        fail(source, key, "value " + std::to_string(value) + " is out of range (expected [" +
                               std::to_string(minValue) + ", " + std::to_string(maxValue) + "])");
    }
    return value;
}

std::vector<double> readDoubleSequence(const YAML::Node& node, const std::string& source, const std::string& key) {
    if (!node.IsSequence()) {
        fail(source, key, "expected a sequence of finite numbers");
    }
    std::vector<double> values;
    values.reserve(node.size());
    for (std::size_t index = 0; index < node.size(); ++index) {
        values.push_back(readFiniteDouble(node[index], source, indexKey(key, index)));
    }
    return values;
}

CameraModel parseCameraModel(const YAML::Node& parent, const std::string& source, std::string_view parentKey,
                             std::string_view name, std::uint32_t imageWidth, std::uint32_t imageHeight) {
    const std::string prefix = joinKey(parentKey, name);
    const YAML::Node node = requireKey(parent, source, parentKey, name);
    requireMapping(node, source, prefix);
    checkKeys(node, source, prefix, {"frame_id", "intrinsics", "distortion_coeffs"});

    CameraModel model;
    model.frameId = readNonEmptyString(requireKey(node, source, prefix, "frame_id"), source,
                                       joinKey(prefix, "frame_id"));

    const std::string intrinsicsKey = joinKey(prefix, "intrinsics");
    const std::vector<double> intrinsics =
        readDoubleSequence(requireKey(node, source, prefix, "intrinsics"), source, intrinsicsKey);
    if (intrinsics.size() != 4) {
        fail(source, intrinsicsKey, "expected exactly 4 finite numbers [fx, fy, cx, cy], got " +
                                        std::to_string(intrinsics.size()));
    }
    model.intrinsics = CameraIntrinsics{intrinsics[0], intrinsics[1], intrinsics[2], intrinsics[3]};
    if (model.intrinsics.fx <= 0.0 || model.intrinsics.fy <= 0.0) {
        fail(source, intrinsicsKey, "fx and fy must be positive");
    }
    if (model.intrinsics.cx < 0.0 || model.intrinsics.cx >= static_cast<double>(imageWidth) ||
        model.intrinsics.cy < 0.0 || model.intrinsics.cy >= static_cast<double>(imageHeight)) {
        fail(source, intrinsicsKey, "principal point (cx, cy) must lie inside the calibration image");
    }

    const std::string distortionKey = joinKey(prefix, "distortion_coeffs");
    model.distortion.coefficients =
        readDoubleSequence(requireKey(node, source, prefix, "distortion_coeffs"), source, distortionKey);
    if (model.distortion.coefficients.size() != 4 && model.distortion.coefficients.size() != 5) {
        fail(source, distortionKey, "expected 4 or 5 finite radtan/plumb_bob coefficients [k1, k2, p1, p2(, k3)], got " +
                                        std::to_string(model.distortion.coefficients.size()));
    }
    return model;
}

Matrix3 readRotationMatrix(const YAML::Node& node, const std::string& source, const std::string& key) {
    if (!node.IsSequence() || node.size() != 3) {
        fail(source, key, "expected a 3x3 matrix (3 rows of 3 finite numbers)");
    }
    Matrix3 matrix = Matrix3::Zero();
    for (std::size_t row = 0; row < 3; ++row) {
        const YAML::Node rowNode = node[row];
        if (!rowNode.IsSequence() || rowNode.size() != 3) {
            fail(source, joinKey(key, "row" + std::to_string(row)), "expected a row of 3 finite numbers");
        }
        for (std::size_t column = 0; column < 3; ++column) {
            matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                readFiniteDouble(rowNode[column], source, indexKey(key, row * 3 + column));
        }
    }
    const double orthogonalityError = (matrix * matrix.transpose() - Matrix3::Identity()).cwiseAbs().maxCoeff();
    const double determinant = matrix.determinant();
    if (orthogonalityError > 1e-6 || std::abs(determinant - 1.0) > 1e-6) {
        fail(source, key, "matrix must be an orthonormal rotation with determinant +1");
    }
    return matrix;
}

Eigen::Matrix<double, 3, 4> readProjectionMatrix(const YAML::Node& node, const std::string& source,
                                                 const std::string& key) {
    if (!node.IsSequence() || node.size() != 3) {
        fail(source, key, "expected a 3x4 projection matrix (3 rows of 4 finite numbers)");
    }
    Eigen::Matrix<double, 3, 4> matrix = Eigen::Matrix<double, 3, 4>::Zero();
    for (std::size_t row = 0; row < 3; ++row) {
        const YAML::Node rowNode = node[row];
        if (!rowNode.IsSequence() || rowNode.size() != 4) {
            fail(source, joinKey(key, "row" + std::to_string(row)), "expected a row of 4 finite numbers");
        }
        for (std::size_t column = 0; column < 4; ++column) {
            matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                readFiniteDouble(rowNode[column], source, indexKey(key, row * 4 + column));
        }
    }
    return matrix;
}

CalibrationProvenance parseProvenance(const YAML::Node& node, const std::string& source, const std::string& key) {
    const std::string raw = readScalarString(node, source, key);
    if (raw == "measured") {
        return CalibrationProvenance::Measured;
    }
    if (raw == "cad_derived_unverified") {
        return CalibrationProvenance::CadDerivedUnverified;
    }
    if (raw == "simulation_configured") {
        return CalibrationProvenance::SimulationConfigured;
    }
    fail(source, key, "invalid value '" + raw +
                           "' (expected one of: measured, cad_derived_unverified, simulation_configured)");
}

CameraCalibration parseRoot(const YAML::Node& root, const std::string& source,
                            const CameraCalibrationRequirements& requirements) {
    requireMapping(root, source, "<root>");
    checkKeys(root, source, "", {"schema", "camera_calibration"});
    const YAML::Node schemaNode = requireKey(root, source, "", "schema");
    const long long schema = readInteger(schemaNode, source, "schema");
    if (schema != static_cast<long long>(kCameraCalibrationSchemaVersion)) {
        fail(source, "schema", "unsupported schema version " + std::to_string(schema) + " (expected " +
                                   std::to_string(static_cast<long long>(kCameraCalibrationSchemaVersion)) + ")");
    }

    const std::string prefix = "camera_calibration";
    const YAML::Node camera = requireKey(root, source, "", prefix);
    requireMapping(camera, source, prefix);
    checkKeys(camera, source, prefix,
              {"version", "provenance", "image_size", "intrinsics_scale_offset", "left", "right", "stereo",
               "rectification"});

    CameraCalibration calibration;
    calibration.version = readNonEmptyString(requireKey(camera, source, prefix, "version"), source,
                                             prefix + ".version");
    calibration.provenance =
        parseProvenance(requireKey(camera, source, prefix, "provenance"), source, prefix + ".provenance");
    if (requirements.requireMeasuredProvenance && calibration.provenance != CalibrationProvenance::Measured) {
        fail(source, prefix + ".provenance",
             "real hardware requires provenance=measured, got " + std::string(toString(calibration.provenance)));
    }

    const std::string imageSizeKey = prefix + ".image_size";
    const YAML::Node imageSize = requireKey(camera, source, prefix, "image_size");
    if (!imageSize.IsSequence() || imageSize.size() != 2) {
        fail(source, imageSizeKey, "expected [width, height]");
    }
    const long long width = readIntegerRange(imageSize[0], source, indexKey(imageSizeKey, 0), 1, 8192);
    const long long height = readIntegerRange(imageSize[1], source, indexKey(imageSizeKey, 1), 1, 8192);
    calibration.imageWidth = static_cast<std::uint32_t>(width);
    calibration.imageHeight = static_cast<std::uint32_t>(height);

    const YAML::Node scaleOffsetNode = camera["intrinsics_scale_offset"];
    if (scaleOffsetNode.IsDefined()) {
        const std::string key = prefix + ".intrinsics_scale_offset";
        const double offset = readFiniteDouble(scaleOffsetNode, source, key);
        if (std::abs(offset) > 1e-12 && std::abs(offset - 1.0) > 1e-12) {
            fail(source, key, "must be 0 or 1 (legacy intrinsics_scale_offset)");
        }
        calibration.intrinsicsScaleOffset = offset;
    }

    calibration.left = parseCameraModel(camera, source, prefix, "left", calibration.imageWidth, calibration.imageHeight);
    calibration.right =
        parseCameraModel(camera, source, prefix, "right", calibration.imageWidth, calibration.imageHeight);
    if (calibration.left.frameId == calibration.right.frameId) {
        fail(source, prefix + ".right.frame_id", "left and right optical frames must differ, got '" +
                                                   calibration.right.frameId + "'");
    }

    const YAML::Node stereo = requireKey(camera, source, prefix, "stereo");
    requireMapping(stereo, source, prefix + ".stereo");
    checkKeys(stereo, source, prefix + ".stereo", {"baseline_m"});
    const std::string baselineKey = prefix + ".stereo.baseline_m";
    calibration.baselineM = readFiniteDouble(requireKey(stereo, source, prefix + ".stereo", "baseline_m"),
                                             source, baselineKey);
    if (calibration.baselineM < 0.0) {
        fail(source, baselineKey, "physical baseline must be non-negative (metres)");
    }

    const YAML::Node rectification = camera["rectification"];
    if (rectification.IsDefined()) {
        const std::string rectKey = prefix + ".rectification";
        requireMapping(rectification, source, rectKey);
        checkKeys(rectification, source, rectKey, {"R1", "R2", "P1", "P2"});
        StereoRectification parsed;
        parsed.r1 = readRotationMatrix(requireKey(rectification, source, rectKey, "R1"), source, rectKey + ".R1");
        parsed.r2 = readRotationMatrix(requireKey(rectification, source, rectKey, "R2"), source, rectKey + ".R2");
        parsed.p1 = readProjectionMatrix(requireKey(rectification, source, rectKey, "P1"), source, rectKey + ".P1");
        parsed.p2 = readProjectionMatrix(requireKey(rectification, source, rectKey, "P2"), source, rectKey + ".P2");
        try {
            (void)validateProjectionMatrix(parsed.p1, calibration.imageWidth, calibration.imageHeight, CameraSide::Left);
            (void)validateProjectionMatrix(parsed.p2, calibration.imageWidth, calibration.imageHeight, CameraSide::Right,
                                           calibration.baselineM);
        } catch (const CameraGeometryError& error) {
            fail(source, rectKey, std::string("invalid rectification projection: ") + error.what());
        }
        calibration.rectification = parsed;
    }
    return calibration;
}

}  // namespace

const char* toString(CameraSide side) noexcept {
    return side == CameraSide::Left ? "left" : "right";
}

const char* toString(CalibrationProvenance provenance) noexcept {
    switch (provenance) {
        case CalibrationProvenance::Measured: return "measured";
        case CalibrationProvenance::CadDerivedUnverified: return "cad_derived_unverified";
        case CalibrationProvenance::SimulationConfigured: return "simulation_configured";
    }
    return "unknown";
}

CameraCalibration loadCameraCalibration(const std::filesystem::path& path,
                                        const CameraCalibrationRequirements& requirements) {
    const std::string source = path.string();
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error)) {
        fail(source, "<root>", "file does not exist or is not a regular file");
    }
    YAML::Node root;
    try {
        root = YAML::LoadFile(path.string());
    } catch (const YAML::Exception& exception) {
        fail(source, "<root>", std::string("failed to parse YAML: ") + exception.what());
    }
    return parseRoot(root, source, requirements);
}

CameraCalibration parseCameraCalibration(const std::string& yamlText, const std::string& sourceName,
                                         const CameraCalibrationRequirements& requirements) {
    YAML::Node root;
    try {
        root = YAML::Load(yamlText);
    } catch (const YAML::Exception& exception) {
        fail(sourceName, "<root>", std::string("failed to parse YAML: ") + exception.what());
    }
    return parseRoot(root, sourceName, requirements);
}

}  // namespace boomBirds
