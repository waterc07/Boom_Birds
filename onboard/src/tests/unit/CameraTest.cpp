// B2 相机标定/几何/时间戳/图像契约单测（GTest，无 ROS、无设备、无 OpenCV 依赖）。
// 数值向量来源：旧 test_camera_info_scaling.py / test_camera_timestamp.py / test_pairing_and_frames.py /
// test_rect_chain.py 的判据，以及用 OpenCV 4.6 projectPoints/undistortPoints 生成的离线投影向量。

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "perception/camera/CameraCalibration.hpp"
#include "perception/camera/CameraFrame.hpp"
#include "perception/camera/CameraGeometry.hpp"
#include "perception/camera/CameraTimestamp.hpp"
#include "perception/camera/PoseDepthPairer.hpp"
#include "perception/vision/ImageFrame.hpp"

namespace boomBirds {
namespace {

constexpr double kPi = 3.14159265358979323846;
using Int64 = std::int64_t;
constexpr Int64 kRosBaseNs = 1'700'000'000'000'000'000LL;  // 1.7e9 s，避免 double 纳秒精度损失

Int64 nsFromSeconds(double seconds) {
    return static_cast<Int64>(std::llround(seconds * 1.0e9));
}

std::string replaceFirst(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        return text;
    }
    return text.replace(position, from.size(), to);
}

std::string baseCalibrationYaml(const std::string& leftIntrinsics = "900.0, 900.0, 640.0, 480.0",
                                const std::string& leftDistortion = "0.0, 0.0, 0.0, 0.0, 0.0",
                                const std::string& rightIntrinsics = "900.0, 900.0, 640.0, 480.0",
                                const std::string& rightDistortion = "0.0, 0.0, 0.0, 0.0, 0.0",
                                const std::string& baseline = "0.067672",
                                const std::string& extra = "",
                                const std::string& provenance = "simulation_configured",
                                const std::string& scaleOffset = "") {
    std::ostringstream out;
    out << "schema: 1\n";
    out << "camera_calibration:\n";
    out << "  version: test-v1\n";
    out << "  provenance: " << provenance << "\n";
    out << "  image_size: [1280, 960]\n";
    if (!scaleOffset.empty()) {
        out << "  intrinsics_scale_offset: " << scaleOffset << "\n";
    }
    out << "  left:\n";
    out << "    frame_id: cam0\n";
    out << "    intrinsics: [" << leftIntrinsics << "]\n";
    out << "    distortion_coeffs: [" << leftDistortion << "]\n";
    out << "  right:\n";
    out << "    frame_id: cam1\n";
    out << "    intrinsics: [" << rightIntrinsics << "]\n";
    out << "    distortion_coeffs: [" << rightDistortion << "]\n";
    out << "  stereo:\n";
    out << "    baseline_m: " << baseline << "\n";
    out << extra;
    return out.str();
}

CameraCalibration baseCalibration() {
    return parseCameraCalibration(baseCalibrationYaml(), "test-base");
}

void expectCalibrationError(const std::string& yaml, const std::string& expectedKeyPart,
                            const std::string& expectedDetailPart = "") {
    try {
        (void)parseCameraCalibration(yaml, "test-invalid");
        FAIL() << "expected CameraCalibrationError, but parsing succeeded";
    } catch (const CameraCalibrationError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("camera calibration error [file=test-invalid]"), std::string::npos) << message;
        EXPECT_NE(message.find(expectedKeyPart), std::string::npos) << message;
        if (!expectedDetailPart.empty()) {
            EXPECT_NE(message.find(expectedDetailPart), std::string::npos) << message;
        }
    }
}

class TempYamlFile {
public:
    TempYamlFile(const std::string& name, const std::string& content) {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("bb_camera_test_" + name + "_" + std::to_string(stamp) + ".yaml");
        std::ofstream output(path_, std::ios::out | std::ios::trunc);
        output << content;
        output.close();
    }
    ~TempYamlFile() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }
    TempYamlFile(const TempYamlFile&) = delete;
    TempYamlFile& operator=(const TempYamlFile&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string rotationBlock(double baselineM = 0.067672) {
    const double angle = 4.0 * kPi / 180.0;
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    std::ostringstream out;
    out << std::setprecision(17);
    out << "  rectification:\n";
    out << "    R1: [[1.0, 0.0, 0.0], [0.0, " << c << ", " << -s << "], [0.0, " << s << ", " << c << "]]\n";
    out << "    R2: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]\n";
    out << "    P1: [[700.0, 0.0, 640.0, 0.0], [0.0, 700.0, 480.0, 0.0], [0.0, 0.0, 1.0, 0.0]]\n";
    out << "    P2: [[700.0, 0.0, 640.0, " << (-700.0 * baselineM)
        << "], [0.0, 700.0, 480.0, 0.0], [0.0, 0.0, 1.0, 0.0]]\n";
    return out.str();
}

ImageFrame makeTestImageFrame(std::uint32_t width, std::uint32_t height, PixelEncoding encoding,
                              Int64 sampleTimeNs) {
    const std::uint32_t bytesPerPixel = encoding == PixelEncoding::Mono8 ? 1U : 3U;
    ImageFrame frame;
    frame.header.valid = true;
    frame.header.sampleTime = RuntimeTime::fromNanoseconds(sampleTimeNs);
    frame.width = width;
    frame.height = height;
    frame.stride = width * bytesPerPixel;
    frame.encoding = encoding;
    const std::size_t total = static_cast<std::size_t>(frame.stride) * height;
    auto pixels = std::make_shared<std::vector<std::uint8_t>>(total);
    for (std::size_t i = 0; i < total; ++i) {
        (*pixels)[i] = static_cast<std::uint8_t>((i * 31U + 7U) & 0xFFU);
    }
    frame.data = pixels;
    return frame;
}

CameraFrame makeCamFrame(std::uint32_t width, std::uint32_t height, CameraId cameraId, const std::string& frameId,
                         Int64 sampleTimeNs, PixelEncoding encoding = PixelEncoding::Mono8) {
    const ImageFrame image = makeTestImageFrame(width, height, encoding, sampleTimeNs);
    CameraFrame result;
    const Status status = makeCameraFrame(image, cameraId, frameId, result, sampleTimeNs + 1234);
    EXPECT_TRUE(status.isOk()) << status.message();
    return result;
}

void expectQuaternionNear(const Quaternion& actual, const Quaternion& expected, double tolerance = 1e-9) {
    const double sign = actual.dot(expected) < 0.0 ? -1.0 : 1.0;
    for (int index = 0; index < 4; ++index) {
        EXPECT_NEAR(sign * actual.coeffs()[index], expected.coeffs()[index], tolerance);
    }
}

void expectVecNear(const Vec3& actual, const Vec3& expected, double tolerance = 1e-9) {
    for (int index = 0; index < 3; ++index) {
        EXPECT_NEAR(actual[index], expected[index], tolerance);
    }
}

// ---------------------------------------------------------------- 标定加载/校验

TEST(CameraCalibrationTest, LoadsValidYamlAndOptionalRectification) {
    const CameraCalibration calibration = baseCalibration();
    EXPECT_EQ(calibration.version, "test-v1");
    EXPECT_EQ(calibration.provenance, CalibrationProvenance::SimulationConfigured);
    EXPECT_FALSE(calibration.isMeasured());
    EXPECT_EQ(calibration.imageWidth, 1280U);
    EXPECT_EQ(calibration.imageHeight, 960U);
    EXPECT_EQ(calibration.left.frameId, "cam0");
    EXPECT_EQ(calibration.right.frameId, "cam1");
    EXPECT_DOUBLE_EQ(calibration.left.intrinsics.fx, 900.0);
    EXPECT_DOUBLE_EQ(calibration.left.intrinsics.cx, 640.0);
    EXPECT_EQ(calibration.left.distortion.coefficients.size(), 5U);
    EXPECT_DOUBLE_EQ(calibration.baselineM, 0.067672);
    EXPECT_DOUBLE_EQ(calibration.intrinsicsScaleOffset, 0.0);
    EXPECT_FALSE(calibration.rectification.has_value());

    const CameraCalibration rectified =
        parseCameraCalibration(baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                 "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                 "0.067672", rotationBlock()),
                               "test-rectified");
    ASSERT_TRUE(rectified.rectification.has_value());
    const StereoRectification& rect = *rectified.rectification;
    EXPECT_NEAR(rect.r1(1, 1), std::cos(4.0 * kPi / 180.0), 1e-12);
    EXPECT_NEAR(rect.p1(0, 0), 700.0, 1e-12);
    EXPECT_NEAR(rect.p2(0, 3), -700.0 * 0.067672, 1e-9);

    const CameraCalibration withOffset =
        parseCameraCalibration(baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                  "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                  "0.067672", "", "measured", "1"),
                               "test-offset");
    EXPECT_DOUBLE_EQ(withOffset.intrinsicsScaleOffset, 1.0);
    EXPECT_TRUE(withOffset.isMeasured());
    EXPECT_NO_THROW(parseCameraCalibration(baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                                    "900.0, 900.0, 640.0, 480.0",
                                                                    "0.0, 0.0, 0.0, 0.0, 0.0", "0.067672", "",
                                                                    "measured"),
                                          "test-measured", CameraCalibrationRequirements{true}));
}

TEST(CameraCalibrationTest, LoadsFromFileAndRejectsMissingOrMalformed) {
    const TempYamlFile file("valid", baseCalibrationYaml());
    const CameraCalibration loaded = loadCameraCalibration(file.path());
    EXPECT_EQ(loaded.left.frameId, "cam0");
    const std::filesystem::path missing = file.path().string() + ".missing";
    try {
        (void)loadCameraCalibration(missing);
        FAIL() << "missing calibration file must be rejected";
    } catch (const CameraCalibrationError& error) {
        EXPECT_NE(std::string(error.what()).find("does not exist"), std::string::npos);
    }
    expectCalibrationError("schema: 1\ncamera_calibration: [unclosed", "<root>", "failed to parse YAML");
    expectCalibrationError("", "<root>", "expected a mapping");
}

TEST(CameraCalibrationTest, RejectsMissingUnknownDuplicateAndInvalidFields) {
    const std::string valid = baseCalibrationYaml();
    expectCalibrationError(replaceFirst(valid, "schema: 1\n", ""), "schema", "missing required key");
    expectCalibrationError(replaceFirst(valid, "schema: 1", "schema: 2"), "schema", "unsupported schema");
    expectCalibrationError(replaceFirst(valid, "  version: test-v1\n", ""), "camera_calibration.version");
    expectCalibrationError(replaceFirst(valid, "  version: test-v1", "  version: \"  \""),
                           "camera_calibration.version", "must not be empty");
    expectCalibrationError(replaceFirst(valid, "  stereo:\n    baseline_m: 0.067672\n", ""),
                           "camera_calibration.stereo", "missing required key");
    expectCalibrationError(replaceFirst(valid, "  stereo:\n    baseline_m: 0.067672\n", "  stereo: {}\n"),
                           "camera_calibration.stereo.baseline_m", "missing required key");
    expectCalibrationError(replaceFirst(valid, "    frame_id: cam0", "    frame_id: cam0\n    bogus: 1"),
                           "camera_calibration.left.bogus", "unknown key");
    expectCalibrationError(replaceFirst(valid, "  provenance: simulation_configured",
                                        "  provenance: simulation_configured\n  provenance: measured"),
                           "camera_calibration.provenance", "duplicate key");
    expectCalibrationError(replaceFirst(valid, "  provenance: simulation_configured", "  provenance: guessed"),
                           "camera_calibration.provenance", "invalid value");
    try {
        (void)parseCameraCalibration(valid, "test-invalid", CameraCalibrationRequirements{true});
        FAIL() << "requireMeasured must reject simulation calibration";
    } catch (const CameraCalibrationError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("camera_calibration.provenance"), std::string::npos);
        EXPECT_NE(message.find("requires provenance=measured"), std::string::npos);
    }
    expectCalibrationError(replaceFirst(valid, "image_size: [1280, 960]", "image_size: [1280]"),
                           "camera_calibration.image_size", "expected [width, height]");
    expectCalibrationError(replaceFirst(valid, "image_size: [1280, 960]", "image_size: [1280, 0]"),
                           "camera_calibration.image_size[1]", "out of range");
    expectCalibrationError(replaceFirst(valid, "[900.0, 900.0, 640.0, 480.0]", "[900.0, 900.0, 640.0]"),
                           "camera_calibration.left.intrinsics", "expected exactly 4");
    expectCalibrationError(replaceFirst(valid, "[900.0, 900.0, 640.0, 480.0]", "[-900.0, 900.0, 640.0, 480.0]"),
                           "camera_calibration.left.intrinsics", "fx and fy must be positive");
    expectCalibrationError(replaceFirst(valid, "[900.0, 900.0, 640.0, 480.0]", "[900.0, 900.0, 1280.0, 480.0]"),
                           "camera_calibration.left.intrinsics", "principal point");
    expectCalibrationError(replaceFirst(valid, "[0.0, 0.0, 0.0, 0.0, 0.0]", "[0.0, 0.0, 0.0]"),
                           "camera_calibration.left.distortion_coeffs", "expected 4 or 5");
    expectCalibrationError(replaceFirst(valid, "[0.0, 0.0, 0.0, 0.0, 0.0]", "[0.0, .nan, 0.0, 0.0, 0.0]"),
                           "camera_calibration.left.distortion_coeffs[1]", "expected a finite number");
    expectCalibrationError(replaceFirst(valid, "baseline_m: 0.067672", "baseline_m: -0.1"),
                           "camera_calibration.stereo.baseline_m", "non-negative");
    expectCalibrationError(baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                "0.067672", "", "simulation_configured", "0.5"),
                           "camera_calibration.intrinsics_scale_offset", "must be 0 or 1");
    expectCalibrationError(replaceFirst(valid, "    frame_id: cam1", "    frame_id: cam0"),
                           "camera_calibration.right.frame_id", "must differ");
}

TEST(CameraCalibrationTest, RejectsInvalidRectification) {
    const std::string withRect = baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                     "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                     "0.067672", rotationBlock());
    (void)parseCameraCalibration(withRect, "test-rect-ok");
    expectCalibrationError(replaceFirst(withRect, "    R2: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]\n", ""),
                           "camera_calibration.rectification.R2", "missing required key");
    const std::string nonOrthonormal = replaceFirst(withRect, "R1: [[1.0, 0.0, 0.0]", "R1: [[1.1, 0.0, 0.0]");
    expectCalibrationError(nonOrthonormal, "camera_calibration.rectification.R1", "orthonormal rotation");
    const std::string wrongBaseline =
        baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                            "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0", "0.067672",
                            rotationBlock(0.033836));
    expectCalibrationError(wrongBaseline, "camera_calibration.rectification", "baseline");
}

// ---------------------------------------------------------------- 内参缩放 / 相机信息 / 投影校验

TEST(CameraGeometryTest, ScalesRawCameraInfoAndNeverScalesPhysicalBaseline) {
    // 旧 test_camera_info_scaling：1280x960，fx=fy=900，B=0.067672。
    const CameraCalibration calibration = baseCalibration();
    const RawCameraInfoResult full = makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 1280, 960, 1.0);
    EXPECT_DOUBLE_EQ(full.scale, 1.0);
    EXPECT_DOUBLE_EQ(full.baselineM, 0.067672);
    EXPECT_DOUBLE_EQ(full.info.projection(0, 0), 900.0);
    EXPECT_DOUBLE_EQ(full.info.projection(0, 3), 0.0);
    EXPECT_DOUBLE_EQ(full.info.projection(2, 2), 1.0);
    EXPECT_EQ(full.info.distortionModel, "plumb_bob");
    EXPECT_EQ(full.info.frameId, "cam0");
    EXPECT_EQ(full.info.distortion.size(), 5U);

    const RawCameraInfoResult halfLeft = makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 640, 480);
    EXPECT_DOUBLE_EQ(halfLeft.scale, 0.5);
    EXPECT_DOUBLE_EQ(halfLeft.baselineM, 0.067672);
    EXPECT_DOUBLE_EQ(halfLeft.info.intrinsics.fx, 450.0);
    EXPECT_DOUBLE_EQ(halfLeft.info.intrinsics.fy, 450.0);
    EXPECT_DOUBLE_EQ(halfLeft.info.intrinsics.cx, 320.0);
    EXPECT_DOUBLE_EQ(halfLeft.info.intrinsics.cy, 240.0);
    EXPECT_DOUBLE_EQ(halfLeft.info.projection(0, 3), 0.0);
    EXPECT_EQ(halfLeft.info.distortion, std::vector<double>(5, 0.0));  // 畸变无量纲，不缩放

    const RawCameraInfoResult fullRight = makeRawCameraInfo(calibration, CameraSide::Right, "cam1", 1280, 960);
    const RawCameraInfoResult halfRight = makeRawCameraInfo(calibration, CameraSide::Right, "cam1", 640, 480);
    EXPECT_DOUBLE_EQ(halfRight.baselineM, fullRight.baselineM);
    const double fxFull = 900.0;
    const double fxHalf = 450.0;
    const double baseline = 0.067672;
    EXPECT_NEAR(fullRight.info.projection(0, 3), -fxFull * baseline, 1e-9);
    EXPECT_NEAR(halfRight.info.projection(0, 3), -fxHalf * baseline, 1e-9);
    // 相对全分辨率恰好 scale^1（一次方），排除基线被再缩一次的 scale^2 bug。
    EXPECT_NEAR(halfRight.info.projection(0, 3) / fullRight.info.projection(0, 3), 0.5, 1e-12);
    const double wrongSquared = -fxHalf * baseline * 0.5;
    EXPECT_GT(std::abs(halfRight.info.projection(0, 3) - wrongSquared), 1e-3);

    const RawCameraInfoResult threeQuarter = makeRawCameraInfo(calibration, CameraSide::Right, "cam1", 960, 720);
    EXPECT_DOUBLE_EQ(threeQuarter.scale, 0.75);
    EXPECT_DOUBLE_EQ(threeQuarter.baselineM, 0.067672);
    EXPECT_NEAR(threeQuarter.info.projection(0, 0), 675.0, 1e-9);
    EXPECT_NEAR(threeQuarter.info.projection(0, 3), -675.0 * baseline, 1e-9);
    EXPECT_NO_THROW((void)validateProjectionMatrix(threeQuarter.info.projection, 960, 720, CameraSide::Right,
                                                   baseline));

    const RawCameraInfoResult leftFull = makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 1280, 960);
    const RawCameraInfoResult leftQuarter = makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 960, 720);
    EXPECT_DOUBLE_EQ(leftFull.baselineM, leftQuarter.baselineM);
    EXPECT_DOUBLE_EQ(leftFull.info.projection(0, 3), 0.0);
    EXPECT_DOUBLE_EQ(leftQuarter.info.projection(0, 3), 0.0);
}

TEST(CameraGeometryTest, RejectsResolutionMismatchAndWrongBaselineMatrix) {
    const CameraCalibration calibration = baseCalibration();
    try {
        (void)makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 640, 480, 1.0);
        FAIL() << "explicit scale=1.0 at half resolution must be rejected";
    } catch (const CameraGeometryError& error) {
        EXPECT_NE(std::string(error.what()).find("does not match calibration image_size"), std::string::npos);
    }
    try {
        (void)makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 640, 480, 0.75);
        FAIL() << "explicit scale inconsistent with target/calibration ratio must be rejected";
    } catch (const CameraGeometryError& error) {
        EXPECT_NE(std::string(error.what()).find("does not match target/calibration width ratio"),
                  std::string::npos);
    }
    try {
        (void)makeRawCameraInfo(calibration, CameraSide::Left, "cam0", 640, 400);
        FAIL() << "non-proportional target height must be rejected";
    } catch (const CameraGeometryError& error) {
        EXPECT_NE(std::string(error.what()).find("aspect ratio"), std::string::npos);
    }
    try {
        (void)makeRawCameraInfo(calibration, CameraSide::Left, "", 640, 480);
        FAIL() << "empty frame_id must be rejected";
    } catch (const CameraGeometryError& error) {
        EXPECT_NE(std::string(error.what()).find("frame_id"), std::string::npos);
    }

    const RawCameraInfoResult right = makeRawCameraInfo(calibration, CameraSide::Right, "cam1", 640, 480);
    Eigen::Matrix<double, 3, 4> bad = right.info.projection;
    bad(0, 3) = -bad(0, 0) * right.baselineM * 0.5;  // 旧 bug：基线也被乘了 scale
    EXPECT_THROW((void)validateProjectionMatrix(bad, 640, 480, CameraSide::Right, right.baselineM),
                 CameraGeometryError);
    EXPECT_FALSE(projectionMatrixValid(bad, 640, 480, CameraSide::Right, right.baselineM));
    EXPECT_TRUE(projectionMatrixValid(right.info.projection, 640, 480, CameraSide::Right, right.baselineM));
    // 左目不得带基线项；主点必须落在图像内；P 必须满足齐次项。
    EXPECT_THROW((void)validateProjectionMatrix(right.info.projection, 640, 480, CameraSide::Left),
                 CameraGeometryError);
    Eigen::Matrix<double, 3, 4> outOfImage = right.info.projection;
    outOfImage(0, 2) = 640.0;
    EXPECT_THROW((void)validateProjectionMatrix(outOfImage, 640, 480, CameraSide::Right, right.baselineM),
                 CameraGeometryError);
    Eigen::Matrix<double, 3, 4> badHomogeneous = right.info.projection;
    badHomogeneous(2, 2) = 2.0;
    EXPECT_THROW((void)validateProjectionMatrix(badHomogeneous, 640, 480, CameraSide::Right, right.baselineM),
                 CameraGeometryError);
    EXPECT_THROW((void)stereoBaselineTerm(0.0, 0.1), CameraGeometryError);
    EXPECT_THROW((void)stereoBaselineTerm(450.0, -0.1), CameraGeometryError);
    EXPECT_DOUBLE_EQ(stereoBaselineTerm(450.0, 0.1), -45.0);
}

TEST(CameraGeometryTest, ScalesIntrinsicsWithLegacyOffsetAndRoiMapping) {
    // 旧 scaleMatrix：offset=1 先缩放旧内参再 u'=W-1-u；1280x960 -> 640x480，K fx=900,cx=640。
    const Matrix3 k = (Eigen::Matrix3d() << 900.0, 0.0, 640.0, 0.0, 900.0, 480.0, 0.0, 0.0, 1.0).finished();
    const Matrix3 scaled0 = scaleCameraMatrix(k, 1280, 960, 640, 480, 0.0);
    EXPECT_NEAR(scaled0(0, 0), 450.0, 1e-12);
    EXPECT_NEAR(scaled0(0, 2), 320.0, 1e-12);
    EXPECT_NEAR(scaled0(1, 2), 240.0, 1e-12);
    const Matrix3 scaled1 = scaleCameraMatrix(k, 1280, 960, 640, 480, 1.0);
    EXPECT_NEAR(scaled1(0, 0), 450.0, 1e-12);
    EXPECT_NEAR(scaled1(0, 2), 319.5, 1e-12);  // 640*0.5 + (0.5-1)*1
    EXPECT_NEAR(scaled1(1, 2), 239.5, 1e-12);
    EXPECT_THROW((void)scaleCameraMatrix(k, 1280, 960, 640, 400, 0.0), CameraGeometryError);
    EXPECT_THROW((void)scaleCameraMatrix(k, 1280, 960, 640, 480, 0.5), CameraGeometryError);
    EXPECT_THROW((void)scaleCameraMatrix(k, 0, 960, 640, 480, 0.0), CameraGeometryError);

    CameraIntrinsics intrinsics{900.0, 900.0, 640.0, 480.0};
    const CameraIntrinsics half = scaleIntrinsics(intrinsics, 1280, 960, 640, 480, 0.0);
    EXPECT_DOUBLE_EQ(half.fx, 450.0);
    EXPECT_DOUBLE_EQ(half.cx, 320.0);
    const CameraIntrinsics offset = scaleIntrinsics(intrinsics, 1280, 960, 640, 480, 1.0);
    EXPECT_DOUBLE_EQ(offset.cx, 319.5);
    EXPECT_DOUBLE_EQ(offset.cy, 239.5);

    // ROI 映射：原图 1280x960，ROI=(320,240,640,480)，再缩放 0.5 -> 320x240。
    const CameraIntrinsics roi = mapIntrinsicsToRoi(intrinsics, 1280, 960, 320, 240, 640, 480, 0.5);
    EXPECT_DOUBLE_EQ(roi.fx, 450.0);
    EXPECT_DOUBLE_EQ(roi.fy, 450.0);
    EXPECT_DOUBLE_EQ(roi.cx, 160.0);  // (640 - 320) * 0.5
    EXPECT_DOUBLE_EQ(roi.cy, 120.0);  // (480 - 240) * 0.5
    const CameraIntrinsics fullRoi = mapIntrinsicsToRoi(intrinsics, 1280, 960, 0, 0, 1280, 960, 1.0);
    EXPECT_DOUBLE_EQ(fullRoi.fx, 900.0);
    EXPECT_DOUBLE_EQ(fullRoi.cx, 640.0);
    EXPECT_THROW((void)mapIntrinsicsToRoi(intrinsics, 1280, 960, 1200, 0, 640, 480, 1.0), CameraGeometryError);
    EXPECT_THROW((void)mapIntrinsicsToRoi(intrinsics, 1280, 960, 0, 0, 640, 480, 0.0), CameraGeometryError);
    EXPECT_THROW((void)mapIntrinsicsToRoi(intrinsics, 1280, 960, 0, 0, 481, 480, 0.5), CameraGeometryError);
}

TEST(CameraGeometryTest, ProjectsAndUnprojectsRadtanVectorsFromOpenCv) {
    // 向量由 OpenCV 4.6 projectPoints/undistortPoints 离线生成（K、D 与旧 radtan/plumb_bob 同模型）。
    const std::string yaml = baseCalibrationYaml("900.0, 880.0, 640.0, 480.0", "0.12, -0.05, 0.002, -0.001, 0.003",
                                                 "910.0, 890.0, 630.0, 470.0", "0.10, -0.04, -0.001, 0.002, 0.001",
                                                 "0.1");
    const CameraCalibration calibration = parseCameraCalibration(yaml, "test-radtan");
    struct ProjectionCase {
        Vec3 point;
        Vec2 pixel;
        Vec2 normalized;
    };
    const std::vector<ProjectionCase> cases = {
        {Vec3{0.2, 0.1, 1.0}, Vec2{821.01256750000005, 568.60503300000005}, Vec2{0.2, 0.1}},
        {Vec3{-0.4, 0.25, 2.0}, Vec2{458.614191825376, 590.91418902338137}, Vec2{-0.2, 0.125}},
        {Vec3{0.9, -0.6, 3.0}, Vec2{913.49062957000001, 301.877159984}, Vec2{0.3, -0.2}},
    };
    for (const ProjectionCase& testCase : cases) {
        const auto projected = projectPoint(calibration.left, testCase.point);
        ASSERT_TRUE(projected.has_value());
        EXPECT_NEAR(projected->x(), testCase.pixel.x(), 1e-9);
        EXPECT_NEAR(projected->y(), testCase.pixel.y(), 1e-9);
        const auto unprojected = unprojectPixel(calibration.left, testCase.pixel);
        ASSERT_TRUE(unprojected.has_value());
        const Vec2 expectedNormalized = testCase.point.head<2>() / testCase.point.z();
        EXPECT_NEAR(unprojected->x(), expectedNormalized.x(), 1e-9);
        EXPECT_NEAR(unprojected->y(), expectedNormalized.y(), 1e-9);
        // 往返：反投影后再投影回到同一像素。
        const auto roundtrip = unprojectPixel(calibration.left, testCase.pixel);
        ASSERT_TRUE(roundtrip.has_value());
        const Vec3 ray{roundtrip->x(), roundtrip->y(), 1.0};
        const auto reprojected = projectPoint(calibration.left, ray);
        ASSERT_TRUE(reprojected.has_value());
        EXPECT_NEAR(reprojected->x(), testCase.pixel.x(), 1e-7);
        EXPECT_NEAR(reprojected->y(), testCase.pixel.y(), 1e-7);
    }
    // 4 项 radtan（真实标定 D1 数值，OpenCV 向量）同样可投影/反投影。
    const std::string realYaml = baseCalibrationYaml("640.795179, 641.122165, 591.306792, 485.131731",
                                                     "0.037187, -0.024076, -0.000239, 0.000671",
                                                     "640.19745, 640.68297, 678.106278, 473.011782",
                                                     "0.032106, -0.01462, 0.000632, -0.000507");
    const CameraCalibration realCalibration = parseCameraCalibration(realYaml, "test-real-d");
    ASSERT_EQ(realCalibration.left.distortion.coefficients.size(), 4U);
    const auto realProjected = projectPoint(realCalibration.left, Vec3{0.3, 0.2, 1.2});
    ASSERT_TRUE(realProjected.has_value());
    EXPECT_NEAR(realProjected->x(), 752.09176653191093, 1e-9);
    EXPECT_NEAR(realProjected->y(), 592.33668675423303, 1e-9);
    const auto realUnprojected = unprojectPixel(realCalibration.left, Vec2{752.09176653191093, 592.33668675423303});
    ASSERT_TRUE(realUnprojected.has_value());
    EXPECT_NEAR(realUnprojected->x(), 0.25, 1e-9);
    EXPECT_NEAR(realUnprojected->y(), 0.2 / 1.2, 1e-9);

    // 非法输入必须显式失败，不得返回假像素/假射线。
    EXPECT_FALSE(projectPoint(calibration.left, Vec3{0.1, 0.1, 0.0}).has_value());
    EXPECT_FALSE(projectPoint(calibration.left, Vec3{0.1, 0.1, -1.0}).has_value());
    EXPECT_FALSE(projectPoint(calibration.left, Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}).has_value());
    CameraModel broken = calibration.left;
    broken.distortion.coefficients.pop_back();
    broken.distortion.coefficients.pop_back();  // 3 项非法
    EXPECT_FALSE(projectPoint(broken, Vec3{0.1, 0.1, 1.0}).has_value());
    EXPECT_FALSE(unprojectPixel(broken, Vec2{640.0, 480.0}).has_value());
    EXPECT_FALSE(unprojectPixel(calibration.left, Vec2{std::numeric_limits<double>::infinity(), 0.0}).has_value());
    EXPECT_FALSE(unprojectPixel(calibration.left, Vec2{640.0, 480.0}, 0, 1e-12).has_value());
}

TEST(CameraGeometryTest, RectificationTransformUsesTransposeAndIsRigid) {
    const CameraCalibration calibration =
        parseCameraCalibration(baseCalibrationYaml("900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                 "900.0, 900.0, 640.0, 480.0", "0.0, 0.0, 0.0, 0.0, 0.0",
                                                 "0.067672", rotationBlock()),
                               "test-rect");
    const Eigen::Matrix4d transform = makeRectTransform(calibration);
    const Matrix3& r1 = calibration.rectification->r1;
    EXPECT_TRUE((transform.block<3, 3>(0, 0).isApprox(r1.transpose(), 1e-12)));
    EXPECT_GT((transform.block<3, 3>(0, 0) - r1).norm(), 0.05);  // 错误方向（未转置）必须明显不同
    EXPECT_TRUE((transform.block<3, 1>(0, 3).isZero(1e-12)));
    EXPECT_TRUE((transform * transform.transpose()).isApprox(Eigen::Matrix4d::Identity(), 1e-12));
    EXPECT_NEAR(transform(3, 3), 1.0, 1e-12);

    CameraCalibration withoutRectification = calibration;
    withoutRectification.rectification.reset();
    EXPECT_THROW((void)makeRectTransform(withoutRectification), CameraGeometryError);
}

// ---------------------------------------------------------------- 时间戳/时域

TEST(CameraTimestampTest, ClassifiesV4l2FlagsAndRejectsUntraceableDomains) {
    EXPECT_EQ(captureClockSourceFromV4l2Flags(kV4l2BufFlagTimestampMonotonic), CaptureClockSource::Monotonic);
    EXPECT_EQ(captureClockSourceFromV4l2Flags(kV4l2BufFlagTimestampMonotonic | 0x00000004U),
              CaptureClockSource::Monotonic);
    EXPECT_EQ(captureClockSourceFromV4l2Flags(0x00001000U), CaptureClockSource::Unknown);
    EXPECT_EQ(captureClockSourceFromV4l2Flags(kV4l2BufFlagTimestampCopy), CaptureClockSource::Unknown);
    EXPECT_EQ(captureClockSourceFromV4l2Flags(kV4l2BufFlagTimestampUnknown), CaptureClockSource::Unknown);
    EXPECT_EQ(captureClockSourceFromV4l2Flags(0U), CaptureClockSource::Unknown);
    EXPECT_EQ(kV4l2BufFlagTimestampMonotonic & kV4l2BufFlagTimestampMask, kV4l2BufFlagTimestampMonotonic);

    const CaptureTimestampPolicy strict{};
    const RealtimeOffsetSample realtimeOffset{-kRosBaseNs, 100000};
    MonotonicCaptureTimestamp output;

    EXPECT_TRUE(captureTimestampToMonotonic(RawCaptureTimestamp{nsFromSeconds(12345.678), CaptureClockSource::Monotonic,
                                                            kV4l2BufFlagTimestampMonotonic, 1},
                                            strict, realtimeOffset, output)
                    .isOk());
    EXPECT_EQ(output.monoNs, nsFromSeconds(12345.678));
    EXPECT_EQ(output.uncertaintyNs, 0);

    EXPECT_FALSE(captureTimestampToMonotonic(RawCaptureTimestamp{0, CaptureClockSource::Monotonic, 0, 1}, strict,
                                             realtimeOffset, output)
                     .isOk());
    const Status unknown = captureTimestampToMonotonic(
        RawCaptureTimestamp{nsFromSeconds(1.0), CaptureClockSource::Unknown, 0x1000U, 1}, strict, realtimeOffset, output);
    EXPECT_FALSE(unknown.isOk());
    EXPECT_NE(unknown.message().find("不可核实"), std::string::npos) << unknown.message();

    // REALTIME 默认拒绝（即使 offset 给足）。
    const RawCaptureTimestamp realtimeTimestamp{kRosBaseNs + 100'000'000'000LL, CaptureClockSource::Realtime, 0, 1};
    const Status rejectedRealtime = captureTimestampToMonotonic(realtimeTimestamp, strict, realtimeOffset, output);
    EXPECT_FALSE(rejectedRealtime.isOk());
    EXPECT_NE(rejectedRealtime.message().find("REALTIME"), std::string::npos);
    // 显式允许且不确定度在限内才映射。
    CaptureTimestampPolicy allowRealtime;
    allowRealtime.allowRealtime = true;
    EXPECT_TRUE(captureTimestampToMonotonic(realtimeTimestamp, allowRealtime, realtimeOffset, output).isOk());
    EXPECT_EQ(output.monoNs, 100'000'000'000LL);
    EXPECT_EQ(output.uncertaintyNs, 100000);
    // 不确定度超过 2 ms 上限必须拒绝；不得拿不可核实时域继续。
    const RealtimeOffsetSample noisyOffset{-kRosBaseNs, 5000000};
    const Status noisy = captureTimestampToMonotonic(realtimeTimestamp, allowRealtime, noisyOffset, output);
    EXPECT_FALSE(noisy.isOk());
    EXPECT_NE(noisy.message().find("超过上限"), std::string::npos) << noisy.message();
    EXPECT_NE(noisy.message().find("不可核实"), std::string::npos) << noisy.message();
}

TEST(CameraTimestampTest, MapsCaptureStampToBusinessRuntimeTime) {
    const Int64 captureRos = kRosBaseNs + 1'000'500'000'000LL;  // 1000.5 s
    const Int64 rosNow = captureRos + 10'000'000LL;             // 接收时 ROS 时钟晚 10 ms
    const Int64 runtimeNow = 5'000'000'000LL;                  // RealClock 业务时间 5 s
    RuntimeTime runtime;
    Status status = mapCameraStampToRuntime(captureRos, rosNow, runtimeNow, 50'000'000LL, runtime);
    ASSERT_TRUE(status.isOk()) << status.message();
    // sample = runtimeNow - (rosNow - captureRos) = 5 s - 10 ms；若用接收时刻伪造会得到 5 s。
    EXPECT_EQ(runtime.nanoseconds(), runtimeNow - 10'000'000LL);
    EXPECT_NE(runtime.nanoseconds(), runtimeNow);

    // 超前 ROS 读数 50 ms（容差边界）允许，sample 对应超前业务时间 50 ms。
    const Int64 futureAtBoundary = rosNow + 50'000'000LL;
    status = mapCameraStampToRuntime(futureAtBoundary, rosNow, runtimeNow, 50'000'000LL, runtime);
    ASSERT_TRUE(status.isOk()) << status.message();
    EXPECT_EQ(runtime.nanoseconds(), runtimeNow + 50'000'000LL);
    // 超前 50 ms + 1 ns 拒绝；非正采集戳/负容差拒绝。
    const Int64 futureOver = rosNow + 50'000'001LL;
    status = mapCameraStampToRuntime(futureOver, rosNow, runtimeNow, 50'000'000LL, runtime);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("未来时间戳"), std::string::npos) << status.message();
    EXPECT_FALSE(mapCameraStampToRuntime(0, rosNow, runtimeNow, 50'000'000LL, runtime).isOk());
    EXPECT_FALSE(mapCameraStampToRuntime(captureRos, rosNow, runtimeNow, -1, runtime).isOk());
}

TEST(CameraTimestampTest, TimeBaseOffsetUncertaintyJumpAndStaleness) {
    const Int64 offsetNs = kRosBaseNs;
    RosTimeBase fixed = RosTimeBase::fromOffset(offsetNs, 1'000'000'000'000LL);
    ASSERT_TRUE(fixed.sampled());
    Int64 rosNs = 0;
    Int64 uncertaintyNs = 0;
    ASSERT_TRUE(fixed.toRosNs(1'000'500'000'000LL, rosNs, &uncertaintyNs).isOk());
    EXPECT_EQ(rosNs, kRosBaseNs + 1'000'500'000'000LL);
    EXPECT_EQ(uncertaintyNs, 0);
    EXPECT_FALSE(fixed.stability(1'000'900'000'000LL, nsFromSeconds(1.0)).stale);
    EXPECT_FALSE(fixed.stability(1'002'000'000'000LL, nsFromSeconds(1.0)).stale);  // 固定偏移模式以样本自身时刻为 now
    EXPECT_EQ(fixed.offsetJumpCount(), 0U);

    RosTimeBase unsampled;
    EXPECT_FALSE(unsampled.sampled());
    EXPECT_FALSE(unsampled.toRosNs(0, rosNs).isOk());
    EXPECT_TRUE(unsampled.stability(0, nsFromSeconds(1.0)).stale);

    // 采样顺序 mono0 -> ros -> mono1；mid=(mono0+mono1)/2，offset=ros-mid。
    // 大数（1.7e18 ns）用整数构造，避免 double 纳秒精度损失。
    RosTimeBase base;
    TimeBaseSample sample;
    ASSERT_TRUE(base.sample(1'000'000'000'000LL, kRosBaseNs + 1'000'002'000'000LL, 1'000'004'000'000LL, sample).isOk());
    EXPECT_EQ(sample.monoNs, 1'000'002'000'000LL);
    EXPECT_EQ(sample.offsetNs, kRosBaseNs);  // ros - mono
    // bracket=4ms -> uncertainty 2ms。
    EXPECT_EQ(sample.bracketNs, 4'000'000LL);
    EXPECT_EQ(sample.uncertaintyNs, 2'000'000LL);
    const TimeBaseStability stable = base.stability(1'001'000'000'000LL, nsFromSeconds(2.0));
    EXPECT_TRUE(stable.sampled);
    EXPECT_FALSE(stable.stale);
    EXPECT_EQ(stable.ageNs, 998'000'000LL);
    EXPECT_EQ(stable.maxBracketNs, 4'000'000LL);
    EXPECT_TRUE(base.stability(1'004'000'000'000LL, nsFromSeconds(1.0)).stale);

    // 第二次采样 offset 漂移 0.2 s > jump threshold 0.1 s：计一次跳变，不确定度取半漂移 0.1 s。
    ASSERT_TRUE(base.sample(1'002'000'000'000LL, kRosBaseNs + 1'002'200'000'000LL, 1'002'000'000'000LL, sample).isOk());
    EXPECT_EQ(sample.offsetNs, kRosBaseNs + 200'000'000LL);
    EXPECT_EQ(sample.uncertaintyNs, 100'000'000LL);
    EXPECT_EQ(base.offsetJumpCount(), 1U);
    EXPECT_FALSE(base.stability(1'002'000'000'000LL, nsFromSeconds(1.0)).stale);
    // 非法采样区间不推进状态。
    const std::uint64_t jumpsBefore = base.offsetJumpCount();
    EXPECT_FALSE(base.sample(1'003'000'000'000LL, kRosBaseNs + 1'003'000'000'000LL, 1'002'000'000'000LL, sample).isOk());
    EXPECT_EQ(base.offsetJumpCount(), jumpsBefore);
}

TEST(CameraTimestampTest, StereoClockMapsTimestampsAndRejectsBackwardOrUntraceableStamps) {
    const Int64 offsetNs = kRosBaseNs;
    RosTimeBase fixed = RosTimeBase::fromOffset(offsetNs, nsFromSeconds(1000.5));
    TimeBaseSample sample;
    ASSERT_TRUE(fixed.sample(0, 0, 0, sample).isOk());
    const CaptureTimestampPolicy policy;
    const RealtimeOffsetSample realtimeOffset{};

    // 驱动时域回退：第二帧 1000.4 < 1000.5 拒绝，frames 不增加，输出不变。
    {
        StereoFrameClock clock;
        StereoFrameStamp first;
        StereoFrameStamp second;
        second.sequence = 999;
        const Status firstStatus = clock.nextFrame(
            RawCaptureTimestamp{nsFromSeconds(1000.5), CaptureClockSource::Monotonic,
                                kV4l2BufFlagTimestampMonotonic, 1001},
            policy, realtimeOffset, sample, 0, first);
        ASSERT_TRUE(firstStatus.isOk());
        const Status backwards = clock.nextFrame(
            RawCaptureTimestamp{nsFromSeconds(1000.4), CaptureClockSource::Monotonic,
                                kV4l2BufFlagTimestampMonotonic, 1002},
            policy, realtimeOffset, sample, 0, second);
        EXPECT_FALSE(backwards.isOk());
        EXPECT_NE(backwards.message().find("单调递增"), std::string::npos) << backwards.message();
        EXPECT_EQ(clock.counters().backwards, 1U);
        EXPECT_EQ(clock.counters().frames, 1U);
        EXPECT_EQ(second.sequence, 999U);
        EXPECT_EQ(first.captureRosNs, nsFromSeconds(1000.5) + offsetNs);
    }
    // ROS 时域回退（NTP 步进）：第二帧 offset 降 1 s，映射后时间戳倒退，拒绝。
    {
        StereoFrameClock clock;
        StereoFrameStamp first;
        StereoFrameStamp second;
        ASSERT_TRUE(clock.nextFrame(
                        RawCaptureTimestamp{nsFromSeconds(1000.5), CaptureClockSource::Monotonic,
                                            kV4l2BufFlagTimestampMonotonic, 1},
                        policy, realtimeOffset, sample, 0, first)
                        .isOk());
        TimeBaseSample decreasing = sample;
        decreasing.offsetNs = offsetNs - nsFromSeconds(1.0);
        decreasing.rosNs = nsFromSeconds(1000.6) + decreasing.offsetNs;
        const Status backwards = clock.nextFrame(
            RawCaptureTimestamp{nsFromSeconds(1000.6), CaptureClockSource::Monotonic,
                                kV4l2BufFlagTimestampMonotonic, 2},
            policy, realtimeOffset, decreasing, 0, second);
        EXPECT_FALSE(backwards.isOk());
        EXPECT_NE(backwards.message().find("ROS 时间域"), std::string::npos) << backwards.message();
        EXPECT_EQ(clock.counters().backwards, 1U);
        EXPECT_EQ(clock.counters().frames, 1U);
    }
    // 不可核实时域（REALTIME 默认拒绝）：不发布任何帧。
    {
        StereoFrameClock clock;
        StereoFrameStamp output;
        const Status status = clock.nextFrame(
            RawCaptureTimestamp{nsFromSeconds(1700000000.0), CaptureClockSource::Realtime, 0, 1}, policy,
            realtimeOffset, sample, 0, output);
        EXPECT_FALSE(status.isOk());
        EXPECT_EQ(clock.counters().frames, 0U);
        EXPECT_EQ(clock.counters().timestampErrors, 1U);
    }
    // 连续帧保持驱动时间戳间隔，且每帧只映射一次；时钟输出包含单调值/ROS 值。
    {
        StereoFrameClock clock;
        const std::vector<double> timestamps = {1000.5, 1000.5167, 1000.5333};
        std::vector<Int64> mapped;
        for (std::size_t index = 0; index < timestamps.size(); ++index) {
            StereoFrameStamp stamp;
            const Status status = clock.nextFrame(
                RawCaptureTimestamp{nsFromSeconds(timestamps[index]), CaptureClockSource::Monotonic,
                                    kV4l2BufFlagTimestampMonotonic, 1000 + index + 1},
                policy, realtimeOffset, sample, 0, stamp);
            ASSERT_TRUE(status.isOk()) << status.message();
            EXPECT_EQ(stamp.sequence, index + 1);
            EXPECT_EQ(stamp.driverSequence, 1000 + index + 1);
            EXPECT_EQ(stamp.captureMonoNs, nsFromSeconds(timestamps[index]));
            EXPECT_EQ(stamp.captureRosNs, nsFromSeconds(timestamps[index]) + offsetNs);
            // 额外不确定度 = |captureMono - 采样中点| * 1e-4（同旧公式，整数除法 1/10000）；固定采样中点为 1000.5 s。
            const Int64 expectedExtra = (stamp.captureMonoNs - nsFromSeconds(1000.5)) / 10000;
            EXPECT_EQ(stamp.captureUncertaintyNs, expectedExtra);
            EXPECT_EQ(stamp.clockEpoch, 0U);
            mapped.push_back(stamp.captureRosNs);
        }
        EXPECT_EQ(clock.counters().frames, 3U);
        EXPECT_EQ(clock.counters().backwards, 0U);
        for (std::size_t index = 1; index < timestamps.size(); ++index) {
            const Int64 expectedGap = nsFromSeconds(timestamps[index]) - nsFromSeconds(timestamps[index - 1]);
            EXPECT_EQ(mapped[index] - mapped[index - 1], expectedGap);
        }
        EXPECT_LT(mapped[0], mapped[1]);
        EXPECT_LT(mapped[1], mapped[2]);
    }
    // 未来时间戳：采集时间超前 ROS 时间基 100 ms > 50 ms 容差，拒绝。
    {
        StereoFrameClock clock;
        StereoFrameStamp output;
        const Status future = clock.nextFrame(
            RawCaptureTimestamp{nsFromSeconds(1000.6), CaptureClockSource::Monotonic,
                                kV4l2BufFlagTimestampMonotonic, 1},
            policy, realtimeOffset, sample, 0, output);
        EXPECT_FALSE(future.isOk());
        EXPECT_NE(future.message().find("未来时间戳"), std::string::npos) << future.message();
        EXPECT_EQ(clock.counters().timestampErrors, 1U);
        EXPECT_EQ(clock.counters().frames, 0U);
    }
    // 恢复模式：offset jump 计为新一代 epoch；同一 epoch 内仍要求严格递增。
    {
        StereoFrameClock clock(50'000'000, true);
        StereoFrameStamp first;
        StereoFrameStamp second;
        ASSERT_TRUE(clock.nextFrame(
                        RawCaptureTimestamp{nsFromSeconds(1000.5), CaptureClockSource::Monotonic,
                                            kV4l2BufFlagTimestampMonotonic, 1},
                        policy, realtimeOffset, sample, 0, first)
                        .isOk());
        EXPECT_EQ(first.clockEpoch, 0U);
        TimeBaseSample secondSample = sample;
        secondSample.monoNs = nsFromSeconds(1000.59);
        secondSample.rosNs = nsFromSeconds(1000.6) + offsetNs;
        secondSample.offsetNs = offsetNs;
        ASSERT_TRUE(clock.nextFrame(
                        RawCaptureTimestamp{nsFromSeconds(1000.6), CaptureClockSource::Monotonic,
                                            kV4l2BufFlagTimestampMonotonic, 2},
                        policy, realtimeOffset, secondSample, 1, second)
                        .isOk());
        EXPECT_EQ(second.clockEpoch, 1U);
        EXPECT_EQ(clock.counters().frames, 2U);
    }
}

// ---------------------------------------------------------------- 位姿-深度按观测时间配对

TimedPose makePose(Int64 stampNs, const Vec3& position, double yawRad, const Vec3& linear = Vec3::Zero(),
                   const Vec3& angular = Vec3::Zero()) {
    TimedPose pose;
    pose.stampNs = stampNs;
    pose.positionWorld = position;
    pose.orientationWorld = Quaternion{Eigen::AngleAxisd{yawRad, Vec3::UnitZ()}};
    pose.linearVelocity = linear;
    pose.angularVelocity = angular;
    return pose;
}

TEST(PoseDepthPairerTest, PairsByObservationTimeWithInterpolation) {
    PoseDepthPairingConfig config;
    config.interpolationMaxGapNs = nsFromSeconds(0.05);  // 同旧测试 A
    PoseDepthPairer pairer(config);
    const Int64 tA = nsFromSeconds(1000.0);
    const Int64 tB = tA + nsFromSeconds(0.04);
    const Int64 tCapture = tA + nsFromSeconds(0.02);
    // 位姿 A、B 的观测时刻分别 tA / tA+0.04；深度观测时刻夹在中间。
    ASSERT_TRUE(pairer.addPose(makePose(tA, Vec3{0.0, 0.0, 1.0}, 0.0, Vec3{1.0, 0.0, 0.0}, Vec3::Zero()), tA).isOk());
    ASSERT_TRUE(pairer
                    .addPose(makePose(tB, Vec3{0.4, 0.0, 1.0}, kPi / 2.0, Vec3{1.0, 2.0, 0.0}, Vec3{0.0, 0.0, 2.0}),
                             tB)
                    .isOk());
    ASSERT_TRUE(pairer.submitDepth(tCapture, tCapture).isOk());
    const std::optional<PairedCameraPose> paired = pairer.tryPair(tCapture + nsFromSeconds(0.01));
    ASSERT_TRUE(paired.has_value());
    EXPECT_EQ(paired->observationStampNs, tCapture);  // 输出时间戳 = 观测时刻，不是位姿或到达时刻
    EXPECT_EQ(paired->kind, PoseDepthPairKind::Interpolated);
    EXPECT_EQ(paired->timeGapNs, nsFromSeconds(0.02));  // 到最近一端的距离
    expectVecNear(paired->positionWorld, Vec3{0.2, 0.0, 1.0});
    expectQuaternionNear(paired->orientationWorld, Quaternion{Eigen::AngleAxisd{kPi / 4.0, Vec3::UnitZ()}});
    expectVecNear(paired->linearVelocity, Vec3{1.0, 1.0, 0.0});
    expectVecNear(paired->angularVelocity, Vec3{0.0, 0.0, 1.0});
    EXPECT_EQ(pairer.counters().pairCount, 1U);
    EXPECT_EQ(pairer.counters().interpolatedCount, 1U);
    EXPECT_EQ(pairer.counters().nearestCount, 0U);
    EXPECT_EQ(pairer.counters().pairRejectCount, 0U);
    EXPECT_FALSE(pairer.hasPendingDepth());
}

TEST(PoseDepthPairerTest, RejectsGapOverToleranceAndAcceptsBoundary) {
    PoseDepthPairer pairer;  // 默认容差 30 ms
    const Int64 tCap = nsFromSeconds(1000.0);
    // 判据 B：观测时刻相差 40 ms > 30 ms，必须拒绝，且不能用等待/年龄上限放宽。
    ASSERT_TRUE(pairer.addPose(makePose(tCap + nsFromSeconds(0.04), Vec3{0.0, 0.0, 1.0}, 0.0), tCap).isOk());
    ASSERT_TRUE(pairer.submitDepth(tCap, tCap).isOk());
    const std::optional<PairedCameraPose> rejected = pairer.tryPair(tCap);
    EXPECT_FALSE(rejected.has_value());
    EXPECT_EQ(pairer.counters().pairRejectCount, 1U);
    EXPECT_EQ(pairer.counters().pairCount, 0U);
    EXPECT_NE(pairer.lastNote().find("超出容差"), std::string::npos) << pairer.lastNote();
    EXPECT_FALSE(pairer.hasPendingDepth());

    // 恰好 30 ms：dt > tol 才拒绝，边界应接受（最近邻）。
    PoseDepthPairer boundary;
    ASSERT_TRUE(boundary.addPose(makePose(tCap + nsFromSeconds(0.03), Vec3{1.0, 2.0, 3.0}, 0.0), tCap).isOk());
    ASSERT_TRUE(boundary.submitDepth(tCap, tCap).isOk());
    const std::optional<PairedCameraPose> accepted = boundary.tryPair(tCap);
    ASSERT_TRUE(accepted.has_value());
    EXPECT_EQ(accepted->kind, PoseDepthPairKind::Nearest);
    EXPECT_EQ(accepted->timeGapNs, nsFromSeconds(0.03));
    EXPECT_EQ(accepted->observationStampNs, tCap);
    expectVecNear(accepted->positionWorld, Vec3{1.0, 2.0, 3.0});
    EXPECT_EQ(boundary.counters().pairCount, 1U);
    EXPECT_EQ(boundary.counters().nearestCount, 1U);
}

TEST(PoseDepthPairerTest, TimesOutPendingAndNeverReintroducesIt) {
    PoseDepthPairingConfig config;
    config.poseWaitNs = nsFromSeconds(0.2);  // 同旧测试 C
    PoseDepthPairer pairer(config);
    const Int64 tCap = nsFromSeconds(1000.0);
    ASSERT_TRUE(pairer.submitDepth(tCap, tCap).isOk());
    // 等待 0.6 s > pose_wait 0.2 s：pending 被淘汰并计数。
    EXPECT_FALSE(pairer.tryPair(tCap + nsFromSeconds(0.6)).has_value());
    EXPECT_EQ(pairer.counters().waitTimeoutCount, 1U);
    EXPECT_FALSE(pairer.hasPendingDepth());
    EXPECT_NE(pairer.lastNote().find("等待超时"), std::string::npos) << pairer.lastNote();
    // 迟到的、本可匹配的位姿不得把已淘汰观测重新激活。
    ASSERT_TRUE(pairer.addPose(makePose(tCap, Vec3{0.0, 0.0, 1.0}, 0.0), tCap + nsFromSeconds(0.6)).isOk());
    EXPECT_FALSE(pairer.tryPair(tCap + nsFromSeconds(0.7)).has_value());
    EXPECT_EQ(pairer.counters().pairCount, 0U);
    EXPECT_EQ(pairer.counters().waitTimeoutCount, 1U);
    // 新深度仍可重新配对（淘汰不是闭锁）。
    const Int64 tNew = tCap + nsFromSeconds(0.8);
    ASSERT_TRUE(pairer.addPose(makePose(tNew, Vec3{0.5, 0.0, 1.0}, 0.0), tNew).isOk());
    ASSERT_TRUE(pairer.submitDepth(tNew, tNew).isOk());
    const std::optional<PairedCameraPose> paired = pairer.tryPair(tNew);
    ASSERT_TRUE(paired.has_value());
    EXPECT_EQ(paired->observationStampNs, tNew);
}

TEST(PoseDepthPairerTest, RejectsFutureStampsAndInvalidInputs) {
    PoseDepthPairer pairer;
    const Int64 tCap = nsFromSeconds(1000.0);
    // 判据 future：位姿超前当前 30 s > 50 ms，必须拒绝且不能参与配对。
    ASSERT_TRUE(pairer.submitDepth(tCap, tCap).isOk());
    const Status futurePose = pairer.addPose(makePose(tCap + nsFromSeconds(30.0), Vec3::Zero(), 0.0), tCap);
    EXPECT_FALSE(futurePose.isOk());
    EXPECT_NE(futurePose.message().find("未来时间戳"), std::string::npos) << futurePose.message();
    EXPECT_EQ(pairer.counters().gatedPoseCount, 1U);
    EXPECT_FALSE(pairer.tryPair(tCap).has_value());
    EXPECT_EQ(pairer.counters().pairCount, 0U);
    // 未来深度帧同样拒绝（旧 onDepth: stamp > now + futureTol → 丢弃）。
    const Status futureDepth = pairer.submitDepth(tCap + nsFromSeconds(1.0), tCap);
    EXPECT_FALSE(futureDepth.isOk());
    EXPECT_NE(futureDepth.message().find("未来时间戳"), std::string::npos) << futureDepth.message();
    EXPECT_EQ(pairer.counters().gatedDepthCount, 1U);
    // 非正深度戳拒绝；非正/倒退/非单位位姿拒绝。
    const Status zeroDepth = pairer.submitDepth(0, tCap);
    EXPECT_FALSE(zeroDepth.isOk());
    EXPECT_EQ(pairer.counters().invalidDepthCount, 1U);
    const Status zeroPose = pairer.addPose(makePose(0, Vec3::Zero(), 0.0), tCap);
    EXPECT_FALSE(zeroPose.isOk());
    EXPECT_EQ(pairer.counters().invalidPoseCount, 1U);
    TimedPose badQuaternion = makePose(tCap, Vec3::Zero(), 0.0);
    badQuaternion.orientationWorld = Quaternion{0.0, 0.0, 0.0, 0.0};
    const Status badPose = pairer.addPose(badQuaternion, tCap);
    EXPECT_FALSE(badPose.isOk());
    EXPECT_EQ(pairer.counters().invalidPoseCount, 2U);
    ASSERT_TRUE(pairer.addPose(makePose(tCap, Vec3::Zero(), 0.0), tCap).isOk());
    const Status regression = pairer.addPose(makePose(tCap - nsFromSeconds(0.01), Vec3::Zero(), 0.0), tCap);
    EXPECT_FALSE(regression.isOk());
    EXPECT_NE(regression.message().find("时间倒退"), std::string::npos) << regression.message();
    EXPECT_EQ(pairer.counters().timeRegressionCount, 1U);
}

TEST(PoseDepthPairerTest, RejectsStaleDepthAtPairingTime) {
    PoseDepthPairingConfig config;
    config.poseWaitNs = nsFromSeconds(0.5);
    config.depthMaxAgeNs = nsFromSeconds(0.2);
    PoseDepthPairer pairer(config);
    const Int64 tCap = nsFromSeconds(1000.0);
    ASSERT_TRUE(pairer.addPose(makePose(tCap, Vec3{0.0, 0.0, 1.0}, 0.0), tCap).isOk());
    ASSERT_TRUE(pairer.submitDepth(tCap, tCap).isOk());
    // 采集时间差为 0（容差通过），但到达至今 0.3 s > depth_max_age 0.2 s：拒绝。
    const std::optional<PairedCameraPose> paired = pairer.tryPair(tCap + nsFromSeconds(0.3));
    EXPECT_FALSE(paired.has_value());
    EXPECT_EQ(pairer.counters().staleDepthCount, 1U);
    EXPECT_EQ(pairer.counters().pairCount, 0U);
    EXPECT_NE(pairer.lastNote().find("数据已太旧"), std::string::npos) << pairer.lastNote();
    EXPECT_FALSE(pairer.hasPendingDepth());
}

TEST(PoseDepthPairerTest, PoseQueueCapacityDropsOldest) {
    PoseDepthPairingConfig config;
    config.poseQueueCapacity = 2;
    PoseDepthPairer pairer(config);
    const Int64 t0 = nsFromSeconds(1000.0);
    ASSERT_TRUE(pairer.addPose(makePose(t0, Vec3{0.0, 0.0, 0.0}, 0.0), t0).isOk());
    ASSERT_TRUE(pairer.addPose(makePose(t0 + nsFromSeconds(0.01), Vec3{1.0, 0.0, 0.0}, 0.0), t0 + nsFromSeconds(0.01)).isOk());
    ASSERT_TRUE(pairer.addPose(makePose(t0 + nsFromSeconds(0.02), Vec3{2.0, 0.0, 0.0}, 0.0), t0 + nsFromSeconds(0.02)).isOk());
    EXPECT_EQ(pairer.bufferedPoses(), 2U);
    EXPECT_EQ(pairer.counters().poseDropCount, 1U);    // 最旧位姿被丢弃，新观测只能配到保留的最新生效位姿。
    const Int64 tCapture = t0 + nsFromSeconds(0.03);
    ASSERT_TRUE(pairer.submitDepth(tCapture, tCapture).isOk());
    const std::optional<PairedCameraPose> paired = pairer.tryPair(tCapture);
    ASSERT_TRUE(paired.has_value());
    EXPECT_EQ(paired->observationStampNs, tCapture);
    expectVecNear(paired->positionWorld, Vec3{2.0, 0.0, 0.0});
    EXPECT_EQ(paired->kind, PoseDepthPairKind::Nearest);
    EXPECT_EQ(pairer.counters().pairCount, 1U);
}

// ---------------------------------------------------------------- 图像帧契约 / OpenVINS 门

TEST(CameraFrameTest, ConvertsBetweenImageAndCameraFrameWithoutCopyingPixels) {
    ImageFrame image = makeTestImageFrame(640, 480, PixelEncoding::Mono8, nsFromSeconds(2.0));
    const auto* originalData = image.data.get();
    const std::vector<std::uint8_t> originalBytes = *image.data;
    CameraFrame camera;
    const Status toCamera = makeCameraFrame(image, CameraId::Left, "cam0_rect", camera, nsFromSeconds(100.0));
    ASSERT_TRUE(toCamera.isOk()) << toCamera.message();
    EXPECT_EQ(camera.data.get(), originalData);  // 共享不可变缓冲，不拷贝像素
    EXPECT_EQ(camera.header.sampleTime.nanoseconds(), nsFromSeconds(2.0));
    EXPECT_EQ(camera.header.sequence, image.header.sequence);
    EXPECT_EQ(camera.cameraId, CameraId::Left);
    EXPECT_EQ(camera.frameId, "cam0_rect");
    ASSERT_TRUE(camera.sourceStampNs.has_value());
    EXPECT_EQ(*camera.sourceStampNs, nsFromSeconds(100.0));
    EXPECT_EQ(camera.width, 640U);
    EXPECT_EQ(camera.height, 480U);
    EXPECT_EQ(camera.stride, 640U);
    EXPECT_EQ(camera.encoding, PixelEncoding::Mono8);
    EXPECT_TRUE(camera.isValid());
    EXPECT_EQ(*image.data, originalBytes);

    ImageFrame roundtrip;
    const Status toImage = makeImageFrame(camera, roundtrip);
    ASSERT_TRUE(toImage.isOk()) << toImage.message();
    EXPECT_EQ(roundtrip.data.get(), originalData);
    EXPECT_EQ(roundtrip.header.sampleTime.nanoseconds(), nsFromSeconds(2.0));
    EXPECT_EQ(roundtrip.width, image.width);
    EXPECT_EQ(roundtrip.height, image.height);
    EXPECT_EQ(roundtrip.encoding, image.encoding);
    EXPECT_EQ(*roundtrip.data, originalBytes);
}

TEST(CameraFrameTest, RejectsInvalidFramesAndBlankFrameIds) {
    const ImageFrame valid = makeTestImageFrame(64, 48, PixelEncoding::Mono8, nsFromSeconds(1.0));
    CameraFrame output;
    output.cameraId = CameraId::Down;
    output.frameId = "keep";

    Status status = makeCameraFrame(valid, CameraId::Front, "   ", output);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("frameId"), std::string::npos) << status.message();
    EXPECT_EQ(output.frameId, "keep");  // 失败不得改输出

    status = makeCameraFrame(valid, static_cast<CameraId>(99), "front_rect", output);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("cameraId"), std::string::npos);

    ImageFrame badHeader = valid;
    badHeader.header.valid = false;
    EXPECT_FALSE(makeCameraFrame(badHeader, CameraId::Front, "front_rect", output).isOk());
    ImageFrame badStride = valid;
    badStride.stride = valid.width - 1;
    EXPECT_FALSE(makeCameraFrame(badStride, CameraId::Front, "front_rect", output).isOk());
    ImageFrame shortData = valid;
    shortData.data = std::make_shared<std::vector<std::uint8_t>>(valid.data->size() - 1, 0);
    EXPECT_FALSE(makeCameraFrame(shortData, CameraId::Front, "front_rect", output).isOk());
    ImageFrame nullData = valid;
    nullData.data.reset();
    EXPECT_FALSE(makeCameraFrame(nullData, CameraId::Front, "front_rect", output).isOk());

    CameraFrame invalidCamera;
    ImageFrame invalidOutput;
    EXPECT_FALSE(makeImageFrame(invalidCamera, invalidOutput).isOk());
    CameraFrame noFrameId = makeCamFrame(64, 48, CameraId::Front, "front_rect", nsFromSeconds(1.0));
    noFrameId.frameId.clear();
    EXPECT_FALSE(noFrameId.isValid());
    ImageFrame imageOutput;
    EXPECT_FALSE(makeImageFrame(noFrameId, imageOutput).isOk());
}

TEST(CameraFrameTest, MarksStereoPairWithSharedStampAndDistinctIdentity) {
    const Int64 sampleTime = nsFromSeconds(10.0);
    const ImageFrame image = makeTestImageFrame(640, 480, PixelEncoding::Mono8, sampleTime);
    CameraFrame left;
    CameraFrame right;
    ASSERT_TRUE(makeCameraFrame(image, CameraId::Left, "cam0_rect", left, nsFromSeconds(20.0)).isOk());
    ASSERT_TRUE(makeCameraFrame(image, CameraId::Right, "cam1_rect", right, nsFromSeconds(20.0)).isOk());
    EXPECT_EQ(left.header.sampleTime.nanoseconds(), right.header.sampleTime.nanoseconds());
    EXPECT_EQ(left.sourceStampNs, right.sourceStampNs);
    EXPECT_EQ(left.data.get(), right.data.get());  // 同一次拼接取帧共享的不可变数据/同一时间戳
    EXPECT_EQ(left.cameraId, CameraId::Left);
    EXPECT_EQ(right.cameraId, CameraId::Right);
    EXPECT_NE(left.frameId, right.frameId);
    // StereoFrameStamp 只有一个 captureRosNs：左右目共享，不存在每目独立时间字段。
    StereoFrameStamp stamp;
    stamp.captureRosNs = nsFromSeconds(20.0);
    left.header.sampleTime = RuntimeTime::fromNanoseconds(stamp.captureRosNs);
    right.header.sampleTime = RuntimeTime::fromNanoseconds(stamp.captureRosNs);
    EXPECT_EQ(left.header.sampleTime.nanoseconds(), right.header.sampleTime.nanoseconds());
}

TEST(CameraFrameTest, OpenVinsGateEnforcesContractAndStrictlyIncreasingStamps) {
    OpenVinsImageGate gate;  // 默认 640x480 Mono8 cam0_rect Left
    const Int64 t1 = nsFromSeconds(1.0);
    const Int64 t2 = nsFromSeconds(1.033);
    CameraFrame good = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", t1);
    Int64 accepted = 0;
    ASSERT_TRUE(gate.accept(good, &accepted).isOk());
    EXPECT_EQ(accepted, t1);
    ASSERT_TRUE(gate.lastAcceptedStampNs().has_value());
    EXPECT_EQ(*gate.lastAcceptedStampNs(), t1);

    // 重复时间戳、回退都拒绝，且不推进 lastAccepted。
    CameraFrame sameStamp = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", t1);
    Status status = gate.accept(sameStamp);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("non-monotonic"), std::string::npos) << status.message();
    CameraFrame earlier = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", nsFromSeconds(0.9));
    EXPECT_FALSE(gate.accept(earlier).isOk());
    EXPECT_EQ(*gate.lastAcceptedStampNs(), t1);

    // 契约违规：尺寸、编码、光学帧、相机 ID、非正时间戳。
    CameraFrame wrongSize = makeCamFrame(1280, 720, CameraId::Left, "cam0_rect", t2);
    status = gate.accept(wrongSize);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("640x480"), std::string::npos) << status.message();
    CameraFrame wrongEncoding = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", t2, PixelEncoding::Rgb8);
    status = gate.accept(wrongEncoding);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("Mono8"), std::string::npos) << status.message();
    CameraFrame wrongFrame = makeCamFrame(640, 480, CameraId::Left, "front_rect", t2);
    status = gate.accept(wrongFrame);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("optical frame"), std::string::npos) << status.message();
    CameraFrame wrongCamera = makeCamFrame(640, 480, CameraId::Front, "cam0_rect", t2);
    status = gate.accept(wrongCamera);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("cameraId"), std::string::npos) << status.message();
    CameraFrame zeroStamp = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", 0);
    status = gate.accept(zeroStamp);
    EXPECT_FALSE(status.isOk());
    EXPECT_NE(status.message().find("positive sampleTime"), std::string::npos) << status.message();
    EXPECT_EQ(*gate.lastAcceptedStampNs(), t1);

    // 合法递增帧接受；reset 后可重新开始。
    CameraFrame next = makeCamFrame(640, 480, CameraId::Left, "cam0_rect", t2);
    ASSERT_TRUE(gate.accept(next, &accepted).isOk());
    EXPECT_EQ(accepted, t2);
    gate.reset();
    EXPECT_FALSE(gate.lastAcceptedStampNs().has_value());
    ASSERT_TRUE(gate.accept(good).isOk());
    OpenVinsImageContract invalidContract{0, 480, "cam0_rect", CameraId::Left, true};
    EXPECT_THROW((void)OpenVinsImageGate(invalidContract), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds
