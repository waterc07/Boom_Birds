// B3 前视几何/雷达七点/板阵/外观描述子单测（GTest + OpenCV，无 ROS、无设备、无推理模型）。
// 旧实现数值基准：flight/test/{test_rmuc2027_plates.py,test_rmuc2027_radar.py,
// test_rmuc2027_radar_scene.py,test_rmuc2027_attack.py,test_rmuc2027_live_review.py} 与旧 Python 脚本输出；
// 本文件只做离线合成输入/数值向量，不声称真实标定、实拍检测率或飞行验收。

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(BB_BUILD_VISION) && BB_BUILD_VISION
#define BB_FRONT_TEST_OPENCV 1
#elif !defined(BB_BUILD_VISION) && __has_include(<opencv2/imgproc.hpp>)
#define BB_FRONT_TEST_OPENCV 1
#else
#define BB_FRONT_TEST_OPENCV 0
#endif

#if BB_FRONT_TEST_OPENCV
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/front/FrontVision.hpp"
#endif

#include "perception/vision/ImageFrame.hpp"

namespace boomBirds {
namespace {

#if BB_FRONT_TEST_OPENCV

using front::ArmorDetection;
using front::ArmorFix;
using front::ArmorKind;
using front::ArmorPlate;
using front::ArmorStationLayout;
using front::ArmorTagSpec;
using front::BoardPoseSolution;
using front::FrontCameraModel;
using front::RadarBoard;
using front::RadarDetector;
using front::RadarObservation;
using front::RadarSurveySource;
using front::RigidPose;
using front::TagCornerDetection;
using front::Team;

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kRadarJson = R"JSON({
  "design": "BB-R7-1120-v1",
  "blue": {"source": "simulation", "platform_center_m": [15.005, 0.0, 2.4], "face_center_m": [14.58, 0.0, 3.7], "inward_deg": 180.0},
  "red": {"source": "simulation", "platform_center_m": [-15.005, 0.0, 2.4], "face_center_m": [-14.58, 0.0, 3.7], "inward_deg": 0.0}
})JSON";

FrontCameraModel legacyFrontCamera() {
    return FrontCameraModel{365.323744, 365.323744, 325.498234, 243.068563, 640, 480};
}

FrontCameraModel legacyDownCamera() {
    return FrontCameraModel{400.0, 400.0, 320.0, 240.0, 640, 480};
}

ImageFrame makeMonoFrame(const cv::Mat& gray, std::uint32_t extraStride = 0) {
    ImageFrame frame;
    frame.header.valid = true;
    frame.header.sampleTime = RuntimeTime::fromNanoseconds(1000000);
    frame.width = static_cast<std::uint32_t>(gray.cols);
    frame.height = static_cast<std::uint32_t>(gray.rows);
    frame.stride = static_cast<std::uint32_t>(gray.cols) + extraStride;
    frame.encoding = PixelEncoding::Mono8;
    auto data = std::make_shared<std::vector<std::uint8_t>>(
        static_cast<std::size_t>(frame.stride) * static_cast<std::size_t>(frame.height), 0xA5U);
    for (int row = 0; row < gray.rows; ++row) {
        std::memcpy(data->data() + static_cast<std::size_t>(row) * frame.stride, gray.ptr<std::uint8_t>(row),
                    static_cast<std::size_t>(gray.cols));
    }
    frame.data = data;
    return frame;
}

ImageFrame makeColorFrame(const cv::Mat& gray, PixelEncoding encoding, std::uint32_t extraStride = 0) {
    cv::Mat color;
    cv::cvtColor(gray, color, encoding == PixelEncoding::Rgb8 ? cv::COLOR_GRAY2RGB : cv::COLOR_GRAY2BGR);
    ImageFrame frame;
    frame.header.valid = true;
    frame.header.sampleTime = RuntimeTime::fromNanoseconds(1000000);
    frame.width = static_cast<std::uint32_t>(color.cols);
    frame.height = static_cast<std::uint32_t>(color.rows);
    frame.stride = static_cast<std::uint32_t>(color.cols * 3) + extraStride;
    frame.encoding = encoding;
    auto data = std::make_shared<std::vector<std::uint8_t>>(
        static_cast<std::size_t>(frame.stride) * static_cast<std::size_t>(frame.height), 0x5AU);
    for (int row = 0; row < color.rows; ++row) {
        std::memcpy(data->data() + static_cast<std::size_t>(row) * frame.stride, color.ptr<std::uint8_t>(row),
                    static_cast<std::size_t>(color.cols * 3));
    }
    frame.data = data;
    return frame;
}

void expectVec2Near(const Vec2& actual, double x, double y, double tolerance) {
    EXPECT_NEAR(actual.x(), x, tolerance);
    EXPECT_NEAR(actual.y(), y, tolerance);
}

void expectVec3Near(const Vec3& actual, const Vec3& expected, double tolerance) {
    EXPECT_NEAR(actual.x(), expected.x(), tolerance);
    EXPECT_NEAR(actual.y(), expected.y(), tolerance);
    EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

// 旧 test_rmuc2027_radar.py 的合成场景：p=板心+8*normal，整像素掩膜，仅给检测端 pitch/roll=0。
cv::Mat makeRadarScene(const RadarBoard& board, RigidPose& pose, double& yawRad) {
    yawRad = std::atan2(-board.normal.y(), -board.normal.x());
    pose = RigidPose{board.centerM + 8.0 * board.normal, yawRad, 0.0, 0.0};
    cv::Mat gray(480, 640, CV_8UC1, cv::Scalar(16));
    for (int row = 0; row < 480; ++row) {
        const double y = (242.568563 - static_cast<double>(row)) * 8.0 / 365.323744;
        for (int column = 0; column < 640; ++column) {
            const double x = (static_cast<double>(column) - 325.0) * 8.0 / 365.323744;
            bool panel = false;
            for (const double center : {-1.0, 1.0}) {
                if (std::abs(x - center) < 1.120 / 2.0 && std::abs(y) < 0.320 / 2.0) {
                    panel = true;
                }
            }
            if (panel) {
                gray.at<std::uint8_t>(row, column) = 128;
            }
            for (const auto& dot : front::kRadarDots) {
                const double dx = x - dot[0];
                const double dy = y - dot[1];
                if (dx * dx + dy * dy <= 0.09 * 0.09) {
                    gray.at<std::uint8_t>(row, column) = 3;
                }
            }
        }
    }
    return gray;
}

RigidPose mirrorPose(const RigidPose& pose) {
    RigidPose result = pose;
    result.positionM.x() = -result.positionM.x();
    result.positionM.y() = -result.positionM.y();
    result.yawRad = std::remainder(result.yawRad + kPi, 2.0 * kPi);
    return result;
}

std::array<Vec2, 4> legacyPlateProject(double xM, double sizeM) {
    const double scale = 400.0 / 0.20;
    const std::array<std::array<double, 2>, 4> signs = {{{{ -1.0, 1.0 }}, {{ 1.0, 1.0 }}, {{ 1.0, -1.0 }}, {{ -1.0, -1.0 }}}};
    std::array<Vec2, 4> result{};
    for (std::size_t index = 0; index < result.size(); ++index) {
        const double px = xM + signs[index][0] * sizeM * 0.5;
        const double py = -signs[index][1] * sizeM * 0.5;
        result[index] = Vec2{320.0 + px * scale, 240.0 + py * scale};
    }
    return result;
}

// ---------------------------------------------------------------------------
// 1. 27UC A12 四机位板阵几何/队伍镜像/角点
// ---------------------------------------------------------------------------
TEST(FrontVisionTest, ArmorArrayIdsAndTeamLayoutMatchLegacy) {
    for (int station = 1; station <= 4; ++station) {
        const auto ids = front::boardIds(station);
        for (int index = 0; index < 8; ++index) {
            EXPECT_EQ(ids[static_cast<std::size_t>(index)], 100 + 10 * (station - 1) + index);
        }
    }
    EXPECT_THROW((void)front::boardIds(0), std::invalid_argument);
    EXPECT_THROW((void)front::boardIds(5), std::invalid_argument);

    const auto blue = front::layout(Team::Blue);
    const auto red = front::layout(Team::Red);
    ASSERT_EQ(blue.size(), 4U);
    ASSERT_EQ(red.size(), 4U);
    // 数值来自旧 plates.layout()（Python 脚本输出）。
    const std::array<Vec3, 4> blueCenters = {
        Vec3{0.898025661574556, 1.0253048821881345, 1.812},
        Vec3{1.0253048821881345, 0.898025661574556, 1.812},
        Vec3{1.0394470178118655, 1.166726238425444, 1.812},
        Vec3{1.166726238425444, 1.0394470178118655, 1.812}};
    const std::array<double, 4> blueYaws = {135.0, -45.0, 135.0, -45.0};
    const std::array<double, 4> redYaws = {-45.0, 135.0, -45.0, 135.0};
    for (std::size_t index = 0; index < 4; ++index) {
        EXPECT_EQ(blue[index].station, static_cast<int>(index) + 1);
        expectVec3Near(blue[index].centerM, blueCenters[index], 1.0e-12);
        EXPECT_NEAR(blue[index].yawRad, blueYaws[index] * kPi / 180.0, 1.0e-12);
        EXPECT_NEAR(red[index].yawRad, redYaws[index] * kPi / 180.0, 1.0e-12);
        EXPECT_NEAR(red[index].centerM.x(), -blue[index].centerM.x(), 1.0e-12);
        EXPECT_NEAR(red[index].centerM.y(), -blue[index].centerM.y(), 1.0e-12);
        EXPECT_NEAR(red[index].centerM.z(), blue[index].centerM.z(), 1.0e-12);
    }
}

TEST(FrontVisionTest, ArmorTagCornersSurfaceAndCoversMatchLegacy) {
    const std::optional<ArmorTagSpec> tag100 = front::tagSpec(100);
    const std::optional<ArmorTagSpec> tag101 = front::tagSpec(101);
    const std::optional<ArmorTagSpec> tag137 = front::tagSpec(137);
    ASSERT_TRUE(tag100.has_value());
    ASSERT_TRUE(tag101.has_value());
    ASSERT_TRUE(tag137.has_value());
    EXPECT_FALSE(front::tagSpec(99).has_value());
    EXPECT_FALSE(front::tagSpec(108).has_value());
    EXPECT_FALSE(front::tagSpec(138).has_value());

    const auto corners100 = front::tagCorners(*tag100);
    // 旧 plates.tagCorners(TAGS[100]) 输出。
    const std::array<Vec3, 4> expected100 = {
        Vec3{-0.017, 0.022, 0.0}, Vec3{0.027, 0.022, 0.0},
        Vec3{0.027, -0.022, 0.0}, Vec3{-0.017, -0.022, 0.0}};
    for (std::size_t index = 0; index < 4; ++index) {
        expectVec3Near(corners100[index], expected100[index], 1.0e-12);
    }
    const auto corners101 = front::tagCorners(*tag101);
    expectVec3Near(corners101[0], Vec3{-0.035, 0.005, 0.0}, 1.0e-12);
    expectVec3Near(corners101[2], Vec3{-0.025, -0.005, 0.0}, 1.0e-12);
    const auto corners137 = front::tagCorners(*tag137);
    expectVec3Near(corners137[0], Vec3{0.031, -0.042, 0.0}, 1.0e-12);
    expectVec3Near(corners137[1], Vec3{0.055, -0.042, 0.0}, 1.0e-12);

    const auto surfaceBlue = front::surfaceCorners(Team::Blue);
    const std::array<Vec3, 4> expectedSurface = {
        Vec3{0.7728677613045372, 1.0175267075950825, 1.812},
        Vec3{1.0472251924049176, 1.291884138695463, 1.812},
        Vec3{1.291884138695463, 1.0472251924049176, 1.812},
        Vec3{1.0175267075950825, 0.7728677613045372, 1.812}};
    for (std::size_t index = 0; index < 4; ++index) {
        expectVec3Near(surfaceBlue[index], expectedSurface[index], 1.0e-12);
    }
    const auto worldTag = front::worldTagCorners(Team::Blue, 1, 100);
    const auto layoutBlue = front::layout(Team::Blue);
    for (std::size_t index = 0; index < 4; ++index) {
        const Vec3 expected = layoutBlue[0].centerM + front::armorBasis(Team::Blue) * corners100[index];
        expectVec3Near(worldTag[index], expected, 1.0e-12);
    }
    // 旧 setTeam('red') 后的红方镜像几何：面四角与 P01/码 100 世界角点。
    const auto surfaceRed = front::surfaceCorners(Team::Red);
    for (std::size_t index = 0; index < 4; ++index) {
        expectVec3Near(surfaceRed[index], Vec3{-expectedSurface[index].x(), -expectedSurface[index].y(),
                                               expectedSurface[index].z()}, 1.0e-12);
    }
    const auto redTag = front::worldTagCorners(Team::Red, 1, 100);
    const std::array<Vec3, 4> expectedRedTag = {
        Vec3{-0.8704484971082806, -1.0288404160940672, 1.812},
        Vec3{-0.9015611954804887, -1.0599531144662753, 1.812},
        Vec3{-0.9326738938526968, -1.0288404160940672, 1.812},
        Vec3{-0.9015611954804887, -0.9977277177218592, 1.812}};
    for (std::size_t index = 0; index < 4; ++index) {
        expectVec3Near(redTag[index], expectedRedTag[index], 1.0e-12);
    }
    EXPECT_TRUE(front::coversBoard(Vec3{0.100, 0.090, 0.0}));
    EXPECT_TRUE(front::coversBoard(Vec3{-0.100, -0.090, 0.0}));
    EXPECT_TRUE(front::coversBoard(Vec3{0.194, 0.173, 0.0}));
    EXPECT_FALSE(front::coversBoard(Vec3{0.0, 0.0, 0.0}));       // 板间空隙
    EXPECT_FALSE(front::coversBoard(Vec3{0.100, 0.0, 0.0}));     // 左右板之间
    EXPECT_FALSE(front::coversBoard(Vec3{0.25, 0.09, 0.0}));
    EXPECT_THROW((void)front::worldTagCorners(Team::Blue, 1, 110), std::invalid_argument);
}

TEST(FrontVisionTest, ArmorPlateGeometryAndLocalizeMatchLegacy) {
    // 旧 test_rmuc2027_attack.py：红方基地板中心 + 合成投影框 -> 粗定位应回到板心。
    const auto redBase = front::armorPlates(ArmorKind::Base, Team::Red);
    ASSERT_EQ(redBase.size(), 1U);
    expectVec3Near(redBase[0].centerM, Vec3{-11.46024, 0.00005, 1.07081}, 1.0e-12);
    expectVec3Near(redBase[0].halfM, Vec3{0.00735, 0.0705, 0.0625}, 1.0e-12);
    EXPECT_NEAR(redBase[0].normal.norm(), 1.0, 1.0e-12);
    const auto blueBase = front::armorPlates(ArmorKind::Base, Team::Blue);
    ASSERT_EQ(blueBase.size(), 1U);
    expectVec3Near(blueBase[0].centerM, Vec3{11.45864, 0.0, 1.07081}, 1.0e-12);
    const auto outpost = front::armorPlates(ArmorKind::Outpost, Team::Blue, 0.0);
    ASSERT_EQ(outpost.size(), 3U);
    for (const ArmorPlate& plate : outpost) {
        EXPECT_NEAR(plate.normal.norm(), 1.0, 1.0e-12);
        EXPECT_NEAR(plate.axes.col(0).dot(plate.axes.col(1)), 0.0, 1.0e-12);
    }

    const FrontCameraModel camera = legacyFrontCamera();
    const RigidPose pose{Vec3{-10.55, -0.12, 1.39}, 2.96, 0.0, 0.0};
    const Vec3 lever{0.0560841269, 0.0333287127, 0.0191185648};
    const ArmorDetection detection{ArmorKind::Base, Team::Red, 290.3702258045211, 361.9524885915109,
                                   59.23847674328088, 49.3653972860674, 0.9};
    const std::optional<ArmorFix> fix = front::localizeArmor(detection, pose, lever, ArmorKind::Base, Team::Red, 4.2, camera);
    ASSERT_TRUE(fix.has_value());
    expectVec3Near(fix->centerM, Vec3{-11.46024, 0.00005, 1.07081}, 1.0e-6);
    EXPECT_NEAR(fix->rangeM, 0.9250501466720364, 1.0e-9);
    EXPECT_NEAR(fix->score, 0.9, 1.0e-12);
    EXPECT_NEAR(fix->stamp, 4.2, 1.0e-12);
    EXPECT_EQ(fix->label, "红方基地中央板 · 1 号板");
    // 错误队伍/类别/零宽框/超范围均拒绝（旧测试反例）。
    EXPECT_FALSE(front::localizeArmor(detection, pose, lever, ArmorKind::Base, Team::Blue, 4.2, camera).has_value());
    EXPECT_FALSE(front::localizeArmor(detection, pose, lever, ArmorKind::Outpost, Team::Red, 4.2, camera).has_value());
    ArmorDetection zeroWidth = detection;
    zeroWidth.widthPx = 0.0;
    EXPECT_FALSE(front::localizeArmor(zeroWidth, pose, lever, ArmorKind::Base, Team::Red, 4.2, camera).has_value());
    ArmorDetection farBox = detection;
    farBox.yPx = 0.0;
    farBox.heightPx = 2.0;
    EXPECT_FALSE(front::localizeArmor(farBox, pose, lever, ArmorKind::Base, Team::Red, 4.2, camera).has_value());
    FrontCameraModel badCamera = camera;
    badCamera.fx = 0.0;
    EXPECT_THROW((void)front::localizeArmor(detection, pose, lever, ArmorKind::Base, Team::Red, 4.2, badCamera),
                 std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 2. 前视投影/边缘约束 Jacobian（旧 edge_fit.project/tiltJacobian 数值）
// ---------------------------------------------------------------------------
TEST(FrontVisionTest, EdgeProjectionAndTiltJacobianMatchLegacyVectors) {
    const FrontCameraModel camera = legacyFrontCamera();
    const RigidPose pose{Vec3{1.0, -0.5, 1.8}, 30.0 * kPi / 180.0, 3.0 * kPi / 180.0, -4.0 * kPi / 180.0};
    const std::array<Vec3, 3> world = {Vec3{3.0, 0.5, 1.9}, Vec3{4.2, -0.3, 2.1}, Vec3{2.5, 1.2, 1.6}};
    const std::array<Vec3, 3> direction = {Vec3{0.0, 1.0, 0.0}, Vec3{0.6, 0.8, 0.0}, Vec3{0.0, 0.0, 1.0}};
    const Vec3 lever{0.071, 0.0, 0.0144};
    // 旧 Python ef.project + ef.tiltJacobian 输出（见 README §测试数值）。
    const std::array<Vec2, 3> expectedUv = {Vec2{350.7433673383882, 210.41719653504148},
                                            Vec2{516.6180434448909, 199.07749160900954},
                                            Vec2{198.22623432018509, 252.01269494194233}};
    const std::array<Vec2, 3> expectedNormal = {Vec2{0.046668188197961334, -0.9989104465417906},
                                               Vec2{-0.04044329620004545, -0.9991818351994173},
                                               Vec2{0.9986667009481137, 0.051621898622685534}};
    const std::array<std::array<double, 4>, 3> expectedJac = {{{{7.848966334129372, 0.0, -170.24398697990483, -7.848966334129372}},
                                                             {{12.57717711195465, -9.432882833965987, -131.08585650908543, -32.70066049108209}},
                                                             {{-140.229095556573, 121.27208953523332, 0.0, 420.297596749024}}}};
    const std::array<double, 3> expectedDepth = {2.152758263886785, 2.780645514016642, 2.0855601148903204};
    const std::array<double, 3> expectedNorm = {152.3183741580587, 114.25630086206606, 174.510216115375};
    const std::array<std::array<double, 2>, 3> expectedTiltExtra = {{{{380.6729690461225, 23.579804974716712}},
                                                                    {{378.2370814957394, 192.8190999454224}},
                                                                    {{12.161182866818217, 12.983170531429256}}}};
    for (std::size_t index = 0; index < 3; ++index) {
        const front::FrontEdgeProjection projection =
            front::projectEdgeSample(camera, pose, world[index], direction[index], lever);
        expectVec2Near(projection.pixel, expectedUv[index].x(), expectedUv[index].y(), 1.0e-8);
        expectVec2Near(projection.normal, expectedNormal[index].x(), expectedNormal[index].y(), 1.0e-12);
        for (int column = 0; column < 4; ++column) {
            EXPECT_NEAR(projection.jacobian(0, column), expectedJac[index][static_cast<std::size_t>(column)], 1.0e-8);
        }
        EXPECT_NEAR(projection.depthM, expectedDepth[index], 1.0e-12);
        EXPECT_NEAR(projection.tangentNorm, expectedNorm[index], 1.0e-9);
        const auto tilted = front::tiltJacobian(world[index], projection.jacobian, pose);
        EXPECT_NEAR(tilted(0, 4), expectedTiltExtra[index][0], 1.0e-8);
        EXPECT_NEAR(tilted(0, 5), expectedTiltExtra[index][1], 1.0e-8);
    }
    // 显式相机标定校验：非法相机拒绝。
    FrontCameraModel badCamera = camera;
    badCamera.cx = 640.0;
    EXPECT_THROW((void)front::projectEdgeSample(badCamera, pose, world[0], direction[0], lever), std::invalid_argument);
    // 背向点：projectWorldPoint 拒绝，projectEdgeSample 保留旧 max(depth,.05) 截断。
    const RigidPose identity{};
    EXPECT_FALSE(front::projectWorldPoint(camera, identity, Vec3{-1.0, 0.0, 0.0}, Vec3::Zero()).has_value());
    const auto frontPoint = front::projectWorldPoint(camera, identity, Vec3{2.0, 0.5, -0.2}, Vec3::Zero());
    ASSERT_TRUE(frontPoint.has_value());
    expectVec2Near(frontPoint->pixel, camera.cx - camera.fx * 0.25, camera.cy + camera.fy * 0.10, 1.0e-12);
    // 反投影：像素 -> 单位视线，再按 x 归一化应还原 body 方向。
    const Vec3 ray = front::bodyRayFromPixel(camera, frontPoint->pixel);
    EXPECT_NEAR(ray.norm(), 1.0, 1.0e-12);
    EXPECT_NEAR(ray.y() / ray.x(), frontPoint->bodyM.y() / frontPoint->bodyM.x(), 1.0e-12);
    EXPECT_NEAR(ray.z() / ray.x(), frontPoint->bodyM.z() / frontPoint->bodyM.x(), 1.0e-12);
    FrontCameraModel badForRay = camera;
    badForRay.fy = -1.0;
    EXPECT_THROW((void)front::bodyRayFromPixel(badForRay, frontPoint->pixel), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 3. 雷达板几何/JSON 校验/七点检测/位姿
// ---------------------------------------------------------------------------
TEST(FrontVisionTest, RadarBoardConstantsAndSurveyValidationMatchLegacy) {
    EXPECT_EQ(std::string(front::kRadarBoardDesign), "BB-R7-1120-v1");
    EXPECT_NEAR(front::kRadarPanelSizeUM, 1.120, 1.0e-15);
    EXPECT_NEAR(front::kRadarPanelSizeVM, 0.320, 1.0e-15);
    EXPECT_NEAR(front::kRadarCornerM, 0.012, 1.0e-15);
    EXPECT_NEAR(front::kRadarDotRadiusM, 0.090, 1.0e-15);
    ASSERT_EQ(front::kRadarDots.size(), 7U);
    // 左四右三；横向跨度 2.8 m；圆斑面积 7*pi*r^2。
    EXPECT_NEAR(front::kRadarDots[0][0], -1.400, 1.0e-15);
    EXPECT_NEAR(front::kRadarDots[6][0], 1.400, 1.0e-15);
    EXPECT_NEAR(front::kRadarDots[6][0] - front::kRadarDots[0][0], 2.8, 1.0e-12);
    EXPECT_NEAR(7.0 * kPi * front::kRadarDotRadiusM * front::kRadarDotRadiusM, 0.178132, 1.0e-5);
    int leftDots = 0;
    for (const auto& dot : front::kRadarDots) {
        leftDots += dot[0] < 0.0 ? 1 : 0;
    }
    EXPECT_EQ(leftDots, 4);

    const RadarBoard blue = front::loadRadarBoardFromJson(kRadarJson, Team::Blue);
    const RadarBoard red = front::loadRadarBoardFromJson(kRadarJson, Team::Red);
    expectVec3Near(blue.centerM, Vec3{14.58, 0.0, 3.7}, 1.0e-12);
    expectVec3Near(blue.normal, Vec3{-1.0, 0.0, 0.0}, 1.0e-12);
    expectVec3Near(blue.right, Vec3{0.0, -1.0, 0.0}, 1.0e-12);
    EXPECT_NEAR(blue.deckZM, 2.4, 1.0e-12);
    EXPECT_EQ(blue.source, RadarSurveySource::Simulation);
    expectVec3Near(red.centerM, Vec3{-14.58, 0.0, 3.7}, 1.0e-12);
    expectVec3Near(red.normal, Vec3{1.0, 0.0, 0.0}, 1.0e-12);
    expectVec3Near(red.right, Vec3{0.0, 1.0, 0.0}, 1.0e-12);
    const auto dots = blue.worldDots();
    expectVec3Near(dots[0], blue.centerM + front::kRadarDots[0][0] * blue.right + front::kRadarDots[0][1] * Vec3::UnitZ(),
                   1.0e-12);
    expectVec3Near(dots[6], blue.centerM + front::kRadarDots[6][0] * blue.right + front::kRadarDots[6][1] * Vec3::UnitZ(),
                   1.0e-12);

    EXPECT_THROW((void)front::loadRadarBoardFromJson(kRadarJson, Team::Blue, true), std::invalid_argument);
    // 双板布局：两板中心 U=±1，板宽 1.12 m，间隙 2*1 - 1.12 = 0.88 m；旧 radar_scene 面积恒等式。
    EXPECT_NEAR(2.0 * front::kRadarPanelCenterU - front::kRadarPanelSizeUM, 0.88, 1.0e-12);
    const double expectedPaperInkArea = 2.0 * (front::kRadarPanelSizeUM * front::kRadarPanelSizeVM -
        (4.0 - kPi) * front::kRadarCornerM * front::kRadarCornerM);
    EXPECT_NEAR(expectedPaperInkArea, 0.716552778684234, 1.0e-6);
    // requireSurvey=true 必须命中 surveyed 来源；替换 source 后应通过。
    std::string surveyed = kRadarJson;
    std::size_t position = 0;
    while ((position = surveyed.find("simulation", position)) != std::string::npos) {
        surveyed.replace(position, std::string("simulation").size(), "surveyed");
        position += std::string("surveyed").size();
    }
    const RadarBoard surveyedBoard = front::loadRadarBoardFromJson(surveyed, Team::Blue, true);
    EXPECT_EQ(surveyedBoard.source, RadarSurveySource::Surveyed);
    expectVec3Near(surveyedBoard.centerM, Vec3{14.58, 0.0, 3.7}, 1.0e-12);
    // 旧 test_survey 的非法修改：缺 inward_deg、高度/朝向/面中心/design/队别错误。
    EXPECT_THROW((void)front::loadRadarBoardFromJson(R"({"design":"BB-R7-1120-v1","blue":{"source":"simulation","platform_center_m":[15.005,0,2.4],"face_center_m":[14.58,0,3.7]}})", Team::Blue),
                 std::invalid_argument);
    EXPECT_THROW((void)front::loadRadarBoardFromJson(R"({"design":"bad","blue":{"source":"surveyed","platform_center_m":[15.005,0,2.4],"face_center_m":[14.58,0,3.7],"inward_deg":180}})", Team::Blue),
                 std::invalid_argument);
    EXPECT_THROW((void)front::loadRadarBoardFromJson(R"({"design":"BB-R7-1120-v1","blue":{"source":"simulation","platform_center_m":[15.005,0,2.4],"face_center_m":[14.58,0,3.75],"inward_deg":180}})", Team::Blue),
                 std::invalid_argument);
    EXPECT_THROW((void)front::loadRadarBoardFromJson(R"({"design":"BB-R7-1120-v1","blue":{"source":"simulation","platform_center_m":[15.005,0,2.4],"face_center_m":[-14.58,0,3.7],"inward_deg":180}})", Team::Blue),
                 std::invalid_argument);
}

TEST(FrontVisionTest, RadarSevenDotDetectorMatchesLegacySyntheticScenes) {
    const FrontCameraModel camera = legacyFrontCamera();
    const RadarDetector detector(camera);
    for (const Team team : {Team::Blue, Team::Red}) {
        const RadarBoard board = front::loadRadarBoardFromJson(kRadarJson, team);
        RigidPose pose;
        double yaw = 0.0;
        const cv::Mat gray = makeRadarScene(board, pose, yaw);
        const ImageFrame frame = makeMonoFrame(gray);
        const std::optional<RadarObservation> observation = detector.detect(frame, 0.0, 0.0);
        ASSERT_TRUE(observation.has_value()) << front::toString(team);
        // 旧 test_rmuc2027_radar.py 输出数值。
        EXPECT_NEAR(observation->contrast, 125.0, 1.0e-6);
        EXPECT_NEAR(observation->span, 127.78823113347406, 0.15);
        const std::array<Vec2, 7> expected = {Vec2{261.07379421474593, 240.35362953938014},
                                              Vec2{273.281576364507, 244.7191726679698},
                                              Vec2{285.50049325119136, 240.4974891341187},
                                              Vec2{297.6195582713967, 240.38475739406903},
                                              Vec2{352.3950131455217, 244.74657328868292},
                                              Vec2{367.62299860182753, 240.38587893355773},
                                              Vec2{388.78731027989727, 244.7228205970613}};
        for (std::size_t index = 0; index < 7; ++index) {
            expectVec2Near(observation->pixels[index], expected[index].x(), expected[index].y(), 0.35);
        }
        const auto projected = front::projectRadarDots(board, pose, Vec3::Zero(), camera);
        ASSERT_TRUE(projected.has_value());
        for (std::size_t index = 0; index < 7; ++index) {
            expectVec2Near(projected->at(index), observation->pixels[index].x(), observation->pixels[index].y(), 0.8);
        }
        const std::optional<front::RadarHorizontalEstimate> horizontal =
            front::radarPosition(board, *observation, pose, Vec3::Zero(), camera);
        ASSERT_TRUE(horizontal.has_value());
        // 旧 test_rmuc2027_radar.py：XY 定位误差 < 25 mm。
        EXPECT_LT((horizontal->bodyXyM - pose.positionM.head<2>()).norm(), 0.025);
        EXPECT_LT(horizontal->rmsPx, 0.3);
        // 镜像位姿/反向点序/错误队伍板：拒绝。
        EXPECT_FALSE(front::projectRadarDots(board, mirrorPose(pose), Vec3::Zero(), camera).has_value());
        EXPECT_FALSE(front::radarPosition(board, *observation, mirrorPose(pose), Vec3::Zero(), camera).has_value());
        RadarObservation reversed = *observation;
        std::reverse(reversed.pixels.begin(), reversed.pixels.end());
        EXPECT_FALSE(front::radarPosition(board, reversed, pose, Vec3::Zero(), camera).has_value());
        const RadarBoard wrongTeamBoard = front::loadRadarBoardFromJson(kRadarJson, team == Team::Blue ? Team::Red : Team::Blue);
        const auto wrong = front::radarPosition(wrongTeamBoard, *observation, pose, Vec3::Zero(), camera);
        EXPECT_FALSE(wrong.has_value());
    }
}

TEST(FrontVisionTest, RadarDetectionRejectsMissingOccludedInvalidAndBadCalibration) {
    const FrontCameraModel camera = legacyFrontCamera();
    const RadarDetector detector(camera);
    const RadarBoard board = front::loadRadarBoardFromJson(kRadarJson, Team::Blue);
    RigidPose pose;
    double yaw = 0.0;
    cv::Mat gray = makeRadarScene(board, pose, yaw);
    const ImageFrame frame = makeMonoFrame(gray);
    ASSERT_TRUE(detector.detect(frame, 0.0, 0.0).has_value());

    // 覆盖右半/左半：只剩单板或点与面板矛盾 -> 无检测。
    cv::Mat leftOnly = gray.clone();
    leftOnly.colRange(0, 325).setTo(cv::Scalar(0));
    EXPECT_FALSE(detector.detect(makeMonoFrame(leftOnly), 0.0, 0.0).has_value());
    cv::Mat rightOnly = gray.clone();
    rightOnly.colRange(326, 640).setTo(cv::Scalar(0));
    EXPECT_FALSE(detector.detect(makeMonoFrame(rightOnly), 0.0, 0.0).has_value());
    cv::Mat blank(480, 640, CV_8UC1, cv::Scalar(0));
    EXPECT_FALSE(detector.detect(makeMonoFrame(blank), 0.0, 0.0).has_value());
    cv::Mat small(240, 320, CV_8UC1, cv::Scalar(0));
    EXPECT_FALSE(detector.detect(makeMonoFrame(small), 0.0, 0.0).has_value());
    ImageFrame invalid;
    EXPECT_FALSE(detector.detect(invalid, 0.0, 0.0).has_value());
    // 俯仰/横滚限幅。
    EXPECT_FALSE(detector.detect(frame, 0.56, 0.0).has_value());
    EXPECT_FALSE(detector.detect(frame, 0.0, -0.56).has_value());
    // RGB/BGR 输入应得到与灰度同等的检测（旧 processImage 先转灰度）。
    const auto rgbObservation = detector.detect(makeColorFrame(gray, PixelEncoding::Rgb8), 0.0, 0.0);
    ASSERT_TRUE(rgbObservation.has_value());
    EXPECT_NEAR(rgbObservation->span, 127.78823113347406, 0.2);
    // 显式标定非法：构造即拒绝。
    FrontCameraModel bad = camera;
    bad.fx = -1.0;
    EXPECT_THROW((void)RadarDetector(bad), std::invalid_argument);
    bad = camera;
    bad.cx = 640.0;
    EXPECT_THROW((void)RadarDetector(bad), std::invalid_argument);
}

TEST(FrontVisionTest, RadarCoplanarPoseMatchesLegacyVector) {
    const FrontCameraModel camera = legacyFrontCamera();
    const RadarBoard board = front::loadRadarBoardFromJson(kRadarJson, Team::Blue);
    // 旧 test_rmuc2027_radar.py::test_coplanar_xyz 的位姿/杠杆/像素。
    const RigidPose pose{Vec3{6.58, 0.250000000000001, 3.35}, 0.031999999999999876, -0.05, 0.02};
    const Vec3 lever{0.056, 0.03, 0.018};
    const std::array<Vec2, 7> pixels = {Vec2{285.51222910371024, 244.29920315923158},
                                        Vec2{297.67007479597817, 248.61527692984416},
                                        Vec2{309.9336399071603, 243.77350420213278},
                                        Vec2{322.0690696059809, 243.51227511967068},
                                        Vec2{377.47186332468465, 246.92950593766426},
                                        Vec2{392.87398985137634, 241.9881177714306},
                                        Vec2{414.64575085774885, 246.14422703069772}};
    const auto projected = front::projectRadarDots(board, pose, lever, camera);
    ASSERT_TRUE(projected.has_value());
    for (std::size_t index = 0; index < 7; ++index) {
        expectVec2Near(projected->at(index), pixels[index].x(), pixels[index].y(), 1.0e-9);
    }
    const RadarObservation observation{pixels, 80.0, 129.1335217540386};
    const auto xyz = front::radarPosition3d(board, observation, pose.yawRad, pose.pitchRad, pose.rollRad, lever, camera);
    ASSERT_TRUE(xyz.has_value());
    expectVec3Near(xyz->bodyPositionM, pose.positionM, 1.0e-8);
    EXPECT_LT(xyz->rmsPx, 1.0e-8);
    const auto horizontal = front::radarPosition(board, observation, pose, lever, camera);
    ASSERT_TRUE(horizontal.has_value());
    expectVec2Near(horizontal->bodyXyM, pose.positionM.x(), pose.positionM.y(), 1.0e-8);
    EXPECT_LT(horizontal->rmsPx, 1.0e-8);
    // 高度先验偏 0.2 m：水平接口拒绝（旧 test_coplanar_xyz 反例）。
    RigidPose higher = pose;
    higher.positionM.z() += 0.2;
    EXPECT_FALSE(front::radarPosition(board, observation, higher, lever, camera).has_value());
    // 相机标定非法 -> 抛错；与图像不一致的相机 -> 无有效位姿。
    FrontCameraModel bad = camera;
    bad.fy = 0.0;
    EXPECT_THROW((void)front::radarPosition3d(board, observation, pose.yawRad, pose.pitchRad, pose.rollRad, lever, bad),
                 std::invalid_argument);
    // 错配的纵向焦距（fy=200，而像素由 365.323744 生成）不能把真值像素解释为一致位姿；
    // 单视图 PnP/视线定位不能保证拒绝所有“看似合理”的错内参，真实接入必须校验标定 provenance。
    FrontCameraModel wrong = camera;
    wrong.fy = 200.0;
    const auto wrongSolution = front::radarPosition3d(board, observation, pose.yawRad, pose.pitchRad, pose.rollRad, lever, wrong);
    EXPECT_FALSE(wrongSolution.has_value());
}

// ---------------------------------------------------------------------------
// 4. A12 板 PnP（旧 plates.solve 合成向量）
// ---------------------------------------------------------------------------
TEST(FrontVisionTest, BoardPnpMatchesLegacySingleTagVectors) {
    const FrontCameraModel camera = legacyDownCamera();
    // 旧 test_single_tag_recovers_design_center_and_rejects_bad_geometry。
    const std::array<Vec2, 4> main = legacyPlateProject(0.005, 0.044);
    const std::array<Vec2, 4> small = legacyPlateProject(-0.030, 0.010);
    const auto solutionMain = front::solveBoardPose(1, {TagCornerDetection{100, main}}, camera);
    ASSERT_TRUE(solutionMain.has_value());
    expectVec3Near(solutionMain->translationM, Vec3{0.0, 0.0, 0.2}, 1.0e-6);
    EXPECT_EQ(solutionMain->usedIds, std::vector<int>({100}));
    EXPECT_LE(solutionMain->maxReprojectionErrorPx, 1.5);
    const auto solutionSmall = front::solveBoardPose(1, {TagCornerDetection{101, small}}, camera);
    ASSERT_TRUE(solutionSmall.has_value());
    expectVec3Near(solutionSmall->translationM, Vec3{0.0, 0.0, 0.2}, 1.0e-6);
    EXPECT_EQ(solutionSmall->usedIds, std::vector<int>({101}));

    // 重复 ID / 几何矛盾 -> 拒绝（旧反例）。
    EXPECT_FALSE(front::solveBoardPose(1, {TagCornerDetection{100, main}, TagCornerDetection{100, main}}, camera).has_value());
    std::array<Vec2, 4> shiftedSmall = small;
    for (Vec2& point : shiftedSmall) {
        point.x() += 50.0;
    }
    EXPECT_FALSE(front::solveBoardPose(1, {TagCornerDetection{100, main}, TagCornerDetection{101, shiftedSmall}}, camera).has_value());
    // 错机位 ID 白名单（100 不属于 P02）-> 无检测。
    EXPECT_FALSE(front::solveBoardPose(2, {TagCornerDetection{100, main}}, camera).has_value());
    // 极小码（最小边 <14 px）被忽略。
    const std::array<Vec2, 4> tiny = legacyPlateProject(0.0, 0.001);
    EXPECT_FALSE(front::solveBoardPose(1, {TagCornerDetection{100, tiny}}, camera).has_value());
    // 相机/站位非法 -> 抛错。
    FrontCameraModel bad = camera;
    bad.fx = 0.0;
    EXPECT_THROW((void)front::solveBoardPose(1, {TagCornerDetection{100, main}}, bad), std::invalid_argument);
    EXPECT_THROW((void)front::solveBoardPose(5, {TagCornerDetection{100, main}}, camera), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 5. panel_view 外观描述子匹配核心（旧 scene_review._descriptor 数值）
// ---------------------------------------------------------------------------
ImageFrame makeDescriptorPattern() {
    cv::Mat pattern(48, 64, CV_8UC1);
    for (int y = 0; y < 48; ++y) {
        for (int x = 0; x < 64; ++x) {
            pattern.at<std::uint8_t>(y, x) = static_cast<std::uint8_t>((x * 3 + y * 5 + ((x / 8 + y / 8) % 2) * 40) % 256);
        }
    }
    return makeMonoFrame(pattern);
}

TEST(FrontVisionTest, PanelAppearanceDescriptorMatchesLegacyValuesAndRejectsMismatch) {
    const ImageFrame pattern = makeDescriptorPattern();
    const auto descriptor = front::computeAppearanceDescriptor(pattern);
    ASSERT_TRUE(descriptor.has_value());
    // 旧 Python scene_review._descriptor(pattern) 输出（见 README §测试数值）。
    const std::array<double, 8> expectedFirst = {-0.107754647731781, -0.07299833744764328, -0.038242023438215256,
                                                 -0.061332304030656815, -0.02657599002122879, 0.00818032119423151,
                                                 -0.014909959398210049, 0.0198463536798954};
    for (std::size_t index = 0; index < expectedFirst.size(); ++index) {
        EXPECT_NEAR((*descriptor)[index], expectedFirst[index], 2.0e-5) << "index " << index;
    }
    EXPECT_NEAR((*descriptor)[107], 0.02087393030524254, 2.0e-5);
    EXPECT_NEAR((*descriptor)[108], -0.033751100301742554, 2.0e-5);
    EXPECT_NEAR((*descriptor)[215], -0.033751100301742554, 2.0e-5);
    EXPECT_NEAR((*descriptor)[216], -0.04098686948418617, 2.0e-5);
    EXPECT_NEAR((*descriptor)[323], -0.04135434329509735, 2.0e-5);
    EXPECT_NEAR((*descriptor)[324], -0.03502291068434715, 2.0e-5);
    EXPECT_NEAR((*descriptor)[431], -0.03547593951225281, 2.0e-5);
    double norm = 0.0;
    for (const double value : *descriptor) {
        norm += value * value;
    }
    EXPECT_NEAR(std::sqrt(norm), 0.9999998211860657, 2.0e-5);
    EXPECT_NEAR(front::appearanceScore(*descriptor, *descriptor), 0.9999997019767761, 2.0e-5);

    cv::Mat shiftedPattern(48, 64, CV_8UC1);
    {
        const auto patternData = *pattern.data;
        for (int y = 0; y < 48; ++y) {
            for (int x = 0; x < 64; ++x) {
                shiftedPattern.at<std::uint8_t>(y, x) = patternData[static_cast<std::size_t>(y * 64 + ((x + 61) % 64))];
            }
        }
    }
    const auto shiftedDescriptor = front::computeAppearanceDescriptor(makeMonoFrame(shiftedPattern));
    ASSERT_TRUE(shiftedDescriptor.has_value());
    EXPECT_NEAR(front::appearanceScore(*descriptor, *shiftedDescriptor), 0.7284726500511169, 2.0e-3);

    const std::vector<front::AppearanceReference> references = {
        {"base-a", *descriptor}, {"base-shifted", *shiftedDescriptor}};
    const auto matched = front::bestAppearanceMatch(references, *descriptor);
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(matched->label, "base-a");
    EXPECT_GT(matched->score, 0.999);
    EXPECT_FALSE(front::bestAppearanceMatch(references, *descriptor, 1.01).has_value());
    // 空白图/无效帧：描述子全零或 nullopt；无参考可匹配。
    cv::Mat blank(48, 64, CV_8UC1, cv::Scalar(0));
    const auto blankDescriptor = front::computeAppearanceDescriptor(makeMonoFrame(blank));
    if (blankDescriptor.has_value()) {
        EXPECT_FALSE(front::bestAppearanceMatch(references, *blankDescriptor).has_value());
    }
    ImageFrame invalid;
    EXPECT_FALSE(front::computeAppearanceDescriptor(invalid).has_value());
    // 尺寸不同的输入也应走 64x48 缩略图路径。
    cv::Mat large(480, 640, CV_8UC1, cv::Scalar(0));
    EXPECT_TRUE(front::computeAppearanceDescriptor(makeMonoFrame(large)).has_value());
}

#else  // BB_FRONT_TEST_OPENCV

TEST(FrontVisionTest, VisionNotBuilt) {
    GTEST_SKIP() << "BB_BUILD_VISION=OFF or OpenCV unavailable; front vision tests skipped";
}

#endif  // BB_FRONT_TEST_OPENCV

}  // namespace
}  // namespace boomBirds
