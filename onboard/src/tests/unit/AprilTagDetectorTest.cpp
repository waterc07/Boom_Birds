// AprilTagDetector + 图像时间戳映射的单测（GTest）。
// 本文件在非 ROS 构建中也可编译：仅使用 OpenCV、AprilTagDetector 与头文件内联的 mapImageTimestamp；
// 不初始化 rclcpp、不启动节点、不连接设备。BB_BUILD_VISION=OFF（无 OpenCV）时 vision 用例以 GTEST_SKIP 跳过。

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "hal/ros2/Ros2ImageBridge.hpp"

#if defined(BB_BUILD_VISION) && BB_BUILD_VISION
#define BB_VISION_TEST_OPENCV 1
#elif !defined(BB_BUILD_VISION) && __has_include(<opencv2/aruco.hpp>)
#define BB_VISION_TEST_OPENCV 1
#else
#define BB_VISION_TEST_OPENCV 0
#endif

#if BB_VISION_TEST_OPENCV
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/april_tag/AprilTagDetector.hpp"
#endif

namespace boomBirds {
namespace {

#if BB_VISION_TEST_OPENCV

constexpr int kImageWidth = 640;
constexpr int kImageHeight = 480;
constexpr int kTag7Id = 7;
constexpr int kOtherTagId = 23;

cv::Ptr<cv::aruco::Dictionary> tag36h11Dictionary() {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
}

cv::Mat singleTagImage(int tagId, int markerSide) {
    cv::Mat image(kImageHeight, kImageWidth, CV_8UC1, cv::Scalar(255));
    cv::Mat marker;
    cv::aruco::drawMarker(tag36h11Dictionary(), tagId, markerSide, marker, 1);
    const int offsetX = (kImageWidth - markerSide) / 2;
    const int offsetY = (kImageHeight - markerSide) / 2;
    marker.copyTo(image(cv::Rect(offsetX, offsetY, markerSide, markerSide)));
    return image;
}

/// 两个 tag36h11 码：ID7 在左（x=60..240），ID23 在右（x=400..580），y=150..330。
cv::Mat twoTagImage(int firstId, int secondId, int markerSide = 180) {
    cv::Mat image(kImageHeight, kImageWidth, CV_8UC1, cv::Scalar(255));
    cv::Mat first;
    cv::Mat second;
    cv::aruco::drawMarker(tag36h11Dictionary(), firstId, markerSide, first, 1);
    cv::aruco::drawMarker(tag36h11Dictionary(), secondId, markerSide, second, 1);
    first.copyTo(image(cv::Rect(60, (kImageHeight - markerSide) / 2, markerSide, markerSide)));
    second.copyTo(image(cv::Rect(kImageWidth - 60 - markerSide, (kImageHeight - markerSide) / 2, markerSide, markerSide)));
    return image;
}

ImageFrame makeMonoFrame(const cv::Mat& gray, std::uint32_t extraStride = 0, bool headerValid = true) {
    ImageFrame frame;
    frame.header.valid = headerValid;
    frame.header.sampleTime = RuntimeTime::fromNanoseconds(1000000);
    frame.width = static_cast<std::uint32_t>(gray.cols);
    frame.height = static_cast<std::uint32_t>(gray.rows);
    frame.stride = static_cast<std::uint32_t>(gray.cols) + extraStride;
    frame.encoding = PixelEncoding::Mono8;
    auto data = std::make_shared<std::vector<std::uint8_t>>(
        static_cast<std::size_t>(frame.stride) * static_cast<std::size_t>(frame.height), 0xA5U);
    for (int row = 0; row < gray.rows; ++row) {
        std::memcpy(data->data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.stride),
                    gray.ptr<std::uint8_t>(row), static_cast<std::size_t>(gray.cols));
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
        std::memcpy(data->data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.stride),
                    color.ptr<std::uint8_t>(row), static_cast<std::size_t>(color.cols * 3));
    }
    frame.data = data;
    return frame;
}

void expectCornersNear(const Detection& detection, double left, double top, double right, double bottom) {
    ASSERT_EQ(detection.cornersPx.size(), static_cast<std::size_t>(4));
    // OpenCV/ArUco 顺序：左上 → 右上 → 右下 → 左下（图像坐标顺时针）。
    EXPECT_NEAR(detection.cornersPx[0].x(), left, 2.0);
    EXPECT_NEAR(detection.cornersPx[0].y(), top, 2.0);
    EXPECT_NEAR(detection.cornersPx[1].x(), right, 2.0);
    EXPECT_NEAR(detection.cornersPx[1].y(), top, 2.0);
    EXPECT_NEAR(detection.cornersPx[2].x(), right, 2.0);
    EXPECT_NEAR(detection.cornersPx[2].y(), bottom, 2.0);
    EXPECT_NEAR(detection.cornersPx[3].x(), left, 2.0);
    EXPECT_NEAR(detection.cornersPx[3].y(), bottom, 2.0);
    // 顺时针/top-left 起始的显式几何约束。
    EXPECT_LT(detection.cornersPx[0].x(), detection.cornersPx[1].x());
    EXPECT_LT(detection.cornersPx[1].y(), detection.cornersPx[2].y());
    EXPECT_LT(detection.cornersPx[3].x(), detection.cornersPx[2].x());
    EXPECT_LT(detection.cornersPx[0].y(), detection.cornersPx[3].y());
}

void expectDetectionContract(const Detection& detection, int expectedTagId) {
    EXPECT_EQ(detection.tagId, expectedTagId);
    EXPECT_EQ(detection.label, "tag36h11");
    EXPECT_EQ(detection.confidence, 0.0f);  // ArUco 不提供置信度，不得伪造。
    EXPECT_EQ(detection.cornersPx.size(), static_cast<std::size_t>(4));
    for (const Vec2& corner : detection.cornersPx) {
        EXPECT_TRUE(std::isfinite(corner.x()));
        EXPECT_TRUE(std::isfinite(corner.y()));
    }
}

#endif  // BB_VISION_TEST_OPENCV

}  // namespace

#if BB_VISION_TEST_OPENCV

TEST(AprilTagDetectorTest, DetectsGeneratedId7WithExpectedCornerOrderAndReadOnlyInput) {
    AprilTagDetector detector;
    EXPECT_EQ(detector.name(), "april_tag");
    const ImageFrame frame = makeMonoFrame(singleTagImage(kTag7Id, 240));
    const std::vector<std::uint8_t> original = *frame.data;
    std::vector<Detection> detections;
    ASSERT_NO_THROW(detections = detector.detect(frame));
    ASSERT_EQ(detections.size(), static_cast<std::size_t>(1));
    expectDetectionContract(detections[0], kTag7Id);
    expectCornersNear(detections[0], 200.0, 120.0, 440.0, 360.0);
    // 只读：检测前后共享像素缓冲逐字节相同。
    EXPECT_EQ(*frame.data, original);
}

TEST(AprilTagDetectorTest, DetectsAnotherIdAndReturnsDeterministicTagIdOrder) {
    AprilTagDetector detector;
    const std::vector<Detection> single = detector.detect(makeMonoFrame(singleTagImage(kOtherTagId, 240)));
    ASSERT_EQ(single.size(), static_cast<std::size_t>(1));
    expectDetectionContract(single[0], kOtherTagId);
    expectCornersNear(single[0], 200.0, 120.0, 440.0, 360.0);

    const ImageFrame twoTags = makeMonoFrame(twoTagImage(kTag7Id, kOtherTagId));
    const std::vector<std::uint8_t> original = *twoTags.data;
    const std::vector<Detection> both = detector.detect(twoTags);
    ASSERT_EQ(both.size(), static_cast<std::size_t>(2));
    // 输出按 tagId 升序（与 OpenCV 返回顺序无关）。
    expectDetectionContract(both[0], kTag7Id);
    expectDetectionContract(both[1], kOtherTagId);
    expectCornersNear(both[0], 60.0, 150.0, 240.0, 330.0);
    expectCornersNear(both[1], 400.0, 150.0, 580.0, 330.0);
    EXPECT_EQ(*twoTags.data, original);
}

TEST(AprilTagDetectorTest, AcceptedIdsFiltersDetections) {
    const ImageFrame twoTags = makeMonoFrame(twoTagImage(kTag7Id, kOtherTagId));
    {
        AprilTagDetector filter(AprilTagDetectorConfig{"tag36h11", {kTag7Id}});
        const std::vector<Detection> detections = filter.detect(twoTags);
        ASSERT_EQ(detections.size(), static_cast<std::size_t>(1));
        EXPECT_EQ(detections[0].tagId, kTag7Id);
    }
    {
        AprilTagDetector filter(AprilTagDetectorConfig{"tag36h11", {kOtherTagId}});
        const std::vector<Detection> detections = filter.detect(twoTags);
        ASSERT_EQ(detections.size(), static_cast<std::size_t>(1));
        EXPECT_EQ(detections[0].tagId, kOtherTagId);
    }
    {
        AprilTagDetector filter(AprilTagDetectorConfig{"tag36h11", {kTag7Id, kOtherTagId}});
        const std::vector<Detection> detections = filter.detect(twoTags);
        ASSERT_EQ(detections.size(), static_cast<std::size_t>(2));
        EXPECT_EQ(detections[0].tagId, kTag7Id);
        EXPECT_EQ(detections[1].tagId, kOtherTagId);
    }
    {
        AprilTagDetector filter(AprilTagDetectorConfig{"tag36h11", {99}});
        EXPECT_TRUE(filter.detect(twoTags).empty());
        EXPECT_TRUE(filter.detect(makeMonoFrame(singleTagImage(kTag7Id, 240))).empty());
    }
    {
        AprilTagDetector noFilter;  // 空 acceptedIds = 不过滤
        EXPECT_EQ(noFilter.detect(twoTags).size(), static_cast<std::size_t>(2));
    }
}

TEST(AprilTagDetectorTest, NoTagImageReturnsEmpty) {
    AprilTagDetector detector;
    const cv::Mat white(kImageHeight, kImageWidth, CV_8UC1, cv::Scalar(255));
    const cv::Mat black(kImageHeight, kImageWidth, CV_8UC1, cv::Scalar(0));
    cv::Mat plainSquare(kImageHeight, kImageWidth, CV_8UC1, cv::Scalar(255));
    cv::rectangle(plainSquare, cv::Rect(200, 120, 240, 240), cv::Scalar(0), cv::FILLED);
    EXPECT_TRUE(detector.detect(makeMonoFrame(white)).empty());
    EXPECT_TRUE(detector.detect(makeMonoFrame(black)).empty());
    EXPECT_TRUE(detector.detect(makeMonoFrame(plainSquare)).empty());
}

TEST(AprilTagDetectorTest, Rgb8AndBgr8InputsDetectSameTagWithoutMutation) {
    AprilTagDetector detector;
    const cv::Mat gray = singleTagImage(kTag7Id, 240);
    const std::vector<Detection> mono = detector.detect(makeMonoFrame(gray));
    ASSERT_EQ(mono.size(), static_cast<std::size_t>(1));
    for (const PixelEncoding encoding : {PixelEncoding::Rgb8, PixelEncoding::Bgr8}) {
        const ImageFrame frame = makeColorFrame(gray, encoding);
        const std::vector<std::uint8_t> original = *frame.data;
        std::vector<Detection> detections;
        ASSERT_NO_THROW(detections = detector.detect(frame));
        ASSERT_EQ(detections.size(), static_cast<std::size_t>(1)) << "encoding=" << static_cast<int>(encoding);
        expectDetectionContract(detections[0], kTag7Id);
        expectCornersNear(detections[0], 200.0, 120.0, 440.0, 360.0);
        for (std::size_t index = 0; index < 4; ++index) {
            EXPECT_NEAR(detections[0].cornersPx[index].x(), mono[0].cornersPx[index].x(), 0.75);
            EXPECT_NEAR(detections[0].cornersPx[index].y(), mono[0].cornersPx[index].y(), 0.75);
        }
        EXPECT_EQ(*frame.data, original);
    }
}

TEST(AprilTagDetectorTest, RespectsRowStrideAndIgnoresPaddingBytes) {
    AprilTagDetector detector;
    const cv::Mat gray = singleTagImage(kTag7Id, 240);
    const ImageFrame frame = makeMonoFrame(gray, 32);
    const std::vector<std::uint8_t> original = *frame.data;
    const std::vector<Detection> detections = detector.detect(frame);
    ASSERT_EQ(detections.size(), static_cast<std::size_t>(1));
    expectDetectionContract(detections[0], kTag7Id);
    expectCornersNear(detections[0], 200.0, 120.0, 440.0, 360.0);
    EXPECT_EQ(*frame.data, original);
}

TEST(AprilTagDetectorTest, InvalidAndEmptyFramesReturnEmptyWithoutThrowing) {
    AprilTagDetector detector;
    const cv::Mat gray = singleTagImage(kTag7Id, 240);
    const ImageFrame valid = makeMonoFrame(gray);

    {
        const ImageFrame frame;  // 默认空帧
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.header.valid = false;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.data = nullptr;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.width = 0;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.height = 0;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.stride = frame.width - 1;  // 小于每行字节数
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        auto truncated = std::make_shared<std::vector<std::uint8_t>>(frame.data->begin(), frame.data->end() - 1);
        frame.data = truncated;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.width = std::numeric_limits<std::uint32_t>::max();  // 尺寸乘法溢出/越界必须拒绝
        frame.stride = 0;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.encoding = static_cast<PixelEncoding>(99);
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        auto empty = std::make_shared<std::vector<std::uint8_t>>();
        frame.data = empty;
        EXPECT_TRUE(detector.detect(frame).empty());
    }
    {
        ImageFrame frame = valid;
        frame.stride = static_cast<std::uint32_t>(gray.cols * 3);
        frame.encoding = PixelEncoding::Rgb8;
        frame.data = std::make_shared<std::vector<std::uint8_t>>(static_cast<std::size_t>(frame.stride) * frame.height - 1, 0);
        EXPECT_TRUE(detector.detect(frame).empty());
    }
}

TEST(AprilTagDetectorTest, UnknownDictionaryReportsErrorAtConstruction) {
    try {
        AprilTagDetector unsupported(AprilTagDetectorConfig{"tag25h9", {}});
        FAIL() << "unknown dictionary must not construct";
    } catch (const std::invalid_argument& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("tag25h9"), std::string::npos);
        EXPECT_NE(message.find("tag36h11"), std::string::npos);
    }
    EXPECT_NO_THROW(AprilTagDetector(AprilTagDetectorConfig{"tag36h11", {}}));
}

#endif  // BB_VISION_TEST_OPENCV

// 纯整数时间映射测试（不依赖 ROS 运行时，也不依赖 OpenCV）。
TEST(ImageTimestampMappingTest, MapsSampleTimeUsingClockDifferenceOnly) {
    // stamp=10s, rosNow=10.1s, runtimeNow=5s => sample = 5s - 0.1s = 4.9s。
    constexpr std::int64_t kStampNs = 10'000'000'000LL;
    constexpr std::int64_t kRosNowNs = 10'100'000'000LL;
    constexpr std::int64_t kRuntimeNowNs = 5'000'000'000LL;
    const ImageStampMapping mapping = mapImageTimestamp(10, 0, kRosNowNs, kRuntimeNowNs);
    EXPECT_EQ(mapping.status, ImageStampStatus::Ok);
    EXPECT_EQ(mapping.sampleTimeNs, 4'900'000'000LL);
    EXPECT_EQ(mapping.sampleTimeNs, kRuntimeNowNs - (kRosNowNs - kStampNs));
    // 接收时刻不直接充当采样时刻：若用接收时间伪造，结果会是 5e9 而非 4.9e9。
    EXPECT_NE(mapping.sampleTimeNs, kRuntimeNowNs);
}

TEST(ImageTimestampMappingTest, AllowsSmallFutureStampAndRejectsOver100Ms) {
    constexpr std::int64_t kRuntimeNowNs = 2'000'000'000LL;
    constexpr std::int64_t kRosNowNs = 100'000'000'000LL;
    // 未来 50 ms：允许，sample = runtimeNow + 50 ms。
    const ImageStampMapping slightlyFuture =
        mapImageTimestamp(100, 50'000'000U, kRosNowNs, kRuntimeNowNs);
    EXPECT_EQ(slightlyFuture.status, ImageStampStatus::Ok);
    EXPECT_EQ(slightlyFuture.sampleTimeNs, kRuntimeNowNs + 50'000'000LL);
    // 恰好 100 ms：允许（规则是“未来 > 100 ms 才丢弃”）。
    const ImageStampMapping atBoundary =
        mapImageTimestamp(100, 100'000'000U, kRosNowNs, kRuntimeNowNs);
    EXPECT_EQ(atBoundary.status, ImageStampStatus::Ok);
    EXPECT_EQ(atBoundary.sampleTimeNs, kRuntimeNowNs + 100'000'000LL);
    // 未来 100 ms + 1 ns：丢弃。
    const ImageStampMapping tooFuture =
        mapImageTimestamp(100, 100'000'001U, kRosNowNs, kRuntimeNowNs);
    EXPECT_EQ(tooFuture.status, ImageStampStatus::FutureTimestamp);
}

TEST(ImageTimestampMappingTest, RejectsZeroNegativeAndMalformedStamps) {
    constexpr std::int64_t kRosNowNs = 100'000'000'000LL;
    constexpr std::int64_t kRuntimeNowNs = 2'000'000'000LL;
    EXPECT_EQ(mapImageTimestamp(0, 0, kRosNowNs, kRuntimeNowNs).status, ImageStampStatus::ZeroTimestamp);
    EXPECT_EQ(mapImageTimestamp(-1, 0, kRosNowNs, kRuntimeNowNs).status, ImageStampStatus::InvalidTimestamp);
    EXPECT_EQ(mapImageTimestamp(1, 1'000'000'000U, kRosNowNs, kRuntimeNowNs).status,
              ImageStampStatus::InvalidTimestamp);
    // 很旧的帧：映射结果可为负（早于 RealClock 锚点），不得被接收时间替代。
    const ImageStampMapping oldFrame = mapImageTimestamp(1, 0, kRosNowNs, kRuntimeNowNs);
    EXPECT_EQ(oldFrame.status, ImageStampStatus::Ok);
    EXPECT_EQ(oldFrame.sampleTimeNs, kRuntimeNowNs - (kRosNowNs - 1'000'000'000LL));
    EXPECT_LT(oldFrame.sampleTimeNs, 0);
}

}  // namespace boomBirds