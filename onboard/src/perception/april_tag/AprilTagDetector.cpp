#include "perception/april_tag/AprilTagDetector.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace boomBirds {

namespace {

/// OpenCV 4.6 的 cv::aruco 只支持 tag36h11 这一种已配置字典；未知名称在构造时报告。
constexpr const char* kDictionaryName = "tag36h11";
constexpr const char* kDetectorName = "april_tag";

/// 只读校验：除 ImageFrame::isValid() 外额外用 64 位算术检查 stride/size，避免尺寸乘法溢出。
bool hasReadablePixels(const ImageFrame& frame) {
    if (!frame.header.valid || frame.data == nullptr) {
        return false;
    }
    if (frame.width == 0 || frame.height == 0) {
        return false;
    }
    const std::uint32_t bytesPerPixel = frame.bytesPerPixel();
    if (bytesPerPixel == 0) {
        return false;
    }
    constexpr std::uint64_t kMaxInt = static_cast<std::uint64_t>(std::numeric_limits<int>::max());
    if (static_cast<std::uint64_t>(frame.width) > kMaxInt || static_cast<std::uint64_t>(frame.height) > kMaxInt) {
        return false;
    }
    const std::uint64_t minimumStride = static_cast<std::uint64_t>(frame.width) * bytesPerPixel;
    if (static_cast<std::uint64_t>(frame.stride) < minimumStride) {
        return false;
    }
    const std::uint64_t requiredBytes =
        static_cast<std::uint64_t>(frame.stride) * static_cast<std::uint64_t>(frame.height);
    if (requiredBytes > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        return false;
    }
    return frame.data->size() >= static_cast<std::size_t>(requiredBytes);
}

/// 始终复制到本函数独占的 cv::Mat：Mono8 逐行复制（尊重 stride），RGB8/BGR8 先按编码复制再转灰度。
/// 原始 ImageFrame::data 仅被读取，检测器不会写回共享像素缓冲。
bool copyToGray(const ImageFrame& frame, cv::Mat& gray) {
    const int rows = static_cast<int>(frame.height);
    const int columns = static_cast<int>(frame.width);
    const std::size_t rowBytes = static_cast<std::size_t>(frame.width) * frame.bytesPerPixel();
    const auto* source = frame.data->data();
    if (frame.encoding == PixelEncoding::Mono8) {
        gray.create(rows, columns, CV_8UC1);
        for (int row = 0; row < rows; ++row) {
            std::memcpy(gray.ptr<std::uint8_t>(row),
                        source + static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.stride), rowBytes);
        }
        return true;
    }
    if (frame.encoding != PixelEncoding::Rgb8 && frame.encoding != PixelEncoding::Bgr8) {
        return false;
    }
    cv::Mat color(rows, columns, CV_8UC3);
    for (int row = 0; row < rows; ++row) {
        std::memcpy(color.ptr<std::uint8_t>(row),
                    source + static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.stride), rowBytes);
    }
    const int conversion = frame.encoding == PixelEncoding::Rgb8 ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY;
    cv::cvtColor(color, gray, conversion);
    return true;
}

}  // namespace

struct AprilTagDetector::Impl {
    bool filterAcceptedIds{false};
    std::unordered_set<int> acceptedIds;
    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> parameters;

    explicit Impl(const AprilTagDetectorConfig& config) {
        if (config.dictionary != kDictionaryName) {
            throw std::invalid_argument("unsupported AprilTag dictionary '" + config.dictionary +
                                        "'; supported dictionaries: tag36h11");
        }
        filterAcceptedIds = !config.acceptedIds.empty();
        acceptedIds.reserve(config.acceptedIds.size());
        for (const int id : config.acceptedIds) {
            acceptedIds.insert(id);
        }
        dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        if (!dictionary) {
            throw std::runtime_error("failed to create OpenCV tag36h11 dictionary");
        }
        parameters = cv::aruco::DetectorParameters::create();
        // 与旧下视 TagDecoder 一致：在检测到四边形后做亚像素角点细化。
        parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    }

    std::vector<Detection> detect(const ImageFrame& frame) const {
        if (!hasReadablePixels(frame)) {
            return {};
        }
        cv::Mat gray;
        if (!copyToGray(frame, gray) || gray.empty()) {
            return {};
        }

        std::vector<std::vector<cv::Point2f>> markerCorners;
        cv::Mat ids;
        cv::aruco::detectMarkers(gray, dictionary, markerCorners, ids, parameters);
        if (ids.empty() || markerCorners.empty() || ids.type() != CV_32S) {
            return {};
        }
        const cv::Mat idsContinuous = ids.isContinuous() ? ids : ids.clone();
        const int* idValues = idsContinuous.ptr<int>(0);
        const std::size_t idCount = static_cast<std::size_t>(idsContinuous.total());
        const std::size_t markerCount = std::min(markerCorners.size(), idCount);
        std::vector<Detection> detections;
        detections.reserve(markerCount);
        for (std::size_t index = 0; index < markerCount; ++index) {
            const int tagId = idValues[index];
            if (filterAcceptedIds && acceptedIds.find(tagId) == acceptedIds.end()) {
                continue;
            }
            // OpenCV 4.6 的 detectMarkers 输出为 vector<vector<Point2f>>，每个码固定 4 个角点。
            const std::vector<cv::Point2f>& markerCorner = markerCorners[index];
            if (markerCorner.size() != 4) {
                continue;
            }
            // OpenCV/ArUco 的 4 个角点顺序：左上 → 右上 → 右下 → 左下（沿图像坐标顺时针）。
            Detection detection;
            detection.label = kDictionaryName;
            detection.confidence = 0.0f;  // ArUco 不提供检测置信度，保持 0，不伪造。
            detection.tagId = tagId;
            bool finite = true;
            for (std::size_t corner = 0; corner < 4; ++corner) {
                const float x = markerCorner[corner].x;
                const float y = markerCorner[corner].y;
                if (!std::isfinite(x) || !std::isfinite(y)) {
                    finite = false;
                    break;
                }
                detection.cornersPx[corner] = Vec2{static_cast<double>(x), static_cast<double>(y)};
            }
            if (!finite) {
                continue;
            }
            detections.push_back(std::move(detection));
        }
        // 结果按 tagId 升序，保证同帧多码输出顺序可复现；相同 ID 保持 OpenCV 返回顺序。
        std::stable_sort(detections.begin(), detections.end(),
                         [](const Detection& left, const Detection& right) { return left.tagId < right.tagId; });
        return detections;
    }
};

AprilTagDetector::AprilTagDetector(AprilTagDetectorConfig config)
    : impl_(std::make_unique<Impl>(config)) {}

AprilTagDetector::~AprilTagDetector() = default;

std::string AprilTagDetector::name() const { return kDetectorName; }

std::vector<Detection> AprilTagDetector::detect(const ImageFrame& frame) {
    // 构造后 detect 不再向调用方抛异常：内部错误/OpenCV 异常一律返回空结果，不伪造检测。
    try {
        return impl_->detect(frame);
    } catch (...) {
        return {};
    }
}

}  // namespace boomBirds
