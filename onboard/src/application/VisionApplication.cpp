#include "application/VisionApplication.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

// BB_BUILD_VISION 目前未由 onboard/CMakeLists.txt 定义为编译宏；未定义时用 __has_include 兜底：
// BB_BUILD_VISION=OFF 不会为 VisionApplication 添加 OpenCV include 路径，因此不会误启用 OpenCV 代码。
// 若 CMake 后续定义 BB_BUILD_VISION=1/0，则优先使用该宏。
#if defined(BB_BUILD_VISION) && BB_BUILD_VISION
#define BB_VISION_APP_OPENCV 1
#elif !defined(BB_BUILD_VISION) && __has_include(<opencv2/aruco.hpp>)
#define BB_VISION_APP_OPENCV 1
#else
#define BB_VISION_APP_OPENCV 0
#endif

#if BB_VISION_APP_OPENCV
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include "application/OfflineData.hpp"
#endif

#include "perception/april_tag/AprilTagDetector.hpp"
#include "perception/camera/CameraFrame.hpp"
#include "perception/vision/IDetector.hpp"
#include "perception/vision/ImageFrame.hpp"
#include "runtime/clock/RealClock.hpp"

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
#include "hal/ros2/Ros2ImageBridge.hpp"
#endif

namespace boomBirds {

namespace {

constexpr std::size_t kImageQueueCapacity = 8;
constexpr const char* kDictionaryName = "tag36h11";
constexpr const char* kDetectorName = "april_tag";
constexpr const char* kFrontDetectorNotConfigured = "front detector not configured";
constexpr const char* kObservationsTopic = "/boom_birds/vision/observations";

/// JSON 字符串转义：双引号、反斜杠、常用控制字符与其余 < 0x20 字节；UTF-8 多字节原样保留。
void appendJsonEscaped(std::string& output, std::string_view text) {
    output += R"(")";
    for (const char rawChar : text) {
        const unsigned int value = static_cast<unsigned char>(rawChar);
        if (value == 0x22U) {
            output += R"(\")";
        } else if (value == 0x5CU) {
            output += R"(\\)";
        } else if (value == 0x08U) {
            output += R"(\b)";
        } else if (value == 0x0CU) {
            output += R"(\f)";
        } else if (value == 0x0AU) {
            output += R"(\n)";
        } else if (value == 0x0DU) {
            output += R"(\r)";
        } else if (value == 0x09U) {
            output += R"(\t)";
        } else if (value < 0x20U) {
            char escaped[8];
            std::snprintf(escaped, sizeof(escaped), R"(\u%04x)", value);
            output += escaped;
        } else {
            output.push_back(rawChar);
        }
    }
    output += R"(")";
}

std::string jsonString(std::string_view text) {
    std::string output;
    appendJsonEscaped(output, text);
    return output;
}

std::string formatJsonNumber(double value) {
    std::ostringstream output;
    output << std::setprecision(9) << value;
    return output.str();
}

std::int64_t wallClockNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
        .count();
}

/// 角点数组；OpenCV 角点顺序为左上→右上→右下→左下（沿图像坐标顺时针）。任一坐标非有限则失败，不写伪造记录。
bool appendCornersJson(std::string& output, const Detection& detection) {
    output += "[";
    for (std::size_t index = 0; index < detection.cornersPx.size(); ++index) {
        const double x = detection.cornersPx[index].x();
        const double y = detection.cornersPx[index].y();
        if (!std::isfinite(x) || !std::isfinite(y)) {
            return false;
        }
        if (index != 0) {
            output += ",";
        }
        output += "[";
        output += formatJsonNumber(x);
        output += ",";
        output += formatJsonNumber(y);
        output += "]";
    }
    output += "]";
    return true;
}

/// detections.jsonl 单行：wall/runtime/sample 时间戳（ns）、source、detector、tagId、label、confidence、corners。
bool makeDetectionJson(std::string& output, std::int64_t wallTimestampNs, std::int64_t runtimeTimestampNs,
                       std::int64_t sampleTimestampNs, std::string_view source, std::string_view detector,
                       const Detection& detection) {
    if (!std::isfinite(detection.confidence)) {
        return false;
    }
    std::string corners;
    if (!appendCornersJson(corners, detection)) {
        return false;
    }
    output += "{";
    output += "\"wallTimestampNs\":" + std::to_string(wallTimestampNs);
    output += ",\"runtimeTimestampNs\":" + std::to_string(runtimeTimestampNs);
    output += ",\"sampleTimestampNs\":" + std::to_string(sampleTimestampNs);
    output += ",\"source\":" + jsonString(source);
    output += ",\"detector\":" + jsonString(detector);
    output += ",\"tagId\":" + std::to_string(detection.tagId);
    output += ",\"label\":" + jsonString(detection.label);
    output += ",\"confidence\":" + formatJsonNumber(static_cast<double>(detection.confidence));
    output += ",\"corners\":" + corners;
    output += "}";
    return true;
}

std::string selfTestDetectionsJson(const std::vector<Detection>& detections) {
    std::string output = "[";
    for (std::size_t index = 0; index < detections.size(); ++index) {
        const Detection& detection = detections[index];
        if (index != 0) {
            output += ",";
        }
        output += "{\"tagId\":" + std::to_string(detection.tagId);
        output += ",\"label\":" + jsonString(detection.label);
        output += ",\"confidence\":" + formatJsonNumber(static_cast<double>(detection.confidence));
        std::string corners;
        if (appendCornersJson(corners, detection)) {
            output += ",\"corners\":" + corners;
        } else {
            output += ",\"corners\":null";
        }
        output += "}";
    }
    output += "]";
    return output;
}

/// 队列项：ImageFrame 为检测/像素路径所需；CameraFrame 在光学 frame_id 可解析时由 Ros2ImageBridge 零拷贝附带，
/// 供后续前视检测/几何/OpenVINS 使用。当前 AprilTag 路径只用 image，不改变检测语义。
struct QueuedImage {
    ImageFrame image;
    std::optional<CameraFrame> camera;
};

/// 有界图像队列（容量 8，DropOldest）：满时覆盖最旧帧并累计 overflowDropped。
/// push 由 ROS executor 回调线程调用；pop 由单个消费线程调用；requestStop 后 pop 立即返回 false，
/// 剩余帧在生产者停止后由 discardRemaining() 计数并清空。
class ImageQueue {
public:
    explicit ImageQueue(std::size_t capacity) : capacity_(capacity) {}

    void push(QueuedImage frame) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.size() >= capacity_) {
                queue_.pop_front();
                ++overflowDropped_;
            }
            queue_.push_back(std::move(frame));
        }
        condition_.notify_one();
    }

    /// 返回 false 表示已请求停止（即使队列仍有帧，也退出消费；剩余帧由 discardRemaining 计数）。
    bool pop(QueuedImage& frame) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
        if (stopping_) {
            return false;
        }
        frame = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    void requestStop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        condition_.notify_all();
    }

    /// 生产者已停止后调用：统计并丢弃队列中尚未消费的帧。
    std::uint64_t discardRemaining() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto count = static_cast<std::uint64_t>(queue_.size());
        queue_.clear();
        discardedAtStop_ += count;
        return count;
    }

    [[nodiscard]] std::uint64_t overflowDropped() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return overflowDropped_;
    }

    [[nodiscard]] std::uint64_t discardedAtStop() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return discardedAtStop_;
    }

    [[nodiscard]] std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

private:
    std::size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<QueuedImage> queue_;
    bool stopping_{false};
    std::uint64_t overflowDropped_{0};
    std::uint64_t discardedAtStop_{0};
};

struct StreamCounts {
    std::uint64_t received{0};
    std::uint64_t delivered{0};
    std::uint64_t deliveredWithoutFrameId{0};
    std::uint64_t droppedZeroTimestamp{0};
    std::uint64_t droppedFutureTimestamp{0};
    std::uint64_t droppedInvalidTimestamp{0};
    std::uint64_t droppedUnsupportedEncoding{0};
    std::uint64_t droppedInvalidFrame{0};
    std::uint64_t handlerErrors{0};
};

struct SourceSummary {
    StreamCounts bridge;
    std::uint64_t overflowDropped{0};
    std::uint64_t discardedAtStop{0};
    std::uint64_t processed{0};
    std::uint64_t detections{0};
    std::uint64_t framesWithDetections{0};
    std::uint64_t processingErrors{0};
    std::uint64_t nonMonotonicSamples{0};

    [[nodiscard]] std::uint64_t dropped() const {
        return bridge.droppedZeroTimestamp + bridge.droppedFutureTimestamp + bridge.droppedInvalidTimestamp +
               bridge.droppedUnsupportedEncoding + bridge.droppedInvalidFrame + bridge.handlerErrors +
               overflowDropped + discardedAtStop;
    }
};

struct SummaryData {
    SourceSummary front;
    SourceSummary down;
    std::uint64_t writeErrors{0};
    std::uint64_t observationsPublished{0};
};

void appendDropReasons(std::string& output, const SourceSummary& source) {
    output += "{\"zeroTimestamp\":" + std::to_string(source.bridge.droppedZeroTimestamp);
    output += ",\"futureTimestamp\":" + std::to_string(source.bridge.droppedFutureTimestamp);
    output += ",\"invalidTimestamp\":" + std::to_string(source.bridge.droppedInvalidTimestamp);
    output += ",\"unsupportedEncoding\":" + std::to_string(source.bridge.droppedUnsupportedEncoding);
    output += ",\"invalidFrame\":" + std::to_string(source.bridge.droppedInvalidFrame);
    output += ",\"handlerError\":" + std::to_string(source.bridge.handlerErrors);
    output += ",\"queueOverflow\":" + std::to_string(source.overflowDropped);
    output += ",\"shutdownDiscard\":" + std::to_string(source.discardedAtStop);
    output += "}";
}

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
StreamCounts convertBridgeStats(const ImageStreamBridgeStats& source) {
    StreamCounts result;
    result.received = source.received;
    result.delivered = source.delivered;
    result.deliveredWithoutFrameId = source.deliveredWithoutFrameId;
    result.droppedZeroTimestamp = source.droppedZeroTimestamp;
    result.droppedFutureTimestamp = source.droppedFutureTimestamp;
    result.droppedInvalidTimestamp = source.droppedInvalidTimestamp;
    result.droppedUnsupportedEncoding = source.droppedUnsupportedEncoding;
    result.droppedInvalidFrame = source.droppedInvalidFrame;
    result.handlerErrors = source.handlerErrors;
    return result;
}
#endif

}  // namespace

Status loadVisionCameraCalibration(const config::ApplicationConfig& applicationConfig,
                                   std::optional<CameraCalibration>& output) {
    output.reset();
    const std::string& calibrationFile = applicationConfig.sensor.cameras.calibrationFile;
    if (calibrationFile.empty()) {
        return Status::ok();  // 未配置：保持既有行为，不要求标定、不伪造。
    }
    CameraCalibrationRequirements requirements;
    // 真实授权路径（Onboard + real_hardware）必须使用 measured 标定；dry_run/仿真/回放/测试只要求 schema/数值合法。
    requirements.requireMeasuredProvenance =
        applicationConfig.mode == config::ApplicationMode::Onboard &&
        applicationConfig.output.authorization == config::OutputAuthorization::RealHardware;
    try {
        CameraCalibration loaded = loadCameraCalibration(calibrationFile, requirements);
        output = std::move(loaded);
        return Status::ok();
    } catch (const std::exception& error) {
        return Status::error(std::string("camera calibration rejected: ") + error.what());
    } catch (...) {
        return Status::error("camera calibration rejected: unknown error");
    }
}

int replayDownFrames() {
#if BB_VISION_APP_OPENCV
    AprilTagDetector detector;
    std::optional<RuntimeTime> lastFrame;
    std::size_t ticks = 0;
    for (std::string line; std::getline(std::cin, line);) {
        const YAML::Node row = YAML::Load(line);
        if (!row.IsMap() || row["detections"] || row["tick"] ||
            static_cast<bool>(row["imagePath"]) != static_cast<bool>(row["imageTimeNs"])) {
            throw std::invalid_argument("expected a tick and an optional imagePath/imageTimeNs pair");
        }
        std::ostringstream out;
        out << "{\"tick\":" << line;
        std::string observations;
        if (row["imagePath"]) {
            const auto stamp = app::offline::readTime(row["imageTimeNs"]);
            const auto now = app::offline::readTime(row["timeNs"]);
            if (stamp > now || (lastFrame && stamp <= *lastFrame)) {
                throw std::invalid_argument("future or non-increasing imageTimeNs");
            }
            lastFrame = stamp;
            const auto path = row["imagePath"].as<std::string>();
            if (!std::filesystem::is_regular_file(path)) {
                throw std::invalid_argument("expected a regular image file");
            }
            const cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);
            if (image.empty() || image.type() != CV_8UC1 || !image.isContinuous()) {
                throw std::invalid_argument("expected a contiguous rectified Mono8 frame");
            }
            ImageFrame frame;
            frame.header.valid = true;
            frame.header.sampleTime = stamp;
            frame.width = static_cast<std::uint32_t>(image.cols);
            frame.height = static_cast<std::uint32_t>(image.rows);
            frame.stride = frame.width;
            frame.encoding = PixelEncoding::Mono8;
            frame.data = std::make_shared<const std::vector<std::uint8_t>>(image.data, image.data + image.total());
            out << ",\"width\":" << frame.width << ",\"height\":" << frame.height;
            for (const auto& detection : detector.detect(frame)) {
                if (!observations.empty()) {
                    observations += ',';
                }
                if (!makeDetectionJson(observations, wallClockNs(), now.nanoseconds(), stamp.nanoseconds(),
                                       "down", detector.name(), detection)) {
                    throw std::runtime_error("invalid detection");
                }
            }
        }
        std::cout << out.str() << ",\"detections\":[" << observations << "]}" << std::endl;
        ++ticks;
    }
    return ticks && std::cin.eof() && std::cout ? 0 : 2;
#else
    return 2;
#endif
}

VisionSelfTestResult runVisionSelfTest() {
    VisionSelfTestResult result;
#if !BB_VISION_APP_OPENCV
    result.ok = false;
    result.json = "{\"selfTest\":\"vision\",\"ok\":false,\"image\":null,\"detections\":[],\"error\":\"vision support not built (BB_BUILD_VISION=OFF or OpenCV unavailable)\"}";
    return result;
#else
    try {
        constexpr int kWidth = 640;
        constexpr int kHeight = 480;
        constexpr int kMarkerSide = 240;
        constexpr int kTagId = 7;
        const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        if (!dictionary) {
            throw std::runtime_error("failed to create tag36h11 dictionary");
        }
        cv::Mat marker;
        cv::aruco::drawMarker(dictionary, kTagId, kMarkerSide, marker, 1);
        if (marker.empty() || marker.cols != kMarkerSide || marker.rows != kMarkerSide || marker.type() != CV_8UC1) {
            throw std::runtime_error("failed to generate tag36h11 ID7 marker image");
        }
        cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(255));
        if (image.empty()) {
            throw std::runtime_error("failed to allocate 640x480 grayscale test image");
        }
        marker.copyTo(image(cv::Rect((kWidth - kMarkerSide) / 2, (kHeight - kMarkerSide) / 2, kMarkerSide, kMarkerSide)));

        ImageFrame frame;
        frame.header.valid = true;
        frame.header.sampleTime = RuntimeTime::fromNanoseconds(0);
        frame.width = static_cast<std::uint32_t>(kWidth);
        frame.height = static_cast<std::uint32_t>(kHeight);
        frame.stride = static_cast<std::uint32_t>(kWidth);
        frame.encoding = PixelEncoding::Mono8;
        frame.data = std::make_shared<const std::vector<std::uint8_t>>(
            image.data, image.data + static_cast<std::size_t>(image.total()));

        AprilTagDetector detector;
        const std::vector<Detection> detections = detector.detect(frame);
        bool passed = detections.size() == 1;
        std::string errorMessage;
        if (!passed) {
            errorMessage = "expected exactly one tag36h11 ID7 detection; got " + std::to_string(detections.size());
        } else {
            const Detection& detection = detections.front();
            if (detection.tagId != kTagId) {
                errorMessage = "expected tagId 7; got " + std::to_string(detection.tagId);
            } else if (detection.label != kDictionaryName) {
                errorMessage = "expected label tag36h11; got " + detection.label;
            } else if (detection.confidence != 0.0f) {
                errorMessage = "expected confidence 0 (not provided by ArUco); got " +
                               formatJsonNumber(static_cast<double>(detection.confidence));
            } else {
                std::string corners;
                if (!appendCornersJson(corners, detection)) {
                    errorMessage = "detected corners contain non-finite values";
                }
            }
            passed = errorMessage.empty();
        }

        std::string json = "{\"selfTest\":\"vision\",\"ok\":";
        json += passed ? "true" : "false";
        json += ",\"detector\":\"";
        json += detector.name();
        json += "\",\"image\":{\"width\":640,\"height\":480,\"encoding\":\"Mono8\",\"dictionary\":\"tag36h11\",\"tagId\":7,\"markerSidePx\":240}";
        json += ",\"detections\":" + selfTestDetectionsJson(detections);
        json += ",\"error\":";
        json += passed ? "null" : jsonString(errorMessage);
        json += "}";
        result.json = std::move(json);
        result.ok = passed;
    } catch (const std::exception& error) {
        result.ok = false;
        result.json = "{\"selfTest\":\"vision\",\"ok\":false,\"image\":null,\"detections\":[],\"error\":" +
                      jsonString(error.what()) + "}";
    } catch (...) {
        result.ok = false;
        result.json = "{\"selfTest\":\"vision\",\"ok\":false,\"image\":null,\"detections\":[],\"error\":\"unknown error\"}";
    }
    return result;
#endif
}

struct VisionApplication::Impl {
    enum class State : std::uint8_t { Idle, Starting, Running, Stopping, Stopped };

    config::ApplicationConfig config;
    std::filesystem::path outputDirectory;
    int argc{0};
    const char* const* argv{nullptr};
    std::filesystem::path detectionsFile;
    std::filesystem::path summaryFile;

    std::atomic<State> state{State::Idle};
    std::shared_ptr<RealClock> clock;
    std::optional<CameraCalibration> cameraCalibration;  ///< 可选：启动前严格加载；未配置为 nullopt。
#if BB_VISION_APP_OPENCV
    std::unique_ptr<AprilTagDetector> detector;
#endif
    std::string detectorName{kDetectorName};

    ImageQueue frontQueue{kImageQueueCapacity};
    ImageQueue downQueue{kImageQueueCapacity};
    std::thread tagThread;
    std::thread detectionThread;

    std::mutex outputMutex;
    std::ofstream detectionsOut;
    mutable std::mutex logMutex;

    std::atomic<std::uint64_t> frontProcessed{0};
    std::atomic<std::uint64_t> downProcessed{0};
    std::atomic<std::uint64_t> downDetections{0};
    std::atomic<std::uint64_t> downFramesWithDetections{0};
    std::atomic<std::uint64_t> frontProcessingErrors{0};
    std::atomic<std::uint64_t> downProcessingErrors{0};
    std::atomic<std::uint64_t> writeErrors{0};
    std::atomic<std::uint64_t> observationsPublished{0};
    std::atomic<std::uint64_t> frontNonMonotonicSamples{0};
    std::atomic<std::uint64_t> downNonMonotonicSamples{0};
    std::atomic<bool> writeErrorLogged{false};
    std::atomic<bool> detectionErrorLogged{false};

    std::int64_t startedWallNs{0};
    std::int64_t startedRuntimeNs{0};
    std::int64_t finishedWallNs{0};
    std::int64_t finishedRuntimeNs{0};

    StreamCounts frontBridge;
    StreamCounts downBridge;

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
    std::unique_ptr<Ros2ImageBridge> bridge;
#endif

    Impl(config::ApplicationConfig sourceConfig, std::filesystem::path sourceOutputDirectory, int sourceArgc,
         const char* const* sourceArgv)
        : config(std::move(sourceConfig)),
          outputDirectory(std::move(sourceOutputDirectory)),
          argc(sourceArgc),
          argv(sourceArgv),
          detectionsFile(outputDirectory / "detections.jsonl"),
          summaryFile(outputDirectory / "vision_summary.json") {}

    void logInfo(const std::string& message) const {
        std::lock_guard<std::mutex> lock(logMutex);
        std::cout << "[bb_vision] " << message << std::endl;
    }

    void logError(const std::string& message) const {
        std::lock_guard<std::mutex> lock(logMutex);
        std::cerr << "[bb_vision] error: " << message << std::endl;
    }

    Status start();
    void tagLoop();
    void frontLoop();
    [[nodiscard]] SourceSummary collectSource(const ImageQueue& queue, const StreamCounts& bridgeCounts,
                                              std::uint64_t processed, std::uint64_t detections,
                                              std::uint64_t framesWithDetections, std::uint64_t errors,
                                              std::uint64_t nonMonotonic) const;
    [[nodiscard]] SummaryData collectSummary() const;
    [[nodiscard]] VisionStats buildStats(const SummaryData& data) const;
    [[nodiscard]] std::string buildSummaryJson(const SummaryData& data) const;
    bool writeSummaryFile(const std::string& json) const;
    [[nodiscard]] Status failStart(const std::string& message);
    void shutdown();
};
Status VisionApplication::Impl::start() {
    if (!config.sensor.cameras.enabled) {
        return Status::error("vision disabled by config");
    }
    if (state.load(std::memory_order_acquire) == State::Running) {
        return Status::ok();
    }
    // 可选相机标定：必须在创建输出目录、ROS 桥与线程之前严格加载；失败不留任何资源/不初始化 ROS。
    // Onboard + RealHardware 要求 provenance=measured；非 measured 由 loadVisionCameraCalibration 明确拒绝。
    const Status cameraCalibrationStatus = loadVisionCameraCalibration(config, cameraCalibration);
    if (!cameraCalibrationStatus) {
        return cameraCalibrationStatus;
    }
#if !BB_VISION_APP_OPENCV
    return Status::error("vision is not available: built without OpenCV/vision support (BB_BUILD_VISION=OFF)");
#endif
#if !defined(BB_BUILD_ROS2) || !BB_BUILD_ROS2
    return Status::error("vision normal mode requires ROS 2 (BB_BUILD_ROS2=ON); only --self-test is available in this build");
#endif
    State expected = State::Idle;
    if (!state.compare_exchange_strong(expected, State::Starting)) {
        if (expected == State::Running) {
            return Status::ok();
        }
        return Status::error("vision application cannot be started from current state");
    }
    startedWallNs = wallClockNs();
    try {
        // 相机标定状态与回退 frame_id 语义必须可审计：有标定记录版本/来源/相机；无标定明确记录未配置，不伪造。
        if (cameraCalibration.has_value()) {
            const CameraCalibration& calibration = *cameraCalibration;
            logInfo("camera calibration: version=" + calibration.version +
                    " provenance=" + std::string(toString(calibration.provenance)) +
                    " measured=" + (calibration.isMeasured() ? "true" : "false") +
                    " cameras=left:" + calibration.left.frameId + ",right:" + calibration.right.frameId +
                    " image=" + std::to_string(calibration.imageWidth) + "x" +
                    std::to_string(calibration.imageHeight) +
                    " baseline_m=" + formatJsonNumber(calibration.baselineM) +
                    " file=" + config.sensor.cameras.calibrationFile);
        } else {
            logInfo("camera calibration not configured (sensor.cameras.calibration_file empty); "
                    "camera geometry/OpenVINS calibration unavailable (not fabricated)");
        }
        logInfo("camera frame_id fallback=" +
                (config.sensor.cameras.frameId.empty() ? std::string("<none>") : config.sensor.cameras.frameId) +
                " (used only when ROS Image header.frame_id is empty; both empty => legacy unframed ImageFrame, "
                "counted unframedDelivered)");
        if (outputDirectory.empty()) {
            return failStart("output directory must not be empty");
        }
        std::error_code createError;
        std::filesystem::create_directories(outputDirectory, createError);
        std::error_code statusError;
        const bool isDirectory = std::filesystem::is_directory(outputDirectory, statusError);
        if (createError || statusError || !isDirectory) {
            const std::string detail = createError ? createError.message()
                                                   : (statusError ? statusError.message() : std::string("not a directory"));
            return failStart("cannot use output directory '" + outputDirectory.string() + "': " + detail);
        }
        {
            std::lock_guard<std::mutex> lock(outputMutex);
            detectionsOut.open(detectionsFile, std::ios::out | std::ios::trunc);
            if (!detectionsOut.is_open()) {
                return failStart("cannot open detections file '" + detectionsFile.string() + "' for writing");
            }
        }
        clock = std::make_shared<RealClock>();
        startedRuntimeNs = clock->now().nanoseconds();
#if BB_VISION_APP_OPENCV
        detector = std::make_unique<AprilTagDetector>(AprilTagDetectorConfig{kDictionaryName, {}});
        detectorName = detector->name();
#else
        return failStart("vision is not available: built without OpenCV/vision support");
#endif

#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
        // 先创建桥（订阅回调只做校验/时间映射/入队），消费者线程随后启动；队列在消费者启动前的短暂窗口也受容量 8 约束。
        Ros2ImageBridgeOptions bridgeOptions;
        bridgeOptions.argc = argc;
        bridgeOptions.argv = argv;
        bridgeOptions.nodeName = "bb_vision";
        bridgeOptions.frontTopic = config.sensor.cameras.frontTopic;
        bridgeOptions.downTopic = config.sensor.cameras.downTopic;
        bridgeOptions.observationsTopic = kObservationsTopic;
        // 可选回退光学帧：ROS Image header.frame_id 为空时使用；为空则由桥按 legacy unframed 交付并计数。
        bridgeOptions.frontFrameId = config.sensor.cameras.frameId;
        bridgeOptions.downFrameId = config.sensor.cameras.frameId;
        bridgeOptions.clock = clock;
        // IncomingImage -> QueuedImage：ImageFrame 与可选 CameraFrame 零拷贝移交（共享 header/data，不复制像素）。
        bridge = std::make_unique<Ros2ImageBridge>(
            std::move(bridgeOptions),
            [this](IncomingImage incoming) {
                frontQueue.push(QueuedImage{std::move(incoming.image), std::move(incoming.camera)});
            },
            [this](IncomingImage incoming) {
                downQueue.push(QueuedImage{std::move(incoming.image), std::move(incoming.camera)});
            });
        const Status bridgeStatus = bridge->start();
        if (!bridgeStatus) {
            return failStart(bridgeStatus.message());
        }
#endif
        tagThread = std::thread([this]() { tagLoop(); });
        detectionThread = std::thread([this]() { frontLoop(); });
        state.store(State::Running, std::memory_order_release);

        logInfo("started: config=" + config.configPath + " cameras.enabled=true front_topic=" +
                config.sensor.cameras.frontTopic + " down_topic=" + config.sensor.cameras.downTopic +
                " queue_capacity=" + std::to_string(kImageQueueCapacity) + " queue_policy=drop_oldest" +
                " camera_calibration=" + (cameraCalibration.has_value() ? "configured" : "not_configured"));
        logInfo("down detector=" + detectorName + " dictionary=" + kDictionaryName +
                " label=" + kDictionaryName + " acceptedIds=all (no ID filter configured)");
        logInfo(std::string(kFrontDetectorNotConfigured) +
                "; front view thread runs frame statistics/health only; no front detections are written or published");
        logInfo("detections=" + detectionsFile.string() + " summary=" + summaryFile.string());
        logInfo("observations topic=" + std::string(kObservationsTopic) +
                " type=std_msgs/msg/String consumedByCore=false");
        return Status::ok();
    } catch (const std::exception& error) {
        return failStart(std::string("vision startup failed: ") + error.what());
    } catch (...) {
        return failStart("vision startup failed: unknown error");
    }
}

void VisionApplication::Impl::tagLoop() {
    bool hasLastSample = false;
    std::int64_t lastSampleNs = 0;
    for (;;) {
        QueuedImage queued;
        if (!downQueue.pop(queued)) {
            break;
        }
        // CameraFrame（若可解析 frame_id）随队列零拷贝携带；当前 AprilTag 检测只用 ImageFrame 像素，
        // 不改变自检/检测语义；后续 PnP/几何可直接使用 queued.camera 与启动时加载的标定。
        const ImageFrame& frame = queued.image;
        downProcessed.fetch_add(1, std::memory_order_relaxed);
        try {
            const std::int64_t sampleNs = frame.header.sampleTime.nanoseconds();
            if (hasLastSample && sampleNs < lastSampleNs) {
                downNonMonotonicSamples.fetch_add(1, std::memory_order_relaxed);
            }
            hasLastSample = true;
            lastSampleNs = sampleNs;

            std::vector<Detection> detections;
#if BB_VISION_APP_OPENCV
            try {
                detections = detector->detect(frame);
            } catch (...) {
                downProcessingErrors.fetch_add(1, std::memory_order_relaxed);
                if (!detectionErrorLogged.exchange(true, std::memory_order_relaxed)) {
                    logError("AprilTagDetector threw; frame skipped");
                }
                continue;
            }
#else
            continue;  // 无 OpenCV/vision 支持时不会进入正常模式，这里显式跳过以免引用未构建的检测器。
#endif
            if (detections.empty()) {
                continue;  // 无命中不写记录、不发布，仅计数。
            }
            downFramesWithDetections.fetch_add(1, std::memory_order_relaxed);
            // wall/runtime 均为本帧检测完成、准备写记录时的时刻；sample 为图像曝光/采样时域（桥映射所得）。
            const std::int64_t runtimeNs = clock->now().nanoseconds();
            const std::int64_t wallNs = wallClockNs();
            for (const Detection& detection : detections) {
                std::string line;
                if (!makeDetectionJson(line, wallNs, runtimeNs, sampleNs, "down", detectorName, detection)) {
                    downProcessingErrors.fetch_add(1, std::memory_order_relaxed);
                    if (!detectionErrorLogged.exchange(true, std::memory_order_relaxed)) {
                        logError("detection had non-finite fields; record skipped");
                    }
                    continue;
                }
                bool writeOk = false;
                {
                    std::lock_guard<std::mutex> lock(outputMutex);
                    if (detectionsOut.is_open()) {
                        detectionsOut << line << "\n";
                        detectionsOut.flush();
                        writeOk = detectionsOut.good();
                    }
                }
                if (!writeOk) {
                    writeErrors.fetch_add(1, std::memory_order_relaxed);
                    if (!writeErrorLogged.exchange(true, std::memory_order_relaxed)) {
                        logError("failed to write detections file '" + detectionsFile.string() + "'");
                    }
                }
                downDetections.fetch_add(1, std::memory_order_relaxed);
#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
                if (bridge && bridge->publishObservation(line)) {
                    observationsPublished.fetch_add(1, std::memory_order_relaxed);
                }
#endif
            }
        } catch (...) {
            downProcessingErrors.fetch_add(1, std::memory_order_relaxed);
            if (!detectionErrorLogged.exchange(true, std::memory_order_relaxed)) {
                logError("unexpected error while processing down-view frame");
            }
        }
    }
}

/// DetectionThread：消费前视图并只维护帧统计/健康（sample 时间单调性、处理计数）。
/// 前视 radar 七点/装甲板传统检测未可靠迁移，明确不运行检测器、不产生 Detection、不写假记录。
void VisionApplication::Impl::frontLoop() {
    bool hasLastSample = false;
    std::int64_t lastSampleNs = 0;
    for (;;) {
        QueuedImage queued;
        if (!frontQueue.pop(queued)) {
            break;
        }
        // 前视仅统计/健康；CameraFrame 接口已随队列就绪（queued.camera），前视检测上下文仍缺，不伪造检测。
        const ImageFrame& frame = queued.image;
        frontProcessed.fetch_add(1, std::memory_order_relaxed);
        const std::int64_t sampleNs = frame.header.sampleTime.nanoseconds();
        if (hasLastSample && sampleNs < lastSampleNs) {
            frontNonMonotonicSamples.fetch_add(1, std::memory_order_relaxed);
        }
        hasLastSample = true;
        lastSampleNs = sampleNs;
    }
}

SourceSummary VisionApplication::Impl::collectSource(const ImageQueue& queue, const StreamCounts& bridgeCounts,
                                  std::uint64_t processed, std::uint64_t detections,
                                  std::uint64_t framesWithDetections, std::uint64_t errors,
                                  std::uint64_t nonMonotonic) const {
    SourceSummary source;
    source.bridge = bridgeCounts;
    source.overflowDropped = queue.overflowDropped();
    source.discardedAtStop = queue.discardedAtStop();
    source.processed = processed;
    source.detections = detections;
    source.framesWithDetections = framesWithDetections;
    source.processingErrors = errors;
    source.nonMonotonicSamples = nonMonotonic;
    return source;
}

SummaryData VisionApplication::Impl::collectSummary() const {
    StreamCounts frontBridgeCounts = frontBridge;
    StreamCounts downBridgeCounts = downBridge;
#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
    if (bridge) {
        const Ros2ImageBridgeStats live = bridge->stats();
        frontBridgeCounts = convertBridgeStats(live.front);
        downBridgeCounts = convertBridgeStats(live.down);
    }
#endif
    SummaryData data;
    data.front = collectSource(frontQueue, frontBridgeCounts, frontProcessed.load(std::memory_order_relaxed), 0, 0,
                               frontProcessingErrors.load(std::memory_order_relaxed),
                               frontNonMonotonicSamples.load(std::memory_order_relaxed));
    data.down = collectSource(downQueue, downBridgeCounts, downProcessed.load(std::memory_order_relaxed),
                              downDetections.load(std::memory_order_relaxed),
                              downFramesWithDetections.load(std::memory_order_relaxed),
                              downProcessingErrors.load(std::memory_order_relaxed),
                              downNonMonotonicSamples.load(std::memory_order_relaxed));
    data.writeErrors = writeErrors.load(std::memory_order_relaxed);
    data.observationsPublished = observationsPublished.load(std::memory_order_relaxed);
    return data;
}

VisionStats VisionApplication::Impl::buildStats(const SummaryData& data) const {
    VisionStats stats;
    const std::uint64_t frontDropped = data.front.dropped();
    const std::uint64_t downDropped = data.down.dropped();
    stats.frontFramesReceived = data.front.bridge.received;
    stats.frontFramesDropped = frontDropped;
    stats.frontFramesProcessed = data.front.processed;
    stats.downFramesReceived = data.down.bridge.received;
    stats.downFramesDropped = downDropped;
    stats.downFramesProcessed = data.down.processed;
    stats.downDetections = data.down.detections;
    stats.framesReceived = stats.frontFramesReceived + stats.downFramesReceived;
    stats.framesDropped = frontDropped + downDropped;
    stats.framesProcessed = data.front.processed + data.down.processed;
    stats.detections = data.down.detections;
    stats.framesWithDetections = data.down.framesWithDetections;
    stats.processingErrors = data.front.processingErrors + data.down.processingErrors;
    stats.writeErrors = data.writeErrors;
    stats.observationsPublished = data.observationsPublished;
    return stats;
}

std::string VisionApplication::Impl::buildSummaryJson(const SummaryData& data) const {
    const std::uint64_t frontDropped = data.front.dropped();
    const std::uint64_t downDropped = data.down.dropped();
    const std::uint64_t totalReceived = data.front.bridge.received + data.down.bridge.received;
    const std::uint64_t totalDropped = frontDropped + downDropped;
    const std::uint64_t totalProcessed = data.front.processed + data.down.processed;
    const std::uint64_t zeroDropped =
        data.front.bridge.droppedZeroTimestamp + data.down.bridge.droppedZeroTimestamp;
    const std::uint64_t futureDropped =
        data.front.bridge.droppedFutureTimestamp + data.down.bridge.droppedFutureTimestamp;
    const std::uint64_t invalidTimestampDropped =
        data.front.bridge.droppedInvalidTimestamp + data.down.bridge.droppedInvalidTimestamp;
    const std::uint64_t unsupportedEncodingDropped =
        data.front.bridge.droppedUnsupportedEncoding + data.down.bridge.droppedUnsupportedEncoding;
    const std::uint64_t invalidFrameDropped =
        data.front.bridge.droppedInvalidFrame + data.down.bridge.droppedInvalidFrame;
    const std::uint64_t handlerErrorDropped = data.front.bridge.handlerErrors + data.down.bridge.handlerErrors;
    const std::uint64_t queueOverflowDropped = data.front.overflowDropped + data.down.overflowDropped;
    const std::uint64_t shutdownDiscardDropped = data.front.discardedAtStop + data.down.discardedAtStop;

    std::string out;
    out.reserve(2048);
    out += "{";
    out += "\"schema\":\"bb.vision.summary.v1\"";
    out += ",\"configPath\":" + jsonString(config.configPath);
    out += ",\"outputDirectory\":" + jsonString(outputDirectory.string());
    out += ",\"detectionsFile\":" + jsonString(detectionsFile.string());
    out += ",\"summaryFile\":" + jsonString(summaryFile.string());
    out += ",\"camerasEnabled\":";
    out += config.sensor.cameras.enabled ? "true" : "false";
    out += ",\"cameraCalibration\":{\"configured\":";
    if (cameraCalibration.has_value()) {
        const CameraCalibration& calibration = *cameraCalibration;
        out += "true";
        out += ",\"version\":" + jsonString(calibration.version);
        out += ",\"provenance\":" + jsonString(toString(calibration.provenance));
        out += ",\"measured\":";
        out += calibration.isMeasured() ? "true" : "false";
        out += ",\"leftFrameId\":" + jsonString(calibration.left.frameId);
        out += ",\"rightFrameId\":" + jsonString(calibration.right.frameId);
        out += ",\"imageWidth\":" + std::to_string(calibration.imageWidth);
        out += ",\"imageHeight\":" + std::to_string(calibration.imageHeight);
        out += ",\"baselineM\":" + formatJsonNumber(calibration.baselineM);
    } else {
        out += "false";
    }
    out += ",\"frameIdFallback\":" + jsonString(config.sensor.cameras.frameId) + "}";
    out += ",\"frontDetectorNotConfigured\":true";
    out += ",\"queueCapacity\":" + std::to_string(kImageQueueCapacity);
    out += ",\"queuePolicy\":\"drop_oldest\"";
    out += ",\"startedWallTimestampNs\":" + std::to_string(startedWallNs);
    out += ",\"startedRuntimeTimestampNs\":" + std::to_string(startedRuntimeNs);
    out += ",\"finishedWallTimestampNs\":" + std::to_string(finishedWallNs);
    out += ",\"finishedRuntimeTimestampNs\":" + std::to_string(finishedRuntimeNs);
    out += ",\"framesReceived\":" + std::to_string(totalReceived);
    out += ",\"framesDropped\":" + std::to_string(totalDropped);
    out += ",\"framesProcessed\":" + std::to_string(totalProcessed);
    out += ",\"detections\":" + std::to_string(data.down.detections);
    out += ",\"framesWithDetections\":" + std::to_string(data.down.framesWithDetections);
    out += ",\"processingErrors\":" +
           std::to_string(data.front.processingErrors + data.down.processingErrors);
    out += ",\"writeErrors\":" + std::to_string(data.writeErrors);
    out += ",\"observationsPublished\":" + std::to_string(data.observationsPublished);
    out += ",\"dropReasons\":{";
    out += "\"zeroTimestamp\":" + std::to_string(zeroDropped);
    out += ",\"futureTimestamp\":" + std::to_string(futureDropped);
    out += ",\"invalidTimestamp\":" + std::to_string(invalidTimestampDropped);
    out += ",\"unsupportedEncoding\":" + std::to_string(unsupportedEncodingDropped);
    out += ",\"invalidFrame\":" + std::to_string(invalidFrameDropped);
    out += ",\"handlerError\":" + std::to_string(handlerErrorDropped);
    out += ",\"queueOverflow\":" + std::to_string(queueOverflowDropped);
    out += ",\"shutdownDiscard\":" + std::to_string(shutdownDiscardDropped);
    out += "}";
    out += ",\"sources\":{\"front\":{";
    out += "\"detector\":\"not_configured\",\"status\":\"statistics_only\",\"message\":";
    out += jsonString(kFrontDetectorNotConfigured);
    out += ",\"framesReceived\":" + std::to_string(data.front.bridge.received);
    out += ",\"cameraFrames\":" +
           std::to_string(data.front.bridge.delivered - data.front.bridge.deliveredWithoutFrameId);
    out += ",\"unframedDelivered\":" + std::to_string(data.front.bridge.deliveredWithoutFrameId);
    out += ",\"framesDropped\":" + std::to_string(frontDropped);
    out += ",\"framesProcessed\":" + std::to_string(data.front.processed);
    out += ",\"detections\":0";
    out += ",\"dropReasons\":";
    appendDropReasons(out, data.front);
    out += ",\"nonMonotonicSampleTimestamps\":" + std::to_string(data.front.nonMonotonicSamples);
    out += "},\"down\":{";
    out += "\"detector\":" + jsonString(detectorName);
    out += ",\"label\":" + jsonString(kDictionaryName);
    out += ",\"framesReceived\":" + std::to_string(data.down.bridge.received);
    out += ",\"cameraFrames\":" +
           std::to_string(data.down.bridge.delivered - data.down.bridge.deliveredWithoutFrameId);
    out += ",\"unframedDelivered\":" + std::to_string(data.down.bridge.deliveredWithoutFrameId);
    out += ",\"framesDropped\":" + std::to_string(downDropped);
    out += ",\"framesProcessed\":" + std::to_string(data.down.processed);
    out += ",\"detections\":" + std::to_string(data.down.detections);
    out += ",\"framesWithDetections\":" + std::to_string(data.down.framesWithDetections);
    out += ",\"dropReasons\":";
    appendDropReasons(out, data.down);
    out += ",\"nonMonotonicSampleTimestamps\":" + std::to_string(data.down.nonMonotonicSamples);
    out += "}}";
    out += ",\"observations\":{\"topic\":" + jsonString(kObservationsTopic) +
           ",\"type\":\"std_msgs/msg/String\",\"consumedByCore\":false,\"enabled\":";
#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
    out += "true";
#else
    out += "false";
#endif
    out += "}";
    out += "}";
    return out;
}

bool VisionApplication::Impl::writeSummaryFile(const std::string& json) const {
    std::ofstream output(summaryFile, std::ios::out | std::ios::trunc);
    if (!output.is_open()) {
        return false;
    }
    output << json << "\n";
    output.flush();
    return output.good();
}

Status VisionApplication::Impl::failStart(const std::string& message) {
    frontQueue.requestStop();
    downQueue.requestStop();
    if (tagThread.joinable()) {
        tagThread.join();
    }
    if (detectionThread.joinable()) {
        detectionThread.join();
    }
#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
    if (bridge) {
        bridge->stop();
        bridge.reset();
    }
#endif
    frontQueue.discardRemaining();
    downQueue.discardRemaining();
    {
        std::lock_guard<std::mutex> lock(outputMutex);
        if (detectionsOut.is_open()) {
            detectionsOut.flush();
            detectionsOut.close();
        }
    }
    state.store(State::Stopped, std::memory_order_release);
    return Status::error(message);
}

void VisionApplication::Impl::shutdown() {
    // 1) 通知消费者退出并 join；停止标志置位后不再处理新帧，当前帧处理完即退出。
    frontQueue.requestStop();
    downQueue.requestStop();
    if (tagThread.joinable()) {
        tagThread.join();
    }
    if (detectionThread.joinable()) {
        detectionThread.join();
    }
    // 2) 消费者已退出后才停 ROS 输入桥：取消 executor 并在不持锁的情况下 join 自旋线程，确保不再有回调入队。
#if defined(BB_BUILD_ROS2) && BB_BUILD_ROS2
    if (bridge) {
        bridge->stop();
        const Ros2ImageBridgeStats bridgeStats = bridge->stats();
        frontBridge = convertBridgeStats(bridgeStats.front);
        downBridge = convertBridgeStats(bridgeStats.down);
        bridge.reset();
    }
#endif
    // 3) 生产者已停止，丢弃并统计队列中剩余帧（保证 received = dropped + processed 可对账）。
    frontQueue.discardRemaining();
    downQueue.discardRemaining();
    // 4) 关闭检测记录文件，写 summary JSON 并打印一行汇总日志。
    {
        std::lock_guard<std::mutex> lock(outputMutex);
        if (detectionsOut.is_open()) {
            detectionsOut.flush();
            detectionsOut.close();
        }
    }
    finishedRuntimeNs = clock ? clock->now().nanoseconds() : 0;
    finishedWallNs = wallClockNs();
    const std::string summary = buildSummaryJson(collectSummary());
    const bool wrote = writeSummaryFile(summary);
    logInfo("summary " + summary);
    if (!wrote) {
        logError("failed to write summary file '" + summaryFile.string() + "'");
    }
}

VisionApplication::VisionApplication(config::ApplicationConfig config, std::filesystem::path outputDirectory,
                                     int argc, const char* const* argv)
    : impl_(std::make_unique<Impl>(std::move(config), std::move(outputDirectory), argc, argv)) {}

VisionApplication::~VisionApplication() { stop(); }

Status VisionApplication::start() { return impl_->start(); }

void VisionApplication::stop() {
    Impl::State expected = Impl::State::Running;
    if (impl_->state.compare_exchange_strong(expected, Impl::State::Stopping)) {
        impl_->shutdown();
        impl_->state.store(Impl::State::Stopped, std::memory_order_release);
        return;
    }
    if (expected == Impl::State::Idle) {
        impl_->state.store(Impl::State::Stopped, std::memory_order_release);
    }
}

bool VisionApplication::isRunning() const {
    return impl_->state.load(std::memory_order_acquire) == Impl::State::Running;
}

bool VisionApplication::camerasEnabled() const { return impl_->config.sensor.cameras.enabled; }

bool VisionApplication::hasCameraCalibration() const { return impl_->cameraCalibration.has_value(); }

const std::filesystem::path& VisionApplication::outputDirectory() const { return impl_->outputDirectory; }

std::filesystem::path VisionApplication::detectionsPath() const { return impl_->detectionsFile; }

std::filesystem::path VisionApplication::summaryPath() const { return impl_->summaryFile; }

VisionStats VisionApplication::stats() const { return impl_->buildStats(impl_->collectSummary()); }

std::string VisionApplication::summaryJson() const { return impl_->buildSummaryJson(impl_->collectSummary()); }

}  // namespace boomBirds