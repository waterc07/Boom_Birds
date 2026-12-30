#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "common/types/Status.hpp"
#include "config/ApplicationConfig.hpp"
#include "perception/camera/CameraCalibration.hpp"

namespace boomBirds {

/// --self-test 结果。json 为单行 JSON（成功/失败均带 ok 字段），由 bb_vision_main 原样打印。
struct VisionSelfTestResult {
    bool ok{false};
    std::string json;
};

/// 无 ROS 自检：OpenCV 生成 640x480 灰度 tag36h11 ID7 测试图，经 AprilTagDetector 检出并输出 JSON。
/// 仅使用 AprilTagDetector 与 OpenCV，不初始化 rclcpp、不读取配置、不写 detections 文件。
[[nodiscard]] VisionSelfTestResult runVisionSelfTest();

/// 逐行读取离线下视帧及同一时钟域的任务输入，输出 bb_tag_replay 接收的 JSONL。
int replayDownFrames();

/// 依据应用配置加载可选相机标定（供 bb_vision 启动前调用与单测）：
/// - sensor.cameras.calibration_file 为空 → 未配置：output=nullopt、返回 ok（保持既有行为，不要求标定、不伪造）。
/// - 非空 → loadCameraCalibration 严格加载（schema/provenance/K/D/尺寸/基线等）。
/// - mode=Onboard 且 output.authorization=RealHardware 时要求 provenance=measured；非 measured 明确拒绝。
/// 失败返回清晰 Status（含 camera calibration rejected 与底层 file/key 信息），不抛异常、不创建资源。
[[nodiscard]] Status loadVisionCameraCalibration(const config::ApplicationConfig& applicationConfig,
                                                 std::optional<CameraCalibration>& output);

/// 停止后统计快照：framesReceived = framesDropped + framesProcessed（未处理完的入队帧在停止时计入 dropped）。
struct VisionStats {
    std::uint64_t framesReceived{0};
    std::uint64_t framesDropped{0};
    std::uint64_t framesProcessed{0};
    std::uint64_t detections{0};
    std::uint64_t framesWithDetections{0};
    std::uint64_t processingErrors{0};
    std::uint64_t writeErrors{0};
    std::uint64_t observationsPublished{0};
    std::uint64_t frontFramesReceived{0};
    std::uint64_t frontFramesDropped{0};
    std::uint64_t frontFramesProcessed{0};
    std::uint64_t downFramesReceived{0};
    std::uint64_t downFramesDropped{0};
    std::uint64_t downFramesProcessed{0};
    std::uint64_t downDetections{0};
};

/// bb_vision 视觉进程应用层（不包含进程监督；由 bb_onboard 或测试脚本负责启动/转发信号）。
/// 生命周期：构造 → start()（一次）→ 运行至收到 SIGINT/SIGTERM → stop()（幂等）。
/// - cameras.enabled=false 时 start() 返回错误 "vision disabled by config"；CLI 在调用 start 前打印并退出 0。
/// - 正常模式（BB_BUILD_ROS2=ON）创建 ROS 2 图像桥、前视/下视各一个容量 8 的 DropOldest 队列、
///   TagThread（下视 AprilTag）与 DetectionThread（前视仅统计，检测器未配置）。
/// - 可选相机标定（sensor.cameras.calibration_file）在创建输出目录/ROS 桥/线程前严格加载；
///   Onboard+RealHardware 要求 measured provenance，失败直接返回错误（bb_vision_main exit 2）。
/// - 非 ROS 构建的 start() 返回错误（仅 --self-test 可用）；--self-test 不依赖 ROS。
/// - start()/stop() 只允许由主控线程顺序调用；stop() 不持锁 join executor/消费线程，幂等且可从析构调用。
class VisionApplication {
public:
    /// outputDirectory：CLI --output-dir 优先，否则 config.logging.directory（相对进程工作目录解析由调用方决定）。
    /// argc/argv 仅用于正常模式 rclcpp::init（--ros-args 透传）；可为 0/nullptr。
    VisionApplication(config::ApplicationConfig config, std::filesystem::path outputDirectory,
                      int argc = 0, const char* const* argv = nullptr);
    ~VisionApplication();

    VisionApplication(const VisionApplication&) = delete;
    VisionApplication& operator=(const VisionApplication&) = delete;
    VisionApplication(VisionApplication&&) = delete;
    VisionApplication& operator=(VisionApplication&&) = delete;

    /// 启动正常模式；失败返回错误并清理已创建资源（不可重试，需重启进程）。
    [[nodiscard]] Status start();
    /// 停止（先停消费者、再停 ROS 输入桥，join 后丢弃剩余队列帧），写 vision_summary.json 并打印一行 summary 日志。
    void stop();

    [[nodiscard]] bool isRunning() const;
    [[nodiscard]] bool camerasEnabled() const;
    /// 显式配置的相机标定是否已成功加载（start() 成功后有效；未配置或 start 前为 false）。
    [[nodiscard]] bool hasCameraCalibration() const;
    [[nodiscard]] const std::filesystem::path& outputDirectory() const;
    [[nodiscard]] std::filesystem::path detectionsPath() const;
    [[nodiscard]] std::filesystem::path summaryPath() const;
    /// 统计/摘要用于停止后审计；运行中调用仅作近似快照（不保证与生命周期的并发安全）。
    [[nodiscard]] VisionStats stats() const;
    [[nodiscard]] std::string summaryJson() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds