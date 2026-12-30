#pragma once

#include <memory>
#include <string>
#include <vector>

#include "perception/vision/IDetector.hpp"

namespace boomBirds {

struct AprilTagDetectorConfig {
    std::string dictionary{"tag36h11"};
    std::vector<int> acceptedIds;  ///< 空表示不过滤；非空只返回指定 ID。
};

/// 基于 OpenCV ArUco 的传统 AprilTag/tag36h11 解码器（下视 Tag 任务既有 ID7 契约）。
/// 仅做标识符与角点检测；不输出米制位姿，不判断板平面歧义；位姿/测距融合需另用标定与几何校验。
class AprilTagDetector final : public IDetector {
public:
    explicit AprilTagDetector(AprilTagDetectorConfig config = {});
    ~AprilTagDetector() override;

    AprilTagDetector(const AprilTagDetector&) = delete;
    AprilTagDetector& operator=(const AprilTagDetector&) = delete;

    std::string name() const override;
    std::vector<Detection> detect(const ImageFrame& frame) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds
