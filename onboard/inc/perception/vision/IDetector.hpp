#pragma once

#include <array>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"
#include "perception/vision/ImageFrame.hpp"

namespace boomBirds {

/// 通用检测结果。confidence 为 0 表示后端未提供置信度，不得伪造；cornersPx 为图像像素角点（左上起顺时针）。
struct Detection {
    std::string label;
    float confidence{0.0f};
    std::array<Vec2, 4> cornersPx{};
    int tagId{-1};
};

/// 传统视觉/检测器接口。实现必须只读 ImageFrame，不修改共享像素缓冲；线程安全由调用方保证（通常各线程独占实例）。
class IDetector {
public:
    virtual ~IDetector() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual std::vector<Detection> detect(const ImageFrame& frame) = 0;
};

}  // namespace boomBirds
