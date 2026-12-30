#pragma once

#include <string>
#include <vector>

#include "perception/vision/IDetector.hpp"

namespace boomBirds {

/// 推理后端替换接口，为后续 YOLO/RKNN 预留。当前仓库没有正式模型、参数和验收数据，不提供虚假推理实现。
/// 后端实现必须返回与 IDetector 相同的像素坐标语义，并明确 modelVersion/输入尺寸约束。
class IInferenceEngine {
public:
    virtual ~IInferenceEngine() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual std::string modelVersion() const = 0;
    [[nodiscard]] virtual std::vector<Detection> infer(const ImageFrame& frame) = 0;
};

}  // namespace boomBirds
