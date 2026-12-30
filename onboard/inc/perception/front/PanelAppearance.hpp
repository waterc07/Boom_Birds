#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "perception/vision/ImageFrame.hpp"

namespace boomBirds::front {

/// 旧 evaluation/scene_review._descriptor 的 432 维外观描述子：
/// 将灰度图缩到 64x48，再对亮度/局部对比度/|Sobel dx|/|Sobel dy| 各缩到 12x9 并归一化拼接（4*108）。
/// 仅做离线描述子匹配；不依赖参考图片目录、不读 PNG、不调用检测推理。
inline constexpr std::size_t kAppearanceThumbWidth = 64;
inline constexpr std::size_t kAppearanceThumbHeight = 48;
inline constexpr std::size_t kAppearanceDescriptorLength = 432;
using AppearanceDescriptor = std::array<double, kAppearanceDescriptorLength>;

/// 将 ImageFrame（Mono8/Rgb8/Bgr8）转为 64x48 灰度缩略图并计算描述子；非法帧返回 nullopt。
/// 与旧 _descriptor(cv2.resize(gray,(64,48),INTER_AREA)) 同口径；本函数不判断场景类别/阈值。
[[nodiscard]] std::optional<AppearanceDescriptor> computeAppearanceDescriptor(const ImageFrame& frame);

/// 描述子余弦相似度，裁剪到 [0,1]（旧 classify 的 clip(bank @ query, 0, 1) 口径）。
[[nodiscard]] double appearanceScore(const AppearanceDescriptor& first, const AppearanceDescriptor& second) noexcept;

struct AppearanceReference {
    std::string label;
    AppearanceDescriptor descriptor{};
};

struct AppearanceMatch {
    std::string label;
    double score{0.0};
};

/// 旧 inspectionView 的整景描述子初筛核心：在参考描述子库中取最高分，最高分 < minimumScore 则拒绝。
/// 默认 0.75 对应旧 inspectionView 的 scenes@query 初筛；旧 classify 的 0.78/margin 与面板模板细匹配未迁移。
[[nodiscard]] std::optional<AppearanceMatch> bestAppearanceMatch(const std::vector<AppearanceReference>& references,
                                                                const AppearanceDescriptor& query,
                                                                double minimumScore = 0.75);

}  // namespace boomBirds::front
