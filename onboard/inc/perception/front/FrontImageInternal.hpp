#pragma once

#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/vision/ImageFrame.hpp"

namespace boomBirds::front::detail {

/// 将 ImageFrame 复制为独立 CV_8UC1（Mono8/Rgb8/Bgr8 -> 灰度）。不修改共享像素；非法帧返回 nullopt。
/// RGB 按旧 processImage 的 RGB2GRAY 转换，BGR 按 BGR2GRAY；不读头文件时间语义。
[[nodiscard]] inline std::optional<cv::Mat> mono8FromFrame(const ImageFrame& frame) {
    const std::uint32_t bpp = frame.bytesPerPixel();
    if (!frame.header.valid || frame.width == 0 || frame.height == 0 || bpp == 0 || frame.data == nullptr) {
        return std::nullopt;
    }
    if (frame.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        frame.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        frame.stride > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        return std::nullopt;
    }
    const std::uint64_t minimumStride = static_cast<std::uint64_t>(frame.width) * bpp;
    if (static_cast<std::uint64_t>(frame.stride) < minimumStride) {
        return std::nullopt;
    }
    const std::uint64_t requiredBytes = static_cast<std::uint64_t>(frame.stride) * frame.height;
    if (frame.data->size() < requiredBytes) {
        return std::nullopt;
    }
    const int width = static_cast<int>(frame.width);
    const int height = static_cast<int>(frame.height);
    if (frame.encoding == PixelEncoding::Mono8) {
        cv::Mat gray(height, width, CV_8UC1);
        for (int row = 0; row < height; ++row) {
            std::memcpy(gray.ptr<std::uint8_t>(row), frame.data->data() + static_cast<std::size_t>(row) * frame.stride,
                        static_cast<std::size_t>(width));
        }
        return gray;
    }
    cv::Mat color(height, width, CV_8UC3);
    const std::size_t rowBytes = static_cast<std::size_t>(width) * 3U;
    for (int row = 0; row < height; ++row) {
        std::memcpy(color.ptr<std::uint8_t>(row), frame.data->data() + static_cast<std::size_t>(row) * frame.stride, rowBytes);
    }
    cv::Mat gray;
    cv::cvtColor(color, gray, frame.encoding == PixelEncoding::Rgb8 ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
    return gray;
}

}  // namespace boomBirds::front::detail
