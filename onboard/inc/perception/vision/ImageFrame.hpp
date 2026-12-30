#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "common/types/DataHeader.hpp"

namespace boomBirds {

enum class PixelEncoding : std::uint8_t {
    Mono8 = 0,
    Rgb8 = 1,
    Bgr8 = 2,
};

/// 不可变图像帧。采集模块写完后只读共享，下游拿 shared_ptr 不重复拷贝像素；
/// header.sampleTime 必须是采集/曝光时域的时间，不得用检测完成时刻替代。
struct ImageFrame {
    DataHeader header;
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t stride{0};  ///< 每行字节数，>= 每像素字节数 * width。
    PixelEncoding encoding{PixelEncoding::Mono8};
    std::shared_ptr<const std::vector<std::uint8_t>> data;

    [[nodiscard]] std::uint32_t bytesPerPixel() const {
        switch (encoding) {
            case PixelEncoding::Mono8: return 1;
            case PixelEncoding::Rgb8:
            case PixelEncoding::Bgr8: return 3;
        }
        return 0;
    }
    [[nodiscard]] bool isValid() const {
        return header.valid && width > 0 && height > 0 && data != nullptr &&
               stride >= width * bytesPerPixel() && data->size() >= stride * height;
    }
};

}  // namespace boomBirds
