#pragma once

#include <array>

#include "common/types/Geometry.hpp"

namespace boomBirds::front {

/// 七点检测结果：像素坐标（图像坐标，x 向右、y 向下，连续像素），contrast 为最小黑白电平差（0..255），
/// span 为第一个点与最后一个点的像素距离。与旧 perception.rmuc2027_radar.Observation 对应。
struct RadarObservation {
    std::array<Vec2, 7> pixels{};
    double contrast{0.0};
    double span{0.0};
};

}  // namespace boomBirds::front
