#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "perception/tof/Tmf8829Geometry.hpp"

namespace boomBirds {

// 仿真世界用与 TMF 同光心、同视场的 4:3 深度相机采样轴向距离。
class GazeboTmf {
public:
    explicit GazeboTmf(const config::TmfConfig& config);
    [[nodiscard]] std::vector<std::uint8_t> packet(std::span<const std::uint8_t> axialImage,
                                                   std::uint32_t width, std::uint32_t height,
                                                   std::uint32_t step, std::uint64_t sequence) const;

private:
    Tmf8829Geometry geometry_;
};

}  // namespace boomBirds
