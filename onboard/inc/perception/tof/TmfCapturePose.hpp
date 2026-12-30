#pragma once

#include <optional>
#include <span>

#include "common/types/DomainTypes.hpp"
#include "common/types/Sample.hpp"

namespace boomBirds {

/// history 按导航发布顺序排列。只在最新连续坐标系内查找，不向两端外推。
/// 位姿属于导航 ENU，时刻来自 TMF 采样头，接收/发布时刻不参与插值。
[[nodiscard]] std::optional<NavigationState> tmfCapturePose(
    std::span<const Sample<NavigationState>> history, const DataHeader& frame);

}  // namespace boomBirds
