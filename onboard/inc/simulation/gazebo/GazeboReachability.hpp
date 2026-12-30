#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::gazebo {

/// 完整场景点云体素验收的网格参数（旧 scene_reachability.GridSpec）。
/// 网格原点为 (-size.x/2, -size.y/2, groundHeightM)，体素索引为 floor((p-origin)/resolution)。
struct GridSpec {
    double resolution{0.1};
    Vec3 sizeM{2.0, 2.0, 2.0};
    double groundHeightM{0.0};
    double inflationM{0.1};
    double ceilingM{1.9};

    /// 体素形状 ceil(size/resolution)（按轴）；非法参数抛 std::invalid_argument。
    [[nodiscard]] std::array<std::size_t, 3> shape() const;
    [[nodiscard]] Vec3 originM() const;
    /// 校验有限值、正分辨率/尺寸、非负膨胀、<=3200 万体素与虚拟顶棚高度。
    void validate() const;
};

enum class ReachabilityVerdict {
    Reachable,
    CornerOnly,
    Disconnected,
    StartOccupied,
    GoalOccupied,
};

[[nodiscard]] std::string_view toString(ReachabilityVerdict verdict);

/// 结果 preserves 旧 JSON 语义：start/goal 占用时 reachable*/tolerance* 为 null。
struct ReachabilityResult {
    Vec3 startM{Vec3::Zero()};
    Vec3 goalM{Vec3::Zero()};
    GridSpec grid;
    std::size_t pointCount{0};
    std::size_t pointsInsideMap{0};
    bool startFree{false};
    bool goalFree{false};
    double goalToleranceM{0.0};
    std::optional<bool> reachable6;
    std::optional<bool> reachable26;
    std::optional<bool> toleranceReachable6;
    std::optional<bool> toleranceReachable26;
    ReachabilityVerdict verdict{ReachabilityVerdict::Disconnected};
    std::string scope;
};

/// 旧 scene_reachability.checkReachability 的纯 C++ 迁移：原始完整点云静态体素连通性验收。
/// 仅用于 SIH/场景验收，不向规划器提供地图或路径。点云非空、有限 Nx3；起终点须在地图索引内。
/// 膨胀为切比雪夫半径 ceil(inflation/resolution)；虚拟顶棚 ceiling > -0.5 时生效，不允许跨越。
[[nodiscard]] ReachabilityResult checkReachability(const std::vector<Vec3>& cloudPoints,
                                                    const Vec3& startM, const Vec3& goalM,
                                                    const GridSpec& grid, double toleranceM);

}  // namespace boomBirds::gazebo
