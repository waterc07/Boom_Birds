#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "common/types/Geometry.hpp"
#include "navigation/mapping/EchoMap.hpp"
#include "navigation/mapping/MappingTypes.hpp"

namespace boomBirds::navigation {

/// 障碍地图配置：echo 透传给 EchoMap；maxOccupancyCells 限制单次查询展开的 7 cm 占用栅格数。
struct ObstacleMapConfig {
    EchoConfig echo{};
    std::size_t maxOccupancyCells{100000};
};

/// 避障/规划使用的航迹 DTO（ENU 米、秒）。positionEnuM 是估计中心（含旧 12 cm 前向偏移），
/// hitEnuM 是最近观测包围盒中心；ageSeconds = 查询时刻 - 最后观测时刻。
struct ObstacleTrack {
    std::uint32_t id{0};
    Vec2 positionEnuM{Vec2::Zero()};
    Vec2 velocityEnuMps{Vec2::Zero()};
    Vec2 hitEnuM{Vec2::Zero()};
    double ageSeconds{0.0};
    double lastObservationTimeSeconds{0.0};
    std::uint32_t observationCount{0};
    std::uint32_t cellCount{0};
    bool confirmed{false};
    bool clipped{false};
};

/// 7 cm 观测占用栅格单元：中心 = (cellX, cellY) * 0.07 m（ENU）。
/// 只来自存活航迹最近 0.35 s 的已观测去重栅格（含未确认航迹），不是预测包络。
struct ObstacleGridCell {
    std::int64_t cellX{0};
    std::int64_t cellY{0};
    Vec2 centerEnuM{Vec2::Zero()};
    double lastObservationTimeSeconds{0.0};
    std::uint32_t trackId{0};
    bool clipped{false};
};

/// 一次查询的完整障碍视图：预测包络点、活跃航迹、观测占用栅格。三者同一时刻 t 与 observedAfter 过滤。
struct ObstacleSnapshot {
    double timestampSeconds{0.0};
    /// 供 EGO/绕行使用的障碍包络点（旧 EchoMap.predict 输出；仅可预测航迹）。
    std::vector<Vec2> obstaclePointsEnuM;
    /// 存活航迹（含未确认）；confirmed=false 的航迹不进入 obstaclePointsEnuM。
    std::vector<ObstacleTrack> tracks;
    /// 7 cm 观测占用栅格，按 (cellX, cellY) 升序；同格取最后观测时刻，同刻取较小 trackId 并 OR clipped。
    std::vector<ObstacleGridCell> occupancy;
};

/// 与 EchoUpdateResult 相同的单帧结果；保留独立别名便于上层按障碍地图语义引用。
using ObstacleUpdateResult = EchoUpdateResult;

struct ObstacleSnapshotResult {
    MappingStatus status;
    ObstacleSnapshot snapshot;
};

/// 最近障碍查询结果（对预测包络点求最近距离）；无包络点时 found=false 且 status.ok()。
struct NearestObstacleResult {
    MappingStatus status;
    bool found{false};
    double distanceM{0.0};
    Vec2 nearestPointEnuM{Vec2::Zero()};
};

/// 到线段 [segmentStart, segmentEnd] 的最近障碍距离结果；obstaclePointEnuM 为取得最小距离的包络点。
struct ObstacleSegmentDistanceResult {
    MappingStatus status;
    bool found{false};
    double distanceM{0.0};
    Vec2 obstaclePointEnuM{Vec2::Zero()};
};

/// 回波地图之上的障碍查询门面：封装 EchoMap，向 A3 避障/规划与 lead 集成提供稳定 DTO。
/// 输入统一为秒与 ENU 米；非法/非单调/非有限输入通过返回 status 显式拒绝，不抛异常、不静默降级。
/// 线程模型：非线程安全，与 EchoMap 一样由单一控制/感知线程串行调用。
class ObstacleMap {
public:
    /// staticSurfaceEnuM 由调用方提供（不读取旧 CAD 文件或仿真真值）；非法配置抛 std::invalid_argument。
    explicit ObstacleMap(std::vector<Vec2> staticSurfaceEnuM,
                         EchoGridResolution resolution = EchoGridResolution::Dense32,
                         ObstacleMapConfig config = {});

    /// 处理一帧回波（可为空云=遮挡）。失败时地图状态不变。
    [[nodiscard]] ObstacleUpdateResult update(const EchoObservation& observation);

    /// 同一时刻 t 的包络点/航迹/占用栅格快照。t 非有限或早于最后 update、observedAfter 非有限、
    /// 占用栅格或包络点超限时返回错误（snapshot 为空）。
    [[nodiscard]] ObstacleSnapshotResult snapshot(
        double tSeconds, std::optional<double> observedAfterSeconds = std::nullopt) const;

    /// 查询点到预测障碍包络点的最近欧氏距离（米）。position 非有限 -> NonFinitePosition。
    [[nodiscard]] NearestObstacleResult nearestObstacle(
        const Vec2& positionEnuM, double tSeconds,
        std::optional<double> observedAfterSeconds = std::nullopt) const;

    /// 查询预测障碍包络点到线段 [a,b] 的最近距离（米），对应旧 nearestPoint(self.dynamic,a,b).min()。
    /// 线段端点非有限 -> NonFinitePosition；无包络点时 found=false。
    [[nodiscard]] ObstacleSegmentDistanceResult nearestObstacleToSegment(
        const Vec2& segmentStartEnuM, const Vec2& segmentEndEnuM, double tSeconds,
        std::optional<double> observedAfterSeconds = std::nullopt) const;

    /// 清空航迹/时间/ID，保留静态表面索引与配置。
    void reset() noexcept { map_.reset(); }

    [[nodiscard]] const EchoMap& echoMap() const noexcept { return map_; }
    [[nodiscard]] EchoGridResolution resolution() const noexcept { return map_.resolution(); }
    [[nodiscard]] std::optional<double> lastUpdateTimeSeconds() const noexcept {
        return map_.lastUpdateTimeSeconds();
    }
    [[nodiscard]] const ObstacleMapConfig& config() const noexcept { return config_; }

private:
    EchoMap map_;
    ObstacleMapConfig config_;
};

}  // namespace boomBirds::navigation
