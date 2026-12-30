#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::navigation {

/// 7 cm 回波栅格边长（米），与旧 rmuc2027_echo_map.EchoMap 的 .07 一致。
/// 栅格索引为 round(coord / 0.07)，中心为 index * 0.07；EchoMap 与 ObstacleMap 共用该定义。
inline constexpr double kEchoCellSizeM = 0.07;
/// 静态表面过滤阈值（米）：原始回波到最近静态表面点距离 <= 0.075 时视为 CAD 静态回波并剔除。
inline constexpr double kStaticSurfaceFilterDistanceM = 0.075;
/// 航迹生命周期（秒），按“当前时间 - 最后观测时间”计算，达到阈值即过期（严格小于才保留）。
inline constexpr double kConfirmedTrackLifetimeS = 1.6;
inline constexpr double kUnconfirmedTrackLifetimeS = 0.13;

/// 导航映射输入错误。update 以返回值显式拒绝且保持内部状态不变；查询同样返回状态而非静默降级。
enum class MappingError : std::uint8_t {
    None = 0,
    NonFiniteTime,
    NonMonotonicTime,
    NonFinitePosition,
    NonFiniteYaw,
    NonFiniteCloudPoint,
    NonFiniteMotion,
    CoordinateOutOfRange,
    BoundarySizeMismatch,
    CapacityExceeded,
    InvalidConfiguration,
    InvalidRotation,
    InvalidDepthFrame,
    InvalidZoneMask,
    UnsupportedEncoding,
    NoValidMeasurement,
};

[[nodiscard]] const char* toString(MappingError error);

struct MappingStatus {
    MappingError error{MappingError::None};
    std::string reason;

    [[nodiscard]] bool ok() const noexcept { return error == MappingError::None; }
    [[nodiscard]] static MappingStatus success() { return MappingStatus{}; }
    [[nodiscard]] static MappingStatus failure(MappingError errorCode, std::string why) {
        return MappingStatus{errorCode, std::move(why)};
    }
};

/// 点到线段 [start,end] 的最短欧氏距离（米）。退化线段按到 start 的距离处理；
/// 与旧 nearestPoint 的 max(1e-8, d·d) 分母一致。非有限输入抛 std::invalid_argument。
[[nodiscard]] double distanceToSegment(const Vec2& pointEnuM, const Vec2& segmentStartEnuM,
                                       const Vec2& segmentEndEnuM);

/// 对每个点返回到线段 [start,end] 的最短距离（米），顺序与输入一致。非有限输入抛 std::invalid_argument。
[[nodiscard]] std::vector<double> nearestPointDistances(const std::vector<Vec2>& pointsEnuM,
                                                        const Vec2& segmentStartEnuM,
                                                        const Vec2& segmentEndEnuM);

}  // namespace boomBirds::navigation
