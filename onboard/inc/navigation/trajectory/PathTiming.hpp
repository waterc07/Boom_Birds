#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::navigation {

/// 轨迹时间重定时/采样的输入契约错误。非法输入显式抛错，不做静默修正。
class TrajectoryError : public std::invalid_argument {
public:
    explicit TrajectoryError(const std::string& message) : std::invalid_argument(message) {}
};

/// 路径时间序列 DTO（旧 Python path dict 的 t/p/v/a）。
/// 时间单位秒且严格递增；p/v/a 为场地 ENU 米、米/秒、米/秒²。
struct PathSamples {
    std::vector<double> t;
    std::vector<Vec3> p;
    std::vector<Vec3> v;
    std::vector<Vec3> a;

    [[nodiscard]] std::size_t size() const noexcept { return t.size(); }
    [[nodiscard]] bool empty() const noexcept { return t.empty(); }

    /// 校验非空、四组等长、全部有限、时间严格递增；失败抛 TrajectoryError。
    void validate() const;
};

enum class PathField : std::uint8_t { Position = 0, Velocity = 1, Acceleration = 2 };

/// 三维线性采样（完整 ENU 三分量），时间早于起点或晚于终点时夹到端点；
/// NaN 时间、空/非法路径抛 TrajectoryError。
[[nodiscard]] Vec3 samplePathVector(const PathSamples& path, double tSeconds, PathField field);

/// 线性采样 ENU 水平位置/速度/加速度（返回 x/y，与旧 samplePath 一致）。
/// 时间早于起点或晚于终点时夹到端点；NaN 时间、空/非法路径抛 TrajectoryError。
[[nodiscard]] Vec2 samplePath(const PathSamples& path, double tSeconds, PathField field);

// 巡航/障碍限速（旧 navigation/rmuc2027_avoid.py 的 cruise_limit/modeLimit）。
// 速度 m/s，距离 m，减速度 m/s²；r = v*delay + v²/(2a) <= maxRange - reserve。
inline constexpr double kCruiseDecelerationMps2 = 3.6;
inline constexpr double kCruiseResponseDelayS = 0.25;
inline constexpr double kCruiseReserveM = 0.75;
inline constexpr double kCustomBoxSpeedCapMps = 2.295;

/// 最大允许制动巡航速度（m/s）。maxRangeM 必须有限；范围较小时返回 0。
[[nodiscard]] double cruiseLimit(double maxRangeM = 2.30);
/// TMF 分区 16/32 对应的巡航限速（m/s）；其它分辨率抛 TrajectoryError。
[[nodiscard]] double modeLimit(int tmfZonesPerSide = 32);
/// 障碍模式限速（m/s）：自定义箱体再压到 2.295 m/s（旧 obstacleSpeed）。
[[nodiscard]] double obstacleSpeed(int tmfZonesPerSide, bool customBoxes);
struct ObstacleOptions {
    int tmfZonesPerSide{32};
    bool customBoxes{false};
};
[[nodiscard]] double obstacleSpeed(const ObstacleOptions& options);

// 与旧 path_timing.py 一致的物理限值。
inline constexpr double kTurnThrustLimit = 3.50;     // .94a + 1.2v 的水平范数上限（m/s²）
inline constexpr double kTurnDragGain = 1.2;          // 水平阻力项系数（1/s）
inline constexpr double kTurnThrustGain = 0.94;       // 桨盘法向/推力映射系数
inline constexpr double kDockFinalSpeedMps = 0.18;     // 降落末速上限（m/s）
inline constexpr double kDockRampMaxDurationS = 1.1;   // 末段降速窗口上限（s）
inline constexpr double kCruiseMiddleMinDurationS = 5.0;
inline constexpr double kCruiseMiddleAccelLimitMps2 = 3.50;

/// 转向重定时：只延长时间，p 不变；v*=scale，a*=scale²，使 .94a+1.2v 水平范数 <= 3.50。
/// 已满足时原样返回；即使 scale->0 仍不可行返回 nullopt；输入非法抛 TrajectoryError。
[[nodiscard]] std::optional<PathSamples> retimeTurn(const PathSamples& path);

/// 降落降速：保持几何，在末段至多 1.1 s 内把末速平滑降到 0.18 m/s 以下，再做转向重定时。
/// 末速已 <=0.18 m/s 时等价于 retimeTurn；输入非法抛 TrajectoryError。
[[nodiscard]] std::optional<PathSamples> retimeDock(const PathSamples& path);

/// 中段巡航：时长 >=5 s 时依次尝试 factor .90/.60/.30 的正弦速率曲线，保证水平速度 <= vmax、
/// 水平加速度 <=3.50、.94a+1.2v <=3.50，起止 v/a 不变、p 不变；都不满足或时长 <5 s 时原样返回。
/// vmaxMps 必须有限且 >0，否则抛 TrajectoryError。
[[nodiscard]] PathSamples cruiseMiddle(const PathSamples& path, double vmaxMps);

/// 沿轨进度补偿（旧 legClock）：刹车后落后时最多回退 0.9*dt 的沿轨时间。
/// dt<=0 或空路径返回 age（旧语义）；非有限输入抛 TrajectoryError。
[[nodiscard]] double legClock(const PathSamples& path, double ageSeconds, double dtSeconds,
                              const Vec2& positionEnuM);

/// 手动航段中部前向回波侧向补点：保留原始点，仅对沿轨 along∈(0.60, length-0.65) 且
/// 横向 |side|<0.60 m 的回波在 ±0.07/0.14/0.21 m 复制。长度 <1.4 m 或云为空时原样返回。
[[nodiscard]] std::vector<Vec2> lateralClearance(const std::vector<Vec2>& cloud,
                                                 const Vec2& startEnuM, const Vec2& goalEnuM);

struct ShadowVolumeOptions {
    /// 上次采纳样条的水平位置序列（ENU m）；仅用于选择横向偏置/换轨侧；nullptr 表示无旧样条。
    const std::vector<Vec2>* previousPath{nullptr};
    /// 灯靶扫掠点（水平 ENU m）；仅用于与盲区一侧的窄缝合并；nullptr 表示无扫掠数据。
    const std::vector<Vec2>* sweep{nullptr};
};

/// 沿航段补齐近障背后的盲区（旧 shadowVolume）。只追加阴影点，不删除原始回波；
/// 纯 Eigen 暴力最近点替代 scipy.cKDTree，结果按旧算法顺序（先原云，再网格，再换轨外扩）。
/// unit 必须为单位向量（|norm-1|<=1e-6），length>0；非法输入抛 TrajectoryError。
[[nodiscard]] std::vector<Vec2> shadowVolume(const std::vector<Vec2>& cloud, const Vec2& originEnuM,
                                             const Vec2& unit, double lengthM,
                                             const ShadowVolumeOptions& options = {});

/// 方向突变检测（旧 abruptTurn）：在 0.28/0.55 s 前瞻处比较新旧样条速度方向，
/// ||v||*||old||>0.08 且 old·v < .76*scale 时判为突变。
[[nodiscard]] bool abruptTurn(const PathSamples& path, const PathSamples& previous, double ageSeconds,
                              double elapsedSeconds);

}  // namespace boomBirds::navigation
