#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "navigation/mapping/MappingTypes.hpp"

namespace boomBirds::navigation {

/// 回波栅格分辨率。Sparse16 对应旧 resolution=16：允许单格簇且新航迹初始未确认；
/// Dense32 对应旧默认 resolution=32：单格簇被跳过且新航迹创建即 confirmed=true。
enum class EchoGridResolution : std::uint8_t {
    Sparse16 = 16,
    Dense32 = 32,
};

[[nodiscard]] inline bool isSparseEchoResolution(EchoGridResolution resolution) noexcept {
    return resolution == EchoGridResolution::Sparse16;
}

/// EchoMap 的有界配置；所有上限都是显式拒绝阈值，不静默截断输入或输出。
struct EchoConfig {
    std::size_t maxTracks{512};             ///< 同时存活航迹上限
    std::size_t maxCloudPoints{65536};      ///< 单帧原始回波点上限
    std::size_t maxSurfacePoints{1000000};  ///< 调用方静态表面点上限
    std::size_t maxSamplesPerTrack{128};    ///< 每航迹最近 0.35 s 内的观测簇上限
    std::size_t maxHistoryPerTrack{128};    ///< 每航迹最近 0.70 s 内的关联历史上限
    std::size_t maxPredictedPoints{200000}; ///< 单次 predict 展开的障碍包络点上限
    double maxAbsCoordinateM{10000.0};      ///< 云/表面点坐标绝对值上限（<= 1e7），防止栅格索引溢出
};

/// 单帧回波观测（ENU 米、秒）。cloudEnuM 为空表示遮挡/本帧无回波，不会清空未过期航迹；
/// boundary 为空表示无边缘信息，否则必须与 cloudEnuM 等长，非 0 表示该原始点位于视场边缘。
/// stampSeconds 必须非降（允许同刻多次 update，以复现旧 dt=0 语义），回退整帧被拒绝。
struct EchoObservation {
    double stampSeconds{0.0};
    Vec2 sensorPositionEnuM{Vec2::Zero()};
    std::vector<Vec2> cloudEnuM;
    std::vector<std::uint8_t> boundary;
};

/// 航迹摘要。centerEnuM 是含旧 12 cm 前向关联偏移的估计中心；hitEnuM 是最近一簇的包围盒中心。
/// observationCount 沿用旧 n 语义：仅非 clipped 观测递增，clipped 帧只外推 center、延长寿命并保留样本。
struct EchoTrack {
    std::uint32_t id{0};
    Vec2 centerEnuM{Vec2::Zero()};
    Vec2 velocityEnuMps{Vec2::Zero()};
    Vec2 hitEnuM{Vec2::Zero()};
    double lastObservationTimeSeconds{0.0};
    std::uint32_t observationCount{0};
    std::uint32_t cellCount{0};
    bool confirmed{false};
    bool clipped{false};
};

/// 一次观测的 7 cm 去重栅格中心列表（ENU 米），按 (cellX, cellY) 升序。
/// clipped 记录该次观测是否含视场边缘点，供占用栅格查询保留边缘语义（旧 samples 未存该位）。
struct EchoTrackSample {
    double stampSeconds{0.0};
    std::vector<Vec2> cellsEnuM;
    bool clipped{false};
};

/// 关联测量历史：measurementEnuM = hitEnuM + 12 cm * unit(hitEnuM - sensorPositionEnuM)。
struct EchoHistoryEntry {
    double stampSeconds{0.0};
    Vec2 measurementEnuM{Vec2::Zero()};
};

/// 航迹查询快照；ageSeconds = 查询时间 - lastObservationTimeSeconds。
struct EchoTrackSnapshot {
    EchoTrack track;
    double ageSeconds{0.0};
    std::vector<EchoTrackSample> samples;
    std::vector<EchoHistoryEntry> history;
};

/// 单帧 update 结果。status 非 ok 时 EchoMap 状态（航迹、ID、最后更新时间）保持不变。
struct EchoUpdateResult {
    MappingStatus status;
    std::size_t inputPointCount{0};
    std::size_t surfaceFilteredCount{0};
    std::size_t keptPointCount{0};
    std::size_t uniqueCellCount{0};
    std::size_t groupCount{0};
    std::size_t skippedSingletonGroupCount{0};
    std::size_t createdTrackCount{0};
    std::size_t updatedTrackCount{0};
    std::size_t expiredTrackCount{0};
};

/// predict 结果：pointsEnuM 为旧 EchoMap.predict 的障碍包络点（6.5 cm 步长网格，按航迹顺序、
/// 每航迹 x 外层 y 内层排列）。查询时间非法/回退或点数超限时 status 非 ok 且 points 为空。
struct EchoPrediction {
    MappingStatus status;
    std::vector<Vec2> pointsEnuM;
};

/// 航迹快照查询结果；包含所有存活航迹（含未确认），与 predict 的“仅可预测航迹”不同。
struct EchoTrackQuery {
    MappingStatus status;
    std::vector<EchoTrackSnapshot> tracks;
};

/// 旧 rmuc2027_echo_map.EchoMap 的 C++ 迁移：7 cm 回波去重、静态表面过滤、连通聚类、
/// 航迹确认/过期、遮挡保留最后观测、有限时长外推与障碍包络生成。
/// 线程模型：非线程安全；由单一控制/感知线程持有并串行调用。静态表面点在构造时建立索引，
/// 之后只读。所有坐标为场地 ENU 米，时间为秒。
class EchoMap {
public:
    /// surfacePointsEnuM 由调用方提供（旧 crossSection 的 CAD 投影不在本类内做，不读取 CAD 文件或仿真真值）。
    /// 非有限/越界表面点、非法 resolution（仅 16/32）或非法配置抛 std::invalid_argument。
    explicit EchoMap(std::vector<Vec2> surfacePointsEnuM,
                     EchoGridResolution resolution = EchoGridResolution::Dense32,
                     EchoConfig config = {});

    /// 处理一帧回波。先校验全部输入，再在副本上修剪/关联/更新，成功后才提交；
    /// 非有限、时间回退、边界长度不符、坐标越界、容量超限均返回错误且不改变已有状态。
    [[nodiscard]] EchoUpdateResult update(const EchoObservation& observation);

    /// 生成障碍包络点：仅 confirmed 航迹；age >= 1.6 s 过期、n<2 且 age>0.15 s 跳过；
    /// 速度仅在 n>=3 时外推，外推因子 min(0.9, age+0.8) 有上限；观察盒至少中心 ±0.18 m，
    /// 采样点覆盖最近 0.35 s 的样本并叠加 4.5 cm 余量。observedAfter 给定时仅返回最后观测晚于它的航迹。
    /// 时间非有限、早于最后 update 或 observedAfter 非有限 -> 错误结果。
    [[nodiscard]] EchoPrediction predict(double tSeconds,
                                         std::optional<double> observedAfterSeconds = std::nullopt) const;

    /// 存活航迹快照：age 按各自的 confirmed/unconfirmed 生命周期（1.6 s / 0.13 s）过滤；
    /// 包含未确认航迹；observedAfter 语义与 predict 相同。查询时间校验同上。
    [[nodiscard]] EchoTrackQuery trackSnapshots(
        double tSeconds, std::optional<double> observedAfterSeconds = std::nullopt) const;

    [[nodiscard]] EchoGridResolution resolution() const noexcept { return resolution_; }
    [[nodiscard]] bool sparse() const noexcept { return isSparseEchoResolution(resolution_); }
    [[nodiscard]] std::size_t surfacePointCount() const noexcept { return surfacePointCount_; }
    [[nodiscard]] const EchoConfig& config() const noexcept { return config_; }
    [[nodiscard]] std::optional<double> lastUpdateTimeSeconds() const noexcept { return lastUpdateTimeSeconds_; }
    [[nodiscard]] std::size_t trackCount() const noexcept { return tracks_.size(); }

    /// 清空航迹/最后更新时间/ID 计数，保留静态表面索引；用于任务或会话重置。
    void reset() noexcept;

private:
    struct TrackState {
        EchoTrack track;
        std::vector<EchoTrackSample> samples;
        std::vector<EchoHistoryEntry> history;
    };

    [[nodiscard]] bool isNearStaticSurface(const Vec2& pointEnuM) const;
    [[nodiscard]] MappingStatus validateQueryTime(double tSeconds,
                                                  std::optional<double> observedAfterSeconds) const;

    EchoGridResolution resolution_{EchoGridResolution::Dense32};
    EchoConfig config_{};
    std::size_t surfacePointCount_{0};
    /// 静态表面点空间哈希：键 = floor(coord / 0.075)，查询只扫描 3x3 邻格，距离阈值 0.075 m。
    std::map<std::pair<std::int64_t, std::int64_t>, std::vector<Vec2>> surfaceCells_;
    std::vector<TrackState> tracks_;
    std::uint32_t nextTrackId_{0};
    std::optional<double> lastUpdateTimeSeconds_;
};

}  // namespace boomBirds::navigation
