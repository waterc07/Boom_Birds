#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::evaluation {

// 旧 flat 轨迹只有位置估计，没有估计航向和锚点。不能代入全姿态通过率。
struct PositionStats {
    std::size_t count{0};
    double xy95M{0};
    double z95M{0};
    double rmse3dM{0};
    double finalXyM{0};
};

[[nodiscard]] PositionStats comparePositions(const std::vector<boomBirds::Vec3>& truth,
                                              const std::vector<boomBirds::Vec3>& estimate);

/// 旧 track_score.compare 输入：生成器真值轨迹（t 秒、ENU m、yaw 度）。
struct TrackTruthSample {
    double timeS{0.0};
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double yawDeg{0.0};
};

/// 旧 track_score.compare 输入：回放输出轨迹（t 秒、ENU m、yaw 度、valid、anchor）；无效帧允许 NaN。
struct TrackEstimateSample {
    double timeS{0.0};
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double yawDeg{0.0};
    bool valid{false};
    int anchor{0};
};

/// 对齐全表的一行（对应旧 compare 返回数组的 15 列；误差单位 m/deg，good 门限 xy<=0.5 m 且 yaw<=5 deg）。
struct TrackScoreRow {
    double timeS{0.0};
    double truthX{0.0};
    double truthY{0.0};
    double truthZ{0.0};
    double truthYawDeg{0.0};
    double estimateX{0.0};
    double estimateY{0.0};
    double estimateZ{0.0};
    double estimateYawDeg{0.0};
    bool valid{false};
    int anchor{0};
    double xyErrorM{0.0};
    double zErrorM{0.0};
    double yawErrorDeg{0.0};
    bool good{false};
};

/// 旧 track_score.stat 统计结果；分位采用 numpy.percentile 默认 linear 插值。
/// 注意换算：coverage=valid/n；pass_rate=good/n（含无效帧分母）；gap=最长连续无效帧数/15（全有效= n/15）。
struct TrackStat {
    std::size_t n{0};
    std::size_t valid{0};
    int good{0};
    int bad{0};
    long long fixes{0};
    double coverage{0.0};
    double passRate{0.0};
    std::optional<double> xy50;
    std::optional<double> xy95;
    std::optional<double> xyMax;
    std::optional<double> z95;
    std::optional<double> yaw95;
    std::optional<double> yawMax;
    std::optional<double> rmse;
    std::optional<double> first;
    double gap{0.0};
    std::optional<double> finalXy;
};

/// 旧 compare：按帧对齐真值与估计，校验时间差<1e-6 s、valid 与有限性自洽，计算 XY/Z/航向误差和 good。
/// 长度不等抛 std::runtime_error("incomplete track")；时间/valid 不一致抛 std::invalid_argument。
[[nodiscard]] std::vector<TrackScoreRow> compareTrack(const std::vector<TrackTruthSample>& truth,
                                                      const std::vector<TrackEstimateSample>& estimate);

/// 旧 stat：对已对齐行做覆盖率/通过率/误差分位/RMSE/首帧/最大缺口/终点误差统计。空输入抛 std::invalid_argument。
[[nodiscard]] TrackStat computeTrackStats(const std::vector<TrackScoreRow>& rows);

}  // namespace boomBirds::evaluation
