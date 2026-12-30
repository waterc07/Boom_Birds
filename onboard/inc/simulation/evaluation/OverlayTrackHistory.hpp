#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::evaluation {

/// 旧 rmuc2027_overlays.FrontTracks 的纯跟踪状态输入；像素坐标 (u,v)，5 元组点携带上一帧 (prev_u,prev_v)。
struct OverlayTrackPoint {
    int code{0};
    double u{0.0};
    double v{0.0};
    bool hasPrevious{false};
    double prevU{0.0};
    double prevV{0.0};
};

/// 旧状态字典的只读投影（t 秒、epoch 整数或缺失、track_status、tracks、lost_tracks、fresh）。
struct OverlayTrackState {
    bool hasTime{false};
    double tS{0.0};
    std::optional<std::int64_t> epoch;
    std::string trackStatus{"legacy"};
    std::vector<OverlayTrackPoint> tracks;
    std::vector<int> lostTracks;
    bool fresh{false};
};

/// 旧 update 记录的 tracks_*.json 字段（不含图像像素）；图像叠图本身未迁移。
struct OverlayTrackRecord {
    double tS{0.0};
    std::optional<std::int64_t> epoch;
    std::string trackStatus{"paused"};
    int count{0};
    std::vector<OverlayTrackPoint> tracks;
    std::vector<int> lostTracks;
    bool fresh{false};
};

/// 旧 FrontTracks.update 的纯状态机：按帧维护同一轮 OpenVINS 的像素足迹。
/// 断流/重启（epoch 变化、时间非前进、间隔 >0.25 s）清空旧路径，不跨轮连线；seed/imu_only 不生成新路径；
/// stale 回复丢弃；路径最多保留最近 6 个旧点 + 当前点（7 点）。只更新内存，不改图像或估计器输入。
class OverlayTrackHistory {
public:
    void update(double tS, const std::optional<OverlayTrackState>& state);
    [[nodiscard]] const std::map<int, std::vector<std::pair<double, double>>>& paths() const { return paths_; }
    [[nodiscard]] const OverlayTrackRecord& record() const { return record_; }

private:
    bool hasEpoch_{false};
    bool hasTime_{false};
    std::int64_t epoch_{0};
    double lastTimeS_{0.0};
    std::map<int, std::vector<std::pair<double, double>>> paths_;
    OverlayTrackRecord record_;
};

}  // namespace boomBirds::evaluation
