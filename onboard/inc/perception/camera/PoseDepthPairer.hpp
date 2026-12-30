#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"

namespace boomBirds {

/// 按**观测/采集时间**配对位姿与深度（旧 pose_adapter.PoseAdapter 的纯逻辑部分；不含 ROS/坐标变换）。
/// 默认值取自旧默认：tolerance=0.03 s、poseWait=0.5 s、depthMaxAge=0.5 s、futureTolerance=0.05 s、
/// interpolationMaxGap=0.2 s（pose_timeout_s）、队列 200。三类时间量语义互相独立，不得互相替代。
struct PoseDepthPairingConfig {
    std::int64_t toleranceNs{30'000'000};            ///< 采集时间差容差（pose_depth_tolerance_s）
    std::int64_t poseWaitNs{500'000'000};            ///< pending 深度最长等待（pose_wait_s）
    std::int64_t depthMaxAgeNs{500'000'000};         ///< 配对成功时允许的到达至今年龄（depth_max_age_s）
    std::int64_t futureToleranceNs{50'000'000};      ///< 允许的轻微时钟超前（future_stamp_tolerance_s）
    std::int64_t interpolationMaxGapNs{200'000'000}; ///< 位姿插值最大间隔（pose_interp_max_gap_s）
    std::size_t poseQueueCapacity{200};                ///< 位姿缓冲上限，超限丢最旧
};

enum class PoseDepthPairKind : std::uint8_t { Interpolated = 0, Nearest = 1 };
[[nodiscard]] const char* toString(PoseDepthPairKind kind) noexcept;

struct TimedPose {
    std::int64_t stampNs{0};     ///< 位姿对应的观测时刻
    Vec3 positionWorld{};        ///< T_W_I 平移（米）
    Quaternion orientationWorld{};  ///< T_W_I 旋转（w,x,y,z），单位四元数
    Vec3 linearVelocity{};       ///< IMU 系线速度（原样传递）
    Vec3 angularVelocity{};      ///< IMU 系角速度（原样传递）
};

struct PairedCameraPose {
    std::int64_t observationStampNs{0};  ///< 输出时间戳 = 深度观测时刻（不是位姿/到达时刻）
    Vec3 positionWorld{};
    Quaternion orientationWorld{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    PoseDepthPairKind kind{PoseDepthPairKind::Nearest};
    std::int64_t timeGapNs{0};  ///< 实际参与容差判定的采集时间差（插值取到最近一端距离）
};

struct PoseDepthPairingCounters {
    std::uint64_t pairCount{0};
    std::uint64_t interpolatedCount{0};
    std::uint64_t nearestCount{0};
    std::uint64_t pairRejectCount{0};
    std::uint64_t waitTimeoutCount{0};
    std::uint64_t staleDepthCount{0};
    std::uint64_t gatedPoseCount{0};   ///< 未来时间戳位姿被拒
    std::uint64_t gatedDepthCount{0};  ///< 未来时间戳深度被拒
    std::uint64_t timeRegressionCount{0};
    std::uint64_t poseDropCount{0};
    std::uint64_t invalidPoseCount{0};
    std::uint64_t invalidDepthCount{0};
};

/// 单线程使用：一个实例对应一路位姿 + 一路深度；无内部锁。
class PoseDepthPairer {
public:
    explicit PoseDepthPairer(PoseDepthPairingConfig config = {});

    /// 位姿输入：拒绝非正/未来/倒退时间戳与非有限/非单位姿态；接受的位姿按时间升序追加，超容限丢最旧。
    [[nodiscard]] Status addPose(const TimedPose& pose, std::int64_t nowMonoNs);

    /// 深度观测输入：只保留一个 pending；stamp<=0 拒绝；未来戳拒绝；未配对即被新帧替换计入 waitTimeout。
    [[nodiscard]] Status submitDepth(std::int64_t captureStampNs, std::int64_t nowMonoNs);

    /// 尝试配对（通常在周期 tick 调用，且需要现在时刻判断等待超时/数据过旧）：
    /// - 超 poseWait 先淘汰 pending（之后迟到位姿不会重新激活它）；
    /// - 两侧位姿夹住且间隔 <= interpolationMaxGap 时按采集时刻线性/SLERP 插值；
    /// - 否则取最近位姿；采集时间差 > tolerance 拒绝；
    /// - 到达至今年龄 > depthMaxAge 拒绝；
    /// - 成功返回 obsStamp=捕获时刻的位姿，并清理过旧位姿。
    [[nodiscard]] std::optional<PairedCameraPose> tryPair(std::int64_t nowMonoNs);

    /// 清空缓冲/pending/上次配对记录/提示；累计计数器保留用于诊断。
    void reset();

    [[nodiscard]] const PoseDepthPairingCounters& counters() const noexcept { return counters_; }
    [[nodiscard]] const std::string& lastNote() const noexcept { return lastNote_; }
    [[nodiscard]] std::optional<std::int64_t> lastPairGapNs() const noexcept { return lastPairGapNs_; }
    [[nodiscard]] std::size_t bufferedPoses() const noexcept { return poses_.size(); }
    [[nodiscard]] bool hasPendingDepth() const noexcept { return pending_.has_value(); }
    [[nodiscard]] const PoseDepthPairingConfig& config() const noexcept { return config_; }

private:
    struct PendingDepth {
        std::int64_t captureNs{0};
        std::int64_t receivedNs{0};
    };

    PoseDepthPairingConfig config_;
    std::vector<TimedPose> poses_;
    std::optional<PendingDepth> pending_;
    std::optional<std::int64_t> lastAcceptedPoseNs_;
    std::optional<std::int64_t> lastPairGapNs_;
    std::string lastNote_;
    PoseDepthPairingCounters counters_;
};

}  // namespace boomBirds
