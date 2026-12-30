#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>

#include "common/types/Status.hpp"

namespace boomBirds::sitl {

/// 旧 boom_birds_sensing/mavlink_clock.py 的 TIMESYNC 偏移估计纯逻辑移植。
/// 偏移定义（与相机-IMU 时间偏移严格区分）：
///   offset_s = t2 - (t1 + t3) / 2 = PX4 启动时钟 - Companion 单调时钟
///   t_px4_boot_s = t_companion_mono_s + offset_s，因此 t_mono = t_boot - offset。
/// PX4 主动发起（tc1 == 0）只建立粗基线（timesync_unpaired），不得用于给 IMU 打时间戳。
/// 任何失效（无样本/超时/重启/跳变/回显不匹配/高 RTT）都返回原因码，绝不回退到收包时刻。
enum class MavlinkClockReason : std::uint8_t {
    None = 0,
    NoSample = 1,
    Stale = 2,
    HighRtt = 3,
    CompanionBackwards = 4,
    Px4BootBackwards = 5,
    NonPositive = 6,
    Deviation = 7,
    JumpReset = 8,
    Unpaired = 9,
    EchoMismatch = 10,
    OffsetJumpImmediate = 11,
    Px4Restart = 12,
};

[[nodiscard]] const char* toString(MavlinkClockReason reason);

struct MavlinkClockConfig {
    double maxRttS{0.05};          ///< 超过即拒绝该样本（旧 2026-11-10 松绑值）
    double syncTimeoutS{1.5};      ///< 距最后可用配对样本超过该值即失效
    double maxDeviationS{0.05};    ///< 相对当前估计的允许偏离
    std::uint32_t jumpConfirmSamples{3};
    double restartDeviationS{1.0};  ///< 偏离 >= 该值按 PX4 重启/时钟重置立即失效
    std::uint32_t convergeSamples{5};
    double ewmaAlpha{0.2};
    std::uint32_t rttWindow{50};
};

struct MavlinkClockCounters {
    std::uint64_t samplesReceived{0};
    std::uint64_t samplesAccepted{0};
    std::uint64_t rejectedHighRtt{0};
    std::uint64_t rejectedDeviation{0};
    std::uint64_t rejectedBackwards{0};
    std::uint64_t rejectedNonPositive{0};
    std::uint64_t rejectedEchoMismatch{0};
    std::uint64_t outboundRequests{0};
    std::uint64_t filterResets{0};
    std::uint64_t immediateResets{0};
    std::uint64_t px4Restarts{0};
    std::uint64_t ignoredPx4Requests{0};
};

struct MavlinkClockEstimate {
    double offsetS{0.0};
    double rttS{0.0};
    double deviationS{0.0};
    double sampleMonoS{0.0};
};

struct MavlinkClockStats {
    bool locked{false};
    std::string state{"INIT"};  ///< LOCKED / INIT / STALE（与旧 stats 字段同义）
    MavlinkClockReason invalidReason{MavlinkClockReason::NoSample};
    std::optional<double> offsetS;
    std::optional<double> errorBoundS;
    std::optional<double> rttLastS;
    std::optional<double> rttMedianS;
    std::optional<double> rttMaxS;
    std::optional<double> sampleAgeS;
    std::uint64_t samplesAccepted{0};
    bool converged{false};
    std::optional<MavlinkClockReason> lastReason;
    std::uint64_t resetEpoch{0};
    MavlinkClockCounters counters;
};

class MavlinkClockMapper {
public:
    explicit MavlinkClockMapper(MavlinkClockConfig config = {});

    /// 处理一条 TIMESYNC：tc1 为 PX4 启动时钟纳秒（可负，判据是是否为零）；ts1 为回显；
    /// t1MonoS/t3MonoS 为 Companion 单调时钟发送/接收秒；sentNsRaw 为可选精确回显校验。
    /// 返回 None 表示样本被接受；其他原因码表示拒绝（不更新估计）。
    [[nodiscard]] MavlinkClockReason onTimesync(std::int64_t tc1, std::int64_t ts1, double t1MonoS,
                                                double t3MonoS,
                                                std::optional<std::int64_t> sentNsRaw = std::nullopt);

    [[nodiscard]] std::pair<bool, MavlinkClockReason> mappingValid(double nowMonoS) const;
    [[nodiscard]] std::pair<std::optional<double>, MavlinkClockReason> mapBootToMono(
        std::int64_t bootUs, double nowMonoS) const;
    [[nodiscard]] double errorBoundS() const;
    [[nodiscard]] std::optional<double> offsetS() const;
    [[nodiscard]] MavlinkClockStats stats(double nowMonoS) const;
    void noteOutbound();
    [[nodiscard]] std::uint64_t resetEpoch() const { return resetEpoch_; }
    [[nodiscard]] const MavlinkClockConfig& config() const { return config_; }

private:
    void reset(MavlinkClockReason reason, double nowMonoS);

    MavlinkClockConfig config_;
    std::optional<MavlinkClockEstimate> estimate_;
    std::optional<std::int64_t> lastBootNs_;
    std::optional<double> lastResetMonoS_;
    MavlinkClockReason lastResetReason_{MavlinkClockReason::NoSample};
    std::optional<std::int64_t> baselineNs_;
    std::optional<double> baselineMonoS_;
    std::optional<MavlinkClockReason> lastReason_;
    std::deque<double> rtts_;
    std::uint64_t samplesAccepted_{0};
    std::uint32_t highDeviationStreak_{0};
    std::uint64_t resetEpoch_{0};
    MavlinkClockCounters counters_;
};

}  // namespace boomBirds::sitl
