#include "hal/sitl/MavlinkClockMapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace boomBirds::sitl {
namespace {

constexpr double kEchoToleranceS = 0.5;
constexpr std::int64_t kBootBackwardsToleranceNs = 1'000'000;
constexpr std::uint32_t kMaxRttWindow = 10000;

bool finiteNonNegative(double value) {
    return std::isfinite(value) && value >= 0.0;
}

bool finitePositive(double value) {
    return std::isfinite(value) && value > 0.0;
}

bool validConfig(const MavlinkClockConfig& config) {
    return finiteNonNegative(config.maxRttS) && finitePositive(config.syncTimeoutS) &&
           finiteNonNegative(config.maxDeviationS) && finiteNonNegative(config.restartDeviationS) &&
           config.restartDeviationS >= config.maxDeviationS && config.jumpConfirmSamples >= 1U &&
           config.convergeSamples >= 1U && std::isfinite(config.ewmaAlpha) &&
           config.ewmaAlpha >= 0.0 && config.ewmaAlpha <= 1.0 && config.rttWindow >= 2U &&
           config.rttWindow <= kMaxRttWindow;
}

}  // namespace

const char* toString(MavlinkClockReason reason) {
    switch (reason) {
        case MavlinkClockReason::None: return "none";
        case MavlinkClockReason::NoSample: return "no_timesync_sample";
        case MavlinkClockReason::Stale: return "timesync_stale";
        case MavlinkClockReason::HighRtt: return "rtt_too_high";
        case MavlinkClockReason::CompanionBackwards: return "companion_time_backwards";
        case MavlinkClockReason::Px4BootBackwards: return "px4_boot_time_backwards";
        case MavlinkClockReason::NonPositive: return "nonpositive_timestamp";
        case MavlinkClockReason::Deviation: return "offset_deviation";
        case MavlinkClockReason::JumpReset: return "offset_jump_reset";
        case MavlinkClockReason::Unpaired: return "timesync_unpaired";
        case MavlinkClockReason::EchoMismatch: return "echo_mismatch";
        case MavlinkClockReason::OffsetJumpImmediate: return "offset_jump_immediate";
        case MavlinkClockReason::Px4Restart: return "px4_restart";
    }
    return "unknown";
}

MavlinkClockMapper::MavlinkClockMapper(MavlinkClockConfig config) : config_(config) {
    if (!validConfig(config_)) {
        throw std::invalid_argument(
            "MavlinkClockMapper: invalid config (rtt/timeout/deviation/confirmation/alpha/window)");
    }
    rtts_ = std::deque<double>();
}

void MavlinkClockMapper::noteOutbound() { ++counters_.outboundRequests; }

void MavlinkClockMapper::reset(MavlinkClockReason reason, double nowMonoS) {
    estimate_.reset();
    samplesAccepted_ = 0;
    lastResetMonoS_ = nowMonoS;
    lastResetReason_ = reason;
    highDeviationStreak_ = 0;
    ++resetEpoch_;
    ++counters_.filterResets;
    // 注意：不清理 lastBootNs_/rtts_/baseline，旧实现同样只在调用点按需重设 boot 基准。
}

MavlinkClockReason MavlinkClockMapper::onTimesync(std::int64_t tc1, std::int64_t ts1, double t1MonoS,
                                                  double t3MonoS,
                                                  std::optional<std::int64_t> sentNsRaw) {
    ++counters_.samplesReceived;
    if (tc1 == 0) {
        // PX4 主动发起的 TIMESYNC 请求：没有配对，只记录粗基线，不解锁映射。
        ++counters_.ignoredPx4Requests;
        if (!baselineNs_.has_value()) {
            baselineNs_ = ts1;
            baselineMonoS_ = t3MonoS;
        }
        lastReason_ = MavlinkClockReason::NoSample;
        return MavlinkClockReason::NoSample;
    }
    if (ts1 <= 0) {
        lastReason_ = MavlinkClockReason::NonPositive;
        ++counters_.rejectedNonPositive;
        return MavlinkClockReason::NonPositive;
    }
    if (sentNsRaw.has_value() && ts1 != *sentNsRaw) {
        ++counters_.rejectedEchoMismatch;
        lastReason_ = MavlinkClockReason::EchoMismatch;
        return MavlinkClockReason::EchoMismatch;
    }
    const double echoS = static_cast<double>(ts1) * 1.0e-9;
    if (std::abs(echoS - t1MonoS) > kEchoToleranceS) {
        ++counters_.rejectedEchoMismatch;
        lastReason_ = MavlinkClockReason::EchoMismatch;
        return MavlinkClockReason::EchoMismatch;
    }
    if (!std::isfinite(t1MonoS) || !std::isfinite(t3MonoS) || t3MonoS <= t1MonoS) {
        ++counters_.rejectedBackwards;
        lastReason_ = MavlinkClockReason::CompanionBackwards;
        return MavlinkClockReason::CompanionBackwards;
    }
    const double bootS = static_cast<double>(tc1) * 1.0e-9;
    const double rttS = t3MonoS - t1MonoS;
    if (rttS > config_.maxRttS) {
        ++counters_.rejectedHighRtt;
        lastReason_ = MavlinkClockReason::HighRtt;
        return MavlinkClockReason::HighRtt;
    }
    const double offsetS = bootS - (t1MonoS + t3MonoS) / 2.0;
    const std::optional<double> old = estimate_.has_value()
                                         ? std::optional<double>{estimate_->offsetS}
                                         : std::nullopt;
    const double deviationS = old.has_value() ? std::abs(offsetS - *old) : 0.0;

    // 顺序与旧实现一致：先判偏移跳变，再判 boot 时间倒退。大偏离（>= restart_deviation_s）
    // 按 PX4 重启/时钟重置立即失效，不能等连续确认；小偏离需连续 jump_confirm_samples 次。
    if (old.has_value() && deviationS > config_.maxDeviationS) {
        ++highDeviationStreak_;
        if (deviationS >= config_.restartDeviationS) {
            ++counters_.immediateResets;
            reset(MavlinkClockReason::OffsetJumpImmediate, t3MonoS);
            lastBootNs_ = tc1;
        } else if (highDeviationStreak_ >= config_.jumpConfirmSamples) {
            reset(MavlinkClockReason::JumpReset, t3MonoS);
        }
        ++counters_.rejectedDeviation;
        lastReason_ = MavlinkClockReason::Deviation;
        return MavlinkClockReason::Deviation;
    }

    if (lastBootNs_.has_value() && tc1 + kBootBackwardsToleranceNs < *lastBootNs_) {
        ++counters_.px4Restarts;
        reset(MavlinkClockReason::Px4Restart, t3MonoS);
        lastBootNs_ = tc1;
        lastReason_ = MavlinkClockReason::Px4BootBackwards;
        return MavlinkClockReason::Px4BootBackwards;
    }
    lastBootNs_ = tc1;
    highDeviationStreak_ = 0;
    const double smoothed = old.has_value() ? *old + config_.ewmaAlpha * (offsetS - *old) : offsetS;
    estimate_ = MavlinkClockEstimate{smoothed, rttS, deviationS, t3MonoS};
    ++samplesAccepted_;
    ++counters_.samplesAccepted;
    rtts_.push_back(rttS);
    while (rtts_.size() > config_.rttWindow) {
        rtts_.pop_front();
    }
    lastReason_.reset();
    return MavlinkClockReason::None;
}

std::pair<bool, MavlinkClockReason> MavlinkClockMapper::mappingValid(double nowMonoS) const {
    if (!estimate_.has_value()) {
        if (lastResetMonoS_.has_value()) {
            return {false, lastResetReason_};
        }
        if (baselineNs_.has_value()) {
            return {false, MavlinkClockReason::Unpaired};
        }
        return {false, MavlinkClockReason::NoSample};
    }
    if (!std::isfinite(nowMonoS) || nowMonoS - estimate_->sampleMonoS > config_.syncTimeoutS) {
        return {false, MavlinkClockReason::Stale};
    }
    return {true, MavlinkClockReason::None};
}

std::pair<std::optional<double>, MavlinkClockReason> MavlinkClockMapper::mapBootToMono(
    std::int64_t bootUs, double nowMonoS) const {
    const auto [valid, reason] = mappingValid(nowMonoS);
    if (!valid) {
        return {std::nullopt, reason};
    }
    // 旧实现：t_mono = t_boot - offset；绝不返回近似有效值。
    return {static_cast<double>(bootUs) * 1.0e-6 - estimate_->offsetS, MavlinkClockReason::None};
}

double MavlinkClockMapper::errorBoundS() const {
    if (!estimate_.has_value()) {
        return std::numeric_limits<double>::infinity();
    }
    double bound = 0.5 * estimate_->rttS;
    if (samplesAccepted_ < std::max<std::uint64_t>(config_.convergeSamples, 1U)) {
        bound += config_.maxDeviationS;
    }
    return bound;
}

std::optional<double> MavlinkClockMapper::offsetS() const {
    if (!estimate_.has_value()) {
        return std::nullopt;
    }
    return estimate_->offsetS;
}

MavlinkClockStats MavlinkClockMapper::stats(double nowMonoS) const {
    MavlinkClockStats out;
    const auto [valid, reason] = mappingValid(nowMonoS);
    out.locked = valid;
    out.state = valid ? "LOCKED" : (estimate_.has_value() ? "STALE" : "INIT");
    out.invalidReason = valid ? MavlinkClockReason::None : reason;
    out.resetEpoch = resetEpoch_;
    out.samplesAccepted = samplesAccepted_;
    out.converged = samplesAccepted_ >= std::max<std::uint64_t>(config_.convergeSamples, 1U);
    out.lastReason = lastReason_;
    out.counters = counters_;
    if (estimate_.has_value()) {
        out.offsetS = estimate_->offsetS;
        out.errorBoundS = errorBoundS();
        out.rttLastS = estimate_->rttS;
        out.sampleAgeS = nowMonoS - estimate_->sampleMonoS;
    }
    if (!rtts_.empty()) {
        std::vector<double> values(rtts_.begin(), rtts_.end());
        std::sort(values.begin(), values.end());
        const std::size_t middle = values.size() / 2;
        out.rttMedianS = values.size() % 2U == 0U ? (values[middle - 1] + values[middle]) / 2.0
                                                  : values[middle];
        out.rttMaxS = values.back();
    }
    return out;
}

}  // namespace boomBirds::sitl
