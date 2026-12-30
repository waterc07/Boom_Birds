#include "perception/camera/CameraTimestamp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace boomBirds {
namespace {

using Int64 = std::int64_t;

bool checkedAdd(Int64 a, Int64 b, Int64& out) noexcept {
    if ((b > 0 && a > std::numeric_limits<Int64>::max() - b) ||
        (b < 0 && a < std::numeric_limits<Int64>::min() - b)) {
        return false;
    }
    out = a + b;
    return true;
}

bool checkedSub(Int64 a, Int64 b, Int64& out) noexcept {
    if ((b > 0 && a < std::numeric_limits<Int64>::min() + b) ||
        (b < 0 && a > std::numeric_limits<Int64>::max() + b)) {
        return false;
    }
    out = a - b;
    return true;
}

/// |a - b|，超出 int64 范围时饱和；用于漂移/间隔诊断。
Int64 clampedAbsDiff(Int64 a, Int64 b) noexcept {
    const std::uint64_t difference = a >= b ? static_cast<std::uint64_t>(a) - static_cast<std::uint64_t>(b)
                                            : static_cast<std::uint64_t>(b) - static_cast<std::uint64_t>(a);
    const auto maxValue = static_cast<std::uint64_t>(std::numeric_limits<Int64>::max());
    return difference > maxValue ? std::numeric_limits<Int64>::max() : static_cast<Int64>(difference);
}

}  // namespace

const char* toString(CaptureClockSource source) noexcept {
    switch (source) {
        case CaptureClockSource::Monotonic: return "monotonic";
        case CaptureClockSource::Realtime: return "realtime";
        case CaptureClockSource::Unknown: return "unknown";
    }
    return "unknown";
}

CaptureClockSource captureClockSourceFromV4l2Flags(std::uint32_t flags) noexcept {
    const std::uint32_t kind = flags & kV4l2BufFlagTimestampMask;
    if (kind == kV4l2BufFlagTimestampMonotonic) {
        return CaptureClockSource::Monotonic;
    }
    // COPY / UNKNOWN / 未定义值都不可核实。
    return CaptureClockSource::Unknown;
}

Status captureTimestampToMonotonic(const RawCaptureTimestamp& raw, const CaptureTimestampPolicy& policy,
                                   const RealtimeOffsetSample& realtimeOffset,
                                   MonotonicCaptureTimestamp& output) {
    if (raw.driverTimestampNs <= 0) {
        return Status::error("驱动时间戳为 " + std::to_string(raw.driverTimestampNs) +
                             "，非正时间戳视为未打戳，拒绝当作有效采集时间");
    }
    switch (raw.clockSource) {
        case CaptureClockSource::Monotonic: {
            output.monoNs = raw.driverTimestampNs;
            output.uncertaintyNs = 0;
            return Status::ok();
        }
        case CaptureClockSource::Realtime: {
            if (!policy.allowRealtime) {
                return Status::error("REALTIME 时域默认拒绝（allowRealtime=false），不得回退到收帧时刻");
            }
            if (policy.realtimeUncertaintyLimitNs < 0 || realtimeOffset.uncertaintyNs < 0) {
                return Status::error("REALTIME→MONOTONIC 偏移不确定度非法（负数）");
            }
            if (realtimeOffset.uncertaintyNs > policy.realtimeUncertaintyLimitNs) {
                return Status::error("REALTIME→MONOTONIC 偏移不确定度 " +
                                     std::to_string(realtimeOffset.uncertaintyNs) + " ns 超过上限 " +
                                     std::to_string(policy.realtimeUncertaintyLimitNs) +
                                     " ns；该时域不可核实，请改用 TIMESTAMP_MONOTONIC 或显式确认时钟");
            }
            Int64 monotonic = 0;
            if (!checkedAdd(raw.driverTimestampNs, realtimeOffset.offsetNs, monotonic)) {
                return Status::error("REALTIME→MONOTONIC 映射溢出");
            }
            output.monoNs = monotonic;
            output.uncertaintyNs = realtimeOffset.uncertaintyNs;
            return Status::ok();
        }
        case CaptureClockSource::Unknown:
            break;
    }
    return Status::error("驱动时间戳时域不可核实（flags=" + std::to_string(raw.flags) +
                         ", source=" + std::string(toString(raw.clockSource)) +
                         "）；真实链路必须保持禁用，不得用收帧时刻冒充采集时间");
}

RosTimeBase::RosTimeBase(RosTimeBaseConfig config) : config_(config) {
    if (config_.jumpThresholdNs < 0 || config_.maxBracketNs < 0) {
        throw CameraTimestampError("RosTimeBase jumpThresholdNs/maxBracketNs must be non-negative");
    }
}

RosTimeBase RosTimeBase::fromOffset(std::int64_t offsetNs, std::int64_t monoNs, std::int64_t uncertaintyNs,
                                   RosTimeBaseConfig config) {
    if (uncertaintyNs < 0) {
        throw CameraTimestampError("RosTimeBase fromOffset uncertaintyNs must be non-negative");
    }
    RosTimeBase base(config);
    TimeBaseSample sample;
    sample.monoNs = monoNs;
    sample.offsetNs = offsetNs;
    sample.uncertaintyNs = uncertaintyNs;
    sample.bracketNs = 0;
    if (!checkedAdd(monoNs, offsetNs, sample.rosNs)) {
        throw CameraTimestampError("RosTimeBase fromOffset mapping overflow");
    }
    base.fixed_ = true;
    base.sampled_ = true;
    base.last_ = sample;
    base.maxObservedBracketNs_ = 0;
    base.offsetJumpCount_ = 0;
    return base;
}

Status RosTimeBase::sample(std::int64_t monoBeforeNs, std::int64_t rosNs, std::int64_t monoAfterNs,
                           TimeBaseSample& output) {
    if (fixed_) {
        output = last_;
        return Status::ok();
    }
    if (monoAfterNs < monoBeforeNs) {
        return Status::error("时间基采样区间非法：monoAfterNs < monoBeforeNs");
    }
    Int64 bracket = 0;
    if (!checkedSub(monoAfterNs, monoBeforeNs, bracket)) {
        return Status::error("时间基采样区间溢出");
    }
    Int64 mid = 0;
    if (!checkedAdd(monoBeforeNs, bracket / 2, mid)) {
        return Status::error("时间基采样中点溢出");
    }
    Int64 offset = 0;
    if (!checkedSub(rosNs, mid, offset)) {
        return Status::error("时间基 offset 计算溢出");
    }
    Int64 uncertainty = bracket / 2;
    if (sampled_) {
        const Int64 drift = clampedAbsDiff(offset, last_.offsetNs);
        uncertainty = std::max(uncertainty, drift / 2);
        if (drift > config_.jumpThresholdNs) {
            ++offsetJumpCount_;
        }
    }
    maxObservedBracketNs_ = std::max(maxObservedBracketNs_, bracket);
    TimeBaseSample sample;
    sample.monoNs = mid;
    sample.rosNs = rosNs;
    sample.offsetNs = offset;
    sample.uncertaintyNs = uncertainty;
    sample.bracketNs = bracket;
    last_ = sample;
    sampled_ = true;
    output = sample;
    return Status::ok();
}

Status RosTimeBase::toRosNs(std::int64_t monoNs, std::int64_t& rosNs, std::int64_t* uncertaintyNs) const {
    if (!sampled_) {
        return Status::error("RosTimeBase 尚未采样：请先调用 sample() 或使用 fromOffset()");
    }
    Int64 mapped = 0;
    if (!checkedAdd(monoNs, last_.offsetNs, mapped)) {
        return Status::error("RosTimeBase 映射溢出");
    }
    rosNs = mapped;
    if (uncertaintyNs != nullptr) {
        *uncertaintyNs = last_.uncertaintyNs;
    }
    return Status::ok();
}

TimeBaseStability RosTimeBase::stability(std::int64_t nowMonoNs, std::int64_t staleNs) const {
    TimeBaseStability result;
    result.sampled = sampled_;
    result.maxBracketNs = maxObservedBracketNs_;
    result.offsetJumpCount = offsetJumpCount_;
    if (!sampled_) {
        return result;
    }
    result.offsetNs = last_.offsetNs;
    result.uncertaintyNs = last_.uncertaintyNs;
    result.bracketNs = last_.bracketNs;
    const Int64 effectiveNow = fixed_ ? last_.monoNs : nowMonoNs;
    Int64 age = 0;
    if (!checkedSub(effectiveNow, last_.monoNs, age)) {
        age = effectiveNow >= last_.monoNs ? std::numeric_limits<Int64>::max() : std::numeric_limits<Int64>::min();
    }
    result.ageNs = age;
    result.stale = age > staleNs;
    return result;
}

Status mapCameraStampToRuntime(Int64 captureRosNs, Int64 rosNowNs, Int64 runtimeNowNs, Int64 futureToleranceNs,
                               RuntimeTime& sampleTime) {
    if (captureRosNs <= 0) {
        return Status::error("采集时间戳必须为正，收到 " + std::to_string(captureRosNs) + " ns");
    }
    if (futureToleranceNs < 0) {
        return Status::error("futureToleranceNs 必须非负");
    }
    Int64 futureLimit = std::numeric_limits<Int64>::max();
    if (!checkedAdd(rosNowNs, futureToleranceNs, futureLimit)) {
        futureLimit = std::numeric_limits<Int64>::max();
    }
    if (captureRosNs > futureLimit) {
        return Status::error("未来时间戳：采集时间 " + std::to_string(captureRosNs) + " 超前 ROS 时间 " +
                             std::to_string(rosNowNs) + " 超过容差 " + std::to_string(futureToleranceNs) + " ns");
    }
    Int64 delayNs = 0;  // rosNow - captureRos；允许未来容差内为负
    if (!checkedSub(rosNowNs, captureRosNs, delayNs)) {
        return Status::error("采集时间差计算溢出");
    }
    Int64 sampleNs = 0;
    if (!checkedSub(runtimeNowNs, delayNs, sampleNs)) {
        return Status::error("采集时间映射到业务时域溢出");
    }
    sampleTime = RuntimeTime::fromNanoseconds(sampleNs);
    return Status::ok();
}

StereoFrameClock::StereoFrameClock(std::int64_t futureToleranceNs, bool recoverRosClock)
    : futureToleranceNs_(futureToleranceNs), recoverRosClock_(recoverRosClock) {
    if (futureToleranceNs_ < 0) {
        throw CameraTimestampError("StereoFrameClock futureToleranceNs must be non-negative");
    }
}

void StereoFrameClock::reset() {
    hasLastMono_ = false;
    hasLastRos_ = false;
    lastMonoNs_ = 0;
    lastRosNs_ = 0;
    sequence_ = 0;
    clockEpoch_ = 0;
    clockChangedAtMonoNs_ = 0;
    counters_ = StereoFrameCounters{};
}

Status StereoFrameClock::nextFrame(const RawCaptureTimestamp& raw, const CaptureTimestampPolicy& policy,
                                   const RealtimeOffsetSample& realtimeOffset, const TimeBaseSample& timebaseSample,
                                   std::uint64_t offsetJumpCount, StereoFrameStamp& output) {
    MonotonicCaptureTimestamp monotonic;
    const Status converted = captureTimestampToMonotonic(raw, policy, realtimeOffset, monotonic);
    if (!converted) {
        ++counters_.timestampErrors;
        return converted;
    }
    if (raw.clockSource == CaptureClockSource::Realtime) {
        ++counters_.realtimeMapped;
    }
    if (monotonic.monoNs <= 0) {
        ++counters_.timestampErrors;
        return Status::error("映射后的采集时间戳非正，拒绝");
    }
    if (hasLastMono_ && monotonic.monoNs <= lastMonoNs_) {
        ++counters_.backwards;
        return Status::error("采集时间戳未单调递增：" + std::to_string(monotonic.monoNs) + " <= " +
                             std::to_string(lastMonoNs_));
    }

    // 恢复 ROS 时钟模式：offset 跳变计为新一代；跨代后允许 ROS 时间戳从新基准继续递增。
    const std::uint64_t epoch = recoverRosClock_ ? offsetJumpCount : 0;
    if (recoverRosClock_ && epoch != clockEpoch_) {
        hasLastRos_ = false;
        clockEpoch_ = epoch;
        clockChangedAtMonoNs_ = timebaseSample.monoNs;
    }
    Int64 extraUncertainty = std::max(timebaseSample.uncertaintyNs,
                                      clampedAbsDiff(monotonic.monoNs, timebaseSample.monoNs) / 10000);
    if (recoverRosClock_ && monotonic.monoNs <= clockChangedAtMonoNs_) {
        extraUncertainty = std::numeric_limits<Int64>::max();
    }
    Int64 captureRosNs = 0;
    if (!checkedAdd(monotonic.monoNs, timebaseSample.offsetNs, captureRosNs)) {
        ++counters_.timestampErrors;
        return Status::error("采集时间戳映射到 ROS 时域溢出");
    }
    Int64 futureLimit = std::numeric_limits<Int64>::max();
    if (!checkedAdd(timebaseSample.rosNs, futureToleranceNs_, futureLimit)) {
        futureLimit = std::numeric_limits<Int64>::max();
    }
    if (captureRosNs > futureLimit) {
        ++counters_.timestampErrors;
        return Status::error("未来时间戳：采集时间 " + std::to_string(captureRosNs) +
                             " 超前 ROS 时间基读数 " + std::to_string(timebaseSample.rosNs) +
                             " 超过容差 " + std::to_string(futureToleranceNs_) + " ns");
    }
    if (hasLastRos_ && captureRosNs <= lastRosNs_) {
        ++counters_.backwards;
        return Status::error("ROS 时间域映射后时间戳未递增（检查 ROS 时钟是否被步进）：" +
                             std::to_string(captureRosNs) + " <= " + std::to_string(lastRosNs_));
    }
    Int64 totalUncertainty = std::numeric_limits<Int64>::max();
    if (!checkedAdd(extraUncertainty, monotonic.uncertaintyNs, totalUncertainty)) {
        totalUncertainty = std::numeric_limits<Int64>::max();
    }

    lastMonoNs_ = monotonic.monoNs;
    lastRosNs_ = captureRosNs;
    hasLastMono_ = true;
    hasLastRos_ = true;
    ++sequence_;
    ++counters_.frames;
    StereoFrameStamp stamp;
    stamp.sequence = sequence_;
    stamp.captureMonoNs = monotonic.monoNs;
    stamp.captureRosNs = captureRosNs;
    stamp.captureUncertaintyNs = totalUncertainty;
    stamp.clockSource = raw.clockSource;
    stamp.driverSequence = raw.driverSequence;
    stamp.clockEpoch = epoch;
    output = stamp;
    return Status::ok();
}

}  // namespace boomBirds