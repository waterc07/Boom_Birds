#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include "common/types/Status.hpp"
#include "common/types/Time.hpp"

namespace boomBirds {

/// 时间基/采集时间戳操作中不可恢复的调用错误（如未采样就映射、溢出）；正常非法输入以 Status 返回。
class CameraTimestampError : public std::runtime_error {
public:
    explicit CameraTimestampError(const std::string& message) : std::runtime_error(message) {}
};

// 旧 V4L2 缓冲时间戳标志（<linux/videodev2.h>；只做纯数值判定，不访问设备）。
inline constexpr std::uint32_t kV4l2BufFlagTimestampMask = 0x0000E000U;
inline constexpr std::uint32_t kV4l2BufFlagTimestampUnknown = 0x00000000U;
inline constexpr std::uint32_t kV4l2BufFlagTimestampMonotonic = 0x00002000U;
inline constexpr std::uint32_t kV4l2BufFlagTimestampCopy = 0x00004000U;

enum class CaptureClockSource : std::uint8_t { Monotonic = 0, Realtime = 1, Unknown = 2 };
[[nodiscard]] const char* toString(CaptureClockSource source) noexcept;

/// 由 V4L2 flags 判定时域：只有 TIMESTAMP_MONOTONIC 可核实；COPY/UNKNOWN/其它未定义值均返回 Unknown。
[[nodiscard]] CaptureClockSource captureClockSourceFromV4l2Flags(std::uint32_t flags) noexcept;

/// REALTIME→MONOTONIC 偏移采样（mono = realtime + offset）；由调用方读取时钟得到，不在纯逻辑里读真实时钟。
struct RealtimeOffsetSample {
    std::int64_t offsetNs{0};
    std::int64_t uncertaintyNs{0};
};

struct CaptureTimestampPolicy {
    bool allowRealtime{false};  ///< 默认拒绝 REALTIME（随 NTP 步进）；只有显式允许且不确定度达标才可用。
    std::int64_t realtimeUncertaintyLimitNs{2'000'000};  ///< 旧默认 2 ms。
};

/// 底层取帧的驱动时间戳（尚未映射到 Companion 单调时域）。
struct RawCaptureTimestamp {
    std::int64_t driverTimestampNs{0};
    CaptureClockSource clockSource{CaptureClockSource::Unknown};
    std::uint32_t flags{0};  ///< 仅诊断；时域判定看 clockSource（V4L2 路径由 flags 推导）。
    std::uint64_t driverSequence{0};
};

struct MonotonicCaptureTimestamp {
    std::int64_t monoNs{0};
    std::int64_t uncertaintyNs{0};
};

/// 驱动时间戳 -> Companion 单调时钟（旧 CameraTimestampSource.toMonotonic 语义）：
/// MONOTONIC 正值直接使用；REALTIME 只有 allowRealtime 且 offset 不确定度 <= 上限才换算；Unknown 一律拒绝。
/// 不读真实时钟、不回退到收帧时刻；driverTimestampNs<=0 视为未打戳，拒绝。
[[nodiscard]] Status captureTimestampToMonotonic(const RawCaptureTimestamp& raw, const CaptureTimestampPolicy& policy,
                                                 const RealtimeOffsetSample& realtimeOffset,
                                                 MonotonicCaptureTimestamp& output);

/// 一次「同一时刻采样单调时钟与 ROS 时钟」的结果；单位纳秒。
struct TimeBaseSample {
    std::int64_t monoNs{0};         ///< 归算到区间中点的单调时钟
    std::int64_t rosNs{0};          ///< ROS 时钟读数
    std::int64_t offsetNs{0};       ///< ros - mono
    std::int64_t uncertaintyNs{0};  ///< 半区间宽度与相邻样本漂移的保守上界
    std::int64_t bracketNs{0};      ///< 两次单调读数之差
};

struct TimeBaseStability {
    bool sampled{false};
    std::int64_t offsetNs{0};
    std::int64_t uncertaintyNs{0};
    std::int64_t bracketNs{0};
    std::int64_t maxBracketNs{0};
    std::uint64_t offsetJumpCount{0};
    std::int64_t ageNs{0};
    bool stale{true};
};

struct RosTimeBaseConfig {
    std::int64_t jumpThresholdNs{100'000'000};  ///< ROS 时钟被步进的判定阈值（旧默认 0.1 s）。
    std::int64_t maxBracketNs{2'000'000};       ///< 诊断上限（旧默认 2 ms）；实际 bracket 记录并报告，不静默裁剪。
};

/// 单调时钟 -> ROS 时间域映射（旧 timebase.RosTimeBase）：采样两个时钟、报告 offset/不确定度/漂移/跳变。
/// 不读取真实时钟：调用方在紧邻时刻读 monoBefore/ros/monoAfter 后传入；offline/回放用 fromOffset 固定偏移。
class RosTimeBase {
public:
    explicit RosTimeBase(RosTimeBaseConfig config = {});

    /// 固定偏移模式（离线/回放/单测）：monoNs 为中点、offset=ros-mono；之后 sample() 返回该样本、stability() 以样本时刻为 now。
    static RosTimeBase fromOffset(std::int64_t offsetNs, std::int64_t monoNs, std::int64_t uncertaintyNs = 0,
                                  RosTimeBaseConfig config = {});

    /// 记录一次采样：monoBefore <= monoAfter；中点作为归算时刻。区间非法或溢出返回错误且不改变状态。
    [[nodiscard]] Status sample(std::int64_t monoBeforeNs, std::int64_t rosNs, std::int64_t monoAfterNs,
                                TimeBaseSample& output);

    /// 把单调时钟纳秒映射到 ROS 纳秒（使用最近样本）；未采样/溢出返回错误（不抛异常）。
    [[nodiscard]] Status toRosNs(std::int64_t monoNs, std::int64_t& rosNs,
                                 std::int64_t* uncertaintyNs = nullptr) const;

    /// 映射稳定性诊断；固定偏移模式用样本自身 monoNs 作为 now（确定性）。
    [[nodiscard]] TimeBaseStability stability(std::int64_t nowMonoNs, std::int64_t staleNs) const;
    [[nodiscard]] bool sampled() const noexcept { return sampled_; }
    [[nodiscard]] std::uint64_t offsetJumpCount() const noexcept { return offsetJumpCount_; }

private:
    RosTimeBaseConfig config_;
    bool sampled_{false};
    bool fixed_{false};
    TimeBaseSample last_{};
    std::uint64_t offsetJumpCount_{0};
    std::int64_t maxObservedBracketNs_{0};
};

/// 把采集/ROS 时域时间戳映射到 RealClock 业务时域（与 Ros2ImageBridge 的 ROS Image 映射同公式）：
///   sampleTime = runtimeNow - (rosNow - captureRos)
/// captureRos<=0 或超前 rosNow 超过 futureToleranceNs 拒绝；只使用时间戳差值，不以接收时间伪造采集时刻。
[[nodiscard]] Status mapCameraStampToRuntime(std::int64_t captureRosNs, std::int64_t rosNowNs,
                                             std::int64_t runtimeNowNs, std::int64_t futureToleranceNs,
                                             RuntimeTime& sampleTime);

struct StereoFrameCounters {
    std::uint64_t frames{0};
    std::uint64_t timestampErrors{0};  ///< 时域不可核实/未来戳/溢出等；不含 backwards。
    std::uint64_t backwards{0};
    std::uint64_t realtimeMapped{0};
};

/// 一次双目取帧的共享时间戳（旧 StereoFrame 的时间字段）：左右目共享同一个 captureRosNs，不存在每目独立戳。
struct StereoFrameStamp {
    std::uint64_t sequence{0};  ///< 模块帧序号，从 1 递增
    std::int64_t captureMonoNs{0};
    std::int64_t captureRosNs{0};
    std::int64_t captureUncertaintyNs{0};
    CaptureClockSource clockSource{CaptureClockSource::Unknown};
    std::uint64_t driverSequence{0};
    std::uint64_t clockEpoch{0};
};

/// 双目帧时钟（旧 camera_timestamp.StereoFrameClock 的时间逻辑；不含设备 I/O 与 JPEG 解码）：
/// - 一个底层拼接帧只做一次取帧/一次时间映射，左右共享同一个 StereoFrameStamp；
/// - 驱动时域与映射后 ROS 时域均要求严格递增，回退/相等即拒绝且不推进状态；
/// - 不允许把收帧时刻当采集时间；时域不可核实/未来超前 > futureToleranceNs 拒绝；
/// - recoverRosClock：使用传入的 offsetJumpCount 作为 clockEpoch；epoch 变化后允许新 epoch 重新起算 ROS 单调性。
class StereoFrameClock {
public:
    explicit StereoFrameClock(std::int64_t futureToleranceNs = 50'000'000, bool recoverRosClock = false);

    [[nodiscard]] Status nextFrame(const RawCaptureTimestamp& raw, const CaptureTimestampPolicy& policy,
                                   const RealtimeOffsetSample& realtimeOffset, const TimeBaseSample& timebaseSample,
                                   std::uint64_t offsetJumpCount, StereoFrameStamp& output);
    void reset();
    [[nodiscard]] const StereoFrameCounters& counters() const noexcept { return counters_; }
    [[nodiscard]] bool hasLastFrame() const noexcept { return hasLastMono_; }

private:
    std::int64_t futureToleranceNs_{50'000'000};
    bool recoverRosClock_{false};
    bool hasLastMono_{false};
    bool hasLastRos_{false};
    std::int64_t lastMonoNs_{0};
    std::int64_t lastRosNs_{0};
    std::uint64_t sequence_{0};
    std::uint64_t clockEpoch_{0};
    std::int64_t clockChangedAtMonoNs_{0};
    StereoFrameCounters counters_{};
};

}  // namespace boomBirds