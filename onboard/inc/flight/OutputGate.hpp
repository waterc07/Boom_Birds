#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "config/OutputConfig.hpp"
#include "flight/FlightSession.hpp"
#include "flight/FlightTypes.hpp"
#include "hal/interface/ICommandSink.hpp"

namespace boomBirds {

enum class OutputDecisionKind : std::uint8_t {
    Accepted = 0,  ///< 命令进入唯一发送槽，尚未发送。
    Sent = 1,      ///< 已重新校验并由 sink 接收。
    Waiting = 2,   ///< 预发送前置条件未满足，返回等待，不积压命令。
    Rejected = 3,  ///< 拒绝并闭锁；拒绝后本 gate 不再发送。
    Idle = 4,      ///< 没有待发送命令。
};

struct OutputDecision {
    OutputDecisionKind kind{OutputDecisionKind::Idle};
    std::string reason;
    bool latched{false};
};

/// 唯一控制出口。ControlThread 只提交候选；OutputThread 调用 transmit() 实际发送。
/// 发送前必须重新检查会话、时间戳、有效期、epoch、模式回读与取消屏障；
/// 只会发送最新一条且只发送一次，不重放历史命令。
/// 线程安全：accept/transmit/cancel/close 可跨线程调用；内部锁只保护发送槽与计数。
class OutputGate {
public:
    OutputGate(config::OutputGateConfig config, std::shared_ptr<ICommandSink> sink);
    ~OutputGate();

    OutputGate(const OutputGate&) = delete;
    OutputGate& operator=(const OutputGate&) = delete;

    /// 控制线程提交候选指令。只做轻量检查并入槽；旧的未发送候选被覆盖并计数。
    OutputDecision accept(const VelocityCommand& command, const FlightSession& session, RuntimeTime now);

    /// 输出线程送出一条候选。无论成功/失败都清空发送槽；不重发失败或过期命令。
    OutputDecision transmit(const VehicleTelemetry& telemetry, const NavigationState& navigation,
                            const FlightSession& session, RuntimeTime now);

    /// 取消屏障（线性化点）：清空发送槽并永久关闭本出口。提交点在 mutex_ 内与 stopped_ 检查同一
    /// 临界区（sendInFlight_），因此 cancel() 返回后不会再提交新的发送；但已提交的发送（可能尚未
    /// 进入 sink）不可撤回，仍会执行一次并可能以 latched=true 返回。cancel() 不等待在途发送
    /// （避免慢 sink 阻塞控制线程，保持 P0-4）；sendInFlight() 仅用于观测/诊断。
    void cancel(const std::string& reason);
    void close();

    /// 会话离开 Waiting 后丢弃仍待发送的 Prestream 候选（不闭锁、不计拒绝）；返回是否丢弃。
    /// 避免已接受预流在 Executing/Landing 会话下被 transmit 以 prestream_requires_waiting 误闭锁。
    /// 丢弃计入 prestreamDiscardedCount()，不混入“被新候选覆盖”的 overwrittenCount()。
    /// 若此前从未成功发送过预流，丢弃后首个 Flight 仍会以 prestream_missing fail-closed。
    bool discardPendingPrestream();

    [[nodiscard]] bool stopped() const;
    [[nodiscard]] const std::string& stopReason() const;
    [[nodiscard]] std::uint64_t acceptedCount() const;
    [[nodiscard]] std::uint64_t sentCount() const;
    [[nodiscard]] std::uint64_t rejectedCount() const;
    [[nodiscard]] std::uint64_t overwrittenCount() const;
    /// 当前是否有已提交、尚未从 sink 返回的发送（观测/诊断；cancel 不等待它）。
    [[nodiscard]] bool sendInFlight() const;
    /// 被 discardPendingPrestream() 丢弃的待发预流数量。
    [[nodiscard]] std::uint64_t prestreamDiscardedCount() const;
    [[nodiscard]] std::string sinkName() const;

private:
    OutputDecision rejectLocked(const std::string& reason, bool latch);
    OutputDecision validateAndSend(const VelocityCommand& command, const VehicleTelemetry& telemetry,
                                   const NavigationState& navigation, const FlightSession& session,
                                   RuntimeTime now);
    [[nodiscard]] bool sinkAuthorized(const ICommandSink& sink) const;

    config::OutputGateConfig config_;
    std::shared_ptr<ICommandSink> sink_;
    mutable std::mutex mutex_;
    std::mutex sendMutex_;  ///< 串行化本实例的发送阶段（不跨实例共享）。
    std::optional<VelocityCommand> pending_;
    bool stopped_{false};
    bool sendInFlight_{false};  ///< mutex_ 保护；最终检查通过与 sink->send 之间的提交标记。
    std::string stopReason_;
    std::uint64_t lastAcceptedSequence_{0};
    bool hasAcceptedSequence_{false};
    std::uint64_t lastSentSequence_{0};
    bool hasSentSequence_{false};
    std::uint64_t acceptedCount_{0};
    std::uint64_t sentCount_{0};
    std::uint64_t rejectedCount_{0};
    std::uint64_t overwrittenCount_{0};
    std::uint64_t prestreamDiscardedCount_{0};
    std::optional<RuntimeTime> prestreamStartedAt_;
    std::optional<std::uint64_t> observedPx4RestartEpoch_;
    std::optional<std::uint64_t> observedFrameResetEpoch_;
    std::optional<std::uint64_t> observedClockEpoch_;
};

}  // namespace boomBirds
