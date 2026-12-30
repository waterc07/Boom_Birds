#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "flight/FlightTypes.hpp"

namespace boomBirds {

/// 一次架次的会话边界。与 Mission 生命周期分离：程序可长期运行，每架次创建一个实例。
/// 所有方法只在控制线程调用，不承担跨线程同步。
class FlightSession {
public:
    /// telemetryStall/futureTolerance 缺省 150 ms / 30 ms（旧硬编码值）；FlightRuntime 传入
    /// algorithm.timing.telemetryStall 与 output.futureTolerance，使配置键真正生效。
    explicit FlightSession(std::uint64_t sessionId = 0, Duration telemetryStall = milliseconds(150),
                           Duration futureTolerance = milliseconds(30));

    [[nodiscard]] std::uint64_t sessionId() const { return sessionId_; }
    [[nodiscard]] FlightState state() const { return state_; }
    [[nodiscard]] const std::string& phase() const { return phase_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] bool stopped() const { return state_ == FlightState::Complete || state_ == FlightState::FaultLatched; }
    [[nodiscard]] bool active() const { return !stopped() && state_ != FlightState::Waiting; }
    [[nodiscard]] std::optional<RuntimeTime> lastStamp() const { return lastStamp_; }

    /// 校验遥测时间戳与来源代际，再处理 armed/offboard/landed 回读。
    /// 返回 false 表示已闭锁或输入无效；原因保存在 reason()。
    bool begin(const VehicleTelemetry& telemetry, bool nativeLand = false);

    /// 只校验时间戳；供回放/流入口在帧进入后续处理前拒绝断流。
    bool checkStamp(RuntimeTime stamp, std::uint64_t epoch);

    /// 仅用于会话内部逻辑但单独可测：处理飞控控制权回读。
    void observeControl(bool armed, bool offboard, bool landedKnown, bool landed, bool nativeLand = false);

    /// 任务阶段映射到状态机；保持旧实现的意外阶段/越界阶段闭锁语义。
    void taskPhase(const std::string& phase, bool landing = false, bool waitingDisarm = false);
    void trackPhase(const std::string& phase, const std::string& reason = "");

    void fail(const std::string& reason);
    /// 任务取消：已活动会话闭锁并释放控制；等待中的会话停在终态，禁止随后重新激活。
    void cancel(const std::string& reason = "mission_cancelled");

    struct Transition {
        RuntimeTime stamp{};
        FlightState state{FlightState::Waiting};
        std::string phase;
        std::string reason;
    };
    [[nodiscard]] const std::vector<Transition>& transitions() const { return transitions_; }

private:
    void transition(FlightState state, const std::string& phase, const std::string& reason = "");

    std::uint64_t sessionId_{0};
    Duration telemetryStall_{milliseconds(150)};
    Duration futureTolerance_{milliseconds(30)};
    FlightState state_{FlightState::Waiting};
    std::string phase_{"boot"};
    std::string reason_;
    std::optional<RuntimeTime> lastStamp_;
    std::optional<std::uint64_t> lastEpoch_;
    RuntimeTime lastEventTime_{};
    std::vector<Transition> transitions_;
};

}  // namespace boomBirds
