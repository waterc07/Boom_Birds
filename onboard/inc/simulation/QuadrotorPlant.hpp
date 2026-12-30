#pragma once

#include <optional>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "simulation/SimulationTypes.hpp"

namespace boomBirds {

struct PlantCommandRecord {
    RuntimeTime time{};
    VelocityCommand command;
};

/// 简化四旋翼速度环仿真：接收已通过 OutputGate 的 ENU 速度指令，积分位置/偏航。
/// 它只模拟给业务观察到的运动与飞控状态；真值留在 simulation 模块。
class QuadrotorPlant {
public:
    QuadrotorPlant(TruthState initial, SimulationConfig config);

    /// 由仿真 CommandSink 调用。模拟 PX4 接收一条已授权速度命令。
    void applyCommand(const VelocityCommand& command);

    /// 推进到 now。命令过期/过期不重发时按零目标制动；落地后按配置模拟自动上锁。
    void stepTo(RuntimeTime now);

    // 仅模拟机体响应离线任务动作。与普通场景的自动预流起飞互斥。
    bool enterOffboard();
    bool armAfterOffboard();
    bool beginNativeLanding(double speedMps);
    [[nodiscard]] bool nativeLanding() const { return nativeLanding_; }

    [[nodiscard]] TruthState truth() const { return truth_; }
    [[nodiscard]] std::uint64_t acceptedCommandCount() const { return acceptedCommandCount_; }
    [[nodiscard]] std::uint64_t staleCommandCount() const { return staleCommandCount_; }
    [[nodiscard]] const std::string& lastCommandRejectReason() const { return lastCommandRejectReason_; }
    [[nodiscard]] const std::vector<PlantCommandRecord>& commandHistory() const { return commandHistory_; }

private:
    void integrate(double dtSeconds);
    double groundZ() const { return config_.groundHeightM; }

    SimulationConfig config_;
    TruthState truth_;
    Vec3 targetVelocityEnuMps_{Vec3::Zero()};
    double targetYawEnuRad_{0.0};
    std::optional<RuntimeTime> lastStepTime_;
    std::optional<RuntimeTime> lastCommandTime_;
    RuntimeTime lastCommandSampleTime_{};
    RuntimeTime commandValidUntil_{};
    bool hasCommand_{false};
    bool nativeLanding_{false};
    std::uint64_t acceptedCommandCount_{0};
    std::uint64_t staleCommandCount_{0};
    std::string lastCommandRejectReason_;
    std::optional<RuntimeTime> prestreamSince_;
    std::optional<RuntimeTime> landedSince_;
    std::vector<PlantCommandRecord> commandHistory_;
};

}  // namespace boomBirds
