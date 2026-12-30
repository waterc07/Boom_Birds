#pragma once

#include <memory>
#include <string>

#include "hal/interface/ICommandSink.hpp"
#include "simulation/QuadrotorPlant.hpp"

namespace boomBirds {

/// 仿真 sink：把已通过 OutputGate 的速度命令写入 QuadrotorPlant，仅影响仿真对象。
class SimulationCommandSink final : public ICommandSink {
public:
    explicit SimulationCommandSink(std::shared_ptr<QuadrotorPlant> plant);

    std::string name() const override { return "simulation"; }
    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Simulation, true, false, true};
    }
    Status send(const VelocityCommand& command) override;
    void close() override;

    [[nodiscard]] std::uint64_t sentCount() const { return sent_; }
    [[nodiscard]] bool closed() const { return closed_; }

private:
    std::shared_ptr<QuadrotorPlant> plant_;
    std::uint64_t sent_{0};
    bool closed_{false};
};

}  // namespace boomBirds
