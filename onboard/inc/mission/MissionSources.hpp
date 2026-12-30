#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mission/IMissionSource.hpp"

namespace boomBirds {

/// 启动时从本机配置提供一次任务。重复调用 poll 不重复触发。
class ConfigMissionSource final : public IMissionSource {
public:
    explicit ConfigMissionSource(MissionDefinition definition);
    std::string name() const override { return "config"; }
    MissionSourceState status() const override { return MissionSourceState::Ready; }
    std::string reason() const override { return "local config"; }
    std::optional<MissionCommand> poll(RuntimeTime now) override;

private:
    MissionDefinition definition_;
    bool consumed_{false};
};

/// 仅用于仿真/测试的脚本指令源；按业务时域排队 Start/Cancel/Land。
class SimulationMissionSource final : public IMissionSource {
public:
    struct TimedCommand {
        RuntimeTime at{};
        MissionCommand command;
    };
    explicit SimulationMissionSource(std::vector<TimedCommand> commands);
    std::string name() const override { return "simulation"; }
    MissionSourceState status() const override { return MissionSourceState::Ready; }
    std::string reason() const override { return "simulation script"; }
    std::optional<MissionCommand> poll(RuntimeTime now) override;

private:
    std::vector<TimedCommand> commands_;
    std::size_t next_{0};
};

/// 预留机库任务来源。协议与通信硬件未定义，当前明确报告 Unavailable。
class DockMissionSource final : public IMissionSource {
public:
    std::string name() const override { return "dock"; }
    MissionSourceState status() const override { return MissionSourceState::Unavailable; }
    std::string reason() const override { return "dock protocol and communication hardware not defined"; }
    std::optional<MissionCommand> poll(RuntimeTime now) override {
        (void)now;
        return std::nullopt;
    }
};

}  // namespace boomBirds
