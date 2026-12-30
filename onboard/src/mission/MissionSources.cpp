#include "mission/MissionSources.hpp"

#include <algorithm>
#include <optional>
#include <utility>

namespace boomBirds {

ConfigMissionSource::ConfigMissionSource(MissionDefinition definition)
    : definition_(std::move(definition)) {}

std::optional<MissionCommand> ConfigMissionSource::poll(RuntimeTime now) {
    (void)now;
    if (consumed_) {
        return std::nullopt;
    }
    consumed_ = true;
    MissionCommand command;
    command.type = MissionCommand::Type::Start;
    command.definition = definition_;
    command.reason = "config";
    return command;
}

SimulationMissionSource::SimulationMissionSource(std::vector<TimedCommand> commands)
    : commands_(std::move(commands)) {
    // Stable sort: commands at the same time keep their original input order.
    std::stable_sort(commands_.begin(), commands_.end(),
                     [](const TimedCommand& lhs, const TimedCommand& rhs) { return lhs.at < rhs.at; });
}

std::optional<MissionCommand> SimulationMissionSource::poll(RuntimeTime now) {
    // Commands are delivered in non-decreasing scheduled order, one per poll; once consumed they
    // are never emitted again even if the clock later moves backwards.
    while (next_ < commands_.size() && commands_[next_].at <= now) {
        return commands_[next_++].command;
    }
    return std::nullopt;
}

}  // namespace boomBirds
