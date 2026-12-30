#include "hal/replay/ReplayEpochTimeline.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <variant>

namespace boomBirds {
namespace {

/// 取带 header 事件的 epoch；mission_command 无 header，返回 nullopt 表示继承当前 epoch。
std::optional<std::uint64_t> explicitEventEpoch(const ReplayEvent& event) {
    if (const auto* telemetry = std::get_if<VehicleTelemetry>(&event.payload)) {
        return telemetry->header.epoch;
    }
    if (const auto* navigation = std::get_if<NavigationState>(&event.payload)) {
        return navigation->header.epoch;
    }
    if (const auto* frame = std::get_if<TmfRawFrame>(&event.payload)) {
        return frame->header.epoch;
    }
    return std::nullopt;
}

ReplayEpochAnalysis makeError(std::size_t index, std::string key, std::string message) {
    ReplayEpochAnalysis analysis;
    analysis.ok = false;
    analysis.eventIndex = index;
    analysis.key = std::move(key);
    analysis.message = std::move(message);
    return analysis;
}

}  // namespace

ReplayEpochAnalysis analyzeReplayEpochs(const ReplayFile& file) {
    ReplayEpochAnalysis analysis;
    ReplayEpochTimeline& timeline = analysis.timeline;
    timeline.eventEpochs.reserve(file.events.size());

    // 文件开头若尚无带 header 的事件，mission_command 属于 epoch 1。
    std::uint64_t currentEpoch = 1;
    bool haveHeadered = false;
    bool haveTime = false;
    std::int64_t lastAvailableNs = 0;

    for (std::size_t index = 0; index < file.events.size(); ++index) {
        const ReplayEvent& event = file.events[index];
        const std::int64_t availableNs = event.availableTime.nanoseconds();
        const std::optional<std::uint64_t> explicitEpoch = explicitEventEpoch(event);
        if (explicitEpoch.has_value()) {
            const std::uint64_t epoch = *explicitEpoch;
            if (epoch < 1) {
                return makeError(index, "epoch", "event epoch must be >= 1, got 0");
            }
            if (!haveHeadered) {
                // 首个带 header 事件定义起始 epoch；若此前有 mission（按 epoch 1）则形成一次跨代。
                if (epoch != currentEpoch) {
                    currentEpoch = epoch;
                    haveTime = false;
                }
                haveHeadered = true;
            } else if (epoch < currentEpoch) {
                return makeError(index, "epoch",
                                 "event epoch must be non-decreasing; old-epoch events are not accepted (got " +
                                     std::to_string(epoch) + " after " + std::to_string(currentEpoch) + ")");
            } else if (epoch > currentEpoch) {
                // 新代际允许时钟重新起算或重锚：重置同 epoch 的 availableTime 单调基准。
                currentEpoch = epoch;
                haveTime = false;
            }
        }
        // 没有 header 的 mission 事件沿用 currentEpoch（文件开头为 1）。
        if (haveTime && availableNs < lastAvailableNs) {
            return makeError(index, "availableTimeNs",
                             "availableTime must be non-decreasing within epoch " + std::to_string(currentEpoch) +
                                 " (" + std::to_string(availableNs) + " ns < previous " +
                                 std::to_string(lastAvailableNs) + " ns)");
        }
        lastAvailableNs = availableNs;
        haveTime = true;
        timeline.eventEpochs.push_back(currentEpoch);
    }

    if (!timeline.eventEpochs.empty()) {
        timeline.firstEpoch = timeline.eventEpochs.front();
        timeline.lastEpoch = timeline.eventEpochs.back();
        for (std::size_t index = 1; index < timeline.eventEpochs.size(); ++index) {
            if (timeline.eventEpochs[index] != timeline.eventEpochs[index - 1]) {
                ++timeline.transitions;
            }
        }
    }
    return analysis;
}

ReplayEpochRelation replayEpochRelation(std::uint64_t eventEpoch, std::uint64_t clockEpoch) {
    if (eventEpoch < clockEpoch) {
        return ReplayEpochRelation::Stale;
    }
    if (eventEpoch > clockEpoch) {
        return ReplayEpochRelation::Future;
    }
    return ReplayEpochRelation::Current;
}

}  // namespace boomBirds
