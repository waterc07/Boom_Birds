#pragma once

#include <deque>
#include <iosfwd>

#include "mission/tasks/TagObservation.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"

namespace boomBirds::app::offline {

struct TagFrame {
    RuntimeTime stamp;
    std::optional<double> rangeM;
    std::optional<TagObservation> observation;
    bool nativeLand{false};
};

// 侧录只含下视采样和模式回读。位姿、速度、TMF 始终取自本拍的正式输入快照。
class TagFrames {
public:
    TagFrames(const std::string& cameraFile, const MissionDefinition& mission, FlightRuntimeOptions& setup);
    void append(TagFrame frame, std::ostream& stream);
    void load(const std::string& file, std::uint64_t epoch);
    [[nodiscard]] const NadirCamera& camera() const { return camera_; }

private:
    TagTaskInput sample(const StateSnapshot& state, std::uint64_t sent, bool aligned);
    NadirCamera camera_;
    Duration maxAge_;
    std::deque<TagFrame> frames_;
    std::uint64_t previousSent_{0};
    std::optional<RuntimeTime> lastSent_;
};

}  // namespace boomBirds::app::offline
