#include "hal/simulation/SimulationCommandSink.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds {

SimulationCommandSink::SimulationCommandSink(std::shared_ptr<QuadrotorPlant> plant)
    : plant_(std::move(plant)) {
    if (!plant_) {
        throw std::invalid_argument("SimulationCommandSink: plant must not be null");
    }
}

Status SimulationCommandSink::send(const VelocityCommand& command) {
    if (closed_) {
        return Status::error("simulation command sink is closed");
    }
    if (!plant_) {
        return Status::error("simulation command sink has no plant");
    }
    const std::uint64_t acceptedBefore = plant_->acceptedCommandCount();
    plant_->applyCommand(command);
    if (plant_->acceptedCommandCount() == acceptedBefore) {
        const std::string& reason = plant_->lastCommandRejectReason();
        return Status::error(reason.empty() ? std::string("simulation plant rejected command") : reason);
    }
    ++sent_;
    return Status::ok();
}

void SimulationCommandSink::close() { closed_ = true; }

}  // namespace boomBirds
