#include "hal/common/RecordingCommandSink.hpp"

#include <cstddef>
#include <mutex>
#include <utility>
#include <vector>

namespace boomBirds {

RecordingCommandSink::RecordingCommandSink(std::size_t capacity) : capacity_(capacity) {}

Status RecordingCommandSink::send(const VelocityCommand& command) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
        return Status::error("recording command sink is closed");
    }
    ++sent_;
    if (capacity_ == 0) {
        ++dropped_;
        return Status::ok();
    }
    if (commands_.size() >= capacity_) {
        const std::size_t overflow = commands_.size() - capacity_ + 1;
        commands_.erase(commands_.begin(),
                        commands_.begin() + static_cast<std::ptrdiff_t>(overflow));
        dropped_ += overflow;
    }
    commands_.push_back(command);
    return Status::ok();
}

void RecordingCommandSink::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
}

std::vector<VelocityCommand> RecordingCommandSink::commands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
}

std::uint64_t RecordingCommandSink::droppedCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

std::uint64_t RecordingCommandSink::sentCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sent_;
}

bool RecordingCommandSink::closed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
}

}  // namespace boomBirds
