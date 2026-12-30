#pragma once

#include <mutex>
#include <string>
#include <vector>

#include "hal/interface/ICommandSink.hpp"

namespace boomBirds {

/// 记录型 sink：用于 dry_run 与 replay 输出留证。不驱动设备/仿真；带容量上限并由调用方读取。
class RecordingCommandSink final : public ICommandSink {
public:
    explicit RecordingCommandSink(std::size_t capacity = 4096);

    std::string name() const override { return "recording"; }
    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Recording, true, false, true};
    }
    Status send(const VelocityCommand& command) override;
    void close() override;

    [[nodiscard]] std::vector<VelocityCommand> commands() const;
    [[nodiscard]] std::uint64_t droppedCount() const;
    [[nodiscard]] std::uint64_t sentCount() const;
    [[nodiscard]] bool closed() const;

private:
    mutable std::mutex mutex_;
    std::vector<VelocityCommand> commands_;
    std::size_t capacity_;
    std::uint64_t dropped_{0};
    std::uint64_t sent_{0};
    bool closed_{false};
};

}  // namespace boomBirds
