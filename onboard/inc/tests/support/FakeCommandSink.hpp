#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "hal/interface/ICommandSink.hpp"

namespace boomBirds::test {

/// 可配置能力、失败与回调的记录型 sink；close() 不会被 OutputGate 调用，
/// 由应用/shared_ptr 持有者负责生命周期。
class FakeCommandSink final : public ICommandSink {
public:
    FakeCommandSink() = default;

    FakeCommandSink(std::string nameValue, SinkCapabilities capabilitiesValue)
        : nameValue_(std::move(nameValue)), capabilities_(capabilitiesValue) {}

    void setCapabilities(SinkCapabilities capabilitiesValue) {
        std::lock_guard<std::mutex> lock(capabilitiesMutex_);
        capabilities_ = capabilitiesValue;
    }

    void setFailure(bool fail, std::string message = "fake_sink_error") {
        std::lock_guard<std::mutex> lock(mutex_);
        failSend_ = fail;
        failMessage_ = std::move(message);
    }

    void setOnSend(std::function<void(const VelocityCommand&)> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        onSend_ = std::move(hook);
    }

    void setOnClose(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        onClose_ = std::move(hook);
    }

    [[nodiscard]] std::string name() const override { return nameValue_; }

    [[nodiscard]] SinkCapabilities capabilities() const override {
        std::lock_guard<std::mutex> lock(capabilitiesMutex_);
        return capabilities_;
    }

    Status send(const VelocityCommand& command) override {
        std::function<void(const VelocityCommand&)> hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++sendCalls_;
            hook = onSend_;
        }
        if (hook) {
            hook(command);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (failSend_) {
            ++failedCalls_;
            return Status::error(failMessage_);
        }
        sent_.push_back(command);
        return Status::ok();
    }

    void close() override {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++closeCalls_;
            hook = onClose_;
        }
        if (hook) {
            hook();
        }
    }

    [[nodiscard]] std::size_t sendCalls() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sendCalls_;
    }

    [[nodiscard]] std::size_t failedCalls() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return failedCalls_;
    }

    [[nodiscard]] std::size_t closeCalls() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closeCalls_;
    }

    [[nodiscard]] std::vector<VelocityCommand> sentCommands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sent_;
    }

private:
    std::string nameValue_{"fake-command-sink"};
    mutable std::mutex capabilitiesMutex_;
    SinkCapabilities capabilities_{SinkKind::Recording, true, false, true};
    mutable std::mutex mutex_;
    bool failSend_{false};
    std::string failMessage_{"fake_sink_error"};
    std::function<void(const VelocityCommand&)> onSend_;
    std::function<void()> onClose_;
    std::vector<VelocityCommand> sent_;
    std::size_t sendCalls_{0};
    std::size_t failedCalls_{0};
    std::size_t closeCalls_{0};
};

}  // namespace boomBirds::test
