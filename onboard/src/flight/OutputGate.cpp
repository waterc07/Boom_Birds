// OutputGate design notes:
// - accept() only validates lightweight command/session/sequence/timing fields under mutex_
//   and stores the latest command in the single pending slot; an unsent older candidate is
//   counted in overwrittenCount_ and never replayed.
// - transmit() takes and clears pending_ under mutex_, validates the full send contract
//   (purpose, session, timing, freshness, mode readback, epochs, prestream prerequisites,
//   sink authorization), then calls sink->send() WITHOUT holding mutex_.  A file-local
//   send mutex serializes transmit() so at most one sink send is in flight.
// - The cancellation barrier is checked before taking pending_, before sink->send(), and
//   after it returns.  If cancel()/close() happens while sink->send() is already running,
//   that command may have reached the sink and is counted as sent; the result reports
//   latched=true, and no later command can ever be sent by this gate.
// - rejectLocked() clears the slot, increments rejectedCount_ and permanently stops the
//   gate (except Waiting, which only consumes the candidate without latching).
// - The shared sink is application-owned: cancel()/close()/destructor never call sink->close().
#include "flight/OutputGate.hpp"

#include <cmath>
#include <exception>
#include <mutex>
#include <utility>

namespace boomBirds {

namespace {

bool isZeroVector(const Vec3& value) {
    return (value.array() == 0.0).all();
}

bool commandValuesFinite(const VelocityCommand& command) {
    return command.velocityEnuMps.allFinite() && command.accelerationEnuMps2.allFinite() &&
           std::isfinite(command.yawEnuRad) && std::isfinite(command.yawRateRadps) &&
           std::isfinite(command.vioToPx4YawOffsetRad);
}

bool knownPurpose(CommandPurpose purpose) {
    return purpose == CommandPurpose::Prestream || purpose == CommandPurpose::Flight;
}

}  // namespace

OutputGate::OutputGate(config::OutputGateConfig config, std::shared_ptr<ICommandSink> sink)
    : config_(config), sink_(std::move(sink)) {
    if (!sink_) {
        stopped_ = true;
        stopReason_ = "sink_missing";
    }
}

// sink 由应用共享并持有生命周期；gate 的 cancel()/close()/析构只关闭本出口，
// 不清空或关闭 sink，以便同一 sink 服务后续架次的新 gate。
OutputGate::~OutputGate() = default;

OutputDecision OutputGate::rejectLocked(const std::string& reason, bool latch) {
    ++rejectedCount_;
    if (latch) {
        if (!stopped_) {
            stopped_ = true;
            stopReason_ = reason;
        }
        pending_.reset();
    }
    return OutputDecision{OutputDecisionKind::Rejected, reason, stopped_};
}

bool OutputGate::sinkAuthorized(const ICommandSink& sink) const {
    const SinkCapabilities caps = sink.capabilities();
    switch (config_.authorization) {
        case config::OutputAuthorization::DryRun:
            return caps.kind == SinkKind::Recording && !caps.isRealHardware;
        case config::OutputAuthorization::SimulationOnly:
            return caps.kind == SinkKind::Simulation && !caps.isRealHardware;
        case config::OutputAuthorization::RealHardware:
            return caps.kind == SinkKind::Mavros && caps.isRealHardware &&
                   config_.hardwareVerified;
        case config::OutputAuthorization::TestOnlySitl:
        case config::OutputAuthorization::TestOnlySih:
            // test-only（显式 --environment sitl|sih）只接受测试专用 MAVROS 包装 sink：
            // 必须 kind=TestOnlyMavros 且 isRealHardware=false，并且 hardwareVerified 必须为 false；
            // 绝不复用 RealHardware 分支，也不放宽 prestream/回读/取消/Guard/速度/会话门。
            return caps.kind == SinkKind::TestOnlyMavros && !caps.isRealHardware && !config_.hardwareVerified;
    }
    return false;
}

OutputDecision OutputGate::accept(const VelocityCommand& command, const FlightSession& session,
                                  RuntimeTime now) {
    OutputDecision decision;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) {
            decision = rejectLocked(stopReason_.empty() ? "output_stopped" : stopReason_, true);
        } else {
            const SinkCapabilities caps = sink_ ? sink_->capabilities() : SinkCapabilities{};
            const Duration age = now - command.header.sampleTime;
            std::string reason;
            if (session.stopped()) {
                reason = "session_terminal";
            } else if (!command.header.valid) {
                reason = "command_invalid_header";
            } else if (!knownPurpose(command.purpose)) {
                reason = "unknown_command_purpose";
            } else if (command.producerId != config_.expectedProducerId) {
                reason = "producer_mismatch";
            } else if (command.header.sessionId != session.sessionId()) {
                reason = "session_mismatch";
            } else if (!commandValuesFinite(command)) {
                reason = "command_non_finite";
            } else if (command.purpose == CommandPurpose::Prestream &&
                       session.state() != FlightState::Waiting) {
                reason = "prestream_requires_waiting";
            } else if (command.purpose == CommandPurpose::Prestream &&
                       (!isZeroVector(command.velocityEnuMps) ||
                        !isZeroVector(command.accelerationEnuMps2))) {
                reason = "prestream_nonzero_command";
            } else if (command.purpose == CommandPurpose::Flight && !session.active()) {
                reason = "flight_requires_active";
            } else if (command.yawRequired && (!sink_ || !caps.supportsYaw)) {
                reason = "yaw_unsupported";
            } else if (command.purpose == CommandPurpose::Prestream &&
                       (!sink_ || !caps.supportsPrestream)) {
                reason = "prestream_unsupported";
            } else if (age < -config_.futureTolerance) {
                reason = "command_timestamp_future";
            } else if (age > config_.maxCommandAge) {
                reason = "command_stale";
            } else if (command.validUntil <= now) {
                reason = "command_expired";
            } else if (hasAcceptedSequence_ &&
                       command.header.sequence <= lastAcceptedSequence_) {
                reason = "sequence_not_increasing";
            }
            if (!reason.empty()) {
                decision = rejectLocked(reason, true);
            } else {
                if (pending_.has_value()) {
                    ++overwrittenCount_;
                }
                pending_ = command;
                lastAcceptedSequence_ = command.header.sequence;
                hasAcceptedSequence_ = true;
                ++acceptedCount_;
                decision = OutputDecision{OutputDecisionKind::Accepted, "", false};
            }
        }
    }
    return decision;
}

OutputDecision OutputGate::validateAndSend(const VelocityCommand& command,
                                           const VehicleTelemetry& telemetry,
                                           const NavigationState& navigation,
                                           const FlightSession& session, RuntimeTime now) {
    enum class Plan : std::uint8_t { Reject, Waiting, Send };
    Plan plan = Plan::Send;
    std::string reason;
    OutputDecision decided;
    bool hasDecided = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) {
            decided = rejectLocked(stopReason_.empty() ? "output_stopped" : stopReason_, true);
            hasDecided = true;
        } else {
            const SinkCapabilities caps = sink_ ? sink_->capabilities() : SinkCapabilities{};
            const Duration age = now - command.header.sampleTime;
            auto fail = [&](std::string value) {
                plan = Plan::Reject;
                reason = std::move(value);
            };
            auto wait = [&](std::string value) {
                plan = Plan::Waiting;
                reason = std::move(value);
            };
            const auto epochReason = [&]() -> std::string {
                if (observedPx4RestartEpoch_.has_value() &&
                    telemetry.px4RestartEpoch != *observedPx4RestartEpoch_) {
                    return "px4_restart_epoch_changed";
                }
                if (observedFrameResetEpoch_.has_value() &&
                    telemetry.frameResetEpoch != *observedFrameResetEpoch_) {
                    return "frame_reset_epoch_changed";
                }
                if (observedClockEpoch_.has_value() &&
                    telemetry.header.epoch != *observedClockEpoch_) {
                    return "clock_epoch_changed";
                }
                return {};
            };

            if (session.stopped()) {
                fail("session_terminal");
            } else if (!command.header.valid) {
                fail("command_invalid_header");
            } else if (!knownPurpose(command.purpose)) {
                fail("unknown_command_purpose");
            } else if (command.producerId != config_.expectedProducerId) {
                fail("producer_mismatch");
            } else if (command.header.sessionId != session.sessionId()) {
                fail("session_mismatch");
            } else if (!commandValuesFinite(command)) {
                fail("command_non_finite");
            } else if (command.yawRequired && (!sink_ || !caps.supportsYaw)) {
                fail("yaw_unsupported");
            } else if (!sink_) {
                fail("sink_missing");
            } else if (!sinkAuthorized(*sink_)) {
                fail("output_unauthorized");
            } else if (age < -config_.futureTolerance) {
                fail("command_timestamp_future");
            } else if (age > config_.maxCommandAge) {
                fail("command_stale");
            } else if (command.validUntil <= now) {
                fail("command_expired");
            } else if (hasSentSequence_ && command.header.sequence <= lastSentSequence_) {
                fail("sequence_not_increasing");
            } else if (command.purpose == CommandPurpose::Prestream) {
                if (session.state() != FlightState::Waiting) {
                    fail("prestream_requires_waiting");
                } else if (!isZeroVector(command.velocityEnuMps) ||
                           !isZeroVector(command.accelerationEnuMps2)) {
                    fail("prestream_nonzero_command");
                } else if (!caps.supportsPrestream) {
                    fail("prestream_unsupported");
                } else {
                    std::string prerequisite;
                    if (!telemetry.header.isFresh(now, config_.maxTelemetryAge)) {
                        prerequisite = "telemetry_stale";
                    } else if (!telemetry.linkConnected) {
                        prerequisite = "link_disconnected";
                    } else if (telemetry.armed) {
                        prerequisite = "unexpected_armed";
                    } else if (telemetry.offboard) {
                        prerequisite = "offboard_active";
                    } else if (!(telemetry.landedKnown && telemetry.landed)) {
                        prerequisite = "not_landed";
                    } else {
                        prerequisite = epochReason();
                        if (prerequisite.empty() && command.header.epoch != telemetry.header.epoch) {
                            prerequisite = "command_clock_epoch_mismatch";
                        }
                    }
                    if (!prerequisite.empty()) {
                        if (prestreamStartedAt_.has_value()) {
                            fail("prestream_prerequisites_lost:" + prerequisite);
                        } else {
                            wait(prerequisite);
                        }
                    }
                }
            } else {
                // Flight
                if (!session.active()) {
                    fail("flight_requires_active");
                } else if (config_.requirePrestream && !prestreamStartedAt_.has_value()) {
                    fail("prestream_missing");
                } else if (config_.requirePrestream &&
                           command.header.sampleTime - *prestreamStartedAt_ <
                               config_.minPrestream) {
                    fail("prestream_incomplete");
                } else if (!telemetry.header.isFresh(now, config_.maxTelemetryAge)) {
                    fail("telemetry_stale");
                } else if (!navigation.header.isFresh(now, config_.maxNavigationAge)) {
                    fail("navigation_stale");
                } else if (!telemetry.linkConnected) {
                    fail("link_disconnected");
                } else if (!telemetry.armed) {
                    fail("unexpected_disarm");
                } else if (config_.requireOffboardReadback && !telemetry.offboard) {
                    fail("offboard_lost");
                } else {
                    const std::string mismatch = epochReason();
                    if (!mismatch.empty()) {
                        fail(mismatch);
                    } else if (command.header.epoch != telemetry.header.epoch) {
                        fail("command_clock_epoch_mismatch");
                    }
                }
            }

            if (plan == Plan::Waiting) {
                decided = OutputDecision{OutputDecisionKind::Waiting, reason, false};
                hasDecided = true;
            } else if (plan == Plan::Reject) {
                decided = rejectLocked(reason, true);
                hasDecided = true;
            }
        }
    }
    if (hasDecided) {
        return decided;
    }

    // 最终发送前再确认一次取消屏障，并在同一临界区提交 sendInFlight_：cancel() 之后不会再
    // 提交新的发送；已提交的发送（可能尚未进入 sink）不可撤回、仍会执行一次（结果可能 latched=true）。
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) {
            return rejectLocked(stopReason_.empty() ? "output_stopped" : stopReason_, true);
        }
        sendInFlight_ = true;
    }

    Status status;
    try {
        status = sink_->send(command);
    } catch (const std::exception& error) {
        status = Status::error(std::string("sink_exception:") + error.what());
    } catch (...) {
        status = Status::error("sink_exception");
    }

    OutputDecision result;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        sendInFlight_ = false;
        if (status.isOk()) {
            ++sentCount_;
            lastSentSequence_ = command.header.sequence;
            hasSentSequence_ = true;
            if (command.purpose == CommandPurpose::Prestream && !prestreamStartedAt_.has_value()) {
                prestreamStartedAt_ = command.header.sampleTime;
            }
            if (!observedPx4RestartEpoch_.has_value() &&
                !observedFrameResetEpoch_.has_value() && !observedClockEpoch_.has_value()) {
                observedPx4RestartEpoch_ = telemetry.px4RestartEpoch;
                observedFrameResetEpoch_ = telemetry.frameResetEpoch;
                observedClockEpoch_ = telemetry.header.epoch;
            }
            // 若 cancel/close 在发送期间发生，指令已交给 sink 无法撤回；如实计入 sent，
            // 但 latched 反映出口已永久停止，此后不会再发送任何命令。
            result = OutputDecision{OutputDecisionKind::Sent,
                                    stopped_ ? stopReason_ : std::string(), stopped_};
        } else {
            std::string failReason = "sink_send_failed";
            if (!status.message().empty()) {
                failReason += ":" + status.message();
            }
            result = rejectLocked(failReason, true);
        }
    }
    return result;
}

OutputDecision OutputGate::transmit(const VehicleTelemetry& telemetry,
                                    const NavigationState& navigation,
                                    const FlightSession& session, RuntimeTime now) {
    // 只串行化本实例的发送阶段（不含拿 mutex_ 后的复杂计算）；accept/cancel 仍可并发进入。
    // sendMutex_ 为成员而非函数级静态锁：慢 sink 不会阻塞其他 OutputGate 实例（测试/多机）。
    std::lock_guard<std::mutex> sendLock(sendMutex_);
    VelocityCommand command;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) {
            return rejectLocked(stopReason_.empty() ? "output_stopped" : stopReason_, true);
        }
        if (!pending_.has_value()) {
            return OutputDecision{OutputDecisionKind::Idle, "no_pending_command", false};
        }
        command = *pending_;
        pending_.reset();
    }
    return validateAndSend(command, telemetry, navigation, session, now);
}

void OutputGate::cancel(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stopped_) {
        stopped_ = true;
        stopReason_ = reason.empty() ? "cancelled" : reason;
        pending_.reset();
    }
}

bool OutputGate::discardPendingPrestream() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_.has_value() && pending_->purpose == CommandPurpose::Prestream) {
        pending_.reset();
        ++prestreamDiscardedCount_;
        return true;
    }
    return false;
}

bool OutputGate::sendInFlight() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sendInFlight_;
}

std::uint64_t OutputGate::prestreamDiscardedCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return prestreamDiscardedCount_;
}

void OutputGate::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stopped_) {
        stopped_ = true;
        stopReason_ = "closed";
        pending_.reset();
    }
}

bool OutputGate::stopped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopped_;
}

const std::string& OutputGate::stopReason() const {
    // Reference-returning API: hand out a per-thread copy so concurrent stop/cancel
    // cannot race with a reader while the lock is released.
    thread_local std::string snapshot;
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot = stopReason_;
    return snapshot;
}

std::uint64_t OutputGate::acceptedCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return acceptedCount_;
}

std::uint64_t OutputGate::sentCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sentCount_;
}

std::uint64_t OutputGate::rejectedCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return rejectedCount_;
}

std::uint64_t OutputGate::overwrittenCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return overwrittenCount_;
}

std::string OutputGate::sinkName() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sink_ ? sink_->name() : std::string();
}

}  // namespace boomBirds
