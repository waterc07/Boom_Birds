#include "flight/ControlIngress.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <utility>

namespace boomBirds::legacy {
namespace {

[[nodiscard]] std::string generateSessionId() {
    std::random_device device;
    std::mt19937_64 generator((static_cast<std::uint64_t>(device()) << 32U) ^ device());
    std::array<unsigned char, 16> bytes{};
    for (auto& byte : bytes) {
        byte = static_cast<unsigned char>(generator() & 0xffU);
    }
    bytes[6] = static_cast<unsigned char>((bytes[6] & 0x0fU) | 0x40U);  // version 4
    bytes[8] = static_cast<unsigned char>((bytes[8] & 0x3fU) | 0x80U);  // RFC 4122 variant
    char buffer[37];
    std::snprintf(buffer, sizeof(buffer),
                  "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                  bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
                  bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14],
                  bytes[15]);
    return std::string(buffer);
}

}  // namespace

ControlIngress::ControlIngress(double maxTtl, double futureTolerance, SessionFactory sessionFactory)
    : maxTtl_(maxTtl), futureTolerance_(futureTolerance), sessionFactory_(std::move(sessionFactory)) {
    if (!std::isfinite(maxTtl_) || maxTtl_ <= 0.0) {
        throw std::invalid_argument("max_ttl");
    }
    if (!std::isfinite(futureTolerance_) || futureTolerance_ <= 0.0) {
        throw std::invalid_argument("future_tolerance");
    }
}

bool ControlIngress::knownKind(CommandKind kind) {
    const int raw = static_cast<int>(kind);
    return raw == kExecute || raw == kCancel || raw == kHold;
}

std::string ControlIngress::openSession() {
    session_ = sessionFactory_ ? sessionFactory_() : generateSessionId();
    current_.reset();
    sequence_ = 0;
    trajectory_ = 0;
    retired_ = 0;
    deadline_ = -std::numeric_limits<double>::infinity();
    lastRos_.reset();
    reason_ = "no_command";
    return session_;
}

void ControlIngress::cancel(const std::string& reason) {
    retired_ = std::max(retired_, trajectory_);
    current_.reset();
    deadline_ = -std::numeric_limits<double>::infinity();
    reason_ = reason;
}

void ControlIngress::close(const std::string& reason) {
    cancel(reason);
    session_.clear();
}

IngressDecision ControlIngress::receive(const ControlCommand& command, double rosNow, double monoNow) {
    if (session_.empty() || command.sessionId != session_) {
        return {false, "old_session"};
    }
    if (command.sequence <= sequence_) {
        return {false, "unordered"};
    }
    if (command.trajectoryId <= 0) {
        return {false, "invalid_trajectory"};
    }
    if (!knownKind(command.kind)) {
        return {false, "unknown_command"};
    }
    if (command.kind == CommandKind::Cancel) {
        // 取消无需延续旧 setpoint 的有效期；同一流的高序号取消形成屏障。
        sequence_ = command.sequence;
        retired_ = std::max({retired_, command.trajectoryId, trajectory_});
        cancel();
        return {true, "cancelled"};
    }
    if (command.trajectoryId <= retired_ || command.trajectoryId < trajectory_) {
        return {false, "retired_trajectory"};
    }
    if (command.landing && command.kind != CommandKind::Hold) {
        return {false, "invalid_landing_command"};
    }
    const bool scalarsFinite =
        std::isfinite(command.groundZWorldM) && std::isfinite(command.stamp) &&
        std::isfinite(command.validFor) && std::isfinite(rosNow) && std::isfinite(monoNow) &&
        std::isfinite(command.yaw) && std::isfinite(command.yawRate);
    if (!scalarsFinite || !command.position.allFinite() || !command.velocity.allFinite() ||
        !command.acceleration.allFinite()) {
        return {false, "nonfinite"};
    }
    if (command.frame.empty() || !(command.validFor > 0.0 && command.validFor <= maxTtl_)) {
        return {false, "invalid_validity"};
    }
    const double age = rosNow - command.stamp;
    if (!(age >= -futureTolerance_ && age < command.validFor)) {
        return {false, "expired"};
    }
    if (lastRos_.has_value() && rosNow < *lastRos_ - futureTolerance_) {
        close("clock_reset");
        return {false, reason_};
    }
    if (command.trajectoryId > trajectory_) {
        retired_ = std::max(retired_, trajectory_);
    }
    trajectory_ = command.trajectoryId;
    sequence_ = command.sequence;
    current_ = command;
    lastRos_ = rosNow;
    // 网络/队列耗时已消耗有效期；只把剩余时间转到单调时钟，不能续满 TTL。
    deadline_ = monoNow + std::min(command.validFor, command.stamp + command.validFor - rosNow);
    reason_ = "accepted";
    return {true, reason_};
}

std::optional<ControlCommand> ControlIngress::active(double rosNow, double monoNow) {
    if (lastRos_.has_value() && rosNow < *lastRos_ - futureTolerance_) {
        close("clock_reset");
    } else if (current_.has_value() &&
               (!std::isfinite(rosNow) || !std::isfinite(monoNow) || monoNow >= deadline_ ||
                rosNow >= current_->stamp + current_->validFor)) {
        cancel("expired");
    }
    lastRos_ = rosNow;
    return current_;
}

}  // namespace boomBirds::legacy
