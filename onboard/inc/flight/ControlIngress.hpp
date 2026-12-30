#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>

#include "common/types/Geometry.hpp"

namespace boomBirds::legacy {

/// 旧 control_protocol.py 的 EXECUTE / CANCEL / HOLD 常量。
inline constexpr int kExecute = 1;
inline constexpr int kCancel = 2;
inline constexpr int kHold = 3;

enum class CommandKind : int {
    Execute = kExecute,
    Cancel = kCancel,
    Hold = kHold,
};

/// 旧 control_protocol.Command 的字段契约（不含飞控执行许可）。
struct ControlCommand {
    std::string sessionId;
    std::int64_t trajectoryId{0};
    std::int64_t sequence{0};
    double stamp{0.0};
    double validFor{0.0};
    CommandKind kind{CommandKind::Execute};
    std::string frame{"global"};
    Vec3 position{Vec3::Zero()};
    Vec3 velocity{Vec3::Zero()};
    Vec3 acceleration{Vec3::Zero()};
    double yaw{0.0};
    double yawRate{0.0};
    bool landing{false};
    double groundZWorldM{0.0};
};

struct IngressDecision {
    bool accepted{false};
    std::string reason;
};

using SessionFactory = std::function<std::string()>;

/// 旧 ControlIngress 的纯离线移植：会话、序号、轨迹退役、有效期、取消屏障与时钟回退。
/// 仅做入口契约判断，不判断飞控执行许可；不访问 ROS/时钟，rosNow/monoNow 均由调用方注入。
/// 旧实现用 uuid.uuid4() 生成会话；默认实现生成同格式 v4 字符串，测试可注入 sessionFactory。
class ControlIngress {
public:
    explicit ControlIngress(double maxTtl = 0.2, double futureTolerance = 0.03,
                            SessionFactory sessionFactory = {});

    [[nodiscard]] std::string openSession();
    /// 旧 cancel(reason='cancelled')：退役当前轨迹并清空当前命令；不改变 session/sequence/lastRos。
    void cancel(const std::string& reason = "cancelled");
    void close(const std::string& reason);

    /// 旧 receive(cmd, rosNow, monoNow)：返回 (accepted, reason)。
    [[nodiscard]] IngressDecision receive(const ControlCommand& command, double rosNow, double monoNow);
    /// 旧 active(rosNow, monoNow)：返回当前命令；过期/时钟回退时先取消并返回 nullopt。
    [[nodiscard]] std::optional<ControlCommand> active(double rosNow, double monoNow);

    [[nodiscard]] const std::string& session() const { return session_; }
    [[nodiscard]] const std::optional<ControlCommand>& current() const { return current_; }
    [[nodiscard]] std::int64_t sequence() const { return sequence_; }
    [[nodiscard]] std::int64_t trajectory() const { return trajectory_; }
    [[nodiscard]] std::int64_t retired() const { return retired_; }
    [[nodiscard]] double deadline() const { return deadline_; }
    [[nodiscard]] const std::optional<double>& lastRos() const { return lastRos_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }

private:
    [[nodiscard]] static bool knownKind(CommandKind kind);

    double maxTtl_{0.2};
    double futureTolerance_{0.03};
    SessionFactory sessionFactory_;
    std::string session_;
    std::optional<ControlCommand> current_;
    std::int64_t sequence_{0};
    std::int64_t trajectory_{0};
    std::int64_t retired_{0};
    double deadline_{-std::numeric_limits<double>::infinity()};
    std::optional<double> lastRos_;
    std::string reason_{"no_session"};
};

}  // namespace boomBirds::legacy
