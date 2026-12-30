#pragma once

#include <optional>
#include <string>

#include "common/types/Time.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {

enum class MissionSourceState : std::uint8_t {
    NotInitialized = 0,
    Ready = 1,
    Unavailable = 2,
    Error = 3,
};

/// 本机任务指令来源。机库协议/通信硬件尚未确定时，DockSource 必须显式 Unavailable，不得伪造成功。
class IMissionSource {
public:
    virtual ~IMissionSource() = default;

    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual MissionSourceState status() const = 0;
    [[nodiscard]] virtual std::string reason() const = 0;
    /// 非阻塞返回当前时刻可消费的指令；无指令返回 nullopt。
    virtual std::optional<MissionCommand> poll(RuntimeTime now) = 0;
};

}  // namespace boomBirds
