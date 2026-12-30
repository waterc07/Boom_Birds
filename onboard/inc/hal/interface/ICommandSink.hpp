#pragma once

#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Status.hpp"

namespace boomBirds {

enum class SinkKind : std::uint8_t {
    Recording = 0,   ///< 只记录/试运行，不驱动任何设备或仿真。
    Simulation = 1,  ///< 写入仿真模型，只影响仿真对象。
    Mavros = 2,      ///< 真实飞控链路（MAVROS）；真实输出必须 isRealHardware=true 且经 real_hardware 授权。
    TestOnlyMavros = 3,  ///< 仅 test-only SITL/SIH 的本地 MAVROS 写入；isRealHardware 必须为 false，
                         ///< 不能通过 real_hardware 授权，也不能被 dry_run/real_hardware 分支接受。
};

struct SinkCapabilities {
    SinkKind kind{SinkKind::Recording};
    bool supportsYaw{false};      ///< 能否表达航向/偏航指令。
    bool isRealHardware{false};   ///< 是否会把命令写入真实飞控链路。
    bool supportsPrestream{false};
};

/// 唯一控制出口的最终写入抽象。OutputGate 是唯一调用 sender 的组件。
/// send() 必须同步返回是否已提交到链路；不得在内部悄悄重试历史命令。
class ICommandSink {
public:
    virtual ~ICommandSink() = default;

    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual SinkCapabilities capabilities() const = 0;
    virtual Status send(const VelocityCommand& command) = 0;
    virtual void close() = 0;
};

}  // namespace boomBirds
