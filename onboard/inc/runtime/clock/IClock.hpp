#pragma once

#include <cstdint>
#include <string>

#include "common/types/Time.hpp"

namespace boomBirds {

/// 业务时域时钟抽象。now() 只在同一个 epoch() 内可比较；
/// 仿真暂停、回跳、回放重置或来源代际切换时 epoch() 必须递增，
/// 消费者不得把不同 epoch 的时间戳相减当作年龄。
/// 实现必须线程安全；模拟/回放实现禁止读取真实墙钟。
class IClock {
public:
    virtual ~IClock() = default;

    /// 当前业务时间。同一 epoch 内单调不减。
    [[nodiscard]] virtual RuntimeTime now() const = 0;

    /// 当前时钟代际。从 1 开始；跳变/重置时递增，用于使旧数据失效。
    [[nodiscard]] virtual std::uint64_t epoch() const = 0;

    /// 时钟名称，仅用于日志/诊断（"real" / "simulation" / "replay"）。
    [[nodiscard]] virtual std::string name() const = 0;
};

}  // namespace boomBirds
