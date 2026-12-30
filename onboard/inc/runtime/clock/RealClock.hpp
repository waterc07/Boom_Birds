#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

/// 实机业务时钟：构造时以 steady_clock 为锚，now() 返回自锚点起的单调业务纳秒。
/// epoch() 固定为 1，不提供跳变/回退。
/// steadyNow()/wallNow() 仅供系统管理、日志和阻塞等待使用，不得与 RuntimeTime 混算；
/// 业务数据时间戳请统一使用 now()。
/// 线程安全：除构造时写入的不可变锚点外无共享可变状态，可在任意线程调用。
class RealClock final : public IClock {
public:
    static constexpr std::uint64_t kEpoch = 1;

    RealClock();

    [[nodiscard]] RuntimeTime now() const override;
    [[nodiscard]] std::uint64_t epoch() const override;
    [[nodiscard]] std::string name() const override;

    /// 构造时记录的 steady_clock 锚点（绝对单调时刻）。
    [[nodiscard]] SteadyTime anchorSteady() const noexcept { return anchor_; }

    /// 当前绝对单调时刻，用于超时等待/调度诊断；不可当业务时间与 RuntimeTime 混算。
    [[nodiscard]] SteadyTime steadyNow() const;

    /// 当前系统墙钟时刻，仅用于日志/文件时间等管理用途。
    [[nodiscard]] std::chrono::system_clock::time_point wallNow() const;

private:
    SteadyTime anchor_;
};

}  // namespace boomBirds
