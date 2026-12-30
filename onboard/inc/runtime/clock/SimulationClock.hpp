#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

/// 确定性仿真时钟。禁止读取真实墙钟；时间只由 advance()/advanceByWall()、jumpTo()、reset() 改变。
///
/// 语义：
/// - 构造时 now = initialTime，epoch = 1，rate = 1.0，未暂停，name() == "simulation"。
/// - advance(delta)：直接推进 delta 业务时间，不受 rate 影响；暂停时忽略并计数。
/// - advanceByWall(wallDelta)：按 wallDelta * rate 推进业务时间（四舍五入到最近纳秒）；暂停时忽略并计数。
/// - 负时长的 advance/advanceByWall 抛 std::invalid_argument，不会在同一 epoch 内回退；
///   结果超出 RuntimeTime 的 int64 纳秒范围时抛 std::overflow_error 且状态不变。
/// - jumpTo(target)：重定位到 target（允许任意方向），epoch 递增；暂停与倍率状态保持。
/// - reset()：回到 initialTime，epoch 递增；恢复为未暂停、rate = 1.0。
/// - 累计统计为生命周期计数，reset 不清零；业务时间回退只发生在 epoch 递增的 jumpTo/reset 中。
/// 线程安全：所有方法由内部互斥保护，可跨线程调用。
class SimulationClock final : public IClock {
public:
    static constexpr std::uint64_t kInitialEpoch = 1;
    static constexpr double kDefaultRate = 1.0;

    explicit SimulationClock(RuntimeTime initialTime = RuntimeTime{});

    [[nodiscard]] RuntimeTime now() const override;
    [[nodiscard]] std::uint64_t epoch() const override;
    [[nodiscard]] std::string name() const override;

    /// 直接推进业务时间。暂停时忽略并计入 ignoredAdvanceCount()；
    /// 负时长抛 std::invalid_argument；溢出抛 std::overflow_error 且状态不变。
    void advance(Duration duration);

    /// 按墙上时间增量推进业务时间：实际推进 = round(wallDelta * rate) 纳秒（四舍五入到最近纳秒）。
    /// 暂停时忽略并计入 ignoredAdvanceCount()；负时长抛 std::invalid_argument；溢出抛 std::overflow_error。
    void advanceByWall(Duration wallDelta);

    /// 暂停/恢复业务时间推进。暂停不改变 now、epoch，也不清空已有数据。
    void setPaused(bool paused);

    /// 设置时间倍率，必须 > 0 且有限；否则抛 std::invalid_argument 且状态不变。
    void setRate(double rate);

    /// 显式重定位到 target（允许前进或后退），epoch 递增使旧 epoch 数据失效；保持暂停与倍率状态。
    void jumpTo(RuntimeTime target);

    /// 重置到初始时间并恢复初始运行状态（未暂停、rate = 1.0），epoch 递增。
    void reset();

    [[nodiscard]] bool isPaused() const;
    [[nodiscard]] double rate() const;
    [[nodiscard]] RuntimeTime initialTime() const;

    /// 已通过 advance/advanceByWall 累计推进的业务时间（不含 jumpTo/reset 的跳变，reset 不清零；
    /// 跨 reset 累加溢出时饱和到 int64 纳秒上限）。
    [[nodiscard]] Duration totalAdvanced() const;
    /// 未暂停时被接受的推进调用次数（含零增量推进）。
    [[nodiscard]] std::uint64_t advanceCount() const;
    /// 暂停期间被忽略的推进调用次数。
    [[nodiscard]] std::uint64_t ignoredAdvanceCount() const;
    /// jumpTo() 调用次数（每次均递增 epoch）。
    [[nodiscard]] std::uint64_t jumpCount() const;
    /// reset() 调用次数（每次均递增 epoch）。
    [[nodiscard]] std::uint64_t resetCount() const;

private:
    mutable std::mutex mutex_;
    RuntimeTime initialTime_{};
    RuntimeTime now_{};
    std::uint64_t epoch_{kInitialEpoch};
    double rate_{kDefaultRate};
    bool paused_{false};
    Duration totalAdvanced_{ZERO_DURATION};
    std::uint64_t advanceCount_{0};
    std::uint64_t ignoredAdvanceCount_{0};
    std::uint64_t jumpCount_{0};
    std::uint64_t resetCount_{0};
};

}  // namespace boomBirds
