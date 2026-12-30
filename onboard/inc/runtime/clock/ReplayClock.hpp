#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

/// 回放时钟：由回放驱动器按事件时间显式推进，永不读取真实墙钟。
///
/// 语义：
/// - 构造时 now = initialTime，epoch = initialEpoch（默认 1；支持从录制携带的 epoch > 1 起播），
///   dataAvailable = false，name() == "replay"。initialEpoch 必须 >= 1。
/// - advanceTo(target)：只接受 target >= now（同一 epoch 内非递减）。target < now 被拒绝且状态不变；
///   advanceTo 抛 std::invalid_argument，tryAdvanceTo 返回 false；两者都累计 rejectedAdvanceCount()。
///   target == now 接受但不改变时间、不使 dataAvailable 失效；target > now 使 dataAvailable 置 false
///   （新时刻尚需驱动器装载数据），随后可用 setDataAvailable(true) 标记当前时刻数据可用。
/// - jumpTo(target)：显式重定位（允许任意方向），epoch 递增，dataAvailable 置 false。
/// - reset()：回到 initialTime，epoch 递增，dataAvailable 置 false。
/// - reanchorTo(target, newEpoch)：跨 epoch 重锚（录制中时钟代际切换时由回放驱动器调用）。
///   newEpoch 必须严格大于当前 epoch；now 设为 target（允许任意方向，新 epoch 内时间可重新起算），
///   epoch 设为 newEpoch，dataAvailable 置 false；不改变 jumpCount/resetCount，累计 reanchorCount()。
///   非法重锚（newEpoch <= 当前 epoch）抛 std::invalid_argument 且状态不变。
/// - 统计为生命周期累计值，reset 不清零；业务时间回退只发生在 epoch 递增的 jumpTo/reset/reanchorTo 中。
/// 线程安全：所有方法由内部互斥保护，可跨线程调用。
class ReplayClock final : public IClock {
public:
    static constexpr std::uint64_t kInitialEpoch = 1;

    explicit ReplayClock(RuntimeTime initialTime = RuntimeTime{},
                         std::uint64_t initialEpoch = kInitialEpoch);

    [[nodiscard]] RuntimeTime now() const override;
    [[nodiscard]] std::uint64_t epoch() const override;
    [[nodiscard]] std::string name() const override;

    /// 非递减推进；target < now 时抛 std::invalid_argument 且状态不变。
    void advanceTo(RuntimeTime target);
    /// 非递减推进；target < now 时返回 false 且状态不变。
    bool tryAdvanceTo(RuntimeTime target);

    /// 显式重定位（允许回退），epoch 递增，dataAvailable 置 false。
    void jumpTo(RuntimeTime target);
    /// 回到初始时间，epoch 递增，dataAvailable 置 false。
    void reset();
    /// 跨 epoch 重锚：newEpoch 必须严格大于当前 epoch；target 允许任意方向（新 epoch 可重新计时）。
    void reanchorTo(RuntimeTime target, std::uint64_t newEpoch);

    [[nodiscard]] RuntimeTime initialTime() const;
    [[nodiscard]] std::uint64_t initialEpoch() const;

    /// 驱动器是否已标记“当前时刻存在可用回放数据”。推进到更晚时刻、jumpTo、reset、reanchorTo
    /// 会将其置 false。
    [[nodiscard]] bool dataAvailable() const;
    void setDataAvailable(bool available);

    [[nodiscard]] std::uint64_t acceptedAdvanceCount() const;
    [[nodiscard]] std::uint64_t rejectedAdvanceCount() const;
    [[nodiscard]] std::uint64_t jumpCount() const;
    [[nodiscard]] std::uint64_t resetCount() const;
    [[nodiscard]] std::uint64_t reanchorCount() const;

    /// 一次加锁读取的时钟状态快照，便于日志/回放驱动核对。
    struct Snapshot {
        RuntimeTime now{};
        std::uint64_t epoch{0};
        bool dataAvailable{false};
        std::uint64_t acceptedAdvanceCount{0};
        std::uint64_t rejectedAdvanceCount{0};
        std::uint64_t jumpCount{0};
        std::uint64_t resetCount{0};
        std::uint64_t reanchorCount{0};
    };
    [[nodiscard]] Snapshot snapshot() const;

private:
    mutable std::mutex mutex_;
    RuntimeTime initialTime_{};
    RuntimeTime now_{};
    std::uint64_t initialEpoch_{kInitialEpoch};
    std::uint64_t epoch_{kInitialEpoch};
    bool dataAvailable_{false};
    std::uint64_t acceptedAdvanceCount_{0};
    std::uint64_t rejectedAdvanceCount_{0};
    std::uint64_t jumpCount_{0};
    std::uint64_t resetCount_{0};
    std::uint64_t reanchorCount_{0};
};

}  // namespace boomBirds
