#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"
#include "runtime/clock/RealClock.hpp"
#include "runtime/clock/ReplayClock.hpp"
#include "runtime/clock/SimulationClock.hpp"

namespace boomBirds {
namespace {

[[nodiscard]] RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

std::int64_t elapsedMs(std::chrono::steady_clock::duration duration) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
}

}  // namespace

TEST(ClockTest, IClockInterfaceIsPolymorphic) {
    std::vector<std::unique_ptr<IClock>> clocks;
    clocks.push_back(std::make_unique<RealClock>());
    clocks.push_back(std::make_unique<SimulationClock>(at(5.0)));
    clocks.push_back(std::make_unique<ReplayClock>(at(7.0)));
    ASSERT_EQ(clocks.size(), 3u);
    EXPECT_EQ(clocks[0]->name(), "real");
    EXPECT_EQ(clocks[1]->name(), "simulation");
    EXPECT_EQ(clocks[2]->name(), "replay");
    for (const auto& clock : clocks) {
        EXPECT_EQ(clock->epoch(), 1u);
    }
    const IClock& simulation = *clocks[1];
    EXPECT_EQ(simulation.now().nanoseconds(), at(5.0).nanoseconds());
    const IClock& replay = *clocks[2];
    EXPECT_EQ(replay.now().nanoseconds(), at(7.0).nanoseconds());
}

TEST(RealClockTest, AnchorsOnSteadyClockAndKeepsFixedEpoch) {
    RealClock clock;
    const SteadyTime anchor = clock.anchorSteady();
    const RuntimeTime first = clock.now();
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_EQ(clock.name(), "real");
    EXPECT_GE(first.nanoseconds(), 0);

    // 不依赖 sleep：忙等到锚点后至少 2 ms（有上限，避免调度异常时死等）。
    const auto busyDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((clock.steadyNow() - anchor) < milliseconds(2) &&
           std::chrono::steady_clock::now() < busyDeadline) {
        std::this_thread::yield();
    }
    const RuntimeTime second = clock.now();
    const SteadyTime steadyAfter = clock.steadyNow();
    EXPECT_GE(second.nanoseconds(), first.nanoseconds());
    EXPECT_GE(second.nanoseconds(), milliseconds(2).count());
    EXPECT_GE((steadyAfter - anchor).count(), second.nanoseconds());
    EXPECT_LT((steadyAfter - anchor).count() - second.nanoseconds(), seconds(5.0).count());
    EXPECT_GE(steadyAfter, anchor);

    // wallNow 只用于系统管理/日志，与系统时钟一致。
    const auto wall = clock.wallNow();
    const auto wallAfter = std::chrono::system_clock::now();
    const auto wallDeltaMs = std::chrono::duration_cast<std::chrono::milliseconds>(wallAfter - wall).count();
    EXPECT_GE(wallDeltaMs, 0);
    EXPECT_LT(wallDeltaMs, 30000);

    // epoch 固定为 1，时间前进不改变 epoch。
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_GE(clock.now().nanoseconds(), second.nanoseconds());
}

TEST(SimulationClockTest, InitialStateAndDirectAdvance) {
    SimulationClock defaultClock;
    EXPECT_EQ(defaultClock.now().nanoseconds(), 0);
    EXPECT_EQ(defaultClock.initialTime().nanoseconds(), 0);
    EXPECT_EQ(defaultClock.epoch(), 1u);
    EXPECT_EQ(defaultClock.name(), "simulation");
    EXPECT_FALSE(defaultClock.isPaused());
    EXPECT_DOUBLE_EQ(defaultClock.rate(), 1.0);
    EXPECT_EQ(defaultClock.totalAdvanced().count(), 0);
    EXPECT_EQ(defaultClock.advanceCount(), 0u);
    EXPECT_EQ(defaultClock.ignoredAdvanceCount(), 0u);
    EXPECT_EQ(defaultClock.jumpCount(), 0u);
    EXPECT_EQ(defaultClock.resetCount(), 0u);

    SimulationClock clock(at(100.5));
    EXPECT_EQ(clock.now().nanoseconds(), at(100.5).nanoseconds());
    EXPECT_EQ(clock.initialTime().nanoseconds(), at(100.5).nanoseconds());
    clock.advance(Duration{0});
    EXPECT_EQ(clock.now().nanoseconds(), at(100.5).nanoseconds());
    EXPECT_EQ(clock.advanceCount(), 1u);
    clock.advance(milliseconds(250));
    EXPECT_EQ(clock.now().nanoseconds(), at(100.75).nanoseconds());
    EXPECT_EQ(clock.totalAdvanced().count(), milliseconds(250).count());
    EXPECT_EQ(clock.advanceCount(), 2u);
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_EQ(clock.jumpCount(), 0u);
    EXPECT_EQ(clock.resetCount(), 0u);
}

TEST(SimulationClockTest, AdvanceByWallHonorsRateAndDoesNotWaitRealTime) {
    SimulationClock clock(at(10.0));
    clock.setRate(2.0);
    clock.advanceByWall(milliseconds(100));  // +200 ms
    EXPECT_EQ(clock.now().nanoseconds(), at(10.25).nanoseconds() - milliseconds(50).count());
    clock.setRate(0.5);
    clock.advanceByWall(milliseconds(100));  // +50 ms
    EXPECT_EQ(clock.now().nanoseconds(), at(10.25).nanoseconds());
    clock.advanceByWall(Duration{3});  // 1.5 ns -> 四舍五入 2 ns
    EXPECT_EQ(clock.now().nanoseconds(), at(10.25).nanoseconds() + 2);
    // advance 直接推进业务时间，不受 rate 影响。
    clock.setRate(3.0);
    clock.advance(milliseconds(10));
    EXPECT_EQ(clock.now().nanoseconds(), at(10.25).nanoseconds() + 2 + milliseconds(10).count());
    EXPECT_EQ(clock.totalAdvanced().count(), milliseconds(200 + 50 + 10).count() + 2);
    EXPECT_EQ(clock.advanceCount(), 4u);
    EXPECT_EQ(clock.epoch(), 1u);

    // 一小时业务时间立即完成，证明 advanceByWall 只做算术而不等待真实墙钟。
    SimulationClock fast(at(0.0));
    const auto wallStart = std::chrono::steady_clock::now();
    fast.advanceByWall(seconds(3600.0));
    const auto wallElapsed = elapsedMs(std::chrono::steady_clock::now() - wallStart);
    EXPECT_LT(wallElapsed, 5000);
    EXPECT_EQ(fast.now().nanoseconds(), seconds(3600.0).count());
    EXPECT_EQ(fast.advanceCount(), 1u);
}

TEST(SimulationClockTest, PausedStateBlocksBusinessTimeAdvance) {
    SimulationClock clock(at(20.0));
    clock.setPaused(true);
    EXPECT_TRUE(clock.isPaused());
    const RuntimeTime before = clock.now();
    clock.advance(seconds(5.0));
    clock.advanceByWall(seconds(2.0));
    EXPECT_EQ(clock.now().nanoseconds(), before.nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_EQ(clock.totalAdvanced().count(), 0);
    EXPECT_EQ(clock.advanceCount(), 0u);
    EXPECT_EQ(clock.ignoredAdvanceCount(), 2u);

    // jumpTo 在暂停时仍可重定位并递增 epoch；暂停与倍率保持。
    clock.setRate(4.0);
    clock.jumpTo(at(5.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 2u);
    EXPECT_TRUE(clock.isPaused());
    EXPECT_DOUBLE_EQ(clock.rate(), 4.0);
    clock.advance(seconds(1.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(clock.ignoredAdvanceCount(), 3u);

    // 恢复后按当前 rate 正常推进。
    clock.setPaused(false);
    clock.advance(seconds(1.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(6.0).nanoseconds());
    EXPECT_EQ(clock.totalAdvanced().count(), seconds(1.0).count());
    EXPECT_EQ(clock.advanceCount(), 1u);
    EXPECT_EQ(clock.ignoredAdvanceCount(), 3u);
    clock.setPaused(true);
    clock.advanceByWall(milliseconds(250));  // rate 4 -> 本应 +1 s，但暂停时忽略
    EXPECT_EQ(clock.now().nanoseconds(), at(6.0).nanoseconds());
    EXPECT_EQ(clock.ignoredAdvanceCount(), 4u);
}

TEST(SimulationClockTest, RejectsInvalidRateWithoutChangingState) {
    SimulationClock clock(at(1.0));
    const double invalidRates[] = {
        0.0,
        -0.0,
        -1.0,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };
    for (double invalidRate : invalidRates) {
        EXPECT_THROW(clock.setRate(invalidRate), std::invalid_argument);
        EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
        EXPECT_EQ(clock.now().nanoseconds(), at(1.0).nanoseconds());
        EXPECT_EQ(clock.epoch(), 1u);
    }
    clock.setRate(2.5);
    EXPECT_DOUBLE_EQ(clock.rate(), 2.5);
    clock.setRate(1.0e-9);
    EXPECT_DOUBLE_EQ(clock.rate(), 1.0e-9);
    clock.setRate(1000.0);
    EXPECT_DOUBLE_EQ(clock.rate(), 1000.0);
    EXPECT_EQ(clock.now().nanoseconds(), at(1.0).nanoseconds());
}

TEST(SimulationClockTest, JumpToAndResetIncrementEpochAndInvalidateOldData) {
    SimulationClock clock(at(10.0));
    clock.setRate(2.0);
    clock.advance(milliseconds(500));
    EXPECT_EQ(clock.now().nanoseconds(), at(10.5).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);

    clock.jumpTo(at(30.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(30.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 2u);
    EXPECT_EQ(clock.jumpCount(), 1u);
    EXPECT_DOUBLE_EQ(clock.rate(), 2.0);
    EXPECT_FALSE(clock.isPaused());

    // jumpTo 允许向后显式回跳，但必须递增 epoch。
    clock.jumpTo(at(5.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 3u);
    EXPECT_EQ(clock.jumpCount(), 2u);

    // 即使目标等于当前时间，jumpTo 仍递增 epoch。
    clock.jumpTo(at(5.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 4u);
    EXPECT_EQ(clock.jumpCount(), 3u);

    // jump 不计入 totalAdvanced。
    EXPECT_EQ(clock.totalAdvanced().count(), milliseconds(500).count());

    // reset 回到构造时初始时间，恢复未暂停/rate=1，并递增 epoch。
    clock.setPaused(true);
    clock.reset();
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.initialTime().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 5u);
    EXPECT_EQ(clock.resetCount(), 1u);
    EXPECT_FALSE(clock.isPaused());
    EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
    EXPECT_EQ(clock.totalAdvanced().count(), milliseconds(500).count());
    EXPECT_EQ(clock.jumpCount(), 3u);

    clock.reset();
    EXPECT_EQ(clock.epoch(), 6u);
    EXPECT_EQ(clock.resetCount(), 2u);
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());

    // reset 后可按初始 rate 正常推进。
    clock.advance(milliseconds(125));
    EXPECT_EQ(clock.now().nanoseconds(), at(10.125).nanoseconds());
    EXPECT_EQ(clock.epoch(), 6u);
}

TEST(SimulationClockTest, RejectsNegativeDeltaAndOverflowWithoutChangingState) {
    SimulationClock clock(at(1.0));
    EXPECT_THROW(clock.advance(Duration{-1}), std::invalid_argument);
    EXPECT_THROW(clock.advance(milliseconds(-10)), std::invalid_argument);
    EXPECT_THROW(clock.advanceByWall(Duration{-1}), std::invalid_argument);
    EXPECT_THROW(clock.advanceByWall(seconds(-0.5)), std::invalid_argument);
    EXPECT_EQ(clock.now().nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_EQ(clock.advanceCount(), 0u);
    EXPECT_EQ(clock.totalAdvanced().count(), 0);
    EXPECT_EQ(clock.ignoredAdvanceCount(), 0u);

    // 暂停时负时长仍在校验阶段被拒绝，不计入 ignored。
    clock.setPaused(true);
    EXPECT_THROW(clock.advance(Duration{-1}), std::invalid_argument);
    EXPECT_EQ(clock.ignoredAdvanceCount(), 0u);
    clock.setPaused(false);

    // advance 溢出：状态不变。
    clock.jumpTo(RuntimeTime::fromNanoseconds(std::numeric_limits<std::int64_t>::max() - 10));
    const RuntimeTime nearMax = clock.now();
    const std::uint64_t epochBeforeOverflow = clock.epoch();
    EXPECT_THROW(clock.advance(Duration{20}), std::overflow_error);
    EXPECT_EQ(clock.now().nanoseconds(), nearMax.nanoseconds());
    EXPECT_EQ(clock.epoch(), epochBeforeOverflow);
    EXPECT_EQ(clock.advanceCount(), 0u);
    EXPECT_EQ(clock.totalAdvanced().count(), 0);

    // advanceByWall 溢出：状态不变。
    SimulationClock wallClock(at(0.0));
    wallClock.setRate(1.0e18);
    EXPECT_THROW(wallClock.advanceByWall(seconds(1.0)), std::overflow_error);
    EXPECT_EQ(wallClock.now().nanoseconds(), 0);
    EXPECT_EQ(wallClock.epoch(), 1u);
    EXPECT_EQ(wallClock.advanceCount(), 0u);
    EXPECT_EQ(wallClock.totalAdvanced().count(), 0);

    SimulationClock massiveClock(at(0.0));
    massiveClock.setRate(std::numeric_limits<double>::max());
    EXPECT_THROW(massiveClock.advanceByWall(Duration{1}), std::overflow_error);
    EXPECT_EQ(massiveClock.now().nanoseconds(), 0);
    EXPECT_EQ(massiveClock.advanceCount(), 0u);
    EXPECT_EQ(massiveClock.totalAdvanced().count(), 0);

    // 累计统计跨 reset 累加溢出时饱和，不产生有符号溢出未定义行为。
    SimulationClock saturated(at(0.0));
    saturated.advance(Duration{std::numeric_limits<std::int64_t>::max()});
    EXPECT_EQ(saturated.now().nanoseconds(), std::numeric_limits<std::int64_t>::max());
    saturated.reset();
    saturated.advance(Duration{std::numeric_limits<std::int64_t>::max()});
    EXPECT_EQ(saturated.now().nanoseconds(), std::numeric_limits<std::int64_t>::max());
    EXPECT_EQ(saturated.totalAdvanced().count(), std::numeric_limits<std::int64_t>::max());

    // 接近上界但仍可容纳的推进成功。
    SimulationClock nearLimit(at(0.0));
    nearLimit.jumpTo(RuntimeTime::fromNanoseconds(std::numeric_limits<std::int64_t>::max() - 10));
    nearLimit.advance(Duration{10});
    EXPECT_EQ(nearLimit.now().nanoseconds(), std::numeric_limits<std::int64_t>::max());
    EXPECT_EQ(nearLimit.advanceCount(), 1u);
}

TEST(SimulationClockTest, ConcurrentReadsObserveMonotonicTimeWithinOneEpoch) {
    SimulationClock clock(at(0.0));
    constexpr int kSteps = 5000;
    const Duration step = milliseconds(1);
    std::atomic<bool> started{false};
    std::atomic<bool> done{false};
    std::atomic<int> errors{0};
    std::atomic<int> reads{0};
    std::thread reader([&] {
        std::int64_t lastNs = -1;
        while (!done.load(std::memory_order_acquire)) {
            const RuntimeTime current = clock.now();
            const std::uint64_t epoch = clock.epoch();
            if (current.nanoseconds() < lastNs || epoch != 1u) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            lastNs = current.nanoseconds();
            reads.fetch_add(1, std::memory_order_relaxed);
            started.store(true, std::memory_order_release);
        }
    });
    while (!started.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    for (int i = 0; i < kSteps; ++i) {
        clock.advance(step);
    }
    done.store(true, std::memory_order_release);
    reader.join();
    EXPECT_EQ(errors.load(), 0);
    EXPECT_GT(reads.load(), 0);
    EXPECT_EQ(clock.now().nanoseconds(), (kSteps * step).count());
    EXPECT_EQ(clock.advanceCount(), static_cast<std::uint64_t>(kSteps));
    EXPECT_EQ(clock.epoch(), 1u);
}

TEST(ReplayClockTest, InitialStateAndNonDecreasingAdvance) {
    ReplayClock defaultClock;
    EXPECT_EQ(defaultClock.now().nanoseconds(), 0);
    EXPECT_EQ(defaultClock.initialTime().nanoseconds(), 0);
    EXPECT_EQ(defaultClock.epoch(), 1u);
    EXPECT_EQ(defaultClock.name(), "replay");
    EXPECT_FALSE(defaultClock.dataAvailable());
    EXPECT_EQ(defaultClock.acceptedAdvanceCount(), 0u);
    EXPECT_EQ(defaultClock.rejectedAdvanceCount(), 0u);

    ReplayClock clock(at(100.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(100.0).nanoseconds());
    EXPECT_EQ(clock.initialTime().nanoseconds(), at(100.0).nanoseconds());
    // 等于当前时间也算非递减，接受但不改变时间与 dataAvailable。
    EXPECT_TRUE(clock.tryAdvanceTo(at(100.0)));
    EXPECT_EQ(clock.now().nanoseconds(), at(100.0).nanoseconds());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    clock.setDataAvailable(true);
    EXPECT_TRUE(clock.dataAvailable());
    EXPECT_TRUE(clock.tryAdvanceTo(at(100.0)));
    EXPECT_TRUE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 2u);

    // 前进到新时刻：epoch 不变，dataAvailable 清零等待驱动器重新标记。
    clock.advanceTo(at(101.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(101.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 3u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 0u);
    clock.setDataAvailable(true);
    clock.advanceTo(at(102.5));
    EXPECT_EQ(clock.now().nanoseconds(), at(102.5).nanoseconds());
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_EQ(clock.acceptedAdvanceCount(), 4u);
    // 不读取真实墙钟：跳到一小时后的业务时间应立即返回。
    const auto wallStart = std::chrono::steady_clock::now();
    clock.advanceTo(at(3600.0));
    const auto wallElapsed = elapsedMs(std::chrono::steady_clock::now() - wallStart);
    EXPECT_LT(wallElapsed, 5000);
    EXPECT_EQ(clock.now().nanoseconds(), at(3600.0).nanoseconds());
}

TEST(ReplayClockTest, RejectsBackwardAdvanceAndKeepsState) {
    ReplayClock clock(at(10.0));
    clock.setDataAvailable(true);
    EXPECT_THROW(clock.advanceTo(at(9.0)), std::invalid_argument);
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_TRUE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 0u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 1u);
    EXPECT_EQ(clock.jumpCount(), 0u);
    EXPECT_EQ(clock.resetCount(), 0u);

    EXPECT_FALSE(clock.tryAdvanceTo(at(9.5)));
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_TRUE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 0u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 2u);

    // 被拒绝的回退不破坏后续前进。
    EXPECT_TRUE(clock.tryAdvanceTo(at(11.0)));
    EXPECT_EQ(clock.now().nanoseconds(), at(11.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 1u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 2u);
}

TEST(ReplayClockTest, JumpToAndResetAdvanceEpochAndAllowReposition) {
    ReplayClock clock(at(50.0));
    clock.advanceTo(at(60.0));
    clock.setDataAvailable(true);
    EXPECT_EQ(clock.epoch(), 1u);

    // jumpTo 允许显式回退，递增 epoch 并使 dataAvailable 失效。
    clock.jumpTo(at(5.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(5.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 2u);
    EXPECT_EQ(clock.jumpCount(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 1u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 0u);

    clock.setDataAvailable(true);
    clock.advanceTo(at(6.0));
    EXPECT_EQ(clock.now().nanoseconds(), at(6.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 2u);
    EXPECT_EQ(clock.acceptedAdvanceCount(), 2u);
    // 新 epoch 内仍禁止回退。
    EXPECT_THROW(clock.advanceTo(at(5.5)), std::invalid_argument);
    EXPECT_EQ(clock.now().nanoseconds(), at(6.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 2u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 1u);

    // reset 回到构造时初始时间（不是 0），递增 epoch 并失效 dataAvailable。
    clock.setDataAvailable(true);
    clock.reset();
    EXPECT_EQ(clock.now().nanoseconds(), at(50.0).nanoseconds());
    EXPECT_EQ(clock.initialTime().nanoseconds(), at(50.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 3u);
    EXPECT_EQ(clock.resetCount(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 2u);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 1u);
    EXPECT_EQ(clock.jumpCount(), 1u);

    // reset 后可重新推进，且不能早于初始时间。
    EXPECT_TRUE(clock.tryAdvanceTo(at(50.0)));
    EXPECT_EQ(clock.acceptedAdvanceCount(), 3u);
    EXPECT_TRUE(clock.tryAdvanceTo(at(51.0)));
    EXPECT_EQ(clock.now().nanoseconds(), at(51.0).nanoseconds());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 4u);
    EXPECT_THROW(clock.advanceTo(at(50.5)), std::invalid_argument);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 2u);

    clock.reset();
    EXPECT_EQ(clock.epoch(), 4u);
    EXPECT_EQ(clock.resetCount(), 2u);
    EXPECT_EQ(clock.now().nanoseconds(), at(50.0).nanoseconds());

    // 默认初始时间 0：reset 回到 0。
    ReplayClock zeroClock;
    zeroClock.advanceTo(at(3.0));
    zeroClock.reset();
    EXPECT_EQ(zeroClock.now().nanoseconds(), 0);
    EXPECT_EQ(zeroClock.epoch(), 2u);
}

TEST(ReplayClockTest, SnapshotReportsConsistentState) {
    ReplayClock clock(at(1.0));
    clock.advanceTo(at(2.0));
    clock.setDataAvailable(true);
    clock.jumpTo(at(0.5));
    clock.reset();
    EXPECT_FALSE(clock.tryAdvanceTo(at(0.25)));

    const ReplayClock::Snapshot snapshot = clock.snapshot();
    EXPECT_EQ(snapshot.now.nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(snapshot.epoch, 3u);  // 初始 1 + jumpTo 1 + reset 1
    EXPECT_FALSE(snapshot.dataAvailable);
    EXPECT_EQ(snapshot.acceptedAdvanceCount, 1u);
    EXPECT_EQ(snapshot.rejectedAdvanceCount, 1u);
    EXPECT_EQ(snapshot.jumpCount, 1u);
    EXPECT_EQ(snapshot.resetCount, 1u);
    EXPECT_EQ(clock.now().nanoseconds(), snapshot.now.nanoseconds());
    EXPECT_EQ(clock.epoch(), snapshot.epoch);
    EXPECT_EQ(clock.dataAvailable(), snapshot.dataAvailable);
    EXPECT_EQ(clock.acceptedAdvanceCount(), snapshot.acceptedAdvanceCount);
    EXPECT_EQ(clock.rejectedAdvanceCount(), snapshot.rejectedAdvanceCount);
    EXPECT_EQ(clock.jumpCount(), snapshot.jumpCount);
    EXPECT_EQ(clock.resetCount(), snapshot.resetCount);
}

TEST(ReplayClockTest, EpochStrictlyIncreasesAcrossEveryJumpAndReset) {
    ReplayClock clock;
    std::uint64_t expectedEpoch = 1u;
    for (int i = 0; i < 5; ++i) {
        clock.jumpTo(at(static_cast<double>(i)));
        ++expectedEpoch;
        EXPECT_EQ(clock.epoch(), expectedEpoch);
    }
    for (int i = 0; i < 3; ++i) {
        clock.reset();
        ++expectedEpoch;
        EXPECT_EQ(clock.epoch(), expectedEpoch);
    }
    EXPECT_EQ(clock.jumpCount(), 5u);
    EXPECT_EQ(clock.resetCount(), 3u);
    EXPECT_EQ(clock.now().nanoseconds(), 0);
}

TEST(ReplayClockTest, ConcurrentSnapshotsObserveMonotonicTimeWithinEpoch) {
    ReplayClock clock(at(0.0));
    constexpr int kSteps = 3000;
    std::atomic<bool> started{false};
    std::atomic<bool> done{false};
    std::atomic<int> errors{0};
    std::atomic<int> reads{0};
    std::thread reader([&] {
        std::int64_t lastNs = -1;
        while (!done.load(std::memory_order_acquire)) {
            const ReplayClock::Snapshot snapshot = clock.snapshot();
            if (snapshot.now.nanoseconds() < lastNs || snapshot.epoch != 1u) {
                errors.fetch_add(1, std::memory_order_relaxed);
            }
            lastNs = snapshot.now.nanoseconds();
            reads.fetch_add(1, std::memory_order_relaxed);
            started.store(true, std::memory_order_release);
        }
    });
    while (!started.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    for (int i = 1; i <= kSteps; ++i) {
        clock.advanceTo(RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(i) * 1000));
    }
    done.store(true, std::memory_order_release);
    reader.join();
    EXPECT_EQ(errors.load(), 0);
    EXPECT_GT(reads.load(), 0);
    EXPECT_EQ(clock.now().nanoseconds(), static_cast<std::int64_t>(kSteps) * 1000);
    EXPECT_EQ(clock.acceptedAdvanceCount(), static_cast<std::uint64_t>(kSteps));
    EXPECT_EQ(clock.epoch(), 1u);
}

}  // namespace boomBirds
