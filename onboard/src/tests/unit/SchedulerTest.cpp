#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "runtime/clock/IClock.hpp"
#include "runtime/scheduler/TaskScheduler.hpp"

namespace boomBirds {
namespace {

/// 业务时域手动时钟：只由测试显式推进，用于无竞态的调度测试。
class ManualClock final : public IClock {
public:
    explicit ManualClock(RuntimeTime start = RuntimeTime{}) : now_(start) {}

    RuntimeTime now() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return now_;
    }
    std::uint64_t epoch() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return epoch_;
    }
    std::string name() const override { return "manual-test"; }

    void advance(Duration duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ += duration;
    }
    void jumpTo(RuntimeTime time) {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ = time;
        ++epoch_;
    }

private:
    mutable std::mutex mutex_;
    RuntimeTime now_;
    std::uint64_t epoch_{1};
};

/// 线程模式用的真实单调时钟：业务时间随 steady_clock 推进，等价于 RealClock 的最小实现。
class WallClock final : public IClock {
public:
    WallClock() : anchor_(std::chrono::steady_clock::now()) {}

    RuntimeTime now() const override {
        return RuntimeTime{std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - anchor_)};
    }
    std::uint64_t epoch() const override { return 1; }
    std::string name() const override { return "wall-test"; }

private:
    std::chrono::steady_clock::time_point anchor_;
};

class ManualSchedulerTest : public ::testing::Test {
protected:
    ManualSchedulerTest() : clock(std::make_shared<ManualClock>()), scheduler(clock, true) {}

    std::shared_ptr<ManualClock> clock;
    TaskScheduler scheduler;
};

TEST_F(ManualSchedulerTest, PeriodicRunsOnAbsoluteGrid) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    EXPECT_EQ(scheduler.poll(), 0u);  // t=0，尚未到期
    clock->advance(milliseconds(99));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(1));  // t=100ms
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 1);

    // 绝对时间：下一次截止仍是 200ms，而不是 poll 时刻 + period。
    clock->advance(milliseconds(100));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(scheduler.poll(), 0u);

    const auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->name, "control");
    EXPECT_EQ(metrics->kind, TaskKind::Periodic);
    EXPECT_EQ(metrics->period, milliseconds(100));
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->failureCount, 0u);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->droppedCount, 0u);
    EXPECT_EQ(metrics->executionSamples, 2u);
    EXPECT_GE(metrics->meanExecutionTimeMs, 0.0);
    EXPECT_LE(metrics->meanExecutionTimeMs, metrics->maxExecutionTimeMs);
    EXPECT_GE(metrics->maxExecutionTimeMs, 0.0);
    // 仅 2 个样本时，最近秩法 p95/p99 均取最大值。
    EXPECT_NEAR(metrics->p95ExecutionTimeMs, metrics->maxExecutionTimeMs, 1e-12);
    EXPECT_NEAR(metrics->p99ExecutionTimeMs, metrics->maxExecutionTimeMs, 1e-12);
    EXPECT_DOUBLE_EQ(metrics->maxJitterMs, 0.0);
}

TEST_F(ManualSchedulerTest, LateStartRecordsJitterAndKeepsAbsoluteGrid) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    clock->advance(milliseconds(110));  // 截止 100ms，poll 晚 10ms
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 1);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);  // 仍在当前周期窗口内，不算完整错过
    EXPECT_NEAR(metrics->maxJitterMs, 10.0, 1e-6);
    EXPECT_GE(metrics->lastExecutionTimeMs, 0.0);

    // 下一次截止仍为 200ms（不是 110+100=210ms）。
    clock->advance(milliseconds(89));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(1));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 2);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_NEAR(metrics->maxJitterMs, 10.0, 1e-6);
}

TEST_F(ManualSchedulerTest, MissedPeriodsAreCountedAndSkippedWithoutBurst) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    // 从 0 直接推进到 350ms：100/200ms 两个完整周期错过；当前窗口槽 300ms 执行一次。
    clock->advance(milliseconds(350));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 1);  // 不补跑 100/200ms 两个槽
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->deadlineMissCount, 2u);
    EXPECT_EQ(metrics->droppedCount, 2u);
    EXPECT_EQ(metrics->deadlineMissCount, metrics->droppedCount);
    EXPECT_NEAR(metrics->maxJitterMs, 50.0, 1e-6);  // 槽 300ms，实际 350ms
    EXPECT_EQ(metrics->executionSamples, 1u);       // 被跳过的槽不产生耗时样本

    // 同一时刻重复 poll 不补跑。
    EXPECT_EQ(scheduler.poll(), 0u);
    EXPECT_EQ(calls, 1);

    // 400ms 的正常槽照常执行，仍不补跑错过的槽。
    clock->advance(milliseconds(50));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 2);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->deadlineMissCount, 2u);
    EXPECT_EQ(metrics->droppedCount, 2u);
    EXPECT_NEAR(metrics->maxJitterMs, 50.0, 1e-6);
}

TEST_F(ManualSchedulerTest, PeriodicEventAndBackgroundAreDrivenByPoll) {
    std::vector<std::string> order;
    ASSERT_TRUE(scheduler.addPeriodic("periodic", milliseconds(100), [&] { order.push_back("periodic"); }));
    ASSERT_TRUE(scheduler.addEvent("event", [&] { order.push_back("event"); }));
    ASSERT_TRUE(scheduler.addBackground("background", milliseconds(100), [&] { order.push_back("background"); }));
    ASSERT_TRUE(scheduler.start().isOk());

    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(100));
    scheduler.notify("event");
    scheduler.notify("event");  // 合并，不积压
    EXPECT_EQ(scheduler.poll(), 3u);
    EXPECT_EQ(order, (std::vector<std::string>{"periodic", "event", "background"}));

    const auto all = scheduler.metrics();
    ASSERT_EQ(all.size(), 3u);
    EXPECT_EQ(all[0].name, "periodic");
    EXPECT_EQ(all[0].kind, TaskKind::Periodic);
    EXPECT_EQ(all[1].name, "event");
    EXPECT_EQ(all[1].kind, TaskKind::Event);
    EXPECT_EQ(all[1].period, ZERO_DURATION);
    EXPECT_EQ(all[2].name, "background");
    EXPECT_EQ(all[2].kind, TaskKind::Background);
    EXPECT_EQ(all[1].executionCount, 1u);

    clock->advance(milliseconds(100));
    EXPECT_EQ(scheduler.poll(), 2u);  // 事件 pending 已被清除，仅周期+后台
    EXPECT_EQ(order, (std::vector<std::string>{"periodic", "event", "background", "periodic", "background"}));
    EXPECT_EQ(scheduler.metrics("periodic")->executionCount, 2u);
    EXPECT_EQ(scheduler.metrics("background")->executionCount, 2u);
    EXPECT_EQ(scheduler.metrics("event")->executionCount, 1u);
}

TEST_F(ManualSchedulerTest, EventNotifyCoalescesAndNotifyDuringExecutionIsHonoured) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addEvent("event", [&] {
        ++calls;
        if (calls == 1) {
            scheduler.notify("event");  // 执行期间 notify 必须在下一个调度机会生效
        }
    }));

    // start 之前的 notify 被忽略。
    scheduler.notify("event");
    ASSERT_TRUE(scheduler.start().isOk());
    EXPECT_EQ(scheduler.poll(), 0u);

    scheduler.notify("event");
    scheduler.notify("event");
    scheduler.notify("event");
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(scheduler.poll(), 1u);  // 第一次执行期间的 notify 生效
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(scheduler.poll(), 0u);
    EXPECT_EQ(calls, 2);

    scheduler.notify("missing");
    scheduler.notify("not-an-event");
    EXPECT_EQ(scheduler.poll(), 0u);

    const auto metrics = scheduler.metrics("event");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->droppedCount, 0u);
    EXPECT_DOUBLE_EQ(metrics->maxJitterMs, 0.0);
}

TEST_F(ManualSchedulerTest, CrossTaskNotifyChainsWithinSinglePoll) {
    std::vector<std::string> order;
    int selfCalls = 0;
    ASSERT_TRUE(scheduler.addEvent("input", [&] {
        order.push_back("input");
        scheduler.notify("navigation");
    }));
    ASSERT_TRUE(scheduler.addEvent("navigation", [&] {
        order.push_back("navigation");
        scheduler.notify("output");
    }));
    ASSERT_TRUE(scheduler.addEvent("output", [&] { order.push_back("output"); }));
    ASSERT_TRUE(scheduler.addEvent("self", [&] {
        order.push_back("self");
        ++selfCalls;
        if (selfCalls == 1) {
            scheduler.notify("self");  // 自身 notify：留待下一次 poll
        }
    }));
    ASSERT_TRUE(scheduler.start().isOk());

    scheduler.notify("input");
    scheduler.notify("self");
    EXPECT_EQ(scheduler.poll(), 4u);
    EXPECT_EQ(order, (std::vector<std::string>{"input", "navigation", "output", "self"}));
    EXPECT_EQ(selfCalls, 1);
    EXPECT_EQ(scheduler.poll(), 1u);  // 自 notify 在下一 poll 生效
    EXPECT_EQ(selfCalls, 2);
    EXPECT_EQ(scheduler.poll(), 0u);
    EXPECT_EQ(scheduler.metrics("input")->executionCount, 1u);
    EXPECT_EQ(scheduler.metrics("navigation")->executionCount, 1u);
    EXPECT_EQ(scheduler.metrics("output")->executionCount, 1u);
    EXPECT_EQ(scheduler.metrics("self")->executionCount, 2u);
}

TEST_F(ManualSchedulerTest, BackwardNotificationWaitsForNextPoll) {
    std::vector<std::string> order;
    ASSERT_TRUE(scheduler.addEvent("first", [&] { order.push_back("first"); }));
    ASSERT_TRUE(scheduler.addEvent("second", [&] {
        order.push_back("second");
        scheduler.notify("first");  // first 已在本次 poll 执行过 -> 保留 pending 到下一次 poll
    }));
    ASSERT_TRUE(scheduler.start().isOk());

    scheduler.notify("first");
    scheduler.notify("second");
    EXPECT_EQ(scheduler.poll(), 2u);
    EXPECT_EQ(order, (std::vector<std::string>{"first", "second"}));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(order, (std::vector<std::string>{"first", "second", "first"}));
    EXPECT_EQ(scheduler.poll(), 0u);
}

TEST_F(ManualSchedulerTest, CallbackExceptionsAreCaughtAndCounted) {
    int throwingCalls = 0;
    int healthyCalls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("thrower", milliseconds(100), [&] {
        ++throwingCalls;
        throw std::runtime_error("boom");
    }));
    ASSERT_TRUE(scheduler.addEvent("throw-event", [&] { throw 42; }));
    ASSERT_TRUE(scheduler.addPeriodic("healthy", milliseconds(100), [&] { ++healthyCalls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    clock->advance(milliseconds(100));
    scheduler.notify("throw-event");
    EXPECT_EQ(scheduler.poll(), 3u);
    EXPECT_EQ(throwingCalls, 1);
    EXPECT_EQ(healthyCalls, 1);

    auto thrower = scheduler.metrics("thrower");
    ASSERT_TRUE(thrower.has_value());
    EXPECT_EQ(thrower->executionCount, 1u);
    EXPECT_EQ(thrower->failureCount, 1u);
    auto event = scheduler.metrics("throw-event");
    ASSERT_TRUE(event.has_value());
    EXPECT_EQ(event->executionCount, 1u);
    EXPECT_EQ(event->failureCount, 1u);
    auto healthy = scheduler.metrics("healthy");
    ASSERT_TRUE(healthy.has_value());
    EXPECT_EQ(healthy->failureCount, 0u);

    // 异常不会破坏后续周期：再次 poll 仍执行。
    clock->advance(milliseconds(100));
    EXPECT_EQ(scheduler.poll(), 2u);
    EXPECT_EQ(throwingCalls, 2);
    EXPECT_EQ(healthyCalls, 2);
    EXPECT_EQ(scheduler.metrics("thrower")->failureCount, 2u);
    EXPECT_EQ(scheduler.metrics("throw-event")->failureCount, 1u);
}

TEST_F(ManualSchedulerTest, RejectsInvalidAndDuplicateRegistrations) {
    const auto noop = [] {};
    EXPECT_FALSE(scheduler.addPeriodic("", milliseconds(10), noop));
    EXPECT_FALSE(scheduler.addPeriodic("zero", ZERO_DURATION, noop));
    EXPECT_FALSE(scheduler.addPeriodic("negative", milliseconds(-5), noop));
    EXPECT_FALSE(scheduler.addPeriodic("null", milliseconds(10), nullptr));
    EXPECT_FALSE(scheduler.addEvent("", noop));
    EXPECT_FALSE(scheduler.addEvent("null-event", nullptr));
    EXPECT_FALSE(scheduler.addBackground("", milliseconds(10), noop));
    EXPECT_FALSE(scheduler.addBackground("zero-bg", ZERO_DURATION, noop));
    EXPECT_FALSE(scheduler.addBackground("null-bg", milliseconds(10), nullptr));

    EXPECT_TRUE(scheduler.addPeriodic("control", milliseconds(100), noop));
    EXPECT_FALSE(scheduler.addPeriodic("control", milliseconds(50), noop));
    EXPECT_FALSE(scheduler.addEvent("control", noop));
    EXPECT_FALSE(scheduler.addBackground("control", milliseconds(50), noop));
    EXPECT_TRUE(scheduler.addEvent("event", noop));
    EXPECT_FALSE(scheduler.addBackground("event", milliseconds(10), noop));
    EXPECT_FALSE(scheduler.addEvent("event", noop));

    EXPECT_FALSE(scheduler.metrics("missing").has_value());
    EXPECT_EQ(scheduler.metrics().size(), 2u);
}

TEST_F(ManualSchedulerTest, StopIsIdempotentAndPollNotifyAreSafeAfterStop) {
    int calls = 0;
    int eventCalls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.addEvent("event", [&] { ++eventCalls; }));

    EXPECT_EQ(scheduler.poll(), 0u);  // 未 start 不执行
    ASSERT_TRUE(scheduler.start().isOk());
    ASSERT_TRUE(scheduler.start().isOk());  // 幂等
    EXPECT_TRUE(scheduler.isRunning());
    EXPECT_TRUE(scheduler.isManualMode());

    clock->advance(milliseconds(100));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_TRUE(scheduler.stop());
    EXPECT_TRUE(scheduler.stop());  // 幂等
    EXPECT_FALSE(scheduler.isRunning());

    EXPECT_EQ(scheduler.poll(), 0u);
    scheduler.notify("event");  // stop 后安全，且不产生待执行事件
    EXPECT_EQ(scheduler.poll(), 0u);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(eventCalls, 0);

    // 重新 start：周期任务从 now()+period 重新锚定，不把未运行时间计入 miss；累计统计保留。
    clock->advance(milliseconds(250));
    ASSERT_TRUE(scheduler.start().isOk());
    clock->advance(milliseconds(99));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(1));
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 2);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);

    scheduler.notify("event");
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(eventCalls, 1);
    EXPECT_TRUE(scheduler.stop());
}

TEST_F(ManualSchedulerTest, TaskAddedAfterStartStartsFromNowPlusPeriod) {
    ASSERT_TRUE(scheduler.start().isOk());
    clock->advance(milliseconds(100));
    ASSERT_TRUE(scheduler.addPeriodic("late", milliseconds(100), [] {}));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(99));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(1));
    EXPECT_EQ(scheduler.poll(), 1u);
}

TEST_F(ManualSchedulerTest, RetainsRecentExecutionSampleWindow) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(1), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());
    for (int i = 0; i < 300; ++i) {
        clock->advance(milliseconds(1));
        ASSERT_EQ(scheduler.poll(), 1u) << "iteration " << i;
    }
    const auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(calls, 300);
    EXPECT_EQ(metrics->executionCount, 300u);
    EXPECT_EQ(metrics->executionSamples, TaskScheduler::kExecutionSampleWindow);
    EXPECT_EQ(metrics->executionSamples, 256u);
    EXPECT_GE(metrics->meanExecutionTimeMs, 0.0);
    EXPECT_LE(metrics->meanExecutionTimeMs, metrics->maxExecutionTimeMs);
    EXPECT_GE(metrics->p95ExecutionTimeMs, 0.0);
    EXPECT_LE(metrics->p95ExecutionTimeMs, metrics->maxExecutionTimeMs);
    EXPECT_GE(metrics->p99ExecutionTimeMs, metrics->p95ExecutionTimeMs);
    EXPECT_LE(metrics->p99ExecutionTimeMs, metrics->maxExecutionTimeMs);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_DOUBLE_EQ(metrics->maxJitterMs, 0.0);
}

TEST_F(ManualSchedulerTest, BackwardClockJumpReanchorsInsteadOfMassMisses) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    clock->advance(milliseconds(1000));  // 跳过 9 个完整周期，执行 1000ms 槽一次
    EXPECT_EQ(scheduler.poll(), 1u);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->deadlineMissCount, 9u);

    // 时钟回跳（epoch 递增）：重新锚定到 now+period=150ms，不把旧截止 1100ms 当作巨额迟到。
    clock->jumpTo(RuntimeTime::fromSeconds(0.05));
    EXPECT_EQ(scheduler.poll(), 0u);
    clock->advance(milliseconds(100));  // t=150ms
    EXPECT_EQ(scheduler.poll(), 1u);
    EXPECT_EQ(calls, 2);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 9u);
    EXPECT_EQ(metrics->executionCount, 2u);
}

TEST(SchedulerThreadTest, ThreadModeRunsPeriodicEventAndBackgroundAndStopsIdempotently) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    std::mutex mutex;
    std::condition_variable cv;
    int periodicCount = 0;
    int backgroundCount = 0;
    int eventCount = 0;

    ASSERT_TRUE(scheduler.addPeriodic("periodic", milliseconds(10), [&] {
        std::lock_guard<std::mutex> lock(mutex);
        ++periodicCount;
        cv.notify_all();
    }));
    ASSERT_TRUE(scheduler.addBackground("background", milliseconds(10), [&] {
        std::lock_guard<std::mutex> lock(mutex);
        ++backgroundCount;
        cv.notify_all();
    }));
    ASSERT_TRUE(scheduler.addEvent("event", [&] {
        std::lock_guard<std::mutex> lock(mutex);
        ++eventCount;
        cv.notify_all();
    }));

    ASSERT_TRUE(scheduler.start().isOk());
    EXPECT_TRUE(scheduler.isRunning());
    EXPECT_FALSE(scheduler.isManualMode());
    scheduler.notify("event");
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(3),
                                [&] { return periodicCount >= 2 && backgroundCount >= 2 && eventCount >= 1; }));
    }

    EXPECT_TRUE(scheduler.stop(seconds(2)));
    EXPECT_TRUE(scheduler.stop(seconds(2)));  // 幂等
    EXPECT_FALSE(scheduler.isRunning());

    int periodicAfterStop = 0;
    int backgroundAfterStop = 0;
    int eventAfterStop = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        periodicAfterStop = periodicCount;
        backgroundAfterStop = backgroundCount;
        eventAfterStop = eventCount;
    }
    scheduler.notify("event");  // stop 后忽略
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(periodicCount, periodicAfterStop);
        EXPECT_EQ(backgroundCount, backgroundAfterStop);
        EXPECT_EQ(eventCount, eventAfterStop);
    }
    EXPECT_EQ(scheduler.poll(), 0u);  // 线程模式 poll 不执行任务

    const auto periodicMetrics = scheduler.metrics("periodic");
    ASSERT_TRUE(periodicMetrics.has_value());
    EXPECT_EQ(periodicMetrics->executionCount, static_cast<std::uint64_t>(periodicAfterStop));
    EXPECT_EQ(periodicMetrics->failureCount, 0u);
    EXPECT_GE(periodicMetrics->executionCount, 2u);
    const auto eventMetrics = scheduler.metrics("event");
    ASSERT_TRUE(eventMetrics.has_value());
    EXPECT_EQ(eventMetrics->executionCount, 1u);
    EXPECT_EQ(eventMetrics->failureCount, 0u);
}

TEST(SchedulerThreadTest, CallbackExceptionDoesNotKillWorkerThread) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    std::mutex mutex;
    std::condition_variable cv;
    int thrownCount = 0;
    int healthyCount = 0;

    ASSERT_TRUE(scheduler.addPeriodic("thrower", milliseconds(5), [&] {
        {
            std::lock_guard<std::mutex> lock(mutex);
            ++thrownCount;
            cv.notify_all();
        }
        throw std::runtime_error("thread boom");
    }));
    ASSERT_TRUE(scheduler.addPeriodic("healthy", milliseconds(5), [&] {
        std::lock_guard<std::mutex> lock(mutex);
        ++healthyCount;
        cv.notify_all();
    }));

    ASSERT_TRUE(scheduler.start().isOk());
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(3), [&] { return thrownCount >= 3 && healthyCount >= 3; }));
    }
    EXPECT_TRUE(scheduler.stop(seconds(2)));

    int finalThrown = 0;
    int finalHealthy = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        finalThrown = thrownCount;
        finalHealthy = healthyCount;
    }
    const auto thrower = scheduler.metrics("thrower");
    ASSERT_TRUE(thrower.has_value());
    EXPECT_GE(thrower->failureCount, 3u);
    EXPECT_EQ(thrower->executionCount, static_cast<std::uint64_t>(finalThrown));
    EXPECT_EQ(thrower->failureCount, thrower->executionCount);
    const auto healthy = scheduler.metrics("healthy");
    ASSERT_TRUE(healthy.has_value());
    EXPECT_EQ(healthy->failureCount, 0u);
    EXPECT_EQ(healthy->executionCount, static_cast<std::uint64_t>(finalHealthy));
    EXPECT_GE(healthy->executionCount + thrower->executionCount, 6u);
}

TEST(SchedulerThreadTest, EventNotifyDuringExecutionRunsAgain) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    std::mutex mutex;
    std::condition_variable cv;
    int startedCount = 0;
    int finishedCount = 0;
    bool releaseFirst = false;

    ASSERT_TRUE(scheduler.addEvent("event", [&] {
        std::unique_lock<std::mutex> lock(mutex);
        ++startedCount;
        cv.notify_all();
        if (startedCount == 1) {
            cv.wait(lock, [&] { return releaseFirst; });
        }
        ++finishedCount;
        cv.notify_all();
    }));
    ASSERT_TRUE(scheduler.start().isOk());
    scheduler.notify("event");
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return startedCount == 1; }));
        scheduler.notify("event");  // 执行期间 notify
        scheduler.notify("event");  // 合并为一次
        releaseFirst = true;
        cv.notify_all();
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return finishedCount >= 2; }));
    }
    EXPECT_TRUE(scheduler.stop(seconds(2)));
    const auto metrics = scheduler.metrics("event");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->failureCount, 0u);
}

TEST(SchedulerThreadTest, StopWakesWaitingWorkersQuickly) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    ASSERT_TRUE(scheduler.addPeriodic("slow", seconds(60), [] {}));
    ASSERT_TRUE(scheduler.addEvent("idle-event", [] {}));
    ASSERT_TRUE(scheduler.addBackground("slow-bg", seconds(60), [] {}));
    ASSERT_TRUE(scheduler.start().isOk());

    const auto begin = std::chrono::steady_clock::now();
    EXPECT_TRUE(scheduler.stop(seconds(2)));
    const auto elapsedMs =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count();
    EXPECT_LT(elapsedMs, 1000);  // 等待中的工作线程必须被唤醒，而非等 60s 截止时刻
}

TEST(SchedulerThreadTest, StopTimeoutProtectsAgainstLongRunningCallback) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool release = false;
    bool finished = false;

    ASSERT_TRUE(scheduler.addEvent("stuck", [&] {
        std::unique_lock<std::mutex> lock(mutex);
        entered = true;
        cv.notify_all();
        cv.wait(lock, [&] { return release; });
        finished = true;
        cv.notify_all();
    }));
    ASSERT_TRUE(scheduler.start().isOk());
    scheduler.notify("stuck");
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return entered; }));
    }

    const auto begin = std::chrono::steady_clock::now();
    EXPECT_FALSE(scheduler.stop(milliseconds(80)));  // 超时：detach 工作线程，不无限等待
    const auto elapsedMs =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count();
    EXPECT_GE(elapsedMs, 50);
    EXPECT_LT(elapsedMs, 1000);

    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    cv.notify_all();
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return finished; }));
    }
    // 回调返回后线程应自行退出（共享状态由线程持有，不悬空）；再次 stop 确认退出。
    EXPECT_TRUE(scheduler.stop(seconds(2)));
    const auto metrics = scheduler.metrics("stuck");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->failureCount, 0u);
}

TEST(SchedulerThreadTest, StopFromCallbackDoesNotSelfDeadlock) {
    auto clock = std::make_shared<WallClock>();
    TaskScheduler scheduler(clock, false);
    std::mutex mutex;
    std::condition_variable cv;
    bool callbackDone = false;
    bool stopResult = false;

    ASSERT_TRUE(scheduler.addEvent("stopper", [&] {
        const bool result = scheduler.stop(milliseconds(200));
        std::lock_guard<std::mutex> lock(mutex);
        stopResult = result;
        callbackDone = true;
        cv.notify_all();
    }));
    ASSERT_TRUE(scheduler.start().isOk());
    scheduler.notify("stopper");
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return callbackDone; }));
        EXPECT_TRUE(stopResult);
    }
    EXPECT_TRUE(scheduler.stop(seconds(2)));
    EXPECT_FALSE(scheduler.isRunning());
    const auto metrics = scheduler.metrics("stopper");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->failureCount, 0u);
}

TEST(SchedulerConstructionTest, NullClockIsRejected) {
    EXPECT_THROW(TaskScheduler(nullptr, true), std::invalid_argument);
}

}  // namespace

TEST_F(ManualSchedulerTest, MeasuresActualFrequencySeparatelyFromTargetPeriod) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(20), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());
    for (int i = 0; i < 50; ++i) {
        clock->advance(milliseconds(20));
        ASSERT_EQ(scheduler.poll(), 1u);
    }
    const auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->period, milliseconds(20));
    EXPECT_EQ(metrics->executionCount, 50u);
    EXPECT_NEAR(metrics->measuredFrequencyHz, 50.0, 0.1);
    EXPECT_EQ(metrics->firstExecutionTime.nanoseconds(), milliseconds(20).count());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
}

TEST_F(ManualSchedulerTest, EpochJumpReanchorsWithoutMassMisses) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(20), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());
    clock->advance(milliseconds(20));
    ASSERT_EQ(scheduler.poll(), 1u);

    // jumpTo 前向跳变到 1000 s 且 epoch 递增：重锚定到 1000.02 s，不把跨 epoch 跳变计为 miss。
    clock->jumpTo(RuntimeTime::fromSeconds(1000.0));
    EXPECT_EQ(scheduler.poll(), 0u);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->droppedCount, 0u);
    EXPECT_EQ(metrics->executionCount, 1u);

    // 新 epoch 内的第一次执行不足以计算频率（窗口重新开始），不混入旧 epoch 的时间。
    clock->advance(milliseconds(20));
    EXPECT_EQ(scheduler.poll(), 1u);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_DOUBLE_EQ(metrics->measuredFrequencyHz, 0.0);
    EXPECT_EQ(calls, 2);

    clock->advance(milliseconds(20));
    EXPECT_EQ(scheduler.poll(), 1u);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 3u);
    EXPECT_NEAR(metrics->measuredFrequencyHz, 50.0, 0.1);
}

/// 模拟“poll 读 now 与读 epoch 之间发生 jumpTo”：让 epoch() 首次调用时切到新代际，
/// now() 在切换前返回旧时间。调度器必须先 epoch、再 now、再复核 epoch，避免错配。
class EpochRaceClock final : public IClock {
public:
    RuntimeTime now() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (armed_ && !jumped_) {
            return oldNow_;
        }
        return now_;
    }
    std::uint64_t epoch() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (armed_) {
            jumped_ = true;
            return 2;
        }
        return 1;
    }
    std::string name() const override { return "epoch-race"; }

    void arm(RuntimeTime oldNow, RuntimeTime newNow) {
        std::lock_guard<std::mutex> lock(mutex_);
        oldNow_ = oldNow;
        now_ = newNow;
        armed_ = true;
        jumped_ = false;
    }
    void advance(Duration duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ += duration;
    }

private:
    mutable std::mutex mutex_;
    RuntimeTime oldNow_{};
    RuntimeTime now_{};
    bool armed_{false};
    mutable bool jumped_{false};
};

TEST(SchedulerEpochRaceTest, JumpBetweenNowAndEpochReadsDoesNotCountMassMisses) {
    auto clock = std::make_shared<EpochRaceClock>();
    TaskScheduler scheduler(clock, true);
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(20), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());

    // 跳变(0 s -> 1000 s)恰好落在 now() 与 epoch() 两次读取之间。
    clock->arm(RuntimeTime{}, RuntimeTime::fromSeconds(1000.0));
    EXPECT_EQ(scheduler.poll(), 0u);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->droppedCount, 0u);
    EXPECT_EQ(metrics->executionCount, 0u);

    clock->advance(milliseconds(20));
    EXPECT_EQ(scheduler.poll(), 1u);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_EQ(metrics->droppedCount, 0u);
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(calls, 1);
}

TEST_F(ManualSchedulerTest, MeasuredFrequencyWindowRestartsAfterStopStart) {
    int calls = 0;
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(20), [&] { ++calls; }));
    ASSERT_TRUE(scheduler.start().isOk());
    for (int i = 0; i < 50; ++i) {
        clock->advance(milliseconds(20));
        ASSERT_EQ(scheduler.poll(), 1u);
    }
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_NEAR(metrics->measuredFrequencyHz, 50.0, 0.1);

    // 停机 10 s 后重启：累计计数保留，但实测频率窗口重置，不被停机间隙稀释。
    EXPECT_TRUE(scheduler.stop());
    clock->advance(milliseconds(10000));
    ASSERT_TRUE(scheduler.start().isOk());
    for (int i = 0; i < 10; ++i) {
        clock->advance(milliseconds(20));
        ASSERT_EQ(scheduler.poll(), 1u);
    }
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 60u);
    EXPECT_EQ(calls, 60);
    EXPECT_EQ(metrics->firstExecutionTime.nanoseconds(), milliseconds(20).count());
    EXPECT_NEAR(metrics->measuredFrequencyHz, 50.0, 0.1);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
}

}  // namespace boomBirds
