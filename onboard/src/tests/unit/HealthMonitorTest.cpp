#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "runtime/clock/IClock.hpp"
#include "runtime/health_monitor/HealthMonitor.hpp"
#include "runtime/logger/Logger.hpp"
#include "runtime/scheduler/TaskScheduler.hpp"

namespace boomBirds {
namespace {

class ManualClock final : public IClock {
public:
    explicit ManualClock(RuntimeTime start = RuntimeTime{}) : now_(start) {}
    RuntimeTime now() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return now_;
    }
    std::uint64_t epoch() const override { return 1; }
    std::string name() const override { return "health-test"; }
    void advance(Duration duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ += duration;
    }

private:
    mutable std::mutex mutex_;
    RuntimeTime now_;
};

class TempDir {
public:
    TempDir() {
        static std::atomic<int> counter{0};
        path_ = std::filesystem::temp_directory_path() /
                ("bb_health_test_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
                 std::to_string(counter.fetch_add(1)));
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
        std::filesystem::create_directories(path_, ec);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

bool hasReasonContaining(const HealthSnapshot& snapshot, const std::string& first, const std::string& second) {
    for (const auto& reason : snapshot.reasons) {
        if (reason.find(first) != std::string::npos && reason.find(second) != std::string::npos) {
            return true;
        }
    }
    return false;
}

TEST(HealthMonitorTest, ReportsTaskMetricsAndProcResources) {
    const bool procAvailable =
        std::filesystem::exists("/proc/self/statm") && std::filesystem::exists("/proc/self/stat");
    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(20), [] {}));
    ASSERT_TRUE(scheduler.addEvent("event", [] {}));
    ASSERT_TRUE(scheduler.start().isOk());

    HealthMonitor monitor(scheduler);  // const 引用构造（非拥有）
    const RuntimeTime now = RuntimeTime::fromSeconds(3.25);
    HealthSnapshot snapshot = monitor.sample(now);
    EXPECT_EQ(snapshot.timestamp, now);
    EXPECT_TRUE(snapshot.healthy);
    EXPECT_TRUE(snapshot.reasons.empty());
    ASSERT_EQ(snapshot.tasks.size(), 2u);
    EXPECT_EQ(snapshot.tasks[0].name, "control");
    EXPECT_EQ(snapshot.tasks[0].kind, TaskKind::Periodic);
    EXPECT_EQ(snapshot.tasks[1].name, "event");
    EXPECT_EQ(snapshot.tasks[1].kind, TaskKind::Event);

    if (procAvailable) {
        ASSERT_TRUE(snapshot.rssBytes.has_value());
        EXPECT_GT(*snapshot.rssBytes, 0u);
        EXPECT_LT(*snapshot.rssBytes, static_cast<std::uint64_t>(64) * 1024ULL * 1024ULL * 1024ULL);
        EXPECT_FALSE(snapshot.processCpuPercent.has_value());  // 首次采样只建立 CPU 基准

        // 真实 /proc：做一点 CPU 工作并经过可测量的间隔后，第二次采样应给出非负有限 CPU%。
        std::atomic<std::uint64_t> spin{0};
        const auto busyUntil = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
        while (std::chrono::steady_clock::now() < busyUntil) {
            spin.fetch_add(1, std::memory_order_relaxed);
        }
        const HealthSnapshot second = monitor.sample(now + seconds(0.02));
        EXPECT_EQ(second.timestamp, now + seconds(0.02));
        EXPECT_TRUE(second.healthy);
        ASSERT_TRUE(second.rssBytes.has_value());
        EXPECT_GT(*second.rssBytes, 0u);
        ASSERT_TRUE(second.processCpuPercent.has_value());
        EXPECT_TRUE(std::isfinite(*second.processCpuPercent));
        EXPECT_GE(*second.processCpuPercent, 0.0);

        const ProcMetrics raw = HealthMonitor::readProcSelf();
        ASSERT_TRUE(raw.rssBytes.has_value());
        EXPECT_GT(*raw.rssBytes, 0u);
        ASSERT_TRUE(raw.cpuTicks.has_value());
    } else {
        EXPECT_FALSE(snapshot.rssBytes.has_value());
        EXPECT_FALSE(snapshot.processCpuPercent.has_value());
        EXPECT_TRUE(snapshot.healthy);  // /proc 不可用不崩溃，也不默认判为不健康
    }
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, TaskFailuresReflectInHealthSnapshotAndHonourThreshold) {
    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.addEvent("failing-task", [] { throw std::runtime_error("boom"); }));
    ASSERT_TRUE(scheduler.addPeriodic("healthy-task", milliseconds(100), [] {}));
    ASSERT_TRUE(scheduler.start().isOk());
    scheduler.notify("failing-task");
    ASSERT_EQ(scheduler.poll(), 1u);

    HealthMonitor defaultMonitor(scheduler);  // 默认 maxTotalFailures=0
    const HealthSnapshot snapshot = defaultMonitor.sample(RuntimeTime::fromSeconds(1.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_TRUE(hasReasonContaining(snapshot, "failure", "failing-task"));
    ASSERT_EQ(snapshot.tasks.size(), 2u);
    EXPECT_EQ(snapshot.tasks[0].name, "failing-task");
    EXPECT_EQ(snapshot.tasks[0].failureCount, 1u);
    EXPECT_EQ(snapshot.tasks[0].executionCount, 1u);
    EXPECT_EQ(snapshot.tasks[1].failureCount, 0u);

    // 调用者可放宽总失败阈值：累计 1 次健康、2 次不健康。
    HealthMonitorConfig relaxedConfig;
    relaxedConfig.thresholds.maxTotalFailures = 1;
    HealthMonitor relaxedMonitor(scheduler, relaxedConfig);
    EXPECT_TRUE(relaxedMonitor.sample(RuntimeTime::fromSeconds(1.1)).healthy);

    scheduler.notify("failing-task");
    ASSERT_EQ(scheduler.poll(), 1u);
    const HealthSnapshot second = relaxedMonitor.sample(RuntimeTime::fromSeconds(1.2));
    EXPECT_FALSE(second.healthy);
    ASSERT_FALSE(second.reasons.empty());
    EXPECT_NE(second.reasons[0].find("total=2"), std::string::npos);
    EXPECT_NE(second.reasons[0].find("threshold=1"), std::string::npos);
    EXPECT_EQ(second.tasks[0].failureCount, 2u);
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, DeadlineMissRatioThresholdIsExplicitAndConfigurable) {
    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [] {}));
    ASSERT_TRUE(scheduler.start().isOk());
    HealthMonitorConfig config;
    config.thresholds.maxTotalFailures = 0;
    config.thresholds.maxDeadlineMissRatio = 0.10;
    config.thresholds.minDeadlineSamples = 5;
    HealthMonitor monitor(scheduler, config);

    // t=150ms：执行槽 100ms（晚 50ms，未完整错过），opportunities=1 < 5 -> 健康。
    clock->advance(milliseconds(150));
    ASSERT_EQ(scheduler.poll(), 1u);
    auto metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 1u);
    EXPECT_EQ(metrics->deadlineMissCount, 0u);
    EXPECT_TRUE(monitor.sample(RuntimeTime::fromSeconds(0.15)).healthy);

    // t=400ms：跳过 200/300 两个完整槽并执行 400ms 槽；opportunities=4 < 5 -> 样本不足不判不健康。
    clock->advance(milliseconds(250));
    ASSERT_EQ(scheduler.poll(), 1u);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 2u);
    EXPECT_EQ(metrics->deadlineMissCount, 2u);
    EXPECT_TRUE(monitor.sample(RuntimeTime::fromSeconds(0.4)).healthy);

    // t=750ms：再跳过 500/600 两个槽并执行 700ms 槽；opportunities=7>=5，ratio=4/7≈0.571 > 0.10 -> 不健康。
    clock->advance(milliseconds(350));
    ASSERT_EQ(scheduler.poll(), 1u);
    metrics = scheduler.metrics("control");
    ASSERT_TRUE(metrics.has_value());
    EXPECT_EQ(metrics->executionCount, 3u);
    EXPECT_EQ(metrics->deadlineMissCount, 4u);
    const HealthSnapshot snapshot = monitor.sample(RuntimeTime::fromSeconds(0.75));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_TRUE(hasReasonContaining(snapshot, "deadline miss ratio", "control"));
    ASSERT_EQ(snapshot.tasks.size(), 1u);
    EXPECT_EQ(snapshot.tasks[0].deadlineMissCount, 4u);
    EXPECT_EQ(snapshot.tasks[0].executionCount, 3u);

    // 调用者放宽比例阈值后，同一状态判为健康。
    HealthMonitorConfig relaxed;
    relaxed.thresholds.maxDeadlineMissRatio = 0.90;
    HealthMonitor relaxedMonitor(scheduler, relaxed);
    EXPECT_TRUE(relaxedMonitor.sample(RuntimeTime::fromSeconds(0.75)).healthy);

    // 调用者提高最小样本数后，opportunities=7 不足以评估 -> 健康。
    HealthMonitorConfig higherMinSamples;
    higherMinSamples.thresholds.minDeadlineSamples = 10;
    HealthMonitor samplesMonitor(scheduler, higherMinSamples);
    EXPECT_TRUE(samplesMonitor.sample(RuntimeTime::fromSeconds(0.75)).healthy);
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, OptionalLoggerCheckCanMakeHealthUnhealthy) {
    auto clock = std::make_shared<ManualClock>();
    auto scheduler = std::make_shared<TaskScheduler>(clock, true);
    ASSERT_TRUE(scheduler->start().isOk());

    HealthMonitorConfig config;
    config.loggerCheck = [] { return Status::error("dropped critical logs: 2"); };
    HealthMonitor monitor(scheduler, config);  // shared_ptr 构造（拥有）
    auto snapshot = monitor.sample(RuntimeTime::fromSeconds(1.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_EQ(snapshot.reasons.size(), 1u);
    EXPECT_NE(snapshot.reasons[0].find("logger"), std::string::npos);
    EXPECT_NE(snapshot.reasons[0].find("dropped critical logs: 2"), std::string::npos);
    EXPECT_TRUE(snapshot.tasks.empty());

    config.loggerCheck = [] { return Status::ok(); };
    HealthMonitor okMonitor(scheduler, config);
    EXPECT_TRUE(okMonitor.sample(RuntimeTime::fromSeconds(1.0)).healthy);

    config.loggerCheck = []() -> Status { throw std::runtime_error("check exploded"); };
    HealthMonitor throwingMonitor(scheduler, config);
    snapshot = throwingMonitor.sample(RuntimeTime::fromSeconds(1.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_NE(snapshot.reasons[0].find("logger health check threw"), std::string::npos);
    EXPECT_NE(snapshot.reasons[0].find("check exploded"), std::string::npos);
    EXPECT_TRUE(scheduler->stop());
}

TEST(HealthMonitorTest, LoggerHealthStatusCanBeWiredAsCheck) {
    TempDir dir;
    // 在日志文件位置放一个目录，使 Logger::start() 明确失败。
    std::filesystem::create_directories(dir.path() / "log.jsonl");
    Logger::Config config;
    config.directory = dir.path().string();
    config.fileName = "log.jsonl";
    config.flushTimeout = milliseconds(200);
    Logger logger(config);
    ASSERT_FALSE(logger.start().isOk());

    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.start().isOk());
    HealthMonitorConfig monitorConfig;
    monitorConfig.loggerCheck = [&logger] { return logger.healthStatus(); };
    HealthMonitor monitor(scheduler, monitorConfig);
    const HealthSnapshot snapshot = monitor.sample(RuntimeTime::fromSeconds(1.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_NE(snapshot.reasons[0].find("logger"), std::string::npos);
    EXPECT_NE(snapshot.reasons[0].find("log.jsonl"), std::string::npos);
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, UnavailableProcMetricsYieldNulloptAndThresholdsWork) {
    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.start().isOk());

    // /proc 读取失败（模拟为两个字段均空）：返回 unavailable，不崩溃、不默认判不健康。
    ProcMetrics empty;
    HealthMonitorConfig unavailableConfig;
    unavailableConfig.procProvider = [&empty] { return empty; };
    HealthMonitor unavailableMonitor(scheduler, unavailableConfig);
    HealthSnapshot snapshot = unavailableMonitor.sample(RuntimeTime::fromSeconds(1.0));
    EXPECT_TRUE(snapshot.healthy);
    EXPECT_TRUE(snapshot.reasons.empty());
    EXPECT_FALSE(snapshot.rssBytes.has_value());
    EXPECT_FALSE(snapshot.processCpuPercent.has_value());

    // RSS 阈值：超过 maxRssBytes 判不健康。
    ProcMetrics withRss;
    withRss.rssBytes = 4096;
    HealthMonitorConfig rssConfig;
    rssConfig.procProvider = [&withRss] { return withRss; };
    rssConfig.thresholds.maxRssBytes = 2048;
    HealthMonitor rssMonitor(scheduler, rssConfig);
    snapshot = rssMonitor.sample(RuntimeTime::fromSeconds(2.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_TRUE(snapshot.rssBytes.has_value());
    EXPECT_EQ(*snapshot.rssBytes, 4096u);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_NE(snapshot.reasons[0].find("RSS"), std::string::npos);

    // CPU 阈值：注入 ticks；首次只建立基准，第二次在真实间隔后给出高 CPU% 并触发阈值。
    ProcMetrics ticks;
    ticks.cpuTicks = 100;
    HealthMonitorConfig cpuConfig;
    cpuConfig.procProvider = [&ticks] { return ticks; };
    cpuConfig.thresholds.maxProcessCpuPercent = 1.0;
    HealthMonitor cpuMonitor(scheduler, cpuConfig);
    snapshot = cpuMonitor.sample(RuntimeTime::fromSeconds(3.0));
    EXPECT_TRUE(snapshot.healthy);
    EXPECT_FALSE(snapshot.processCpuPercent.has_value());

    std::atomic<std::uint64_t> spin{0};
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
    while (std::chrono::steady_clock::now() < until) {
        spin.fetch_add(1, std::memory_order_relaxed);
    }
    ticks.cpuTicks = 100 + 100000;  // 1000 CPU 秒，远超 10ms 墙上时间 -> CPU% 极大
    snapshot = cpuMonitor.sample(RuntimeTime::fromSeconds(4.0));
    EXPECT_FALSE(snapshot.healthy);
    ASSERT_TRUE(snapshot.processCpuPercent.has_value());
    EXPECT_TRUE(std::isfinite(*snapshot.processCpuPercent));
    EXPECT_GT(*snapshot.processCpuPercent, 1.0);
    ASSERT_FALSE(snapshot.reasons.empty());
    EXPECT_NE(snapshot.reasons[0].find("CPU"), std::string::npos);
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, ConcurrentSamplesAreThreadSafe) {
    auto clock = std::make_shared<ManualClock>();
    TaskScheduler scheduler(clock, true);
    ASSERT_TRUE(scheduler.addPeriodic("control", milliseconds(100), [] {}));
    ASSERT_TRUE(scheduler.start().isOk());
    HealthMonitor monitor(scheduler);
    std::atomic<int> unexpected{0};
    std::vector<std::thread> threads;
    for (int index = 0; index < 4; ++index) {
        threads.emplace_back([&monitor, &unexpected] {
            for (int iteration = 0; iteration < 25; ++iteration) {
                const HealthSnapshot snapshot = monitor.sample(RuntimeTime::fromSeconds(1.0));
                if (!snapshot.healthy || snapshot.tasks.size() != 1u || snapshot.tasks[0].name != "control") {
                    unexpected.fetch_add(1);
                }
            }
        });
    }
    for (auto& thread : threads) {
        thread.join();
    }
    EXPECT_EQ(unexpected.load(), 0);
    EXPECT_TRUE(scheduler.stop());
}

TEST(HealthMonitorTest, NullSchedulerIsRejected) {
    EXPECT_THROW(HealthMonitor(std::shared_ptr<TaskScheduler>{}), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds
