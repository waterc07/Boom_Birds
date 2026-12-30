#include "runtime/scheduler/TaskScheduler.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace boomBirds {

namespace {

constexpr double kNsToMs = 1.0e-6;

bool isPeriodicKind(TaskKind kind) {
    return kind == TaskKind::Periodic || kind == TaskKind::Background;
}

double percentileMs(const std::vector<double>& sortedAscending, double quantile) {
    if (sortedAscending.empty()) {
        return 0.0;
    }
    const double rank = std::ceil(quantile * static_cast<double>(sortedAscending.size()));
    std::size_t index = 0;
    if (rank > 1.0) {
        index = static_cast<std::size_t>(rank) - 1U;
    }
    index = std::min(index, sortedAscending.size() - 1U);
    return sortedAscending[index];
}

}  // namespace

/// 调度器共享状态。工作线程只通过 shared_ptr<State> 访问它；即使 stop() 超时后
/// detach 线程或 TaskScheduler 已析构，线程仍可安全地完成收尾并退出。
struct TaskScheduler::State : public std::enable_shared_from_this<TaskScheduler::State> {
    struct Task {
        std::string name;
        TaskKind kind{TaskKind::Periodic};
        Duration period{ZERO_DURATION};
        Callback callback;

        /// 以下调度与统计字段均由 State::mutex 保护。
        RuntimeTime nextDeadline{};
        std::uint64_t clockEpoch{0};  ///< 上次锚定/调度时的 clock epoch；变化时重锚定，不计 miss。
        bool pending{false};
        std::condition_variable cv;  ///< 周期等待截止时刻；事件等待 pending/stop。

        std::uint64_t executionCount{0};
        std::uint64_t failureCount{0};
        std::uint64_t deadlineMissCount{0};
        std::uint64_t droppedCount{0};
        double lastExecutionTimeMs{0.0};
        double maxExecutionTimeMs{0.0};
        double maxJitterMs{0.0};
        RuntimeTime firstExecutionTime{};
        RuntimeTime lastExecutionTime{};
        /// 实测频率窗口：自最近一次 start() 或 epoch 重锚定后的执行数与窗口首执行时刻。
        std::uint64_t frequencyWindowExecutions{0};
        RuntimeTime frequencyWindowFirstExecutionTime{};
        std::deque<double> executionSamples;
    };

    struct ClockSample {
        RuntimeTime now{};
        std::uint64_t epoch{0};
    };

    /// 一致地采样 (now, epoch)：先读 epoch，再读 now，再复核 epoch；若两次 epoch 不同（跳变恰好发生在
    /// 读取之间）则重试，确保返回的 now 与 epoch 属于同一代际。有限次重试后返回最后样本。
    static ClockSample sampleClock(const std::shared_ptr<IClock>& clock) {
        ClockSample sample;
        sample.epoch = clock->epoch();
        sample.now = clock->now();
        for (int attempt = 0; attempt < 8; ++attempt) {
            const std::uint64_t check = clock->epoch();
            if (check == sample.epoch) {
                return sample;
            }
            sample.epoch = check;
            sample.now = clock->now();
        }
        return sample;
    }

    State(std::shared_ptr<IClock> sourceClock, bool manual) : clock(std::move(sourceClock)), manualMode(manual) {}

    std::shared_ptr<IClock> clock;
    const bool manualMode;

    mutable std::mutex mutex;
    std::vector<std::shared_ptr<Task>> tasks;
    bool running{false};
    std::uint64_t runId{0};  ///< 每次 start() 递增；旧工作线程凭 runId 判断是否属于本轮。
    std::vector<std::thread> workers;
    std::size_t activeWorkers{0};  ///< 尚未退出的工作线程数（含超时 detach 的线程）。
    std::condition_variable exitCv;

    Task* findTaskLocked(const std::string& name) {
        for (auto& task : tasks) {
            if (task->name == name) {
                return task.get();
            }
        }
        return nullptr;
    }

    static TaskMetrics makeMetrics(const Task& task);
    static void execute(const std::shared_ptr<State>& self, const std::shared_ptr<Task>& task, bool periodic,
                        RuntimeTime scheduledDeadline, RuntimeTime startedAt);
    static void workerMain(std::shared_ptr<State> self, std::shared_ptr<Task> task, std::uint64_t myRunId);

    /// 调用者必须持有 mutex；失败时回滚 activeWorkers 计数并返回 false。
    bool spawnWorkerLocked(const std::shared_ptr<Task>& task);
};

TaskMetrics TaskScheduler::State::makeMetrics(const Task& task) {
    TaskMetrics metrics;
    metrics.name = task.name;
    metrics.kind = task.kind;
    metrics.period = task.period;
    metrics.executionCount = task.executionCount;
    metrics.failureCount = task.failureCount;
    metrics.deadlineMissCount = task.deadlineMissCount;
    metrics.droppedCount = task.droppedCount;
    metrics.maxExecutionTimeMs = task.maxExecutionTimeMs;
    metrics.lastExecutionTimeMs = task.lastExecutionTimeMs;
    metrics.maxJitterMs = task.maxJitterMs;
    metrics.firstExecutionTime = task.firstExecutionTime;
    metrics.lastExecutionTime = task.lastExecutionTime;
    // 实测频率只看当前连续运行段（最近 start() 或 epoch 变化之后），不把停机间隙/跨 epoch 跳变计入。
    if (isPeriodicKind(task.kind) && task.frequencyWindowExecutions >= 2 &&
        task.lastExecutionTime > task.frequencyWindowFirstExecutionTime) {
        const double spanSeconds =
            static_cast<double>((task.lastExecutionTime - task.frequencyWindowFirstExecutionTime).count()) *
            1.0e-9;
        if (spanSeconds > 0.0) {
            metrics.measuredFrequencyHz =
                static_cast<double>(task.frequencyWindowExecutions - 1) / spanSeconds;
        }
    }
    metrics.executionSamples = task.executionSamples.size();
    if (!task.executionSamples.empty()) {
        std::vector<double> sorted(task.executionSamples.begin(), task.executionSamples.end());
        std::sort(sorted.begin(), sorted.end());
        const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
        metrics.meanExecutionTimeMs = sum / static_cast<double>(sorted.size());
        metrics.p95ExecutionTimeMs = percentileMs(sorted, 0.95);
        metrics.p99ExecutionTimeMs = percentileMs(sorted, 0.99);
    }
    return metrics;
}

void TaskScheduler::State::execute(const std::shared_ptr<State>& self, const std::shared_ptr<Task>& task, bool periodic,
                                   RuntimeTime scheduledDeadline, RuntimeTime startedAt) {
    const auto begin = std::chrono::steady_clock::now();
    bool succeeded = true;
    try {
        task->callback();
    } catch (...) {
        // 任务异常不得终止调度线程或 poll；只计入 failureCount。
        succeeded = false;
    }
    const auto finish = std::chrono::steady_clock::now();
    const double durationMs = std::chrono::duration<double, std::milli>(finish - begin).count();
    double jitterMs = 0.0;
    if (periodic) {
        const auto lateNs = (startedAt - scheduledDeadline).count();
        if (lateNs > 0) {
            jitterMs = static_cast<double>(lateNs) * kNsToMs;
        }
    }

    {
        std::lock_guard<std::mutex> lock(self->mutex);
        ++task->executionCount;
        if (!succeeded) {
            ++task->failureCount;
        }
        if (task->executionCount == 1) {
            task->firstExecutionTime = startedAt;
        }
        if (task->frequencyWindowExecutions == 0) {
            task->frequencyWindowFirstExecutionTime = startedAt;
        }
        ++task->frequencyWindowExecutions;
        task->lastExecutionTimeMs = durationMs;
        task->lastExecutionTime = startedAt;
        task->maxExecutionTimeMs = std::max(task->maxExecutionTimeMs, durationMs);
        task->executionSamples.push_back(durationMs);
        while (task->executionSamples.size() > TaskScheduler::kExecutionSampleWindow) {
            task->executionSamples.pop_front();
        }
        if (periodic) {
            task->maxJitterMs = std::max(task->maxJitterMs, jitterMs);
        }
    }
}

bool TaskScheduler::State::spawnWorkerLocked(const std::shared_ptr<Task>& task) {
    ++activeWorkers;
    try {
        const auto self = shared_from_this();
        const std::uint64_t myRunId = runId;
        workers.emplace_back([self, task, myRunId]() { workerMain(self, task, myRunId); });
        return true;
    } catch (...) {
        --activeWorkers;
        return false;
    }
}

void TaskScheduler::State::workerMain(std::shared_ptr<State> self, std::shared_ptr<Task> task, std::uint64_t myRunId) {
    if (isPeriodicKind(task->kind)) {
        for (;;) {
            RuntimeTime slotDeadline{};
            RuntimeTime startedAt{};
            bool due = false;
            {
                std::unique_lock<std::mutex> lock(self->mutex);
                for (;;) {
                    if (!self->running || self->runId != myRunId) {
                        break;
                    }
                    const ClockSample sample = sampleClock(self->clock);
                    const RuntimeTime now = sample.now;
                    const std::uint64_t epoch = sample.epoch;
                    if (task->clockEpoch != epoch) {
                        // epoch 变化：重锚定，不把跨 epoch 跳变计入 miss；实测频率窗口重新开始。
                        task->clockEpoch = epoch;
                        task->nextDeadline = now + task->period;
                        task->frequencyWindowExecutions = 0;
                        task->frequencyWindowFirstExecutionTime = RuntimeTime{};
                        continue;
                    }
                    // 时钟回跳保护：截止时刻比 now 超前超过一个周期时重新锚定。
                    if (task->nextDeadline - now > task->period) {
                        task->nextDeadline = now + task->period;
                    }
                    if (now >= task->nextDeadline) {
                        const auto lateNs = (now - task->nextDeadline).count();
                        const auto periodNs = task->period.count();
                        const std::uint64_t skipped =
                            periodNs > 0 ? static_cast<std::uint64_t>(lateNs / periodNs) : 0U;
                        task->deadlineMissCount += skipped;
                        task->droppedCount += skipped;
                        const RuntimeTime slot = task->nextDeadline + task->period * static_cast<std::int64_t>(skipped);
                        task->nextDeadline = slot + task->period;
                        slotDeadline = slot;
                        startedAt = now;
                        due = true;
                        break;
                    }
                    const Duration waitFor = task->nextDeadline - now;
                    const auto wakeAt = std::chrono::steady_clock::now() +
                                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(waitFor);
                    task->cv.wait_until(lock, wakeAt, [&self, myRunId, &task]() {
                        return !self->running || self->runId != myRunId || task->pending;
                    });
                }
            }
            if (!due) {
                break;
            }
            execute(self, task, true, slotDeadline, startedAt);
        }
    } else {
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(self->mutex);
                task->cv.wait(lock, [&self, myRunId, &task]() {
                    return !self->running || self->runId != myRunId || task->pending;
                });
                if (!self->running || self->runId != myRunId) {
                    break;
                }
                task->pending = false;
            }
            const RuntimeTime startedAt = self->clock->now();
            execute(self, task, false, RuntimeTime{}, startedAt);
        }
    }

    {
        std::lock_guard<std::mutex> lock(self->mutex);
        --self->activeWorkers;
    }
    self->exitCv.notify_all();
}

TaskScheduler::TaskScheduler(std::shared_ptr<IClock> clock, bool manualMode)
    : state_(std::make_shared<State>(std::move(clock), manualMode)) {
    if (!state_->clock) {
        throw std::invalid_argument("TaskScheduler requires a non-null IClock");
    }
}

TaskScheduler::~TaskScheduler() {
    (void)stop(kDefaultStopJoinTimeout);
}

bool TaskScheduler::addPeriodic(const std::string& name, Duration period, Callback callback) {
    if (name.empty() || !callback || period <= ZERO_DURATION) {
        return false;
    }
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->findTaskLocked(name) != nullptr) {
        return false;
    }
    auto task = std::make_shared<State::Task>();
    task->name = name;
    task->kind = TaskKind::Periodic;
    task->period = period;
    task->callback = std::move(callback);
    const State::ClockSample sample = State::sampleClock(state_->clock);
    task->nextDeadline = sample.now + period;
    task->clockEpoch = sample.epoch;
    state_->tasks.push_back(task);
    if (state_->running && !state_->manualMode) {
        if (!state_->spawnWorkerLocked(task)) {
            state_->tasks.pop_back();
            return false;
        }
    }
    return true;
}

bool TaskScheduler::addEvent(const std::string& name, Callback callback) {
    if (name.empty() || !callback) {
        return false;
    }
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->findTaskLocked(name) != nullptr) {
        return false;
    }
    auto task = std::make_shared<State::Task>();
    task->name = name;
    task->kind = TaskKind::Event;
    task->callback = std::move(callback);
    state_->tasks.push_back(task);
    if (state_->running && !state_->manualMode) {
        if (!state_->spawnWorkerLocked(task)) {
            state_->tasks.pop_back();
            return false;
        }
    }
    return true;
}

bool TaskScheduler::addBackground(const std::string& name, Duration period, Callback callback) {
    if (name.empty() || !callback || period <= ZERO_DURATION) {
        return false;
    }
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->findTaskLocked(name) != nullptr) {
        return false;
    }
    auto task = std::make_shared<State::Task>();
    task->name = name;
    task->kind = TaskKind::Background;
    task->period = period;
    task->callback = std::move(callback);
    const State::ClockSample sample = State::sampleClock(state_->clock);
    task->nextDeadline = sample.now + period;
    task->clockEpoch = sample.epoch;
    state_->tasks.push_back(task);
    if (state_->running && !state_->manualMode) {
        if (!state_->spawnWorkerLocked(task)) {
            state_->tasks.pop_back();
            return false;
        }
    }
    return true;
}

Status TaskScheduler::start() {
    std::unique_lock<std::mutex> lock(state_->mutex);
    if (state_->running) {
        return Status::ok();
    }

    ++state_->runId;
    const State::ClockSample sample = State::sampleClock(state_->clock);
    const RuntimeTime now = sample.now;
    const std::uint64_t epoch = sample.epoch;
    for (auto& task : state_->tasks) {
        task->pending = false;
        if (isPeriodicKind(task->kind)) {
            task->nextDeadline = now + task->period;
            task->clockEpoch = epoch;
            // 新的运行段重新开始实测频率窗口，停机间隙不计入平均频率。
            task->frequencyWindowExecutions = 0;
            task->frequencyWindowFirstExecutionTime = RuntimeTime{};
        }
    }
    state_->running = true;

    if (!state_->manualMode) {
        std::string failedTaskName;
        bool spawnFailed = false;
        for (auto& task : state_->tasks) {
            if (!state_->spawnWorkerLocked(task)) {
                failedTaskName = task->name;
                spawnFailed = true;
                break;
            }
        }
        if (spawnFailed) {
            state_->running = false;
            ++state_->runId;  // 使已经启动的线程退出
            for (auto& task : state_->tasks) {
                task->pending = false;
                task->cv.notify_all();
            }
            std::vector<std::thread> spawned;
            spawned.swap(state_->workers);
            lock.unlock();
            for (auto& worker : spawned) {
                if (worker.joinable()) {
                    worker.join();
                }
            }
            return Status::error("failed to create scheduler worker thread for task '" + failedTaskName + "'");
        }
    }
    return Status::ok();
}

bool TaskScheduler::stop() {
    return stop(kDefaultStopJoinTimeout);
}

bool TaskScheduler::stop(Duration joinTimeout) {
    std::vector<std::thread> threadsToJoin;
    bool selfIsWorker = false;
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->running = false;
        for (auto& task : state_->tasks) {
            task->pending = false;
            task->cv.notify_all();
        }
        threadsToJoin.swap(state_->workers);
        for (const auto& worker : threadsToJoin) {
            if (worker.get_id() == std::this_thread::get_id()) {
                selfIsWorker = true;
            }
        }
    }

    const auto timeout = joinTimeout > ZERO_DURATION ? joinTimeout : ZERO_DURATION;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout);
    bool allExited = false;
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        // 若 stop() 由工作线程自身回调调用，不能等待自己退出。
        const std::size_t targetActive = selfIsWorker ? 1U : 0U;
        if (state_->activeWorkers <= targetActive) {
            allExited = true;
        } else {
            allExited = state_->exitCv.wait_until(lock, deadline, [this, targetActive]() {
                return state_->activeWorkers <= targetActive;
            });
        }
    }

    for (auto& worker : threadsToJoin) {
        if (!worker.joinable()) {
            continue;
        }
        if (worker.get_id() == std::this_thread::get_id()) {
            worker.detach();
            continue;
        }
        if (allExited) {
            worker.join();
        } else {
            worker.detach();
        }
    }
    return allExited;
}

bool TaskScheduler::isRunning() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->running;
}

bool TaskScheduler::isManualMode() const {
    return state_->manualMode;
}

void TaskScheduler::notify(const std::string& name) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    State::Task* task = state_->findTaskLocked(name);
    if (task == nullptr || task->kind != TaskKind::Event || !state_->running) {
        return;
    }
    if (task->pending) {
        return;  // 合并：已有待执行通知，不积压计数。
    }
    task->pending = true;
    task->cv.notify_one();
}

std::size_t TaskScheduler::poll() {
    struct DueExecution {
        bool periodic{false};
        RuntimeTime slotDeadline{};
        RuntimeTime startedAt{};
    };

    // 在 poll 入口一次性计算周期/后台任务是否到期并推进其截止时刻；事件 pending 状态在执行时动态读取。
    // 回调中新增的任务不纳入本次快照（下次 poll 起参与），避免遍历时容器失效。
    std::vector<std::shared_ptr<State::Task>> snapshot;
    std::vector<DueExecution> due;
    std::vector<char> executed;
    RuntimeTime pollTime{};
    std::uint64_t myRunId = 0;
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (!state_->manualMode || !state_->running) {
            return 0;
        }
        myRunId = state_->runId;
        const State::ClockSample sample = State::sampleClock(state_->clock);
        pollTime = sample.now;
        const std::uint64_t clockEpoch = sample.epoch;
        snapshot = state_->tasks;
        due.resize(snapshot.size());
        executed.assign(snapshot.size(), 0);
        for (std::size_t i = 0; i < snapshot.size(); ++i) {
            auto& task = *snapshot[i];
            if (task.kind == TaskKind::Event) {
                continue;
            }
            if (task.clockEpoch != clockEpoch) {
                // 时钟 epoch 变化（jumpTo/reset）：重锚定，不把跨 epoch 跳变计为 miss；频率窗口重新开始。
                task.clockEpoch = clockEpoch;
                task.nextDeadline = pollTime + task.period;
                task.frequencyWindowExecutions = 0;
                task.frequencyWindowFirstExecutionTime = RuntimeTime{};
            }
            if (task.nextDeadline - pollTime > task.period) {
                task.nextDeadline = pollTime + task.period;  // 时钟回跳保护（同 epoch 内回跳）
            }
            if (pollTime < task.nextDeadline) {
                continue;
            }
            const auto lateNs = (pollTime - task.nextDeadline).count();
            const auto periodNs = task.period.count();
            const std::uint64_t skipped = periodNs > 0 ? static_cast<std::uint64_t>(lateNs / periodNs) : 0U;
            task.deadlineMissCount += skipped;
            task.droppedCount += skipped;
            const RuntimeTime slotDeadline = task.nextDeadline + task.period * static_cast<std::int64_t>(skipped);
            task.nextDeadline = slotDeadline + task.period;
            due[i] = DueExecution{true, slotDeadline, pollTime};
        }
    }

    // 按注册顺序多轮扫描：回调中 notify 的其他事件若在本次 poll 尚未执行，则在同一 poll 的后续扫描中执行
    // （FlightRuntime 的 input->navigation、control->output 链因此可在一次 poll 完成）；
    // 每个任务每次 poll 最多执行一次，自身 notify 或 notify 已执行任务会保留 pending 到下一次 poll。
    std::size_t executedCount = 0;
    bool progress = true;
    while (progress) {
        progress = false;
        for (std::size_t i = 0; i < snapshot.size(); ++i) {
            if (executed[i] != 0) {
                continue;
            }
            DueExecution item = due[i];
            bool shouldRun = false;
            {
                std::lock_guard<std::mutex> lock(state_->mutex);
                if (!state_->running || state_->runId != myRunId) {
                    return executedCount;
                }
                if (item.periodic) {
                    shouldRun = true;
                } else if (snapshot[i]->pending) {
                    snapshot[i]->pending = false;
                    item.startedAt = pollTime;
                    shouldRun = true;
                }
            }
            if (!shouldRun) {
                continue;
            }
            executed[i] = 1;
            ++executedCount;
            progress = true;
            State::execute(state_, snapshot[i], item.periodic, item.slotDeadline, item.startedAt);
        }
    }
    return executedCount;
}

std::optional<TaskMetrics> TaskScheduler::metrics(const std::string& name) const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    for (const auto& task : state_->tasks) {
        if (task->name == name) {
            return State::makeMetrics(*task);
        }
    }
    return std::nullopt;
}

std::vector<TaskMetrics> TaskScheduler::metrics() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    std::vector<TaskMetrics> snapshot;
    snapshot.reserve(state_->tasks.size());
    for (const auto& task : state_->tasks) {
        snapshot.push_back(State::makeMetrics(*task));
    }
    return snapshot;
}

}  // namespace boomBirds
