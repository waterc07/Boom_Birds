#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

/// 任务类型。Periodic 用于控制/导航等周期工作，Background 用于低频后台工作；
/// 本实现中两者都按绝对截止时刻调度，仅分类与统计口径区分，便于健康检查按类型解释。
/// Event 由 notify() 置 pending 标志触发，多次通知合并为一次，不积压无界事件队列。
enum class TaskKind : std::uint8_t {
    Periodic = 0,
    Event = 1,
    Background = 2,
};

[[nodiscard]] inline const char* toString(TaskKind kind) {
    switch (kind) {
        case TaskKind::Periodic: return "periodic";
        case TaskKind::Event: return "event";
        case TaskKind::Background: return "background";
    }
    return "unknown";
}

/// TaskScheduler 的指标快照（线程安全拷贝）。
///
/// 统计口径（明确约定）：
/// - executionCount / failureCount / deadlineMissCount / droppedCount 为 start 以来累计值；
///   failureCount 统计回调抛异常的次数（std::exception 或任意异常均捕获）。
/// - 执行耗时由 steady_clock 实测（回放/仿真中业务时钟可能不前进，不能用 IClock 计时）。
/// - meanExecutionTimeMs / p95ExecutionTimeMs / p99ExecutionTimeMs 基于每个任务最近
///   TaskScheduler::kExecutionSampleWindow (256) 次执行耗时样本计算；样本不足时使用全部已保留样本；
///   百分位采用最近秩法（nearest-rank，ceil(q*n) 对应的升序样本）。
/// - maxExecutionTimeMs 为累计最大执行耗时；maxJitterMs 为周期/后台任务实际开始时刻相对
///   所执行调度槽截止时刻的最大迟到量（毫秒，非负，累计最大）。
/// - 周期/后台任务：一个调度槽在下一个周期到来前仍未开始，则该槽计为错过（每个完整错过的
///   周期 deadlineMissCount += 1、droppedCount += 1，两者数值相同），并跳过不补跑；
///   每次 poll 或每个工作线程循环最多执行当前所在周期槽一次。被跳过的槽不产生执行耗时/jitter 样本。
/// - Event 任务无绝对截止时刻：pending 由 notify 置位，执行前清除；执行期间新 notify 会再次置位，
///   因此在下一个调度机会可再次执行；deadlineMissCount / droppedCount / maxJitterMs 恒为 0。
struct TaskMetrics {
    std::string name;
    TaskKind kind{TaskKind::Periodic};
    Duration period{ZERO_DURATION};  ///< Event 任务为 0。

    std::uint64_t executionCount{0};
    std::uint64_t failureCount{0};
    std::uint64_t deadlineMissCount{0};
    std::uint64_t droppedCount{0};  ///< 与 deadlineMissCount 同值（每错过一个完整周期 +1）。

    double meanExecutionTimeMs{0.0};
    double maxExecutionTimeMs{0.0};
    double p95ExecutionTimeMs{0.0};
    double p99ExecutionTimeMs{0.0};
    double lastExecutionTimeMs{0.0};
    double maxJitterMs{0.0};

    /// 实测平均频率（Hz）：周期/后台任务按“当前连续运行段”的 (窗口执行数-1) /
    /// (lastExecutionTime - 窗口首执行时刻) 计算，与目标周期 period 分离；窗口自最近一次 start()
    /// 或 clock epoch 变化后的首个执行重新开始（stop/start 间隙、跨 epoch 时间跳变不污染平均值）；
    /// 窗口内不足 2 次或事件任务为 0。用于回答“目标 50 Hz 实际多少 Hz”。
    double measuredFrequencyHz{0.0};

    std::size_t executionSamples{0};     ///< 当前保留在窗口内的耗时样本数（<= 256）。
    RuntimeTime firstExecutionTime{};    ///< 首次回调开始时刻（业务时域，跨 start()/epoch 累计）。
    RuntimeTime lastExecutionTime{};     ///< 最近一次回调开始时刻（业务时域）。
};

/// 任务调度器。所有调度时刻只来自注入的 IClock::now()；线程等待只用
/// std::condition_variable + steady_clock，不做 sleep 轮询猜测。
///
/// 两种模式：
/// - manualMode=true（manual 模式）：start() 不创建任何线程；调用者用 poll() 驱动，
///   poll() 按注册顺序执行所有到期的 Periodic/Background 任务和 pending 的 Event 任务，
///   每个任务每次 poll 最多执行一次。回调内 notify 的其他事件若尚未在本次 poll 执行，会在同一 poll
///   的后续扫描中执行（如 input->navigation、control->output 链可在一次 poll 完成）；自身 notify 或
///   notify 已执行任务则保留 pending 到下一次 poll。仿真、回放与单元测试用此模式。
/// - manualMode=false（线程模式）：start() 为每个任务创建一个等待线程（本实现为“一任务一线程”，
///   不做线程池泛化）；线程按 nextDeadline 等待并在截止时刻执行，Event 线程等待 pending 通知。
///   此模式要求时钟随真实时间推进（如 RealClock）；仿真/回放时钟请使用 manual 模式。
///
/// 其他约定：
/// - 回调在锁外执行，回调中可安全调用 notify()/metrics()/add*()；从回调中调用 stop() 不会自锁，
///   stop 会分离当前工作线程并在回调返回后自然退出。
/// - 回调抛出的任何异常都在调度器内捕获并计入 failureCount，不会终止工作线程或 poll。
/// - 回调应为短任务；长于周期的回调会使后续完整周期被跳过并计入 miss（线程模式按实际时钟判断）。
/// - stop() 幂等：置 running=false、唤醒全部等待线程、join；join 前在条件变量上带超时等待
///   （不持锁等待退出）。超时后线程被 detach，但共享状态由 shared_ptr 持有，线程结束前不会悬空；
///   返回 false 表示超时前未全部退出。析构函数调用 stop()。
/// - start() 可重复调用（幂等）；stop() 后允许再次 start()，届时周期/后台任务重新锚定到 now()+period，
///   pending 清空，累计统计保留。
/// - stop 之后 poll() 不执行任何回调，notify() 被忽略（不会产生待执行事件）；安全可调用。
/// - start 之前 notify() 被忽略；add* 可在 start 前后调用（线程模式下 start 后新增任务会补建线程）。
/// - 时钟回跳保护：若 nextDeadline 比 now() 超前超过一个周期，视为时钟回跳并重新锚定为 now()+period，
///   不把回跳当作大量 miss。
/// - 时钟 epoch 变化保护（jumpTo/reset）：epoch 变化时本任务重新锚定为 now()+period，不把跨 epoch 的
///   时间跳变计入 deadlineMissCount/droppedCount；同一 epoch 内的时间推进仍按绝对网格计数。
///   调度器内部按 “先读 epoch → 读 now → 复核 epoch” 采样，若跳变恰落在两次读取之间则重试，
///   避免把旧 now 与新 epoch 配成一对而误计大量 miss；实测频率窗口在 epoch 变化时重新开始。
class TaskScheduler {
public:
    using Callback = std::function<void()>;

    /// 每任务保留的最近执行耗时样本数，用于 mean/p95/p99。
    static constexpr std::size_t kExecutionSampleWindow = 256;
    /// stop() 默认等待工作线程退出的超时时间。
    static constexpr std::chrono::milliseconds kDefaultStopJoinTimeout{2000};

    /// clock 必须非空，否则抛 std::invalid_argument。manualMode 语义见类注释。
    TaskScheduler(std::shared_ptr<IClock> clock, bool manualMode);
    ~TaskScheduler();

    TaskScheduler(const TaskScheduler&) = delete;
    TaskScheduler& operator=(const TaskScheduler&) = delete;

    /// 注册任务。name 非空且在全部任务中唯一；period 必须 > 0；callback 必须非空。
    /// 周期/后台任务首次截止时刻为“注册/启动时 now()+period”（见类注释）。
    /// 失败返回 false（重复名、参数非法、线程模式下线程创建失败）。
    bool addPeriodic(const std::string& name, Duration period, Callback callback);
    bool addEvent(const std::string& name, Callback callback);
    bool addBackground(const std::string& name, Duration period, Callback callback);

    /// 启动调度。manual 模式只置运行标志并重锚定周期任务；线程模式为每个任务创建工作线程。
    /// 线程创建失败时回滚已创建线程并返回错误 Status；重复调用返回 Ok。
    Status start();

    /// 停止调度。幂等；唤醒所有等待线程并 join，带超时保护。返回 true 表示所有工作线程已退出。
    bool stop();
    bool stop(Duration joinTimeout);

    [[nodiscard]] bool isRunning() const;
    [[nodiscard]] bool isManualMode() const;

    /// 触发事件任务。仅当调度器运行中且 name 为 Event 任务时生效；多次 notify 合并为一次 pending。
    /// 未知名称、非 Event 任务、start 之前或 stop 之后均安全忽略。
    void notify(const std::string& name);

    /// manual 模式：处理 poll 时刻到期的 Periodic/Background 与 pending 的 Event，返回本次执行的回调数。
    /// 线程模式、未 start 或已 stop 时返回 0，不执行任何回调。
    /// 周期/后台任务在 poll 入口按绝对截止时刻判定一次（每任务最多执行一次，错过周期按规则计数跳过）。
    /// 事件任务按注册顺序多轮扫描：回调中 notify 的其他事件若在本次 poll 尚未执行，则在同一 poll 内继续执行；
    /// 每个任务每次 poll 最多执行一次，因此自 notify 或 notify 已执行任务会保留到下一次 poll。
    /// poll 入口后新增的任务不参与本次 poll；回调中 stop() 会立即终止剩余执行并返回已执行数量。
    std::size_t poll();

    /// 获取指定任务指标快照；不存在返回 nullopt。
    [[nodiscard]] std::optional<TaskMetrics> metrics(const std::string& name) const;
    /// 获取全部任务指标快照（按注册顺序）。
    [[nodiscard]] std::vector<TaskMetrics> metrics() const;

private:
    struct State;
    std::shared_ptr<State> state_;
};

}  // namespace boomBirds
