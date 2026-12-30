#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "runtime/scheduler/TaskScheduler.hpp"

namespace boomBirds {

/// 进程资源原始读数（Linux /proc/self/statm 与 /proc/self/stat）。读失败时对应字段为 nullopt。
struct ProcMetrics {
    std::optional<std::uint64_t> rssBytes;  ///< 常驻内存字节数（statm resident * page size）。
    std::optional<std::uint64_t> cpuTicks;  ///< utime + stime（单位 _SC_CLK_TCK）。
};

/// 健康判定阈值。默认值刻意保守且明确：
/// - maxTotalFailures=0：所有任务累计 failureCount 之和 > 0 即不健康；
/// - 周期/后台任务的 deadline miss 比例：misses / (executions + misses)；
///   仅当 opportunities = executions + misses >= minDeadlineSamples (5) 时评估，
///   比例 > maxDeadlineMissRatio (0.10) 即不健康；样本不足不因单次调度抖动误报；
///   Event 任务无截止时刻，不参与比例判定；
/// - maxRssBytes / maxProcessCpuPercent：默认 nullopt（只上报不判定）；设置后超过阈值判为不健康；
///   资源读数不可用（nullopt）时不触发对应阈值原因。
struct HealthThresholds {
    std::uint64_t maxTotalFailures{0};
    double maxDeadlineMissRatio{0.10};
    std::uint64_t minDeadlineSamples{5};
    std::optional<std::uint64_t> maxRssBytes;
    std::optional<double> maxProcessCpuPercent;
};

/// 健康快照。healthy 等价于 reasons.empty()；reasons 为人类可读原因列表（含任务名/数值）。
struct HealthSnapshot {
    RuntimeTime timestamp{};
    bool healthy{true};
    std::vector<std::string> reasons;
    std::vector<TaskMetrics> tasks;              ///< 采样时刻 scheduler.metrics() 的拷贝。
    std::optional<std::uint64_t> rssBytes;       ///< 不可用为 nullopt（不崩溃）。
    std::optional<double> processCpuPercent;     ///< 距上一次成功采样的进程 CPU%；首次采样/不可用为 nullopt。
};

/// 可选外部健康检查（例如 Logger 的 healthStatus()）：返回错误 Status 即不健康，message 计入 reasons。
using HealthCheck = std::function<Status()>;
/// 可选 /proc 读数提供者；为空时使用 HealthMonitor::readProcSelf()。单元测试可注入以模拟读取失败。
using ProcMetricsProvider = std::function<ProcMetrics()>;

struct HealthMonitorConfig {
    HealthThresholds thresholds{};
    HealthCheck loggerCheck{};
    ProcMetricsProvider procProvider{};
};

/// 运行时健康监控。依赖 TaskScheduler 的线程安全 metrics()；sample() 本身线程安全：
/// 可从多个线程并发调用，CPU 基准由内部互斥保护；外部 loggerCheck 在内部锁之外调用。
/// 与 TaskScheduler 的依赖支持两种形式：
/// - shared_ptr 构造：共享所有权，scheduler 生命周期由 monitor 一并保持；
/// - const 引用构造：非拥有，调用者必须保证 scheduler 比 monitor 活得久。
///
/// CPU 口径：processCpuPercent 为两次成功采样之间的进程 CPU 时间增量 / 墙上间隔 * 100
/// （线程级计时使用 steady_clock；多核下可超过 100）。首次采样只建立基准返回 nullopt；
/// 若本次读失败或计数回退则返回 nullopt 并保持/重建基准；不因 /proc 不可用而判为不健康。
class HealthMonitor {
public:
    explicit HealthMonitor(std::shared_ptr<TaskScheduler> scheduler, HealthMonitorConfig config = {});
    explicit HealthMonitor(const TaskScheduler& scheduler, HealthMonitorConfig config = {});
    ~HealthMonitor() = default;

    HealthMonitor(const HealthMonitor&) = delete;
    HealthMonitor& operator=(const HealthMonitor&) = delete;

    /// 采样：读取全部任务指标、可选 logger 检查、/proc 资源，并按 thresholds 生成健康快照。
    /// timestamp 直接使用传入的 now（业务时域），不读墙钟。
    [[nodiscard]] HealthSnapshot sample(RuntimeTime now);

    [[nodiscard]] const HealthThresholds& thresholds() const { return config_.thresholds; }

    /// 读取 /proc/self/statm 与 /proc/self/stat；任一文件缺失/解析失败不影响另一项，对应字段 nullopt。
    [[nodiscard]] static ProcMetrics readProcSelf();

private:
    [[nodiscard]] std::optional<double> updateCpuPercent(std::optional<std::uint64_t> cpuTicks);

    struct CpuBaseline {
        std::uint64_t ticks{0};
        std::chrono::steady_clock::time_point at{};
        bool valid{false};
    };

    std::shared_ptr<TaskScheduler> ownedScheduler_;
    const TaskScheduler* scheduler_{nullptr};
    HealthMonitorConfig config_;
    mutable std::mutex mutex_;
    CpuBaseline cpuBaseline_;
};

}  // namespace boomBirds
