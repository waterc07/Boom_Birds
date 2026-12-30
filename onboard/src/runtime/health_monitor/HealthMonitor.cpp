#include "runtime/health_monitor/HealthMonitor.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <utility>

namespace boomBirds {

namespace {

std::string formatRatio(double value) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(3) << value;
    return stream.str();
}

std::string formatThreshold(double value) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(2) << value;
    return stream.str();
}

}  // namespace

HealthMonitor::HealthMonitor(std::shared_ptr<TaskScheduler> scheduler, HealthMonitorConfig config)
    : ownedScheduler_(std::move(scheduler)), config_(std::move(config)) {
    if (!ownedScheduler_) {
        throw std::invalid_argument("HealthMonitor requires a non-null TaskScheduler");
    }
    scheduler_ = ownedScheduler_.get();
}

HealthMonitor::HealthMonitor(const TaskScheduler& scheduler, HealthMonitorConfig config)
    : scheduler_(&scheduler), config_(std::move(config)) {}

ProcMetrics HealthMonitor::readProcSelf() {
    ProcMetrics result;

    // /proc/self/statm: size resident shared text lib data dt（单位：页）。
    {
        std::ifstream statm("/proc/self/statm");
        long long sizePages = 0;
        long long residentPages = 0;
        if (statm && (statm >> sizePages >> residentPages) && residentPages >= 0) {
            const long pageSize = ::sysconf(_SC_PAGESIZE);
            if (pageSize > 0) {
                result.rssBytes = static_cast<std::uint64_t>(residentPages) * static_cast<std::uint64_t>(pageSize);
            }
        }
    }

    // /proc/self/stat: comm 可能含空格与括号，从最后一个 ')' 之后解析。
    // 字段（1 起）：3 state, 14 utime, 15 stime。去掉 "pid (comm)" 后 tokens[0] 为字段 3，
    // 因此 utime = tokens[11]、stime = tokens[12]。
    {
        std::ifstream stat("/proc/self/stat");
        std::string line;
        if (stat && std::getline(stat, line)) {
            const auto closeParen = line.rfind(')');
            if (closeParen != std::string::npos) {
                std::istringstream rest(line.substr(closeParen + 1U));
                std::vector<std::string> tokens;
                std::string token;
                while (rest >> token) {
                    tokens.push_back(token);
                }
                if (tokens.size() > 12U) {
                    try {
                        const std::uint64_t utime = std::stoull(tokens[11]);
                        const std::uint64_t stime = std::stoull(tokens[12]);
                        result.cpuTicks = utime + stime;
                    } catch (...) {
                        result.cpuTicks.reset();
                    }
                }
            }
        }
    }
    return result;
}

std::optional<double> HealthMonitor::updateCpuPercent(std::optional<std::uint64_t> cpuTicks) {
    if (!cpuTicks) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto sampledAt = std::chrono::steady_clock::now();
    if (!cpuBaseline_.valid) {
        cpuBaseline_ = CpuBaseline{*cpuTicks, sampledAt, true};
        return std::nullopt;
    }
    const double elapsedSeconds = std::chrono::duration<double>(sampledAt - cpuBaseline_.at).count();
    if (elapsedSeconds <= 0.0) {
        return std::nullopt;
    }
    if (*cpuTicks < cpuBaseline_.ticks) {
        // 计数器回退（异常）：重建基准，不给出误导性百分比。
        cpuBaseline_ = CpuBaseline{*cpuTicks, sampledAt, true};
        return std::nullopt;
    }
    const long ticksPerSecond = ::sysconf(_SC_CLK_TCK);
    const std::uint64_t deltaTicks = *cpuTicks - cpuBaseline_.ticks;
    cpuBaseline_ = CpuBaseline{*cpuTicks, sampledAt, true};
    if (ticksPerSecond <= 0) {
        return std::nullopt;
    }
    const double percent = static_cast<double>(deltaTicks) / static_cast<double>(ticksPerSecond) / elapsedSeconds * 100.0;
    if (!std::isfinite(percent)) {
        return std::nullopt;
    }
    return percent;
}

HealthSnapshot HealthMonitor::sample(RuntimeTime now) {
    HealthSnapshot snapshot;
    snapshot.timestamp = now;
    snapshot.tasks = scheduler_->metrics();

    const ProcMetrics proc = config_.procProvider ? config_.procProvider() : readProcSelf();
    snapshot.rssBytes = proc.rssBytes;
    snapshot.processCpuPercent = updateCpuPercent(proc.cpuTicks);

    const HealthThresholds& thresholds = config_.thresholds;

    std::uint64_t totalFailures = 0;
    std::string failureDetail;
    for (const auto& task : snapshot.tasks) {
        totalFailures += task.failureCount;
        if (task.failureCount > 0) {
            if (!failureDetail.empty()) {
                failureDetail += ", ";
            }
            failureDetail += "'" + task.name + "':" + std::to_string(task.failureCount);
        }
        if (task.kind == TaskKind::Event) {
            continue;  // 事件任务无截止时刻，不参与 miss 比例。
        }
        const std::uint64_t opportunities = task.executionCount + task.deadlineMissCount;
        if (opportunities > 0 && opportunities >= thresholds.minDeadlineSamples) {
            const double ratio = static_cast<double>(task.deadlineMissCount) / static_cast<double>(opportunities);
            if (ratio > thresholds.maxDeadlineMissRatio) {
                snapshot.reasons.push_back("task '" + task.name + "' deadline miss ratio " + formatRatio(ratio) +
                                           " (misses=" + std::to_string(task.deadlineMissCount) +
                                           ", executions=" + std::to_string(task.executionCount) +
                                           ", opportunities=" + std::to_string(opportunities) + ") exceeds " +
                                           formatThreshold(thresholds.maxDeadlineMissRatio));
            }
        }
    }

    if (totalFailures > thresholds.maxTotalFailures) {
        std::string reason = "task failures total=" + std::to_string(totalFailures) + " exceeds threshold=" +
                             std::to_string(thresholds.maxTotalFailures);
        if (!failureDetail.empty()) {
            reason += " (" + failureDetail + ")";
        }
        snapshot.reasons.push_back(std::move(reason));
    }

    if (thresholds.maxRssBytes && snapshot.rssBytes && *snapshot.rssBytes > *thresholds.maxRssBytes) {
        snapshot.reasons.push_back("process RSS " + std::to_string(*snapshot.rssBytes) + " bytes exceeds threshold=" +
                                   std::to_string(*thresholds.maxRssBytes));
    }
    if (thresholds.maxProcessCpuPercent && snapshot.processCpuPercent &&
        *snapshot.processCpuPercent > *thresholds.maxProcessCpuPercent) {
        snapshot.reasons.push_back("process CPU " + formatRatio(*snapshot.processCpuPercent) + "% exceeds threshold=" +
                                   formatThreshold(*thresholds.maxProcessCpuPercent) + "%");
    }

    if (config_.loggerCheck) {
        try {
            const Status loggerStatus = config_.loggerCheck();
            if (!loggerStatus.isOk()) {
                snapshot.reasons.push_back("logger: " + loggerStatus.message());
            }
        } catch (const std::exception& error) {
            snapshot.reasons.push_back(std::string("logger health check threw: ") + error.what());
        } catch (...) {
            snapshot.reasons.push_back("logger health check threw unknown exception");
        }
    }

    snapshot.healthy = snapshot.reasons.empty();
    return snapshot;
}

}  // namespace boomBirds
