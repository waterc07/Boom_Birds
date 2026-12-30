#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

/// 日志级别（数值越大越严重）。Error/Critical 为受保护级别：队列满时拒绝新记录而不是丢弃已有记录。
enum class LogLevel : std::uint8_t {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warn = 3,
    Error = 4,
    Critical = 5,
};

[[nodiscard]] inline const char* toString(LogLevel level) {
    switch (level) {
        case LogLevel::Trace: return "trace";
        case LogLevel::Debug: return "debug";
        case LogLevel::Info: return "info";
        case LogLevel::Warn: return "warn";
        case LogLevel::Error: return "error";
        case LogLevel::Critical: return "critical";
    }
    return "unknown";
}

/// Error 与 Critical 使用 RejectNewest 策略：队列满时拒绝新记录、返回 false 并计 droppedCritical；
/// 同时 normal 级别 drop-oldest 时不会驱逐已入队的 Error/Critical 记录。
[[nodiscard]] inline bool isCriticalLogLevel(LogLevel level) {
    return level == LogLevel::Error || level == LogLevel::Critical;
}

/// 解析日志级别字符串（大小写不敏感，支持 trace/debug/info/warn/warning/error/critical）；
/// 无法识别返回 nullopt。供 ApplicationConfig::logging.level 映射到 Logger::Config::minLevel。
[[nodiscard]] std::optional<LogLevel> parseLogLevel(std::string_view text);

/// 日志附加上下文。sessionId/vehicleId 对应任务会话与车辆编号；task 为产生日志的任务/模块子名。
/// runtimeTime 仅在 Logger 构造时未绑定 IClock 时作为 runtime timestamp 使用；
/// 绑定 IClock 时 runtime timestamp 在 log() 调用时取 IClock::now()（事件发生时刻，而非 worker 落盘时刻）。
struct LogContext {
    std::uint64_t sessionId{0};
    std::uint32_t vehicleId{0};
    std::string task;
    RuntimeTime runtimeTime{};
};

/// 日志计数器。除 filtered 与 droppedCritical（均为未入队记录）外，enqueued 为累计入队数：
/// 任意时刻 enqueued == written + droppedNormal + 队列中/worker 正在处理的记录数；
/// droppedNormal 包含队列满时被驱逐的最旧普通记录，以及未启动/已停止/无普通记录可驱逐时被拒绝的普通记录。
/// droppedCritical 为被拒绝的 Error/Critical 记录数（队列满、未启动或已停止），这些记录永不被静默丢弃：
/// 调用方会收到返回 false，且可通过 counters()/healthStatus() 观察。
/// writeErrors 为已接受但写入文件失败的记录数。
struct LoggerCounters {
    std::uint64_t enqueued{0};
    std::uint64_t written{0};
    std::uint64_t droppedNormal{0};
    std::uint64_t droppedCritical{0};
    std::uint64_t filtered{0};
    std::uint64_t writeErrors{0};
};

/// 异步有界队列 JSONL 日志器。
///
/// 线程模型：
/// - 构造只保存配置；start() 创建目录、以追加模式打开日志文件并启动唯一 worker 线程；start 返回 Status，
///   失败时 openStatus() 保存同一错误，应用应拒绝启动。
/// - log() 只做级别过滤、记录入队/驱逐/计数，不做任何文件 IO；返回 true 表示记录已入队。
///   * level < minLevel：不入队、filtered++、返回 false；
///   * 未启动/已停止/打开失败：不入队；Error/Critical 计 droppedCritical，其余计 droppedNormal，返回 false；
///   * 队列满：Error/Critical 拒绝新记录、droppedCritical++、返回 false（RejectNewest）；
///     其余级别寻找队列中最旧的普通级别记录驱逐（不驱逐 Error/Critical）、droppedNormal++、入队并返回 true；
///     若队列中全是 Error/Critical 则拒绝新普通记录、droppedNormal++、返回 false；
///   * 否则入队、返回 true。
/// - worker 每次批量取走队列内容，写 JSONL（每行一条，UTF-8，正确转义）并在每批后 flush 文件；
///   console=true 时同时把同一 JSON 行写到 stdout。worker 是唯一文件写入者。
/// - 队列容量按已入队待处理记录数计（worker 正在写的一批已移出队列，因此生产者在 worker 写盘时仍可继续入队）。
/// - stop() 置拒绝新记录、通知 worker 排空剩余队列后关闭文件并 join；幂等；析构调用 stop()。
///   join 前在条件变量上带超时等待（不持锁 join 之外的等待），超时则 detach；worker 持有共享 Impl，
///   因此即使 Logger 已析构仍能安全写完剩余记录并释放文件。
/// - flush()/flush(timeout) 等待调用时刻之前已入队的记录全部写入并 flush 到文件；超时或存在写入错误返回 false。
/// - JSONL 字段：
///   {"wallTimestamp":"YYYY-MM-DDTHH:MM:SS.mmmZ","runtimeTimestampNs":<int64>,"level":"info",
///    "module":"...","task":"...","sessionId":<uint64>,"vehicleId":<uint32>,"message":"..."}
///   wallTimestamp 为 UTC 毫秒精度；runtimeTimestampNs 为 RuntimeTime::nanoseconds()。
/// - 运行期写失败不会崩溃：writeErrors 增加，flush() 返回 false，healthStatus() 报错。
class Logger {
public:
    struct Config {
        std::string directory{"logs"};
        std::string fileName{"onboard.jsonl"};
        std::size_t queueCapacity{4096};
        bool console{false};
        LogLevel minLevel{LogLevel::Info};
        Duration flushTimeout{seconds(2.0)};
    };

    /// clock 可为空：为空时 runtime timestamp 取 LogContext::runtimeTime。
    explicit Logger(Config config, std::shared_ptr<IClock> clock = nullptr);
    ~Logger();

    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    /// 校验配置、创建目录、打开日志文件（追加）并启动 worker。重复调用（运行中）返回 Ok。
    /// 失败：不启动 worker、openStatus() 记录错误、返回同一错误。
    Status start();

    /// 停止接收新日志并排空队列；等待 worker 退出的超时取 Config::flushTimeout。
    /// 幂等。返回 true 表示 worker 已在超时内退出（队列已排空且文件已关闭）。
    bool stop();

    /// 等待调用时刻之前已入队的日志全部写入文件并 flush；默认超时取 Config::flushTimeout。
    bool flush();
    bool flush(Duration timeout);

    /// 记录一条日志。不做同步文件写入。返回 true 表示已入队（不保证已落盘）；false 见类注释。
    bool log(LogLevel level, std::string_view module, std::string_view message, LogContext context = {});

    [[nodiscard]] LoggerCounters counters() const;
    [[nodiscard]] std::uint64_t droppedNormal() const;
    [[nodiscard]] std::uint64_t droppedCritical() const;
    /// 最近一次 start() 的结果；未启动时为错误 "logger not started"。
    [[nodiscard]] Status openStatus() const;
    /// 便捷健康检查：打开失败、存在写入错误或 droppedCritical > 0 时返回错误；否则 Ok。
    [[nodiscard]] Status healthStatus() const;
    /// directory/fileName 拼接得到的日志路径（不保证已打开成功）。
    [[nodiscard]] std::string filePath() const;
    [[nodiscard]] bool isOpen() const;
    [[nodiscard]] std::size_t queuedCount() const;
    [[nodiscard]] std::size_t queueCapacity() const;

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};

}  // namespace boomBirds
