#include "runtime/logger/Logger.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

namespace boomBirds {

namespace {

struct Record {
    std::uint64_t sequence{0};
    LogLevel level{LogLevel::Info};
    std::string module;
    std::string message;
    std::string task;
    std::uint64_t sessionId{0};
    std::uint32_t vehicleId{0};
    std::chrono::system_clock::time_point wallTime{};
    RuntimeTime runtimeTime{};
};

std::string formatWallTimestamp(std::chrono::system_clock::time_point timePoint) {
    const auto sinceEpoch = timePoint.time_since_epoch();
    const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(sinceEpoch);
    const auto wholeSeconds = std::chrono::duration_cast<std::chrono::seconds>(millis);
    const std::time_t secondsValue = static_cast<std::time_t>(wholeSeconds.count());
    std::tm utc{};
    if (gmtime_r(&secondsValue, &utc) == nullptr) {
        return "1970-01-01T00:00:00.000Z";
    }
    const auto fraction = static_cast<int>((millis - std::chrono::duration_cast<std::chrono::milliseconds>(wholeSeconds)).count());
    char buffer[80];
    std::snprintf(buffer, sizeof(buffer), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", utc.tm_year + 1900,
                  utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec, fraction);
    return std::string(buffer);
}

/// JSON 字符串转义：双引号、反斜杠、常用控制字符与其余 < 0x20 字节；UTF-8 多字节原样保留。
void appendJsonEscaped(std::string& output, std::string_view text) {
    output.push_back('"');
    for (const char rawChar : text) {
        const auto value = static_cast<unsigned char>(rawChar);
        switch (value) {
            case '"': output += "\\\""; break;
            case '\\': output += "\\\\"; break;
            case '\b': output += "\\b"; break;
            case '\f': output += "\\f"; break;
            case '\n': output += "\\n"; break;
            case '\r': output += "\\r"; break;
            case '\t': output += "\\t"; break;
            default:
                if (value < 0x20U) {
                    char escaped[8];
                    std::snprintf(escaped, sizeof(escaped), "\\u%04x", static_cast<unsigned int>(value));
                    output += escaped;
                } else {
                    output.push_back(static_cast<char>(value));
                }
                break;
        }
    }
    output.push_back('"');
}

std::string formatRecord(const Record& record) {
    std::string line;
    line.reserve(192 + record.module.size() + record.message.size() + record.task.size());
    line += "{\"wallTimestamp\":";
    appendJsonEscaped(line, formatWallTimestamp(record.wallTime));
    line += ",\"runtimeTimestampNs\":";
    line += std::to_string(record.runtimeTime.nanoseconds());
    line += ",\"level\":";
    appendJsonEscaped(line, toString(record.level));
    line += ",\"module\":";
    appendJsonEscaped(line, record.module);
    line += ",\"task\":";
    appendJsonEscaped(line, record.task);
    line += ",\"sessionId\":";
    line += std::to_string(record.sessionId);
    line += ",\"vehicleId\":";
    line += std::to_string(record.vehicleId);
    line += ",\"message\":";
    appendJsonEscaped(line, record.message);
    line.push_back('}');
    return line;
}

std::chrono::steady_clock::duration toSteadyDuration(Duration duration) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(duration);
}

}  // namespace

struct Logger::Impl : public std::enable_shared_from_this<Logger::Impl> {
    Impl(Config sourceConfig, std::shared_ptr<IClock> sourceClock)
        : config(std::move(sourceConfig)), clock(std::move(sourceClock)) {}

    Config config;
    std::shared_ptr<IClock> clock;

    mutable std::mutex mutex;
    std::condition_variable cv;      ///< 生产者/worker 与 flush 等待者。
    std::condition_variable exitCv;  ///< stop 等待 worker 退出。
    std::deque<Record> queue;
    bool accepting{false};
    bool stopRequested{false};
    bool workerDone{true};
    std::thread worker;  ///< 仅在 mutex 下移动/替换。

    LoggerCounters counters;
    std::uint64_t enqueuedSeq{0};
    std::uint64_t flushedSeq{0};
    Status openStatus{Status::error("logger not started")};
    std::ofstream file;  ///< 仅 worker 写入；start 时在 worker 启动前打开。

    void workerLoop();
    bool stopImpl(Duration timeout);
    bool flushImpl(Duration timeout);
    Status failStartLocked(const std::string& message);
};

Status Logger::Impl::failStartLocked(const std::string& message) {
    if (file.is_open()) {
        file.close();
    }
    accepting = false;
    openStatus = Status::error(message);
    return openStatus;
}

void Logger::Impl::workerLoop() {
    for (;;) {
        std::deque<Record> batch;
        {
            std::unique_lock<std::mutex> lock(mutex);
            cv.wait(lock, [this]() { return !queue.empty() || stopRequested; });
            if (queue.empty()) {
                break;  // stopRequested 且队列已排空
            }
            batch.swap(queue);
        }

        std::vector<std::string> lines;
        lines.reserve(batch.size());
        for (const auto& record : batch) {
            lines.push_back(formatRecord(record));
        }

        bool fileOk = true;
        if (!file.is_open() || !file.good()) {
            fileOk = false;
        }
        for (std::size_t i = 0; fileOk && i < lines.size(); ++i) {
            file.write(lines[i].data(), static_cast<std::streamsize>(lines[i].size()));
            file.put('\n');
            if (!file.good()) {
                fileOk = false;
                break;
            }
        }
        if (fileOk) {
            file.flush();
            if (!file.good()) {
                fileOk = false;
            }
        }
        if (config.console) {
            for (const auto& line : lines) {
                std::cout << line << '\n';
            }
            std::cout.flush();
        }

        const std::uint64_t lastSequence = batch.back().sequence;
        {
            std::lock_guard<std::mutex> lock(mutex);
            // 只有整批写入并 flush 成功才计 written；flush 失败（如 /dev/full ENOSPC）时
            // 即使 std::ofstream 的缓冲写入曾返回成功，也全部计 writeErrors，避免假阳性落盘。
            if (fileOk) {
                counters.written += batch.size();
            } else {
                counters.writeErrors += batch.size();
            }
            flushedSeq = lastSequence;
            cv.notify_all();
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        accepting = false;
        if (file.is_open()) {
            file.close();
        }
        workerDone = true;
        exitCv.notify_all();
        cv.notify_all();
    }
}

bool Logger::Impl::stopImpl(Duration timeout) {
    std::thread workerToJoin;
    {
        std::lock_guard<std::mutex> lock(mutex);
        accepting = false;
        stopRequested = true;
        cv.notify_all();
        if (worker.joinable()) {
            workerToJoin = std::move(worker);
        } else if (workerDone) {
            return true;
        }
    }

    const auto waitDuration = timeout > ZERO_DURATION ? toSteadyDuration(timeout) : std::chrono::steady_clock::duration::zero();
    const auto deadline = std::chrono::steady_clock::now() + waitDuration;
    bool finished = false;
    {
        std::unique_lock<std::mutex> lock(mutex);
        finished = exitCv.wait_until(lock, deadline, [this]() { return workerDone; });
    }
    if (workerToJoin.joinable()) {
        if (finished) {
            workerToJoin.join();
        } else {
            workerToJoin.detach();
        }
    }
    return finished;
}

bool Logger::Impl::flushImpl(Duration timeout) {
    std::unique_lock<std::mutex> lock(mutex);
    if (!openStatus.isOk()) {
        return false;
    }
    const std::uint64_t targetSequence = enqueuedSeq;
    if (flushedSeq >= targetSequence) {
        return counters.writeErrors == 0;
    }
    const auto waitDuration = timeout > ZERO_DURATION ? toSteadyDuration(timeout) : std::chrono::steady_clock::duration::zero();
    const auto deadline = std::chrono::steady_clock::now() + waitDuration;
    cv.wait_until(lock, deadline, [this, targetSequence]() {
        return flushedSeq >= targetSequence || (!accepting && workerDone);
    });
    return flushedSeq >= targetSequence && counters.writeErrors == 0;
}

std::optional<LogLevel> parseLogLevel(std::string_view text) {
    std::string lowered;
    lowered.reserve(text.size());
    for (const char rawChar : text) {
        if (rawChar == ' ' || rawChar == '\t' || rawChar == '\r' || rawChar == '\n') {
            continue;
        }
        lowered.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(rawChar))));
    }
    if (lowered == "trace") return LogLevel::Trace;
    if (lowered == "debug") return LogLevel::Debug;
    if (lowered == "info") return LogLevel::Info;
    if (lowered == "warn" || lowered == "warning") return LogLevel::Warn;
    if (lowered == "error") return LogLevel::Error;
    if (lowered == "critical") return LogLevel::Critical;
    return std::nullopt;
}

Logger::Logger(Config config, std::shared_ptr<IClock> clock)
    : impl_(std::make_shared<Impl>(std::move(config), std::move(clock))) {}

Logger::~Logger() {
    if (impl_) {
        (void)impl_->stopImpl(impl_->config.flushTimeout);
    }
}

Status Logger::start() {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    if (impl->accepting) {
        return Status::ok();
    }
    if (!impl->workerDone) {
        return Status::error("logger worker from a previous stop is still draining; cannot restart yet");
    }
    if (impl->config.directory.empty() || impl->config.fileName.empty()) {
        return impl->failStartLocked("logger directory and fileName must not be empty");
    }
    if (impl->config.queueCapacity == 0) {
        return impl->failStartLocked("logger queueCapacity must be > 0");
    }
    if (impl->config.flushTimeout <= ZERO_DURATION) {
        return impl->failStartLocked("logger flushTimeout must be > 0");
    }

    const std::filesystem::path path = std::filesystem::path(impl->config.directory) / impl->config.fileName;
    const std::filesystem::path parent = path.parent_path();
    std::error_code ec;
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec) {
            return impl->failStartLocked("cannot create log directory '" + parent.string() + "': " + ec.message());
        }
        if (!std::filesystem::is_directory(parent, ec) || ec) {
            return impl->failStartLocked("log directory is not a directory: '" + parent.string() + "'");
        }
    }
    impl->file.clear();
    impl->file.open(path, std::ios::out | std::ios::app | std::ios::binary);
    if (!impl->file.is_open()) {
        return impl->failStartLocked("cannot open log file '" + path.string() + "' for append");
    }

    impl->stopRequested = false;
    impl->workerDone = false;
    impl->accepting = true;
    impl->openStatus = Status::ok();
    auto self = impl->shared_from_this();
    try {
        impl->worker = std::thread([self]() { self->workerLoop(); });
    } catch (const std::exception& error) {
        impl->stopRequested = true;
        impl->workerDone = true;
        impl->accepting = false;
        if (impl->file.is_open()) {
            impl->file.close();
        }
        impl->openStatus = Status::error(std::string("failed to start logger worker: ") + error.what());
        return impl->openStatus;
    }
    return Status::ok();
}

bool Logger::stop() {
    auto impl = impl_;
    return impl->stopImpl(impl->config.flushTimeout);
}

bool Logger::flush() {
    auto impl = impl_;
    return impl->flushImpl(impl->config.flushTimeout);
}

bool Logger::flush(Duration timeout) {
    auto impl = impl_;
    return impl->flushImpl(timeout);
}

bool Logger::log(LogLevel level, std::string_view module, std::string_view message, LogContext context) {
    auto impl = impl_;
    if (level < impl->config.minLevel) {
        std::lock_guard<std::mutex> lock(impl->mutex);
        ++impl->counters.filtered;
        return false;
    }

    // 事件时刻在调用线程捕获；不进行任何文件 IO。
    Record record;
    record.level = level;
    record.module = std::string(module);
    record.message = std::string(message);
    record.task = std::move(context.task);
    record.sessionId = context.sessionId;
    record.vehicleId = context.vehicleId;
    record.wallTime = std::chrono::system_clock::now();
    record.runtimeTime = impl->clock ? impl->clock->now() : context.runtimeTime;

    std::lock_guard<std::mutex> lock(impl->mutex);
    if (!impl->accepting) {
        if (isCriticalLogLevel(level)) {
            ++impl->counters.droppedCritical;
        } else {
            ++impl->counters.droppedNormal;
        }
        return false;
    }
    if (impl->queue.size() >= impl->config.queueCapacity) {
        if (isCriticalLogLevel(level)) {
            ++impl->counters.droppedCritical;  // RejectNewest：受保护级别不驱逐已有记录。
            return false;
        }
        const auto victim = std::find_if(impl->queue.begin(), impl->queue.end(),
                                         [](const Record& queued) { return !isCriticalLogLevel(queued.level); });
        if (victim == impl->queue.end()) {
            // 队列中全部为 Error/Critical：不驱逐受保护记录，拒绝新普通记录。
            ++impl->counters.droppedNormal;
            return false;
        }
        impl->queue.erase(victim);
        ++impl->counters.droppedNormal;
    }
    record.sequence = ++impl->enqueuedSeq;
    impl->queue.push_back(std::move(record));
    ++impl->counters.enqueued;
    impl->cv.notify_one();
    return true;
}

LoggerCounters Logger::counters() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->counters;
}

std::uint64_t Logger::droppedNormal() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->counters.droppedNormal;
}

std::uint64_t Logger::droppedCritical() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->counters.droppedCritical;
}

Status Logger::openStatus() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->openStatus;
}

Status Logger::healthStatus() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    if (!impl->openStatus.isOk()) {
        return impl->openStatus;
    }
    if (impl->counters.writeErrors > 0) {
        return Status::error("logger writeErrors=" + std::to_string(impl->counters.writeErrors));
    }
    if (impl->counters.droppedCritical > 0) {
        return Status::error("logger droppedCritical=" + std::to_string(impl->counters.droppedCritical));
    }
    return Status::ok();
}

std::string Logger::filePath() const {
    auto impl = impl_;
    return (std::filesystem::path(impl->config.directory) / impl->config.fileName).string();
}

bool Logger::isOpen() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->accepting;
}

std::size_t Logger::queuedCount() const {
    auto impl = impl_;
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->queue.size();
}

std::size_t Logger::queueCapacity() const {
    return impl_->config.queueCapacity;
}

}  // namespace boomBirds
