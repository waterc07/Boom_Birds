#include <gtest/gtest.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "runtime/clock/IClock.hpp"
#include "runtime/logger/Logger.hpp"

namespace boomBirds {
namespace {

class TempDir {
public:
    TempDir() {
        static std::atomic<int> counter{0};
        path_ = std::filesystem::temp_directory_path() /
                ("bb_logger_test_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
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

class LogClock final : public IClock {
public:
    explicit LogClock(RuntimeTime start = RuntimeTime{}) : now_(start) {}
    RuntimeTime now() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return now_;
    }
    std::uint64_t epoch() const override { return 1; }
    std::string name() const override { return "log-test"; }
    void set(RuntimeTime time) {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ = time;
    }

private:
    mutable std::mutex mutex_;
    RuntimeTime now_;
};

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

std::vector<std::string> splitLines(const std::string& content) {
    std::vector<std::string> lines;
    std::size_t start = 0;
    while (start < content.size()) {
        const std::size_t pos = content.find('\n', start);
        if (pos == std::string::npos) {
            lines.push_back(content.substr(start));
            break;
        }
        lines.push_back(content.substr(start, pos - start));
        start = pos + 1;
    }
    return lines;
}

Logger::Config makeConfig(const TempDir& dir, const std::string& fileName) {
    Logger::Config config;
    config.directory = dir.path().string();
    config.fileName = fileName;
    config.queueCapacity = 64;
    config.console = false;
    config.minLevel = LogLevel::Info;
    config.flushTimeout = seconds(2.0);
    return config;
}

TEST(LoggerTest, WritesJsonlAsynchronouslyAndFlushes) {
    TempDir dir;
    auto clock = std::make_shared<LogClock>(RuntimeTime::fromSeconds(12.5));
    Logger::Config config = makeConfig(dir, "onboard.jsonl");
    config.queueCapacity = 64;
    Logger logger(config, clock);

    EXPECT_FALSE(logger.isOpen());
    EXPECT_FALSE(logger.openStatus().isOk());
    EXPECT_FALSE(logger.flush());  // 未启动

    ASSERT_TRUE(logger.start().isOk());
    ASSERT_TRUE(logger.start().isOk());  // 幂等
    EXPECT_TRUE(logger.isOpen());
    EXPECT_TRUE(logger.openStatus().isOk());
    EXPECT_EQ(logger.filePath(), (dir.path() / "onboard.jsonl").string());
    EXPECT_EQ(logger.queueCapacity(), 64u);
    EXPECT_TRUE(logger.healthStatus().isOk());

    // 低于 minLevel：不入队、不计 drop、计入 filtered。
    EXPECT_FALSE(logger.log(LogLevel::Debug, "control", "filtered", LogContext{1, 2, "t"}));
    const std::string message = "hello \"world\"\nline2\\end\t中文\x01";
    EXPECT_TRUE(logger.log(LogLevel::Info, "control", message, LogContext{42, 7, "control-task"}));
    EXPECT_TRUE(logger.flush());
    ASSERT_TRUE(logger.stop());
    EXPECT_TRUE(logger.stop());  // 幂等
    EXPECT_FALSE(logger.isOpen());

    const auto counters = logger.counters();
    EXPECT_EQ(counters.enqueued, 1u);
    EXPECT_EQ(counters.written, 1u);
    EXPECT_EQ(counters.droppedNormal, 0u);
    EXPECT_EQ(counters.droppedCritical, 0u);
    EXPECT_EQ(counters.filtered, 1u);
    EXPECT_EQ(counters.writeErrors, 0u);
    EXPECT_EQ(logger.queuedCount(), 0u);

    const std::string content = readText(dir.path() / "onboard.jsonl");
    const auto lines = splitLines(content);
    ASSERT_EQ(lines.size(), 1u);
    const std::string& line = lines[0];
    EXPECT_EQ(line.back(), '}');
    EXPECT_NE(line.find(R"J("runtimeTimestampNs":12500000000)J"), std::string::npos);
    EXPECT_NE(line.find(R"J("level":"info")J"), std::string::npos);
    EXPECT_NE(line.find(R"J("module":"control")J"), std::string::npos);
    EXPECT_NE(line.find(R"J("task":"control-task")J"), std::string::npos);
    EXPECT_NE(line.find(R"J("sessionId":42)J"), std::string::npos);
    EXPECT_NE(line.find(R"J("vehicleId":7)J"), std::string::npos);
    const std::string expectedMessage = R"J("message":"hello \"world\"\nline2\\end\t中文\u0001")J";
    EXPECT_NE(line.find(expectedMessage), std::string::npos) << line;
    const std::regex wallRegex(R"J("wallTimestamp":"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d{3}Z")J");
    EXPECT_TRUE(std::regex_search(line, wallRegex)) << line;
    EXPECT_NE(line.find("\\n"), std::string::npos);  // 转义后的换行，不是原始换行
    EXPECT_EQ(content.find('\n'), content.size() - 1);  // 整条记录只有一个结尾换行

    // stop 后拒绝新日志，且受保护级别不会被静默丢弃。
    EXPECT_FALSE(logger.log(LogLevel::Info, "control", "late-normal", {}));
    EXPECT_FALSE(logger.log(LogLevel::Critical, "control", "late-critical", {}));
    const auto afterStop = logger.counters();
    EXPECT_EQ(afterStop.enqueued, 1u);
    EXPECT_EQ(afterStop.droppedNormal, 1u);
    EXPECT_EQ(afterStop.droppedCritical, 1u);
    EXPECT_TRUE(logger.flush());  // 已入队记录均已落盘
    EXPECT_FALSE(logger.healthStatus().isOk());
}

TEST(LoggerTest, UsesContextRuntimeTimeWithoutClock) {
    TempDir dir;
    Logger::Config config = makeConfig(dir, "ctx.jsonl");
    config.minLevel = LogLevel::Trace;
    Logger logger(config);  // 未绑定 IClock
    ASSERT_TRUE(logger.start().isOk());

    LogContext context;
    context.sessionId = 9;
    context.vehicleId = 3;
    context.task = "context-task";
    context.runtimeTime = RuntimeTime::fromNanoseconds(123456789);
    EXPECT_TRUE(logger.log(LogLevel::Warn, "context-module", "ctx-message", context));
    ASSERT_TRUE(logger.flush());
    ASSERT_TRUE(logger.stop());

    const std::string content = readText(dir.path() / "ctx.jsonl");
    const auto lines = splitLines(content);
    ASSERT_EQ(lines.size(), 1u);
    EXPECT_NE(lines[0].find(R"J("runtimeTimestampNs":123456789)J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("level":"warn")J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("module":"context-module")J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("task":"context-task")J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("sessionId":9)J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("vehicleId":3)J"), std::string::npos);
    EXPECT_NE(lines[0].find(R"J("message":"ctx-message")J"), std::string::npos);
}

TEST(LoggerTest, StopDrainsQueueAndRejectsLogsAfterStop) {
    TempDir dir;
    Logger::Config config = makeConfig(dir, "drain.jsonl");
    config.queueCapacity = 4096;
    config.minLevel = LogLevel::Trace;
    Logger logger(config);
    ASSERT_TRUE(logger.start().isOk());

    constexpr int kCount = 300;
    for (int i = 0; i < kCount; ++i) {
        ASSERT_TRUE(logger.log(LogLevel::Info, "drain", "m" + std::to_string(i),
                               LogContext{static_cast<std::uint64_t>(i), 1, "drain-task"}))
            << "i=" << i;
    }
    // 入队后立刻 stop：必须排空全部已接受记录再退出。
    EXPECT_TRUE(logger.stop());
    EXPECT_TRUE(logger.stop());

    const auto counters = logger.counters();
    EXPECT_EQ(counters.enqueued, static_cast<std::uint64_t>(kCount));
    EXPECT_EQ(counters.written, static_cast<std::uint64_t>(kCount));
    EXPECT_EQ(counters.droppedNormal, 0u);
    EXPECT_EQ(counters.droppedCritical, 0u);
    EXPECT_EQ(counters.writeErrors, 0u);
    EXPECT_EQ(logger.queuedCount(), 0u);
    EXPECT_FALSE(logger.isOpen());
    EXPECT_TRUE(logger.healthStatus().isOk());

    const auto lines = splitLines(readText(dir.path() / "drain.jsonl"));
    ASSERT_EQ(lines.size(), static_cast<std::size_t>(kCount));
    for (int i = 0; i < kCount; ++i) {
        const std::string messageKey = R"J("message":"m)J" + std::to_string(i) + R"J(")J";
        EXPECT_NE(lines[static_cast<std::size_t>(i)].find(messageKey), std::string::npos) << "i=" << i;
        EXPECT_NE(lines[static_cast<std::size_t>(i)].find(R"J("sessionId":)J" + std::to_string(i)),
                  std::string::npos)
            << "i=" << i;
    }

    // stop 之后的普通/关键日志均被拒绝并分别计数。
    EXPECT_FALSE(logger.log(LogLevel::Info, "drain", "late-normal", {}));
    EXPECT_FALSE(logger.log(LogLevel::Error, "drain", "late-error", {}));
    const auto afterStop = logger.counters();
    EXPECT_EQ(afterStop.enqueued, static_cast<std::uint64_t>(kCount));
    EXPECT_EQ(afterStop.droppedNormal, 1u);
    EXPECT_EQ(afterStop.droppedCritical, 1u);
    EXPECT_TRUE(logger.flush());
    EXPECT_FALSE(logger.healthStatus().isOk());
}

TEST(LoggerTest, DestructorDrainsQueuedRecords) {
    TempDir dir;
    constexpr int kCount = 50;
    {
        Logger::Config config = makeConfig(dir, "dtor.jsonl");
        Logger logger(config);
        ASSERT_TRUE(logger.start().isOk());
        for (int i = 0; i < kCount; ++i) {
            ASSERT_TRUE(logger.log(LogLevel::Info, "dtor", "d" + std::to_string(i), {}));
        }
        // 不显式 stop，由析构排空并退出 worker。
    }
    const auto lines = splitLines(readText(dir.path() / "dtor.jsonl"));
    EXPECT_EQ(lines.size(), static_cast<std::size_t>(kCount));
}

TEST(LoggerTest, StartFailsExplicitlyWhenFileCannotBeOpened) {
    TempDir dir;
    // 在日志文件名位置创建同名目录，ofstream 打开必失败（不依赖权限/root）。
    std::filesystem::create_directories(dir.path() / "blocked.jsonl");
    Logger::Config config = makeConfig(dir, "blocked.jsonl");
    config.queueCapacity = 8;
    config.flushTimeout = milliseconds(200);
    Logger logger(config);

    const Status status = logger.start();
    EXPECT_FALSE(status.isOk());
    EXPECT_FALSE(logger.openStatus().isOk());
    EXPECT_EQ(status.message(), logger.openStatus().message());
    EXPECT_NE(status.message().find("blocked.jsonl"), std::string::npos);
    EXPECT_FALSE(logger.isOpen());
    EXPECT_NE(logger.filePath().find("blocked.jsonl"), std::string::npos);

    EXPECT_FALSE(logger.log(LogLevel::Info, "m", "normal", {}));
    EXPECT_FALSE(logger.log(LogLevel::Critical, "m", "critical", {}));
    EXPECT_FALSE(logger.flush());
    EXPECT_TRUE(logger.stop());  // 无 worker：安全幂等
    EXPECT_TRUE(logger.stop());

    const auto counters = logger.counters();
    EXPECT_EQ(counters.enqueued, 0u);
    EXPECT_EQ(counters.written, 0u);
    EXPECT_EQ(counters.droppedNormal, 1u);
    EXPECT_EQ(counters.droppedCritical, 1u);
    EXPECT_FALSE(logger.healthStatus().isOk());
}

TEST(LoggerTest, StartValidatesConfig) {
    TempDir dir;

    {
        Logger::Config config = makeConfig(dir, "x.jsonl");
        config.queueCapacity = 0;
        Logger logger(config);
        const Status status = logger.start();
        EXPECT_FALSE(status.isOk());
        EXPECT_NE(status.message().find("queueCapacity"), std::string::npos);
        EXPECT_FALSE(logger.isOpen());
        EXPECT_TRUE(logger.stop());
    }
    {
        Logger::Config config = makeConfig(dir, "");
        Logger logger(config);
        const Status status = logger.start();
        EXPECT_FALSE(status.isOk());
        EXPECT_FALSE(logger.openStatus().isOk());
        EXPECT_TRUE(logger.stop());
    }
    {
        Logger::Config config = makeConfig(dir, "x.jsonl");
        config.flushTimeout = ZERO_DURATION;
        Logger logger(config);
        EXPECT_FALSE(logger.start().isOk());
        EXPECT_TRUE(logger.stop());
    }
    {
        // 日志目录路径实际是普通文件 -> 创建目录失败，明确返回错误。
        const std::filesystem::path regularFile = dir.path() / "not-a-directory";
        std::ofstream(regularFile) << "x";
        Logger::Config config = makeConfig(dir, "x.jsonl");
        config.directory = regularFile.string();
        Logger logger(config);
        const Status status = logger.start();
        EXPECT_FALSE(status.isOk());
        EXPECT_NE(status.message().find("directory"), std::string::npos) << status.message();
        EXPECT_FALSE(logger.isOpen());
        EXPECT_TRUE(logger.stop());
    }
}

TEST(LoggerTest, MinLevelFilteringAndConsoleMirror) {
    TempDir dir;
    Logger::Config config = makeConfig(dir, "levels.jsonl");
    config.queueCapacity = 32;
    config.console = true;
    config.minLevel = LogLevel::Warn;
    Logger logger(config);
    ASSERT_TRUE(logger.start().isOk());

    testing::internal::CaptureStdout();
    const bool debugAccepted = logger.log(LogLevel::Debug, "m", "debug-filtered");
    const bool infoAccepted = logger.log(LogLevel::Info, "m", "info-filtered");
    const bool warnAccepted = logger.log(LogLevel::Warn, "m", "warn-kept");
    const bool errorAccepted = logger.log(LogLevel::Error, "m", "error-kept");
    const bool criticalAccepted = logger.log(LogLevel::Critical, "m", "critical-kept");
    const bool stopped = logger.stop();
    const std::string consoleOutput = testing::internal::GetCapturedStdout();

    EXPECT_FALSE(debugAccepted);
    EXPECT_FALSE(infoAccepted);
    EXPECT_TRUE(warnAccepted);
    EXPECT_TRUE(errorAccepted);
    EXPECT_TRUE(criticalAccepted);
    EXPECT_TRUE(stopped);

    const auto counters = logger.counters();
    EXPECT_EQ(counters.filtered, 2u);
    EXPECT_EQ(counters.enqueued, 3u);
    EXPECT_EQ(counters.written, 3u);
    EXPECT_EQ(counters.droppedNormal, 0u);
    EXPECT_EQ(counters.droppedCritical, 0u);
    EXPECT_TRUE(logger.healthStatus().isOk());

    const std::string fileContent = readText(dir.path() / "levels.jsonl");
    const auto lines = splitLines(fileContent);
    ASSERT_EQ(lines.size(), 3u);
    EXPECT_NE(lines[0].find(R"J("level":"warn")J"), std::string::npos);
    EXPECT_NE(lines[1].find(R"J("level":"error")J"), std::string::npos);
    EXPECT_NE(lines[2].find(R"J("level":"critical")J"), std::string::npos);
    EXPECT_EQ(fileContent.find("info-filtered"), std::string::npos);
    EXPECT_EQ(consoleOutput, fileContent);  // console 镜像与文件内容一致
}

TEST(LoggerTest, DropOldestNeverEvictsProtectedRecords) {
    TempDir dir;
    const std::filesystem::path fifoPath = dir.path() / "mixed.fifo";
    ASSERT_EQ(::mkfifo(fifoPath.c_str(), 0600), 0) << std::strerror(errno);

    std::mutex mutex;
    std::condition_variable cv;
    bool opened = false;
    bool release = false;
    std::string captured;

    std::thread reader([&] {
        const int fd = ::open(fifoPath.c_str(), O_RDONLY);
        if (fd < 0) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                opened = true;
            }
            cv.notify_all();
            return;
        }
        {
            std::unique_lock<std::mutex> lock(mutex);
            opened = true;
            cv.notify_all();
            cv.wait(lock, [&] { return release; });
        }
        std::vector<char> buffer(64 * 1024);
        for (;;) {
            const ssize_t got = ::read(fd, buffer.data(), buffer.size());
            if (got > 0) {
                captured.append(buffer.data(), static_cast<std::size_t>(got));
                continue;
            }
            if (got < 0 && errno == EINTR) {
                continue;
            }
            break;
        }
        ::close(fd);
    });

    Logger::Config config = makeConfig(dir, "mixed.fifo");
    config.queueCapacity = 3;
    config.minLevel = LogLevel::Trace;
    config.flushTimeout = seconds(2.0);
    Logger logger(config);
    ASSERT_TRUE(logger.start().isOk());
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return opened; }));
    }

    ASSERT_TRUE(logger.log(LogLevel::Info, "big", std::string(1024 * 1024, 'C')));
    const auto spinDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (logger.queuedCount() != 0 && std::chrono::steady_clock::now() < spinDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(logger.queuedCount(), 0u);
    ASSERT_EQ(logger.counters().written, 0u);

    // 队列 [keep-error, normal-a, normal-b] 已满；再入普通记录只能驱逐最旧的普通记录 normal-a，
    // 位于队首的受保护记录 keep-error 不得被 drop-oldest 驱逐。
    ASSERT_TRUE(logger.log(LogLevel::Error, "q", "keep-error"));
    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "normal-a"));
    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "normal-b"));
    EXPECT_EQ(logger.queuedCount(), 3u);

    EXPECT_TRUE(logger.log(LogLevel::Info, "q", "normal-c"));
    EXPECT_EQ(logger.counters().droppedNormal, 1u);
    EXPECT_EQ(logger.queuedCount(), 3u);

    // 队列满时受保护级别仍为 RejectNewest。
    EXPECT_FALSE(logger.log(LogLevel::Critical, "q", "critical-rejected"));
    EXPECT_EQ(logger.counters().droppedCritical, 1u);
    EXPECT_EQ(logger.queuedCount(), 3u);

    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    cv.notify_all();
    EXPECT_TRUE(logger.stop());
    reader.join();

    const auto counters = logger.counters();
    EXPECT_EQ(counters.enqueued, 5u);  // big + keep-error + normal-a + normal-b + normal-c
    EXPECT_EQ(counters.written, 4u);   // big + keep-error + normal-b + normal-c
    EXPECT_EQ(counters.droppedNormal, 1u);
    EXPECT_EQ(counters.droppedCritical, 1u);
    EXPECT_EQ(counters.writeErrors, 0u);

    EXPECT_NE(captured.find(R"J("message":"keep-error")J"), std::string::npos);  // 受保护记录未被驱逐
    EXPECT_EQ(captured.find(R"J("message":"normal-a")J"), std::string::npos);   // 最旧普通记录被驱逐
    EXPECT_NE(captured.find(R"J("message":"normal-b")J"), std::string::npos);
    EXPECT_NE(captured.find(R"J("message":"normal-c")J"), std::string::npos);
    EXPECT_EQ(captured.find("critical-rejected"), std::string::npos);
    EXPECT_EQ(splitLines(captured).size(), 4u);
}

TEST(LoggerTest, ParsesLogLevels) {
    EXPECT_EQ(parseLogLevel("trace"), LogLevel::Trace);
    EXPECT_EQ(parseLogLevel("debug"), LogLevel::Debug);
    EXPECT_EQ(parseLogLevel("info"), LogLevel::Info);
    EXPECT_EQ(parseLogLevel("WARN"), LogLevel::Warn);
    EXPECT_EQ(parseLogLevel("warning"), LogLevel::Warn);
    EXPECT_EQ(parseLogLevel("  info  "), LogLevel::Info);
    EXPECT_EQ(parseLogLevel("Error"), LogLevel::Error);
    EXPECT_EQ(parseLogLevel("CRITICAL"), LogLevel::Critical);
    EXPECT_FALSE(parseLogLevel("verbose").has_value());
    EXPECT_FALSE(parseLogLevel("").has_value());
}

TEST(LoggerTest, QueueFullDropsOldestNormalAndRejectsNewestCritical) {
    TempDir dir;
    const std::filesystem::path fifoPath = dir.path() / "log.fifo";
    ASSERT_EQ(::mkfifo(fifoPath.c_str(), 0600), 0) << std::strerror(errno);

    std::mutex mutex;
    std::condition_variable cv;
    bool opened = false;
    bool release = false;
    std::string captured;
    std::atomic<bool> readerError{false};

    // reader 先以阻塞 open 与 Logger::start() 的写端 open 汇合，随后等待 release 才读取，
    // 从而让 worker 阻塞在写 1MiB 大记录上，队列满场景完全确定、不依赖 sleep 竞态。
    std::thread reader([&] {
        const int fd = ::open(fifoPath.c_str(), O_RDONLY);
        if (fd < 0) {
            readerError = true;
            {
                std::lock_guard<std::mutex> lock(mutex);
                opened = true;
            }
            cv.notify_all();
            return;
        }
        {
            std::unique_lock<std::mutex> lock(mutex);
            opened = true;
            cv.notify_all();
            cv.wait(lock, [&] { return release; });
        }
        std::vector<char> buffer(64 * 1024);
        for (;;) {
            const ssize_t got = ::read(fd, buffer.data(), buffer.size());
            if (got > 0) {
                captured.append(buffer.data(), static_cast<std::size_t>(got));
                continue;
            }
            if (got < 0 && errno == EINTR) {
                continue;
            }
            break;
        }
        ::close(fd);
    });

    Logger::Config config = makeConfig(dir, "log.fifo");
    config.queueCapacity = 4;
    config.minLevel = LogLevel::Trace;
    config.flushTimeout = seconds(2.0);
    Logger logger(config);
    ASSERT_TRUE(logger.start().isOk());
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return opened; }));
    }
    ASSERT_FALSE(readerError.load());

    // 大记录被 worker 取走后阻塞在管道写；queuedCount()==0 表示它已离开队列（在途）。
    ASSERT_TRUE(logger.log(LogLevel::Info, "big", std::string(1024 * 1024, 'A')));
    const auto spinDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (logger.queuedCount() != 0 && std::chrono::steady_clock::now() < spinDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(logger.queuedCount(), 0u);
    ASSERT_EQ(logger.counters().written, 0u);  // 1MiB 记录尚未写完（管道阻塞）

    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "n1"));
    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "n2"));
    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "n3"));
    ASSERT_TRUE(logger.log(LogLevel::Info, "q", "n4"));
    EXPECT_EQ(logger.queuedCount(), 4u);

    // 队列满：普通记录 drop-oldest（驱逐最旧普通记录 n1），新记录入队返回 true。
    EXPECT_TRUE(logger.log(LogLevel::Info, "q", "n5"));
    EXPECT_EQ(logger.counters().droppedNormal, 1u);
    EXPECT_EQ(logger.queuedCount(), 4u);

    // 队列满：Critical/Error 使用 RejectNewest，返回 false 并计 droppedCritical，不驱逐已有记录。
    EXPECT_FALSE(logger.log(LogLevel::Critical, "q", "c1"));
    EXPECT_EQ(logger.counters().droppedCritical, 1u);
    EXPECT_EQ(logger.queuedCount(), 4u);
    EXPECT_FALSE(logger.log(LogLevel::Error, "q", "e1"));
    EXPECT_EQ(logger.counters().droppedCritical, 2u);

    // 再入一个普通记录：驱逐下一个最旧普通记录 n2。
    EXPECT_TRUE(logger.log(LogLevel::Info, "q", "n6"));
    EXPECT_EQ(logger.counters().droppedNormal, 2u);
    EXPECT_EQ(logger.queuedCount(), 4u);

    // worker 被大记录阻塞写：flush 超时应返回 false，且 log() 调用本身不阻塞。
    EXPECT_FALSE(logger.flush(milliseconds(50)));

    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    cv.notify_all();
    EXPECT_TRUE(logger.flush(seconds(2)));

    // 排空后可继续入队；写一条普通与一条 Critical。
    EXPECT_TRUE(logger.log(LogLevel::Info, "q", "n7"));
    EXPECT_TRUE(logger.log(LogLevel::Critical, "q", "c2"));
    EXPECT_TRUE(logger.stop());
    reader.join();
    ASSERT_FALSE(readerError.load());

    const auto counters = logger.counters();
    // 入队：big + n1..n6 + n7 + c2 = 9；写出：big + n3,n4,n5,n6 + n7 + c2 = 7；
    // n1/n2 被 drop-oldest 驱逐；c1/e1 被 RejectNewest 拒绝且未入队。
    EXPECT_EQ(counters.enqueued, 9u);
    EXPECT_EQ(counters.written, 7u);
    EXPECT_EQ(counters.droppedNormal, 2u);
    EXPECT_EQ(counters.droppedCritical, 2u);
    EXPECT_EQ(counters.writeErrors, 0u);

    EXPECT_EQ(captured.find(R"J("message":"n1")J"), std::string::npos);
    EXPECT_EQ(captured.find(R"J("message":"n2")J"), std::string::npos);
    EXPECT_EQ(captured.find(R"J("message":"c1")J"), std::string::npos);
    EXPECT_EQ(captured.find(R"J("message":"e1")J"), std::string::npos);
    for (const char* expected : {R"J("message":"n3")J", R"J("message":"n4")J", R"J("message":"n5")J",
                                 R"J("message":"n6")J", R"J("message":"n7")J", R"J("message":"c2")J",
                                 R"J("level":"critical")J"}) {
        EXPECT_NE(captured.find(expected), std::string::npos) << expected;
    }
    EXPECT_NE(captured.find(std::string(1024 * 1024, 'A')), std::string::npos);
    EXPECT_EQ(splitLines(captured).size(), 7u);
}

TEST(LoggerTest, QueueFullWithOnlyCriticalRecordsRejectsNewNormal) {
    TempDir dir;
    const std::filesystem::path fifoPath = dir.path() / "crit.fifo";
    ASSERT_EQ(::mkfifo(fifoPath.c_str(), 0600), 0) << std::strerror(errno);

    std::mutex mutex;
    std::condition_variable cv;
    bool opened = false;
    bool release = false;
    std::string captured;

    std::thread reader([&] {
        const int fd = ::open(fifoPath.c_str(), O_RDONLY);
        if (fd < 0) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                opened = true;
            }
            cv.notify_all();
            return;
        }
        {
            std::unique_lock<std::mutex> lock(mutex);
            opened = true;
            cv.notify_all();
            cv.wait(lock, [&] { return release; });
        }
        std::vector<char> buffer(64 * 1024);
        for (;;) {
            const ssize_t got = ::read(fd, buffer.data(), buffer.size());
            if (got > 0) {
                captured.append(buffer.data(), static_cast<std::size_t>(got));
                continue;
            }
            if (got < 0 && errno == EINTR) {
                continue;
            }
            break;
        }
        ::close(fd);
    });

    Logger::Config config = makeConfig(dir, "crit.fifo");
    config.queueCapacity = 2;
    config.minLevel = LogLevel::Trace;
    config.flushTimeout = seconds(2.0);
    Logger logger(config);
    ASSERT_TRUE(logger.start().isOk());
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return opened; }));
    }

    ASSERT_TRUE(logger.log(LogLevel::Info, "big", std::string(1024 * 1024, 'B')));
    const auto spinDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (logger.queuedCount() != 0 && std::chrono::steady_clock::now() < spinDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(logger.queuedCount(), 0u);
    ASSERT_EQ(logger.counters().written, 0u);

    // 队列只装受保护记录：普通记录不得驱逐它们，只能被拒绝并计 droppedNormal。
    EXPECT_TRUE(logger.log(LogLevel::Error, "q", "keep-error"));
    EXPECT_TRUE(logger.log(LogLevel::Critical, "q", "keep-critical"));
    EXPECT_EQ(logger.queuedCount(), 2u);

    EXPECT_FALSE(logger.log(LogLevel::Info, "q", "normal-rejected"));
    EXPECT_EQ(logger.counters().droppedNormal, 1u);
    EXPECT_EQ(logger.queuedCount(), 2u);
    // 受保护记录在队列满时同样 RejectNewest。
    EXPECT_FALSE(logger.log(LogLevel::Critical, "q", "critical-rejected"));
    EXPECT_EQ(logger.counters().droppedCritical, 1u);

    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    cv.notify_all();
    EXPECT_TRUE(logger.stop());
    reader.join();

    const auto counters = logger.counters();
    EXPECT_EQ(counters.enqueued, 3u);  // big + keep-error + keep-critical
    EXPECT_EQ(counters.written, 3u);
    EXPECT_EQ(counters.droppedNormal, 1u);
    EXPECT_EQ(counters.droppedCritical, 1u);
    EXPECT_NE(captured.find(R"J("message":"keep-error")J"), std::string::npos);
    EXPECT_NE(captured.find(R"J("message":"keep-critical")J"), std::string::npos);
    EXPECT_EQ(captured.find("normal-rejected"), std::string::npos);
    EXPECT_EQ(captured.find("critical-rejected"), std::string::npos);
    EXPECT_EQ(splitLines(captured).size(), 3u);
}

}  // namespace

TEST(LoggerTest, RuntimeWriteFailureIsCountedAndReported) {
    // /dev/full：open 成功，但 flush 时 ENOSPC。writeErrors/flush/healthStatus 必须如实反映失败，
    // 不能因为 std::ofstream 缓冲写入曾成功而计为 written。
    ASSERT_TRUE(std::filesystem::exists("/dev/full")) << "/dev/full unavailable";
    Logger::Config config;
    config.directory = "/dev";
    config.fileName = "full";
    config.queueCapacity = 16;
    config.console = false;
    config.minLevel = LogLevel::Info;
    config.flushTimeout = milliseconds(1000);
    Logger logger(config);
    const Status started = logger.start();
    ASSERT_TRUE(started.isOk()) << started.message();
    EXPECT_TRUE(logger.log(LogLevel::Info, "fault", "write-to-full"));
    EXPECT_FALSE(logger.flush(milliseconds(1000))) << "flush must fail when the underlying device rejects writes";
    const LoggerCounters counters = logger.counters();
    EXPECT_GE(counters.writeErrors, 1u);
    EXPECT_EQ(counters.written, 0u);
    const Status health = logger.healthStatus();
    EXPECT_FALSE(health.isOk());
    EXPECT_NE(health.message().find("writeErrors"), std::string::npos) << health.message();
    logger.stop();
}

TEST(LoggerTest, FifoClosedReaderIsCountedAsWriteFailure) {
    // 故障注入（FIFO 关闭读端）：先有读端时正常落盘；读端关闭后写端 EPIPE 必须计 writeErrors、
    // flush 失败、healthStatus 报错，且 stop() 能退出（不因 SIGPIPE 杀进程/卡死）。
    // RAII 恢复 SIGPIPE 处理器：即使 ASSERT_* 提前返回也不会污染后续用例（R8-03）。
    struct SigpipeIgnoreGuard {
        using Handler = void (*)(int);
        Handler previous;
        SigpipeIgnoreGuard() : previous(std::signal(SIGPIPE, SIG_IGN)) {}
        ~SigpipeIgnoreGuard() { std::signal(SIGPIPE, previous); }
        SigpipeIgnoreGuard(const SigpipeIgnoreGuard&) = delete;
        SigpipeIgnoreGuard& operator=(const SigpipeIgnoreGuard&) = delete;
    } sigpipeGuard;
    TempDir directory;
    const std::filesystem::path fifoPath = directory.path() / "fifo.log";
    ASSERT_EQ(::mkfifo(fifoPath.c_str(), 0600), 0) << std::strerror(errno);
    const int readFd = ::open(fifoPath.c_str(), O_RDONLY | O_NONBLOCK);
    ASSERT_GE(readFd, 0) << std::strerror(errno);

    Logger::Config config;
    config.directory = directory.path().string();
    config.fileName = "fifo.log";
    config.queueCapacity = 16;
    config.console = false;
    config.minLevel = LogLevel::Info;
    config.flushTimeout = milliseconds(1000);
    Logger logger(config);
    const Status started = logger.start();
    ASSERT_TRUE(started.isOk()) << started.message();

    EXPECT_TRUE(logger.log(LogLevel::Info, "fifo", "before-close"));
    EXPECT_TRUE(logger.flush(milliseconds(1000))) << "write to FIFO with open reader should succeed";
    auto counters = logger.counters();
    EXPECT_EQ(counters.written, 1u);
    EXPECT_EQ(counters.writeErrors, 0u);

    ASSERT_EQ(::close(readFd), 0);
    EXPECT_TRUE(logger.log(LogLevel::Info, "fifo", "after-close"));
    EXPECT_FALSE(logger.flush(milliseconds(1000))) << "flush must fail after the FIFO reader is closed";
    counters = logger.counters();
    EXPECT_GE(counters.writeErrors, 1u);
    EXPECT_EQ(counters.written, 1u);
    const Status health = logger.healthStatus();
    EXPECT_FALSE(health.isOk());
    EXPECT_NE(health.message().find("writeErrors"), std::string::npos) << health.message();
    logger.stop();
}

}  // namespace boomBirds
