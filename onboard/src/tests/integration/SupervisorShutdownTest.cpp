#include <gtest/gtest.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "application/ProcessSupervisor.hpp"
#include "config/ProjectConfig.hpp"

namespace {

using boomBirds::Duration;
using boomBirds::app::SupervisorConfig;
using boomBirds::app::applyConfiguredShutdownTimeout;
using boomBirds::app::effectiveSupervisorTimeouts;
using boomBirds::app::kDefaultGraceTimeout;
using boomBirds::app::kDefaultKillTimeout;
using boomBirds::app::runSupervisor;
using boomBirds::config::ApplicationMode;

Duration ms(long long value) {
    return std::chrono::duration_cast<Duration>(std::chrono::milliseconds{value});
}

struct CapturedRun {
    int exitCode{1};
    std::string out;
    std::string err;
};

template <typename Function>
CapturedRun runCaptured(Function&& function) {
    std::ostringstream out;
    std::ostringstream err;
    std::streambuf* oldOut = std::cout.rdbuf(out.rdbuf());
    std::streambuf* oldErr = std::cerr.rdbuf(err.rdbuf());
    int exitCode = 1;
    try {
        exitCode = function();
    } catch (...) {
        std::cout.rdbuf(oldOut);
        std::cerr.rdbuf(oldErr);
        throw;
    }
    std::cout.rdbuf(oldOut);
    std::cerr.rdbuf(oldErr);
    return CapturedRun{exitCode, out.str(), err.str()};
}

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

class TempDir {
public:
    explicit TempDir(const std::string& tag) {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("bb_sup_shutdown_" + std::to_string(static_cast<long long>(::getpid())) + "_" + tag + "_" +
                 std::to_string(counter++));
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

    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

void writeText(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << content;
}

void writeScript(const std::filesystem::path& path, const std::string& body) {
    writeText(path, "#!/bin/sh\n" + body);
    std::error_code ec;
    std::filesystem::permissions(path, std::filesystem::perms::owner_all | std::filesystem::perms::group_read |
                                           std::filesystem::perms::group_exec | std::filesystem::perms::others_read |
                                           std::filesystem::perms::others_exec,
                                 std::filesystem::perm_options::replace, ec);
    ASSERT_FALSE(ec) << ec.message();
}

std::string replaceRequired(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        throw std::runtime_error("test fixture replacement pattern not found: " + from);
    }
    text.replace(position, from.size(), to);
    return text;
}

/// 基于仓库 simulation.yaml 生成临时配置：相对标定/任务路径改为绝对路径，可替换/省略 shutdown_timeout_ms。
std::filesystem::path writeSimulationConfig(const TempDir& directory, const std::string& name,
                                            const std::string& shutdownTimeoutValue,
                                            bool omitShutdownTimeout = false) {
    std::string text = readText(onboardRoot() / "config/runtime/simulation.yaml");
    text = replaceRequired(std::move(text), "calibration_file: ../calibration/tof_cad_reference.yaml",
                           "calibration_file: " +
                               (onboardRoot() / "config/calibration/tof_cad_reference.yaml").string());
    text = replaceRequired(std::move(text), "mission_file: ../missions/hover.yaml",
                           "mission_file: " + (onboardRoot() / "config/missions/hover.yaml").string());
    if (omitShutdownTimeout) {
        text = replaceRequired(std::move(text), "    shutdown_timeout_ms: 3000\n", "");
    } else {
        text = replaceRequired(std::move(text), "    shutdown_timeout_ms: 3000",
                               "    shutdown_timeout_ms: " + shutdownTimeoutValue);
    }
    const std::filesystem::path path = directory.path() / name;
    writeText(path, text);
    return path;
}

void expectContains(const std::string& text, const std::string& needle) {
    EXPECT_NE(text.find(needle), std::string::npos) << "missing: " << needle << "\n---\n" << text;
}

long long parseFirstInteger(const std::string& text) {
    const char* begin = text.c_str();
    char* end = nullptr;
    const long long value = std::strtoll(begin, &end, 10);
    return end == begin ? -1 : value;
}

long long readPid(const std::filesystem::path& file) { return parseFirstInteger(readText(file)); }

bool processGone(long long pid) {
    if (pid <= 0) {
        return false;
    }
    return ::kill(static_cast<pid_t>(pid), 0) != 0 && errno == ESRCH;
}

bool waitForFile(const std::filesystem::path& path, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (std::filesystem::exists(path)) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return std::filesystem::exists(path);
}

double elapsedMilliseconds(std::chrono::steady_clock::time_point start,
                           std::chrono::steady_clock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

struct SignalRunResult {
    CapturedRun run;
    bool raised{false};
    double elapsedFromRaiseMs{0.0};
    double totalElapsedMs{0.0};
};

/// 等所有子进程 marker 就绪后由独立线程向本进程 raise(SIGTERM)（与 ApplicationSmokeTest 相同手法）。
/// marker 超时也会 raise 以解除 supervisor 等待，避免测试挂死；raised=false 使断言失败并给出上下文。
SignalRunResult runWithSigterm(SupervisorConfig config,
                               const std::vector<std::filesystem::path>& startedMarkers) {
    SignalRunResult result;
    const auto start = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point raisedAt{};
    bool raised = false;
    std::thread signalThread([&] {
        bool allStarted = true;
        for (const auto& marker : startedMarkers) {
            allStarted = waitForFile(marker, std::chrono::milliseconds(5000)) && allStarted;
        }
        raisedAt = std::chrono::steady_clock::now();
        raised = allStarted && (::raise(SIGTERM) == 0);
        if (!allStarted) {
            ::raise(SIGTERM);
        }
    });
    result.run = runCaptured([&] { return runSupervisor(config); });
    const auto finishedAt = std::chrono::steady_clock::now();
    signalThread.join();
    result.raised = raised;
    result.totalElapsedMs = elapsedMilliseconds(start, finishedAt);
    result.elapsedFromRaiseMs = elapsedMilliseconds(raisedAt, finishedAt);
    return result;
}

}  // namespace

// ---------------------------------------------------------------------------
// 配置读取（F-12 shutdown_timeout_ms 消费者）
// ---------------------------------------------------------------------------

TEST(SupervisorShutdownTest, ConfiguredShutdownTimeoutIsUsedAsGrace) {
    TempDir directory("config_valid");
    const auto configPath = writeSimulationConfig(directory, "sim_300.yaml", "300");

    SupervisorConfig config;
    config.mode = ApplicationMode::Simulation;
    config.programName = "test_sup";
    const auto arguments = std::vector<std::string>{"--config", configPath.string()};
    bool applied = false;
    const CapturedRun run = runCaptured([&] {
        applied = applyConfiguredShutdownTimeout(config, arguments);
        return applied ? 0 : 1;
    });
    ASSERT_TRUE(applied) << run.err;
    EXPECT_EQ(run.exitCode, 0);
    EXPECT_EQ(config.graceTimeout.count(), ms(300).count());
    EXPECT_EQ(config.killTimeout.count(), ms(2000).count());
    EXPECT_EQ(run.err.find("fallback"), std::string::npos) << run.err;

    // --config=value 形式同样生效。
    SupervisorConfig inlineConfig;
    inlineConfig.mode = ApplicationMode::Simulation;
    inlineConfig.programName = "test_sup";
    const auto inlineArguments = std::vector<std::string>{"--config=" + configPath.string()};
    EXPECT_TRUE(applyConfiguredShutdownTimeout(inlineConfig, inlineArguments));
    EXPECT_EQ(inlineConfig.graceTimeout.count(), ms(300).count());

    // 仓库默认 runtime 配置中的 shutdown_timeout_ms=3000 被读取，而不是沿用硬编码 5 s。
    SupervisorConfig defaultConfig;
    defaultConfig.mode = ApplicationMode::Simulation;
    defaultConfig.programName = "test_sup";
    const auto defaultConfigPath = onboardRoot() / "config/runtime/simulation.yaml";
    EXPECT_TRUE(applyConfiguredShutdownTimeout(defaultConfig, {"--config", defaultConfigPath.string()}));
    EXPECT_EQ(defaultConfig.graceTimeout.count(), ms(3000).count());

    // 未读取配置时保持 F-06 修复前的 5 s 宽限 / 2 s SIGKILL 等待。
    EXPECT_EQ(SupervisorConfig{}.graceTimeout.count(), ms(5000).count());
    EXPECT_EQ(SupervisorConfig{}.killTimeout.count(), ms(2000).count());
    EXPECT_EQ(kDefaultGraceTimeout.count(), ms(5000).count());
    EXPECT_EQ(kDefaultKillTimeout.count(), ms(2000).count());
}

TEST(SupervisorShutdownTest, MissingOrInvalidConfigFallsBackToSafeDefaultGrace) {
    TempDir directory("config_fallback");
    const auto zeroPath = writeSimulationConfig(directory, "sim_zero.yaml", "0");
    const auto negativePath = writeSimulationConfig(directory, "sim_negative.yaml", "-250");
    const auto textPath = writeSimulationConfig(directory, "sim_text.yaml", "not_a_number");
    const auto omittedPath = writeSimulationConfig(directory, "sim_omitted.yaml", "", true);
    const auto validPath = writeSimulationConfig(directory, "sim_valid.yaml", "300");
    const auto malformedPath = directory.path() / "malformed.yaml";
    writeText(malformedPath, "schema: 1\nmode: simulation\nalgorithm: [unterminated\n");

    const auto expectFallback = [&](const std::string& label, ApplicationMode mode,
                                    const std::vector<std::string>& arguments) {
        SupervisorConfig config;
        config.mode = mode;
        config.programName = "test_sup";
        bool applied = true;
        const CapturedRun run = runCaptured([&] {
            applied = applyConfiguredShutdownTimeout(config, arguments);
            return applied ? 0 : 1;
        });
        EXPECT_FALSE(applied) << label;
        EXPECT_EQ(config.graceTimeout.count(), ms(5000).count()) << label;
        EXPECT_EQ(config.killTimeout.count(), ms(2000).count()) << label;
        EXPECT_NE(run.err.find("shutdown timeout fallback"), std::string::npos) << label << "\n" << run.err;
        EXPECT_NE(run.err.find("grace=5000 ms"), std::string::npos) << label << "\n" << run.err;
    };

    expectFallback("missing --config", ApplicationMode::Simulation, {});
    expectFallback("missing --config value", ApplicationMode::Simulation, {"--config"});
    expectFallback("nonexistent config file", ApplicationMode::Simulation,
                   {"--config", (directory.path() / "no_such_config.yaml").string()});
    expectFallback("shutdown_timeout_ms=0", ApplicationMode::Simulation, {"--config", zeroPath.string()});
    expectFallback("shutdown_timeout_ms=-250", ApplicationMode::Simulation, {"--config", negativePath.string()});
    expectFallback("shutdown_timeout_ms=not_a_number", ApplicationMode::Simulation,
                   {"--config", textPath.string()});
    expectFallback("missing shutdown_timeout_ms key", ApplicationMode::Simulation, {"--config", omittedPath.string()});
    expectFallback("malformed YAML", ApplicationMode::Simulation, {"--config", malformedPath.string()});
    expectFallback("config mode mismatch", ApplicationMode::Onboard, {"--config", validPath.string()});
}

// ---------------------------------------------------------------------------
// supervisor 有界关停：配置宽限 → SIGKILL 升级 → waitpid 回收
// ---------------------------------------------------------------------------

TEST(SupervisorShutdownTest, IgnoredSigtermIsKilledAfterConfiguredGraceAndReaped) {
    TempDir directory("sigkill_escalation");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    // 子进程记录并忽略 SIGTERM（trap 只写 marker 不退出），因此必须靠 SIGKILL 结束。
    writeScript(directory.path() / "bb_core_sim",
                "echo $$ > '" + (markers / "core.pid").string() + "'\n" +
                    "trap 'echo term >> \"" + (markers / "core.term").string() + "\"' TERM INT\n" +
                    "echo started > '" + (markers / "core.started").string() + "'\n" +
                    "while :; do :; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Simulation;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/unused.yaml"};
    config.launchVision = false;
    config.graceTimeout = ms(300);
    config.killTimeout = ms(750);

    const SignalRunResult result = runWithSigterm(config, {markers / "core.started"});
    ASSERT_TRUE(result.raised) << result.run.err;
    EXPECT_EQ(result.run.exitCode, 128 + SIGKILL) << result.run.err;
    EXPECT_GE(result.elapsedFromRaiseMs, 300.0) << "SIGKILL must wait for the configured grace";
    EXPECT_LT(result.elapsedFromRaiseMs, 5000.0) << "graceful+killed shutdown must be bounded";
    EXPECT_LT(result.totalElapsedMs, 5000.0);
    expectContains(result.run.err, "shutdown policy: grace=300 ms, kill=750 ms");
    expectContains(result.run.err, "received SIGTERM; forwarding to children");
    expectContains(result.run.err, "graceful stop timed out; sending SIGKILL to remaining children");
    EXPECT_TRUE(std::filesystem::exists(markers / "core.term")) << "SIGTERM was not forwarded before SIGKILL";
    EXPECT_TRUE(processGone(readPid(markers / "core.pid"))) << "SIGKILLed child was not reaped";
}

TEST(SupervisorShutdownTest, NormalChildrenExitQuicklyWithinConfiguredGrace) {
    TempDir directory("graceful_exit");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "echo $$ > '" + (markers / "core.pid").string() + "'\n" +
                    "trap 'echo core.term > \"" + (markers / "core.term").string() + "\"; exit 0' TERM INT\n" +
                    "echo started > '" + (markers / "core.started").string() + "'\n" +
                    "while :; do sleep 0.02; done\n");
    writeScript(directory.path() / "bb_vision",
                "echo $$ > '" + (markers / "vision.pid").string() + "'\n" +
                    "trap 'echo vision.term > \"" + (markers / "vision.term").string() + "\"; exit 0' TERM INT\n" +
                    "echo started > '" + (markers / "vision.started").string() + "'\n" +
                    "while :; do sleep 0.02; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/unused.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/unused.yaml"};
    config.graceTimeout = ms(3000);

    const SignalRunResult result =
        runWithSigterm(config, {markers / "core.started", markers / "vision.started"});
    ASSERT_TRUE(result.raised) << result.run.err;
    EXPECT_EQ(result.run.exitCode, 0) << result.run.err;
    EXPECT_LT(result.elapsedFromRaiseMs, 2500.0) << "children honoring SIGTERM must not wait the 3000 ms grace";
    EXPECT_LT(result.totalElapsedMs, 5000.0);
    expectContains(result.run.err, "shutdown policy: grace=3000 ms, kill=2000 ms");
    expectContains(result.run.err, "received SIGTERM; forwarding to children");
    EXPECT_EQ(result.run.err.find("graceful stop timed out"), std::string::npos) << result.run.err;
    EXPECT_TRUE(std::filesystem::exists(markers / "core.term"));
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.term"));
    EXPECT_TRUE(processGone(readPid(markers / "core.pid")));
    EXPECT_TRUE(processGone(readPid(markers / "vision.pid")));
}

TEST(SupervisorShutdownTest, VisionAbnormalExitStopsCoreAndReturnsVisionCode) {
    TempDir directory("vision_failure");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "echo $$ > '" + (markers / "core.pid").string() + "'\n" +
                    "trap 'echo core.term > \"" + (markers / "core.term").string() + "\"; exit 0' TERM INT\n" +
                    "echo started > '" + (markers / "core.started").string() + "'\n" +
                    "while :; do sleep 0.02; done\n");
    writeScript(directory.path() / "bb_vision",
                "echo $$ > '" + (markers / "vision.pid").string() + "'\n" +
                    "echo started > '" + (markers / "vision.started").string() + "'\n" +
                    "sleep 0.2\nexit 7\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/unused.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/unused.yaml"};
    config.graceTimeout = ms(3000);

    const auto start = std::chrono::steady_clock::now();
    const CapturedRun run = runCaptured([&] { return runSupervisor(config); });
    const double totalMs = elapsedMilliseconds(start, std::chrono::steady_clock::now());
    EXPECT_EQ(run.exitCode, 7) << run.err;
    EXPECT_LT(totalMs, 5000.0);
    expectContains(run.err, "bb_vision terminated unexpectedly");
    expectContains(run.err, "stopping bb_core");
    EXPECT_TRUE(std::filesystem::exists(markers / "core.term")) << "core must be stopped when vision fails";
    EXPECT_TRUE(processGone(readPid(markers / "core.pid")));
    EXPECT_TRUE(processGone(readPid(markers / "vision.pid")));
}

TEST(SupervisorShutdownTest, CoreAbnormalExitStopsVisionAndReturnsCoreCode) {
    TempDir directory("core_failure");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "echo $$ > '" + (markers / "core.pid").string() + "'\n" +
                    "echo started > '" + (markers / "core.started").string() + "'\n" +
                    "sleep 0.2\nexit 5\n");
    writeScript(directory.path() / "bb_vision",
                "echo $$ > '" + (markers / "vision.pid").string() + "'\n" +
                    "trap 'echo vision.term > \"" + (markers / "vision.term").string() + "\"; exit 0' TERM INT\n" +
                    "echo started > '" + (markers / "vision.started").string() + "'\n" +
                    "while :; do sleep 0.02; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/unused.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/unused.yaml"};

    const auto start = std::chrono::steady_clock::now();
    const CapturedRun run = runCaptured([&] { return runSupervisor(config); });
    const double totalMs = elapsedMilliseconds(start, std::chrono::steady_clock::now());
    EXPECT_EQ(run.exitCode, 5) << run.err;
    EXPECT_LT(totalMs, 5000.0);
    expectContains(run.err, "bb_core exited (exit code 5); stopping bb_vision");
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.term")) << "vision must be stopped when core exits";
    EXPECT_TRUE(processGone(readPid(markers / "core.pid")));
    EXPECT_TRUE(processGone(readPid(markers / "vision.pid")));
}

TEST(SupervisorShutdownTest, NonPositiveSupervisorTimeoutsFallBackToDefaults) {
    TempDir directory("invalid_timeouts");
    writeScript(directory.path() / "bb_core_sim", "exit 0\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Simulation;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/unused.yaml"};
    config.launchVision = false;
    config.graceTimeout = ms(0);
    config.killTimeout = ms(-5);

    const auto effective = effectiveSupervisorTimeouts(config);
    EXPECT_EQ(effective.graceTimeout.count(), ms(5000).count());
    EXPECT_EQ(effective.killTimeout.count(), ms(2000).count());

    const CapturedRun run = runCaptured([&] { return runSupervisor(config); });
    EXPECT_EQ(run.exitCode, 0) << run.err;
    expectContains(run.err,
                   "invalid supervisor timeout configuration; using defaults: grace=5000 ms, kill=2000 ms");
    expectContains(run.err, "shutdown policy: grace=5000 ms, kill=2000 ms");

    // 显式合法值（非默认）原样生效并记录到日志。
    SupervisorConfig custom;
    custom.graceTimeout = ms(300);
    custom.killTimeout = ms(750);
    const auto customEffective = effectiveSupervisorTimeouts(custom);
    EXPECT_EQ(customEffective.graceTimeout.count(), ms(300).count());
    EXPECT_EQ(customEffective.killTimeout.count(), ms(750).count());
}
