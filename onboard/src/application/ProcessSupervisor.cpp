#include "application/ProcessSupervisor.hpp"

#include "common/types/Time.hpp"
#include "config/ConfigLoader.hpp"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace boomBirds::app {
namespace {

// 信号处理函数可能由任意线程接收（test/内核投递），因此用无锁原子而不是 volatile sig_atomic_t：
// compare_exchange 保证首个信号获胜且写读在 TSan 下是良定义的；std::atomic<int> 在 x86_64 无锁。
static_assert(std::atomic<int>::is_always_lock_free, "signal flag must be lock-free");
std::atomic<int> gForwardedSignal{0};

void handleTerminationSignal(int signalNumber) {
    int expected = 0;
    (void)gForwardedSignal.compare_exchange_strong(expected, signalNumber, std::memory_order_relaxed);
}

long long durationMilliseconds(Duration duration) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
}

bool isExecutableFile(const std::string& path) {
    struct stat info {};
    if (::stat(path.c_str(), &info) != 0) {
        return false;
    }
    if (!S_ISREG(info.st_mode)) {
        return false;
    }
    return ::access(path.c_str(), X_OK) == 0;
}

int exitCodeFromWaitStatus(int status) {
    if (WIFEXITED(status)) {
        return WEXITSTATUS(status);
    }
    if (WIFSIGNALED(status)) {
        return 128 + WTERMSIG(status);
    }
    return 1;
}

std::string describeWaitStatus(int status) {
    if (WIFEXITED(status)) {
        return "exit code " + std::to_string(WEXITSTATUS(status));
    }
    if (WIFSIGNALED(status)) {
        return "signal " + std::to_string(WTERMSIG(status));
    }
    return "unknown status";
}

void logLine(const SupervisorConfig& config, const std::string& message) {
    // Use std::cerr (not C stdio) so callers/tests that redirect std::cerr catch supervisor diagnostics.
    std::cerr << "[" << config.programName << "] " << message << "\n";
    std::cerr.flush();
}

void installDefaultSignalDisposition() {
    struct sigaction action {};
    action.sa_handler = SIG_DFL;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
}

/// fork + execv（不经过 shell）。子进程继承阻塞信号掩码，exec 前恢复默认处理并解除阻塞。
pid_t spawnChild(const std::string& path, const std::vector<std::string>& arguments) {
    std::vector<std::string> storage;
    storage.reserve(arguments.size() + 1);
    storage.push_back(path);
    for (const auto& argument : arguments) {
        storage.push_back(argument);
    }
    std::vector<char*> argv;
    argv.reserve(storage.size() + 1);
    for (auto& argument : storage) {
        argv.push_back(argument.data());
    }
    argv.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid != 0) {
        return pid;
    }
    installDefaultSignalDisposition();
    sigset_t empty;
    sigemptyset(&empty);
    ::sigprocmask(SIG_SETMASK, &empty, nullptr);
    ::execv(path.c_str(), argv.data());
    const std::string failure = "execv('" + path + "') failed: " + std::strerror(errno) + "\n";
    const auto ignored = ::write(STDERR_FILENO, failure.data(), failure.size());
    (void)ignored;
    ::_exit(127);
}

void sleepBriefly() {
    struct timespec request {};
    request.tv_sec = 0;
    request.tv_nsec = 20LL * 1000LL * 1000LL;
    ::nanosleep(&request, nullptr);
}

}  // namespace

std::string selfExecutableDirectory() {
    char buffer[4096];
    const ssize_t length = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if (length <= 0) {
        return {};
    }
    buffer[length] = '\0';
    return std::filesystem::path(buffer).parent_path().string();
}

std::optional<std::string> findOptionValue(const std::vector<std::string>& arguments,
                                           const std::string& option) {
    for (std::size_t index = 0; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        if (argument == option) {
            if (index + 1 >= arguments.size()) {
                return std::nullopt;
            }
            const std::string& value = arguments[index + 1];
            if (value.rfind("--", 0) == 0) {
                return std::nullopt;
            }
            return value;
        }
        if (argument.rfind(option + "=", 0) == 0) {
            return argument.substr(option.size() + 1);
        }
    }
    return std::nullopt;
}

SupervisorTimeouts effectiveSupervisorTimeouts(const SupervisorConfig& config) {
    SupervisorTimeouts timeouts;
    timeouts.graceTimeout = config.graceTimeout > ZERO_DURATION ? config.graceTimeout : kDefaultGraceTimeout;
    timeouts.killTimeout = config.killTimeout > ZERO_DURATION ? config.killTimeout : kDefaultKillTimeout;
    return timeouts;
}

bool applyConfiguredShutdownTimeout(SupervisorConfig& config, const std::vector<std::string>& arguments) {
    const SupervisorTimeouts effective = effectiveSupervisorTimeouts(config);
    const auto fallback = [&](const std::string& reason) {
        logLine(config, "shutdown timeout fallback (" + reason + "); effective grace=" +
                            std::to_string(durationMilliseconds(effective.graceTimeout)) + " ms");
        return false;
    };
    const std::optional<std::string> configPath = findOptionValue(arguments, "--config");
    if (!configPath.has_value() || configPath->empty()) {
        return fallback("--config not provided");
    }
    try {
        // 复用 ConfigLoader 的校验语义（含 shutdown_timeout_ms 范围与 mode 匹配），但只消费超时字段；
        // 不向子进程传回任何父进程解析结果，子进程继续独立加载配置并执行授权/安全门控。
        const auto mission = findOptionValue(arguments, "--mission");
        const auto loaded = config::loadApplicationConfig(*configPath, config.mode, mission.value_or(""));
        const Duration configured = loaded.algorithm.timing.shutdownTimeout;
        if (configured <= ZERO_DURATION) {
            return fallback("algorithm.timing.shutdown_timeout_ms is not positive");
        }
        config.graceTimeout = configured;
        return true;
    } catch (const std::exception& error) {
        return fallback("cannot read algorithm.timing.shutdown_timeout_ms: " + std::string(error.what()));
    } catch (...) {
        return fallback("cannot read algorithm.timing.shutdown_timeout_ms: unknown error");
    }
}

int runSupervisor(const SupervisorConfig& config) {
    if (config.executableDirectory.empty()) {
        logLine(config, "error: cannot resolve own executable directory via /proc/self/exe");
        return 2;
    }
    const std::filesystem::path directory(config.executableDirectory);
    // 目标级真值隔离：simulation 由内部 helper bb_core_sim（链接 bb_sim_app/bb_sim_core）承载；
    // onboard/replay 使用 bb_core（不含仿真/评价代码）。对外入口仍为 bb_onboard/bb_simulation/bb_replay。
    const std::string coreName =
        config.mode == config::ApplicationMode::Simulation ? "bb_core_sim" : "bb_core";
    const std::string corePath = (directory / coreName).string();
    const std::string visionPath = (directory / "bb_vision").string();
    if (!isExecutableFile(corePath)) {
        logLine(config, "error: sibling executable " + coreName + " not found or not executable at '" + corePath +
                            "'; build the full target set (e.g. cmake --build <build> --target " + coreName + ")");
        return 2;
    }
    if (config.launchVision && !isExecutableFile(visionPath)) {
        logLine(config, "error: sibling executable bb_vision not found or not executable at '" + visionPath +
                            "'; bb_onboard requires bb_vision (rebuild with -DBB_BUILD_VISION=ON)");
        return 2;
    }

    const SupervisorTimeouts timeouts = effectiveSupervisorTimeouts(config);
    if (config.graceTimeout != timeouts.graceTimeout || config.killTimeout != timeouts.killTimeout) {
        logLine(config, "invalid supervisor timeout configuration; using defaults: grace=" +
                            std::to_string(durationMilliseconds(timeouts.graceTimeout)) + " ms, kill=" +
                            std::to_string(durationMilliseconds(timeouts.killTimeout)) + " ms");
    }
    logLine(config, "shutdown policy: grace=" + std::to_string(durationMilliseconds(timeouts.graceTimeout)) +
                        " ms, kill=" + std::to_string(durationMilliseconds(timeouts.killTimeout)) + " ms");

    std::vector<std::string> coreArguments = config.coreArguments;
    coreArguments.push_back("--mode");
    coreArguments.push_back(config::toString(config.mode));

    // 阻塞终止信号，避免 fork/exec 窗口内丢失信号；子进程 exec 前恢复默认处理并解除阻塞。
    sigset_t blocked;
    sigset_t previousMask;
    sigemptyset(&blocked);
    sigaddset(&blocked, SIGINT);
    sigaddset(&blocked, SIGTERM);
    ::sigprocmask(SIG_BLOCK, &blocked, &previousMask);

    struct sigaction action {};
    action.sa_handler = handleTerminationSignal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    ::sigaction(SIGINT, &action, nullptr);
    ::sigaction(SIGTERM, &action, nullptr);
    gForwardedSignal.store(0, std::memory_order_relaxed);

    const pid_t corePid = spawnChild(corePath, coreArguments);
    if (corePid < 0) {
        const int error = errno;
        ::sigprocmask(SIG_SETMASK, &previousMask, nullptr);
        logLine(config, "error: fork failed for " + coreName + ": " + std::string(std::strerror(error)));
        return 2;
    }
    logLine(config, "started " + coreName + " pid=" + std::to_string(corePid));

    pid_t visionPid = -1;
    if (config.launchVision) {
        visionPid = spawnChild(visionPath, config.visionArguments);
        if (visionPid < 0) {
            const int error = errno;
            ::kill(corePid, SIGTERM);
            int status = 0;
            while (::waitpid(corePid, &status, 0) < 0 && errno == EINTR) {
            }
            ::sigprocmask(SIG_SETMASK, &previousMask, nullptr);
            logLine(config, "error: fork failed for bb_vision: " + std::string(std::strerror(error)));
            return 2;
        }
        logLine(config, "started bb_vision pid=" + std::to_string(visionPid));
    }
    ::sigprocmask(SIG_SETMASK, &previousMask, nullptr);

    bool coreExited = false;
    bool visionExited = !config.launchVision;
    int coreStatus = 0;
    int visionStatus = 0;
    bool visionFailed = false;
    bool visionExitHandled = false;
    bool stopping = false;
    bool signalForwarded = false;
    int forwardedSignal = 0;
    int escalation = 0;  // 0 无终止请求；1 已发终止信号；2 已发 SIGKILL
    SteadyTime deadline = SteadyTime::now();

    auto reap = [](pid_t pid, int& status, bool& exited) {
        if (exited || pid <= 0) {
            return;
        }
        int raw = 0;
        pid_t result = 0;
        do {
            result = ::waitpid(pid, &raw, WNOHANG);
        } while (result < 0 && errno == EINTR);
        if (result == pid) {
            exited = true;
            status = raw;
        } else if (result < 0 && errno == ECHILD) {
            exited = true;
            status = 0;
        }
    };

    auto requestStop = [&](int signalNumber, int level) {
        if (!coreExited) {
            ::kill(corePid, signalNumber);
        }
        if (!visionExited && visionPid > 0) {
            ::kill(visionPid, signalNumber);
        }
        escalation = level;
        deadline = SteadyTime::now() + (level == 1 ? timeouts.graceTimeout : timeouts.killTimeout);
    };

    while (!(coreExited && visionExited)) {
        const SteadyTime now = SteadyTime::now();

        const int pendingSignal = gForwardedSignal.load(std::memory_order_relaxed);
        if (pendingSignal != 0 && !signalForwarded) {
            forwardedSignal = pendingSignal;
            signalForwarded = true;
            logLine(config, std::string("received ") + (forwardedSignal == SIGINT ? "SIGINT" : "SIGTERM") +
                                "; forwarding to children");
            if (!stopping) {
                stopping = true;
            }
            requestStop(forwardedSignal, 1);
        }

        // Reap children (WNOHANG) before evaluating exit actions.
        reap(corePid, coreStatus, coreExited);
        if (!coreExited && stopping && escalation == 0) {
            // no-op: stopping always carries an escalation level
        }
        if (coreExited && !visionExited && visionPid > 0 && !stopping) {
            stopping = true;
            logLine(config, coreName + " exited (" + describeWaitStatus(coreStatus) + "); stopping bb_vision");
            requestStop(SIGTERM, 1);
        }

        reap(visionPid, visionStatus, visionExited);
        if (config.launchVision && visionExited && !coreExited && !stopping && !visionExitHandled) {
            visionExitHandled = true;
            const int code = exitCodeFromWaitStatus(visionStatus);
            if (WIFEXITED(visionStatus) && WEXITSTATUS(visionStatus) == 0) {
                logLine(config, "bb_vision exited cleanly (code 0, e.g. cameras disabled); continuing to wait for " + coreName);
            } else {
                visionFailed = true;
                stopping = true;
                logLine(config, "bb_vision terminated unexpectedly (" + describeWaitStatus(visionStatus) +
                                    "); stopping " + coreName);
                requestStop(SIGTERM, 1);
            }
            (void)code;
        }

        if (stopping && !(coreExited && visionExited) && now >= deadline) {
            if (escalation == 1) {
                logLine(config, "graceful stop timed out; sending SIGKILL to remaining children (grace=" +
                                    std::to_string(durationMilliseconds(timeouts.graceTimeout)) + " ms)");
                requestStop(SIGKILL, 2);
            } else if (escalation == 2) {
                // SIGKILL should terminate promptly; keep waiting so waitpid reaps every child.
                deadline = SteadyTime::now() + timeouts.killTimeout;
            }
        }

        if (!(coreExited && visionExited)) {
            sleepBriefly();
        }
    }

    const int coreCode = exitCodeFromWaitStatus(coreStatus);
    const int visionCode = exitCodeFromWaitStatus(visionStatus);
    std::string summary = "finished: " + coreName + " " + describeWaitStatus(coreStatus);
    if (config.launchVision) {
        summary += ", bb_vision " + describeWaitStatus(visionStatus);
    }
    logLine(config, summary);

    if (signalForwarded && forwardedSignal != 0) {
        // 收到终止信号时优先返回子进程自身的退出码（正常优雅退出为 0；被信号杀死为 128+signal）。
        if (coreExited) {
            return coreCode;
        }
    }
    if (coreExited && coreCode != 0) {
        return coreCode;
    }
    if (visionFailed) {
        return visionCode != 0 ? visionCode : 1;
    }
    if (!coreExited) {
        return 1;
    }
    return coreCode;
}

}  // namespace boomBirds::app
