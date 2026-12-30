#include "application/OnboardDriver.hpp"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "config/ConfigLoader.hpp"
#include "config/ProjectConfig.hpp"
#include "flight/FlightTypes.hpp"
#include "hal/sitl/SihGuard.hpp"
#include "hal/sitl/SitlEnvironment.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionTypes.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/RealClock.hpp"
#include "runtime/clock/SimulationClock.hpp"

#if BB_BUILD_ROS2
#include "hal/common/RecordingCommandSink.hpp"
#include "hal/ros2/Ros2MavrosBridge.hpp"
#include "hal/sitl/TestOnlyMavrosSink.hpp"
#endif

namespace boomBirds::app {
namespace {

#if BB_BUILD_ROS2

std::string environmentLogName(const std::optional<sitl::Environment>& environment) {
    return environment.has_value() ? std::string(sitl::toString(*environment)) : std::string("unset");
}

std::string sihPidLogText(const std::optional<int>& pid) {
    return pid.has_value() ? std::to_string(*pid) : std::string("none");
}

volatile sig_atomic_t gOnboardStopSignal = 0;

void handleOnboardStopSignal(int signalNumber) {
    if (gOnboardStopSignal == 0) {
        gOnboardStopSignal = signalNumber;
    }
}

struct RuntimeHolder {
    std::atomic<FlightRuntime*> runtime{nullptr};
};

std::string onboardFingerprint(const config::ApplicationConfig& config, const OnboardEntryContext& entry,
                               const std::string& sinkName, const std::string& logDirectory,
                               const std::string& logFileName) {
    std::ostringstream out;
    out << "mode=onboard" << entry.platform
        << " odometry_topic=" << config.sensor.odometry.topic
        << " environment=" << environmentLogName(entry.environment)
        << " test_only=" << (entry.testOnlyOutput ? "true" : "false")
        << " output.authorization=" << config::toString(config.output.authorization)
        << " hardware_verified=" << (config.output.hardwareVerified ? "true" : "false")
        << " allow_real_output=" << (config.allowRealOutput ? "true" : "false")
        << " sink=" << sinkName
        << " sih_pid=" << sihPidLogText(entry.sihPid)
        << " calibration_version=" << (config.sensor.tofMount.calibrationVersion.empty()
                                           ? std::string("unknown")
                                           : config.sensor.tofMount.calibrationVersion)
        << " calibration_provenance=" << (config.sensor.tofMount.provenance.empty()
                                              ? std::string("unknown")
                                              : config.sensor.tofMount.provenance)
        << " calibration_file=" << config.calibrationFile
        << " mission_source=" << static_cast<int>(config.missionSource)
        << " mission_file=" << config.missionFile
        << " mavros_namespace=" << config.mavrosNamespace
        << " config_path=" << config.configPath
        << " log_dir=" << logDirectory
        << " log_file=" << logFileName;
    return out.str();
}

#endif  // BB_BUILD_ROS2

}  // namespace

int prepareOnboardEntry(const CommonOptions& options, const std::filesystem::path& procRoot,
                        OnboardEntryContext& context) {
    context = OnboardEntryContext{};
    if (options.mode != config::ApplicationMode::Onboard) {
        std::cerr << "config error / 配置错误: onboard entry requires --mode onboard\n";
        return 2;
    }
    // 防御性双重校验：--sih-pid/--sih-pid-file 只能与 --environment sih 一起出现（CLI 层已拒绝）。
    if ((options.sihPid.has_value() || options.sihPidFile.has_value()) &&
        (!options.environment.has_value() || *options.environment != sitl::Environment::Sih)) {
        std::cerr << "argument error / 参数错误: --sih-pid/--sih-pid-file is only valid with --environment sih\n";
        return 2;
    }

    config::ApplicationConfig config;
    try {
        config = config::loadApplicationConfig(options.configPath, config::ApplicationMode::Onboard, options.missionPath);
        context.platform = platformFingerprint(config);
    } catch (const std::exception& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    }
    if (config.mode != config::ApplicationMode::Onboard) {
        std::cerr << "config error / 配置错误: onboard driver requires mode=onboard\n";
        return 2;
    }
    if (options.gazeboClock && (config.output.authorization != config::OutputAuthorization::DryRun ||
                                options.allowRealOutput || options.environment)) {
        std::cerr << "--gazebo-clock requires dry_run without a MAVROS output sink\n";
        return 2;
    }
    config.allowRealOutput = options.allowRealOutput;

    if (options.environment.has_value()) {
        const sitl::Environment environment = *options.environment;
        if (environment != sitl::Environment::Sitl && environment != sitl::Environment::Sih) {
            std::cerr << "argument error / 参数错误: --environment only supports sitl|sih\n";
            return 2;
        }
        if (options.allowRealOutput) {
            std::cerr << "argument error / 参数错误: --environment " << sitl::toString(environment)
                      << " cannot be combined with --allow-real-output\n";
            return 2;
        }
        // test-only 授权只由显式 --environment 开启，且只接受默认 dry_run 配置；不得借用 real_hardware。
        if (config.output.authorization != config::OutputAuthorization::DryRun) {
            std::cerr << "authorization error / 授权错误: --environment " << sitl::toString(environment)
                      << " requires config output.authorization=dry_run (got "
                      << config::toString(config.output.authorization)
                      << "); test-only output never extends real_hardware authorization\n";
            return 2;
        }
        if (config.output.hardwareVerified) {
            std::cerr << "authorization error / 授权错误: --environment " << sitl::toString(environment)
                      << " requires output.hardware_verified=false; hardware verification is reserved for "
                         "real_hardware\n";
            return 2;
        }
        if (config.sensor.tofMount.provenance == "measured") {
            std::cerr << "authorization error / 授权错误: --environment " << sitl::toString(environment)
                      << " forbids measured calibration provenance; measured is reserved for real_hardware\n";
            return 2;
        }

        sitl::StartupEnvironmentRequest request;
        request.procRoot = procRoot;
        request.selection.environment = environment;
        request.selection.explicitlySelected = true;
        request.selection.profile = environment == sitl::Environment::Sitl ? sitl::LaunchProfile::Px4Sitl
                                                                               : sitl::LaunchProfile::Px4Sih;
        request.selection.hardwareVerified = false;
        request.selection.allowRealOutput = false;
        request.selection.sitlOrSihProcessDetected = false;
        request.selection.truthSourceRequested = false;  // 真值源不随 --environment 隐式开启。

        std::optional<int> sihPid;
        std::string sihPidSource;
        if (environment == sitl::Environment::Sih) {
            if (options.sihPidFile.has_value()) {
                // launch wrapper 在 exec PX4 前写入真实 PID；文件缺失/为空/非法直接拒绝，不猜测。
                int filePid = 0;
                const Status status = sitl::readSihPidFile(*options.sihPidFile, filePid);
                if (!status.isOk()) {
                    std::cerr << "environment error / 环境错误: " << status.message()
                              << "; refusing to start sih test-only output\n";
                    return 2;
                }
                sihPid = filePid;
                sihPidSource = "pid_file";
            } else if (options.sihPid.has_value()) {
                sihPid = *options.sihPid;
                sihPidSource = "cli";
            }
            // 缺失 PID 时不在此处提前返回，由 evaluateStartupEnvironment 统一返回 sih_pid_required。
            request.sihPid = sihPid;
        }

        // 启动期环境策略：显式环境 + profile 匹配 + hardware_verified/allow_real_output 必须 false；
        // SIH 还要求 PID 有效且 /proc 中该进程确为 PX4 SIH（exe 后缀 + 三项 PX4_SIM_* 环境）。
        const sitl::EnvironmentPolicyResult policy = sitl::evaluateStartupEnvironment(request);
        if (!policy.ok) {
            std::cerr << "environment error / 环境错误: " << policy.reason << "; refusing to start "
                      << sitl::toString(environment) << " test-only output\n";
            return 2;
        }

        // 通过环境策略后才把 authorization 提升为 test-only；再复用 real_hardware 的全部安全门。
        const config::OutputAuthorization authorization =
            environment == sitl::Environment::Sitl ? config::OutputAuthorization::TestOnlySitl
                                                   : config::OutputAuthorization::TestOnlySih;
        config.output.authorization = authorization;
        config.output.hardwareVerified = false;
        config.allowRealOutput = false;
        try {
            config::validateTestOnlyMavrosConfig(config);
        } catch (const std::exception& error) {
            std::cerr << "config error / 配置错误: " << error.what() << "\n";
            return 2;
        }

        context.config = std::move(config);
        context.testOnlyOutput = true;
        context.environment = environment;
        context.sihPid = sihPid;
        context.sihPidSource = std::move(sihPidSource);
        return 0;
    }

    // 未显式 --environment：完全保留原有 legacy 行为（默认 dry_run 不输出；real_hardware 门槛不放宽）。
    const bool realRequested = config.output.authorization == config::OutputAuthorization::RealHardware;
    if (realRequested) {
        if (!config.output.hardwareVerified) {
            std::cerr << "authorization error / 授权错误: output.authorization=real_hardware requires "
                         "output.hardware_verified=true; refusing to start\n";
            return 2;
        }
        if (!options.allowRealOutput) {
            std::cerr << "authorization error / 授权错误: config requests output.authorization=real_hardware but "
                         "--allow-real-output was not provided; refusing to start and refusing to downgrade to "
                         "dry_run (exit 2)\n";
            return 2;
        }
        // 启动期环境预检：real_hardware 必须显式、hardwareVerified+allowRealOutput 同时成立，且 /proc 中不得
        // 存在运行中的 PX4 SITL/SIH 进程（防止把真实输出误写到本地仿真）。
        sitl::StartupEnvironmentRequest request;
        request.procRoot = procRoot;
        request.selection.environment = sitl::Environment::RealHardware;
        request.selection.explicitlySelected = true;
        request.selection.profile = sitl::LaunchProfile::RealHardware;
        request.selection.hardwareVerified = config.output.hardwareVerified;
        request.selection.allowRealOutput = options.allowRealOutput;
        request.selection.sitlOrSihProcessDetected = sitl::detectRunningSimulationProcesses(procRoot).any();
        const sitl::EnvironmentPolicyResult policy = sitl::evaluateStartupEnvironment(request);
        if (!policy.ok) {
            std::cerr << "authorization error / 授权错误: " << policy.reason
                      << "; refusing to start real_hardware output\n";
            return 2;
        }
    } else if (config.output.authorization != config::OutputAuthorization::DryRun) {
        std::cerr << "authorization error / 授权错误: onboard mode requires output.authorization=dry_run or "
                     "real_hardware (got "
                  << config::toString(config.output.authorization) << ")\n";
        return 2;
    }
    if (options.allowRealOutput && !realRequested) {
        std::cerr << "warning / 警告: --allow-real-output was given but config output.authorization="
                  << config::toString(config.output.authorization)
                  << "; real output is NOT enabled and a recording sink is used\n";
    }

    context.config = std::move(config);
    context.realHardwareOutput = realRequested;
    context.environment = realRequested ? std::optional<sitl::Environment>(sitl::Environment::RealHardware)
                                        : std::nullopt;
    return 0;
}

int preflightOnboardEntry(const CommonOptions& options, const std::filesystem::path& procRoot) {
    OnboardEntryContext context;
    return prepareOnboardEntry(options, procRoot, context);
}

int runOnboard(const CommonOptions& options) {
#if !BB_BUILD_ROS2
    (void)options;
    std::cerr << "error / 错误: onboard mode requires a build with BB_BUILD_ROS2=ON (ROS 2 / MAVROS bridge); "
                 "this binary was built without ROS 2 support. Use --mode replay (simulation runs via bb_simulation / "
                 "bb_core_sim), or rebuild with -DBB_BUILD_ROS2=ON (see onboard/application/README.md).\n";
    return 2;
#else
    OnboardEntryContext entry;
    const int preflight = prepareOnboardEntry(options, std::filesystem::path("/proc"), entry);
    if (preflight != 0) {
        return preflight;
    }
    config::ApplicationConfig config = std::move(entry.config);

    if (entry.testOnlyOutput) {
        // 启动即显式标注 test-only：日志/诊断中不得与真实硬件授权混淆。
        std::cout << "TEST-ONLY: environment=" << environmentLogName(entry.environment)
                  << " output.authorization=" << config::toString(config.output.authorization)
                  << " hardware_verified=false allow_real_output=false sih_pid=" << sihPidLogText(entry.sihPid)
                  << " — local SITL/SIH simulation output only; NOT real hardware authorization\n";
    }

    // Mission: config/simulation source; dock is explicitly unavailable and never fabricated.
    MissionDefinition mission;
    bool hasMission = false;
    try {
        mission = loadConfiguredMission(config, hasMission);
    } catch (const std::exception& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    }
    std::string missionError;
    std::unique_ptr<IMissionSource> missionSource =
        createMissionSource(config, mission, hasMission, missionError);
    if (!missionSource) {
        std::cerr << "config error / 配置错误: " << missionError << "\n";
        return 2;
    }
    if (config.missionSource == config::MissionSourceKind::Dock) {
        std::cerr << "warning / 警告: mission_source=dock is unavailable (dock protocol/communication hardware "
                     "not defined); no mission will be started\n";
    }

    ResolvedOutputLayout layout = resolveOutputLayout(options, config);
    layout.logDirectory = layout.logDirectory.empty() ? config.logging.directory : layout.logDirectory;
    config.logging.directory = layout.logDirectory;

    std::shared_ptr<IClock> clock;
    if (options.gazeboClock) {
        clock = std::make_shared<SimulationClock>();
    } else {
        clock = std::make_shared<RealClock>();
    }
    auto holder = std::make_shared<RuntimeHolder>();

    Ros2MavrosOptions rosOptions;
    rosOptions.nodeName = "bb_core";
    rosOptions.odometry = config.sensor.odometry;
    rosOptions.mavrosNamespace = config.mavrosNamespace;
    // TMF 真实输入接线：旧 16UC1 话题与量程/分区配置来自 YAML（增强 tmf8829_v1 契约共用 tmfConfig）。
    rosOptions.tmfTopic = config.sensor.cameras.tmfTopic;
    rosOptions.tmfConfig = config.sensor.tmf;
    rosOptions.clock = clock;
    rosOptions.gazeboClock = options.gazeboClock;
    std::unique_ptr<Ros2MavrosBridge> bridge;
    try {
        bridge = std::make_unique<Ros2MavrosBridge>(
            rosOptions,
            [holder](const VehicleTelemetry& telemetry) {
                if (FlightRuntime* runtime = holder->runtime.load(std::memory_order_acquire)) {
                    runtime->submitTelemetry(telemetry);
                }
            },
            [holder](const NavigationState& navigation) {
                if (FlightRuntime* runtime = holder->runtime.load(std::memory_order_acquire)) {
                    runtime->submitNavigation(navigation);
                }
            },
            [holder](const TmfRawFrame& frame) {
                if (FlightRuntime* runtime = holder->runtime.load(std::memory_order_acquire)) {
                    runtime->submitTmf(frame);
                }
            });
    } catch (const std::exception& error) {
        std::cerr << "runtime error / 运行错误: failed to construct ROS 2 / MAVROS bridge: " << error.what()
                  << "\n";
        return 1;
    }

    const Status bridgeStatus = bridge->start();
    if (!bridgeStatus.isOk()) {
        std::cerr << "runtime error / 运行错误: ROS 2 / MAVROS bridge start failed: " << bridgeStatus.message()
                  << " (is the ROS 2 environment sourced?)\n";
        bridge->stop();
        return 1;
    }

    // DDS 可能先收到遥测，再发现 MAVROS 的 setpoint 订阅。仿真在创建会话前等一次。
    if (entry.testOnlyOutput) {
        const Status discovery = bridge->waitForSetpointSubscriber(config.algorithm.timing.startupTimeout);
        if (!discovery.isOk()) {
            std::cerr << "simulation startup failed: " << discovery.message() << "\n";
            bridge->stop();
            return 1;
        }
    }

    std::shared_ptr<ICommandSink> sink;
    std::string sinkName;
    if (entry.realHardwareOutput || entry.testOnlyOutput) {
        std::unique_ptr<ICommandSink> created = bridge->createCommandSink();
        if (!created) {
            std::cerr << "runtime error / 运行错误: bridge did not create a MAVROS command sink; refusing to "
                         "continue with "
                      << (entry.testOnlyOutput ? "test-only SITL/SIH output" : "real_hardware authorization") << "\n";
            bridge->stop();
            return 1;
        }
        const SinkCapabilities capabilities = created->capabilities();
        if (capabilities.kind != SinkKind::Mavros || !capabilities.isRealHardware) {
            std::cerr << "runtime error / 运行错误: created sink is not a real MAVROS sink; refusing to continue\n";
            created->close();
            bridge->stop();
            return 1;
        }
        if (entry.testOnlyOutput) {
            // 只有显式 test-only 环境才包装：对外 kind=TestOnlyMavros/isRealHardware=false，绝不走 real_hardware 分支。
            try {
                auto testOnly = std::make_unique<sitl::TestOnlyMavrosSink>(std::move(created));
                const SinkCapabilities testOnlyCapabilities = testOnly->capabilities();
                if (testOnlyCapabilities.kind != SinkKind::TestOnlyMavros || testOnlyCapabilities.isRealHardware) {
                    std::cerr << "runtime error / 运行错误: test-only sink capabilities are invalid; refusing to "
                                 "continue\n";
                    testOnly->close();
                    bridge->stop();
                    return 1;
                }
                sinkName = testOnly->name();
                sink = std::shared_ptr<ICommandSink>(std::move(testOnly));
            } catch (const std::exception& error) {
                std::cerr << "runtime error / 运行错误: failed to create test-only MAVROS sink: " << error.what()
                          << "\n";
                bridge->stop();
                return 1;
            }
        } else {
            sinkName = created->name();
            sink = std::shared_ptr<ICommandSink>(std::move(created));
        }
    } else {
        auto recording = std::make_shared<RecordingCommandSink>(65536);
        sinkName = recording->name();
        sink = recording;
    }

    {
        const std::string message =
            "startup: " + onboardFingerprint(config, entry, sinkName, layout.logDirectory, layout.logFileName);
        appendStartupLogLine(layout.logDirectory, layout.logFileName, clock->now().nanoseconds(), message);
        std::cout << message << "\n";
    }

    FlightRuntimeOptions runtimeOptions;
    runtimeOptions.config = config;
    runtimeOptions.mode = config::ApplicationMode::Onboard;
    runtimeOptions.manualMode = options.gazeboClock;
    runtimeOptions.clock = clock;
    runtimeOptions.sink = sink;
    runtimeOptions.missionSource = std::move(missionSource);
    runtimeOptions.logFileName = layout.logFileName;

    std::unique_ptr<FlightRuntime> runtime;
    try {
        runtime = std::make_unique<FlightRuntime>(std::move(runtimeOptions));
    } catch (const std::exception& error) {
        std::cerr << "runtime error / 运行错误: failed to construct FlightRuntime: " << error.what() << "\n";
        holder->runtime.store(nullptr, std::memory_order_release);
        bridge->stop();
        return 1;
    }

    {
        const Status status = runtime->initialize();
        if (!status.isOk()) {
            std::cerr << "runtime error / 运行错误: initialize failed: " << status.message() << "\n";
            holder->runtime.store(nullptr, std::memory_order_release);
            bridge->stop();
            runtime->stop();
            return 1;
        }
        const Status startStatus = runtime->start();
        if (!startStatus.isOk()) {
            std::cerr << "runtime error / 运行错误: start failed: " << startStatus.message() << "\n";
            holder->runtime.store(nullptr, std::memory_order_release);
            bridge->stop();
            runtime->stop();
            return 1;
        }
    }
    holder->runtime.store(runtime.get(), std::memory_order_release);

    struct sigaction action {};
    action.sa_handler = handleOnboardStopSignal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    gOnboardStopSignal = 0;
    ::sigaction(SIGINT, &action, nullptr);
    ::sigaction(SIGTERM, &action, nullptr);

    bool runtimeStoppedUnexpectedly = false;
    RuntimeTime lastPoll;
    std::uint64_t lastEpoch = 0;
    while (gOnboardStopSignal == 0) {
        if (options.gazeboClock) {
            const auto now = clock->now();
            const auto epoch = clock->epoch();
            if (now.nanoseconds() > 0 && (now != lastPoll || epoch != lastEpoch)) {
                runtime->poll();
                lastPoll = now;
                lastEpoch = epoch;
            }
        }
        if (options.exitAfterSession && runtime->sessionTerminal()) {
            break;
        }
        if (!runtime->isRunning()) {
            runtimeStoppedUnexpectedly = true;
            break;
        }
        struct timespec request {};
        request.tv_sec = 0;
        request.tv_nsec = options.gazeboClock ? 1'000'000L : 50'000'000L;
        ::nanosleep(&request, nullptr);
    }

    // Capture final state before teardown (stop() latches active sessions as runtime_stopped).
    const FlightState finalState = runtime->flightState();
    const MissionStatus finalMission = runtime->missionStatus();
    const bool finalSessionTerminal = runtime->sessionTerminal();
    const std::uint64_t finalSessionId = runtime->sessionId();
    const std::size_t transitionCount = runtime->sessionTransitions().size();
    const RuntimeCounters counters = runtime->counters();
    const std::string lastError = runtime->lastError();
    const std::uint64_t acceptedCommands = runtime->acceptedCommandCount();
    const std::uint64_t sentCommands = runtime->sentCommandCount();
    const int stopSignal = static_cast<int>(gOnboardStopSignal);

    // Stop order: detach callbacks, stop bridge, then stop runtime (flushes logger).
    holder->runtime.store(nullptr, std::memory_order_release);
    bridge->stop();
    runtime->stop();

    int exitCode = 0;
    std::string exitReason;
    if (stopSignal != 0) {
        exitCode = 0;
        exitReason = "signal";
    } else if (runtimeStoppedUnexpectedly) {
        exitCode = 1;
        exitReason = "runtime_stopped_unexpectedly";
    } else if (options.exitAfterSession && finalSessionTerminal) {
        if (finalState == FlightState::Complete) {
            exitCode = 0;
            exitReason = "session_complete";
        } else {
            exitCode = 1;
            exitReason = "session_terminal_fault";
        }
    } else {
        exitCode = 0;
        exitReason = "stopped";
    }

    std::cout << "onboard result: exitCode=" << exitCode << " sessionState=" << toString(finalState)
              << " sessionTerminal=" << (finalSessionTerminal ? "true" : "false") << " missionState="
              << toString(finalMission.state) << " missionReason=" << finalMission.reason
              << " sessionId=" << finalSessionId << " transitions=" << transitionCount
              << " sink=" << sinkName << " acceptedCommands=" << acceptedCommands
              << " sentCommands=" << sentCommands << " inputEvents=" << counters.inputEvents
              << " clock=" << clock->name() << " epoch=" << clock->epoch()
              << " controlCycles=" << counters.controlCycles
              << " malformedTmfFrames=" << counters.malformedTmfFrames
              << " outputFaults=" << counters.outputFaults << " signal=" << stopSignal
              << " exitReason=" << exitReason << " log="
              << (std::filesystem::path(layout.logDirectory) / layout.logFileName).string() << "\n";
    if (exitCode != 0) {
        std::cerr << "onboard result: exitCode=" << exitCode << " exitReason=" << exitReason
                  << " sessionState=" << toString(finalState) << " missionState="
                  << toString(finalMission.state);
        if (!finalMission.reason.empty()) {
            std::cerr << " missionReason=" << finalMission.reason;
        }
        if (!lastError.empty()) {
            std::cerr << " runtimeLastError=" << lastError;
        }
        std::cerr << "\n";
    } else if (stopSignal != 0) {
        std::cout << "onboard stopped gracefully on signal " << stopSignal << "\n";
    }
    return exitCode;
#endif
}

}  // namespace boomBirds::app
