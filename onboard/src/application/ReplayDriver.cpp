#include "application/ReplayDriver.hpp"
#include "application/TagReplay.hpp"
#include "application/TagFrames.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "application/RuntimeSummary.hpp"
#include "application/RecoveryReplay.hpp"
#include "config/ConfigLoader.hpp"
#include "config/ProjectConfig.hpp"
#include "flight/FlightTypes.hpp"
#include "hal/common/RecordingCommandSink.hpp"
#include "hal/replay/ReplayEpochTimeline.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionSources.hpp"
#include "mission/MissionTypes.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/ReplayClock.hpp"

namespace boomBirds::app {
namespace {

std::string jsonString(const std::string& text) {
    return "\"" + jsonEscape(text) + "\"";
}

std::string jsonStringOrNull(const std::string& text) {
    if (text.empty()) {
        return "null";
    }
    return jsonString(text);
}

std::string missionStateText(MissionState state) {
    return toString(state);
}

struct Counters {
    std::uint64_t telemetry{0};
    std::uint64_t navigation{0};
    std::uint64_t tmf{0};
    std::uint64_t mission{0};
};

std::string runtimeFingerprint(const config::ApplicationConfig& config, const std::string& platform, const std::string& sinkName,
                               const std::string& logDirectory, const std::string& logFileName) {
    const char* provenance = config.sensor.tofMount.provenance.empty() ? "unknown"
                                                                       : config.sensor.tofMount.provenance.c_str();
    const char* calibrationVersion = config.sensor.tofMount.calibrationVersion.empty()
                                         ? "unknown"
                                         : config.sensor.tofMount.calibrationVersion.c_str();
    std::ostringstream out;
    out << "mode=replay" << platform
        << " output.authorization=" << config::toString(config.output.authorization)
        << " hardware_verified=" << (config.output.hardwareVerified ? "true" : "false")
        << " allow_real_output=" << (config.allowRealOutput ? "true" : "false")
        << " sink=" << sinkName
        << " calibration_version=" << calibrationVersion
        << " calibration_provenance=" << provenance
        << " calibration_file=" << config.calibrationFile
        << " mission_source=config(config-forced)"
        << " mission_file=" << config.missionFile
        << " config_path=" << config.configPath
        << " log_dir=" << logDirectory
        << " log_file=" << logFileName;
    return out.str();
}

}  // namespace

int runReplay(const CommonOptions& options) {
    config::ApplicationConfig config;
    std::string platform;
    try {
        config = config::loadApplicationConfig(options.configPath, config::ApplicationMode::Replay, options.missionPath);
        platform = platformFingerprint(config);
    } catch (const config::ConfigError& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    }
    if (options.allowRealOutput) {
        std::cerr << "error / 错误: replay mode never permits real output (--allow-real-output rejected)\n";
        return 2;
    }
    if (config.mode != config::ApplicationMode::Replay ||
        config.output.authorization != config::OutputAuthorization::DryRun) {
        std::cerr << "config error / 配置错误: replay requires mode=replay and output.authorization=dry_run "
                     "(got mode="
                  << config::toString(config.mode)
                  << ", authorization=" << config::toString(config.output.authorization) << ")\n";
        return 2;
    }

    if (!options.tagCamera.empty() && options.tagFrames.empty()) {
        try {
            return offline::runTagStream(options, config);
        } catch (const std::exception& error) {
            std::cerr << "tag stream: " << error.what() << '\n';
            return 2;
        }
    }
    const std::string replayFile = !options.replayFile.empty() ? options.replayFile : config.replayFile;
    if (replayFile.empty()) {
        std::cerr << "config error / 配置错误: replay_file is empty; provide it in config or with --replay-file\n";
        return 2;
    }

    ReplayFile file;
    try {
        file = loadReplayFile(replayFile);
    } catch (const ReplayFormatError& error) {
        std::cerr << "replay input error / 回放文件错误: " << error.what() << "\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "replay input error / 回放文件错误: " << error.what() << "\n";
        return 2;
    }
    if (file.events.empty()) {
        std::cerr << "replay input error / 回放文件错误: replay file '" << replayFile
                  << "' contains no events; cannot determine initial replay time\n";
        return 2;
    }
    // 跨 epoch 时间线：同 epoch availableTime 非递减；epoch 非递减且允许新 epoch 重新计时。
    // 加载器已校验；此处复核并取每个事件的 epoch 供 availableTime 门控与跨代重锚使用。
    const ReplayEpochAnalysis epochAnalysis = analyzeReplayEpochs(file);
    if (!epochAnalysis.ok) {
        std::cerr << "replay input error / 回放文件错误: event " << epochAnalysis.eventIndex << " [key="
                  << epochAnalysis.key << "]: " << epochAnalysis.message << "\n";
        return 2;
    }
    const std::vector<std::uint64_t>& eventEpochs = epochAnalysis.timeline.eventEpochs;

    // Replay always uses the configured mission file with a ConfigMissionSource; recorded mission_command
    // events (if any) are additionally submitted when due.
    if (config.missionFile.empty()) {
        std::cerr << "config error / 配置错误: replay mode requires a non-empty mission_file for "
                     "ConfigMissionSource\n";
        return 2;
    }
    MissionDefinition mission;
    try {
        mission = loadMissionDefinition(config.missionFile);
    } catch (const MissionConfigError& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    }

    ResolvedOutputLayout layout = resolveOutputLayout(options, config);
    layout.logDirectory = layout.logDirectory.empty() ? config.logging.directory : layout.logDirectory;
    config.logging.directory = layout.logDirectory;
    {
        std::error_code ec;
        std::filesystem::create_directories(layout.outputDirectory, ec);
        if (ec) {
            std::cerr << "output error / 输出错误: cannot create output directory '" << layout.outputDirectory
                      << "': " << ec.message() << "\n";
            return 1;
        }
    }

    const Duration controlPeriod = config.algorithm.timing.controlPeriod;
    const RuntimeTime earliestAvailableTime = file.events.front().availableTime;
    // 仿真从 0 开始按控制周期释放事件。首包在 25 ms 到达时，20 ms 的控制栅格要在 40 ms 才消费它。
    // 外部旧录制没有控制相位信息，仍以首包可用时刻作为第一个控制周期。
    const bool needsTag = file.metadata.inputSource == "simulated_sensor_suite+nadir";
    const bool needsRecovery = file.metadata.inputSource == "simulated_sensor_suite+recovery";
    if ((needsTag && options.tagFrames.empty()) || (needsRecovery && !options.applyRecovery) ||
        ((needsTag || needsRecovery) && file.metadata.missionName != mission.name)) {
        std::cerr << "replay requires its recorded mission and matching tag frames or active recovery inputs\n";
        return 2;
    }
    const bool fromSimulation = file.metadata.timeSource == "simulation" &&
                                (file.metadata.inputSource == "simulated_sensor_suite" || needsTag || needsRecovery);
    const RuntimeTime initialTime = fromSimulation || earliestAvailableTime.nanoseconds() <= controlPeriod.count()
                                        ? RuntimeTime{}
                                        : earliestAvailableTime - controlPeriod;
    // 录制可能从 epoch > 1 起播（例如时钟已在录制前跳变）；ReplayClock 以事件时间线的首 epoch 起播。
    const std::uint64_t initialEpoch = epochAnalysis.timeline.firstEpoch;
    std::optional<RecoveryReplay> recovery;
    if (!options.recoveryFile.empty()) {
        try {
            if (eventEpochs.back() != initialEpoch) {
                throw std::invalid_argument("recovery replay expects one clock epoch");
            }
            recovery.emplace(options.recoveryFile, initialEpoch);
        } catch (const std::exception& error) {
            std::cerr << "recovery input error: " << error.what() << '\n';
            return 2;
        }
    }
    auto clock = std::make_shared<ReplayClock>(initialTime, initialEpoch);
    auto sink = std::make_shared<RecordingCommandSink>(1000000);
    const SinkCapabilities sinkCapabilities = sink->capabilities();
    if (sinkCapabilities.kind != SinkKind::Recording || sinkCapabilities.isRealHardware ||
        sink->name() != "recording") {
        std::cerr << "error / 错误: replay requires a pure recording sink; refusing to continue\n";
        return 2;
    }

    auto missionSource = std::make_unique<ConfigMissionSource>(mission);

    FlightRuntimeOptions runtimeOptions;
    runtimeOptions.config = config;
    runtimeOptions.mode = config::ApplicationMode::Replay;
    runtimeOptions.manualMode = true;
    runtimeOptions.egoLibrary = options.egoLibrary;
    runtimeOptions.clock = clock;
    runtimeOptions.sink = sink;
    runtimeOptions.missionSource = std::move(missionSource);
    runtimeOptions.logFileName = layout.logFileName;
    std::optional<offline::TagFrames> tagFrames;
    if (!options.tagFrames.empty()) {
        try {
            if (eventEpochs.back() != initialEpoch) {
                throw std::invalid_argument("tag replay requires one clock epoch");
            }
            tagFrames.emplace(options.tagCamera, mission, runtimeOptions);
            tagFrames->load(options.tagFrames, initialEpoch);
        } catch (const std::exception& error) {
            std::cerr << "tag input error: " << error.what() << '\n';
            return 2;
        }
    }
    if (recovery && options.applyRecovery) {
        runtimeOptions.recoveryStep = [&recovery, timing = config.algorithm.timing](const StateSnapshot& sample) {
            return recovery->observe(sample, timing.navigationTimeout, timing.telemetryTimeout);
        };
    }

    const Duration tailDuration = seconds(1.0);
    const double speed = options.speed.value_or(0.0);
    const bool realtimePacing = speed > 0.0;

    uint64_t delivered = 0;
    uint64_t submitRejected = 0;
    uint64_t ticks = 0;
    Counters deliveredByType;
    std::size_t nextEvent = 0;
    std::uint64_t epochReanchors = 0;
    std::uint64_t epochRebaseCount = 0;
    std::uint64_t staleEpochEventsDropped = 0;
    // 新 epoch 若录制时间早于当前回放时钟，为满足 FlightRuntime/MissionManager 的单调业务时钟约束，
    // 将新 epoch 的时间平移到“当前时刻 + 控制周期”起算；同 epoch 内相对时间与 availableTime 门控不变。
    // 平移量只作用于新 epoch 的事件时间戳（sample/receive/publish/availableTime 同步平移）。
    Duration currentEpochShift{0};
    std::int64_t lastRebaseShiftNs = 0;
    RuntimeTime t = initialTime;
    std::optional<RuntimeTime> tailStart;
    bool tailStarted = false;

    const std::int64_t startupRuntimeNs = initialTime.nanoseconds();
    {
        const std::string message =
            "startup: " + runtimeFingerprint(config, platform, sink->name(), layout.logDirectory, layout.logFileName) +
            " replay_file=" + replayFile + " output_dir=" + layout.outputDirectory +
            " events=" + std::to_string(file.events.size()) + " initial_time_ns=" +
            std::to_string(initialTime.nanoseconds()) + " earliest_event_available_ns=" +
            std::to_string(earliestAvailableTime.nanoseconds()) + " initial_phase_offset_ns=" +
            std::to_string(earliestAvailableTime.nanoseconds() - initialTime.nanoseconds()) +
            " first_control_tick_ns=" +
            std::to_string(initialTime.nanoseconds() + controlPeriod.count()) +
            " initial_epoch=" + std::to_string(initialEpoch) +
            " planned_epoch_transitions=" + std::to_string(epochAnalysis.timeline.transitions);
        appendStartupLogLine(layout.logDirectory, layout.logFileName, startupRuntimeNs, message);
        std::cout << message << "\n";
    }

    std::unique_ptr<FlightRuntime> runtime;
    try {
        runtime = std::make_unique<FlightRuntime>(std::move(runtimeOptions));
    } catch (const std::exception& error) {
        std::cerr << "runtime error / 运行错误: " << error.what() << "\n";
        return 1;
    }
    {
        const Status status = runtime->initialize();
        if (!status.isOk()) {
            std::cerr << "runtime error / 运行错误: initialize failed: " << status.message() << "\n";
            runtime->stop();
            return 1;
        }
        const Status startStatus = runtime->start();
        if (!startStatus.isOk()) {
            std::cerr << "runtime error / 运行错误: start failed: " << startStatus.message() << "\n";
            runtime->stop();
            return 1;
        }
    }

    auto deliverDueEvents = [&]() {
        bool deliveredAtThisTick = false;
        while (nextEvent < file.events.size()) {
            if (options.maxEvents.has_value() && delivered >= *options.maxEvents) {
                break;
            }
            const ReplayEvent& event = file.events[nextEvent];
            const ReplayEpochRelation relation = replayEpochRelation(eventEpochs[nextEvent], clock->epoch());
            if (relation == ReplayEpochRelation::Stale) {
                // 旧 epoch 事件不得送入运行时（FlightRuntime 亦会按 epoch 拒收）；跳过并计数。
                ++staleEpochEventsDropped;
                ++nextEvent;
                continue;
            }
            if (relation == ReplayEpochRelation::Future) {
                // 新 epoch 尚未重锚：留给主循环跨 epoch 重锚，不能在旧 epoch 提前释放。
                break;
            }
            // availableTime 门控在同一 epoch 的（可能已平移）回放时域内进行。
            const RuntimeTime effectiveAvailable = event.availableTime + currentEpochShift;
            if (effectiveAvailable > t) {
                break;
            }
            // 新 epoch 重锚平移时同步平移 payload 时间戳，保持运行时 freshness 检查一致。
            ReplayPayload payload = event.payload;
            const auto shiftHeader = [&currentEpochShift](DataHeader& header) {
                header.sampleTime += currentEpochShift;
                header.receiveTime += currentEpochShift;
                header.publishTime += currentEpochShift;
            };
            if (auto* telemetry = std::get_if<VehicleTelemetry>(&payload)) {
                shiftHeader(telemetry->header);
            } else if (auto* navigation = std::get_if<NavigationState>(&payload)) {
                shiftHeader(navigation->header);
            } else if (auto* frame = std::get_if<TmfRawFrame>(&payload)) {
                shiftHeader(frame->header);
            }
            bool accepted = false;
            if (const auto* telemetry = std::get_if<VehicleTelemetry>(&payload)) {
                accepted = runtime->submitTelemetry(*telemetry);
                ++deliveredByType.telemetry;
            } else if (const auto* navigation = std::get_if<NavigationState>(&payload)) {
                accepted = runtime->submitNavigation(*navigation);
                ++deliveredByType.navigation;
            } else if (const auto* frame = std::get_if<TmfRawFrame>(&payload)) {
                accepted = runtime->submitTmf(*frame);
                ++deliveredByType.tmf;
            } else if (const auto* command = std::get_if<MissionCommand>(&payload)) {
                accepted = runtime->submitMissionCommand(*command);
                ++deliveredByType.mission;
            }
            if (!accepted) {
                ++submitRejected;
            }
            ++nextEvent;
            ++delivered;
            deliveredAtThisTick = true;
        }
        if (deliveredAtThisTick) {
            clock->setDataAvailable(true);
        }
    };

    const auto wallStart = std::chrono::steady_clock::now();
    bool pollFailure = false;
    try {
        while (true) {
            deliverDueEvents();
            ++ticks;
            runtime->poll();
            if (recovery && !options.applyRecovery) {
                recovery->observe(runtime->snapshot(), config.algorithm.timing.navigationTimeout,
                                  config.algorithm.timing.telemetryTimeout);
            }

            const FlightState sessionState = runtime->flightState();
            const MissionState missionState = runtime->missionStatus().state;
            const bool sessionTerminal = runtime->sessionTerminal();
            const bool missionTerminal = missionState == MissionState::Completed ||
                                         missionState == MissionState::Failed ||
                                         missionState == MissionState::Cancelled;
            const bool complete = sessionState == FlightState::Complete &&
                                  missionState == MissionState::Completed;
            if (complete) {
                break;
            }
            if (sessionTerminal && missionTerminal) {
                break;
            }
            const bool limitReached = options.maxEvents.has_value() && delivered >= *options.maxEvents;
            // 跨 epoch 重锚：当前 epoch 已无待释放事件，且下一事件属于更晚 epoch。新 epoch 的时间可在
            // 任意位置重新起算（允许回退）；重锚后下一轮按新 epoch 的 availableTime 门控释放事件。
            if (!limitReached && nextEvent < file.events.size() &&
                replayEpochRelation(eventEpochs[nextEvent], clock->epoch()) == ReplayEpochRelation::Future) {
                const std::uint64_t newEpoch = eventEpochs[nextEvent];
                const RuntimeTime firstAvailable = file.events[nextEvent].availableTime;
                const RuntimeTime nominalReanchor = firstAvailable.nanoseconds() <= controlPeriod.count()
                                                        ? RuntimeTime{}
                                                        : firstAvailable - controlPeriod;
                // FlightRuntime/MissionManager 要求业务时钟整体单调（跨 epoch 亦不回退）；若新 epoch 的
                // nominal 起点早于当前 t（录制时间回退/重叠），把新 epoch 事件时间整体平移到 t+period 起算。
                Duration epochShift{0};
                RuntimeTime reanchorTime = nominalReanchor;
                if (nominalReanchor < t) {
                    reanchorTime = t + controlPeriod;
                    epochShift = reanchorTime - firstAvailable;
                    ++epochRebaseCount;
                    lastRebaseShiftNs = epochShift.count();
                }
                clock->reanchorTo(reanchorTime, newEpoch);
                t = reanchorTime;
                currentEpochShift = epochShift;
                ++epochReanchors;
                tailStarted = false;
                tailStart.reset();
                continue;
            }
            const bool exhausted = nextEvent >= file.events.size() || limitReached;
            if (exhausted) {
                if (!tailStarted) {
                    tailStarted = true;
                    tailStart = t;
                }
                if (t - *tailStart >= tailDuration) {
                    break;
                }
            }

            const RuntimeTime next = t + controlPeriod;
            clock->advanceTo(next);
            t = next;
            if (realtimePacing) {
                const double simulatedElapsedS = (t - initialTime).count() * 1.0e-9;
                const auto target =
                    wallStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(simulatedElapsedS / speed));
                std::this_thread::sleep_until(target);
            }
        }
    } catch (const std::exception& error) {
        pollFailure = true;
        std::cerr << "runtime error / 运行错误: replay loop exception: " << error.what() << "\n";
    }
    const auto wallElapsed = std::chrono::steady_clock::now() - wallStart;

    // Capture final observations before teardown: FlightRuntime::stop() would latch an active session as
    // "runtime_stopped", which must not rewrite the pre-teardown replay result.
    const FlightState finalSessionState = runtime->flightState();
    const MissionStatus finalMission = runtime->missionStatus();
    const bool finalSessionTerminal = runtime->sessionTerminal();
    const std::uint64_t finalSessionId = runtime->sessionId();
    const std::vector<FlightSession::Transition> transitions = runtime->sessionTransitions();
    const std::uint64_t acceptedCommands = runtime->acceptedCommandCount();
    const std::uint64_t sentCommands = runtime->sentCommandCount();
    const RuntimeCounters runtimeCounters = runtime->counters();
    const std::string runtimeLastError = runtime->lastError();
    const bool sessionComplete = finalSessionState == FlightState::Complete;
    const bool missionCompleted = finalMission.state == MissionState::Completed;
    const bool complete = sessionComplete && missionCompleted;
    const bool faulted = finalSessionState == FlightState::FaultLatched ||
                         finalMission.state == MissionState::Failed ||
                         finalMission.state == MissionState::Cancelled;
    const bool limitHit = options.maxEvents.has_value() && delivered >= *options.maxEvents &&
                          nextEvent < file.events.size();
    const bool eventsExhausted = nextEvent >= file.events.size() || limitHit;

    runtime->stop();

    const std::vector<VelocityCommand> recordedCommands = sink->commands();
    const std::uint64_t sinkDropped = sink->droppedCount();
    const std::uint64_t sinkSent = sink->sentCount();

    // Exit classification (documented in README):
    // 保留输入耗尽时的退出码 3。区分最后一批事件内已发生的故障和补跑阶段的断流。
    int exitCode = 0;
    std::string status;
    std::string exitReason;
    if (pollFailure) {
        exitCode = 1;
        status = "fault";
        exitReason = "replay_loop_exception";
    } else if (complete) {
        exitCode = 0;
        status = "complete";
        exitReason = "session_complete";
    } else if (faulted && !eventsExhausted) {
        exitCode = 1;
        status = "fault";
        exitReason = "runtime_fault_with_events_remaining";
    } else if (faulted) {
        exitCode = 3;
        status = "partial";
        exitReason = tailStarted ? "input_exhausted_before_complete_runtime_fault_observed"
                                 : "runtime_fault_on_final_batch";
    } else if (limitHit) {
        exitCode = 3;
        status = "partial";
        exitReason = "max_events_reached_before_complete";
    } else {
        exitCode = 3;
        status = "partial";
        exitReason = "events_exhausted_before_complete";
    }

    // ---- outputs ----
    const std::filesystem::path outputDirectory(layout.outputDirectory);
    const std::filesystem::path commandsPath = outputDirectory / "commands.jsonl";
    const std::filesystem::path sessionPath = outputDirectory / "session.jsonl";
    const std::filesystem::path summaryPath = outputDirectory / "replay-summary.json";

    CommandTrace commandTrace(commandsPath, sink->name());
    for (const auto& command : recordedCommands) {
        commandTrace.append(command);
    }

    std::string sessionText;
    for (const FlightSession::Transition& transition : transitions) {
        sessionText += "{\"stamp\":" + formatJsonDouble(transition.stamp.seconds());
        sessionText += ",\"stampNs\":" + std::to_string(transition.stamp.nanoseconds());
        sessionText += ",\"state\":\"" + jsonEscape(toString(transition.state)) + "\"";
        sessionText += ",\"phase\":\"" + jsonEscape(transition.phase) + "\"";
        sessionText += ",\"reason\":\"" + jsonEscape(transition.reason) + "\"}\n";
    }

    std::string writeFailure;
    std::string error;
    if (!commandTrace.finish()) {
        writeFailure = "failed to write " + commandsPath.string();
    }
    if (!writeTextFile(sessionPath, sessionText, error)) {
        if (!writeFailure.empty()) {
            writeFailure += "; ";
        }
        writeFailure += error + " (while writing session.jsonl)";
    }
    if (recovery && !writeTextFile(outputDirectory / "recovery.jsonl", recovery->trace(), error)) {
        writeFailure += error + " (while writing recovery.jsonl)";
    }
    const int computedExitCode = writeFailure.empty() ? exitCode : 1;
    if (!writeFailure.empty()) {
        status = "output_failure";
        exitReason = "output_write_failed";
    }

    std::ostringstream summary;
    summary << "{\n";
    summary << "  \"schema\": \"bb.replay-summary.v1\",\n";
    summary << "  \"mode\": \"replay\",\n";
    if (tagFrames) {
        summary << "  \"tagCamera\": " << jsonString(options.tagCamera)
                << ", \"tagFrames\": " << jsonString(options.tagFrames) << ",\n";
    }
    if (recovery) {
        summary << "  \"recoveryObserver\": {\"input\": " << jsonString(options.recoveryFile)
                << ", \"applied\": " << (options.applyRecovery ? "true" : "false")
                << ", \"consumed\": " << recovery->consumed() << ", \"output\": \"recovery.jsonl\"},\n";
    }
    summary << "  \"configPath\": " << jsonString(config.configPath) << ",\n";
    summary << "  \"replayFile\": " << jsonString(replayFile) << ",\n";
    summary << "  \"outputDirectory\": " << jsonString(layout.outputDirectory) << ",\n";
    summary << "  \"logDirectory\": " << jsonString(layout.logDirectory) << ",\n";
    summary << "  \"logFile\": " << jsonString((std::filesystem::path(layout.logDirectory) /
                                                 layout.logFileName)
                                                    .string())
            << ",\n";
    summary << "  \"controlPeriodMs\": "
            << formatJsonDouble(static_cast<double>(
                   std::chrono::duration_cast<std::chrono::milliseconds>(controlPeriod).count()))
            << ",\n";
    summary << "  \"initialTimeNs\": " << initialTime.nanoseconds() << ",\n";
    summary << "  \"earliestEventAvailableTimeNs\": " << earliestAvailableTime.nanoseconds() << ",\n";
    summary << "  \"initialPhaseOffsetNs\": "
            << (earliestAvailableTime.nanoseconds() - initialTime.nanoseconds()) << ",\n";
    summary << "  \"firstControlTickNs\": "
            << (initialTime.nanoseconds() + controlPeriod.count()) << ",\n";
    summary << "  \"endTimeNs\": " << t.nanoseconds() << ",\n";
    summary << "  \"simulatedDurationS\": " << formatJsonDouble((t - initialTime).count() * 1.0e-9) << ",\n";
    summary << "  \"pacing\": {\"speed\": " << formatJsonDouble(speed)
            << ", \"realtime\": " << (realtimePacing ? "true" : "false")
            << ", \"wallElapsedS\": " << formatJsonDouble(wallElapsed.count() * 1.0e-9) << "},\n";
    summary << "  \"tailDurationS\": 1,\n";
    summary << "  \"ticks\": " << ticks << ",\n";
    summary << "  \"epochs\": {\"initial\": " << initialEpoch
            << ", \"final\": " << clock->epoch()
            << ", \"firstEvent\": " << epochAnalysis.timeline.firstEpoch
            << ", \"lastEvent\": " << epochAnalysis.timeline.lastEpoch
            << ", \"epochTransitions\": " << epochAnalysis.timeline.transitions
            << ", \"reanchors\": " << epochReanchors
            << ", \"rebases\": " << epochRebaseCount
            << ", \"lastRebaseShiftNs\": " << lastRebaseShiftNs
            << ", \"staleEventsDropped\": " << staleEpochEventsDropped << "},\n";
    summary << "  \"events\": {\n";
    summary << "    \"total\": " << file.events.size() << ",\n";
    summary << "    \"delivered\": " << delivered << ",\n";
    summary << "    \"remaining\": " << (file.events.size() - nextEvent) << ",\n";
    summary << "    \"maxEvents\": "
            << (options.maxEvents.has_value() ? std::to_string(*options.maxEvents) : std::string("null"))
            << ",\n";
    summary << "    \"submitRejected\": " << submitRejected << ",\n";
    summary << "    \"byType\": {\"telemetry\": " << deliveredByType.telemetry
            << ", \"navigation\": " << deliveredByType.navigation << ", \"tmf\": " << deliveredByType.tmf
            << ", \"mission\": " << deliveredByType.mission << "}\n";
    summary << "  },\n";
    summary << "  \"session\": {\"id\": " << finalSessionId << ", \"state\": "
            << jsonString(toString(finalSessionState))
            << ", \"terminal\": " << (finalSessionTerminal ? "true" : "false")
            << ", \"transitions\": " << transitions.size() << "},\n";
    summary << "  \"mission\": {\"state\": " << jsonString(missionStateText(finalMission.state))
            << ", \"phase\": " << jsonString(toString(finalMission.phase))
            << ", \"missionId\": " << finalMission.missionId
            << ", \"reason\": " << jsonString(finalMission.reason)
            << ", \"name\": " << jsonString(mission.name) << "},\n";
    summary << "  \"complete\": " << (complete ? "true" : "false") << ",\n";
    summary << "  \"partial\": " << ((status == "partial") ? "true" : "false") << ",\n";
    summary << "  \"status\": " << jsonString(status) << ",\n";
    summary << "  \"exitReason\": " << jsonString(exitReason) << ",\n";
    summary << "  \"exitCode\": " << computedExitCode << ",\n";
    summary << "  \"fault\": {\"present\": " << (faulted ? "true" : "false")
            << ", \"observedDuringTail\": " << (faulted && tailStarted ? "true" : "false")
            << ", \"sessionState\": " << jsonString(toString(finalSessionState))
            << ", \"missionState\": " << jsonString(missionStateText(finalMission.state))
            << ", \"runtimeLastError\": " << jsonString(runtimeLastError) << "},\n";
    summary << "  \"sink\": {\"name\": " << jsonString(sink->name())
            << ", \"kind\": \"recording\", \"isRealHardware\": false, \"sentCount\": " << sinkSent
            << ", \"droppedCount\": " << sinkDropped << "},\n";
    summary << "  \"commands\": {\"gateAccepted\": " << acceptedCommands
            << ", \"gateSent\": " << sentCommands << ", \"recorded\": " << recordedCommands.size()
            << ", \"dropped\": " << sinkDropped << "},\n";
    summary << "  \"egoLibrary\": " << jsonStringOrNull(options.egoLibrary) << ",\n";
    summary << "  \"avoidanceEnabled\": " << (config.algorithm.avoidance.enabled ? "true" : "false") << ",\n";
    summary << "  \"counters\": ";
    writeRuntimeCounters(summary, runtimeCounters);
    summary << ",\n";
    summary << "  \"runtimeLastError\": " << jsonString(runtimeLastError) << ",\n";
    summary << "  \"writeFailure\": " << jsonStringOrNull(writeFailure) << ",\n";
    summary << "  \"metadata\": {\"schema\": " << jsonString(file.metadata.schema)
            << ", \"recordedAtWall\": " << jsonStringOrNull(file.metadata.recordedAtWall)
            << ", \"vehicleId\": " << file.metadata.vehicleId
            << ", \"platform\": " << jsonStringOrNull(file.metadata.platform)
            << ", \"applicationMode\": " << jsonStringOrNull(file.metadata.applicationMode)
            << ", \"gitBaseline\": " << jsonStringOrNull(file.metadata.gitBaseline)
            << ", \"gitDirty\": " << jsonStringOrNull(file.metadata.gitDirty)
            << ", \"submoduleStatus\": " << jsonStringOrNull(file.metadata.submoduleStatus)
            << ", \"buildType\": " << jsonStringOrNull(file.metadata.buildType)
            << ", \"calibrationVersion\": " << jsonStringOrNull(file.metadata.calibrationVersion)
            << ", \"missionName\": " << jsonStringOrNull(file.metadata.missionName)
            << ", \"scenario\": " << jsonStringOrNull(file.metadata.scenario)
            << ", \"timeSource\": " << jsonStringOrNull(file.metadata.timeSource)
            << ", \"inputSource\": " << jsonStringOrNull(file.metadata.inputSource) << "},\n";
    summary << "  \"outputs\": {\"commands\": " << jsonString(commandsPath.string())
            << ", \"session\": " << jsonString(sessionPath.string())
            << ", \"summary\": " << jsonString(summaryPath.string())
            << ", \"log\": "
            << jsonString((std::filesystem::path(layout.logDirectory) / layout.logFileName).string())
            << "}\n";
    summary << "}\n";

    if (!writeTextFile(summaryPath, summary.str(), error)) {
        if (!writeFailure.empty()) {
            writeFailure += "; ";
        }
        writeFailure += error + " (while writing replay-summary.json)";
        std::cerr << "output error / 输出错误: " << writeFailure << "\n";
        if (computedExitCode != 1) {
            std::cerr << "replay result before write failure: status=" << status << " exitCode=" << computedExitCode
                      << "\n";
        }
        return 1;
    }

    const int finalExitCode = writeFailure.empty() ? computedExitCode : 1;
    std::cout << "replay " << status << ": exitCode=" << finalExitCode << " session="
              << toString(finalSessionState) << " mission=" << missionStateText(finalMission.state)
              << " eventsDelivered=" << delivered << "/" << file.events.size() << " ticks=" << ticks
              << " commands=" << recordedCommands.size() << " outputDir=" << layout.outputDirectory << "\n";
    if (finalExitCode != 0) {
        std::cerr << "replay result: status=" << status << " exitCode=" << finalExitCode
                  << " reason=" << exitReason;
        if (faulted) {
            std::cerr << " session=" << toString(finalSessionState) << " mission="
                      << missionStateText(finalMission.state);
            if (!finalMission.reason.empty()) {
                std::cerr << " missionReason=" << finalMission.reason;
            }
        }
        std::cerr << "\n";
    }
    return finalExitCode;
}

}  // namespace boomBirds::app
