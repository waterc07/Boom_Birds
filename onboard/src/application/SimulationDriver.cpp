#include "application/SimulationDriver.hpp"
#include "application/RecoveryReplay.hpp"
#include "application/TagFrames.hpp"

#include <fstream>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "application/RuntimeSummary.hpp"
#include "config/ConfigLoader.hpp"
#include "config/ProjectConfig.hpp"
#include "flight/FlightTypes.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "hal/simulation/SimulationCommandSink.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionTypes.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/SimulationClock.hpp"
#include "simulation/QuadrotorPlant.hpp"
#include "simulation/SimulationEvaluator.hpp"
#include "simulation/SimulationScenario.hpp"
#include "simulation/SimulationSensorSuite.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/SimulationWorld.hpp"

namespace boomBirds::app {
namespace {

std::string jsonString(const std::string& text) {
    return "\"" + jsonEscape(text) + "\"";
}

std::string jsonStringOrNull(const std::string& text) {
    return text.empty() ? "null" : jsonString(text);
}

std::string jsonBool(bool value) {
    return value ? "true" : "false";
}

std::string jsonOptionalDouble(const std::optional<double>& value) {
    return value.has_value() ? formatJsonDouble(*value) : "null";
}

std::string missionSourceText(config::MissionSourceKind kind) {
    switch (kind) {
        case config::MissionSourceKind::Config: return "config";
        case config::MissionSourceKind::Simulation: return "simulation";
        case config::MissionSourceKind::Dock: return "dock";
    }
    return "unknown";
}

std::string simulationFingerprint(const config::ApplicationConfig& config, const std::string& platform, const SimulationConfig& simulation,
                                  const std::string& scenarioPath, const std::string& outputDirectory,
                                  const std::string& logDirectory, const std::string& logFileName) {
    std::ostringstream out;
    out << "mode=simulation" << platform
        << " output.authorization=" << config::toString(config.output.authorization)
        << " hardware_verified=" << jsonBool(config.output.hardwareVerified)
        << " allow_real_output=" << jsonBool(config.allowRealOutput)
        << " sink=simulation"
        << " calibration_version="
        << (config.sensor.tofMount.calibrationVersion.empty() ? std::string("unknown")
                                                               : config.sensor.tofMount.calibrationVersion)
        << " calibration_provenance="
        << (config.sensor.tofMount.provenance.empty() ? std::string("unknown")
                                                      : config.sensor.tofMount.provenance)
        << " calibration_file=" << config.calibrationFile
        << " mission_source=" << missionSourceText(config.missionSource)
        << " mission_file=" << config.missionFile
        << " config_path=" << config.configPath
        << " scenario_path=" << scenarioPath
        << " scenario=" << simulation.scenarioName
        << " duration_s=" << formatJsonDouble(simulation.durationS)
        << " output_dir=" << (outputDirectory.empty() ? std::string("<none>") : outputDirectory)
        << " log_dir=" << logDirectory
        << " log_file=" << logFileName;
    return out.str();
}

ReplayMetadata buildReplayMetadata(const config::ApplicationConfig& config, const SimulationConfig& simulation,
                                   const std::string& missionName) {
    ReplayMetadata metadata;
    metadata.schema = "bb.replay.v1";
    metadata.recordedAtWall = wallClockUtcNowIso8601();  // actual recording wall time (UTC)
    metadata.vehicleId = config::kVehicleId;
    metadata.platform = config::platformName();
    metadata.applicationMode = "simulation";
#ifdef BB_GIT_BASELINE
    metadata.gitBaseline = BB_GIT_BASELINE;
#else
    metadata.gitBaseline = "unknown";
#endif
#ifdef BB_GIT_DIRTY
    metadata.gitDirty = BB_GIT_DIRTY;
#else
    metadata.gitDirty = "unknown";
#endif
#ifdef BB_SUBMODULE_STATUS
    metadata.submoduleStatus = BB_SUBMODULE_STATUS;
#else
    metadata.submoduleStatus = "unknown";
#endif
#ifdef BB_BUILD_TYPE
    metadata.buildType = BB_BUILD_TYPE;
#else
    metadata.buildType = "unknown";
#endif
    metadata.calibrationVersion = config.sensor.tofMount.calibrationVersion.empty()
                                      ? "unknown"
                                      : config.sensor.tofMount.calibrationVersion;
    metadata.missionName = missionName.empty() ? "unknown" : missionName;
    metadata.scenario = simulation.scenarioName.empty() ? "unknown" : simulation.scenarioName;
    metadata.timeSource = "simulation";
    metadata.inputSource = "simulated_sensor_suite";
    return metadata;
}

struct TmfStats {
    std::uint64_t samples{0};
    std::optional<double> meanIntervalMs;
    std::optional<double> minIntervalMs;
    std::optional<double> maxIntervalMs;
    std::optional<double> actualHz;
};

TmfStats computeTmfStats(const std::vector<RuntimeTime>& sampleTimes) {
    TmfStats stats;
    stats.samples = sampleTimes.size();
    if (sampleTimes.size() < 2) {
        return stats;
    }
    double minIntervalMs = std::numeric_limits<double>::max();
    double maxIntervalMs = 0.0;
    double totalMs = 0.0;
    for (std::size_t index = 1; index < sampleTimes.size(); ++index) {
        const double intervalMs = (sampleTimes[index] - sampleTimes[index - 1]).count() * 1.0e-6;
        minIntervalMs = std::min(minIntervalMs, intervalMs);
        maxIntervalMs = std::max(maxIntervalMs, intervalMs);
        totalMs += intervalMs;
    }
    const double meanIntervalMs = totalMs / static_cast<double>(sampleTimes.size() - 1);
    stats.meanIntervalMs = meanIntervalMs;
    stats.minIntervalMs = minIntervalMs;
    stats.maxIntervalMs = maxIntervalMs;
    if (meanIntervalMs > 0.0) {
        stats.actualHz = 1000.0 / meanIntervalMs;
    }
    return stats;
}

// 只在仿真侧把地面静止方形投影成像素；任务侧只拿到角点与独立测距。
offline::TagFrame sampleNadir(const QuadrotorPlant& plant, const SimulationWorld& world,
                             const NadirCamera& camera, const Vec3& tagCenter) {
    const auto truth = plant.truth();
    offline::TagFrame frame;
    frame.stamp = truth.time;
    frame.nativeLand = plant.nativeLanding();
    const double range = world.traceSlantDistanceM(truth.positionEnuM, -Vec3::UnitZ());
    if (!std::isfinite(range) || range < 0) {
        return frame;
    }
    frame.rangeM = std::round(range * 1000) / 1000;
    const double height = truth.positionEnuM.z() - world.groundHeightM();
    if (height <= 0 || range < height - 1e-6) {
        return frame;
    }
    TagObservation tag{truth.time, "down", "april_tag", "tag36h11", camera.tagId, {}};
    const double r = camera.tagSideM * 0.5;
    const std::array<Vec2, 4> offsets{Vec2(r, r), Vec2(r, -r), Vec2(-r, -r), Vec2(-r, r)};
    const Eigen::Rotation2Dd toBody(-truth.yawEnuRad);
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        const Vec2 delta = (tagCenter - truth.positionEnuM).head<2>() + offsets[i];
        const Vec3 ray{delta.x(), delta.y(), -height};
        if (world.traceSlantDistanceM(truth.positionEnuM, ray.normalized()) < ray.norm() - 1e-6) {
            return frame;
        }
        const Vec2 body = toBody * delta;
        const double u = camera.cx - camera.fx * body.y() / height;
        const double v = camera.cy - camera.fy * body.x() / height;
        if (u < 0 || u >= camera.width || v < 0 || v >= camera.height) {
            return frame;
        }
        tag.corners[i] = {u, v};
    }
    frame.observation = std::move(tag);
    return frame;
}

void applyTagActions(QuadrotorPlant& plant, const TagTaskOutput& decision, double landingSpeed) {
    for (const auto action : decision.actions) {
        switch (action) {
            case TagTaskAction::Offboard: plant.enterOffboard(); break;
            case TagTaskAction::Arm: plant.armAfterOffboard(); break;
            case TagTaskAction::Land: plant.beginNativeLanding(landingSpeed); break;
            default: break;  // 自动上锁仍按 plant 的连续接地计时。
        }
    }
}

}  // namespace

int runSimulation(const CommonOptions& options) {
    // ---- config / authorization ----
    config::ApplicationConfig config;
    std::string platform;
    try {
        config = config::loadApplicationConfig(options.configPath, config::ApplicationMode::Simulation, options.missionPath);
        platform = platformFingerprint(config);
    } catch (const std::exception& error) {
        std::cerr << "config error / 配置错误: " << error.what() << "\n";
        return 2;
    }
    if (config.mode != config::ApplicationMode::Simulation) {
        std::cerr << "config error / 配置错误: simulation driver requires mode=simulation\n";
        return 2;
    }
    if (options.allowRealOutput) {
        std::cerr << "authorization error / 授权错误: simulation mode never permits real output "
                     "(--allow-real-output rejected)\n";
        return 2;
    }
    if (config.output.authorization != config::OutputAuthorization::SimulationOnly) {
        std::cerr << "config error / 配置错误: simulation mode requires output.authorization=simulation_only "
                     "(got "
                  << config::toString(config.output.authorization)
                  << "); the simulation driver always uses the in-process SimulationCommandSink and never "
                     "downgrades or upgrades authorization\n";
        return 2;
    }
    config.allowRealOutput = false;

    // ---- mission ----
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

    // ---- scenario ----
    std::filesystem::path scenarioPath;
    if (!options.scenarioPath.empty()) {
        scenarioPath = std::filesystem::path(options.scenarioPath).lexically_normal();
    } else {
        scenarioPath = (std::filesystem::path(config.configPath).parent_path().parent_path() / "scenarios" /
                        "hover.yaml")
                           .lexically_normal();
    }
    SimulationScenario scenario;
    try {
        scenario = loadSimulationScenario(scenarioPath);
    } catch (const std::exception& error) {
        std::cerr << "scenario error / 场景错误: " << error.what() << "\n";
        return 2;
    }
    SimulationConfig simulation = scenario.simulation;
    if (!options.tagCamera.empty()) {
        if (!scenario.groundTagEnuM) {
            std::cerr << "tag simulation requires world.ground_tag_enu_m\n";
            return 2;
        }
        simulation.autoArmAfterPrestream = false;
    }
    const double durationS = options.durationS.value_or(simulation.durationS);
    if (!std::isfinite(durationS) || !(durationS > 0.0)) {
        std::cerr << "config error / 配置错误: simulation duration_s must be finite and > 0\n";
        return 2;
    }
    if (durationS > 86400.0 * 30.0) {
        std::cerr << "config error / 配置错误: simulation duration_s is too large (> 30 days)\n";
        return 2;
    }
    simulation.durationS = durationS;
    if (!std::isfinite(simulation.groundHeightM)) {
        std::cerr << "scenario error / 场景错误: world.ground_height_m must be finite\n";
        return 2;
    }

    // ---- output layout ----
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

    // ---- world / plant / sensors / sink / clock ----
    const Vec3 homePosition = hasMission ? mission.homePositionEnuM : Vec3::Zero();
    const double homeYaw = hasMission ? mission.homeYawEnuRad : 0.0;

    SimulationWorld world(simulation.groundHeightM, scenario.boxes);

    TruthState initialTruth;
    initialTruth.time = RuntimeTime{};
    initialTruth.positionEnuM = Vec3{homePosition.x(), homePosition.y(), simulation.groundHeightM};
    initialTruth.velocityEnuMps = Vec3::Zero();
    initialTruth.yawEnuRad = homeYaw;
    initialTruth.attitudeBodyFluToWorldEnu = rotationFromYaw(homeYaw);
    initialTruth.armed = false;
    initialTruth.offboard = false;
    initialTruth.landed = true;
    initialTruth.restartEpoch = 1;
    initialTruth.frameResetEpoch = 0;

    std::shared_ptr<QuadrotorPlant> plant;
    std::unique_ptr<SimulationSensorSuite> sensors;
    std::shared_ptr<SimulationCommandSink> sink;
    std::shared_ptr<SimulationClock> clock;
    try {
        plant = std::make_shared<QuadrotorPlant>(initialTruth, simulation);
        sensors = std::make_unique<SimulationSensorSuite>(config, simulation, world);
        sink = std::make_shared<SimulationCommandSink>(plant);
        clock = std::make_shared<SimulationClock>(RuntimeTime{});
    } catch (const std::exception& error) {
        std::cerr << "simulation setup error / 仿真装配错误: " << error.what() << "\n";
        return 2;
    }

    SimulationEvaluator evaluator(world, simulation.groundHeightM);
    ReplayMetadata metadata = buildReplayMetadata(config, simulation, hasMission ? mission.name : "unavailable");
    if (!options.tagCamera.empty()) {
        metadata.inputSource = "simulated_sensor_suite+nadir";
    } else if (options.applyRecovery) {
        metadata.inputSource = "simulated_sensor_suite+recovery";
    }
    ReplayRecorder recorder(metadata);

    std::optional<RecoveryReplay> recovery;
    if (options.applyRecovery) {
        try {
            recovery.emplace(options.recoveryFile, clock->epoch(), true);
        } catch (const std::exception& error) {
            std::cerr << "recovery input error: " << error.what() << '\n';
            return 2;
        }
    }
    FlightRuntimeOptions runtimeOptions;
    if (recovery) {
        runtimeOptions.recoveryStep = [&recovery, timing = config.algorithm.timing](const StateSnapshot& sample) {
            return recovery->observe(sample, timing.navigationTimeout, timing.telemetryTimeout);
        };
    }
    runtimeOptions.config = config;
    runtimeOptions.mode = config::ApplicationMode::Simulation;
    runtimeOptions.manualMode = true;
    runtimeOptions.egoLibrary = options.egoLibrary;
    runtimeOptions.clock = clock;
    runtimeOptions.sink = sink;
    runtimeOptions.missionSource = std::move(missionSource);
    runtimeOptions.logFileName = layout.logFileName;
    std::optional<offline::TagFrames> tagFrames;
    std::ofstream tagOutput;
    if (!options.tagCamera.empty()) {
        try {
            tagFrames.emplace(options.tagCamera, mission, runtimeOptions);
            tagOutput.open(std::filesystem::path(layout.outputDirectory) / "tag-frames.jsonl");
            if (!tagOutput) {
                throw std::runtime_error("cannot create tag-frames.jsonl");
            }
        } catch (const std::exception& error) {
            std::cerr << "tag simulation error: " << error.what() << '\n';
            return 2;
        }
    }

    {
        const std::string message =
            "startup: " + simulationFingerprint(config, platform, simulation, scenarioPath.string(),
                                                 layout.outputDirectory, layout.logDirectory,
                                                 layout.logFileName);
        appendStartupLogLine(layout.logDirectory, layout.logFileName, clock->now().nanoseconds(), message);
        std::cout << message << "\n";
    }

    std::unique_ptr<FlightRuntime> runtime;
    try {
        runtime = std::make_unique<FlightRuntime>(std::move(runtimeOptions));
    } catch (const std::exception& error) {
        std::cerr << "runtime error / 运行错误: failed to construct FlightRuntime: " << error.what() << "\n";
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

    const auto commandsPath = std::filesystem::path(layout.outputDirectory) / "commands.jsonl";
    CommandTrace commandTrace(commandsPath, sink->name());
    // ---- main loop ----
    const Duration controlPeriod = config.algorithm.timing.controlPeriod;
    const Duration durationLimit = seconds(durationS);
    const std::uint32_t zonesPerSide = config.sensor.tmf.zonesPerSide;
    const double tmfNominalHz = zonesPerSide == 16 ? 30.0 : 15.0;
    const std::int64_t tmfPeriodNs = zonesPerSide == 16 ? 33333333 : 66666667;

    std::vector<SimulatedEvent> pending;
    std::vector<RuntimeTime> tmfSampleTimes;
    std::int64_t nextTmfSampleNs = 0;
    std::uint64_t controlTicks = 0;
    std::uint64_t sampleBatches = 0;
    std::uint64_t generatedEvents = 0;
    std::uint64_t deliveredEvents = 0;
    std::uint64_t deliveredTelemetry = 0;
    std::uint64_t deliveredNavigation = 0;
    std::uint64_t deliveredTmf = 0;
    std::uint64_t submitRejected = 0;
    std::string terminationReason = "unknown";
    std::string loopErrorMessage;
    bool loopError = false;

    const auto wallStart = std::chrono::steady_clock::now();
    const RuntimeTime startTime = clock->now();

    try {
        while (true) {
            const RuntimeTime now = clock->now();

            // 1) Advance the plant to 'now' first so every command sent by OutputGate this tick has
            //    sampleTime == now and is never "in the future" for the plant. Applies previous tick commands.
            plant->stepTo(now);
            if (tagFrames) {
                tagFrames->append(sampleNadir(*plant, world, tagFrames->camera(), *scenario.groundTagEnuM), tagOutput);
            }
            if (recovery && recovery->needsRange()) {
                const auto& truth = plant->truth();
                const Vec3 down = truth.attitudeBodyFluToWorldEnu * (-Vec3::UnitZ());
                const double rangeM = world.traceSlantDistanceM(truth.positionEnuM, down);
                recovery->supplyRange(now, std::round(rangeM * 1000.0) / 1000.0);
            }

            // 2) Sample telemetry + navigation every control period at sampleTime=now.
            {
                std::vector<SimulatedEvent> events =
                    sensors->sampleTelemetryAndNavigation(plant->truth(), now, 0);
                for (auto& event : events) {
                    pending.push_back(std::move(event));
                    ++generatedEvents;
                }
                ++sampleBatches;
            }

            // 3) TMF sampled on the control grid when the nominal timer (32x32 -> 15 Hz, 16x16 -> 30 Hz)
            //    is due. Actual sample times are recorded and summarized (nominal vs actual Hz).
            if (now.nanoseconds() >= nextTmfSampleNs) {
                SimulatedEvent event = sensors->sampleTmf(plant->truth(), now, 0);
                pending.push_back(std::move(event));
                ++generatedEvents;
                tmfSampleTimes.push_back(now);
                nextTmfSampleNs += tmfPeriodNs;
                if (nextTmfSampleNs <= now.nanoseconds()) {
                    const std::int64_t skipped =
                        (now.nanoseconds() - nextTmfSampleNs) / tmfPeriodNs + 1;
                    nextTmfSampleNs += skipped * tmfPeriodNs;
                }
            }

            // 4) Stable sort by availableTime, then deliver due events (availableTime <= now).
            std::stable_sort(pending.begin(), pending.end(), [](const SimulatedEvent& lhs, const SimulatedEvent& rhs) {
                return lhs.availableTime < rhs.availableTime;
            });
            std::size_t consumed = 0;
            while (consumed < pending.size() && pending[consumed].availableTime <= now) {
                const SimulatedEvent& event = pending[consumed];
                bool accepted = false;
                if (const auto* telemetry = std::get_if<VehicleTelemetry>(&event.payload)) {
                    accepted = runtime->submitTelemetry(*telemetry);
                    recorder.recordTelemetry(event.availableTime, *telemetry);
                    ++deliveredTelemetry;
                } else if (const auto* navigation = std::get_if<NavigationState>(&event.payload)) {
                    accepted = runtime->submitNavigation(*navigation);
                    recorder.recordNavigation(event.availableTime, *navigation);
                    ++deliveredNavigation;
                } else if (const auto* frame = std::get_if<TmfRawFrame>(&event.payload)) {
                    accepted = runtime->submitTmf(*frame);
                    recorder.recordTmf(event.availableTime, *frame);
                    ++deliveredTmf;
                }
                if (!accepted) {
                    ++submitRejected;
                }
                ++deliveredEvents;
                ++consumed;
            }
            if (consumed > 0) {
                pending.erase(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(consumed));
            }

            // 5) Run input -> navigation -> control -> output -> background at 'now'.
            ++controlTicks;
            const auto sentBefore = sink->sentCount();
            runtime->poll();
            if (tagFrames) {
                if (const auto decision = runtime->manualTagDecision()) {
                    applyTagActions(*plant, *decision, mission.landingSpeedMps);
                }
            }
            // 手动调度期间只有 poll 能向 plant 发指令。按本次增量读取，避开 256 条历史上限。
            const auto sent = sink->sentCount() - sentBefore;
            const auto& history = plant->commandHistory();
            if (sent > history.size()) {
                throw std::runtime_error("simulation command history overflow within a single tick");
            }
            for (auto index = history.size() - sent; index < history.size(); ++index) {
                commandTrace.append(history[index].command);
            }

            // 6) Evaluate truth once per control tick against the reference produced this tick.
            {
                const StateSnapshot snapshot = runtime->snapshot();
                evaluator.record(plant->truth(), snapshot.missionReference.targetPositionEnuM,
                                 snapshot.missionReference.header.valid);
                if (snapshot.hasNavigation) {
                    evaluator.recordNavigation(snapshot.navigation);
                }
            }

            // 7) Termination: session terminal AND mission terminal, or duration reached.
            const FlightState sessionState = runtime->flightState();
            const MissionState missionState = runtime->missionStatus().state;
            const bool sessionTerminal = runtime->sessionTerminal();
            const bool missionTerminal = missionState == MissionState::Completed ||
                                         missionState == MissionState::Failed ||
                                         missionState == MissionState::Cancelled;
            if (sessionState == FlightState::Complete && missionState == MissionState::Completed) {
                terminationReason = "session_complete";
                break;
            }
            if (sessionTerminal && missionTerminal) {
                terminationReason = "session_terminal_fault";
                break;
            }
            if ((now - startTime) >= durationLimit) {
                terminationReason = "duration_reached";
                break;
            }

            // 8) Deterministic advance; wall clock is never read by the business clock.
            clock->advance(controlPeriod);
        }
    } catch (const std::exception& error) {
        loopError = true;
        loopErrorMessage = error.what();
        terminationReason = "runtime_exception";
        std::cerr << "runtime error / 运行错误: simulation loop exception: " << error.what() << "\n";
    } catch (...) {
        loopError = true;
        loopErrorMessage = "unknown non-standard exception";
        terminationReason = "runtime_exception";
        std::cerr << "runtime error / 运行错误: simulation loop unknown exception\n";
    }
    const auto wallElapsed = std::chrono::steady_clock::now() - wallStart;

    // ---- capture state before teardown ----
    const SimulationEvaluation evaluation = evaluator.finish();
    const FlightState finalState = runtime->flightState();
    const MissionStatus finalMission = runtime->missionStatus();
    const bool finalSessionTerminal = runtime->sessionTerminal();
    const std::uint64_t finalSessionId = runtime->sessionId();
    const std::vector<FlightSession::Transition> transitions = runtime->sessionTransitions();
    const StateSnapshot finalSnapshot = runtime->snapshot();
    const RuntimeCounters counters = runtime->counters();
    const std::string runtimeLastError = runtime->lastError();
    const std::uint64_t acceptedCommands = runtime->acceptedCommandCount();
    const std::uint64_t sentCommands = runtime->sentCommandCount();
    const RuntimeTime endTime = clock->now();
    const Duration totalAdvanced = clock->totalAdvanced();
    const std::uint64_t advanceCount = clock->advanceCount();
    const std::uint64_t clockEpoch = clock->epoch();

    runtime->stop();

    // ---- collect post-run facts ----
    const TruthState finalTruth = plant->truth();
    const std::uint64_t plantAcceptedCommands = plant->acceptedCommandCount();
    const std::uint64_t plantStaleCommands = plant->staleCommandCount();
    const std::string plantLastRejectReason = plant->lastCommandRejectReason();
    const std::uint64_t plantHistorySize = plant->commandHistory().size();
    const std::uint64_t sinkSentCount = sink->sentCount();
    const bool sinkClosed = sink->closed();
    const std::size_t recordedEvents = recorder.file().events.size();
    const TmfStats tmfStats = computeTmfStats(tmfSampleTimes);

    const double simulatedDurationS = (endTime - startTime).count() * 1.0e-9;
    const double actualControlHz =
        (controlTicks > 1 && simulatedDurationS > 0.0)
            ? static_cast<double>(controlTicks - 1) / simulatedDurationS
            : 0.0;

    // ---- write replay.jsonl (delivered inputs only; no truth) ----
    const std::filesystem::path replayPath = std::filesystem::path(layout.outputDirectory) / "replay.jsonl";
    const std::filesystem::path summaryPath =
        std::filesystem::path(layout.outputDirectory) / "simulation-summary.json";
    const bool commandsWritten = commandTrace.finish();
    std::string outputWriteError;
    try {
        recorder.write(replayPath);
    } catch (const std::exception& error) {
        outputWriteError = error.what();
        std::cerr << "output error / 输出错误: failed to write replay.jsonl: " << outputWriteError << "\n";
    }

    if (recovery) {
        std::string error;
        if (!writeTextFile(std::filesystem::path(layout.outputDirectory) / "recovery.jsonl", recovery->trace(), error)) {
            outputWriteError += error + " (recovery.jsonl)";
        }
        if (recovery->needsRange() &&
            !writeTextFile(std::filesystem::path(layout.outputDirectory) / "recovery-input.yaml",
                           recovery->recordedInputs(), error)) {
            outputWriteError += error + " (recovery-input.yaml)";
        }
    }
    if (tagFrames) {
        tagOutput.close();
        if (!tagOutput) {
            outputWriteError += " failed to close tag-frames.jsonl";
        }
    }
    if (!commandsWritten) {
        if (!outputWriteError.empty()) {
            outputWriteError += "; ";
        }
        outputWriteError += "failed to write " + commandsPath.string();
    }

    // ---- exit criteria ----
    const bool sessionComplete = finalState == FlightState::Complete;
    const bool missionCompleted = finalMission.state == MissionState::Completed;
    const bool landedAfterFlight = evaluation.landedAfterFlight;
    const bool disarmedAtEnd = evaluation.disarmedAtEnd;
    const bool collisionFree = evaluation.collisionSamples == 0;
    const bool allCriteriaMet =
        sessionComplete && missionCompleted && landedAfterFlight && disarmedAtEnd && collisionFree;

    int exitCode = 0;
    std::string exitReason;
    if (loopError) {
        exitCode = 1;
        exitReason = "runtime_exception";
    } else if (!outputWriteError.empty()) {
        exitCode = 1;
        exitReason = commandsWritten ? "replay_write_failed" : "command_trace_write_failed";
    } else if (allCriteriaMet) {
        exitCode = 0;
        exitReason = "all_criteria_met";
    } else {
        exitCode = 1;
        exitReason = "criteria_failed";
    }

    std::string criteriaSummary;
    auto appendCriterion = [&criteriaSummary](const char* name, bool passed) {
        if (!criteriaSummary.empty()) {
            criteriaSummary += ",";
        }
        criteriaSummary += name;
        criteriaSummary += passed ? "=ok" : "=FAILED";
    };
    appendCriterion("sessionComplete", sessionComplete);
    appendCriterion("missionCompleted", missionCompleted);
    appendCriterion("landedAfterFlight", landedAfterFlight);
    appendCriterion("disarmedAtEnd", disarmedAtEnd);
    appendCriterion("collisionSamplesZero", collisionFree);

    // ---- simulation-summary.json ----
    std::ostringstream summary;
    summary << "{\n";
    summary << "  \"schema\": \"bb.simulation-summary.v1\",\n";
    if (tagFrames) {
        summary << "  \"tagCamera\": " << jsonString(options.tagCamera)
                << ", \"tagFrames\": \"tag-frames.jsonl\",\n";
    }
    if (recovery) {
        summary << "  \"recoveryFile\": " << jsonString(options.recoveryFile) << ",\n";
    }
    summary << "  \"mode\": \"simulation\",\n";
    summary << "  \"configPath\": " << jsonString(config.configPath) << ",\n";
    summary << "  \"scenarioPath\": " << jsonString(scenarioPath.string()) << ",\n";
    summary << "  \"scenario\": " << jsonString(simulation.scenarioName) << ",\n";
    summary << "  \"outputDirectory\": " << jsonString(layout.outputDirectory) << ",\n";
    summary << "  \"logDirectory\": " << jsonString(layout.logDirectory) << ",\n";
    summary << "  \"logFile\": "
            << jsonString((std::filesystem::path(layout.logDirectory) / layout.logFileName).string()) << ",\n";
    summary << "  \"authorization\": {\"outputAuthorization\": "
            << jsonString(config::toString(config.output.authorization))
            << ", \"hardwareVerified\": " << jsonBool(config.output.hardwareVerified)
            << ", \"allowRealOutput\": " << jsonBool(config.allowRealOutput)
            << ", \"sink\": \"simulation\", \"sinkIsRealHardware\": false},\n";
    summary << "  \"missionDefinition\": {\"name\": " << jsonString(hasMission ? mission.name : "unavailable")
            << ", \"source\": " << jsonString(missionSourceText(config.missionSource))
            << ", \"file\": " << jsonString(config.missionFile)
            << ", \"hasDefinition\": " << jsonBool(hasMission) << "},\n";
    summary << "  \"simulation\": {\"durationLimitS\": " << formatJsonDouble(durationS)
            << ", \"groundHeightM\": " << formatJsonDouble(simulation.groundHeightM)
            << ", \"boxes\": " << scenario.boxes.size()
            << ", \"seed\": " << simulation.seed
            << ", \"noiseEnabled\": " << jsonBool(simulation.noiseEnabled)
            << ", \"autoArmAfterPrestream\": " << jsonBool(simulation.autoArmAfterPrestream)
            << ", \"autoArmPrestreamS\": " << formatJsonDouble(simulation.autoArmPrestream.count() * 1.0e-9)
            << ", \"autoDisarmAfterLandingS\": "
            << formatJsonDouble(simulation.autoDisarmAfterLanding.count() * 1.0e-9)
            << ", \"telemetryLatencyMs\": " << formatJsonDouble(simulation.telemetryLatency.count() * 1.0e-6)
            << ", \"tmfLatencyMs\": " << formatJsonDouble(simulation.tmfLatency.count() * 1.0e-6)
            << ", \"tmfJitterMs\": " << formatJsonDouble(simulation.tmfJitterMs) << "},\n";
    summary << "  \"state\": {\"session\": " << jsonString(toString(finalState))
            << ", \"sessionTerminal\": " << jsonBool(finalSessionTerminal)
            << ", \"mission\": {\"state\": " << jsonString(toString(finalMission.state))
            << ", \"phase\": " << jsonString(toString(finalMission.phase))
            << ", \"missionId\": " << finalMission.missionId
            << ", \"reason\": " << jsonString(finalMission.reason) << "}},\n";
    summary << "  \"session\": {\"id\": " << finalSessionId << ", \"state\": " << jsonString(toString(finalState))
            << ", \"terminal\": " << jsonBool(finalSessionTerminal)
            << ", \"transitions\": " << transitions.size() << ", \"transitionList\": [";
    for (std::size_t index = 0; index < transitions.size(); ++index) {
        if (index != 0) {
            summary << ", ";
        }
        summary << "{\"stampNs\": " << transitions[index].stamp.nanoseconds()
                << ", \"state\": " << jsonString(toString(transitions[index].state))
                << ", \"phase\": " << jsonString(transitions[index].phase)
                << ", \"reason\": " << jsonString(transitions[index].reason) << "}";
    }
    summary << "]},\n";
    summary << "  \"mission\": {\"state\": " << jsonString(toString(finalMission.state))
            << ", \"phase\": " << jsonString(toString(finalMission.phase))
            << ", \"missionId\": " << finalMission.missionId
            << ", \"reason\": " << jsonString(finalMission.reason)
            << ", \"name\": " << jsonString(hasMission ? mission.name : "unavailable") << "},\n";
    summary << "  \"guard\": {\"status\": " << jsonString(toString(finalSnapshot.guard.status))
            << ", \"inputState\": " << jsonString(toString(finalSnapshot.guard.inputState))
            << ", \"blocked\": " << jsonBool(finalSnapshot.guardBlocked)
            << ", \"nearestLaneDistanceM\": " << jsonOptionalDouble(finalSnapshot.guard.nearestLaneDistanceM)
            << ", \"requiredStopDistanceM\": " << formatJsonDouble(finalSnapshot.guard.requiredStopDistanceM)
            << ", \"lanePointCount\": " << finalSnapshot.guard.lanePointCount
            << ", \"reason\": " << jsonString(finalSnapshot.guard.reason) << "},\n";
    summary << "  \"evaluator\": {\"samples\": " << evaluation.samples
            << ", \"collisionSamples\": " << evaluation.collisionSamples
            << ", \"landedAfterFlight\": " << jsonBool(evaluation.landedAfterFlight)
            << ", \"disarmedAtEnd\": " << jsonBool(evaluation.disarmedAtEnd)
            << ", \"maxSpeedMps\": " << formatJsonDouble(evaluation.maxSpeedMps)
            << ", \"maxAltitudeM\": " << formatJsonDouble(evaluation.maxAltitudeM)
            << ", \"maxPositionDeviationFromTargetM\": "
            << jsonOptionalDouble(evaluation.maxPositionDeviationFromTargetM)
            << ", \"summary\": " << jsonString(evaluation.summary) << "},\n";
    if (evaluation.navigationTrack) {
        const auto& track = *evaluation.navigationTrack;
        summary << "  \"navigationTrack\": {\"samples\": " << track.n
                << ", \"valid\": " << track.valid << ", \"good\": " << track.good
                << ", \"coverage\": " << formatJsonDouble(track.coverage)
                << ", \"passRate\": " << formatJsonDouble(track.passRate)
                << ", \"xyRmseM\": " << jsonOptionalDouble(track.rmse)
                << ", \"xyP95M\": " << jsonOptionalDouble(track.xy95)
                << ", \"zP95M\": " << jsonOptionalDouble(track.z95)
                << ", \"yawP95Deg\": " << jsonOptionalDouble(track.yaw95) << "},\n";
    }
    summary << "  \"timing\": {\"controlPeriodMs\": " << formatJsonDouble(controlPeriod.count() * 1.0e-6)
            << ", \"controlTicks\": " << controlTicks
            << ", \"simulatedDurationS\": " << formatJsonDouble(simulatedDurationS)
            << ", \"actualControlHz\": " << formatJsonDouble(actualControlHz)
            << ", \"wallElapsedS\": " << formatJsonDouble(wallElapsed.count() * 1.0e-9)
            << ", \"termination\": " << jsonString(terminationReason)
            << ", \"telemetryNavigationSampleBatches\": " << sampleBatches
            << ", \"clock\": {\"epoch\": " << clockEpoch << ", \"totalAdvancedS\": "
            << formatJsonDouble(totalAdvanced.count() * 1.0e-9) << ", \"advanceCount\": " << advanceCount
            << ", \"name\": " << jsonString(clock->name()) << "},\n";
    summary << "    \"tmf\": {\"zonesPerSide\": " << zonesPerSide
            << ", \"nominalHz\": " << formatJsonDouble(tmfNominalHz) << ", \"samples\": " << tmfStats.samples
            << ", \"samplingGrid\": \"control_period\", \"meanIntervalMs\": "
            << jsonOptionalDouble(tmfStats.meanIntervalMs)
            << ", \"minIntervalMs\": " << jsonOptionalDouble(tmfStats.minIntervalMs)
            << ", \"maxIntervalMs\": " << jsonOptionalDouble(tmfStats.maxIntervalMs)
            << ", \"actualHz\": " << jsonOptionalDouble(tmfStats.actualHz) << "}},\n";
    summary << "  \"events\": {\"generated\": " << generatedEvents << ", \"delivered\": " << deliveredEvents
            << ", \"pendingAtEnd\": " << pending.size() << ", \"recorded\": " << recordedEvents
            << ", \"submitRejected\": " << submitRejected
            << ", \"byType\": {\"telemetry\": " << deliveredTelemetry
            << ", \"navigation\": " << deliveredNavigation << ", \"tmf\": " << deliveredTmf << "}},\n";
    summary << "  \"egoLibrary\": " << jsonStringOrNull(options.egoLibrary) << ",\n";
    summary << "  \"avoidanceEnabled\": " << (config.algorithm.avoidance.enabled ? "true" : "false") << ",\n";
    summary << "  \"counters\": ";
    writeRuntimeCounters(summary, counters);
    summary << ",\n";
    summary << "  \"commands\": {\"gateAccepted\": " << acceptedCommands
            << ", \"gateSent\": " << sentCommands << ", \"sinkSent\": " << sinkSentCount
            << ", \"sinkClosed\": " << jsonBool(sinkClosed)
            << ", \"plantAccepted\": " << plantAcceptedCommands
            << ", \"plantStale\": " << plantStaleCommands
            << ", \"plantHistorySize\": " << plantHistorySize
            << ", \"plantLastRejectReason\": " << jsonString(plantLastRejectReason) << "},\n";
    summary << "  \"plant\": {\"truth\": {\"timeNs\": " << finalTruth.time.nanoseconds()
            << ", \"positionEnuM\": " << formatJsonVector3(finalTruth.positionEnuM)
            << ", \"velocityEnuMps\": " << formatJsonVector3(finalTruth.velocityEnuMps)
            << ", \"yawEnuRad\": " << formatJsonDouble(finalTruth.yawEnuRad)
            << ", \"armed\": " << jsonBool(finalTruth.armed)
            << ", \"offboard\": " << jsonBool(finalTruth.offboard)
            << ", \"landed\": " << jsonBool(finalTruth.landed)
            << ", \"restartEpoch\": " << finalTruth.restartEpoch << "}},\n";
    summary << "  \"runtimeLastError\": " << jsonString(runtimeLastError) << ",\n";
    summary << "  \"criteria\": {\"sessionComplete\": " << jsonBool(sessionComplete)
            << ", \"missionCompleted\": " << jsonBool(missionCompleted)
            << ", \"landedAfterFlight\": " << jsonBool(landedAfterFlight)
            << ", \"disarmedAtEnd\": " << jsonBool(disarmedAtEnd)
            << ", \"collisionSamplesZero\": " << jsonBool(collisionFree)
            << ", \"allMet\": " << jsonBool(allCriteriaMet) << ", \"summary\": " << jsonString(criteriaSummary)
            << "},\n";
    summary << "  \"complete\": " << jsonBool(allCriteriaMet) << ",\n";
    summary << "  \"exitCode\": " << exitCode << ",\n";
    summary << "  \"exitReason\": " << jsonString(exitReason) << ",\n";
    summary << "  \"loopError\": " << jsonStringOrNull(loopErrorMessage) << ",\n";
    summary << "  \"writeFailure\": " << jsonStringOrNull(outputWriteError) << ",\n";
    summary << "  \"outputs\": {\"replay\": " << jsonString(replayPath.string())
            << ", \"commands\": " << jsonString(commandsPath.string())
            << ", \"summary\": " << jsonString(summaryPath.string())
            << ", \"log\": "
            << jsonString((std::filesystem::path(layout.logDirectory) / layout.logFileName).string())
            << ", \"replayEvents\": " << recordedEvents << "},\n";
    summary << "  \"replayMetadata\": {\"schema\": " << jsonString(metadata.schema)
            << ", \"recordedAtWall\": " << jsonString(metadata.recordedAtWall)
            << ", \"vehicleId\": " << metadata.vehicleId
            << ", \"platform\": " << jsonString(metadata.platform)
            << ", \"applicationMode\": " << jsonString(metadata.applicationMode)
            << ", \"gitBaseline\": " << jsonString(metadata.gitBaseline)
            << ", \"gitDirty\": " << jsonString(metadata.gitDirty)
            << ", \"submoduleStatus\": " << jsonString(metadata.submoduleStatus)
            << ", \"buildType\": " << jsonString(metadata.buildType)
            << ", \"calibrationVersion\": " << jsonString(metadata.calibrationVersion)
            << ", \"missionName\": " << jsonString(metadata.missionName)
            << ", \"scenario\": " << jsonString(metadata.scenario)
            << ", \"timeSource\": " << jsonString(metadata.timeSource)
            << ", \"inputSource\": " << jsonString(metadata.inputSource) << "}\n";
    summary << "}\n";

    std::string summaryWriteError;
    std::string error;
    if (!writeTextFile(summaryPath, summary.str(), error)) {
        summaryWriteError = error;
        std::cerr << "output error / 输出错误: failed to write simulation-summary.json: " << summaryWriteError
                  << "\n";
    }
    if (!summaryWriteError.empty()) {
        exitCode = 1;
    }

    std::cout << "simulation " << (exitCode == 0 ? "complete" : "failed") << ": exitCode=" << exitCode
              << " session=" << toString(finalState) << " mission=" << toString(finalMission.state)
              << " criteria={" << criteriaSummary << "}" << " ticks=" << controlTicks
              << " simulatedDurationS=" << formatJsonDouble(simulatedDurationS)
              << " tmfSamples=" << tmfStats.samples << " commands=" << sinkSentCount
              << " outputDir=" << layout.outputDirectory << "\n";
    if (exitCode != 0) {
        std::cerr << "simulation result: exitCode=" << exitCode << " reason=" << exitReason;
        if (!finalMission.reason.empty()) {
            std::cerr << " missionReason=" << finalMission.reason;
        }
        if (!runtimeLastError.empty()) {
            std::cerr << " runtimeLastError=" << runtimeLastError;
        }
        if (!loopErrorMessage.empty()) {
            std::cerr << " loopError=" << loopErrorMessage;
        }
        if (!outputWriteError.empty()) {
            std::cerr << " outputWriteError=" << outputWriteError;
        }
        if (!summaryWriteError.empty()) {
            std::cerr << " summaryWriteError=" << summaryWriteError;
        }
        std::cerr << "\n";
    }
    return exitCode;
}

}  // namespace boomBirds::app
