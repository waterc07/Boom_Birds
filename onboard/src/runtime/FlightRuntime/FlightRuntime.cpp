#include "runtime/FlightRuntime/FlightRuntime.hpp"

#include "hal/common/mavros/MavrosSetpointMapper.hpp"
#include "navigation/mapping/ObstacleMap.hpp"
#include "navigation/mapping/TofEchoProjection.hpp"
#include "navigation/planning/AvoidanceSupervisor.hpp"
#include "navigation/planning/EgoDetour.hpp"
#include "perception/tof/TmfCapturePose.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace boomBirds {
namespace {

bool isBlockingGuard(ForwardGuardStatus status) {
    return status == ForwardGuardStatus::Obstacle || status == ForwardGuardStatus::InvalidData ||
           status == ForwardGuardStatus::Stale;
}

bool isLandingPhase(MissionPhase phase) {
    return phase == MissionPhase::Landing || phase == MissionPhase::WaitDisarm;
}

const char* flightPhaseForMission(MissionPhase phase) {
    switch (phase) {
        case MissionPhase::Takeoff:
        case MissionPhase::Transit: return "out";
        case MissionPhase::Hold: return "hold";
        case MissionPhase::Landing: return "land";
        case MissionPhase::WaitDisarm: return "cut";
        default: return nullptr;
    }
}

}  // namespace

FlightRuntime::FlightRuntime(FlightRuntimeOptions options)
    : options_(std::move(options)),
      clock_(options_.clock),
      sink_(options_.sink),
      inputQueue_(1024, OverflowPolicy::RejectNewest),
      navigationQueue_(256, OverflowPolicy::RejectNewest),
      missionCommandQueue_(16, OverflowPolicy::RejectNewest) {
    if (!clock_) {
        throw std::invalid_argument("FlightRuntime requires a clock");
    }
    if (!sink_) {
        throw std::invalid_argument("FlightRuntime requires a command sink");
    }
    if (!options_.missionSource) {
        throw std::invalid_argument("FlightRuntime requires a mission source");
    }
}

FlightRuntime::~FlightRuntime() {
    stop();
}

Status FlightRuntime::initialize() {
    if (initialized_) {
        return Status::ok();
    }
    const auto& cfg = options_.config;
    const SinkCapabilities capabilities = sink_->capabilities();
    if (options_.mode == config::ApplicationMode::Replay) {
        if (cfg.output.authorization != config::OutputAuthorization::DryRun ||
            capabilities.kind != SinkKind::Recording || capabilities.isRealHardware) {
            return Status::error("replay mode requires dry_run authorization and a recording sink; real output is forbidden");
        }
    } else if (options_.mode == config::ApplicationMode::Simulation) {
        if (cfg.output.authorization != config::OutputAuthorization::SimulationOnly ||
            capabilities.kind != SinkKind::Simulation || capabilities.isRealHardware) {
            return Status::error("simulation mode requires simulation_only authorization and a simulation sink");
        }
    } else {
        if (cfg.output.authorization == config::OutputAuthorization::SimulationOnly) {
            return Status::error("onboard mode must not use simulation_only output authorization");
        }
        if (cfg.output.authorization == config::OutputAuthorization::RealHardware) {
            // P1-8：CLI 显式授权也在运行时层强制，不能只靠 OnboardDriver 入口检查。
            if (!cfg.allowRealOutput) {
                return Status::error("real hardware output requires explicit --allow-real-output authorization");
            }
            if (!cfg.output.hardwareVerified || capabilities.kind != SinkKind::Mavros ||
                !capabilities.isRealHardware) {
                return Status::error("real hardware output requires hardware_verified=true and a MAVROS sink");
            }
        } else if (capabilities.kind == SinkKind::Mavros || capabilities.isRealHardware) {
            return Status::error("dry_run authorization must not use a real hardware sink");
        }
    }
    if (cfg.output.expectedProducerId == 0) {
        return Status::error("output.expected_producer_id must be non-zero");
    }
    if (cfg.algorithm.timing.controlPeriod <= ZERO_DURATION) {
        return Status::error("algorithm.timing.control_period_ms must be > 0");
    }
    if (!cfg.sensor.tofMount.offsetBodyFluM.has_value()) {
        return Status::error("TMF mount calibration is missing: calibration_file must provide tof_mount.offset_body_flu_m");
    }
    const auto level = parseLogLevel(cfg.logging.level);
    if (!level) {
        return Status::error("invalid logging.level: " + cfg.logging.level);
    }
    if (cfg.logging.queueCapacity == 0) {
        return Status::error("logging.queue_capacity must be > 0");
    }

    tmfGeometry_ = std::make_unique<Tmf8829Geometry>(cfg.sensor.tmf, *cfg.sensor.tofMount.offsetBodyFluM);
    tmfProcessor_ = std::make_unique<Tmf8829Processor>(cfg.sensor.tmf);
    guard_ = std::make_unique<ForwardGuard>(cfg.algorithm.guard, *tmfGeometry_, cfg.algorithm.timing.tmfFreshness);
    if (!options_.egoLibrary.empty() && (!options_.manualMode || options_.mode == config::ApplicationMode::Onboard ||
                                         !cfg.algorithm.avoidance.enabled)) {
        return Status::error("EGO requires manual simulation/replay with avoidance enabled");
    }
    if (cfg.algorithm.avoidance.enabled) {
        try {
            echoProjector_ = std::make_unique<navigation::EchoProjector>(tmfGeometry_->rays(),
                                                                        tmfGeometry_->offsetBodyFluM());
            const navigation::EchoGridResolution resolution = tmfGeometry_->zonesPerSide() == 16
                                                                  ? navigation::EchoGridResolution::Sparse16
                                                                  : navigation::EchoGridResolution::Dense32;
            // 旧 crossSection/energySweep（CAD 静态表面/灯靶扫掠）未迁：静态表面为空，不回退读取
            // 旧 CAD 或仿真真值；空/丢区不得视为净空，Guard/ObstaclePolicy 仍按各自语义 fail-closed。
            obstacleMap_ = std::make_unique<navigation::ObstacleMap>(std::vector<Vec2>{}, resolution);
            navigation::DetourPlanner planner;
            if (!options_.egoLibrary.empty()) {
                detourPlanner_ = navigation::loadEgoDetourPlanner(options_.egoLibrary);
                planner = [this](const navigation::DetourRequest& request) {
                    incrementCounter(&RuntimeCounters::detourRequests);
                    pendingDetour_ = request;
                    return navigation::DetourPlanResult{navigation::DetourPlanStatus::Pending, {}, {}};
                };
            }
            avoidance_ = std::make_unique<navigation::AvoidanceSupervisor>(navigation::AvoidanceConfig{},
                                                                           std::move(planner));
        } catch (const std::exception& error) {
            return Status::error(std::string("navigation avoidance initialization failed: ") + error.what());
        }
    }

    Logger::Config loggerConfig;
    loggerConfig.directory = cfg.logging.directory;
    loggerConfig.fileName = options_.logFileName;
    loggerConfig.queueCapacity = cfg.logging.queueCapacity;
    loggerConfig.console = cfg.logging.console;
    loggerConfig.minLevel = *level;
    loggerConfig.flushTimeout = cfg.logging.flushTimeout;
    logger_ = std::make_unique<Logger>(loggerConfig, clock_);
    Status loggerStatus = logger_->start();
    if (!loggerStatus.isOk()) {
        return Status::error("logger start failed: " + loggerStatus.message());
    }

    missionManager_ = std::make_unique<MissionManager>(std::move(options_.missionSource));
    if (options_.recoveryStep && (!options_.manualMode || options_.mode == config::ApplicationMode::Onboard ||
                                  options_.tagReplay)) {
        return Status::error("recovery evidence requires a manual simulation or replay");
    }
    if (options_.tagStep && !options_.tagReplay) {
        return Status::error("tag input requires tag mission configuration");
    }
    if (options_.tagReplay) {
        if (!options_.manualMode || options_.mode == config::ApplicationMode::Onboard ||
            (options_.mode == config::ApplicationMode::Simulation && !options_.tagStep) ||
            !options_.tagReplay->velocityMode) {
            return Status::error("tag input requires manual velocity simulation or replay");
        }
        missionManager_->configureTagReplay(*options_.tagReplay);
    }
    scheduler_ = std::make_unique<TaskScheduler>(clock_, options_.manualMode);
    if (!scheduler_->addEvent("input", [this] { std::shared_lock<std::shared_mutex> callbackLock(callbackMutex_); if (stopping_) return; inputStep(); })) {
        return Status::error("failed to register input task");
    }
    if (!scheduler_->addEvent("navigation", [this] { std::shared_lock<std::shared_mutex> callbackLock(callbackMutex_); if (stopping_) return; navigationStep(); })) {
        return Status::error("failed to register navigation task");
    }
    const auto control = [this] {
        std::shared_lock<std::shared_mutex> callbackLock(callbackMutex_);
        if (!stopping_) {
            controlStep();
        }
    };
    const bool registered = options_.tagReplay && !options_.tagStep
                                ? scheduler_->addEvent("control", control)
                                : scheduler_->addPeriodic("control", cfg.algorithm.timing.controlPeriod, control);
    if (!registered) {
        return Status::error("failed to register control task");
    }
    if (!scheduler_->addEvent("output", [this] { std::shared_lock<std::shared_mutex> callbackLock(callbackMutex_); if (stopping_) return; outputStep(); })) {
        return Status::error("failed to register output task");
    }
    if (!scheduler_->addBackground("background", cfg.algorithm.timing.backgroundPeriod,
                                   [this] { std::shared_lock<std::shared_mutex> callbackLock(callbackMutex_); if (stopping_) return; backgroundStep(); })) {
        return Status::error("failed to register background task");
    }

    HealthMonitorConfig healthConfig;
    healthConfig.loggerCheck = [this] { return logger_->healthStatus(); };
    healthMonitor_ = std::make_unique<HealthMonitor>(*scheduler_, healthConfig);

    initialized_ = true;
    log(LogLevel::Info, "runtime", "runtime initialized: mode=" +
                                     std::string(config::toString(options_.mode)) +
                                     " tmfZones=" + std::to_string(cfg.sensor.tmf.zonesPerSide) +
                                     " controlPeriodMs=" +
                                     std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
                                                        cfg.algorithm.timing.controlPeriod)
                                                        .count()));
    return Status::ok();
}

Status FlightRuntime::start() {
    if (!initialized_) {
        return Status::error("runtime not initialized");
    }
    if (stopping_) {
        return Status::error("runtime already stopped; recreate the runtime instance");
    }
    if (started_) {
        return Status::ok();
    }
    Status status = scheduler_->start();
    if (!status.isOk()) {
        return status;
    }
    started_ = true;
    return Status::ok();
}

void FlightRuntime::stop() {
    if (!initialized_) {
        return;
    }
    bool expected = false;
    if (!stopping_.compare_exchange_strong(expected, true)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(sessionMutex_);
        if (gate_) {
            gate_->cancel("runtime_stopped");
        }
        if (session_ && session_->active()) {
            session_->fail("runtime_stopped");
        }
    }
    if (scheduler_) {
        scheduler_->stop();
    }
    // 调度器在超时后会 detach 工作线程；回调持有 shared 生命周期锁，
    // 这里取得独占锁以等待最后一个在途回调退出，再销毁其捕获的成员。
    {
        std::unique_lock<std::shared_mutex> lifecycleLock(callbackMutex_);
    }
    started_ = false;
    if (sink_) {
        sink_->close();
    }
    if (logger_) {
        logger_->log(LogLevel::Info, "runtime", "runtime stopping", LogContext{0, config::kVehicleId, "runtime", clock_->now()});
        logger_->stop();
    }
}

bool FlightRuntime::isRunning() const {
    return started_.load() && scheduler_ && scheduler_->isRunning();
}

std::size_t FlightRuntime::poll() {
    if (!options_.manualMode || !started_ || stopping_) {
        return 0;
    }
    const auto tasks = scheduler_->poll();
    if (pendingDetour_) {
        // 搜索仅占手动驱动线程的墙钟时间，不持有会话锁，不推进业务时钟。
        auto request = std::move(*pendingDetour_);
        pendingDetour_.reset();
        if (avoidance_->detourPending()) {
            auto result = detourPlanner_(request);
            avoidance_->provideDetourResult(clock_->now(), result.path);
        }
    }
    return tasks;
}

std::optional<TagTaskOutput> FlightRuntime::manualTagDecision() const {
    if (!options_.manualMode || !options_.tagReplay || !started_) {
        return std::nullopt;
    }
    return missionManager_->tagDecision();
}

TagTaskOutput FlightRuntime::pollTagReplay(TagTaskInput input) {
    if (!options_.tagReplay || options_.tagStep || !started_ || stopping_ || input.now != clock_->now()) {
        throw std::logic_error("invalid tag replay tick");
    }
    currentTagInput_ = std::move(input);
    scheduler_->notify("control");
    poll();
    currentTagInput_.reset();
    const auto& decision = missionManager_->tagDecision();
    if (!decision) {
        throw std::runtime_error("tag task did not run: " + missionManager_->reason());
    }
    return *decision;
}

bool FlightRuntime::submitTelemetry(VehicleTelemetry telemetry) {
    if (!started_ || stopping_) {
        return false;
    }
    InputEvent event;
    event.type = InputEvent::Type::Telemetry;
    event.payload = std::move(telemetry);
    const RuntimeTime now = clock_->now();
    DataHeader header;
    header.sampleTime = now;
    header.receiveTime = now;
    header.publishTime = now;
    header.epoch = clock_->epoch();
    header.valid = true;
    if (!inputQueue_.push(std::move(event), header)) {
        incrementCounter(&RuntimeCounters::inputDropped);
        return false;
    }
    scheduler_->notify("input");
    return true;
}

bool FlightRuntime::submitNavigation(NavigationState navigation) {
    if (!started_ || stopping_) {
        return false;
    }
    InputEvent event;
    event.type = InputEvent::Type::Navigation;
    event.payload = std::move(navigation);
    const RuntimeTime now = clock_->now();
    DataHeader header;
    header.sampleTime = now;
    header.receiveTime = now;
    header.publishTime = now;
    header.epoch = clock_->epoch();
    header.valid = true;
    if (!inputQueue_.push(std::move(event), header)) {
        incrementCounter(&RuntimeCounters::inputDropped);
        return false;
    }
    scheduler_->notify("input");
    return true;
}

bool FlightRuntime::submitTmf(TmfRawFrame frame) {
    if (!started_ || stopping_) {
        return false;
    }
    InputEvent event;
    event.type = InputEvent::Type::Tmf;
    event.payload = std::move(frame);
    const RuntimeTime now = clock_->now();
    DataHeader header;
    header.sampleTime = now;
    header.receiveTime = now;
    header.publishTime = now;
    header.epoch = clock_->epoch();
    header.valid = true;
    if (!inputQueue_.push(std::move(event), header)) {
        incrementCounter(&RuntimeCounters::inputDropped);
        return false;
    }
    scheduler_->notify("input");
    return true;
}

bool FlightRuntime::submitMissionCommand(MissionCommand command) {
    if (!started_ || stopping_) {
        return false;
    }
    const RuntimeTime now = clock_->now();
    DataHeader header;
    header.sampleTime = now;
    header.receiveTime = now;
    header.publishTime = now;
    header.epoch = clock_->epoch();
    header.valid = true;
    if (!missionCommandQueue_.push(std::move(command), header)) {
        incrementCounter(&RuntimeCounters::inputDropped);
        recordError("mission command queue overflow");
        return false;
    }
    scheduler_->notify("input");
    return true;
}

void FlightRuntime::incrementCounter(std::uint64_t RuntimeCounters::*counter) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    ++(counters_.*counter);
}

void FlightRuntime::recordError(const std::string& error) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    lastError_ = error;
}

void FlightRuntime::log(LogLevel level, const std::string& module, const std::string& message,
                        std::uint64_t sessionId, const std::string& task) {
    if (!logger_) {
        return;
    }
    LogContext context;
    context.sessionId = sessionId;
    context.vehicleId = config::kVehicleId;
    context.task = task;
    context.runtimeTime = clock_->now();
    logger_->log(level, module, message, context);
}

void FlightRuntime::inputStep() {
    if (stopping_) {
        return;
    }
    auto batch = inputQueue_.popBatch();
    for (auto& sample : batch) {
        incrementCounter(&RuntimeCounters::inputEvents);
        InputEvent& event = sample.value;
        try {
            switch (event.type) {
                case InputEvent::Type::Telemetry:
                    processTelemetry(std::get<VehicleTelemetry>(std::move(event.payload)));
                    break;
                case InputEvent::Type::Navigation:
                    processNavigation(std::get<NavigationState>(std::move(event.payload)));
                    break;
                case InputEvent::Type::Tmf:
                    processTmf(std::get<TmfRawFrame>(std::move(event.payload)));
                    break;
                case InputEvent::Type::Mission:
                    if (!missionCommandQueue_.push(std::get<MissionCommand>(std::move(event.payload)),
                                                   sample.header)) {
                        recordError("mission command queue overflow");
                    }
                    break;
            }
        } catch (const std::exception& error) {
            recordError(std::string("input processing error: ") + error.what());
            log(LogLevel::Error, "input", std::string("input processing error: ") + error.what(), 0, "input");
        }
    }
}

void FlightRuntime::processTelemetry(VehicleTelemetry telemetry) {
    const RuntimeTime now = clock_->now();
    if (telemetry.header.epoch != clock_->epoch()) {
        incrementCounter(&RuntimeCounters::rejectedEpochInputs);
        return;
    }
    if (telemetry.header.valid &&
        (!isFinite(telemetry.attitudeBodyFluToWorldEnu) || !telemetry.attitudeBodyFluToWorldEnu.coeffs().allFinite())) {
        telemetry.header.valid = false;
    }
    telemetry.header.publishTime = now;
    try {
        telemetryBus_.publish(telemetry, telemetry.header);
    } catch (const std::exception& error) {
        recordError(std::string("telemetry publish error: ") + error.what());
    }
}

void FlightRuntime::processNavigation(NavigationState navigation) {
    const RuntimeTime now = clock_->now();
    DataHeader header;
    header.sampleTime = navigation.header.sampleTime;
    header.receiveTime = navigation.header.receiveTime;
    header.publishTime = now;
    header.epoch = navigation.header.epoch;
    header.valid = true;
    if (!navigationQueue_.push(std::move(navigation), header)) {
        incrementCounter(&RuntimeCounters::inputDropped);
        recordError("navigation queue overflow");
        return;
    }
    scheduler_->notify("navigation");
}

void FlightRuntime::processTmf(TmfRawFrame frame) {
    const RuntimeTime now = clock_->now();
    if (frame.header.epoch != clock_->epoch()) {
        incrementCounter(&RuntimeCounters::rejectedEpochInputs);
        return;
    }
    // 同一 epoch 内 TMF sampleTime 必须严格递增：重复/回退帧不再刷新 Guard。
    if (lastTmfEpoch_.has_value() && *lastTmfEpoch_ == frame.header.epoch) {
        if (lastTmfSampleTime_.has_value() && frame.header.sampleTime <= *lastTmfSampleTime_) {
            incrementCounter(&RuntimeCounters::rejectedOutOfOrderTmf);
            log(LogLevel::Warn, "tmf", "rejected non-monotonic TMF sample", 0, "input");
            return;
        }
    } else {
        // 新 clock epoch：重置 TMF 单调基准，旧代际帧已在上方按 epoch 拒绝。
        lastTmfEpoch_ = frame.header.epoch;
        lastTmfSampleTime_.reset();
    }
    TmfObservation observation;
    try {
        observation = tmfProcessor_->process(frame);
    } catch (const std::exception& error) {
        incrementCounter(&RuntimeCounters::malformedTmfFrames);
        recordError(std::string("malformed TMF frame: ") + error.what());
        log(LogLevel::Warn, "tmf", std::string("malformed TMF frame dropped: ") + error.what(), 0, "input");
        return;
    }
    observation.header.publishTime = now;
    const DataHeader header = observation.header;
    try {
        tmfBus_.publish(std::move(observation), header);
        lastTmfSampleTime_ = frame.header.sampleTime;
    } catch (const std::exception& error) {
        incrementCounter(&RuntimeCounters::malformedTmfFrames);
        recordError(std::string("TMF publish error: ") + error.what());
    }
}

void FlightRuntime::navigationStep() {
    if (stopping_) {
        return;
    }
    const RuntimeTime now = clock_->now();
    auto batch = navigationQueue_.popBatch();
    for (auto& sample : batch) {
        NavigationState navigation = std::move(sample.value);
        DataHeader header = navigation.header;
        if (header.epoch != clock_->epoch()) {
            incrementCounter(&RuntimeCounters::rejectedEpochInputs);
            continue;
        }
        bool valid = header.valid && isFinite(navigation.positionEnuM) && isFinite(navigation.velocityEnuMps) &&
                     std::isfinite(navigation.yawEnuRad) && isFinite(navigation.attitudeBodyFluToWorldEnu);
        if (!valid) {
            header.valid = false;
            header.publishTime = now;
            navigation.header = header;
            try {
                navigationBus_.push(std::move(navigation), header);
            } catch (const std::exception& error) {
                recordError(std::string("navigation publish error: ") + error.what());
            }
            continue;
        }
        if (lastNavSampleTime_.has_value() && lastNavEpoch_.has_value() && *lastNavEpoch_ == header.epoch) {
            if (header.sampleTime <= *lastNavSampleTime_) {
                recordError("rejected non-monotonic navigation sample");
                log(LogLevel::Warn, "navigation", "rejected non-monotonic navigation sample", 0, "navigation");
                continue;
            }
        }
        if (!lastNavEpoch_.has_value() || *lastNavEpoch_ != header.epoch) {
            lastNavEpoch_ = header.epoch;
            lastNavSampleTime_.reset();
        }
        lastNavSampleTime_ = header.sampleTime;
        header.publishTime = now;
        header.valid = true;
        navigation.header = header;
        try {
            navigationBus_.push(std::move(navigation), header);
        } catch (const std::exception& error) {
            recordError(std::string("navigation publish error: ") + error.what());
        }
    }
}

StateSnapshot FlightRuntime::buildSnapshot(RuntimeTime now) {
    StateSnapshot snapshot;
    snapshot.cycleTime = now;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        snapshot.cycleIndex = counters_.controlCycles;
    }

    if (auto telemetry = telemetryBus_.readLatest()) {
        snapshot.hasTelemetry = true;
        snapshot.telemetry = telemetry->value;
        snapshot.telemetry.header = telemetry->header;
        if (!snapshot.telemetry.header.valid) {
            snapshot.issues.push_back("telemetry invalid");
        }
    } else {
        snapshot.issues.push_back("no telemetry");
        snapshot.telemetry.header = DataHeader{};
        snapshot.telemetry.header.valid = false;
    }

    const auto history = navigationBus_.snapshot();
    if (!history.empty()) {
        snapshot.hasNavigation = true;
        snapshot.navigation = history.back().value;
        snapshot.navigation.header = history.back().header;
        if (!snapshot.navigation.header.valid) {
            snapshot.issues.push_back("navigation invalid");
        }
    } else {
        snapshot.issues.push_back("no navigation");
        snapshot.navigation.header = DataHeader{};
        snapshot.navigation.header.valid = false;
    }

    if (auto tmf = tmfBus_.readLatest()) {
        if (tmf->header.epoch != clock_->epoch()) {
            // 时钟跳变/重置后，总线中旧 epoch 的 TMF 立即失效：不得在新鲜窗口内继续作为
            // Clear/NoTarget 依据。按“过期 TMF”处理（Stale），由 Guard 阻塞。
            snapshot.hasTmf = false;
            snapshot.tmfIsNew = false;
            snapshot.tmfInputState = TmfInputState::Stale;
            snapshot.tmf = TmfObservation{};
            snapshot.tmf.header.valid = false;
            snapshot.tmf.header.epoch = tmf->header.epoch;
            snapshot.tmf.header.sampleTime =
                now - options_.config.algorithm.timing.tmfFreshness - Duration{1};
            // 新 epoch 首帧即使沿用旧 sequence 也应按新帧处理（G-08）。
            lastTmfBusSequence_ = 0;
            snapshot.issues.push_back("tmf epoch mismatch");
        } else {
            snapshot.hasTmf = true;
            snapshot.tmf = tmf->value;
            snapshot.tmf.header = tmf->header;
            snapshot.tmfIsNew = tmf->header.sequence != lastTmfBusSequence_;
            lastTmfBusSequence_ = tmf->header.sequence;
            snapshot.tmfInputState = classifyTmfInput(snapshot.tmf, snapshot.tmfIsNew, now,
                                                      options_.config.algorithm.timing.tmfFreshness);
        }
    } else {
        snapshot.hasTmf = false;
        snapshot.tmfIsNew = false;
        snapshot.tmfInputState = TmfInputState::Stale;
        snapshot.tmf = TmfObservation{};
        snapshot.tmf.header.valid = false;
        snapshot.tmf.header.sampleTime =
            now - options_.config.algorithm.timing.tmfFreshness - Duration{1};
        snapshot.issues.push_back("no tmf data");
    }
    if (snapshot.hasTmf && snapshot.tmfInputState != TmfInputState::Stale &&
        snapshot.tmf.status != TmfFrameStatus::InvalidMeasurement && snapshot.hasNavigation &&
        snapshot.navigation.header.sampleTime <= now) {
        snapshot.tmfCapture = tmfCapturePose(history, snapshot.tmf.header);
    }
    snapshot.missionId = missionManager_->missionId();
    return snapshot;
}

void FlightRuntime::rotateSessionForMission(std::uint64_t missionId) {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    if (gate_) {
        gate_->cancel("mission_replaced");
    }
    session_ = std::make_shared<FlightSession>(nextSessionId_++, options_.config.algorithm.timing.telemetryStall,
                                               options_.config.output.futureTolerance);
    gate_ = std::make_shared<OutputGate>(options_.config.output, sink_);
    velocityController_ = std::make_unique<VelocityController>(options_.config.algorithm.velocity);
    commandSequence_ = 0;
    velocityUnavailableSince_.reset();  // 新会话/新任务不继承上一会话的速度未就绪计时（R6-02）
    if (avoidance_) {
        pendingDetour_.reset();
        avoidance_->reset();  // 新任务不继承旧航段重试预算/闭锁/待规划状态
    }
    if (obstacleMap_) {
        obstacleMap_->reset();
        lastMappedTmfSequence_ = 0;
        mapClockEpoch_.reset();
        mapFrameEpoch_.reset();
    }
    lastBegunTelemetrySequence_ = 0;
    lastObservedNavigationBusSequence_ = 0;
    lastSeenTransitionCount_ = 0;
    activeMissionId_ = missionId;
    sessionStartedForMission_ = true;
    log(LogLevel::Info, "runtime",
        "new mission id=" + std::to_string(missionId) + " session=" + std::to_string(session_->sessionId()),
        session_->sessionId(), "control");
}

FlightRuntime::AvoidanceOutcome FlightRuntime::applyNavigationAvoidance(
    MissionReference reference, const MissionReference& missionReference, StateSnapshot& snapshot,
    const ForwardGuardResult& guardResult, RuntimeTime now) {
    AvoidanceOutcome outcome;
    outcome.reference = reference;
    if (!avoidance_ || !echoProjector_) {
        return outcome;
    }
    const NavigationState& navigation = snapshot.navigation;
    std::vector<Vec2> cloud;
    if (snapshot.tmfCapture && guardResult.status != ForwardGuardStatus::InvalidData &&
        guardResult.status != ForwardGuardStatus::Stale) {
        const auto& capture = *snapshot.tmfCapture;
        navigation::EchoProjectionInput projection;
        projection.axialDepthM.reserve(snapshot.tmf.axialDepthM.size());
        for (const float depth : snapshot.tmf.axialDepthM) {
            const double value = static_cast<double>(depth);
            projection.axialDepthM.push_back(std::isfinite(value) ? value : std::numeric_limits<double>::infinity());
        }
        projection.sensorPositionEnuM = capture.positionEnuM.head<2>();
        projection.bodyFluToWorldEnu = capture.attitudeBodyFluToWorldEnu.normalized().toRotationMatrix();
        projection.yawEnuRad = capture.yawEnuRad;
        projection.velocityEnuMps = capture.velocityEnuMps.head<2>();
        // 目标/走廊用任务真实目标（missionReference），不是 guard/避障保持后的 effective 位置；
        // 否则目标距离恒为 0 会触发旧 suppressBrake 规则而漏掉前方障碍。
        projection.targetEnuM = missionReference.targetPositionEnuM.head<2>();
        projection.docking = missionReference.docking;
        projection.includeBoundary = true;
        const navigation::EchoProjectionResult projected = echoProjector_->project(projection);
        if (projected.status.ok()) {
            cloud = projected.projection.cloudEnuM;
            // TMF 可先于右侧导航邻帧到达。按首次成功配对去重，避免漏记或重复推进航迹。
            if (obstacleMap_ && lastMappedTmfSequence_ != snapshot.tmf.header.sequence) {
                if (mapClockEpoch_ != capture.header.epoch || mapFrameEpoch_ != capture.frameResetEpoch) {
                    obstacleMap_->reset();
                    mapClockEpoch_ = capture.header.epoch;
                    mapFrameEpoch_ = capture.frameResetEpoch;
                }
                navigation::EchoObservation observation;
                observation.stampSeconds = static_cast<double>(snapshot.tmf.header.sampleTime.nanoseconds()) * 1.0e-9;
                observation.sensorPositionEnuM = capture.positionEnuM.head<2>();
                observation.cloudEnuM = cloud;
                if (projected.projection.boundary.size() == cloud.size()) {
                    observation.boundary = projected.projection.boundary;
                }
                const navigation::EchoUpdateResult update = obstacleMap_->update(observation);
                if (update.status.ok()) {
                    lastMappedTmfSequence_ = snapshot.tmf.header.sequence;
                    incrementCounter(&RuntimeCounters::obstacleMapUpdates);
                } else {
                    incrementCounter(&RuntimeCounters::obstacleProjectionErrors);
                }
            }
        } else {
            incrementCounter(&RuntimeCounters::obstacleProjectionErrors);
        }
    }

    navigation::ObstacleEvidence evidence =
        navigation::ObstacleEvidence::fromGuard(guardResult, snapshot.tmf.header.sampleTime, snapshot.tmfIsNew);
    evidence.obstacleCloudEnuM = cloud;
    navigation::AvoidanceInput input;
    input.now = now;
    input.navigation = navigation;
    input.obstacle = std::move(evidence);
    input.zonesPerSide =
        snapshot.tmf.zonesPerSide != 0 ? snapshot.tmf.zonesPerSide : options_.config.sensor.tmf.zonesPerSide;
    input.faultActive = false;
    const MissionPhase phase = missionManager_->phase();
    input.leg.stage = phase == MissionPhase::Hold      ? "hold"
                      : isLandingPhase(phase)          ? "home"
                      : missionManager_->returning()   ? "back_entry"
                                                       : "out";
    input.leg.index = static_cast<int>(missionManager_->waypointIndex());
    input.leg.returning = missionManager_->returning() || isLandingPhase(phase);
    input.leg.finalLeg = isLandingPhase(phase);
    input.leg.rtlRequested = input.leg.returning;
    input.leg.holdAngle = phase == MissionPhase::Hold;
    input.leg.turning = false;
    input.leg.goal = missionReference.targetPositionEnuM.head<2>();
    input.leg.home = missionManager_->definition().homePositionEnuM.head<2>();
    input.leg.approach = input.leg.home;
    input.leg.targetZ = missionReference.targetPositionEnuM.z();

    const auto& path = avoidance_->currentPath();
    const std::optional<Vec2> checkedWaypoint = path.empty() ? std::nullopt : std::optional<Vec2>(path.front());
    const navigation::AvoidanceDecision decision = avoidance_->step(input);
    bool waypointChanged = checkedWaypoint.has_value() && checkedWaypoint != decision.activeWaypoint;
    for (const auto& event : decision.events) {
        if (event.kind == navigation::AvoidanceEventKind::DetourFound) {
            incrementCounter(&RuntimeCounters::detourPlans);
        } else if (event.kind == navigation::AvoidanceEventKind::WaypointReached) {
            incrementCounter(&RuntimeCounters::detourWaypointsReached);
            waypointChanged = true;
        }
    }
    snapshot.avoidanceActive = true;
    snapshot.avoidanceMode = navigation::toString(decision.mode);
    snapshot.avoidanceReason = decision.reason;
    snapshot.obstacleCloudSize = cloud.size();

    if (decision.latched || decision.returnRequested) {
        // 旧实现 RTL/Retreat 由任务层执行；新栈尚无自动返航执行器，闭锁 fail-closed 并留给上层处理。
        incrementCounter(&RuntimeCounters::avoidanceLatched);
        outcome.faultReason =
            decision.returnRequested ? "avoidance_return_requested" : ("avoidance_latched_" + decision.reason);
        return outcome;
    }
    const bool hold = decision.mode == navigation::AvoidanceMode::Stop ||
                      decision.mode == navigation::AvoidanceMode::Retry ||
                      decision.mode == navigation::AvoidanceMode::Retreat ||
                      decision.stopTowardBrake || waypointChanged ||
                      (decision.mode == navigation::AvoidanceMode::Detour &&
                       (!checkedWaypoint || decision.activeWaypoint != checkedWaypoint ||
                        options_.egoLibrary.empty() || isBlockingGuard(guardResult.status)));
    if (hold || decision.allowedSpeedMps <= 0.0) {
        incrementCounter(&RuntimeCounters::avoidanceStops);
        outcome.reference.targetPositionEnuM = snapshot.navigation.positionEnuM;
        outcome.reference.targetVelocityEnuMps = Vec3::Zero();
        outcome.reference.targetAccelerationEnuMps2 = Vec3::Zero();
        return outcome;
    }
    // 切点周期先保持，下一周期 Guard 对新航向重新检查。监督器仍接收原始任务终点。
    if (!options_.egoLibrary.empty() && !isBlockingGuard(guardResult.status) &&
        (phase == MissionPhase::Transit || phase == MissionPhase::Takeoff)) {
        const Vec2 position = navigation.positionEnuM.head<2>();
        const Vec2 target = decision.activeWaypoint.value_or(missionReference.targetPositionEnuM.head<2>());
        const Vec2 delta = target - position;
        constexpr double LOOKAHEAD_M = 0.55;
        outcome.reference.targetPositionEnuM.head<2>() =
            position + delta * (LOOKAHEAD_M / std::max(LOOKAHEAD_M, delta.norm()));
    }
    // Clear/Slow：以旧 modeLimit/cruise_limit 作为任务级速度上限（不大于既有任务上限）。
    if (outcome.reference.maxCommandSpeedMps > 0.0) {
        outcome.reference.maxCommandSpeedMps =
            std::min(outcome.reference.maxCommandSpeedMps, decision.allowedSpeedMps);
    } else {
        outcome.reference.maxCommandSpeedMps = decision.allowedSpeedMps;
    }
    return outcome;
}

void FlightRuntime::controlStep() {
    if (stopping_) {
        return;
    }
    incrementCounter(&RuntimeCounters::controlCycles);
    const RuntimeTime now = clock_->now();
    auto& timing = options_.config.algorithm.timing;

    auto commands = missionCommandQueue_.popBatch();
    for (auto& commandSample : commands) {
        missionManager_->submit(std::move(commandSample.value));
        incrementCounter(&RuntimeCounters::missionCommands);
    }

    std::string outputFault;
    std::uint64_t outputFaultSessionId = 0;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        outputFault = pendingOutputFault_.reason;
        outputFaultSessionId = pendingOutputFault_.sessionId;
        pendingOutputFault_ = PendingOutputFault{};
    }

    StateSnapshot snapshot = buildSnapshot(now);
    MissionReference previousReference;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        previousReference = lastMissionReference_;
    }

    const auto evaluateGuard = [&](MissionReference target) {
        if (avoidance_ && !avoidance_->currentPath().empty() && !options_.egoLibrary.empty()) {
            target.targetPositionEnuM.head<2>() = avoidance_->currentPath().front();
        }
        return guard_->evaluateAtCapture(snapshot.tmf, snapshot.navigation, snapshot.tmfCapture, target, now,
                                         snapshot.tmfIsNew);
    };
    const ForwardGuardResult preGuard = evaluateGuard(previousReference);
    const MissionPhase phaseBefore = missionManager_->phase();
    bool preBlocked = isBlockingGuard(preGuard.status) && missionManager_->state() == MissionState::Active &&
                      !isLandingPhase(phaseBefore);
    bool sessionActiveBefore = false;
    {
        std::lock_guard<std::mutex> lock(sessionMutex_);
        sessionActiveBefore = session_ && session_->active();
    }

    std::optional<navigation::RecoveryDecision> recovery;
    if (options_.recoveryStep) {
        snapshot.guard = preGuard;
        snapshot.guardBlocked = preBlocked;
        if (avoidance_ && !avoidance_->currentPath().empty()) {
            snapshot.avoidanceMode = "detour";
        }
        recovery = options_.recoveryStep(snapshot);
        // 断流、失去 Offboard、意外上锁由原 FlightSession 处理，保留原终止原因。
        if (recovery->phase == navigation::RecoveryPhase::Idle || !outputFault.empty() ||
            (!snapshot.telemetry.offboard && recovery->phase != navigation::RecoveryPhase::Complete) ||
            (!snapshot.telemetry.armed && recovery->phase != navigation::RecoveryPhase::Complete)) {
            recovery.reset();
        }
    }
    if (options_.tagStep) {
        currentTagInput_ = options_.tagStep(snapshot, sentCommandCount(),
                                            velocityController_ && velocityController_->alignmentReady());
    }
    MissionReference reference = missionManager_->update(
        now, snapshot.navigation, snapshot.telemetry, sessionActiveBefore, preBlocked,
        currentTagInput_ ? &*currentTagInput_ : nullptr, recovery ? &*recovery : nullptr);
    const auto& tagDecision = missionManager_->tagDecision();
    const bool nativeLand = tagDecision && tagDecision->nativeLandConfirmed;
    const auto& definition = missionManager_->definition();
    // PX4 根据下降指令和运动状态判断接地。普通位置参考到达地面时速度会趋于零。
    // 仅显式配置的 SIH/SITL 任务维持下降参考，接地回读后由 WaitDisarm 停发。
    if (definition.px4SimLandingSpeedMps && config::isTestOnlyAuthorization(options_.config.output.authorization) &&
        missionManager_->phase() == MissionPhase::Landing && !definition.route && !definition.task && !recovery &&
        reference.header.valid && snapshot.hasNavigation &&
        (snapshot.navigation.positionEnuM - definition.homePositionEnuM).head<2>().norm() <=
            definition.positionToleranceM) {
        reference.maxCommandSpeedMps = std::min(*definition.px4SimLandingSpeedMps,
                                               options_.config.algorithm.velocity.maxCommandVelocityMps);
        reference.targetVelocityEnuMps.z() = -reference.maxCommandSpeedMps;
    }
    // guardBlocked 冻结进度并将位置置为当前位置。规划器要用未冻结的航点计算剩余距离。
    if (!recovery && !options_.egoLibrary.empty() && preBlocked && !definition.route &&
        missionManager_->waypointIndex() < definition.waypoints.size() &&
        (missionManager_->phase() == MissionPhase::Transit || missionManager_->phase() == MissionPhase::Takeoff)) {
        reference.targetPositionEnuM = definition.waypoints[missionManager_->waypointIndex()].positionEnuM;
    }
    const MissionState missionState = missionManager_->state();
    if (missionManager_->missionId() != activeMissionId_) {
        if (missionState == MissionState::Active) {
            rotateSessionForMission(missionManager_->missionId());
        } else {
            activeMissionId_ = missionManager_->missionId();
        }
    }

    std::vector<FlightSession::Transition> newTransitions;
    ForwardGuardResult guardResult;
    bool guardBlocked = false;
    bool outputPending = false;
    {
        std::lock_guard<std::mutex> lock(sessionMutex_);
        if (session_ && !session_->stopped() && !outputFault.empty() &&
            outputFaultSessionId == session_->sessionId()) {
            session_->fail(outputFault);
            if (missionManager_->state() == MissionState::Active) {
                missionManager_->fail(outputFault);
            }
            if (gate_) {
                gate_->cancel(outputFault);
            }
        }
        if (session_ && !session_->stopped() &&
            (missionManager_->state() == MissionState::Cancelled || missionManager_->state() == MissionState::Failed)) {
            const std::string reason = missionManager_->reason().empty() ? "mission_aborted" : missionManager_->reason();
            if (missionManager_->state() == MissionState::Cancelled) {
                session_->cancel(reason);
            } else {
                session_->fail(reason);
            }
            if (gate_) {
                gate_->cancel(reason);
            }
        }

        if (session_ && !session_->stopped()) {
            const bool telemetryFresh =
                snapshot.hasTelemetry && snapshot.telemetry.header.valid &&
                snapshot.telemetry.header.epoch == clock_->epoch() &&
                snapshot.telemetry.header.isFresh(now, timing.telemetryTimeout);
            if (telemetryFresh) {
                if (snapshot.telemetry.header.sequence != lastBegunTelemetrySequence_) {
                    lastBegunTelemetrySequence_ = snapshot.telemetry.header.sequence;
                    if (!session_->begin(snapshot.telemetry, nativeLand)) {
                        const std::string reason = session_->reason().empty() ? "telemetry_invalid" : session_->reason();
                        if (gate_) {
                            gate_->cancel(reason);
                        }
                        missionManager_->fail(reason);
                    }
                }
            } else if (session_->active()) {
                const std::string reason = !snapshot.hasTelemetry
                                               ? "telemetry_timeout"
                                               : (!snapshot.telemetry.header.valid ? "telemetry_invalid" : "telemetry_timeout");
                session_->fail(reason);
                if (gate_) {
                    gate_->cancel(reason);
                }
                missionManager_->fail(reason);
            }
        }

        bool navigationFresh = false;
        if (snapshot.hasNavigation) {
            const auto& h = snapshot.navigation.header;
            navigationFresh = h.valid && h.epoch == clock_->epoch() &&
                              h.isFresh(now, timing.navigationTimeout);
        }
        if (session_ && session_->active()) {
            if (!navigationFresh) {
                const std::string reason =
                    !snapshot.hasNavigation
                        ? "navigation_timeout"
                        : ((!snapshot.navigation.header.valid || snapshot.navigation.header.epoch != clock_->epoch())
                               ? "navigation_invalid"
                               : "navigation_timeout");
                session_->fail(reason);
                if (gate_) {
                    gate_->cancel(reason);
                }
                missionManager_->fail(reason);
            } else if (velocityController_ &&
                       snapshot.navigation.header.sequence != lastObservedNavigationBusSequence_) {
                const Status status = velocityController_->observe(snapshot.navigation, snapshot.telemetry, now);
                lastObservedNavigationBusSequence_ = snapshot.navigation.header.sequence;
                if (!status.isOk()) {
                    session_->fail(status.message().empty() ? "navigation_reference_invalid" : status.message());
                    if (gate_) {
                        gate_->cancel(session_->reason());
                    }
                    missionManager_->fail(session_->reason());
                } else if (!velocityController_->alignmentReady()) {
                    session_->fail("velocity_reference_not_ready");
                    if (gate_) {
                        gate_->cancel("velocity_reference_not_ready");
                    }
                    missionManager_->fail("velocity_reference_not_ready");
                }
            } else if (velocityController_ && !velocityController_->alignmentReady()) {
                session_->fail("velocity_reference_not_ready");
                if (gate_) {
                    gate_->cancel("velocity_reference_not_ready");
                }
                missionManager_->fail("velocity_reference_not_ready");
            }
        } else if (session_ && !session_->stopped() && velocityController_ && navigationFresh &&
                   snapshot.hasTelemetry && snapshot.telemetry.header.valid && snapshot.telemetry.linkConnected &&
                   snapshot.telemetry.header.epoch == clock_->epoch() &&
                   snapshot.telemetry.header.isFresh(now, timing.telemetryTimeout) &&
                   snapshot.navigation.header.sequence != lastObservedNavigationBusSequence_) {
            // 起飞前导航可能先到。不能用缺测时的单位姿态冻结航向差。
            const Status status = velocityController_->observe(snapshot.navigation, snapshot.telemetry, now);
            lastObservedNavigationBusSequence_ = snapshot.navigation.header.sequence;
            if (!status.isOk() && !velocityController_->latchedReason().empty()) {
                log(LogLevel::Warn, "flight",
                    "velocity alignment latched while waiting: " + velocityController_->latchedReason(),
                    session_->sessionId(), "control");
            }
        }

        if (session_ && session_->active() && missionManager_->state() == MissionState::Active) {
            const char* phase = recovery ? navigation::toString(recovery->phase)
                                         : flightPhaseForMission(missionManager_->phase());
            if (phase != nullptr) {
                session_->trackPhase(phase, missionManager_->reason());
            }
        }
        if (session_ && session_->stopped() && gate_ && !gate_->stopped()) {
            gate_->cancel(session_->reason().empty() ? "session_stopped" : session_->reason());
        }

        guardResult = evaluateGuard(reference);
        guardBlocked = isBlockingGuard(guardResult.status) && missionManager_->state() == MissionState::Active &&
                       !isLandingPhase(missionManager_->phase());

        MissionReference effectiveReference = reference;
        if (guardBlocked && session_ && session_->active()) {
            effectiveReference.targetPositionEnuM = snapshot.navigation.positionEnuM;
            effectiveReference.targetVelocityEnuMps = Vec3::Zero();
            effectiveReference.targetAccelerationEnuMps2 = Vec3::Zero();
        }
        if (recovery && recovery->requestNavigationReset) {
            if (avoidance_) {
                pendingDetour_.reset();
                avoidance_->reset();
            }
            if (obstacleMap_) {
                obstacleMap_->reset();
            }
            lastMappedTmfSequence_ = 0;
        }
        if (!recovery && avoidance_ && session_ && session_->active() && missionManager_->state() == MissionState::Active) {
            const AvoidanceOutcome avoidanceOutcome =
                applyNavigationAvoidance(effectiveReference, reference, snapshot, guardResult, now);
            effectiveReference = avoidanceOutcome.reference;
            if (!avoidanceOutcome.faultReason.empty()) {
                recordError(avoidanceOutcome.faultReason);
                log(LogLevel::Warn, "control",
                    "navigation avoidance fail-closed: " + avoidanceOutcome.faultReason, session_->sessionId(),
                    "control");
                session_->fail(avoidanceOutcome.faultReason);
                missionManager_->fail(avoidanceOutcome.faultReason);
                gate_->cancel(avoidanceOutcome.faultReason);
            }
        }

        if (session_ && gate_ && missionManager_->state() == MissionState::Active && !session_->stopped()) {
            if (session_->state() == FlightState::Waiting) {
                velocityUnavailableSince_.reset();  // 预流/等待阶段不累计速度未就绪计时
                const bool telemetryFresh =
                    snapshot.hasTelemetry && snapshot.telemetry.header.valid &&
                    snapshot.telemetry.header.epoch == clock_->epoch() &&
                    snapshot.telemetry.header.isFresh(now, timing.telemetryTimeout);
                // 仿真和 Tag 回放可以分两拍确认 Offboard、解锁。已切模式后不能再提交地面预流。
                const bool simulatedHandover = config::isTestOnlyAuthorization(options_.config.output.authorization);
                const bool tagHandover = tagDecision && tagDecision->state == TagTaskState::Takeoff;
                const bool waitingForArm = (simulatedHandover || tagHandover) &&
                                           snapshot.telemetry.offboard && !snapshot.telemetry.armed;
                if (telemetryFresh && !waitingForArm) {
                    VelocityCommand command;
                    command.header.sampleTime = now;
                    command.header.receiveTime = now;
                    command.header.publishTime = now;
                    command.header.epoch = clock_->epoch();
                    command.header.sessionId = session_->sessionId();
                    command.header.sourceId = options_.config.output.expectedProducerId;
                    command.header.valid = true;
                    command.header.sequence = ++commandSequence_;
                    command.velocityEnuMps = Vec3::Zero();
                    command.accelerationEnuMps2 = Vec3::Zero();
                    command.yawEnuRad = yawFromRotation(snapshot.telemetry.attitudeBodyFluToWorldEnu);
                    command.yawRateRadps = 0.0;
                    command.validUntil = now + timing.commandValidity;
                    command.producerId = options_.config.output.expectedProducerId;
                    command.yawRequired = true;
                    command.purpose = CommandPurpose::Prestream;
                    const OutputDecision decision = gate_->accept(command, *session_, now);
                    if (decision.kind == OutputDecisionKind::Accepted) {
                        outputPending = true;
                    } else if (decision.kind == OutputDecisionKind::Rejected || decision.latched) {
                        const std::string reason = decision.reason.empty() ? "prestream_rejected" : decision.reason;
                        session_->fail(reason);
                        missionManager_->fail(reason);
                        gate_->cancel(reason);
                    }
                }
            } else if (session_->active() && session_->state() != FlightState::WaitDisarm && navigationFresh &&
                       snapshot.hasTelemetry) {
                const bool allowCommand = missionManager_->phase() != MissionPhase::Completed &&
                                          (!tagDecision || (reference.header.valid && !nativeLand));
                if (allowCommand) {
                    // MAVROS velocity_local 或回放遥测提供 PX4 估计。对齐冻结后在 NED 比较速度。
                    std::optional<double> feedbackErrorMps;
                    if (snapshot.telemetry.px4VelocityEstimateValid &&
                        snapshot.telemetry.px4VelocityNedMps.allFinite() &&
                        snapshot.navigation.velocityEnuMps.allFinite()) {
                        if (const auto offset = velocityController_->alignmentOffsetRad(); offset.has_value()) {
                            VelocityCommand probe;
                            probe.velocityEnuMps = snapshot.navigation.velocityEnuMps;
                            probe.accelerationEnuMps2 = Vec3::Zero();
                            probe.yawEnuRad = 0.0;
                            probe.yawRateRadps = 0.0;
                            probe.vioToPx4YawOffsetRad = *offset;
                            const MavrosVelocitySetpoint predicted =
                                velocityCommandToMavrosSetpoint(probe, *offset);
                            feedbackErrorMps =
                                (snapshot.telemetry.px4VelocityNedMps - predicted.velocityNedMps).norm();
                        }
                    }
                    // F-04 真实 ROS 路径：real_hardware 下必须提供有效的 PX4 速度估计（旧
                    // _velocityReady 的 velocityControlReady/localEstimatorReady 语义）；缺失即未就绪：
                    // 短暂缺失暂停新指令、不闭锁会话、不伪造零速度，等待 MAVROS velocity_local 恢复；
                    // 连续缺失超过 velocity_feedback_timeout_ms 则 fail-closed 闭锁（R5-01）。
                    const bool feedbackUnavailable =
                        options_.config.output.authorization == config::OutputAuthorization::RealHardware &&
                        !snapshot.telemetry.px4VelocityEstimateValid;
                    if (!feedbackUnavailable) {
                        velocityUnavailableSince_.reset();  // 估计有效（含非有限/不一致分支）即清理未就绪计时
                    }
                    // 非有限 PX4 速度向量不得静默降级为“无门”（R3-02）：estimateValid=true 时
                    // 向量非有限按安全故障闭锁，而不是跳过一致性门。
                    const bool feedbackNonFinite =
                        snapshot.telemetry.px4VelocityEstimateValid &&
                        !snapshot.telemetry.px4VelocityNedMps.allFinite();
                    const bool feedbackDisagrees =
                        !feedbackNonFinite && feedbackErrorMps.has_value() &&
                        *feedbackErrorMps > options_.config.algorithm.velocity.maxFeedbackVelocityErrorMps;
                    if (feedbackUnavailable) {
                        // 未就绪期间同样重置控制器输出，避免恢复首帧被 velocity_output_gap_or_reset 误闭锁。
                        velocityController_->resetOutput();
                        incrementCounter(&RuntimeCounters::velocityFeedbackUnavailable);
                        if (!velocityUnavailableSince_.has_value()) {
                            velocityUnavailableSince_ = now;
                        }
                        // R5-01：短暂缺失保持（旧 _velocityReady 语义、不误杀瞬断）；连续缺失超过
                        // velocity_feedback_timeout_ms 则 fail-closed 闭锁，避免话题/QoS/timesync 配错时无限期停发。
                        if (now - *velocityUnavailableSince_ >=
                            options_.config.algorithm.timing.velocityFeedbackTimeout) {
                            recordError("px4_velocity_estimate_unavailable_timeout");
                            log(LogLevel::Error, "control",
                                "PX4 velocity estimate unavailable beyond velocity_feedback_timeout_ms; failing closed",
                                session_->sessionId(), "control");
                            session_->fail("px4_velocity_estimate_unavailable_timeout");
                            missionManager_->fail("px4_velocity_estimate_unavailable_timeout");
                            gate_->cancel("px4_velocity_estimate_unavailable_timeout");
                            velocityUnavailableSince_.reset();
                        } else {
                            recordError("px4_velocity_estimate_unavailable");
                            if (!lastFeedbackMismatchLog_.has_value() || now - *lastFeedbackMismatchLog_ >= seconds(1)) {
                                lastFeedbackMismatchLog_ = now;
                                log(LogLevel::Warn, "control",
                                    "real_hardware requires PX4 velocity estimate (MAVROS velocity_local); holding command",
                                    session_->sessionId(), "control");
                            }
                        }
                    } else if (feedbackNonFinite) {
                        incrementCounter(&RuntimeCounters::velocityFeedbackMismatches);
                        recordError("px4_velocity_nonfinite");
                        log(LogLevel::Error, "control",
                            "px4 velocity vector non-finite while estimateValid=true; failing closed",
                            session_->sessionId(), "control");
                        session_->fail("px4_velocity_nonfinite");
                        missionManager_->fail("px4_velocity_nonfinite");
                        gate_->cancel("px4_velocity_nonfinite");
                    } else if (feedbackDisagrees) {
                        // R3-01：不一致期间暂停新指令并重置控制器输出状态，避免 hold 超过
                        // maxStepGapS 后恢复首帧被 velocity_output_gap_or_reset 误闭锁。
                        velocityController_->resetOutput();
                        incrementCounter(&RuntimeCounters::velocityFeedbackMismatches);
                        recordError("px4_vio_velocity_disagreement: error=" +
                                    std::to_string(*feedbackErrorMps) + " m/s");
                        if (!lastFeedbackMismatchLog_.has_value() || now - *lastFeedbackMismatchLog_ >= seconds(1)) {
                            lastFeedbackMismatchLog_ = now;
                            log(LogLevel::Warn, "control",
                                "px4/vio velocity disagreement; holding command: error=" +
                                    std::to_string(*feedbackErrorMps) + " m/s limit=" +
                                    std::to_string(options_.config.algorithm.velocity.maxFeedbackVelocityErrorMps),
                                session_->sessionId(), "control");
                        }
                    } else {
                    const VelocityCommandResult result = velocityController_->compute(
                        effectiveReference, snapshot.navigation, snapshot.telemetry, now,
                        session_->sessionId(), options_.config.output.expectedProducerId,
                        timing.commandValidity);
                    if (result.valid) {
                        VelocityCommand command = result.command;
                        command.header.sequence = ++commandSequence_;
                        command.header.epoch = clock_->epoch();
                        command.producerId = options_.config.output.expectedProducerId;
                        command.purpose = CommandPurpose::Flight;
                        const OutputDecision decision = gate_->accept(command, *session_, now);
                        if (decision.kind == OutputDecisionKind::Accepted) {
                            outputPending = true;
                        } else if (decision.kind == OutputDecisionKind::Rejected || decision.latched) {
                            const std::string reason = decision.reason.empty() ? "command_rejected" : decision.reason;
                            session_->fail(reason);
                            missionManager_->fail(reason);
                            gate_->cancel(reason);
                        }
                    } else if (!velocityController_->latchedReason().empty()) {
                        const std::string reason = velocityController_->latchedReason();
                        session_->fail(reason);
                        missionManager_->fail(reason);
                        gate_->cancel(reason);
                    } else {
                        // 任何 compute 失败都不得静默忽略：计数、记录并按 fail-closed 闭锁本会话。
                        // 包括输出断档/重置（velocity_output_gap_or_reset，旧实现同样抛错）；
                        // 首帧走 initialStepS 不会触发该原因。
                        const std::string reason =
                            result.reason.empty() ? "velocity_command_invalid" : result.reason;
                        incrementCounter(&RuntimeCounters::invalidVelocityCommands);
                        recordError("velocity controller rejected reference: " + reason);
                        log(LogLevel::Warn, "control",
                            "velocity controller rejected reference; failing closed: " + reason,
                            session_->sessionId(), "control");
                        session_->fail(reason);
                        missionManager_->fail(reason);
                        gate_->cancel(reason);
                    }
                    }
                }
            }
        }

        if (session_) {
            const auto& transitions = session_->transitions();
            if (transitions.size() > lastSeenTransitionCount_) {
                newTransitions.assign(transitions.begin() + static_cast<std::ptrdiff_t>(lastSeenTransitionCount_),
                                      transitions.end());
                lastSeenTransitionCount_ = transitions.size();
            }
        }
    }

    snapshot.missionReference = reference;
    snapshot.guard = guardResult;
    snapshot.guardBlocked = guardBlocked;
    snapshot.missionId = missionManager_->missionId();
    {
        std::lock_guard<std::mutex> lock(sessionMutex_);
        snapshot.sessionId = session_ ? session_->sessionId() : 0;
    }
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        lastMissionReference_ = reference;
        latestSnapshot_ = snapshot;
        latestMissionStatus_ = missionManager_->status();
    }
    // 先发布本周期快照再唤醒输出线程，避免 output 用上一周期快照搭配新 session（G-05）。
    if (outputPending) {
        notifyOutput();
    }
    for (const auto& transition : newTransitions) {
        const LogLevel level = transition.state == FlightState::FaultLatched ? LogLevel::Error : LogLevel::Info;
        std::uint64_t sessionId = 0;
        {
            std::lock_guard<std::mutex> lock(sessionMutex_);
            sessionId = session_ ? session_->sessionId() : 0;
        }
        std::ostringstream message;
        message << "session transition state=" << toString(transition.state) << " phase=" << transition.phase;
        if (!transition.reason.empty()) {
            message << " reason=" << transition.reason;
        }
        log(level, "flight", message.str(), sessionId, "control");
    }
}

void FlightRuntime::outputStep() {
    if (stopping_) {
        return;
    }
    const RuntimeTime now = clock_->now();
    // G-05：先取 session/gate 副本，再取控制快照并核对 sessionId。若输出线程被上一周期 notify
    // 唤醒、而控制线程已轮换会话，旧快照+新 session 的组合会被丢弃；控制线程在本周期快照发布
    // 之后才 notify，下一次输出唤醒会拿到匹配的快照。
    std::uint64_t sessionId = 0;
    std::shared_ptr<OutputGate> gate;
    std::optional<FlightSession> sessionCopy;
    {
        std::lock_guard<std::mutex> lock(sessionMutex_);
        if (!gate_ || !session_ || gate_->stopped()) {
            return;
        }
        sessionId = session_->sessionId();
        gate = gate_;
        sessionCopy = *session_;
    }
    StateSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        snapshot = latestSnapshot_;
    }
    if (snapshot.sessionId != sessionId) {
        log(LogLevel::Debug, "output", "skip transmit: control snapshot belongs to another session", sessionId,
            "output");
        return;
    }
    VehicleTelemetry telemetry = snapshot.telemetry;
    if (!snapshot.hasTelemetry) {
        telemetry = VehicleTelemetry{};
        telemetry.header.valid = false;
    }
    NavigationState navigation = snapshot.navigation;
    if (!snapshot.hasNavigation) {
        navigation = NavigationState{};
        navigation.header.valid = false;
    }
    // F-13 残余：输出前核对当前时钟 epoch；旧 epoch 快照（时钟跳变后控制尚未处理）不得发出。
    if ((snapshot.hasTelemetry && snapshot.telemetry.header.epoch != clock_->epoch()) ||
        (snapshot.hasNavigation && snapshot.navigation.header.epoch != clock_->epoch())) {
        log(LogLevel::Debug, "output", "skip transmit: snapshot epoch != current clock epoch", 0, "output");
        return;
    }

    // F-07 残余：会话已离开 Waiting 时，仍留在发送槽中的旧 Prestream 不应让 transmit 触发
    // prestream_requires_waiting 误闭锁；直接丢弃（下一次计算会入槽新的 Flight 指令）。
    if (sessionCopy->active() && gate->discardPendingPrestream()) {
        log(LogLevel::Debug, "output", "discarded pending prestream after session became active", sessionId,
            "output");
    }
    OutputDecision decision;
    // 不持 sessionMutex 调用 sink：慢/阻塞的主题发布不得阻塞控制周期或取消路径。
    // transmit 使用会话的不可变副本；取消/轮换通过 gate 自身的线程安全屏障生效。
    decision = gate->transmit(telemetry, navigation, *sessionCopy, now);
    if (decision.kind == OutputDecisionKind::Rejected || decision.latched) {
        // 取消/轮换/关停与发送并发时，旧 gate 可能以 latched 返回旧 stopReason；这属于取消完成，
        // 不是输出故障，更不能以 pendingOutputFault_ 施加到随后轮换出的新会话。
        const bool cancellationRace =
            decision.latched &&
            (sessionCopy->stopped() || decision.reason == "session_stopped" ||
             decision.reason == "mission_replaced" || decision.reason == "runtime_stopped" ||
             decision.reason == "cancelled" || decision.reason == "closed" ||
             decision.reason == "output_stopped");
        if (cancellationRace) {
            log(LogLevel::Debug, "output", "output cancelled during transmit: " + decision.reason, sessionId,
                "output");
            return;
        }
        incrementCounter(&RuntimeCounters::outputFaults);
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            pendingOutputFault_ = PendingOutputFault{
                sessionId, decision.reason.empty() ? "output_rejected" : decision.reason};
        }
        log(LogLevel::Error, "output", "output rejected: " + decision.reason, sessionId, "output");
    } else if (decision.kind == OutputDecisionKind::Waiting) {
        log(LogLevel::Debug, "output", "prestream waiting: " + decision.reason, sessionId, "output");
    }
}

void FlightRuntime::backgroundStep() {
    if (stopping_ || !healthMonitor_) {
        return;
    }
    const RuntimeTime now = clock_->now();
    HealthSnapshot health = healthMonitor_->sample(now);
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        latestHealth_ = health;
    }
    if (!health.healthy) {
        std::ostringstream message;
        message << "health unhealthy:";
        for (const auto& reason : health.reasons) {
            message << " [" << reason << "]";
        }
        std::uint64_t sessionId = 0;
        {
            std::lock_guard<std::mutex> lock(sessionMutex_);
            sessionId = session_ ? session_->sessionId() : 0;
        }
        log(LogLevel::Warn, "health", message.str(), sessionId, "background");
    }
}

StateSnapshot FlightRuntime::snapshot() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return latestSnapshot_;
}

HealthSnapshot FlightRuntime::health() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return latestHealth_;
}

RuntimeCounters FlightRuntime::counters() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return counters_;
}

std::string FlightRuntime::lastError() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return lastError_;
}

std::vector<FlightSession::Transition> FlightRuntime::sessionTransitions() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    if (!session_) {
        return {};
    }
    return session_->transitions();
}

std::uint64_t FlightRuntime::sessionId() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return session_ ? session_->sessionId() : 0;
}

FlightState FlightRuntime::flightState() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return session_ ? session_->state() : FlightState::Waiting;
}

MissionStatus FlightRuntime::missionStatus() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return latestMissionStatus_;
}

std::shared_ptr<OutputGate> FlightRuntime::outputGate() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return gate_;
}

std::uint64_t FlightRuntime::acceptedCommandCount() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return gate_ ? gate_->acceptedCount() : 0;
}

std::uint64_t FlightRuntime::sentCommandCount() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return gate_ ? gate_->sentCount() : 0;
}

bool FlightRuntime::sessionTerminal() const {
    std::lock_guard<std::mutex> lock(sessionMutex_);
    return session_ && session_->stopped();
}

std::string FlightRuntime::stopReason() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return stopReason_;
}

}  // namespace boomBirds
