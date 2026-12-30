#include "mission/MissionManager.hpp"

#include "navigation/trajectory/Guidance.hpp"
#include "navigation/planning/RecoverySupervisor.hpp"

#include <algorithm>
#include <exception>
#include <memory>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <stdexcept>
#include <utility>

namespace boomBirds {
namespace {

constexpr const char* kClockNonMonotonic = "clock_non_monotonic";
constexpr const char* kUnexpectedDisarm = "unexpected_disarm";
constexpr const char* kAlreadyActive = "mission_already_active";
constexpr const char* kInvalidDefinition = "invalid_mission_definition";
constexpr const char* kNoActiveMission = "no_active_mission";

[[nodiscard]] bool isTerminal(MissionState state) {
    return state == MissionState::Completed || state == MissionState::Failed ||
           state == MissionState::Cancelled;
}

[[nodiscard]] bool finitePositive(double value) {
    return std::isfinite(value) && value > 0.0;
}

[[nodiscard]] bool validDefinition(const MissionDefinition& definition, std::string& why) {
    if (!definition.homePositionEnuM.allFinite()) {
        why = "home position is not finite";
        return false;
    }
    if (!std::isfinite(definition.homeYawEnuRad)) {
        why = "home yaw is not finite";
        return false;
    }
    if (definition.waypoints.empty()) {
        why = "mission has no waypoints";
        return false;
    }
    if (!finitePositive(definition.positionToleranceM)) {
        why = "position tolerance must be finite and > 0";
        return false;
    }
    if (!finitePositive(definition.speedToleranceMps)) {
        why = "speed tolerance must be finite and > 0";
        return false;
    }
    if (!finitePositive(definition.takeoffSpeedMps)) {
        why = "takeoff speed must be finite and > 0";
        return false;
    }
    if (!finitePositive(definition.transitSpeedMps)) {
        why = "transit speed must be finite and > 0";
        return false;
    }
    if (!finitePositive(definition.landingSpeedMps)) {
        why = "landing speed must be finite and > 0";
        return false;
    }
    for (const Waypoint& waypoint : definition.waypoints) {
        if (!waypoint.positionEnuM.allFinite()) {
            why = "waypoint position is not finite";
            return false;
        }
        if (!std::isfinite(waypoint.yawEnuRad)) {
            why = "waypoint yaw is not finite";
            return false;
        }
        if (!(std::isfinite(waypoint.holdTimeS) && waypoint.holdTimeS >= 0.0)) {
            why = "waypoint hold time must be finite and >= 0";
            return false;
        }
    }
    return true;
}

[[nodiscard]] bool positionReached(const NavigationState& navigation, const Vec3& target,
                                   double positionToleranceM, double speedToleranceMps) {
    if (!navigation.positionEnuM.allFinite() || !navigation.velocityEnuMps.allFinite()) {
        return false;
    }
    return (navigation.positionEnuM - target).norm() <= positionToleranceM &&
           navigation.velocityEnuMps.norm() <= speedToleranceMps;
}

[[nodiscard]] bool landingConfirmed(const VehicleTelemetry& telemetry) {
    return telemetry.landedKnown && telemetry.landed;
}

[[nodiscard]] double elapsedSeconds(RuntimeTime now, RuntimeTime since) {
    return static_cast<double>((now - since).count()) * 1.0e-9;
}

// 旧路线任务目标可距当前位置数米，而速度控制器对参考目标位置误差有 max_position_error_m 门限
// （默认 1.0 m，旧 Mission 以轨迹速度引导而非远目标位置）。路线模式下把控制器输入目标沿视线
// 夹到当前导航位置前 0.55 m 的 lookahead 点（< 默认门限并留裕度），玩家到达判定仍基于真实
// 航点/进近点，missionReference 的 docking/yaw/maxCodeSpeed 语义不变。仅影响控制参考，不改任务
// 状态；若配置把 max_position_error_m 调到 <0.55，路线模式仍会按既有门限 fail-closed。
constexpr double kRouteLookaheadM = 0.55;

[[nodiscard]] MissionReference clampRouteLookahead(MissionReference reference,
                                                   const NavigationState& navigation) {
    if (!reference.header.valid || !navigation.positionEnuM.allFinite() ||
        !reference.targetPositionEnuM.allFinite()) {
        return reference;
    }
    const Vec3 delta = reference.targetPositionEnuM - navigation.positionEnuM;
    const double distance = delta.norm();
    if (distance > kRouteLookaheadM) {
        reference.targetPositionEnuM = navigation.positionEnuM + delta * (kRouteLookaheadM / distance);
        // 前馈速度/加速度清零：仍由位置 PD 限幅趋近，避免超过控制器对 targetVelocity 的限制。
        reference.targetVelocityEnuMps = Vec3::Zero();
        reference.targetAccelerationEnuMps2 = Vec3::Zero();
    }
    return reference;
}

}  // namespace

MissionManager::MissionManager(std::unique_ptr<IMissionSource> source) : source_(std::move(source)) {}

MissionManager::~MissionManager() = default;

void MissionManager::startMission(const MissionDefinition& definition, std::uint64_t nowMs) {
    tagTask_.reset();
    tagDecision_.reset();
    routePlayer_.reset();
    routeStarted_ = false;
    // nowMs is kept in the private interface; the new mission starts with a fresh clock baseline that
    // is anchored by the first update() after the command, so a restart is not polluted by the old
    // mission schedule. Non-monotonic time is still rejected while a mission is active.
    (void)nowMs;
    definition_ = definition;
    ++missionId_;
    state_ = MissionState::Active;
    phase_ = MissionPhase::Takeoff;
    waypointIndex_ = 0;
    holdSince_.reset();
    lastUpdate_.reset();
    reason_ = "mission_started";
}

void MissionManager::transition(MissionPhase phase, const std::string& reason) {
    phase_ = phase;
    switch (phase) {
        case MissionPhase::Completed:
            state_ = MissionState::Completed;
            holdSince_.reset();
            break;
        case MissionPhase::Cancelled:
            state_ = MissionState::Cancelled;
            holdSince_.reset();
            break;
        case MissionPhase::Failed:
            state_ = MissionState::Failed;
            holdSince_.reset();
            break;
        case MissionPhase::Idle:
            break;
        default:
            state_ = MissionState::Active;
            break;
    }
    if (!reason.empty()) {
        reason_ = reason;
    }
}

void MissionManager::setFailed(const std::string& reason) {
    state_ = MissionState::Failed;
    phase_ = MissionPhase::Failed;
    reason_ = reason.empty() ? "fault" : reason;
    holdSince_.reset();
}

void MissionManager::advanceWaypoint(RuntimeTime now) {
    holdSince_.reset();
    if (waypointIndex_ + 1 < definition_.waypoints.size()) {
        ++waypointIndex_;
        transition(MissionPhase::Transit, "transit");
        return;
    }
    if (definition_.landAtEnd) {
        transition(MissionPhase::Landing, "landing");
        return;
    }
    // Landing at the end is disabled: remain Active/Hold at the final waypoint and never complete.
    transition(MissionPhase::Hold, "hold_at_end");
    holdSince_ = now;
}

void MissionManager::submit(MissionCommand command) {
    switch (command.type) {
        case MissionCommand::Type::Start: {
            if (state_ == MissionState::Active) {
                // Active mission replacement is rejected; the current mission continues untouched.
                lastCommandReason_ = kAlreadyActive;
                return;
            }
            std::string why;
            if (!validDefinition(command.definition, why)) {
                lastCommandReason_ = std::string(kInvalidDefinition) + ": " + why;
                return;
            }
            std::unique_ptr<navigation::TrajectoryReferencePlayer> routePlayer;
            if (command.definition.route) {
                try {
                    routePlayer =
                        std::make_unique<navigation::TrajectoryReferencePlayer>(*command.definition.route);
                } catch (const std::exception& error) {
                    lastCommandReason_ = std::string(kInvalidDefinition) + ": route: " + error.what();
                    return;
                }
            }
            startMission(command.definition, 0);
            routePlayer_ = std::move(routePlayer);
            lastCommandReason_ = "mission_started";
            return;
        }
        case MissionCommand::Type::Cancel: {
            // Cancel is a terminal command: it cancels an active mission and also puts an idle
            // manager into the terminal Cancelled state. Already-terminal states stay latched.
            if (isTerminal(state_)) {
                lastCommandReason_ = kNoActiveMission;
                return;
            }
            lastCommandReason_ = "cancel_command";
            transition(MissionPhase::Cancelled,
                       command.reason.empty() ? "mission_cancelled" : command.reason);
            return;
        }
        case MissionCommand::Type::Land: {
            if (state_ != MissionState::Active) {
                lastCommandReason_ = kNoActiveMission;
                return;
            }
            if (phase_ == MissionPhase::Landing || phase_ == MissionPhase::WaitDisarm) {
                lastCommandReason_ = "already_landing";
                return;
            }
            lastCommandReason_ = "land_command";
            if (routePlayer_) {
                routePlayer_->requestLand();
            }
            transition(MissionPhase::Landing, command.reason.empty() ? "landing" : command.reason);
            return;
        }
    }
    lastCommandReason_ = "unknown_command";
}

void MissionManager::fail(const std::string& reason) {
    // Terminal missions stay latched; a completed/cancelled/failed mission is not rewritten.
    if (isTerminal(state_)) {
        return;
    }
    setFailed(reason);
    if (routePlayer_ && !routePlayer_->failed() && !routePlayer_->completed()) {
        routePlayer_->fail(reason_);
    }
}

MissionReference MissionManager::updateRecovery(RuntimeTime now, const NavigationState& nav,
                                                const VehicleTelemetry& telemetry,
                                                const navigation::RecoveryDecision& recovery) {
    using navigation::RecoveryPhase;
    MissionReference ref;
    if (recovery.abort) {
        setFailed(recovery.reason);
        return ref;
    }
    if (recovery.phase == RecoveryPhase::Complete) {
        if (phase_ == MissionPhase::WaitDisarm && telemetry.landedKnown && telemetry.landed && !telemetry.armed) {
            transition(MissionPhase::Completed, recovery.reason);
        }
        return ref;
    }
    if (recovery.phase == RecoveryPhase::Cut) {
        transition(MissionPhase::WaitDisarm, recovery.reason);
        return ref;
    }
    const bool landing = recovery.phase == RecoveryPhase::Align || recovery.phase == RecoveryPhase::Descend ||
                         recovery.phase == RecoveryPhase::Touch;
    transition(landing ? MissionPhase::Landing : MissionPhase::Transit, recovery.reason);
    ref.header = {now, now, now, ++referenceSequence_, 0, nav.header.epoch, 0, true};
    ref.yawEnuRad = nav.yawEnuRad;
    ref.docking = landing;
    ref.maxCommandSpeedMps = recovery.allowedSpeedMps;
    const Vec3 target{recovery.goal.x(), recovery.goal.y(), recovery.targetZ};
    const Vec3 delta = target - nav.positionEnuM;
    const double distance = delta.norm();
    // 0 在速度控制器中表示沿用默认限速。制动阶段必须显式保持当前位置。
    if (recovery.phase == RecoveryPhase::Brake || recovery.phase == RecoveryPhase::Stabilize) {
        ref.targetPositionEnuM = nav.positionEnuM;
    } else {
        ref.targetPositionEnuM = nav.positionEnuM + delta * (distance > 0.55 ? 0.55 / distance : 1.0);
    }
    return ref;
}

void MissionManager::configureTagReplay(TagTaskRuntimeConfig config) {
    if (state_ != MissionState::Idle || !config.velocityMode) {
        throw std::logic_error("tag replay requires an idle manager and velocity mode");
    }
    tagConfig_ = std::move(config);
}

MissionReference MissionManager::updateTag(const TagTaskInput& input) {
    if (!tagTask_) {
        tagTask_ = std::make_unique<TagFlightTask>(definition_, *tagConfig_);
        if (!tagTask_->start(input.now, input.sessionId)) {
            setFailed("tag_start_failed");
            return {};
        }
    }
    tagDecision_ = tagTask_->update(input);
    const auto& decision = *tagDecision_;
    if (decision.state == TagTaskState::FaultLatched) {
        setFailed(decision.reason);
    } else if (decision.state == TagTaskState::Complete) {
        transition(MissionPhase::Completed, decision.reason);
    } else if (decision.nativeLandConfirmed && input.landed == TagLandedState::Ground) {
        transition(MissionPhase::WaitDisarm, "tag_touchdown");
    } else {
        MissionPhase phase = MissionPhase::Takeoff;
        switch (decision.phase) {
            case TagTaskPhase::Idle:
            case TagTaskPhase::Takeoff: break;
            case TagTaskPhase::Hold: phase = MissionPhase::Hold; break;
            case TagTaskPhase::Move:
            case TagTaskPhase::Turn: phase = MissionPhase::Transit; break;
            case TagTaskPhase::TagAcquire:
            case TagTaskPhase::TagDescend:
            case TagTaskPhase::Px4FinalLand: phase = MissionPhase::Landing; break;
        }
        transition(phase, toString(decision.phase));
    }
    return decision.reference;
}

void MissionManager::reset() {
    definition_ = MissionDefinition{};
    state_ = MissionState::Idle;
    phase_ = MissionPhase::Idle;
    missionId_ = 0;
    reason_.clear();
    lastCommandReason_.clear();
    waypointIndex_ = 0;
    holdSince_.reset();
    lastUpdate_.reset();
    referenceSequence_ = 0;
    tagTask_.reset();
    tagDecision_.reset();
    routePlayer_.reset();
    routeStarted_ = false;
}

MissionStatus MissionManager::status() const {
    return MissionStatus{state_, phase_, missionId_, reason_};
}

bool MissionManager::returning() const {
    return routePlayer_ != nullptr && routePlayer_->returning();
}

std::string MissionManager::sourceName() const {
    return source_ ? source_->name() : "none";
}

MissionSourceState MissionManager::sourceState() const {
    return source_ ? source_->status() : MissionSourceState::NotInitialized;
}

std::string MissionManager::sourceReason() const {
    return source_ ? source_->reason() : "no mission source configured";
}

MissionReference MissionManager::update(RuntimeTime now, const NavigationState& navigation,
                                        const VehicleTelemetry& telemetry, bool sessionActive,
                                        bool guardBlocked, const TagTaskInput* tagInput,
                                        const navigation::RecoveryDecision* recovery) {
    MissionReference reference;  // header.valid stays false unless an active mission produces one.

    // 1) Business time must never move backwards while the manager is being driven. Terminal
    //    missions are latched and are not rewritten by a late/rolled-back clock.
    if (lastUpdate_.has_value() && now < *lastUpdate_) {
        lastUpdate_ = now;
        if (!isTerminal(state_)) {
            setFailed(kClockNonMonotonic);
        }
        return reference;
    }
    lastUpdate_ = now;

    // 2) Poll at most one source command per cycle. Sources keep being polled in terminal states
    //    so a scripted source can start the next mission after the previous one ended.
    if (source_) {
        if (std::optional<MissionCommand> command = source_->poll(now)) {
            submit(std::move(*command));
        }
    }
    // startMission() resets the clock baseline; anchor it to this update time.
    lastUpdate_ = now;

    if (recovery && recovery->phase != navigation::RecoveryPhase::Idle && state_ == MissionState::Active &&
        sessionActive) {
        return updateRecovery(now, navigation, telemetry, *recovery);
    }
    if (tagConfig_) {
        if (state_ != MissionState::Active) {
            return reference;
        }
        if (!tagInput || tagInput->now != now || !definition_.task || definition_.route) {
            setFailed("tag_input_or_task_missing");
            return reference;
        }
        return updateTag(*tagInput);
    }

    // 旧路线任务委托：玩家负责 Takeoff/Transit/Hold/Return/Landing/WaitDisarm 与参考；
    // 本类保留 Start/Land/Cancel/fail 生命周期、missionId 与终态锁存。
    if (routePlayer_ && state_ == MissionState::Active) {
        if (!routeStarted_) {
            routePlayer_->begin(now);
            routeStarted_ = true;
        }
        MissionReference routeReference =
            clampRouteLookahead(routePlayer_->update(now, navigation, telemetry, sessionActive, guardBlocked),
                                navigation);
        switch (routePlayer_->state()) {
            case navigation::TrajectoryState::Active: {
                MissionPhase mapped = MissionPhase::Transit;
                switch (routePlayer_->phase()) {
                    case navigation::TrajectoryPhase::Takeoff: mapped = MissionPhase::Takeoff; break;
                    case navigation::TrajectoryPhase::Transit:
                    case navigation::TrajectoryPhase::Return: mapped = MissionPhase::Transit; break;
                    case navigation::TrajectoryPhase::Hold: mapped = MissionPhase::Hold; break;
                    case navigation::TrajectoryPhase::Landing: mapped = MissionPhase::Landing; break;
                    case navigation::TrajectoryPhase::WaitDisarm: mapped = MissionPhase::WaitDisarm; break;
                    default: mapped = MissionPhase::Transit; break;
                }
                phase_ = mapped;
                if (routePlayer_->returning()) {
                    reason_ = "return";
                } else if (!routePlayer_->reason().empty()) {
                    reason_ = routePlayer_->reason();
                }
                break;
            }
            case navigation::TrajectoryState::Completed:
                state_ = MissionState::Completed;
                phase_ = MissionPhase::Completed;
                reason_ = routePlayer_->reason().empty() ? "completed" : routePlayer_->reason();
                break;
            case navigation::TrajectoryState::Failed:
                state_ = MissionState::Failed;
                phase_ = MissionPhase::Failed;
                reason_ = routePlayer_->reason().empty() ? "fault" : routePlayer_->reason();
                break;
            case navigation::TrajectoryState::Idle:
            default:
                break;
        }
        return routeReference;
    }

    if (state_ != MissionState::Active) {
        return reference;
    }

    // 3) Phase progression. guardBlocked is ignored in Landing/WaitDisarm; sessionActive=false
    //    freezes every phase transition (Wait/prestream must not advance waypoints or hold timers).
    if (phase_ == MissionPhase::Landing || phase_ == MissionPhase::WaitDisarm) {
        if (sessionActive) {
            if (phase_ == MissionPhase::Landing) {
                if (landingConfirmed(telemetry)) {
                    // Touchdown confirmed; even if already disarmed this first reaches WaitDisarm.
                    transition(MissionPhase::WaitDisarm, "wait_disarm");
                } else if (!telemetry.armed) {
                    setFailed(kUnexpectedDisarm);
                    return reference;
                }
            } else {
                if (landingConfirmed(telemetry) && !telemetry.armed) {
                    transition(MissionPhase::Completed, "completed");
                    return reference;
                }
                if (!telemetry.armed) {
                    // Disarmed without confirmed touchdown (or before touchdown was observed).
                    setFailed(kUnexpectedDisarm);
                    return reference;
                }
            }
        }
        // guardBlocked has no effect in landing phases.
    } else if (!sessionActive) {
        // Wait/prestream: do not advance waypoints and do not accumulate hold time.
        holdSince_.reset();
    } else if (guardBlocked) {
        // Freeze mission progress; a partial hold cannot carry over across a guard block.
        holdSince_.reset();
    } else {
        switch (phase_) {
            case MissionPhase::Takeoff: {
                const Waypoint& waypoint = definition_.waypoints.front();
                if (positionReached(navigation, waypoint.positionEnuM, definition_.positionToleranceM,
                                    definition_.speedToleranceMps)) {
                    waypointIndex_ = 0;
                    if (waypoint.holdTimeS > 0.0) {
                        transition(MissionPhase::Hold, "hold");
                        holdSince_ = now;
                    } else {
                        advanceWaypoint(now);
                    }
                }
                break;
            }
            case MissionPhase::Transit: {
                const std::size_t index =
                    std::min<std::size_t>(waypointIndex_, definition_.waypoints.size() - 1);
                const Waypoint& waypoint = definition_.waypoints[index];
                if (positionReached(navigation, waypoint.positionEnuM, definition_.positionToleranceM,
                                    definition_.speedToleranceMps)) {
                    if (waypoint.holdTimeS > 0.0) {
                        transition(MissionPhase::Hold, "hold");
                        holdSince_ = now;
                    } else {
                        advanceWaypoint(now);
                    }
                }
                break;
            }
            case MissionPhase::Hold: {
                const std::size_t index =
                    std::min<std::size_t>(waypointIndex_, definition_.waypoints.size() - 1);
                const Waypoint& waypoint = definition_.waypoints[index];
                const bool finalWaypoint = index + 1 == definition_.waypoints.size();
                const bool holdAtEnd = finalWaypoint && !definition_.landAtEnd;
                if (!holdSince_.has_value()) {
                    holdSince_ = now;
                }
                if (waypoint.holdTimeS <= 0.0) {
                    if (!holdAtEnd) {
                        advanceWaypoint(now);
                    }
                } else if (elapsedSeconds(now, *holdSince_) >= waypoint.holdTimeS) {
                    if (holdAtEnd) {
                        // Hold at the final waypoint forever (until Land/Cancel/fail); never Completed.
                        holdSince_ = now;
                        reason_ = "hold_at_end";
                    } else {
                        advanceWaypoint(now);
                    }
                }
                break;
            }
            default:
                break;
        }
    }

    if (state_ != MissionState::Active) {
        return reference;
    }

    // 4) Build the reference for the (possibly just-advanced) active phase. All outputs are finite.
    Vec3 targetPosition = definition_.homePositionEnuM;
    double targetYaw = definition_.homeYawEnuRad;
    double maxSpeed = definition_.landingSpeedMps;
    switch (phase_) {
        case MissionPhase::Takeoff: {
            const Waypoint& waypoint = definition_.waypoints.front();
            targetPosition = waypoint.positionEnuM;
            targetYaw = waypoint.yawEnuRad;
            maxSpeed = definition_.takeoffSpeedMps;
            break;
        }
        case MissionPhase::Transit:
        case MissionPhase::Hold: {
            const std::size_t index =
                std::min<std::size_t>(waypointIndex_, definition_.waypoints.size() - 1);
            const Waypoint& waypoint = definition_.waypoints[index];
            targetPosition = waypoint.positionEnuM;
            targetYaw = waypoint.yawEnuRad;
            maxSpeed = definition_.transitSpeedMps;
            break;
        }
        case MissionPhase::Landing:
        case MissionPhase::WaitDisarm:
            targetPosition = definition_.homePositionEnuM;
            targetYaw = definition_.homeYawEnuRad;
            maxSpeed = definition_.landingSpeedMps;
            break;
        default:
            break;
    }
    const bool guardHold = guardBlocked && (phase_ == MissionPhase::Takeoff ||
                                            phase_ == MissionPhase::Transit ||
                                            phase_ == MissionPhase::Hold);
    if (guardHold && navigation.positionEnuM.allFinite()) {
        // Hold where the vehicle currently is; yaw and speed limit stay those of the mission phase.
        targetPosition = navigation.positionEnuM;
    }
    if (!targetPosition.allFinite()) {
        targetPosition = Vec3::Zero();  // defensive; a validated definition always has finite targets
    }
    if (!std::isfinite(targetYaw)) {
        targetYaw = 0.0;
    }
    if (!(std::isfinite(maxSpeed) && maxSpeed > 0.0)) {
        maxSpeed = 0.0;
    }

    // 库位窄走廊只用于返航/降落阶段（旧实现：目标为 home 且距 home < 1.35 m）。
    const bool landingPhase = phase_ == MissionPhase::Landing || phase_ == MissionPhase::WaitDisarm;
    reference.docking = landingPhase && (targetPosition - definition_.homePositionEnuM).norm() <= 0.01;
    reference.header.sampleTime = now;
    reference.header.receiveTime = now;
    reference.header.publishTime = now;
    reference.header.sequence = ++referenceSequence_;
    reference.header.valid = true;
    reference.targetPositionEnuM = targetPosition;
    reference.targetVelocityEnuMps = Vec3::Zero();
    reference.targetAccelerationEnuMps2 = Vec3::Zero();
    reference.yawEnuRad = wrapAngleRad(targetYaw);
    reference.yawRateRadps = 0.0;
    reference.yawRequired = true;
    reference.maxCommandSpeedMps = maxSpeed;
    return reference;
}

}  // namespace boomBirds
