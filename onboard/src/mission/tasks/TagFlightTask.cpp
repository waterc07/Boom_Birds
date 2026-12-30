#include "mission/tasks/TagFlightTask.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "mission/tasks/TagTaskMath.hpp"

namespace boomBirds {

namespace {

[[nodiscard]] double secondsBetween(RuntimeTime later, RuntimeTime earlier) {
    return std::chrono::duration<double>(later - earlier).count();
}

[[nodiscard]] bool finitePositive(double value) {
    return std::isfinite(value) && value > 0.0;
}

[[nodiscard]] bool finiteNonNegative(double value) {
    return std::isfinite(value) && value >= 0.0;
}

[[nodiscard]] std::string normalizedMode(std::string value) {
    const auto notSpace = [](unsigned char c) { return !std::isspace(c); };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
    value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

[[nodiscard]] double radiansFromDegrees(double degrees) {
    return degrees * kPi / 180.0;
}

[[nodiscard]] bool isTagSource(TagFixSource source) {
    return source == TagFixSource::Tag || source == TagFixSource::ResolvedTag;
}

void requirePositive(const char* name, double value) {
    if (!finitePositive(value)) {
        throw std::invalid_argument(std::string("tag_task_positive_values: ") + name);
    }
}

[[nodiscard]] tagTask::ProfileSample segmentProfile(bool velocityMode, double elapsed,
                                                   double distance, double angle, double speed,
                                                   double acceleration, double yawRate,
                                                   double yawAcceleration, double duration) {
    if (velocityMode) {
        if (distance > 0.0) {
            return tagTask::trapezoidSegment(elapsed, distance, speed, acceleration);
        }
        return tagTask::trapezoidSegment(elapsed, angle, yawRate, yawAcceleration);
    }
    return tagTask::smoothSegment(elapsed, duration);
}

}  // namespace

TagTaskConfig TagFlightTask::buildConfig(const MissionDefinition& mission,
                                        const TagTaskRuntimeConfig& runtime) {
    if (!mission.task.has_value()) {
        throw std::invalid_argument("tag_task_missing_task_pack");
    }
    const MissionTaskPack& pack = *mission.task;
    if (pack.kind != "tag_landing") {
        throw std::invalid_argument("tag_task_unsupported_kind: " + pack.kind);
    }
    if (mission.waypoints.empty()) {
        throw std::invalid_argument("tag_task_missing_waypoint_height");
    }
    if (!mission.homePositionEnuM.allFinite()) {
        throw std::invalid_argument("tag_task_home_not_finite");
    }
    const double heightM = mission.waypoints.front().positionEnuM.z() - mission.homePositionEnuM.z();
    requirePositive("height_m", heightM);
    for (const Waypoint& waypoint : mission.waypoints) {
        if (!waypoint.positionEnuM.allFinite() ||
            std::abs((waypoint.positionEnuM.z() - mission.homePositionEnuM.z()) - heightM) > 1.0e-9) {
            throw std::invalid_argument("tag_task_waypoint_height_mismatch");
        }
    }
    requirePositive("position_tolerance_m", mission.positionToleranceM);
    requirePositive("stable_speed_m_s", mission.speedToleranceMps);
    requirePositive("takeoff_speed_mps", mission.takeoffSpeedMps);
    requirePositive("transit_speed_mps", mission.transitSpeedMps);
    requirePositive("landing_speed_mps", mission.landingSpeedMps);

    const TaskLimits& limits = pack.limits;
    requirePositive("max_accel_m_s2", limits.maxAccelerationMps2);
    requirePositive("max_yaw_rate_rad_s", limits.maxYawRateRadps);
    requirePositive("max_yaw_accel_rad_s2", limits.maxYawAccelerationRadps2);
    requirePositive("yaw_tolerance_rad", limits.yawToleranceRad);
    requirePositive("settle_s", limits.settleS);
    requirePositive("stage_timeout_s", limits.stageTimeoutS);
    requirePositive("max_radius_m", limits.maxRadiusM);
    requirePositive("ceiling_margin_m", limits.ceilingMarginM);
    if (limits.yawToleranceRad >= kPi) {
        throw std::invalid_argument("tag_task_bounds: yaw_tolerance_rad");
    }

    const TagLandingParameters& tag = pack.tag;
    requirePositive("tag.timeout_s", tag.timeoutS);
    requirePositive("tag.acquire_timeout_s", tag.acquireTimeoutS);
    requirePositive("tag.loss_timeout_s", tag.lossTimeoutS);
    requirePositive("tag.align_m", tag.alignM);
    requirePositive("tag.align_s", tag.alignS);
    requirePositive("tag.max_correction_m", tag.maxCorrectionM);
    requirePositive("tag.max_ground_error_m", tag.maxGroundErrorM);

    const TaskLandingParameters& landing = pack.landing;
    requirePositive("landing.max_xy_speed_mps", landing.maxXySpeedMps);
    requirePositive("landing.flare_height_m", landing.flareHeightM);
    requirePositive("landing.flare_speed_mps", landing.flareSpeedMps);
    requirePositive("landing.final_land_height_m", landing.finalLandHeightM);
    requirePositive("landing.final_land_confirm_s", landing.finalLandConfirmS);
    requirePositive("landing.final_land_timeout_s", landing.finalLandTimeoutS);

    if (landing.flareHeightM >= heightM) {
        throw std::invalid_argument("tag_task_bounds: flare_height_m");
    }
    if (landing.flareSpeedMps > mission.landingSpeedMps) {
        throw std::invalid_argument("tag_task_bounds: flare_speed_m_s");
    }
    if (tag.alignM >= tag.maxCorrectionM) {
        throw std::invalid_argument("tag_task_bounds: tag.align_m");
    }
    if (landing.finalLandHeightM >= landing.flareHeightM) {
        throw std::invalid_argument("tag_task_bounds: final_land_height_m");
    }

    if (pack.steps.empty()) {
        throw std::invalid_argument("tag_task_final_land");
    }
    if (pack.steps.back().action != MissionStepAction::Land) {
        throw std::invalid_argument("tag_task_final_land");
    }
    const MissionStep& last = pack.steps.back();
    if (last.durationS != 0.0 || last.requireTag || last.forwardM != 0.0 || last.leftM != 0.0 ||
        last.yawDeg != 0.0) {
        throw std::invalid_argument("tag_task_step_fields: land");
    }
    for (std::size_t index = 0; index + 1 < pack.steps.size(); ++index) {
        const MissionStep& step = pack.steps[index];
        if (step.action == MissionStepAction::Land) {
            throw std::invalid_argument("tag_task_step: land must be last");
        }
        switch (step.action) {
            case MissionStepAction::Hold:
                if (!finiteNonNegative(step.durationS) || step.forwardM != 0.0 || step.leftM != 0.0 ||
                    step.yawDeg != 0.0) {
                    throw std::invalid_argument("tag_task_step_fields: hold");
                }
                break;
            case MissionStepAction::Move:
                if (!std::isfinite(step.forwardM) || std::abs(step.forwardM) >= limits.maxRadiusM ||
                    step.durationS != 0.0 || step.requireTag || step.leftM != 0.0 || step.yawDeg != 0.0) {
                    throw std::invalid_argument("tag_task_step_fields: move");
                }
                break;
            case MissionStepAction::Turn:
                if (!std::isfinite(step.yawDeg) || step.durationS != 0.0 || step.requireTag ||
                    step.forwardM != 0.0 || step.leftM != 0.0) {
                    throw std::invalid_argument("tag_task_step_fields: turn");
                }
                break;
            case MissionStepAction::Waypoint:
                if (!std::isfinite(step.forwardM) || !std::isfinite(step.leftM) ||
                    std::hypot(step.forwardM, step.leftM) >= limits.maxRadiusM || step.durationS != 0.0 ||
                    step.requireTag || step.yawDeg != 0.0) {
                    throw std::invalid_argument("tag_task_step_fields: waypoint");
                }
                break;
            case MissionStepAction::Land:
                break;
        }
    }

    requirePositive("flight_budget_s", runtime.flightBudgetS);
    requirePositive("landing_reserve_s", runtime.landingReserveS);
    if (runtime.landingReserveS >= runtime.flightBudgetS) {
        throw std::invalid_argument("tag_task_bounds: landing_reserve_s");
    }
    requirePositive("prestream_s", runtime.prestreamS);
    requirePositive("stable_duration_s", runtime.stableDurationS);
    requirePositive("status_timeout_s", runtime.statusTimeoutS);
    requirePositive("mode_timeout_s", runtime.modeTimeoutS);
    requirePositive("pose_timeout_s", runtime.poseTimeoutS);
    requirePositive("precheck_timeout_s", runtime.precheckTimeoutS);
    requirePositive("hold_ready_timeout_s", runtime.holdReadyTimeoutS);
    requirePositive("landed_confirm_s", runtime.landedConfirmS);
    requirePositive("sensor_fault_confirm_s", runtime.sensorFaultConfirmS);
    requirePositive("setpoint_interrupt_timeout_s", runtime.setpointInterruptTimeoutS);
    if (!finiteNonNegative(runtime.groundClearanceM)) {
        throw std::invalid_argument("tag_task_positive_values: ground_clearance_m");
    }

    // 旧 validateBudget：起飞段 + 稳定窗 + 各步骤；本模块只支持非 handover 任务包。
    double elapsed =
        (runtime.velocityMode
             ? tagTask::trapezoidDuration(heightM, mission.takeoffSpeedMps, limits.maxAccelerationMps2)
             : 1.875 * heightM / mission.takeoffSpeedMps) +
        runtime.stableDurationS;
    double forward = 0.0;
    double left = 0.0;
    double yaw = 0.0;
    for (const MissionStep& step : pack.steps) {
        if (step.action == MissionStepAction::Land) {
            break;
        }
        double distance = 0.0;
        double angle = 0.0;
        if (step.action == MissionStepAction::Move || step.action == MissionStepAction::Waypoint) {
            const double nextForward = step.forwardM;
            const double nextLeft = step.leftM;
            distance = std::hypot(nextForward - forward, nextLeft - left);
            forward = nextForward;
            left = nextLeft;
        } else if (step.action == MissionStepAction::Turn) {
            const double nextYaw = radiansFromDegrees(step.yawDeg);
            angle = std::abs(nextYaw - yaw);
            yaw = nextYaw;
        }
        double duration = std::max({0.02, 1.875 * distance / mission.transitSpeedMps,
                                    std::sqrt(5.774 * distance / limits.maxAccelerationMps2),
                                    1.875 * angle / limits.maxYawRateRadps,
                                    std::sqrt(5.774 * angle / limits.maxYawAccelerationRadps2)});
        if (runtime.velocityMode) {
            duration = std::max(
                tagTask::trapezoidDuration(distance, mission.transitSpeedMps, limits.maxAccelerationMps2),
                tagTask::trapezoidDuration(angle, limits.maxYawRateRadps, limits.maxYawAccelerationRadps2));
        }
        elapsed += duration + std::max(limits.settleS, step.durationS);
    }
    if (elapsed >= runtime.flightBudgetS - runtime.landingReserveS) {
        throw std::invalid_argument("tag_task_nominal_duration_exceeds_flight_budget");
    }

    TagTaskConfig config;
    config.missionName = mission.name;
    config.heightM = heightM;
    config.positionToleranceM = mission.positionToleranceM;
    config.stableSpeedMps = mission.speedToleranceMps;
    config.takeoffSpeedMps = mission.takeoffSpeedMps;
    config.maxSpeedMps = mission.transitSpeedMps;
    config.landingSpeedMps = mission.landingSpeedMps;
    config.limits = limits;
    config.tag = tag;
    config.landing = landing;
    config.steps = pack.steps;
    config.runtime = runtime;
    return config;
}

TagFlightTask::TagFlightTask(const MissionDefinition& mission, TagTaskRuntimeConfig runtime)
    : config_(buildConfig(mission, runtime)) {
    resetTaskState();
}

void TagFlightTask::resetTaskState() {
    sessionId_ = 0;
    state_ = TagTaskState::Idle;
    phase_ = TagTaskPhase::Idle;
    reason_.clear();
    entered_ = RuntimeTime{};
    lastUpdate_ = RuntimeTime{};
    hasLastUpdate_ = false;
    sessionLastStamp_.reset();
    cancelled_ = false;
    armRequested_ = false;
    flightStartedSet_ = false;
    flightStarted_ = RuntimeTime{};
    armedSeen_ = false;
    poseMissingSince_.reset();
    sendingMissingSince_.reset();
    sensorsMissingSince_.reset();
    bootEpoch_.reset();
    hold_.reset();
    takeoffOrigin_.reset();
    landingOrigin_.reset();
    groundZ_.reset();
    initialYaw_.reset();
    yawSetpoint_.reset();
    airborneHold_ = false;
    stageIndex_ = -1;
    stageSince_.reset();
    settleSince_.reset();
    alignSince_.reset();
    lastLandingTick_.reset();
    landingSince_.reset();
    nearGroundSince_.reset();
    nativeLandStarted_.reset();
    landSince_.reset();
    lastTagStamp_.reset();
    landingCaptureStamp_.reset();
    lastApproachStamp_.reset();
    tagSamples_ = 0;
    landingCaptureSamples_ = 0;
    approachSamples_ = 0;
    tagCaptured_ = false;
    goalReached_ = false;
    nativeLandConfirmed_ = false;
    disarmRequested_ = false;
    captureReady_ = false;
    finalCaptureZ_.reset();
    segmentStart_ = Vec3::Zero();
    segmentGoal_ = Vec3::Zero();
    segmentYawStart_ = 0.0;
    segmentYawGoal_ = 0.0;
    segmentDuration_ = 0.02;
    landingSetpoint_.reset();
    landingVelocity_ = Vec3::Zero();
    lastConfirmedFix_.reset();
    referenceSequence_ = 0;
    history_.clear();
    emittedEvents_ = 0;
    sessionState_ = TagSessionState::Waiting;
    sessionReason_.clear();
    sessionPhase_.clear();
}

bool TagFlightTask::start(RuntimeTime now, std::uint64_t sessionId) {
    if (state_ != TagTaskState::Idle && state_ != TagTaskState::Complete) {
        return false;
    }
    resetTaskState();
    sessionId_ = sessionId;
    transitionTo(TagTaskState::Precheck, now, "");
    lastUpdate_ = now;
    hasLastUpdate_ = true;
    emittedEvents_ = history_.size();
    return true;
}

void TagFlightTask::transitionTo(TagTaskState state, RuntimeTime now, const std::string& reason) {
    if (state_ == state && reason_ == reason) {
        return;
    }
    const TagTaskState from = state_;
    state_ = state;
    entered_ = now;
    reason_ = reason;
    history_.push_back(TagTaskEvent{now, from, state, phase_, reason});
}

void TagFlightTask::setPhase(TagTaskPhase phase, RuntimeTime now) {
    if (phase_ == phase) {
        return;
    }
    phase_ = phase;
    history_.push_back(TagTaskEvent{now, state_, state_, phase, reason_});
}

bool TagFlightTask::offboardObserved(const TagTaskInput& input) const {
    return normalizedMode(input.modeDetail) == "offboard";
}

bool TagFlightTask::poseFresh(const TagTaskInput& input) const {
    return input.navigationValid && std::isfinite(input.poseAgeS) && input.poseAgeS >= 0.0 &&
           input.poseAgeS <= config_.runtime.poseTimeoutS && input.positionEnuM.allFinite() &&
           input.velocityEnuMps.allFinite();
}

bool TagFlightTask::tagTargetInsideCorrection(const TagLandingFixInput& fix) const {
    if (!takeoffOrigin_.has_value()) {
        return false;
    }
    return (fix.targetEnuM.head<2>() - takeoffOrigin_->head<2>()).norm() <= config_.tag.maxCorrectionM;
}

bool TagFlightTask::fixFresh(const TagTaskInput& input, RuntimeTime now) const {
    if (!input.tagFix.has_value() || !groundZ_.has_value()) {
        return false;
    }
    const TagLandingFixInput& fix = *input.tagFix;
    if (fix.stamp.nanoseconds() < 0 || !std::isfinite(fix.heightM) || fix.heightM <= 0.0 ||
        !fix.targetEnuM.allFinite()) {
        return false;
    }
    const double age = secondsBetween(now, fix.stamp);
    if (!(age >= 0.0 && age <= config_.tag.timeoutS)) {
        return false;
    }
    if (!fix.identityValid || !fix.rangeValid || !fix.groundValid) {
        return false;
    }
    if (!config_.runtime.expectedBoardIdentity.empty() &&
        fix.boardIdentity != config_.runtime.expectedBoardIdentity) {
        return false;
    }
    if (std::abs(fix.targetEnuM.z() - *groundZ_) > config_.tag.maxGroundErrorM) {
        return false;
    }
    return true;
}

bool TagFlightTask::inBoundary(const TagTaskInput& input) const {
    if (!takeoffOrigin_.has_value() || !groundZ_.has_value() || !input.positionEnuM.allFinite()) {
        return true;
    }
    const double radius = (input.positionEnuM.head<2>() - takeoffOrigin_->head<2>()).norm();
    if (radius > config_.limits.maxRadiusM) {
        return false;
    }
    return input.positionEnuM.z() <= *groundZ_ + config_.heightM + config_.limits.ceilingMarginM;
}

void TagFlightTask::holdHere(const TagTaskInput& input) {
    if (input.positionEnuM.allFinite()) {
        hold_ = input.positionEnuM;
    }
}

std::string TagFlightTask::mapSessionFault(const std::string& reason) {
    if (reason == "manual_mode") {
        return "offboard_lost";
    }
    if (reason == "status_missing" || reason == "final_land_status_missing") {
        return "telemetry_stall";
    }
    return reason;
}

std::vector<TagTaskAction> TagFlightTask::latch(RuntimeTime now, const std::string& reason) {
    if (stopped()) {
        return {};
    }
    sessionFail(mapSessionFault(reason));
    transitionTo(TagTaskState::FaultLatched, now, reason);
    std::vector<TagTaskAction> actions{TagTaskAction::DisablePlanner, TagTaskAction::Cancel};
    if (flightStartedSet_ && reason != "manual_mode" && reason != "flight_controller_restart") {
        actions.push_back(TagTaskAction::Land);
    }
    return actions;
}

void TagFlightTask::sessionFail(const std::string& reason) {
    if (sessionStopped()) {
        return;
    }
    sessionState_ = TagSessionState::FaultLatched;
    sessionReason_ = reason;
}

void TagFlightTask::sessionObserveControl(bool armed, bool offboard, bool landedGround, bool nativeLand) {
    if (sessionStopped()) {
        return;
    }
    if (!sessionActive()) {
        if (armed && offboard) {
            sessionState_ = TagSessionState::Executing;
            sessionPhase_ = "takeoff";
            sessionReason_.clear();
        }
        return;
    }
    if (!armed) {
        if (sessionState_ != TagSessionState::WaitDisarm) {
            sessionFail("unexpected_disarm");
        } else if (!landedGround) {
            sessionFail("landing_unconfirmed");
        } else {
            sessionState_ = TagSessionState::Complete;
            sessionPhase_ = "complete";
            sessionReason_ = "landed_disarmed";
        }
        return;
    }
    const bool nativeAllowed =
        nativeLand && (sessionState_ == TagSessionState::Landing || sessionState_ == TagSessionState::WaitDisarm);
    if (!offboard && !nativeAllowed) {
        sessionFail("offboard_lost");
    }
}

void TagFlightTask::sessionTaskPhase(const char* phase, bool landing, bool waitingDisarm) {
    if (sessionStopped()) {
        return;
    }
    if (waitingDisarm) {
        sessionState_ = TagSessionState::WaitDisarm;
        sessionPhase_ = phase;
        sessionReason_.clear();
        return;
    }
    if (sessionState_ == TagSessionState::WaitDisarm) {
        return;
    }
    sessionState_ = landing ? TagSessionState::Landing : TagSessionState::Executing;
    sessionPhase_ = phase;
    sessionReason_.clear();
}

bool TagFlightTask::hasAction(const std::vector<TagTaskAction>& actions, TagTaskAction action) const {
    return std::find(actions.begin(), actions.end(), action) != actions.end();
}

void TagFlightTask::beginStage(RuntimeTime now) {
    if (stageIndex_ + 1 >= static_cast<std::int32_t>(config_.steps.size())) {
        latch(now, "task_stage_timeout");
        return;
    }
    ++stageIndex_;
    stageSince_ = now;
    settleSince_.reset();
    const MissionStep& step = config_.steps[static_cast<std::size_t>(stageIndex_)];
    segmentStart_ = hold_.value_or(Vec3::Zero());
    segmentGoal_ = segmentStart_;
    segmentYawStart_ = yawSetpoint_.value_or(0.0);
    segmentYawGoal_ = segmentYawStart_;
    TagTaskPhase nextPhase = TagTaskPhase::Hold;
    switch (step.action) {
        case MissionStepAction::Hold:
            nextPhase = TagTaskPhase::Hold;
            break;
        case MissionStepAction::Move:
        case MissionStepAction::Waypoint: {
            nextPhase = TagTaskPhase::Move;
            const double c = std::cos(initialYaw_.value_or(0.0));
            const double s = std::sin(initialYaw_.value_or(0.0));
            const double forward = step.forwardM;
            const double left = step.leftM;
            segmentGoal_ = Vec3{(*takeoffOrigin_).x() + forward * c - left * s,
                                (*takeoffOrigin_).y() + forward * s + left * c,
                                *groundZ_ + config_.heightM};
            segmentYawGoal_ = segmentYawStart_;
            break;
        }
        case MissionStepAction::Turn:
            nextPhase = TagTaskPhase::Turn;
            segmentYawGoal_ = initialYaw_.value_or(0.0) + radiansFromDegrees(step.yawDeg);
            break;
        case MissionStepAction::Land:
            nextPhase = TagTaskPhase::TagAcquire;
            break;
    }
    const double distance = (segmentGoal_ - segmentStart_).norm();
    const double angle = std::abs(segmentYawGoal_ - segmentYawStart_);
    segmentDuration_ = std::max(
        {0.02, 1.875 * distance / config_.maxSpeedMps,
         std::sqrt(5.774 * distance / config_.limits.maxAccelerationMps2),
         1.875 * angle / config_.limits.maxYawRateRadps,
         std::sqrt(5.774 * angle / config_.limits.maxYawAccelerationRadps2)});
    if (config_.runtime.velocityMode) {
        segmentDuration_ = std::max(
            tagTask::trapezoidDuration(distance, config_.maxSpeedMps, config_.limits.maxAccelerationMps2),
            tagTask::trapezoidDuration(angle, config_.limits.maxYawRateRadps,
                                       config_.limits.maxYawAccelerationRadps2));
    }
    hold_ = segmentGoal_;
    setPhase(nextPhase, now);
    if (step.action == MissionStepAction::Land) {
        alignSince_.reset();
        landingCaptureSamples_ = 0;
        landingCaptureStamp_.reset();
        landingSetpoint_ = segmentGoal_;
        lastLandingTick_ = now;
        landingOrigin_ = hold_;
        landSince_.reset();
        disarmRequested_ = false;
        transitionTo(TagTaskState::Landing, now, "");
    }
}

std::vector<TagTaskAction> TagFlightTask::precheckActions(const TagTaskInput& input, RuntimeTime now) {
    const double elapsed = secondsBetween(now, entered_);
    if (!input.landingInputsReady) {
        if (elapsed > config_.runtime.precheckTimeoutS) {
            return latch(now, "landing_inputs_precheck_unavailable");
        }
        return {};
    }
    if (config_.runtime.obstacleGuardEnabled && !input.obstacleClear) {
        if (elapsed > config_.runtime.precheckTimeoutS) {
            return latch(now, "obstacle_precheck_unavailable");
        }
        return {};
    }
    if (!input.yawValid || !std::isfinite(input.yawEnuRad)) {
        if (elapsed > config_.runtime.precheckTimeoutS) {
            return latch(now, "task_heading_missing");
        }
        return {};
    }
    if (input.connected && !input.armed && input.landedKnown && input.landed == TagLandedState::Ground &&
        poseFresh(input) && input.alignmentValid && input.sensorsReady) {
        groundZ_ = input.positionEnuM.z();
        if (input.bootEpochKnown) {
            bootEpoch_ = input.bootEpoch;
        } else {
            bootEpoch_.reset();
        }
        hold_ = input.positionEnuM;
        takeoffOrigin_ = input.positionEnuM;
        landingOrigin_.reset();
        initialYaw_ = input.yawEnuRad;
        yawSetpoint_ = input.yawEnuRad;
        transitionTo(TagTaskState::HoldReady, now, "");
        setPhase(TagTaskPhase::Takeoff, now);
        return {TagTaskAction::HoldSetpoint};
    }
    if (elapsed > config_.runtime.precheckTimeoutS) {
        return latch(now, "precheck_timeout");
    }
    return {};
}

std::vector<TagTaskAction> TagFlightTask::holdReadyActions(const TagTaskInput& input, RuntimeTime now) {
    const double elapsed = secondsBetween(now, entered_);
    if (airborneHold_) {
        hold_ = Vec3{takeoffOrigin_->x(), takeoffOrigin_->y(), *groundZ_ + config_.heightM};
        transitionTo(TagTaskState::Executing, now, "");
        beginStage(now);
        return {TagTaskAction::HoldSetpoint};
    }
    if (config_.runtime.obstacleGuardEnabled && !input.obstacleClear) {
        if (elapsed > config_.runtime.holdReadyTimeoutS) {
            return latch(now, "obstacle_prearm_unavailable");
        }
        return {TagTaskAction::HoldSetpoint};
    }
    if (elapsed >= config_.runtime.prestreamS && input.sending && input.sensorsReady &&
        poseFresh(input) && input.alignmentValid) {
        transitionTo(TagTaskState::OffboardPending, now, "");
        return {TagTaskAction::HoldSetpoint, TagTaskAction::Offboard};
    }
    if (elapsed > config_.runtime.holdReadyTimeoutS) {
        return latch(now, "ground_stream_timeout");
    }
    return {TagTaskAction::HoldSetpoint};
}

std::vector<TagTaskAction> TagFlightTask::offboardPendingActions(const TagTaskInput& input,
                                                               RuntimeTime now) {
    const double elapsed = secondsBetween(now, entered_);
    if (!input.landingInputsReady) {
        return latch(now, "landing_inputs_missing_before_arm");
    }
    if (config_.runtime.obstacleGuardEnabled && !input.obstacleClear) {
        return latch(now, "obstacle_before_arm");
    }
    if (!input.yawValid || !std::isfinite(input.yawEnuRad) || !poseFresh(input) ||
        !input.alignmentValid || !input.sensorsReady || !input.sending) {
        if (elapsed >= config_.runtime.modeTimeoutS) {
            return latch(now, "inputs_not_ready_before_arm");
        }
        return {TagTaskAction::HoldSetpoint};
    }
    if (offboardObserved(input)) {
        transitionTo(TagTaskState::Takeoff, now, "");
        setPhase(TagTaskPhase::Takeoff, now);
        armRequested_ = true;
        flightStartedSet_ = true;
        flightStarted_ = now;
        return {TagTaskAction::HoldSetpoint, TagTaskAction::Arm};
    }
    if (elapsed >= config_.runtime.modeTimeoutS) {
        return latch(now, "offboard_not_confirmed");
    }
    return {TagTaskAction::HoldSetpoint};
}

std::vector<TagTaskAction> TagFlightTask::takeoffActions(const TagTaskInput& input, RuntimeTime now) {
    if (!input.armed && secondsBetween(now, entered_) >= config_.runtime.modeTimeoutS) {
        return latch(now, "arming_not_confirmed");
    }
    const double duration = config_.runtime.velocityMode
                                ? tagTask::trapezoidDuration(config_.heightM, config_.takeoffSpeedMps,
                                                             config_.limits.maxAccelerationMps2)
                                : 1.875 * config_.heightM / config_.takeoffSpeedMps;
    const Vec3 target{takeoffOrigin_->x(), takeoffOrigin_->y(), *groundZ_ + config_.heightM};
    const bool ready =
        input.armed && input.landedKnown && input.landed == TagLandedState::Air && flightStartedSet_ &&
        secondsBetween(now, flightStarted_) >= duration && poseFresh(input) &&
        (input.positionEnuM - target).norm() <= config_.positionToleranceM &&
        input.velocityEnuMps.norm() <= config_.stableSpeedMps;
    if (ready) {
        if (!settleSince_.has_value()) {
            settleSince_ = now;
        }
        if (secondsBetween(now, *settleSince_) >= config_.runtime.stableDurationS) {
            hold_ = target;
            airborneHold_ = true;
            settleSince_.reset();
            transitionTo(TagTaskState::HoldReady, now, "");
        }
    } else {
        settleSince_.reset();
    }
    return {TagTaskAction::HoldSetpoint};
}

std::vector<TagTaskAction> TagFlightTask::executingActions(const TagTaskInput& input, RuntimeTime now) {
    if (!input.yawValid || !std::isfinite(input.yawEnuRad) || !poseFresh(input)) {
        return {TagTaskAction::HoldSetpoint};
    }
    if (!input.landingInputsReady) {
        return latch(now, "home_landing_inputs_unavailable");
    }
    if (phase_ == TagTaskPhase::TagAcquire) {
        return landingActions(input, now, true);
    }
    if (stageIndex_ < 0 || stageIndex_ >= static_cast<std::int32_t>(config_.steps.size()) ||
        !stageSince_.has_value()) {
        return latch(now, "task_stage_timeout");
    }
    const MissionStep& step = config_.steps[static_cast<std::size_t>(stageIndex_)];
    const double elapsed = std::max(0.0, secondsBetween(now, *stageSince_));
    const double distance = (segmentGoal_ - segmentStart_).norm();
    const double angle = std::abs(segmentYawGoal_ - segmentYawStart_);
    const tagTask::ProfileSample profile =
        segmentProfile(config_.runtime.velocityMode, elapsed, distance, angle, config_.maxSpeedMps,
                       config_.limits.maxAccelerationMps2, config_.limits.maxYawRateRadps,
                       config_.limits.maxYawAccelerationRadps2, segmentDuration_);
    yawSetpoint_ = segmentYawStart_ + profile.s * (segmentYawGoal_ - segmentYawStart_);
    const bool arrived =
        elapsed >= segmentDuration_ &&
        (input.positionEnuM - segmentGoal_).norm() <= config_.positionToleranceM &&
        input.velocityEnuMps.norm() <= config_.stableSpeedMps &&
        std::abs(tagTask::wrapAngle(input.yawEnuRad - segmentYawGoal_)) <= config_.limits.yawToleranceRad;
    const bool requiresTag = step.action == MissionStepAction::Hold && step.requireTag;
    const bool validTag = fixFresh(input, now) && input.tagFix.has_value() &&
                          isTagSource(input.tagFix->source) && tagTargetInsideCorrection(*input.tagFix);
    if (requiresTag && validTag) {
        if (!lastTagStamp_.has_value() || input.tagFix->stamp != *lastTagStamp_) {
            int next = 1;
            if (lastTagStamp_.has_value()) {
                const double gap = secondsBetween(input.tagFix->stamp, *lastTagStamp_);
                if (gap > 0.0 && gap <= config_.tag.timeoutS) {
                    next = tagSamples_ + 1;
                }
            }
            tagSamples_ = next;
            lastTagStamp_ = input.tagFix->stamp;
        }
    }
    tagCaptured_ = requiresTag && validTag && tagSamples_ >= 4;
    if (arrived) {
        if (!settleSince_.has_value()) {
            settleSince_ = now;
        }
        const double dwell = std::max(config_.limits.settleS, step.durationS);
        if (secondsBetween(now, *settleSince_) >= dwell && (!requiresTag || tagCaptured_)) {
            yawSetpoint_ = segmentYawGoal_;
            beginStage(now);
        }
    } else {
        settleSince_.reset();
    }
    if (config_.runtime.enforceTaskDeadlines && stageSince_.has_value() &&
        secondsBetween(now, *stageSince_) > segmentDuration_ + config_.limits.stageTimeoutS) {
        return latch(now, "task_stage_timeout");
    }
    return {TagTaskAction::HoldSetpoint};
}

void TagFlightTask::trackLandingXY(const TagLandingFixInput& fix, double dt) {
    if (!landingSetpoint_.has_value()) {
        return;
    }
    const Vec2 delta = fix.targetEnuM.head<2>() - landingSetpoint_->head<2>();
    const double length = delta.norm();
    const double limit = config_.landing.maxXySpeedMps * dt;
    landingSetpoint_->head<2>() = landingSetpoint_->head<2>() + delta * std::min(1.0, limit / std::max(length, 1.0e-9));
}

std::vector<TagTaskAction> TagFlightTask::landingActions(const TagTaskInput& input, RuntimeTime now,
                                                         bool acquiring) {
    landingVelocity_ = Vec3::Zero();
    if (config_.runtime.enforceTaskDeadlines && state_ == TagTaskState::Landing &&
        secondsBetween(now, entered_) > config_.runtime.landingReserveS) {
        return latch(now, "landing_timeout");
    }
    if (!input.fault.empty()) {
        return latch(now, input.fault);
    }
    if (!acquiring && input.landedKnown && input.landed == TagLandedState::Ground) {
        return latch(now, "landing_before_px4_land");
    }
    if (!landingSetpoint_.has_value()) {
        landingSetpoint_ = segmentGoal_;
    }
    const double dt = lastLandingTick_.has_value()
                          ? std::min(0.05, std::max(0.0, secondsBetween(now, *lastLandingTick_)))
                          : 0.0;
    lastLandingTick_ = now;
    const TagLandingFixInput* fix = input.tagFix.has_value() ? &*input.tagFix : nullptr;
    const bool valid = fix != nullptr && fixFresh(input, now) && fix->yawValid;
    if (valid && (fix->targetEnuM.head<2>() - segmentGoal_.head<2>()).norm() >
                     config_.tag.maxCorrectionM) {
        return latch(now, "task_tag_outside_landing_area");
    }
    if (!valid) {
        nearGroundSince_.reset();
        bool maintained = false;
        if (lastConfirmedFix_.has_value() && input.yawValid && yawSetpoint_.has_value()) {
            const TagLandingFixInput& previous = *lastConfirmedFix_;
            const double age = secondsBetween(now, previous.stamp);
            maintained = age >= 0.0 && age <= config_.tag.timeoutS &&
                         (input.positionEnuM.head<2>() - previous.targetEnuM.head<2>()).norm() <=
                             config_.tag.alignM &&
                         input.velocityEnuMps.head<2>().norm() <= config_.stableSpeedMps &&
                         std::abs(tagTask::wrapAngle(input.yawEnuRad - *yawSetpoint_)) <=
                             config_.limits.yawToleranceRad;
        }
        if (!maintained) {
            alignSince_.reset();
        }
        if (!acquiring) {
            if (std::isfinite(input.positionEnuM.z())) {
                landingSetpoint_->z() = input.positionEnuM.z();
            }
            if (!landingSince_.has_value()) {
                landingSince_ = now;
            }
            if (secondsBetween(now, *landingSince_) >= config_.tag.lossTimeoutS) {
                return latch(now, "task_tag_lost");
            }
        } else if (config_.runtime.enforceTaskDeadlines && stageSince_.has_value() &&
                   secondsBetween(now, *stageSince_) >= config_.tag.acquireTimeoutS) {
            return latch(now, "task_tag_acquire_timeout");
        }
        return {TagTaskAction::HoldSetpoint};
    }
    landingSince_.reset();
    lastConfirmedFix_ = *fix;
    trackLandingXY(*fix, dt);
    const bool aligned =
        (input.positionEnuM.head<2>() - fix->targetEnuM.head<2>()).norm() <= config_.tag.alignM &&
        input.velocityEnuMps.head<2>().norm() <= config_.stableSpeedMps && input.yawValid &&
        yawSetpoint_.has_value() &&
        std::abs(tagTask::wrapAngle(input.yawEnuRad - *yawSetpoint_)) <= config_.limits.yawToleranceRad;
    if (!aligned) {
        alignSince_.reset();
        if (!acquiring) {
            landingSetpoint_->z() = input.positionEnuM.z();
        }
    } else if (!alignSince_.has_value()) {
        alignSince_ = now;
    }
    if (!acquiring) {
        const double heightAgrees =
            std::abs(fix->heightM - (input.positionEnuM.z() - *groundZ_ + config_.runtime.groundClearanceM));
        const bool heightOk = heightAgrees <= config_.tag.maxGroundErrorM;
        const double handoffHeight = config_.landing.finalLandHeightM;
        bool near = false;
        bool handoffReady = false;
        if (config_.limits.continuousFinalDescent) {
            near = aligned && heightOk && fix->heightM <= config_.landing.flareHeightM &&
                   input.velocityEnuMps.z() >= -(config_.landing.flareSpeedMps + 0.03) &&
                   input.velocityEnuMps.z() <= 0.03;
            handoffReady = fix->heightM <= handoffHeight;
            if (!heightOk) {
                landingSetpoint_->z() = input.positionEnuM.z();
                alignSince_.reset();
            }
        } else {
            if (aligned && heightOk && fix->heightM <= handoffHeight && !finalCaptureZ_.has_value()) {
                finalCaptureZ_ = input.positionEnuM.z();
            }
            if (finalCaptureZ_.has_value()) {
                landingSetpoint_->z() = *finalCaptureZ_;
            }
            near = aligned && heightOk && finalCaptureZ_.has_value() &&
                   fix->heightM <= handoffHeight + 0.02 &&
                   input.velocityEnuMps.norm() <= config_.stableSpeedMps;
            handoffReady = true;
        }
        if (near) {
            if (!nearGroundSince_.has_value()) {
                nearGroundSince_ = now;
            }
        } else {
            nearGroundSince_.reset();
        }
        if (handoffReady && nearGroundSince_.has_value() &&
            secondsBetween(now, *nearGroundSince_) >= config_.landing.finalLandConfirmS) {
            nativeLandStarted_ = now;
            nativeLandConfirmed_ = false;
            landSince_.reset();
            disarmRequested_ = false;
            setPhase(TagTaskPhase::Px4FinalLand, now);
            return {TagTaskAction::Cancel, TagTaskAction::DisablePlanner, TagTaskAction::Land};
        }
    }
    if (acquiring) {
        if (isTagSource(fix->source) &&
            (!landingCaptureStamp_.has_value() || fix->stamp != *landingCaptureStamp_)) {
            int next = 1;
            if (landingCaptureStamp_.has_value()) {
                const double gap = secondsBetween(fix->stamp, *landingCaptureStamp_);
                if (gap > 0.0 && gap <= config_.tag.timeoutS) {
                    next = landingCaptureSamples_ + 1;
                }
            }
            landingCaptureSamples_ = next;
            landingCaptureStamp_ = fix->stamp;
        }
        const bool sourceAllowed = isTagSource(fix->source);
        if (sourceAllowed && aligned && fix->yawValid && alignSince_.has_value() &&
            secondsBetween(now, *alignSince_) >= config_.tag.alignS && landingCaptureSamples_ >= 4) {
            captureReady_ = true;
            goalReached_ = true;
            setPhase(TagTaskPhase::TagDescend, now);
            lastLandingTick_ = now;
            return {TagTaskAction::HoldSetpoint};
        }
        if (config_.runtime.enforceTaskDeadlines && stageSince_.has_value() &&
            secondsBetween(now, *stageSince_) >= config_.tag.acquireTimeoutS) {
            return latch(now, "task_tag_alignment_timeout");
        }
    } else if (!finalCaptureZ_.has_value() && aligned && alignSince_.has_value() &&
               secondsBetween(now, *alignSince_) >= config_.tag.alignS) {
        const double speed = fix->heightM <= config_.landing.flareHeightM ? config_.landing.flareSpeedMps
                                                                          : config_.landingSpeedMps;
        landingSetpoint_->z() = std::max(*groundZ_ - 0.2, landingSetpoint_->z() - speed * dt);
        landingVelocity_ = landingSetpoint_->z() > *groundZ_ - 0.2 ? Vec3{0.0, 0.0, -speed}
                                                                   : Vec3::Zero();
    }
    return {TagTaskAction::HoldSetpoint};
}

std::vector<TagTaskAction> TagFlightTask::landingWrapper(const TagTaskInput& input, RuntimeTime now) {
    if (!input.yawValid || !std::isfinite(input.yawEnuRad) || !poseFresh(input)) {
        landingVelocity_ = Vec3::Zero();
        alignSince_.reset();
        if (landingSetpoint_.has_value() && std::isfinite(input.positionEnuM.z())) {
            landingSetpoint_->z() = input.positionEnuM.z();
        }
        return {TagTaskAction::HoldSetpoint};
    }
    return landingActions(input, now, phase_ == TagTaskPhase::TagAcquire);
}

std::vector<TagTaskAction> TagFlightTask::nativeFinalTick(const TagTaskInput& input, RuntimeTime now) {
    if (!nativeLandStarted_.has_value() || now < *nativeLandStarted_) {
        return latch(now, "clock_reset");
    }
    if (!input.connected || input.sessionId != sessionId_ || !std::isfinite(input.statusAgeS) ||
        input.statusAgeS < 0.0 || input.statusAgeS > config_.runtime.modeTimeoutS) {
        return latch(now, "final_land_status_missing");
    }
    if (bootEpoch_.has_value() && input.bootEpochKnown && input.bootEpoch != *bootEpoch_) {
        return latch(now, "flight_controller_restart");
    }
    if (nativeLandConfirmed_ && input.landedKnown && input.landed == TagLandedState::Ground && !input.armed) {
        transitionTo(TagTaskState::Complete, now, "landed_disarmed");
        return {TagTaskAction::Cancel};
    }
    if (config_.runtime.enforceTaskDeadlines &&
        (secondsBetween(now, *nativeLandStarted_) >= config_.landing.finalLandTimeoutS ||
         (flightStartedSet_ && secondsBetween(now, flightStarted_) >= config_.runtime.flightBudgetS))) {
        return latch(now, "final_land_timeout");
    }
    if (nativeLandConfirmed_ && input.landedKnown && input.landed == TagLandedState::Ground &&
        disarmRequested_) {
        return {};
    }
    if (normalizedMode(input.modeDetail) == "auto:land") {
        nativeLandConfirmed_ = true;
    } else if (normalizedMode(input.modeDetail) != "offboard" || nativeLandConfirmed_) {
        return latch(now, "manual_mode");
    }
    if (!nativeLandConfirmed_ && secondsBetween(now, *nativeLandStarted_) >= config_.runtime.modeTimeoutS) {
        return latch(now, "final_land_mode_not_confirmed");
    }
    if (nativeLandConfirmed_ && input.landedKnown && input.landed == TagLandedState::Ground) {
        if (!landSince_.has_value()) {
            landSince_ = now;
        }
        if (!input.armed) {
            transitionTo(TagTaskState::Complete, now, "landed_disarmed");
            return {TagTaskAction::Cancel};
        }
        if (secondsBetween(now, *landSince_) >= config_.runtime.landedConfirmS && !disarmRequested_) {
            disarmRequested_ = true;
            return {TagTaskAction::Disarm};
        }
    } else {
        landSince_.reset();
    }
    return {};
}

void TagFlightTask::fillReference(TagTaskOutput& output, const TagTaskInput& input, RuntimeTime now) {
    if (!hasAction(output.actions, TagTaskAction::HoldSetpoint)) {
        return;
    }
    const double fallbackYaw = input.yawValid && std::isfinite(input.yawEnuRad) ? input.yawEnuRad : 0.0;
    double yaw = yawSetpoint_.value_or(fallbackYaw);
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    Vec3 acceleration = Vec3::Zero();
    double maxSpeed = 0.0;
    switch (state_) {
        case TagTaskState::HoldReady:
        case TagTaskState::OffboardPending:
            position = hold_.value_or(input.positionEnuM);
            yaw = yawSetpoint_.value_or(initialYaw_.value_or(fallbackYaw));
            maxSpeed = 0.0;
            break;
        case TagTaskState::Takeoff: {
            if (!takeoffOrigin_.has_value() || !groundZ_.has_value()) {
                return;
            }
            position = Vec3{takeoffOrigin_->x(), takeoffOrigin_->y(), *groundZ_};
            const double elapsed =
                flightStartedSet_ ? std::max(0.0, secondsBetween(now, flightStarted_)) : 0.0;
            if (config_.runtime.velocityMode) {
                const tagTask::ProfileSample p = tagTask::trapezoidSegment(
                    elapsed, config_.heightM, config_.takeoffSpeedMps, config_.limits.maxAccelerationMps2);
                position.z() = *groundZ_ + p.s * config_.heightM;
                velocity = Vec3{0.0, 0.0, p.ds * config_.heightM};
                acceleration = Vec3{0.0, 0.0, p.dds * config_.heightM};
            } else {
                const double duration = 1.875 * config_.heightM / config_.takeoffSpeedMps;
                const double u = std::min(1.0, elapsed / duration);
                const double u2 = u * u;
                const double u3 = u2 * u;
                const double u4 = u3 * u;
                const double u5 = u4 * u;
                position.z() = *groundZ_ + config_.heightM * (10.0 * u3 - 15.0 * u4 + 6.0 * u5);
                if (u < 1.0) {
                    velocity.z() = config_.heightM * (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / duration;
                    acceleration.z() =
                        config_.heightM * (60.0 * u - 180.0 * u2 + 120.0 * u3) / (duration * duration);
                }
            }
            yaw = yawSetpoint_.value_or(initialYaw_.value_or(fallbackYaw));
            maxSpeed = config_.takeoffSpeedMps;
            break;
        }
        case TagTaskState::Executing: {
            if (phase_ == TagTaskPhase::TagAcquire) {
                position = landingSetpoint_.value_or(segmentGoal_);
                maxSpeed = config_.maxSpeedMps;
                break;
            }
            const double elapsed =
                stageSince_.has_value() ? std::max(0.0, secondsBetween(now, *stageSince_)) : 0.0;
            const double distance = (segmentGoal_ - segmentStart_).norm();
            const double angle = std::abs(segmentYawGoal_ - segmentYawStart_);
            const tagTask::ProfileSample p =
                segmentProfile(config_.runtime.velocityMode, elapsed, distance, angle, config_.maxSpeedMps,
                               config_.limits.maxAccelerationMps2, config_.limits.maxYawRateRadps,
                               config_.limits.maxYawAccelerationRadps2, segmentDuration_);
            yawSetpoint_ = segmentYawStart_ + p.s * (segmentYawGoal_ - segmentYawStart_);
            yaw = *yawSetpoint_;
            const Vec3 delta = segmentGoal_ - segmentStart_;
            position = segmentStart_ + p.s * delta;
            velocity = p.ds * delta;
            acceleration = p.dds * delta;
            maxSpeed = config_.maxSpeedMps;
            break;
        }
        case TagTaskState::Landing:
            position = landingSetpoint_.value_or(segmentGoal_);
            velocity = landingVelocity_;
            maxSpeed = config_.landingSpeedMps;
            break;
        default:
            return;
    }
    if (!position.allFinite() || !velocity.allFinite() || !acceleration.allFinite() ||
        !std::isfinite(yaw) || !std::isfinite(maxSpeed)) {
        return;
    }
    output.reference.header.valid = true;
    output.reference.header.sampleTime = now;
    output.reference.header.receiveTime = now;
    output.reference.header.publishTime = now;
    output.reference.header.sequence = ++referenceSequence_;
    output.reference.targetPositionEnuM = position;
    output.reference.targetVelocityEnuMps = velocity;
    output.reference.targetAccelerationEnuMps2 = acceleration;
    output.reference.yawEnuRad = tagTask::wrapAngle(yaw);
    output.reference.yawRateRadps = 0.0;
    output.reference.yawRequired = true;
    output.reference.maxCommandSpeedMps = maxSpeed;
    output.reference.docking = false;
}

TagTaskOutput TagFlightTask::buildOutput(const TagTaskInput& input,
                                         std::vector<TagTaskAction> actions, RuntimeTime now) {
    TagTaskOutput output;
    output.state = state_;
    output.phase = phase_;
    output.reason = reason_;
    output.actions = std::move(actions);
    output.sessionState = sessionState_;
    output.sessionReason = sessionReason_;
    output.sessionActive = sessionActive();
    output.goalReached = goalReached_;
    output.nativeLandStarted = nativeLandStarted_.has_value();
    output.nativeLandConfirmed = nativeLandConfirmed_;
    output.disarmRequested = disarmRequested_;
    output.captureReady = captureReady_;
    output.stageIndex = stageIndex_;
    if (emittedEvents_ < history_.size()) {
        output.events.assign(history_.begin() + static_cast<std::ptrdiff_t>(emittedEvents_), history_.end());
    }
    emittedEvents_ = history_.size();
    fillReference(output, input, now);
    return output;
}

TagTaskOutput TagFlightTask::update(const TagTaskInput& input) {
    if (stopped()) {
        return buildOutput(input, {}, input.now);
    }
    const RuntimeTime now = input.now;
    if (!std::isfinite(now.seconds()) || (hasLastUpdate_ && now < lastUpdate_) ||
        (sessionLastStamp_.has_value() && now < *sessionLastStamp_) ||
        (state_ != TagTaskState::Idle && now < entered_)) {
        return buildOutput(input, latch(now, "clock_reset"), now);
    }
    lastUpdate_ = now;
    hasLastUpdate_ = true;
    sessionLastStamp_ = now;
    if (state_ == TagTaskState::Idle) {
        return buildOutput(input, {}, now);
    }

    // 旧 TagFlightTask.tick：活动 session 镜像先于 _taskTick；status_timeout=1 s。
    const bool bootMatches =
        !bootEpoch_.has_value() || !input.bootEpochKnown || input.bootEpoch == *bootEpoch_;
    if (sessionActive() && input.sessionId == sessionId_ && bootMatches) {
        const bool native = nativeLandStarted_.has_value();
        if (!input.connected || !std::isfinite(input.statusAgeS) || input.statusAgeS < 0.0 ||
            input.statusAgeS > config_.runtime.statusTimeoutS) {
            return buildOutput(input, latch(now, native ? "final_land_status_missing" : "status_missing"), now);
        }
        const bool landing = state_ == TagTaskState::Landing;
        const bool final =
            native && (nativeLandConfirmed_ || normalizedMode(input.modeDetail) == "auto:land");
        if (landing && input.landedKnown && input.landed == TagLandedState::Ground && final) {
            sessionTaskPhase(phaseName(), true, true);
        }
        sessionObserveControl(input.armed, offboardObserved(input),
                              input.landedKnown && input.landed == TagLandedState::Ground, final);
        if (sessionState_ == TagSessionState::FaultLatched) {
            return buildOutput(input,
                               latch(now, sessionReason_ == "offboard_lost" ? "manual_mode"
                                                                               : "landed_or_disarmed"),
                               now);
        }
        if (sessionState_ == TagSessionState::Complete) {
            transitionTo(TagTaskState::Complete, now, sessionReason_);
            return buildOutput(input, {TagTaskAction::Cancel}, now);
        }
    }

    // 旧 TagFlightTask._taskTick 的前置分支：native Land / 未原生 Land 的接地 / 边界（先于父公共门）。
    if (state_ == TagTaskState::Landing && nativeLandStarted_.has_value()) {
        std::vector<TagTaskAction> actions = nativeFinalTick(input, now);
        if (!stopped() && flightStartedSet_ && input.armed && offboardObserved(input) && !sessionStopped()) {
            sessionObserveControl(true, true, input.landedKnown && input.landed == TagLandedState::Ground, false);
            sessionTaskPhase(phaseName(), state_ == TagTaskState::Landing, disarmRequested_);
        }
        return buildOutput(input, std::move(actions), now);
    }
    if (state_ == TagTaskState::Landing && input.landedKnown && input.landed == TagLandedState::Ground) {
        return buildOutput(input, latch(now, "landing_before_px4_land"), now);
    }
    if (state_ != TagTaskState::Idle && state_ != TagTaskState::Precheck &&
        state_ != TagTaskState::Complete && state_ != TagTaskState::FaultLatched && !inBoundary(input)) {
        return buildOutput(input, latch(now, "task_flight_boundary"), now);
    }

    // 父 AttitudeLifecycle.tick 公共门顺序：session → status_timeout=3 s → boot epoch。
    if (state_ != TagTaskState::Complete && state_ != TagTaskState::FaultLatched) {
        if (input.sessionId != sessionId_) {
            return buildOutput(input, latch(now, "session_changed"), now);
        }
        const bool native = nativeLandStarted_.has_value();
        if (!std::isfinite(input.statusAgeS) || input.statusAgeS < 0.0 ||
            input.statusAgeS > config_.runtime.modeTimeoutS) {
            return buildOutput(input, latch(now, native ? "final_land_status_missing" : "status_missing"), now);
        }
        if (bootEpoch_.has_value() && input.bootEpochKnown && input.bootEpoch != *bootEpoch_) {
            return buildOutput(input, latch(now, "flight_controller_restart"), now);
        }
    }

    // 父 AttitudeLifecycle.tick 的飞行中门：人工模式/意外解锁/ armed 输入健康/预算/故障。
    // 旧父逻辑在 state==LANDING 时先进入 _landingActions，早于 manual_mode/budget/landed_or_disarmed；
    // Landing 阶段改由 landingWrapper 的 landing_reserve/fault/接地判定处理（native Land 已在上方提前返回）。
    if (flightStartedSet_ && state_ != TagTaskState::Landing && !nativeLandStarted_.has_value() &&
        !offboardObserved(input)) {
        return buildOutput(input, latch(now, "manual_mode"), now);
    }
    if (input.armed && !armRequested_) {
        return buildOutput(input, latch(now, "unexpected_arming"), now);
    }
    if (input.armed) {
        armedSeen_ = true;
    }
    if (armedSeen_) {
        std::string armedFault;
        if (!input.alignmentValid) {
            armedFault = "vio_or_attitude_invalid";
        } else {
            if (poseFresh(input)) {
                poseMissingSince_.reset();
            } else if (!poseMissingSince_.has_value()) {
                poseMissingSince_ = now;
            }
            if (poseMissingSince_.has_value() &&
                secondsBetween(now, *poseMissingSince_) >= config_.runtime.sensorFaultConfirmS) {
                armedFault = "vio_or_attitude_invalid";
            }
            if (armedFault.empty()) {
                if (input.sending) {
                    sendingMissingSince_.reset();
                } else if (!sendingMissingSince_.has_value()) {
                    sendingMissingSince_ = now;
                }
                if (sendingMissingSince_.has_value() &&
                    secondsBetween(now, *sendingMissingSince_) >=
                        config_.runtime.setpointInterruptTimeoutS) {
                    armedFault = "setpoint_link";
                }
            }
            if (armedFault.empty()) {
                if (input.sensorsReady) {
                    sensorsMissingSince_.reset();
                } else if (!sensorsMissingSince_.has_value()) {
                    sensorsMissingSince_ = now;
                }
                if (sensorsMissingSince_.has_value() &&
                    secondsBetween(now, *sensorsMissingSince_) >= config_.runtime.sensorFaultConfirmS) {
                    armedFault = "sensor_link";
                }
            }
        }
        if (!armedFault.empty()) {
            return buildOutput(input, latch(now, armedFault), now);
        }
    }
    // 旧 AttitudeLifecycle.tick 在 state==LANDING 时先 return _landingActions，预算与
    // landed_or_disarmed 分支在其后；因此 LANDING 阶段不套用路线预算（由 landing_reserve
    // 与 nativeFinalTick 的完整 flight_budget_s 负责）。
    if (flightStartedSet_ && state_ != TagTaskState::Landing) {
        if (!input.armed && state_ != TagTaskState::Takeoff) {
            return buildOutput(input, latch(now, "landed_or_disarmed"), now);
        }
        if (config_.runtime.enforceTaskDeadlines &&
            secondsBetween(now, flightStarted_) >=
                config_.runtime.flightBudgetS - config_.runtime.landingReserveS) {
            holdHere(input);
            std::vector<TagTaskAction> budgetActions = latch(now, "task_land_requested");
            reason_ = "mission_time_budget";
            return buildOutput(input, std::move(budgetActions), now);
        }
        if (!input.fault.empty()) {
            return buildOutput(input, latch(now, input.fault), now);
        }
    }

    std::vector<TagTaskAction> actions;
    switch (state_) {
        case TagTaskState::Precheck:
            actions = precheckActions(input, now);
            break;
        case TagTaskState::HoldReady:
            actions = holdReadyActions(input, now);
            break;
        case TagTaskState::OffboardPending:
            actions = offboardPendingActions(input, now);
            break;
        case TagTaskState::Takeoff:
            actions = takeoffActions(input, now);
            break;
        case TagTaskState::Executing:
            actions = executingActions(input, now);
            break;
        case TagTaskState::Landing:
            actions = landingWrapper(input, now);
            break;
        default:
            break;
    }
    if (stopped()) {
        return buildOutput(input, std::move(actions), now);
    }
    if (input.armed && (state_ == TagTaskState::Takeoff || state_ == TagTaskState::HoldReady ||
                        state_ == TagTaskState::Landing) &&
        !input.landingInputsReady) {
        return buildOutput(input, latch(now, "landing_sensor_link"), now);
    }
    if (config_.runtime.obstacleGuardEnabled && input.armed &&
        (state_ == TagTaskState::Takeoff || state_ == TagTaskState::HoldReady ||
         state_ == TagTaskState::Landing) &&
        !input.obstacleClear) {
        return buildOutput(input, latch(now, "obstacle_during_vertical_flight"), now);
    }

    // 旧 TagFlightTask.tick 末尾的 session 镜像更新：由任务 phase 推进镜像状态。
    if (!stopped() && flightStartedSet_ && input.armed && offboardObserved(input) && !sessionStopped()) {
        sessionObserveControl(true, true, input.landedKnown && input.landed == TagLandedState::Ground, false);
        sessionTaskPhase(phaseName(), state_ == TagTaskState::Landing, disarmRequested_);
    }
    return buildOutput(input, std::move(actions), now);
}

TagTaskOutput TagFlightTask::requestLand(RuntimeTime now, const std::string& reason) {
    TagTaskInput input;
    input.now = now;
    const std::string effective = reason.empty() ? "task_land_requested" : reason;
    return buildOutput(input, latch(now, effective), now);
}

TagTaskOutput TagFlightTask::requestCancel(RuntimeTime now, const std::string& reason) {
    TagTaskInput input;
    input.now = now;
    cancelled_ = true;
    const std::string effective = reason.empty() ? "manual_cancel" : reason;
    return buildOutput(input, latch(now, effective), now);
}

}  // namespace boomBirds
