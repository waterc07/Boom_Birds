#include "navigation/planning/RecoverySupervisor.hpp"

#include <algorithm>
#include <cmath>

namespace boomBirds::navigation {

namespace {

constexpr double kShockBrakeLookaheadS = 0.25;
constexpr double kReturnBrakeLookaheadS = 0.32;

Vec2 clampVec2(const Vec2& value, double maxMagnitude) {
    if (!(maxMagnitude > 0.0) || !std::isfinite(maxMagnitude)) {
        return Vec2::Zero();
    }
    const double magnitude = value.norm();
    if (magnitude <= maxMagnitude || magnitude == 0.0) {
        return value;
    }
    return value * (maxMagnitude / magnitude);
}

/// 旧 `t - stamp > limit` 的保守版本：时间戳缺失或来自未来都视作陈旧，不得通过安全门。
bool stale(const std::optional<RuntimeTime>& stamp, RuntimeTime now, Duration limit) {
    if (!stamp.has_value()) {
        return true;
    }
    if (*stamp > now) {
        return true;
    }
    return now - *stamp > limit;
}

bool fresh(const std::optional<RuntimeTime>& stamp, RuntimeTime now, Duration limit) {
    return !stale(stamp, now, limit);
}

}  // namespace

Status validateDockAnchor(const DockAnchor& anchor) {
    if (!anchor.centerEnuM.allFinite()) {
        return Status::error("center");
    }
    if (!anchor.dockEnuM.allFinite()) {
        return Status::error("dock");
    }
    if (!anchor.rangeOffsetFluM.allFinite()) {
        return Status::error("rangeOffset");
    }
    if (!std::isfinite(anchor.yawRad)) {
        return Status::error("yaw");
    }
    if (anchor.dockEnuM.z() < anchor.centerEnuM.z()) {
        return Status::error("invalid_dock_pose");
    }
    return Status::ok();
}

const char* toString(RecoveryPhase phase) {
    switch (phase) {
        case RecoveryPhase::Idle: return "idle";
        case RecoveryPhase::Stabilize: return "stabilize";
        case RecoveryPhase::Brake: return "brake";
        case RecoveryPhase::Settle: return "settle";
        case RecoveryPhase::Probe: return "probe";
        case RecoveryPhase::BackEntry: return "back_entry";
        case RecoveryPhase::Home: return "home";
        case RecoveryPhase::Align: return "align";
        case RecoveryPhase::Descend: return "descend";
        case RecoveryPhase::Touch: return "touch";
        case RecoveryPhase::Cut: return "cut";
        case RecoveryPhase::Complete: return "complete";
        case RecoveryPhase::Abort: return "abort";
    }
    return "unknown";
}

const char* toString(RecoveryEventKind kind) {
    switch (kind) {
        case RecoveryEventKind::EnteredPhase: return "entered_phase";
        case RecoveryEventKind::ShockImpact: return "shock_impact";
        case RecoveryEventKind::NavigationLost: return "navigation_lost";
        case RecoveryEventKind::ControlLost: return "control_lost";
        case RecoveryEventKind::ProbeStarted: return "probe_started";
        case RecoveryEventKind::RelockAccepted: return "relock_accepted";
        case RecoveryEventKind::FinalLeg: return "final_leg";
        case RecoveryEventKind::Touchdown: return "touchdown";
        case RecoveryEventKind::Cut: return "cut";
        case RecoveryEventKind::Completed: return "completed";
        case RecoveryEventKind::Aborted: return "aborted";
    }
    return "unknown";
}

RecoverySupervisor::RecoverySupervisor(RecoveryGeometry geometry, RecoveryConfig config)
    : geometry_(geometry), config_(config) {}

void RecoverySupervisor::reset() {
    phase_ = RecoveryPhase::Idle;
    reason_.clear();
    since_.reset();
    lastStepTime_.reset();
    shockSince_.reset();
    quietSince_.reset();
    restoredAt_.reset();
    hold_.setZero();
    probe_.setZero();
    pivot_.setZero();
    goal_.setZero();
    holdZ_ = 0.0;
    targetZ_ = 0.0;
    finalLeg_ = false;
    returnRequested_ = false;
}

bool RecoverySupervisor::beginRecovery(RuntimeTime now, const RecoveryInput& input) {
    if (phase_ != RecoveryPhase::Idle || !input.armed || !input.offboard) {
        return false;
    }
    if (lastStepTime_.has_value() && now <= *lastStepTime_) {
        return false;
    }
    const Vec3& position = input.navigation.positionEnuM;
    const Vec3& velocity = input.navigation.velocityEnuMps;
    if (!position.allFinite() || !velocity.allFinite() || !std::isfinite(input.navigation.yawEnuRad)) {
        return false;
    }
    lastStepTime_ = now;
    hold_ = position.head<2>() + kReturnBrakeLookaheadS * velocity.head<2>();
    holdZ_ = position.z();
    probe_ = position.head<2>();
    goal_ = hold_;
    targetZ_ = holdZ_;
    finalLeg_ = false;
    returnRequested_ = false;
    phase_ = RecoveryPhase::Brake;
    since_ = now;
    reason_ = "manual_recovery";
    return true;
}

RecoveryDecision RecoverySupervisor::step(const RecoveryInput& input) {
    RecoveryDecision decision;
    const RuntimeTime now = input.now;
    const Vec3& position3 = input.navigation.positionEnuM;
    const Vec3& velocity3 = input.navigation.velocityEnuMps;
    const Vec2 position = position3.head<2>();
    const Vec2 velocity = velocity3.head<2>();
    const double speed = velocity.norm();

    auto finalize = [&](RecoveryDecision out) {
        out.phase = phase_;
        out.reason = reason_;
        out.abort = phase_ == RecoveryPhase::Abort;
        out.latched = phase_ == RecoveryPhase::Abort;
        out.finalLeg = finalLeg_;
        out.probeActive = phase_ == RecoveryPhase::Probe;
        out.requestReturn = returnRequested_;
        out.quiet = input.shockQuiet;
        switch (phase_) {
            case RecoveryPhase::Idle:
                out.goal = position;
                out.targetZ = position3.z();
                out.allowedSpeedMps = 0.0;
                break;
            case RecoveryPhase::Stabilize:
            case RecoveryPhase::Brake:
                out.goal = hold_;
                out.targetZ = holdZ_;
                out.allowedSpeedMps = 0.0;
                break;
            case RecoveryPhase::Settle:
                out.goal = hold_;
                out.targetZ = holdZ_;
                out.allowedSpeedMps = config_.slowSpeedMps;
                break;
            case RecoveryPhase::Probe:
                out.goal = probe_;
                out.targetZ = holdZ_;
                out.allowedSpeedMps = config_.slowSpeedMps;
                break;
            case RecoveryPhase::BackEntry:
                out.goal = geometry_.entry;
                out.targetZ = geometry_.cruiseZ;
                out.allowedSpeedMps = config_.maxSpeedMps;
                break;
            case RecoveryPhase::Home:
                out.goal = finalLeg_ ? geometry_.home : geometry_.approach;
                out.targetZ = geometry_.cruiseZ;
                out.allowedSpeedMps =
                    finalLeg_ ? config_.returnApproachSpeedMps
                              : std::min(config_.maxSpeedMps, config_.returnCruiseSpeedMps);
                break;
            case RecoveryPhase::Align:
                out.goal = geometry_.home;
                out.targetZ = geometry_.cruiseZ;
                out.allowedSpeedMps = config_.slowSpeedMps;
                break;
            case RecoveryPhase::Descend:
                out.goal = geometry_.home;
                out.targetZ = targetZ_;
                out.allowedSpeedMps = config_.slowSpeedMps;
                break;
            case RecoveryPhase::Touch:
            case RecoveryPhase::Cut:
            case RecoveryPhase::Complete:
                out.goal = geometry_.home;
                out.targetZ = geometry_.dockZ;
                out.allowedSpeedMps = 0.0;
                break;
            case RecoveryPhase::Abort:
                out.goal = position;
                out.targetZ = position3.z();
                out.allowedSpeedMps = 0.0;
                break;
        }
        return out;
    };
    auto addEvent = [&](RecoveryEventKind kind, RecoveryPhase phase, const std::string& reason) {
        decision.events.push_back(RecoveryEvent{now, kind, phase, reason});
    };
    auto enter = [&](RecoveryPhase next, const std::string& reason) {
        phase_ = next;
        since_ = now;
        reason_ = reason;
        decision.phaseChanged = true;
        addEvent(RecoveryEventKind::EnteredPhase, next, reason);
    };
    auto abortPhase = [&](const std::string& reason) {
        phase_ = RecoveryPhase::Abort;
        since_ = now;
        reason_ = reason;
        decision.phaseChanged = true;
        decision.abort = true;
        decision.latched = true;
        addEvent(RecoveryEventKind::EnteredPhase, RecoveryPhase::Abort, reason);
        addEvent(RecoveryEventKind::Aborted, RecoveryPhase::Abort, reason);
    };

    // 终态不可重开；取消/完成后的迟到输入不改变状态。
    if (phase_ == RecoveryPhase::Complete || phase_ == RecoveryPhase::Abort) {
        return finalize(decision);
    }
    if (lastStepTime_.has_value() && now <= *lastStepTime_) {
        // 旧 TofInput 对非单调导航时间抛异常由 cycle 闭锁；这里直接失败闭锁。
        abortPhase("time_not_increasing");
        return finalize(decision);
    }
    lastStepTime_ = now;
    if (!position.allFinite() || !velocity.allFinite() || !std::isfinite(position3.z()) ||
        !std::isfinite(velocity3.z()) || !std::isfinite(input.navigation.yawEnuRad)) {
        abortPhase("navigation_non_finite");
        return finalize(decision);
    }
    auto flowOrRangeLost = [&]() {
        return stale(input.lastFlow, now, config_.flowTimeout) ||
               stale(input.lastAlt, now, config_.altTimeout);
    };
    auto returnAidingLost = [&]() {
        // 旧条件第一组是四个时间窗同时超时（AND），不是任一模态坏掉就立即中止返航。
        const bool flowGroup = stale(input.lastFlow, now, config_.returnFlowTimeout) &&
                               stale(input.lastCoupled, now, config_.returnCoupledTimeout) &&
                               stale(input.lastFix, now, config_.returnFixTimeout) &&
                               stale(input.lastTag, now, config_.returnTagTimeout);
        const bool altGroup = stale(input.lastAlt, now, config_.returnAltTimeout) &&
                              stale(input.lastTag, now, config_.returnTagTimeout);
        return flowGroup || altGroup;
    };

    // Cut 等待解锁；解锁即完成，超时报 no_auto_disarm（旧切阶段 9 s 上限）。
    if (phase_ == RecoveryPhase::Cut) {
        if (!input.armed) {
            enter(RecoveryPhase::Complete, "landed_disarmed");
            addEvent(RecoveryEventKind::Completed, RecoveryPhase::Complete, "landed_disarmed");
            return finalize(decision);
        }
        if (since_.has_value() && now - *since_ > config_.cutTimeout) {
            abortPhase("no_auto_disarm");
        }
        return finalize(decision);
    }

    if (phase_ != RecoveryPhase::Idle && (!input.armed || !input.offboard)) {
        addEvent(RecoveryEventKind::ControlLost, phase_, "control_lost");
        abortPhase("control_lost");
        return finalize(decision);
    }

    if (phase_ == RecoveryPhase::Idle) {
        if (!input.armed || !input.offboard) {
            reason_ = "idle";
            return finalize(decision);
        }
        if (input.shockImpact) {
            // 物理接触后不再追逐原目标：冲击触发 stabilize，并给出返航请求（旧 rtlAt=t）。
            hold_ = position;
            holdZ_ = position3.z();
            probe_ = position;
            goal_ = hold_;
            restoredAt_.reset();
            finalLeg_ = false;
            returnRequested_ = true;
            shockSince_ = now;
            quietSince_.reset();
            decision.requestNavigationReset = true;  // 旧 beginShock -> nav.reset()
            addEvent(RecoveryEventKind::ShockImpact, RecoveryPhase::Stabilize, "impact");
            enter(RecoveryPhase::Stabilize, "shock_impact");
            return finalize(decision);
        }
        if (input.vioLost) {
            hold_ = position + kReturnBrakeLookaheadS * velocity;
            holdZ_ = position3.z();
            probe_ = position;
            goal_ = hold_;
            restoredAt_.reset();
            finalLeg_ = false;
            returnRequested_ = false;
            decision.requestNavigationReset = true;  // 旧 nav.reset()
            addEvent(RecoveryEventKind::NavigationLost, RecoveryPhase::Brake, "vio_lost");
            enter(RecoveryPhase::Brake, "vio_lost");
            return finalize(decision);
        }
        reason_ = "idle";
        return finalize(decision);
    }

    switch (phase_) {
        case RecoveryPhase::Stabilize: {
            const RuntimeTime faultAt = shockSince_.value_or(now);
            if (now - faultAt > config_.shockTimeout) {
                abortPhase("shock_aiding_timeout");
                return finalize(decision);
            }
            if (!input.shockQuiet || !fresh(input.lastFlow, now, config_.shockFlowFresh) ||
                !fresh(input.lastAlt, now, config_.shockAltFresh)) {
                quietSince_.reset();
                return finalize(decision);
            }
            if (!quietSince_.has_value()) {
                quietSince_ = now;
            }
            if (now - *quietSince_ < config_.shockQuietHold) {
                return finalize(decision);
            }
            hold_ = position + kShockBrakeLookaheadS * velocity;
            goal_ = hold_;
            enter(RecoveryPhase::Brake, "shock_stabilized");
            return finalize(decision);
        }
        case RecoveryPhase::Brake: {
            if (flowOrRangeLost()) {
                abortPhase("flow_or_range_lost");
                return finalize(decision);
            }
            const Duration age = since_.has_value() ? now - *since_ : ZERO_DURATION;
            if (speed < config_.brakeStopSpeedMps && age > config_.brakeSettleHold) {
                hold_ = position;
                goal_ = hold_;
                enter(RecoveryPhase::Settle, "stopped");
                return finalize(decision);
            }
            if (age > config_.brakeTimeout) {
                abortPhase("brake_timeout");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Settle: {
            if (flowOrRangeLost()) {
                abortPhase("flow_or_range_lost");
                return finalize(decision);
            }
            const Duration age = since_.has_value() ? now - *since_ : ZERO_DURATION;
            if (speed > config_.settleSpeedMps || std::abs(velocity3.z()) > config_.settleVerticalSpeedMps) {
                quietSince_.reset();
            } else if (!quietSince_.has_value()) {
                quietSince_ = now;
            }
            const bool quiet = age > config_.settleMinAge && quietSince_.has_value() &&
                               now - *quietSince_ > config_.settleQuietHold;
            if (!input.probeReady && age > config_.settleNotStationaryTimeout) {
                abortPhase("not_stationary");
                return finalize(decision);
            }
            if (quiet && input.probeReady) {
                probe_ = hold_ + clampVec2(geometry_.home - hold_, config_.probeDistanceM);
                goal_ = probe_;
                addEvent(RecoveryEventKind::ProbeStarted, RecoveryPhase::Probe, "probe");
                enter(RecoveryPhase::Probe, "probe");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Probe: {
            if (flowOrRangeLost()) {
                abortPhase("flow_or_range_lost");
                return finalize(decision);
            }
            const Duration age = since_.has_value() ? now - *since_ : ZERO_DURATION;
            if (input.relockEvidenceReady && age >= config_.probeMinAge) {
                // 图像/地图/第二视角确认由外部提供；本模块只推进恢复阶段与返航约束。
                restoredAt_ = now;
                pivot_ = position;
                finalLeg_ = false;
                const std::string label = input.vioRecovered ? "vio_map" : "map_only";
                goal_ = geometry_.shortRoute ? geometry_.home : geometry_.entry;
                const RecoveryPhase next =
                    geometry_.shortRoute ? RecoveryPhase::Home : RecoveryPhase::BackEntry;
                addEvent(RecoveryEventKind::RelockAccepted, next, label);
                enter(next, label);
                return finalize(decision);
            }
            if (age > config_.probeTimeout) {
                abortPhase("relock_timeout");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::BackEntry: {
            if (returnAidingLost()) {
                abortPhase("return_aiding_lost");
                return finalize(decision);
            }
            if ((goal_ - position).norm() < config_.backEntryRadiusM &&
                speed < config_.backEntrySpeedMps) {
                goal_ = geometry_.home;
                enter(RecoveryPhase::Home, "home");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Home: {
            if (returnAidingLost()) {
                abortPhase("return_aiding_lost");
                return finalize(decision);
            }
            const bool free = !input.tofBrake && !input.bypassActive;
            const bool tagFresh = fresh(input.lastTag, now, config_.homeTagFresh);
            if (free && input.allowAidedApproach && !finalLeg_ &&
                (position - geometry_.approach).norm() <= config_.approachRadiusM &&
                speed < config_.approachSpeedMps) {
                finalLeg_ = true;
                goal_ = geometry_.home;
                addEvent(RecoveryEventKind::FinalLeg, RecoveryPhase::Home, "final_leg");
            }
            const double homeDistance = (position - geometry_.home).norm();
            if (free && (finalLeg_ || !input.allowAidedApproach) &&
                homeDistance < config_.homeRadiusM && speed < config_.homeSpeedMps && tagFresh) {
                goal_ = geometry_.home;
                enter(RecoveryPhase::Align, "align");
                return finalize(decision);
            }
            if (since_.has_value() && now - *since_ > config_.homeTimeout) {
                abortPhase("tag_missing");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Align: {
            const double homeDistance = (position - geometry_.home).norm();
            const bool tagFresh = fresh(input.lastTag, now, config_.alignTagFresh);
            const Duration age = since_.has_value() ? now - *since_ : ZERO_DURATION;
            if (homeDistance < config_.alignHomeRadiusM && speed < config_.alignSpeedMps && tagFresh &&
                age > config_.alignMinAge) {
                goal_ = geometry_.home;
                targetZ_ = geometry_.cruiseZ;
                enter(RecoveryPhase::Descend, "descend");
                return finalize(decision);
            }
            if (age > config_.alignTimeout) {
                abortPhase("tag_alignment_timeout");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Descend: {
            const double homeDistance = (position - geometry_.home).norm();
            const bool tagFresh = fresh(input.lastTag, now, config_.descendTagLostAge);
            if (!tagFresh && position3.z() > geometry_.dockZ + config_.descendTagLostHeightM) {
                abortPhase("tag_lost");
                return finalize(decision);
            }
            const double ageSeconds = since_.has_value()
                                          ? static_cast<double>((now - *since_).count()) * 1.0e-9
                                          : 0.0;
            // 下降速率 0.17 m/s，并在地板上方留 0.065 m 余量；不得以单帧测距直接触地。
            targetZ_ = std::max(geometry_.dockZ - config_.dockDescentFloorOffsetM,
                                geometry_.cruiseZ - config_.descentRateMps * ageSeconds);
            if (input.rangeToGroundM.has_value() && std::isfinite(*input.rangeToGroundM) &&
                *input.rangeToGroundM < config_.touchdownRangeM &&
                homeDistance < config_.touchdownHomeRadiusM) {
                addEvent(RecoveryEventKind::Touchdown, RecoveryPhase::Touch, "touchdown");
                enter(RecoveryPhase::Touch, "touch");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Touch: {
            const Duration age = since_.has_value() ? now - *since_ : ZERO_DURATION;
            if (age > config_.touchHold) {
                addEvent(RecoveryEventKind::Cut, RecoveryPhase::Cut, "cut");
                enter(RecoveryPhase::Cut, "cut");
                return finalize(decision);
            }
            return finalize(decision);
        }
        case RecoveryPhase::Idle:
        case RecoveryPhase::Complete:
        case RecoveryPhase::Abort:
        case RecoveryPhase::Cut:
            return finalize(decision);
    }
    return finalize(decision);
}

}  // namespace boomBirds::navigation
