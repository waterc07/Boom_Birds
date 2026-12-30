#include "navigation/planning/AvoidanceSupervisor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace boomBirds::navigation {

namespace {

constexpr double kBudgetExtensionPerWaypointS = 6.0;
constexpr double kAlignedCosine = 0.99;

bool isForwardStage(const std::string& stage) {
    return stage == "out" || stage == "back_entry" || stage == "home";
}

bool sameLeg(const AvoidanceLegInfo& leg, const std::string& stage, int index, bool returning,
             bool finalLeg, bool rtlRequested) {
    return leg.stage == stage && leg.index == index && leg.returning == returning &&
           leg.finalLeg == finalLeg && leg.rtlRequested == rtlRequested;
}

}  // namespace

const char* toString(AvoidanceEventKind kind) {
    switch (kind) {
        case AvoidanceEventKind::Brake: return "brake";
        case AvoidanceEventKind::RetryStarted: return "retry_started";
        case AvoidanceEventKind::Resumed: return "resumed";
        case AvoidanceEventKind::DetourFound: return "detour_found";
        case AvoidanceEventKind::AttemptFailed: return "attempt_failed";
        case AvoidanceEventKind::Blocked: return "blocked";
        case AvoidanceEventKind::ReturnRequested: return "return_requested";
        case AvoidanceEventKind::Cleared: return "cleared";
        case AvoidanceEventKind::Stale: return "stale";
        case AvoidanceEventKind::FailClosed: return "fail_closed";
        case AvoidanceEventKind::WaypointReached: return "waypoint_reached";
        case AvoidanceEventKind::Retrace: return "retrace";
        case AvoidanceEventKind::BudgetExtended: return "budget_extended";
        case AvoidanceEventKind::InputRejected: return "input_rejected";
    }
    return "unknown";
}

DetourRetry::DetourRetry(Duration delay, std::size_t maximum, Duration echoWindow,
                         int clearFramesNeeded, double resumeProgressM)
    : delay_(delay),
      maximum_(maximum == 0 ? 1 : maximum),
      echoWindow_(echoWindow),
      clearFramesNeeded_(std::max(1, clearFramesNeeded)),
      resumeProgressM_(resumeProgressM) {}

void DetourRetry::reset() {
    failures_ = 0;
    clearFrames_ = 0;
    failedAt_.reset();
    measuredAt_.reset();
    remaining_.reset();
    waiting_ = false;
}

void DetourRetry::clearHistory() {
    clearFrames_ = 0;
    remaining_.reset();
}

void DetourRetry::enter(const std::string& stage, int index, bool returning, bool finalLeg) {
    if (!isForwardStage(stage)) {
        return;
    }
    const LegKey key{stage, index, returning, finalLeg};
    if (!legKey_.has_value() || !(*legKey_ == key)) {
        legKey_ = key;
        reset();
    }
}

bool DetourRetry::failed(RuntimeTime now, const std::string& /*reason*/, double remaining) {
    if (exhausted()) {
        return false;
    }
    ++failures_;
    failedAt_ = now;
    clearFrames_ = 0;
    waiting_ = true;
    remaining_ = remaining;
    return true;
}

bool DetourRetry::ready(RuntimeTime now, RuntimeTime newStamp) const {
    if (exhausted()) {
        return false;
    }
    if (!waiting_) {
        return true;
    }
    if (!failedAt_.has_value()) {
        return false;
    }
    if (!(newStamp > *failedAt_)) {
        return false;  // 必须等待失败之后的新回波，空回波/旧回波不能消耗重试额度
    }
    if (newStamp > now) {
        return false;
    }
    if (now - newStamp > echoWindow_) {
        return false;
    }
    return now - *failedAt_ >= delay_;
}

bool DetourRetry::noteStarted() const {
    return waiting_;
}

bool DetourRetry::noteResumed() {
    if (!waiting_) {
        return false;
    }
    waiting_ = false;
    return true;
}

void DetourRetry::observe(RuntimeTime stamp, bool clear, double remaining) {
    if (failures_ <= 0 || !failedAt_.has_value()) {
        return;
    }
    const RuntimeTime measured = measuredAt_.value_or(*failedAt_);
    if (!(stamp > std::max(*failedAt_, measured))) {
        return;  // 重复/旧采样不推进“连续放行”窗口
    }
    if (!measuredAt_.has_value() || stamp - *measuredAt_ > echoWindow_) {
        clearFrames_ = 0;
    }
    measuredAt_ = stamp;
    if (!remaining_.has_value()) {
        remaining_ = remaining;
    }
    clearFrames_ = clear ? clearFrames_ + 1 : 0;
    // 仅在实际通过（连续无回波 + 目标明显缩短）且不在等待重试时清零失败预算。
    if (!waiting_ && clearFrames_ >= clearFramesNeeded_ && *remaining_ - remaining >= resumeProgressM_) {
        reset();
    }
}

AvoidanceSupervisor::AvoidanceSupervisor(AvoidanceConfig config, DetourPlanner planner)
    : config_(std::move(config)),
      planner_(std::move(planner)),
      obstaclePolicy_(config_.obstacle),
      retry_(config_.retryDelay, config_.maxRetryAttempts, config_.retryEchoWindow,
             config_.resumeClearFrames, config_.resumeProgressM) {}

void AvoidanceSupervisor::reset() {
    latched_ = false;
    latchedReason_.clear();
    lastStepTime_.reset();
    lastAcceptedTmfStamp_.reset();
    waitFresh_ = false;
    hasLeg_ = false;
    legStage_.clear();
    legIndex_ = 0;
    legReturning_ = false;
    legFinalLeg_ = false;
    legRtlRequested_ = false;
    stopSince_.reset();
    clearedFrames_ = 0;
    cloud_.clear();
    path_.clear();
    returnRequested_ = false;
    pendingJob_ = false;
    asyncResultReady_ = false;
    pendingSentAt_.reset();
    asyncPath_.clear();
    outboundReached_.clear();
    retry_.reset();
}

void AvoidanceSupervisor::clearHistory() {
    pendingJob_ = false;
    asyncResultReady_ = false;
    asyncPath_.clear();
    hasLeg_ = false;
    stopSince_.reset();
    clearedFrames_ = 0;
    cloud_.clear();
    path_.clear();
    outboundReached_.clear();
    waitFresh_ = true;
    lastAcceptedTmfStamp_.reset();
    retry_.clearHistory();
}

bool AvoidanceSupervisor::provideDetourResult(RuntimeTime /*now*/, const std::vector<Vec2>& path) {
    if (!pendingJob_) {
        return false;
    }
    // 异步结果在下一个控制周期由 step 统一做超时/路径判定；本函数不改变状态机阶段。
    asyncPath_ = path;
    asyncResultReady_ = true;
    return true;
}

AvoidanceDecision AvoidanceSupervisor::step(const AvoidanceInput& input) {
    AvoidanceDecision decision;
    std::vector<AvoidanceEvent> baseEvents;
    double budgetExtension = 0.0;
    auto finish = [&](AvoidanceDecision out) {
        out.budgetExtensionS += budgetExtension;
        if (!baseEvents.empty()) {
            out.events.insert(out.events.begin(), baseEvents.begin(), baseEvents.end());
        }
        return out;
    };
    auto failLatched = [&](const std::string& reason) {
        latched_ = true;
        latchedReason_ = reason;
        AvoidanceDecision out;
        out.mode = AvoidanceMode::Latched;
        out.allowedSpeedMps = 0.0;
        out.stopTowardBrake = true;
        out.latched = true;
        out.reason = reason;
        out.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::FailClosed, reason, 0, 0});
        return out;
    };

    if (latched_) {
        AvoidanceDecision out;
        out.mode = AvoidanceMode::Latched;
        out.allowedSpeedMps = 0.0;
        out.stopTowardBrake = true;
        out.latched = true;
        out.reason = latchedReason_;
        return out;
    }
    if (lastStepTime_.has_value() && input.now <= *lastStepTime_) {
        // 时间回退/重复控制戳不能继续使用旧状态；闭锁到新建 supervisor。
        return finish(failLatched("non_monotonic_time"));
    }
    lastStepTime_ = input.now;

    const std::optional<double> modeLimit = modeLimitMps(input.zonesPerSide);
    if (!modeLimit.has_value()) {
        return finish(failLatched("invalid_tmf_resolution"));
    }
    const double cruiseLimit = *modeLimit;
    const NavigationState& navigation = input.navigation;
    const Vec2 position = navigation.positionEnuM.head<2>();
    const Vec2 velocity = navigation.velocityEnuMps.head<2>();
    if (!position.allFinite() || !velocity.allFinite() ||
        !std::isfinite(navigation.positionEnuM.z()) ||
        !std::isfinite(navigation.velocityEnuMps.z()) || !std::isfinite(navigation.yawEnuRad)) {
        return finish(failLatched("navigation_non_finite"));
    }
    const double speed = velocity.norm();
    const AvoidanceLegInfo& leg = input.leg;

    // TMF 采样时间必须严格递增；重复新帧不刷新“新鲜”状态且 fail-closed 为 Stop；
    // 回退直接闭锁（旧 TofInput 对非单调导航时间抛异常、cycle 闭锁）。
    if (input.obstacle.hasTmf && input.obstacle.hasNewFrame) {
        if (!lastAcceptedTmfStamp_.has_value()) {
            lastAcceptedTmfStamp_ = input.obstacle.sampleTime;
        } else if (input.obstacle.sampleTime < *lastAcceptedTmfStamp_) {
            return finish(failLatched("tmf_time_regression"));
        } else if (input.obstacle.sampleTime == *lastAcceptedTmfStamp_) {
            AvoidanceDecision out;
            out.mode = AvoidanceMode::Stop;
            out.allowedSpeedMps = 0.0;
            out.stopTowardBrake = true;
            out.reason = "duplicate_tmf_frame";
            out.path = path_;
            if (!path_.empty()) {
                out.activeWaypoint = path_.front();
            }
            out.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::InputRejected,
                                                "duplicate_tmf_frame", 0, 0});
            return finish(out);
        } else {
            lastAcceptedTmfStamp_ = input.obstacle.sampleTime;
        }
    }

    const ObstacleAssessment assessment = obstaclePolicy_.evaluate(input.obstacle, input.now);

    // 旧 DetourRetry.enter 先于阶段重置；仅 out/back_entry/home 航段切换会重置重试预算。
    retry_.enter(leg.stage, leg.index, leg.returning, leg.finalLeg);
    if (!hasLeg_ || !sameLeg(leg, legStage_, legIndex_, legReturning_, legFinalLeg_, legRtlRequested_)) {
        // 航段切换：丢弃上一段的绕行、待规划与制动保持；旧 tof_brake 不跨航段。
        pendingJob_ = false;
        asyncResultReady_ = false;
        asyncPath_.clear();
        path_.clear();
        stopSince_.reset();
        clearedFrames_ = 0;
        cloud_.clear();
        hasLeg_ = true;
        legStage_ = leg.stage;
        legIndex_ = leg.index;
        legReturning_ = leg.returning;
        legFinalLeg_ = leg.finalLeg;
        legRtlRequested_ = leg.rtlRequested;
        // 返航时反走已实际到达的 outbound 中间点，保持前视避障并延长预算。
        if (leg.returning && (leg.stage == "back_entry" || (leg.stage == "home" && !leg.finalLeg))) {
            const int number = leg.stage == "back_entry" ? leg.index + 1 : 0;
            const auto found = outboundReached_.find(number);
            if (found != outboundReached_.end() && !found->second.empty()) {
                path_.assign(found->second.rbegin(), found->second.rend());
                decision.pathUpdated = true;
                baseEvents.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Retrace,
                                                    "retrace_outbound", 0, 0});
                budgetExtension += kBudgetExtensionPerWaypointS * static_cast<double>(path_.size());
            }
        }
    }

    auto makeStop = [&](const std::string& reason, AvoidanceEventKind kind) {
        AvoidanceDecision out;
        out.mode = AvoidanceMode::Stop;
        out.allowedSpeedMps = 0.0;
        out.stopTowardBrake = true;
        out.reason = reason;
        out.path = path_;
        if (!path_.empty()) {
            out.activeWaypoint = path_.front();
        }
        out.returnRequested = returnRequested_;
        out.nearestObstacleM = assessment.nearestLaneDistanceM;
        out.turning = leg.turning;
        out.events.push_back(AvoidanceEvent{input.now, kind, reason, 0, 0});
        return out;
    };

    if (input.faultActive) {
        // 光流/VIO 故障时禁止启动新搜索，但制动与防撞保留；需新回波重新放行。
        waitFresh_ = true;
        return finish(makeStop("fault_active", AvoidanceEventKind::Stale));
    }
    if (waitFresh_ && !input.obstacle.hasNewFrame) {
        return finish(makeStop("awaiting_fresh_tmf", AvoidanceEventKind::Stale));
    }
    if (input.obstacle.hasNewFrame) {
        waitFresh_ = false;
    }
    if (assessment.stopRequired || !assessment.observationFresh) {
        const std::string reason = assessment.reason.empty() ? "tmf_unavailable" : assessment.reason;
        return finish(makeStop(reason, AvoidanceEventKind::Stale));
    }

    if (!isForwardStage(leg.stage) || leg.holdAngle || (leg.rtlRequested && !leg.returning)) {
        // 非避障航段/悬停对准/已请求返航但尚未进入返航：不启动新绕行，也不修改旧状态。
        AvoidanceDecision out;
        out.mode = AvoidanceMode::Clear;
        out.allowedSpeedMps = cruiseLimit;
        out.stopTowardBrake = false;
        out.reason = !isForwardStage(leg.stage) ? "inactive_stage"
                     : leg.holdAngle         ? "hold_angle"
                                              : "rtl_requested_not_returning";
        out.path = path_;
        if (!path_.empty()) {
            out.activeWaypoint = path_.front();
        }
        out.returnRequested = returnRequested_;
        out.turning = leg.turning;
        return finish(out);
    }

    // 绕行路径逐点跟踪：到点且慢速才出队，已实际到达的反向点供返航重走。
    if (!path_.empty()) {
        const Vec2 front = path_.front();
        if ((position - front).norm() <= config_.waypointReachRadiusM &&
            speed < config_.waypointReachSpeedMps) {
            path_.erase(path_.begin());
            if (!leg.returning) {
                outboundReached_[leg.index].push_back(front);
            }
            decision.turning = true;
            decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::WaypointReached,
                                                     "waypoint_reached", 0, 0});
            if (path_.empty()) {
                decision.resumeLeg = true;
                decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Resumed,
                                                         "path_complete", 0, 0});
            }
        }
    }

    const Vec2 target = (leg.stage == "home" && !leg.finalLeg) ? leg.approach : leg.goal;
    const double targetDistance = (target - position).norm();
    const bool echoPresent = assessment.hasObstacle || assessment.lanePointCount > 0 ||
                             !input.obstacle.obstacleCloudEnuM.empty();
    if (input.obstacle.hasNewFrame) {
        retry_.observe(input.obstacle.sampleTime, !echoPresent, targetDistance);
    }

    auto fillExhausted = [&](AvoidanceDecision& out, const std::string& reason) {
        out.allowedSpeedMps = 0.0;
        out.stopTowardBrake = true;
        out.reason = reason;
        out.path = path_;
        if (!path_.empty()) {
            out.activeWaypoint = path_.front();
        }
        out.nearestObstacleM = assessment.nearestLaneDistanceM;
        if (leg.returning) {
            // 返航途中重试预算耗尽：闭锁，禁止继续规划或恢复；由上层决定中止/人工接管。
            out.mode = AvoidanceMode::Latched;
            out.latched = true;
            latched_ = true;
            latchedReason_ = reason;
            out.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Blocked, reason,
                                                retry_.failures(), static_cast<int>(retry_.maximum())});
        } else {
            out.mode = AvoidanceMode::Retreat;
            out.returnRequested = true;
            if (!returnRequested_ && !leg.rtlRequested) {
                returnRequested_ = true;
                out.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::ReturnRequested,
                                                    reason, retry_.failures(),
                                                    static_cast<int>(retry_.maximum())});
            }
        }
    };

    if (retry_.exhausted()) {
        fillExhausted(decision, "retry_exhausted");
        return finish(decision);
    }

    auto recordFailure = [&](const std::string& reason) {
        const bool added = retry_.failed(input.now, reason, targetDistance);
        if (added) {
            decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::AttemptFailed,
                                                     reason, retry_.failures(),
                                                     static_cast<int>(retry_.maximum())});
        }
        cloud_.clear();
        clearedFrames_ = 0;
        return retry_.exhausted();
    };

    auto clearBrakeForPath = [&](std::vector<Vec2> path) {
        if (retry_.noteResumed()) {
            decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Resumed, "path",
                                                     0, 0});
        }
        path_ = std::move(path);
        stopSince_.reset();
        clearedFrames_ = 0;
        decision.mode = AvoidanceMode::Detour;
        // 旧实现在拿到新路径的同一周期仍保持 tofBrake=true / speedGuard=0；下一周期才放行 0.92。
        decision.allowedSpeedMps = 0.0;
        decision.stopTowardBrake = true;
        decision.reason = "detour_path_found";
        decision.path = path_;
        decision.pathUpdated = true;
        decision.turning = true;
        if (!path_.empty()) {
            decision.activeWaypoint = path_.front();
        }
        decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::DetourFound, "path",
                                                 0, 0});
        budgetExtension += kBudgetExtensionPerWaypointS * static_cast<double>(path_.size());
        decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::BudgetExtended,
                                                 "leg_budget", 0, 0});
    };

    if (!stopSince_.has_value()) {
        const bool bypassActive = !path_.empty();
        const Vec2 goalPoint = bypassActive ? path_.front() : target;
        const double goalDistance = (goalPoint - position).norm();
        if (bypassActive) {
            decision.mode = AvoidanceMode::Detour;
            decision.allowedSpeedMps = config_.obstacle.bypassSpeedLimitMps;
            decision.reason = "detour_following";
        } else if (leg.stage == "out" && speed > cruiseLimit) {
            decision.mode = AvoidanceMode::Slow;
            decision.allowedSpeedMps = cruiseLimit;
            decision.reason = "cruise_limit";
        } else {
            decision.mode = AvoidanceMode::Clear;
            decision.allowedSpeedMps = cruiseLimit;
            decision.reason = assessment.noEchoConfirmed ? "confirmed_no_target" : "clear";
        }
        decision.stopTowardBrake = false;
        decision.path = path_;
        if (bypassActive) {
            decision.activeWaypoint = path_.front();
        }
        decision.returnRequested = returnRequested_;
        decision.nearestObstacleM = assessment.nearestLaneDistanceM;
        decision.turning = leg.turning || decision.turning;

        // 旧放行条件：障碍只在目标剩余距离 + .14 m 内、非转向、且目标距离 > .12 m 时才制动。
        const bool suppressBrake =
            !assessment.hasObstacle || !assessment.nearestLaneDistanceM.has_value() ||
            leg.turning || *assessment.nearestLaneDistanceM > goalDistance + config_.obstacle.targetMarginM ||
            goalDistance <= config_.obstacleBrakeIgnoreDistanceM;
        if (suppressBrake) {
            return finish(decision);
        }
        bool needBrake = true;
        if (speed <= config_.slowObstacleSpeedMps && !input.obstacle.obstacleCloudEnuM.empty()) {
            // 低速时若障碍点全部偏离目标方向 >= .14 m，则视为侧向擦过，不必停车。
            const Vec2 direction = (goalPoint - position) / goalDistance;
            double minLateral = std::numeric_limits<double>::infinity();
            for (const Vec2& point : input.obstacle.obstacleCloudEnuM) {
                const Vec2 delta = point - position;
                const double along = std::clamp(delta.dot(direction), 0.0, goalDistance);
                minLateral = std::min(minLateral, (delta - along * direction).norm());
            }
            if (minLateral >= config_.slowLaneClearanceM) {
                needBrake = false;
            }
        }
        if (!needBrake) {
            return finish(decision);
        }

        // 先制动、停稳后再规划；已有 bypass 被判受阻时消耗一次失败预算。
        stopSince_ = input.now;
        clearedFrames_ = 0;
        cloud_.clear();
        decision.mode = AvoidanceMode::Stop;
        decision.allowedSpeedMps = 0.0;
        decision.stopTowardBrake = true;
        decision.reason = "obstacle_brake";
        decision.path = path_;
        if (!path_.empty()) {
            decision.activeWaypoint = path_.front();
        }
        decision.nearestObstacleM = assessment.nearestLaneDistanceM;
        decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Brake,
                                                 "obstacle_brake", 0, 0});
        if (bypassActive) {
            if (recordFailure("path_blocked")) {
                fillExhausted(decision, "retry_exhausted");
                return finish(decision);
            }
        }
        // 落入下方制动保持/规划流程（旧实现同一 tick 可立即规划）。
    }

    // 默认保持制动；下方仅在明确放行/找到路径时覆盖。
    decision.mode = AvoidanceMode::Stop;
    decision.allowedSpeedMps = 0.0;
    decision.stopTowardBrake = true;
    decision.reason = "braking";
    decision.path = path_;
    if (!path_.empty()) {
        decision.activeWaypoint = path_.front();
    }
    decision.nearestObstacleM = assessment.nearestLaneDistanceM;
    decision.returnRequested = returnRequested_;
    decision.turning = leg.turning || decision.turning;

    const auto failedAt = retry_.failedAt();
    if (input.obstacle.hasNewFrame && (!failedAt.has_value() || input.obstacle.sampleTime > *failedAt)) {
        if (echoPresent) {
            if (retry_.waiting()) {
                cloud_ = input.obstacle.obstacleCloudEnuM;
            } else {
                const auto& newPoints = input.obstacle.obstacleCloudEnuM;
                const std::size_t room =
                    config_.maxCloudPoints > cloud_.size() ? config_.maxCloudPoints - cloud_.size() : 0;
                const std::size_t take = std::min(room, newPoints.size());
                cloud_.insert(cloud_.end(), newPoints.end() - static_cast<std::ptrdiff_t>(take),
                              newPoints.end());
            }
            clearedFrames_ = 0;
        } else {
            ++clearedFrames_;
        }
    }

    if (clearedFrames_ >= config_.resumeClearFrames && speed < config_.clearResumeSpeedMps) {
        const Vec2 goalPoint = path_.empty() ? target : path_.front();
        const Vec2 goalVector = goalPoint - position;
        const double goalLength = goalVector.norm();
        const Vec2 forward{std::cos(navigation.yawEnuRad), std::sin(navigation.yawEnuRad)};
        const bool aligned = goalLength > 0.0 && goalVector.dot(forward) > kAlignedCosine * goalLength;
        const bool retryPass = retry_.waiting() && retry_.clearFrames() >= config_.resumeClearFrames;
        const bool targetIsHome = (target - leg.home).norm() <= config_.targetHomeEpsilonM;
        const bool nearDock = targetIsHome && goalLength < config_.dockingProbeRadiusM;
        if (aligned && (retryPass || nearDock)) {
            stopSince_.reset();
            clearedFrames_ = 0;
            cloud_.clear();
            decision.mode = path_.empty() ? AvoidanceMode::Clear : AvoidanceMode::Detour;
            // 旧实现在放行当 tick 仍保持 tofBrake=true；下一周期才恢复允许速度。
            decision.allowedSpeedMps = 0.0;
            decision.stopTowardBrake = true;
            decision.reason = "obstacle_cleared";
            decision.path = path_;
            decision.activeWaypoint = path_.empty() ? std::nullopt : std::optional<Vec2>{path_.front()};
            if (retry_.noteResumed()) {
                decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Resumed, "clear",
                                                         0, 0});
            }
            decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::Cleared, "tof_clear",
                                                     0, 0});
            return finish(decision);
        }
    }

    if (speed >= config_.planMaxSpeedMps || !retry_.ready(input.now, input.obstacle.sampleTime)) {
        decision.reason = "braking_or_retry_wait";
        return finish(decision);
    }

    if (pendingJob_) {
        if (pendingSentAt_.has_value() && input.now - *pendingSentAt_ > config_.detourTimeout) {
            pendingJob_ = false;
            asyncResultReady_ = false;
            asyncPath_.clear();
            if (recordFailure("timeout")) {
                fillExhausted(decision, "retry_exhausted");
            } else {
                decision.mode = AvoidanceMode::Retry;
                decision.reason = "detour_timeout";
            }
            return finish(decision);
        }
        if (asyncResultReady_) {
            pendingJob_ = false;
            asyncResultReady_ = false;
            std::vector<Vec2> path = std::move(asyncPath_);
            asyncPath_.clear();
            if (!path.empty()) {
                clearBrakeForPath(std::move(path));
            } else if (recordFailure("no_path")) {
                fillExhausted(decision, "retry_exhausted");
            } else {
                decision.mode = AvoidanceMode::Retry;
                decision.reason = "no_path";
            }
            return finish(decision);
        }
        decision.mode = AvoidanceMode::Retry;
        decision.allowedSpeedMps = 0.0;
        decision.stopTowardBrake = true;
        decision.reason = "detour_pending";
        return finish(decision);
    }

    // 旧规则：等待重试时必须有新回波，且非空回波才能再次消耗规划额度。
    if (retry_.waiting() && (!input.obstacle.hasNewFrame || !echoPresent)) {
        decision.reason = "retry_requires_new_echo";
        return finish(decision);
    }
    if (cloud_.empty()) {
        // 没有投影障碍点时不把空点云交给规划器（旧 EGO 对空点云返回无路径，这里同样失败闭锁）。
        if (recordFailure("empty_obstacle_cloud")) {
            fillExhausted(decision, "retry_exhausted");
        } else {
            decision.mode = AvoidanceMode::Retry;
            decision.reason = "empty_obstacle_cloud";
        }
        return finish(decision);
    }

    if (retry_.noteStarted()) {
        decision.events.push_back(AvoidanceEvent{input.now, AvoidanceEventKind::RetryStarted, "retry",
                                                 retry_.failures() + 1,
                                                 static_cast<int>(retry_.maximum())});
    }
    pendingSentAt_ = input.now;
    pendingJob_ = true;
    asyncResultReady_ = false;
    DetourRequest request;
    request.stamp = input.now;
    request.start = position;
    request.goal = target;
    request.targetZ = leg.targetZ;
    request.cloud = cloud_;
    request.failureCount = static_cast<std::size_t>(retry_.failures());
    DetourPlanResult plan;
    if (planner_) {
        plan = planner_(request);
    } else {
        plan = DetourPlanResult{DetourPlanStatus::NoPath, {}, "no_planner"};
    }
    if (plan.status == DetourPlanStatus::Pending) {
        decision.mode = AvoidanceMode::Retry;
        decision.allowedSpeedMps = 0.0;
        decision.stopTowardBrake = true;
        decision.reason = "detour_pending";
        return finish(decision);
    }
    pendingJob_ = false;
    if (plan.status == DetourPlanStatus::Ready && !plan.path.empty()) {
        clearBrakeForPath(std::move(plan.path));
    } else if (recordFailure(plan.reason.empty() ? "no_path" : plan.reason)) {
        fillExhausted(decision, "retry_exhausted");
    } else {
        decision.mode = AvoidanceMode::Retry;
        decision.reason = plan.reason.empty() ? "no_path" : plan.reason;
    }
    return finish(decision);
}

}  // namespace boomBirds::navigation
