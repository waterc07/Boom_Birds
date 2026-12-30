#include "navigation/trajectory/Guidance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::navigation {
namespace {

[[nodiscard]] bool landingConfirmed(const VehicleTelemetry& telemetry) {
    return telemetry.landedKnown && telemetry.landed;
}

[[nodiscard]] double elapsedSeconds(RuntimeTime now, RuntimeTime since) {
    return static_cast<double>((now - since).count()) * 1.0e-9;
}

[[nodiscard]] bool positionWithinTolerance(const NavigationState& navigation, const Vec3& target,
                                           double positionToleranceM, double speedToleranceMps) {
    if (!navigation.positionEnuM.allFinite() || !navigation.velocityEnuMps.allFinite()) {
        return false;
    }
    return (navigation.positionEnuM - target).norm() <= positionToleranceM &&
           navigation.velocityEnuMps.norm() <= speedToleranceMps;
}

[[nodiscard]] double courseTo(const NavigationState& navigation, const Vec3& target) {
    const double dx = target.x() - navigation.positionEnuM.x();
    const double dy = target.y() - navigation.positionEnuM.y();
    if (!std::isfinite(dx) || !std::isfinite(dy) || std::hypot(dx, dy) < 1.0e-9) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return std::atan2(dy, dx);
}

}  // namespace

const char* toString(TrajectoryState state) {
    switch (state) {
        case TrajectoryState::Idle: return "idle";
        case TrajectoryState::Active: return "active";
        case TrajectoryState::Completed: return "completed";
        case TrajectoryState::Failed: return "failed";
    }
    return "unknown";
}

const char* toString(TrajectoryPhase phase) {
    switch (phase) {
        case TrajectoryPhase::Idle: return "idle";
        case TrajectoryPhase::Takeoff: return "takeoff";
        case TrajectoryPhase::Transit: return "transit";
        case TrajectoryPhase::Hold: return "hold";
        case TrajectoryPhase::Return: return "return";
        case TrajectoryPhase::Landing: return "landing";
        case TrajectoryPhase::WaitDisarm: return "wait_disarm";
        case TrajectoryPhase::Completed: return "completed";
        case TrajectoryPhase::Failed: return "failed";
    }
    return "unknown";
}

MissionReference makePathMissionReference(const PathSamples& path, double ageSeconds, RuntimeTime now,
                                          std::uint64_t sequence,
                                          const PathReferenceOptions& options) {
    path.validate();
    if (path.size() < 2) {
        throw TrajectoryError("path reference requires at least two samples");
    }
    if (!std::isfinite(ageSeconds)) {
        throw TrajectoryError("path reference age must be finite");
    }
    if (!std::isfinite(options.maxCommandSpeedMps) || options.maxCommandSpeedMps < 0.0) {
        throw TrajectoryError("path reference maxCommandSpeedMps must be finite and >= 0");
    }
    if (options.yawEnuRad.has_value() && !std::isfinite(*options.yawEnuRad)) {
        throw TrajectoryError("path reference yaw must be finite");
    }
    const Vec3 targetPosition = samplePathVector(path, ageSeconds, PathField::Position);
    const Vec3 targetVelocity = samplePathVector(path, ageSeconds, PathField::Velocity);
    const Vec3 targetAcceleration = samplePathVector(path, ageSeconds, PathField::Acceleration);
    MissionReference reference;
    reference.header.sampleTime = now;
    reference.header.receiveTime = now;
    reference.header.publishTime = now;
    reference.header.sequence = sequence;
    reference.header.valid = true;
    reference.targetPositionEnuM = targetPosition;
    reference.targetVelocityEnuMps = targetVelocity;
    reference.targetAccelerationEnuMps2 = targetAcceleration;
    double yaw = 0.0;
    bool yawRequired = true;
    if (options.yawEnuRad.has_value()) {
        yaw = *options.yawEnuRad;
    } else {
        const Vec2 horizontal{targetVelocity.x(), targetVelocity.y()};
        if (horizontal.norm() >= 0.05) {
            yaw = std::atan2(horizontal.y(), horizontal.x());
        } else {
            // 静止且无显式航向：不伪造航向，让控制器保持当前朝向。
            yawRequired = false;
        }
    }
    reference.yawEnuRad = wrapAngleRad(yaw);
    reference.yawRateRadps = 0.0;
    reference.yawRequired = yawRequired;
    reference.maxCommandSpeedMps = options.maxCommandSpeedMps;
    reference.docking = options.docking;
    return reference;
}

TrajectoryReferencePlayer::TrajectoryReferencePlayer(RoutePlan plan) : plan_(std::move(plan)) {
    validateRoutePlan(plan_);
    returnLegs_ = buildReturnLegs(plan_);
    lastCourseYaw_ = plan_.homeYawEnuRad;
}

void TrajectoryReferencePlayer::begin(RuntimeTime now) {
    state_ = TrajectoryState::Active;
    phase_ = TrajectoryPhase::Takeoff;
    reason_ = "mission_started";
    waypointIndex_ = 0;
    returnIndex_ = 0;
    holdSince_.reset();
    lastUpdate_ = now;
    referenceSequence_ = 0;
    lastCourseYaw_ = plan_.homeYawEnuRad;
}

void TrajectoryReferencePlayer::reset() {
    state_ = TrajectoryState::Idle;
    phase_ = TrajectoryPhase::Idle;
    reason_.clear();
    waypointIndex_ = 0;
    returnIndex_ = 0;
    holdSince_.reset();
    lastUpdate_.reset();
    referenceSequence_ = 0;
    lastCourseYaw_ = plan_.homeYawEnuRad;
}

void TrajectoryReferencePlayer::setFailed(const std::string& reason) {
    state_ = TrajectoryState::Failed;
    phase_ = TrajectoryPhase::Failed;
    reason_ = reason.empty() ? "fault" : reason;
    holdSince_.reset();
}

void TrajectoryReferencePlayer::fail(const std::string& reason) {
    if (state_ == TrajectoryState::Completed || state_ == TrajectoryState::Failed) {
        return;
    }
    setFailed(reason);
}

void TrajectoryReferencePlayer::setCompleted() {
    state_ = TrajectoryState::Completed;
    phase_ = TrajectoryPhase::Completed;
    reason_ = "completed";
    holdSince_.reset();
}

void TrajectoryReferencePlayer::enterLanding(const std::string& reason) {
    phase_ = TrajectoryPhase::Landing;
    reason_ = reason;
    holdSince_.reset();
}

void TrajectoryReferencePlayer::requestLand() {
    if (state_ != TrajectoryState::Active) {
        return;
    }
    if (phase_ == TrajectoryPhase::Landing || phase_ == TrajectoryPhase::WaitDisarm) {
        return;
    }
    // 与 MissionManager 的 Land 命令一致：立即进入 Landing，目标 home，docking=true。
    enterLanding("land_command");
}

void TrajectoryReferencePlayer::advanceOutbound(RuntimeTime now) {
    holdSince_.reset();
    if (waypointIndex_ + 1 < plan_.waypoints.size()) {
        ++waypointIndex_;
        phase_ = TrajectoryPhase::Transit;
        reason_ = "transit";
        return;
    }
    if (!plan_.landAtEnd) {
        // land_at_end=false：最后航点保持 Active/Hold，永不自动 Completed。
        phase_ = TrajectoryPhase::Hold;
        reason_ = "hold_at_end";
        holdSince_ = now;
        return;
    }
    if (returnLegs_.empty()) {
        enterLanding("landing");
        return;
    }
    phase_ = TrajectoryPhase::Return;
    reason_ = "return";
    returnIndex_ = 0;
}

bool TrajectoryReferencePlayer::docking() const {
    return state_ == TrajectoryState::Active &&
           (phase_ == TrajectoryPhase::Landing || phase_ == TrajectoryPhase::WaitDisarm);
}

MissionReference TrajectoryReferencePlayer::update(RuntimeTime now, const NavigationState& navigation,
                                                   const VehicleTelemetry& telemetry,
                                                   bool sessionActive, bool guardBlocked) {
    MissionReference reference;  // header.valid 默认 false
    if (state_ != TrajectoryState::Active) {
        return reference;
    }
    if (lastUpdate_.has_value() && now < *lastUpdate_) {
        lastUpdate_ = now;
        setFailed("clock_non_monotonic");
        return reference;
    }
    lastUpdate_ = now;

    const auto waypointArrived = [&](const RouteWaypoint& waypoint) {
        if (!positionWithinTolerance(navigation, waypoint.positionEnuM, plan_.positionToleranceM,
                                     plan_.speedToleranceMps)) {
            return false;
        }
        if (waypoint.yawEnuRad.has_value() && std::isfinite(navigation.yawEnuRad) &&
            std::abs(wrapAngleRad(navigation.yawEnuRad - *waypoint.yawEnuRad)) > plan_.yawToleranceRad) {
            return false;
        }
        return true;
    };

    if (phase_ == TrajectoryPhase::Landing || phase_ == TrajectoryPhase::WaitDisarm) {
        if (sessionActive) {
            if (phase_ == TrajectoryPhase::Landing) {
                if (landingConfirmed(telemetry)) {
                    phase_ = TrajectoryPhase::WaitDisarm;
                    reason_ = "wait_disarm";
                } else if (!telemetry.armed) {
                    setFailed("unexpected_disarm");
                    return reference;
                }
            } else {
                if (landingConfirmed(telemetry) && !telemetry.armed) {
                    setCompleted();
                    return reference;
                }
                if (!telemetry.armed) {
                    setFailed("unexpected_disarm");
                    return reference;
                }
            }
        }
        // guardBlocked 在 Landing/WaitDisarm 不生效。
    } else if (!sessionActive) {
        holdSince_.reset();
    } else if (guardBlocked) {
        holdSince_.reset();
    } else {
        switch (phase_) {
            case TrajectoryPhase::Takeoff: {
                const RouteWaypoint& waypoint = plan_.waypoints.front();
                if (waypointArrived(waypoint)) {
                    waypointIndex_ = 0;
                    if (waypoint.holdTimeS > 0.0) {
                        phase_ = TrajectoryPhase::Hold;
                        reason_ = "hold";
                        holdSince_ = now;
                    } else {
                        advanceOutbound(now);
                    }
                }
                break;
            }
            case TrajectoryPhase::Transit: {
                const RouteWaypoint& waypoint = plan_.waypoints[waypointIndex_];
                if (waypointArrived(waypoint)) {
                    if (waypoint.holdTimeS > 0.0) {
                        phase_ = TrajectoryPhase::Hold;
                        reason_ = "hold";
                        holdSince_ = now;
                    } else {
                        advanceOutbound(now);
                    }
                }
                break;
            }
            case TrajectoryPhase::Hold: {
                const RouteWaypoint& waypoint = plan_.waypoints[waypointIndex_];
                const bool finalWaypoint = waypointIndex_ + 1 == plan_.waypoints.size();
                const bool holdAtEnd = finalWaypoint && !plan_.landAtEnd;
                if (!holdSince_.has_value()) {
                    holdSince_ = now;
                }
                if (waypoint.holdTimeS <= 0.0) {
                    if (!holdAtEnd) {
                        advanceOutbound(now);
                    }
                } else if (elapsedSeconds(now, *holdSince_) >= waypoint.holdTimeS) {
                    if (holdAtEnd) {
                        holdSince_ = now;
                        reason_ = "hold_at_end";
                    } else {
                        advanceOutbound(now);
                    }
                }
                break;
            }
            case TrajectoryPhase::Return: {
                if (returnIndex_ >= returnLegs_.size()) {
                    enterLanding("landing");
                    break;
                }
                const ReturnLeg& leg = returnLegs_[returnIndex_];
                if (positionWithinTolerance(navigation, leg.targetPositionEnuM,
                                            plan_.positionToleranceM, plan_.speedToleranceMps)) {
                    ++returnIndex_;
                    if (returnIndex_ >= returnLegs_.size()) {
                        enterLanding("landing");
                    }
                }
                break;
            }
            default:
                break;
        }
    }

    if (state_ != TrajectoryState::Active) {
        return reference;
    }

    // 目标/航向/速度上限；guard 时位置保持当前 nav（非有限回退阶段目标）。
    Vec3 targetPosition = plan_.homePositionEnuM;
    double targetYaw = plan_.homeYawEnuRad;
    double maxSpeed = plan_.landingSpeedMps;
    const bool isLandingPhase =
        phase_ == TrajectoryPhase::Landing || phase_ == TrajectoryPhase::WaitDisarm;
    const bool returnsToHome = isLandingPhase;
    bool hasExplicitYaw = true;
    switch (phase_) {
        case TrajectoryPhase::Takeoff: {
            const RouteWaypoint& waypoint = plan_.waypoints.front();
            targetPosition = waypoint.positionEnuM;
            maxSpeed = plan_.takeoffSpeedMps;
            if (waypoint.yawEnuRad.has_value()) {
                targetYaw = *waypoint.yawEnuRad;
            } else {
                hasExplicitYaw = false;
            }
            break;
        }
        case TrajectoryPhase::Transit:
        case TrajectoryPhase::Hold: {
            const RouteWaypoint& waypoint = plan_.waypoints[waypointIndex_];
            targetPosition = waypoint.positionEnuM;
            maxSpeed = waypoint.speedMps;
            if (waypoint.yawEnuRad.has_value()) {
                targetYaw = *waypoint.yawEnuRad;
            } else {
                hasExplicitYaw = false;
            }
            break;
        }
        case TrajectoryPhase::Return: {
            if (returnIndex_ < returnLegs_.size()) {
                const ReturnLeg& leg = returnLegs_[returnIndex_];
                targetPosition = leg.targetPositionEnuM;
                maxSpeed = leg.speedMps;
                if (leg.approach) {
                    targetYaw = plan_.homeYawEnuRad;
                } else {
                    hasExplicitYaw = false;
                }
            }
            break;
        }
        case TrajectoryPhase::Landing:
        case TrajectoryPhase::WaitDisarm:
            targetPosition = plan_.homePositionEnuM;
            targetYaw = plan_.homeYawEnuRad;
            maxSpeed = plan_.landingSpeedMps;
            break;
        default:
            break;
    }
    if (!hasExplicitYaw) {
        const double course = courseTo(navigation, targetPosition);
        if (std::isfinite(course)) {
            targetYaw = course;
            lastCourseYaw_ = course;
        } else {
            targetYaw = lastCourseYaw_;
        }
    }

    const bool guardHold = guardBlocked && (phase_ == TrajectoryPhase::Takeoff ||
                                            phase_ == TrajectoryPhase::Transit ||
                                            phase_ == TrajectoryPhase::Hold ||
                                            phase_ == TrajectoryPhase::Return);
    if (guardHold && navigation.positionEnuM.allFinite()) {
        targetPosition = navigation.positionEnuM;
    }
    if (!targetPosition.allFinite()) {
        targetPosition = Vec3::Zero();
    }
    if (!std::isfinite(targetYaw)) {
        targetYaw = plan_.homeYawEnuRad;
    }
    if (!(std::isfinite(maxSpeed) && maxSpeed > 0.0)) {
        maxSpeed = 0.0;
    }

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
    reference.docking = returnsToHome;
    return reference;
}

}  // namespace boomBirds::navigation
