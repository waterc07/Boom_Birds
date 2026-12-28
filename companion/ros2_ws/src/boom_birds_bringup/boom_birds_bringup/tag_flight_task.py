# ******************************************************************************
# @file           : tag_flight_task.py
# @brief          : 在起飞参考系内推进配置文件定义的独立 Tag 飞行任务。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

"""Fixed flight tasks in the takeoff frame; no planner or output-mode handoff."""
from boom_birds_control.runtime_config import trialFreshness
from dataclasses import dataclass, replace
import math
from pathlib import Path
import yaml
import numpy as np
from .attitude_lifecycle import AttitudeLifecycle
from .flight_session import FlightSession
from .lifecycle import State, offboardObserved
from boom_birds_control.attitude_control import wrap
from boom_birds_control.px4_backend import MANUAL_FLIGHT_MODES


@dataclass(frozen=True)
class LandingFix:
    stamp: float
    target: tuple
    height: float
    source: str = "tag"
    identity_stamp: float = 0.
    yaw_valid: bool = True
    tag_ids: tuple = ()


def consecutiveSamples(previousStamp, samples, stamp, timeoutS):
    """同一身份的新样本计数：首帧或超过 timeout 则重置为 1。"""
    if previousStamp is not None and 0 < stamp - previousStamp <= timeoutS:
        return samples + 1
    return 1


def loadTask(path):
    task = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(task, dict) or task.get("schema") != 1:
        raise ValueError("flight_task_schema")
    if task.get("name") == "front_standoff_hold" or any(str(key).startswith("ram_") for key in task):
        raise ValueError("retired_flight_task")
    names = ("height_m", "max_speed_m_s", "max_accel_m_s2", "max_yaw_rate_rad_s",
             "max_yaw_accel_rad_s2", "position_tolerance_m", "yaw_tolerance_rad",
             "stable_speed_m_s", "settle_s", "stage_timeout_s", "tag_timeout_s",
             "tag_acquire_timeout_s", "tag_loss_timeout_s", "tag_align_m", "tag_align_s", "max_tag_correction_m",
             "max_tag_ground_error_m", "max_radius_m", "ceiling_margin_m",
             "landing_speed_m_s", "max_landing_xy_m_s", "flare_height_m", "flare_speed_m_s",
             "final_land_height_m", "final_land_confirm_s", "final_land_timeout_s")
    if any(type(task.get(k)) not in (int, float) or not math.isfinite(task[k]) or task[k] <= 0 for k in names):
        raise ValueError("flight_task_positive_values")
    if (task["flare_height_m"] >= task["height_m"]
            or task["flare_speed_m_s"] > task["landing_speed_m_s"]
            or task["tag_align_m"] >= task["max_tag_correction_m"]
            or task["yaw_tolerance_rad"] >= math.pi
            or task["final_land_height_m"] >= task["flare_height_m"]):
        raise ValueError("flight_task_bounds")
    if type(task.get("continuous_final_descent", False)) is not bool:
        raise ValueError("flight_task_continuous_final_descent")
    steps = task.get("steps")
    if not isinstance(steps, list) or not steps or steps[-1] != {"action": "land"}:
        raise ValueError("flight_task_final_land")
    if not isinstance(task.get("name"), str) or not task["name"]:
        raise ValueError("flight_task_name")
    for step in steps[:-1]:
        if not isinstance(step, dict) or step.get("action") not in ("hold", "move", "turn", "waypoint"):
            raise ValueError("flight_task_step")
        allowed = {"hold": {"action", "duration_s", "require_tag"},
                   "move": {"action", "forward_m"},
                   "turn": {"action", "yaw_deg"},
                   "waypoint": {"action", "forward_m", "left_m"}}[step["action"]]
        if set(step) != allowed:
            raise ValueError("flight_task_step_fields")
        if step["action"] == "hold":
            if type(step["require_tag"]) is not bool or type(step["duration_s"]) not in (int, float) or not math.isfinite(step["duration_s"]) or step["duration_s"] < 0:
                raise ValueError("flight_task_hold")
        elif step["action"] == "waypoint":
            if any(type(step[key]) not in (int, float) or not math.isfinite(step[key])
                   for key in ("forward_m", "left_m")):
                raise ValueError("flight_task_step_value")
            if math.hypot(step["forward_m"], step["left_m"]) >= task["max_radius_m"]:
                raise ValueError("flight_task_radius")
        else:
            key = "forward_m" if step["action"] == "move" else "yaw_deg"
            if type(step[key]) not in (int, float) or not math.isfinite(step[key]):
                raise ValueError("flight_task_step_value")
            if key == "forward_m" and abs(step[key]) >= task["max_radius_m"]:
                raise ValueError("flight_task_radius")
    return task



def taskFromProfile(config, profile, task, obstacleConfig, *, handover=False):
    from boom_birds_control.attitude_control import AttitudeConfig
    from .attitude_lifecycle import AttitudeMissionConfig
    mission = AttitudeMissionConfig(**profile.get("mission", {}))
    if profile.get("control_mode") == "px4_velocity":
        from boom_birds_control.velocity_guidance import VelocityConfig
        limits = VelocityConfig(**profile["controller"])
        commandLimit = limits.max_command_velocity
    else:
        limits = AttitudeConfig(**profile["controller"])
        commandLimit = limits.max_velocity
    if task["landing_speed_m_s"] > mission.landing_speed:
        raise ValueError("tag_task_landing_speed_exceeds_profile")
    if (max(task["max_speed_m_s"], task["max_landing_xy_m_s"]) > commandLimit
            or task["max_accel_m_s2"] > limits.max_acceleration):
        raise ValueError("tag_task_exceeds_controller_limits")
    if obstacleConfig.braking_accel_m_s2 > limits.max_acceleration:
        raise ValueError("obstacle_braking_exceeds_controller")
    return TagFlightTask(config, mission, task, obstacleConfig, handover=handover,
                         velocityMode=profile.get("control_mode")=="px4_velocity")


def validateTaskConfig(config, profile, task, tagProfile, obstacleProfile, obstacleConfig, flightTrial, *,
                       controlMode, handover, dryRun, testOnly, simulation=False,
                       px4LocalFeedback=False, airborneLanding=False,
                       airborneMessage="airborne_landing_requires_px4_local_feedback"):
    """launch 与任务节点共用的任务准入校验；同一谓词只实现一次。

    flightTrial 由调用方从 profile 计算（launch 与节点使用同一判定）。
    返回按同一份输入构造的任务 FSM，供节点直接使用；launch 只取校验副作用。
    """
    from boom_birds_control.flight_trial import validateTrialTask
    if handover and controlMode == "px4_velocity":
        raise ValueError("velocity_task_has_no_output_handover")
    if testOnly and not dryRun and not simulation:
        raise ValueError("tag_test_only_requires_dry_run")
    simulatedRoute = (simulation and testOnly and airborneLanding and px4LocalFeedback
                      and task["name"] in ("tag_return_turn", "tag_arena_laps"))
    if px4LocalFeedback and (not flightTrial or handover
                             or (task["name"] != "tag_takeoff_land" and not simulatedRoute)):
        raise ValueError("px4_local_feedback_requires_task1_trial")
    if airborneLanding and not px4LocalFeedback:
        raise ValueError(airborneMessage)
    if not simulatedRoute:
        if any(step["action"] == "waypoint" for step in task["steps"]):
            raise ValueError("arena_waypoints_require_isolated_simulation")
        validateTrialTask([profile, tagProfile, obstacleProfile], task)
    return taskFromProfile(config, profile, task, obstacleConfig, handover=handover)


def handoverSourceAllowed(source, handover):
    """平台交接只接受完整身份解码；关闭交接时保留旧的解码/特征两条末段路径。"""
    if handover:
        return source == "tag"
    return source in ("tag", "resolved_tag")


def smoothSegment(elapsed, duration):
    u = min(1., max(0., elapsed / duration))
    return (10*u**3-15*u**4+6*u**5,
            (30*u**2-60*u**3+30*u**4)/duration,
            (60*u-180*u**2+120*u**3)/duration**2)


def trapezoidDuration(distance, speed, acceleration):
    if distance <= 0: return .02
    peak = min(speed, math.sqrt(distance*acceleration))
    return distance/peak+peak/acceleration


def trapezoidSegment(elapsed, distance, speed, acceleration):
    if distance <= 0: return 1., 0., 0.
    peak = min(speed, math.sqrt(distance*acceleration))
    ramp = peak/acceleration
    duration = distance/peak+ramp
    t = max(0., elapsed)
    if t >= duration: return 1., 0., 0.
    if t < ramp:
        p, v, a = .5*acceleration*t*t, acceleration*t, acceleration
    elif t < duration-ramp:
        p, v, a = .5*peak*ramp+peak*(t-ramp), peak, 0.
    else:
        remaining=duration-t
        p, v, a = distance-.5*acceleration*remaining*remaining, acceleration*remaining, -acceleration
    return p/distance, v/distance, a/distance


class TagFlightTask(AttitudeLifecycle):
    requiresPlanner = False

    def __init__(self, config, mission, task, obstacleConfig=None, handover=False, velocityMode=False):
        super().__init__(config.withOverrides(takeoff_altitude_agl_m=task["height_m"],
                                              hold_lock_min_altitude_agl_m=task["height_m"]), mission)
        self.task = task
        self.velocityMode = bool(velocityMode)
        self.motionClock = None
        # 交接开启时，末段必须由完整身份解码进入平台速度接管；只靠局部特征的
        # 定位置信不能在 VIO 退出后继续使用，因此不作为交接入口。
        self.handover = bool(handover)
        self.landingInputsReady = True
        self.relaxTrialDepthCoverage = False
        self.useForwardDepth = True
        self.airborneLanding = False
        self.airborneRouteGroundZ = None
        self.airborneTagSearchHeight = None
        self._handoffStreamSince = None
        self._trialObstacleBlocked = False
        self._lastTrialClearStamp = None
        from .task_depth_guard import ObstacleConfig, ObstacleReport
        # TEST-ONLY 夹具兜底；生产入口总是传入 loadObstacleConfig 的结果。
        self.obstacleConfig = obstacleConfig or ObstacleConfig()
        self.obstacle = ObstacleReport(-math.inf,"UNKNOWN","depth_missing")
        self.validateBudget()
        self.currentYaw = None
        self.fix = None
        self.resetTask()


    def validateBudget(self):
        elapsed = ((trapezoidDuration(self.task["height_m"],self.mission.takeoff_speed,self.task["max_accel_m_s2"])
                    if self.velocityMode else 1.875*self.task["height_m"]/self.mission.takeoff_speed)
                   + self.config.stable_duration_s)
        forward = left = yaw = 0.
        for step in self.task["steps"]:
            if step["action"] == "land":
                if self.handover:
                    elapsed += self.task["tag_acquire_timeout_s"]
                break
            distance = angle = 0.
            if step["action"] in ("move", "waypoint"):
                nextForward, nextLeft = step["forward_m"], step.get("left_m", 0.)
                distance = math.hypot(nextForward-forward, nextLeft-left)
                forward, left = nextForward, nextLeft
            elif step["action"] == "turn":
                nextYaw = math.radians(step["yaw_deg"])
                angle, yaw = abs(nextYaw-yaw), nextYaw
            duration = max(.02, 1.875*distance/self.task["max_speed_m_s"],
                math.sqrt(5.774*distance/self.task["max_accel_m_s2"]),
                1.875*angle/self.task["max_yaw_rate_rad_s"],
                math.sqrt(5.774*angle/self.task["max_yaw_accel_rad_s2"]))
            if self.velocityMode:
                duration=max(trapezoidDuration(distance,self.task["max_speed_m_s"],self.task["max_accel_m_s2"]),
                             trapezoidDuration(angle,self.task["max_yaw_rate_rad_s"],self.task["max_yaw_accel_rad_s2"]))
            elapsed += duration+max(self.task["settle_s"],step.get("duration_s",0.))
        if elapsed >= self.mission.flight_budget_s-self.mission.landing_reserve_s:
            raise ValueError("tag_task_nominal_duration_exceeds_flight_budget")

    def motionTime(self, now):
        return now if self.motionClock is None else self.motionClock()

    def resetTask(self):
        self.flightSession = FlightSession()
        from .task_avoidance import TaskAvoidance
        self.avoidance = TaskAvoidance(self.task,self.obstacleConfig)
        self.obstacleMissionFailed = self.reachedHome = False
        self.savedPhase = None
        self.stageIndex = -1
        self.phase = "IDLE"
        self.yawSetpoint = None
        self.initialYaw = None
        self.stageSince = self.stageMotionSince = self.settleSince = self.alignSince = None
        self.segmentStart = self.segmentGoal = None
        self.segmentYawStart = self.segmentYawGoal = None
        self.segmentDuration = 0.02
        self.landingSetpoint = None
        self.landingVelocity = (0.,)*3
        self.lastLandingTick = None
        self.landingSince = None
        self.tagCaptured = False
        self.tagSamples = 0
        self.lastTagStamp = self.tagCaptureStamp = None
        self.approachFix = self.lastApproachStamp = None
        self.approachSamples = 0
        self.approachTakeover = False
        self.lastTagSearch = None
        self.inertialTurnHold = self.inertialTurnYaw = None
        self.lastConfirmedFix = None
        self.nativeLandStarted = None
        self.nativeLandConfirmed = False
        self.nearGroundSince = None
        self.finalCaptureZ = None
        self.fix = None
        # 交接证据：身份、来源、连续样本数、采样时刻与偏航有效性；单帧不成立。
        self.capture = dict(ready=False, reason="not_captured")

    def start(self, session, goal, now):
        accepted = super().start(session, goal, now)
        if accepted:
            self.resetTask()
            self._handoffStreamSince = None
            if self.airborneLanding:
                self.armRequested = True
        return accepted

    def freshFix(self, now):
        fix = self.fix
        return (fix is not None and math.isfinite(fix.stamp)
                and 0 <= now-fix.stamp <= trialFreshness(self.task["tag_timeout_s"])
                and len(fix.target) == 3 and all(math.isfinite(v) for v in (*fix.target, fix.height))
                and fix.height > 0 and self.groundZ is not None
                and abs(fix.target[2]-self.groundZ) <= self.task["max_tag_ground_error_m"])

    def airborneTagReady(self, now, position, velocity):
        if self.airborneRouteGroundZ is not None:
            return bool(math.hypot(*velocity) <= .15
                        and abs(position[2] - self.airborneRouteGroundZ - self.task["height_m"]) <= .15)
        fix = self.fix
        return bool(
            math.hypot(*velocity) <= .15 and fix is not None and fix.yaw_valid
            and 0 <= now-fix.stamp <= trialFreshness(self.task["tag_timeout_s"])
            and self.task["final_land_height_m"] < fix.height <= 1.2
            and position[2]-fix.target[2] <= self.task["height_m"]+self.task["ceiling_margin_m"]
            and math.dist(position[:2], fix.target[:2]) <= self.task["max_tag_correction_m"])

    def _precheckActions(self, now, observation, poseFresh):
        if not self.landingInputsReady:
            if now-self.entered>self.config.precheck_timeout_s:
                return self.latch(now,"landing_inputs_precheck_unavailable")
            return []
        if not self.obstacleClear(now):
            if now-self.entered > self.config.precheck_timeout_s:
                return self.latch(now,"obstacle_precheck_unavailable")
            return []
        if self.currentYaw is None or not math.isfinite(self.currentYaw):
            if now-self.entered > self.config.precheck_timeout_s:
                return self.latch(now, "task_heading_missing")
            return []
        if self.airborneLanding:
            if (observation.armed and observation.landed == 2 and poseFresh and observation.sensors_ready
                    and observation.connected and observation.mode_detail in MANUAL_FLIGHT_MODES
                    and self.airborneTagReady(now, observation.position, observation.velocity)):
                self.groundZ = (self.fix.target[2] if self.airborneRouteGroundZ is None
                                else self.airborneRouteGroundZ)
                self.boot_epoch = observation.boot_epoch
                self.hold = self.takeoffOrigin = tuple(observation.position)
                self.initialYaw = self.yawSetpoint = self.currentYaw
                self.phase = "AIRBORNE_PRESTREAM"
                self.transition(State.HOLD_READY, now)
                return ["hold_setpoint"]
            if now-self.entered >= self.config.precheck_timeout_s:
                return self.latch(now, "airborne_landing_inputs_not_ready")
            return []
        actions = super()._precheckActions(now, observation, poseFresh)
        if self.state == State.HOLD_READY:
            self.initialYaw = self.yawSetpoint = self.currentYaw
            self.phase = "TAKEOFF"
        return actions

    def _holdReadyActions(self, now, observation, poseFresh):
        if self.airborneLanding:
            offboard = offboardObserved(observation)
            if not offboard and (not observation.connected or observation.mode_detail not in MANUAL_FLIGHT_MODES):
                return self.latch(now, "airborne_manual_mode_lost")
            if (not observation.armed or observation.landed != 2 or not poseFresh
                    or not self.landingInputsReady or math.dist(observation.position, self.hold) > .20):
                return self.latch(now, "airborne_handoff_not_stable")
            if now-self.entered >= self.config.hold_ready_timeout_s:
                return self.latch(now, "airborne_offboard_timeout")
            tagReady = self.airborneTagReady(now, observation.position, observation.velocity)
            streamReady = observation.sending and observation.sensors_ready
            if offboard:
                if self.flightStarted is None or self.phase != "WAIT_OFFBOARD" or not streamReady or not tagReady:
                    return self.latch(now, "airborne_offboard_before_ready")
                if self.airborneRouteGroundZ is None:
                    self.stageIndex = len(self.task["steps"])-2
                else:
                    self.transition(State.EXECUTING, now)
                self.beginStage(now)
                return ["hold_setpoint"]
            if not streamReady:
                self._handoffStreamSince = None
                self.phase = "AIRBORNE_PRESTREAM"
                return ["hold_setpoint"]
            if self._handoffStreamSince is None:
                self._handoffStreamSince = now
            if tagReady and now-self._handoffStreamSince >= max(1., self.mission.prestream_s):
                self.phase = "WAIT_OFFBOARD"
            else:
                self.phase = "AIRBORNE_PRESTREAM"
            return ["hold_setpoint"]
        if not self.airborneHold:
            if not self.obstacleClear(now):
                if now-self.entered > self.config.hold_ready_timeout_s:
                    return self.latch(now,"obstacle_prearm_unavailable")
                return ["hold_setpoint"]
            return super()._holdReadyActions(now, observation, poseFresh)
        self.hold = (*self.takeoffOrigin[:2], self.groundZ+self.task["height_m"])
        self.transition(State.EXECUTING, now)
        self.beginStage(now)
        return ["hold_setpoint"]


    def _takeoffActions(self, now, observation):
        if not observation.armed and now-self.entered >= self.config.mode_timeout_s:
            return self.latch(now,"arming_not_confirmed")
        duration = (trapezoidDuration(self.task["height_m"],self.mission.takeoff_speed,self.task["max_accel_m_s2"])
                    if self.velocityMode else 1.875*self.task["height_m"]/self.mission.takeoff_speed)
        target = (*self.takeoffOrigin[:2],self.groundZ+self.task["height_m"])
        ready = (observation.armed and observation.landed == 2
            and now-self.flightStarted >= duration
            and 0 <= observation.pose_age <= self.config.pose_timeout_s
            and math.dist(observation.position,target) <= self.task["position_tolerance_m"]
            and math.hypot(*observation.velocity) <= self.task["stable_speed_m_s"])
        self.settleSince = (now if self.settleSince is None else self.settleSince) if ready else None
        if self.settleSince is not None and now-self.settleSince >= self.config.stable_duration_s:
            self.hold = tuple(target)
            self.airborneHold = True
            self.settleSince = None
            self.transition(State.HOLD_READY,now)
        return ["hold_setpoint"]

    def beginStage(self, now):
        self.stageIndex += 1
        self.stageSince, self.settleSince = now, None
        self.stageMotionSince = self.motionTime(now)
        step = self.task["steps"][self.stageIndex]
        self.phase = step["action"].upper()
        self.segmentStart = tuple(self.hold)
        self.segmentGoal = tuple(self.hold)
        self.segmentYawStart = self.yawSetpoint
        self.segmentYawGoal = self.yawSetpoint
        if step["action"] in ("move", "waypoint"):
            forward, left = step["forward_m"], step.get("left_m", 0.)
            if (self.airborneRouteGroundZ is not None and forward == left == 0
                    and self.stageIndex + 1 == len(self.task["steps"])-1):
                self.phase = "RETURN_LANDING"
            else:
                self.phase = "MOVE"
            c, s = math.cos(self.initialYaw), math.sin(self.initialYaw)
            self.segmentGoal = (self.takeoffOrigin[0]+forward*c-left*s,
                                self.takeoffOrigin[1]+forward*s+left*c,
                                self.groundZ+self.task["height_m"])
        elif step["action"] == "turn":
            # Unwrapped +180 degrees specifies a positive rotation even across +/-pi.
            self.segmentYawGoal = self.initialYaw+math.radians(step["yaw_deg"])
        distance = math.dist(self.segmentStart, self.segmentGoal)
        angle = abs(self.segmentYawGoal-self.segmentYawStart)
        self.segmentDuration = max(.02, 1.875*distance/self.task["max_speed_m_s"],
            math.sqrt(5.774*distance/self.task["max_accel_m_s2"]),
            1.875*angle/self.task["max_yaw_rate_rad_s"],
            math.sqrt(5.774*angle/self.task["max_yaw_accel_rad_s2"]))
        if self.velocityMode:
            self.segmentDuration=max(trapezoidDuration(distance,self.task["max_speed_m_s"],self.task["max_accel_m_s2"]),
                trapezoidDuration(angle,self.task["max_yaw_rate_rad_s"],self.task["max_yaw_accel_rad_s2"]))
        self.hold = self.segmentGoal
        if step["action"] == "land":
            self.phase = "TAG_ACQUIRE"
            self.alignSince = None
            self.landingCaptureSamples = 0
            self.landingCaptureStamp = None
            self.landingSetpoint = list(self.segmentGoal)
            self.lastLandingTick = self.motionTime(now)
            if not self.handover:
                # 捕获、对准和下降共用一份降落预留；捕获成功不重置计时。
                self.landingOrigin = tuple(self.hold)
                self.landSince = None
                self.disarmRequested = False
                self._revoke("landing")
                self.transition(State.LANDING, now)

    def latch(self, now, reason, detail=None):
        fault = {"manual_mode": "offboard_lost", "status_missing": "telemetry_stall",
                 "final_land_status_missing": "telemetry_stall"}.get(reason, reason)
        self.flightSession.fail(fault)
        return super().latch(now, reason, detail)

    def platformComplete(self, now, status, failure):
        # 平台接管后导航状态停发，只接受平台本周期回读。闸门已检查来源、序号和时效。
        session = self.flightSession
        if failure:
            session.fail(failure)
        elif status.get("session") != self.session:
            session.fail("session_changed")
        elif type(status.get("fcu_epoch")) is not int or status["fcu_epoch"] >> 32 != self.boot_epoch:
            session.fail("flight_controller_restart")
        else:
            session.lastStamp = now
            session.taskPhase("PLATFORM_LANDING", waitingDisarm=True)
            if status.get("landed_disarmed") is True:
                session.observeControl(False, False, True, nativeLand=True)
        return session.stopped

    def tick(self, now, observation):
        session = self.flightSession
        if session.stopped:
            return []
        if not math.isfinite(now) or (session.lastStamp is not None and now < session.lastStamp):
            return self.latch(now, "clock_reset")
        session.lastStamp = now
        native = self.nativeLandStarted is not None
        # 切入 Offboard 之前允许人工悬停预流。交接后沿用 PX4 完整模式名。
        if session.active and observation.session == self.session and (
                self.boot_epoch is None or observation.boot_epoch == self.boot_epoch):
            if not observation.connected or not 0 <= observation.status_age <= self.config.status_timeout_s:
                return self.latch(now, "final_land_status_missing" if native else "status_missing")
            landing = self.state == State.LANDING
            final = native and (self.nativeLandConfirmed or observation.mode_detail == "auto:land")
            if landing and observation.landed == 1 and (final or self.handover):
                session.taskPhase(self.phase, waitingDisarm=True)
            session.observeControl(observation.armed, offboardObserved(observation),
                                   observation.landed == 1, nativeLand=final)
            if session.state == "FAULT_LATCHED":
                return self.latch(now, "manual_mode" if session.reason == "offboard_lost"
                                  else "landed_or_disarmed")
            if session.state == "COMPLETE":
                self.transition(State.COMPLETE, now, session.reason)
                return ["cancel"]
        actions = self._taskTick(now, observation)
        if (self.flightStarted is not None and observation.armed and offboardObserved(observation)
                and not session.stopped):
            session.observeControl(True, True, observation.landed == 1)
            session.taskPhase(self.phase, landing=self.state == State.LANDING,
                              waitingDisarm=self.disarmRequested)
        return actions

    def _taskTick(self, now, observation):
        if (self.airborneLanding and self.state == State.HOLD_READY and self.flightStarted is None
                and observation.connected and observation.session == self.session
                and 0 <= observation.status_age <= self.config.status_timeout_s and offboardObserved(observation)):
            # 即使接管条件已丢失，也要记录飞控确实切进过 Offboard，以便闭锁时请求后备 Land。
            self.flightStarted = now
        if self.relaxTrialDepthCoverage:
            report = self.obstacle
            if 0 <= now-report.stamp <= self.obstacleConfig.depth_timeout_s:
                if report.state == "BLOCKED":
                    self._trialObstacleBlocked = True
                elif report.state == "CLEAR":
                    self._trialObstacleBlocked = False
            report = self.obstacleReport(now)
            if report.state == "CLEAR":
                self._lastTrialClearStamp = report.stamp
            elif report.reason not in ("depth_stale", "corridor_depth_unknown", "trial_depth_grace"):
                self._lastTrialClearStamp = None
        if self.state == State.LANDING and self.nativeLandStarted is not None:
            return self.nativeFinalTick(now,observation)
        if (self.state == State.LANDING and not self.handover
                and observation.landed == 1):
            return self.latch(now, "landing_before_px4_land")
        if self.state not in (State.IDLE, State.PRECHECK, State.COMPLETE, State.FAULT_LATCHED):
            p = observation.position
            if all(math.isfinite(v) for v in p) and self.takeoffOrigin is not None:
                if (math.dist(p[:2], self.takeoffOrigin[:2]) > self.task["max_radius_m"]
                        or p[2] > self.groundZ+self.task["height_m"]+self.task["ceiling_margin_m"]):
                    return self.latch(now, "task_flight_boundary")
        if (self.airborneTagSearchHeight is not None and observation.armed
                and self.freshFix(now) and self.fix.yaw_valid
                and self.fix.source in ("tag", "resolved_tag")):
            self.rememberTagSearch(now, self.fix, observation.position)
        actions = super().tick(now, observation)
        if (observation.armed and self.state in (State.TAKEOFF,State.HOLD_READY,State.LANDING)
                and not self.landingInputsReady):
            return self.latch(now,"landing_sensor_link")
        if (observation.armed and self.state in (State.TAKEOFF,State.HOLD_READY,State.LANDING)
                and not self.obstacleClear(now)):
            return self.latch(now,"obstacle_during_vertical_flight")
        return actions

    def _offboardPendingActions(self, now, observation):
        if not self.landingInputsReady:
            return self.latch(now,"landing_inputs_missing_before_arm")
        if not self.obstacleClear(now):
            return self.latch(now,"obstacle_before_arm")
        if (self.currentYaw is None or not 0 <= observation.pose_age <= self.config.pose_timeout_s
                or not observation.alignment or not observation.sensors_ready or not observation.sending):
            if now-self.entered >= self.config.mode_timeout_s:
                return self.latch(now,"inputs_not_ready_before_arm")
            return ["hold_setpoint"]
        return super()._offboardPendingActions(now,observation)

    def resumeInertialHold(self, now, yaw):
        self.segmentStart = self.inertialTurnHold
        self.segmentYawStart = self.inertialTurnYaw = yaw
        self.yawSetpoint = yaw
        if self.phase == "TURN":
            self.segmentYawGoal = yaw + wrap(self.segmentYawGoal - yaw)
        else:
            self.segmentYawGoal = yaw
        distance = math.dist(self.segmentStart, self.segmentGoal)
        angle = abs(self.segmentYawGoal - yaw)
        self.segmentDuration = max(
            trapezoidDuration(distance, self.task["max_speed_m_s"], self.task["max_accel_m_s2"]),
            trapezoidDuration(angle, self.task["max_yaw_rate_rad_s"], self.task["max_yaw_accel_rad_s2"]))
        self.stageMotionSince = self.motionTime(now)
        self.settleSince = self.inertialTurnHold = self.inertialTurnYaw = None

    def holdSetpoint(self, now):
        if self.inertialTurnHold is not None and self.state == State.EXECUTING:
            self.yawSetpoint = self.inertialTurnYaw
            return self.inertialTurnHold, (0.,)*3, (0.,)*3
        if self.velocityMode and self.state == State.TAKEOFF and self.flightStarted is not None:
            d=self.task["height_m"]
            s,ds,dds=trapezoidSegment(now-self.flightStarted,d,self.mission.takeoff_speed,self.task["max_accel_m_s2"])
            return (*self.takeoffOrigin[:2],self.groundZ+s*d),(0.,0.,ds*d),(0.,0.,dds*d)
        if self.state == State.EXECUTING and self.avoidance.active:
            p,v,a,yaw = self.avoidance.sample(now)
            self.yawSetpoint = yaw
            return p,v,a
        if self.state == State.EXECUTING and self.stageIndex >= 0:
            if self.phase == "TAG_ACQUIRE":
                return tuple(self.landingSetpoint), (0.,)*3, (0.,)*3
            elapsed = self.motionTime(now) - self.stageMotionSince
            if self.velocityMode:
                distance=math.dist(self.segmentGoal,self.segmentStart)
                angle=abs(self.segmentYawGoal-self.segmentYawStart)
                s,ds,dds=trapezoidSegment(elapsed,distance if distance else angle,
                    self.task["max_speed_m_s"] if distance else self.task["max_yaw_rate_rad_s"],
                    self.task["max_accel_m_s2"] if distance else self.task["max_yaw_accel_rad_s2"])
            else:
                s, ds, dds = smoothSegment(elapsed, self.segmentDuration)
            delta = np.asarray(self.segmentGoal)-self.segmentStart
            self.yawSetpoint = self.segmentYawStart+s*(self.segmentYawGoal-self.segmentYawStart)
            return tuple(np.asarray(self.segmentStart)+s*delta), tuple(ds*delta), tuple(dds*delta)
        if self.state == State.LANDING and self.landingSetpoint is not None:
            return tuple(self.landingSetpoint), self.landingVelocity, (0.,)*3
        return super().holdSetpoint(now)

    def confirmedApproach(self, now):
        fix = self.approachFix
        if (fix is None or fix.source != "tag_approach"
                or not 0 <= self.motionTime(now)-fix.stamp <= trialFreshness(self.task["tag_timeout_s"])
                or abs(fix.target[2]-self.groundZ) > self.task["max_tag_ground_error_m"]
                or math.dist(fix.target[:2], self.segmentGoal[:2]) > self.task["max_tag_correction_m"]):
            self.lastApproachStamp, self.approachSamples = None, 0
            return None
        if fix.stamp != self.lastApproachStamp:
            self.approachSamples = consecutiveSamples(self.lastApproachStamp, self.approachSamples, fix.stamp,
                                                      trialFreshness(self.task["tag_timeout_s"]))
            self.lastApproachStamp = fix.stamp
        return fix if self.approachSamples >= 4 else None

    def rememberTagSearch(self, now, fix, position):
        if (self.airborneTagSearchHeight is not None and self.takeoffOrigin is not None
                and all(math.isfinite(v) for v in (*fix.target, *position))
                and math.dist(fix.target[:2], self.takeoffOrigin[:2]) <= self.task["max_tag_correction_m"]):
            key = fix.stamp, fix.source
            if self.lastTagSearch is None or self.lastTagSearch[3:] != key:
                self.lastTagSearch = (self.motionTime(now), tuple(fix.target), tuple(position), *key)

    def trackLandingXY(self, target, dt):
        delta = np.asarray(target[:2])-self.landingSetpoint[:2]
        length = float(np.linalg.norm(delta))
        limit = self.task["max_landing_xy_m_s"]*dt
        self.landingSetpoint[:2] = np.asarray(self.landingSetpoint[:2])+delta*min(1., limit/max(length, 1e-9))

    def _executingActions(self, now, observation):
        if (self.currentYaw is None or not math.isfinite(self.currentYaw)
                or not 0 <= observation.pose_age <= self.config.pose_timeout_s):
            return ["hold_setpoint"]
        a=self.avoidance
        if (not self.landingInputsReady and a.active and a.purpose!="RETURN"
                and a.intent not in ("RETURN","LAND")):
            a.brake(now,observation,self.currentYaw,"RETURN")
        avoidance = self.avoidanceActions(now,observation) if self.useForwardDepth else None
        if avoidance is not None:
            return avoidance
        if not self.landingInputsReady:
            if self.reachedHome or not self.useForwardDepth:
                return self.latch(now,"home_landing_inputs_unavailable")
            self.savedPhase=self.phase
            a.begin(now,observation,self.currentYaw,goal=self.segmentGoal,goalYaw=self.segmentYawGoal,
                allowDetour=False,deadline=self.flightStarted+self.mission.flight_budget_s-self.mission.landing_reserve_s)
            self.phase="LANDING_INPUT_BRAKE"
            return ["cancel","disable_planner","hold_setpoint"]
        if self.inertialTurnHold is not None:
            return ["hold_setpoint"]
        if self.phase == "TAG_ACQUIRE":
            return self.landingActions(now, observation, acquiring=True)
        if self.phase == "RETURN_LANDING":
            approach = self.confirmedApproach(now)
            if approach is not None:
                self.rememberTagSearch(now, approach, observation.position)
                self.beginStage(now)
                self.landingSetpoint = list(observation.position)
                self.approachTakeover = True
                return ["hold_setpoint"]
        step = self.task["steps"][self.stageIndex]
        self.holdSetpoint(now)
        arrived = (self.motionTime(now)-self.stageMotionSince >= self.segmentDuration
                   and math.dist(observation.position, self.segmentGoal) <= self.task["position_tolerance_m"]
                   and math.hypot(*observation.velocity) <= self.task["stable_speed_m_s"]
                   and abs(wrap(self.currentYaw-self.segmentYawGoal)) <= self.task["yaw_tolerance_rad"])
        requiresTag = step["action"] == "hold" and step["require_tag"]
        validTag = self.freshFix(now) and self.fix.source in ("tag","resolved_tag") and math.dist(self.fix.target[:2],self.takeoffOrigin[:2]) <= self.task["max_tag_correction_m"]
        if requiresTag and validTag:
            stamp = self.fix.stamp if self.tagCaptureStamp is None else self.tagCaptureStamp
            if stamp != self.lastTagStamp:
                self.tagSamples = consecutiveSamples(self.lastTagStamp, self.tagSamples, stamp,
                                                     trialFreshness(self.task["tag_timeout_s"]))
                self.lastTagStamp = stamp
        self.tagCaptured = requiresTag and validTag and self.tagSamples >= 4
        if arrived:
            if self.settleSince is None:
                self.settleSince = now
            dwell = max(self.task["settle_s"], step.get("duration_s", 0.))
            if now-self.settleSince >= dwell and (not requiresTag or self.tagCaptured):
                self.yawSetpoint = self.segmentYawGoal
                self.beginStage(now)
        else:
            self.settleSince = None
        if self.enforceTaskDeadlines and now-self.stageSince > self.segmentDuration+self.task["stage_timeout_s"]:
            return self.latch(now, "task_stage_timeout")
        return ["hold_setpoint"]


    def handoverEvidence(self):
        """平台交接前必须成立的 Tag 证据；供任务闸门读取，不接受单帧检测。"""
        return dict(self.capture)

    def handoverYawOffset(self):
        """相对板 +x 的末段航向偏置：任务 2 保持起飞航向 +180°。"""
        if self.initialYaw is None or self.segmentYawGoal is None:
            return 0.
        return wrap(self.segmentYawGoal-self.initialYaw)

    def obstacleClear(self, now):
        if not self.useForwardDepth:
            return True
        report = self.obstacleReport(now)
        return report.state == "CLEAR" or report.reason == "trial_depth_grace"

    def obstacleReport(self, now):
        from .task_depth_guard import ObstacleReport
        if not self.useForwardDepth:
            return ObstacleReport(-math.inf, "UNKNOWN", "forward_depth_disabled")
        report = self.obstacle
        if report.stamp == -math.inf:
            return report
        if not 0 <= now-report.stamp <= self.obstacleConfig.depth_timeout_s:
            reason = "depth_future" if report.stamp > now else "depth_stale"
            report = ObstacleReport(report.stamp, "UNKNOWN", reason)
        if not self.relaxTrialDepthCoverage or self._trialObstacleBlocked:
            return report
        if (report.state == "UNKNOWN" and report.reason == "corridor_depth_unknown"
                and report.valid_coverage is not None and report.valid_coverage >= .30):
            return replace(report, state="CLEAR", reason="trial_corridor_coverage_accepted")
        verticalPhase = self.state in (State.PRECHECK, State.HOLD_READY, State.OFFBOARD_PENDING,
                                       State.TAKEOFF, State.LANDING)
        stationaryHold = self.state == State.EXECUTING and self.phase == "HOLD"
        if ((verticalPhase or stationaryHold) and not self.avoidance.active
                and report.state == "UNKNOWN"
                and report.reason in ("depth_stale", "corridor_depth_unknown")
                and self._lastTrialClearStamp is not None
                and 0 <= now-self._lastTrialClearStamp <= trialFreshness(.60)):
            return replace(report, reason="trial_depth_grace")
        return report

    def avoidanceActions(self, now, observation):
        from .task_depth_guard import ObstacleReport
        a = self.avoidance
        report = self.obstacleReport(now)
        if a.home is None:
            a.home = np.array([*self.takeoffOrigin[:2],self.groundZ+self.task["height_m"]])
            a.breadcrumbs.append(a.home.copy())
        if not a.active:
            if not a.record(observation.position):
                report = ObstacleReport(now,"UNKNOWN","breadcrumb_capacity")
            if report.state == "CLEAR" or report.reason == "trial_depth_grace":
                return None
            if self.obstacleMissionFailed and self.phase == "TAG_ACQUIRE":
                return self.latch(now,"return_landing_depth_unavailable")
            self.savedPhase = self.phase
            allowDetour = self.landingInputsReady and self.phase == "MOVE" and report.state == "BLOCKED" and not report.emergency
            a.begin(now,observation,self.currentYaw,goal=self.segmentGoal,goalYaw=self.segmentYawGoal,
                    allowDetour=allowDetour,
                    deadline=self.flightStarted+self.mission.flight_budget_s-self.mission.landing_reserve_s)
            self.phase = "OBSTACLE_BRAKE"
            return ["cancel","disable_planner","hold_setpoint"]
        if (a.purpose == "DETOUR" and a.state != "BRAKE"
                and a.routeCost(observation.position,self.currentYaw,a.returnPoints(observation.position))
                    +self.obstacleConfig.brake_timeout_s >= a.deadline-now):
            a.brake(now,observation,self.currentYaw,"RETURN")
        result = a.tick(now,observation,self.currentYaw,report)
        self.phase = (a.purpose or a.intent)+"_"+a.state
        if result == "LAND":
            self.obstacleMissionFailed = True
            return self.latch(now,a.reason or "avoidance_failed")
        if result == "HOME":
            self.obstacleMissionFailed = self.reachedHome = True
            self.hold = tuple(a.home)
            self.yawSetpoint = self.currentYaw
            if not any(step.get("require_tag",False) for step in self.task["steps"]):
                self.phase = "RETURN_NATIVE_LAND"
                return self.latch(now,"returned_home_native_land")
            self.phase = "TAG_ACQUIRE"
            self.stageSince = now
            self.lastLandingTick = self.motionTime(now)
            self.alignSince = None
            self.segmentGoal = tuple(a.home)
            self.landingSetpoint = list(a.home)
            return ["hold_setpoint"]
        if result == "RESUME":
            self.phase = self.savedPhase
            self.stageSince,self.settleSince = now,None
            self.stageMotionSince = self.motionTime(now)
            self.segmentStart = tuple(observation.position)
            self.segmentYawStart = self.yawSetpoint = self.currentYaw
            self.segmentDuration = a.segmentDuration(math.dist(self.segmentStart,self.segmentGoal),
                                                       self.segmentYawGoal-self.segmentYawStart)
        return ["hold_setpoint"]

    def land(self, now):
        # An operator LAND or exhausted budget uses native Land; it must not invent a Tag fix.
        return self.latch(now, "task_land_requested")


    def nativeFinalTick(self, now, observation):
        if not math.isfinite(now) or now < self.nativeLandStarted:
            return self.latch(now,"clock_reset")
        if not observation.connected or observation.session != self.session or not 0 <= observation.status_age <= self.config.mode_timeout_s:
            return self.latch(now,"final_land_status_missing")
        if self.boot_epoch is not None and observation.boot_epoch != self.boot_epoch:
            return self.latch(now,"flight_controller_restart")
        if self.nativeLandConfirmed and observation.landed == 1 and not observation.armed:
            self.transition(State.COMPLETE,now,"landed_disarmed")
            return ["cancel"]
        if self.enforceTaskDeadlines and (now-self.nativeLandStarted >= self.task["final_land_timeout_s"]
                                          or now-self.flightStarted >= self.mission.flight_budget_s):
            return self.latch(now,"final_land_timeout")
        if self.nativeLandConfirmed and observation.landed == 1 and self.disarmRequested:
            # PX4 在 disarm ACK 与下一条 HEARTBEAT 之间可先结束 AUTO Land。
            # 已确认接地且本任务已请求锁定时只等 armed=false，不争抢模式。
            return []
        if observation.mode_detail == "auto:land":
            self.nativeLandConfirmed = True
        elif observation.mode_detail != "offboard" or self.nativeLandConfirmed:
            return self.latch(now,"manual_mode")
        if not self.nativeLandConfirmed and now-self.nativeLandStarted >= self.config.mode_timeout_s:
            return self.latch(now,"final_land_mode_not_confirmed")
        if observation.landed == 1 and self.nativeLandConfirmed:
            if self.landSince is None:
                self.landSince = now
            if not observation.armed:
                self.transition(State.COMPLETE,now,"landed_disarmed")
                return ["cancel"]
            if now-self.landSince >= self.mission.landed_confirm_s and not self.disarmRequested:
                self.disarmRequested = True
                return ["disarm"]
        else:
            self.landSince = None
        return []

    def _landingActions(self, now, observation):
        if self.currentYaw is None or not 0 <= observation.pose_age <= self.config.pose_timeout_s:
            self.landingVelocity = (0.,)*3
            self.alignSince = None
            if self.landingSetpoint is not None and math.isfinite(observation.position[2]):
                self.landingSetpoint[2] = observation.position[2]
            return ["hold_setpoint"]
        return self.landingActions(now, observation, acquiring=self.phase == "TAG_ACQUIRE")

    def landingActions(self, now, observation, *, acquiring):
        self.landingVelocity = (0.,)*3
        if (self.enforceTaskDeadlines and self.state == State.LANDING
                and now-self.entered > self.mission.landing_reserve_s):
            return self.latch(now, "landing_timeout")
        if observation.fault:
            return self.latch(now, observation.fault)
        if not acquiring and observation.landed == 1:
            return super()._landingActions(now, observation)
        motionNow = self.motionTime(now)
        dt = min(.05, max(0., motionNow-self.lastLandingTick))
        self.lastLandingTick = motionNow
        valid = self.freshFix(now) and self.fix.yaw_valid
        if valid and math.dist(self.fix.target[:2], self.segmentGoal[:2]) > self.task["max_tag_correction_m"]:
            return self.latch(now, "task_tag_outside_landing_area")
        if acquiring and self.airborneRouteGroundZ is not None:
            approach = self.confirmedApproach(now)
            if not valid:
                self.alignSince = None
                if approach is not None:
                    self.rememberTagSearch(now, approach, observation.position)
                    self.trackLandingXY(approach.target, dt)
                elif self.landingSetpoint is not None:
                    if self.airborneTagSearchHeight is None:
                        self.landingSetpoint[:2] = observation.position[:2]
                    elif motionNow-self.stageMotionSince >= 1.2:
                        hint = self.lastTagSearch
                        if hint is not None and 0 <= motionNow-hint[0] <= 15.:
                            self.trackLandingXY(hint[1], dt)
                        ceiling = self.groundZ + self.airborneTagSearchHeight
                        self.landingSetpoint[2] += min(.10*dt, max(0., ceiling-self.landingSetpoint[2]))
                return ["hold_setpoint"]
        if not valid:
            self.nearGroundSince = None
            previous = self.lastConfirmedFix
            maintained = (previous is not None and 0 <= now-previous.stamp <= trialFreshness(self.task["tag_timeout_s"])
                and math.dist(observation.position[:2],previous.target[:2]) <= self.task["tag_align_m"]
                and math.hypot(*observation.velocity[:2]) <= self.task["stable_speed_m_s"]
                and abs(wrap(self.currentYaw-self.yawSetpoint)) <= self.task["yaw_tolerance_rad"])
            if not maintained:
                self.alignSince = None
            if not acquiring:
                # Freeze the current height immediately; fresh pose remains required by the parent FSM.
                self.landingSetpoint[2] = observation.position[2]
                if self.landingSince is None:
                    self.landingSince = now
                if now-self.landingSince >= trialFreshness(self.task["tag_loss_timeout_s"]):
                    return self.latch(now, "task_tag_lost")
            elif self.enforceTaskDeadlines and now-self.stageSince >= self.task["tag_acquire_timeout_s"]:
                return self.latch(now, "task_tag_acquire_timeout")
            return ["hold_setpoint"]
        self.landingSince = None
        self.lastConfirmedFix = self.fix
        self.trackLandingXY(self.fix.target, dt)
        aligned = (math.dist(observation.position[:2], self.fix.target[:2]) <= self.task["tag_align_m"]
                   and math.hypot(*observation.velocity[:2]) <= self.task["stable_speed_m_s"]
                   and abs(wrap(self.currentYaw-self.yawSetpoint)) <= self.task["yaw_tolerance_rad"])
        if not aligned:
            self.alignSince = None
            if not acquiring:
                self.landingSetpoint[2] = observation.position[2]
        elif self.alignSince is None:
            self.alignSince = now
        if not acquiring:
            heightAgrees = abs(self.fix.height-(observation.position[2]-self.groundZ
                +self.obstacleConfig.ground_clearance_m)) <= self.task["max_tag_ground_error_m"]
            handoffHeight = self.task["final_land_height_m"]
            if self.task.get("continuous_final_descent", False):
                # 在慢降期间累积确认，越过门槛时无需先停在固定高度。
                near = (aligned and heightAgrees and self.fix.height <= self.task["flare_height_m"]
                        and -(self.task["flare_speed_m_s"]+.03) <= observation.velocity[2] <= .03)
                handoffReady = self.fix.height <= handoffHeight
                if not heightAgrees:
                    self.landingSetpoint[2] = observation.position[2]
                    self.alignSince = None
            else:
                if aligned and heightAgrees and self.fix.height <= handoffHeight:
                    if self.finalCaptureZ is None:
                        self.finalCaptureZ = observation.position[2]
                if self.finalCaptureZ is not None:
                    self.landingSetpoint[2] = self.finalCaptureZ
                near = (aligned and heightAgrees and self.finalCaptureZ is not None
                        and self.fix.height <= handoffHeight+.02
                        and math.hypot(*observation.velocity) <= self.task["stable_speed_m_s"])
                handoffReady = True
            self.nearGroundSince = (motionNow if self.nearGroundSince is None else self.nearGroundSince) if near else None
            if (handoffReady and self.nearGroundSince is not None
                    and motionNow-self.nearGroundSince >= self.task["final_land_confirm_s"]):
                self.nativeLandStarted = now
                self.nativeLandConfirmed = False
                self.landSince = None
                self.phase = "PX4_FINAL_LAND"
                return ["cancel","disable_planner","land"]
        if acquiring:
            if self.fix.source in ("tag","resolved_tag") and self.fix.stamp!=getattr(self,"landingCaptureStamp",None):
                previous=getattr(self,"landingCaptureStamp",None)
                self.landingCaptureSamples=consecutiveSamples(
                    previous,getattr(self,"landingCaptureSamples",0),self.fix.stamp,
                    trialFreshness(self.task["tag_timeout_s"]))
                self.landingCaptureStamp=self.fix.stamp
            # 交接模式只接受完整身份解码；单帧、低质量或仅特征定位都不足以
            # 进入平台速度接管，VIO 必须一直保留到确认成功。
            sourceAllowed = handoverSourceAllowed(self.fix.source, self.handover)
            if (sourceAllowed and aligned and self.fix.yaw_valid
                    and now-self.alignSince >= self.task["tag_align_s"]
                    and getattr(self,"landingCaptureSamples",0)>=4):
                self.capture = dict(ready=True, at=now, tag_stamp=self.fix.stamp,
                    age_s=max(0., now-self.fix.stamp), source=self.fix.source,
                    ids=list(self.fix.tag_ids), samples=int(self.landingCaptureSamples),
                    identity_stamp=self.fix.identity_stamp, yaw_valid=bool(self.fix.yaw_valid),
                    height_m=self.fix.height)
                actions = (["hold_setpoint"] if self.state == State.LANDING
                           else super().land(now))
                if self.handover:
                    # 交接模式不要在 LANDING 过渡拍发下降 hold：下一拍由任务闸门
                    # 以固定交接高度接管，避免确认前先掉高度。
                    actions = [action for action in actions if action != "hold_setpoint"]
                self.goal_reached = True
                self.phase = "TAG_DESCEND"
                self.lastLandingTick = self.motionTime(now)
                return actions
            if self.enforceTaskDeadlines and now-self.stageSince >= self.task["tag_acquire_timeout_s"]:
                return self.latch(now, "task_tag_alignment_timeout")
        elif self.finalCaptureZ is None and aligned and now-self.alignSince >= self.task["tag_align_s"]:
            speed = (self.task["flare_speed_m_s"] if self.fix.height <= self.task["flare_height_m"]
                     else self.task["landing_speed_m_s"])
            self.landingSetpoint[2] = max(self.groundZ-.2, self.landingSetpoint[2]-speed*dt)
            self.landingVelocity = (0.,0.,-speed) if self.landingSetpoint[2] > self.groundZ-.2 else (0.,)*3
        return ["hold_setpoint"]
