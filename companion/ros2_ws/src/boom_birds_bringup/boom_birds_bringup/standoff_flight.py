"""前视定距悬停复用 Tag 任务的起飞、深度门控和 PX4 Land 后备。"""
from dataclasses import dataclass
import math

from boom_birds_control.attitude_control import wrap

from .lifecycle import State
from .tag_flight_task import TagFlightTask, consecutiveSamples


TASK_NAME = "front_standoff_hold"
OBSERVATION_TOPIC = "/boom_birds/front_standoff/observation"
OBSERVATION_TIMEOUT_S = 0.6
ASSOCIATION_M = 0.25
MIN_STANDOFF_M = 1.2
MIN_VISUAL_SAMPLES = 3
VISUAL_SPEED_M_S = 0.15
HOVER_DWELL_S = 1.0
RANGE_TOLERANCE_M = 0.12


@dataclass(frozen=True)
class FrontFix:
    stamp_ns: int
    sample_at: float
    world_xy_m: tuple


def normLimited(dx, dy, limit):
    scale = min(1., limit / max(math.hypot(dx, dy), 1e-9))
    return dx * scale, dy * scale


class StandoffFlightTask(TagFlightTask):
    def resetTask(self):
        super().resetTask()
        self.frontFix = None
        self.frontReady = False
        self.plateXY = self.axis = None
        self.visualGoal = self.lastVisualTick = None
        self.lastFrontStamp = None
        self.frontSamples = 0
        self.hoverReached = False
        self.lastStandoffRange = None

    def beginStage(self, now):
        super().beginStage(now)
        if self.phase != "MOVE":
            return
        forward, left = self.task["plate_xy_m"]
        length = math.hypot(forward, left)
        c, s = math.cos(self.initialYaw), math.sin(self.initialYaw)
        self.axis = ((forward*c-left*s)/length, (forward*s+left*c)/length)
        x, y = self.takeoffOrigin[:2]
        ax, ay = self.axis
        self.plateXY = x + length*ax, y + length*ay
        self.phase = "STANDOFF_TRANSIT"

    def confirmedFront(self, now):
        fix = self.frontFix
        if (fix is None or not 0 <= now-fix.sample_at <= OBSERVATION_TIMEOUT_S
                or math.dist(fix.world_xy_m, self.plateXY) > ASSOCIATION_M):
            self.lastFrontStamp, self.frontSamples = None, 0
            return None
        if fix.stamp_ns != self.lastFrontStamp:
            self.frontSamples = consecutiveSamples(
                self.lastFrontStamp, self.frontSamples, fix.stamp_ns, OBSERVATION_TIMEOUT_S*1e9)
            self.lastFrontStamp = fix.stamp_ns
        return fix.world_xy_m if self.frontSamples >= MIN_VISUAL_SAMPLES else None

    def clampForward(self, x, y, limit):
        ax, ay = self.axis
        excess = max(0., (x-limit[0])*ax + (y-limit[1])*ay)
        return x-excess*ax, y-excess*ay

    def holdSetpoint(self, now):
        if self.state == State.EXECUTING and not self.avoidance.active and self.visualGoal is not None:
            return self.visualGoal, (0.,)*3, (0.,)*3
        return super().holdSetpoint(now)

    def _executingActions(self, now, observation):
        if self.phase == "TURN":
            return super()._executingActions(now, observation)
        if self.currentYaw is None or not 0 <= observation.pose_age <= self.config.pose_timeout_s:
            return ["hold_setpoint"]
        # 前视安全走廊、下视输入和失效返航沿用原任务。
        if self.avoidance.active or not self.obstacleClear(now) or not self.landingInputsReady:
            return super()._executingActions(now, observation)
        if self.phase in ("STANDOFF_HOVER", "STANDOFF_HOLD"):
            return ["hold_setpoint"]
        point = self.confirmedFront(now)
        if point is not None:
            self.updateVisualGoal(now, observation, point)
        elif self.phase == "STANDOFF_ALIGN" or not self.frontReady:
            self.stopAndHold(observation)
        elif self.motionTime(now)-self.stageMotionSince >= self.segmentDuration+self.task["stage_timeout_s"]:
            self.stopAndHold(observation)
        return ["hold_setpoint"]

    def stopAndHold(self, observation):
        self.visualGoal = (*self.clampForward(*observation.position[:2], self.segmentGoal),
                           self.segmentGoal[2])
        self.yawSetpoint = self.currentYaw
        self.phase = "STANDOFF_HOLD"

    def updateVisualGoal(self, now, observation, point):
        motionNow = self.motionTime(now)
        if self.phase != "STANDOFF_ALIGN":
            p, _, _ = super().holdSetpoint(now)
            self.visualGoal = (*self.clampForward(*p[:2], self.segmentGoal), self.segmentGoal[2])
            self.lastVisualTick = motionNow
            self.settleSince = None
            self.phase = "STANDOFF_ALIGN"
        dt = max(0., min(motionNow-self.lastVisualTick, .1))
        self.lastVisualTick = motionNow
        ax, ay = self.axis
        distance = self.task["standoff_m"]
        desired = self.clampForward(point[0]-distance*ax, point[1]-distance*ay, self.segmentGoal)
        x, y, z = self.visualGoal
        dx, dy = normLimited(desired[0]-x, desired[1]-y, dt*VISUAL_SPEED_M_S)
        self.visualGoal = (x+dx, y+dy, z)
        px, py, _ = observation.position
        yaw = math.atan2(point[1]-py, point[0]-px)
        yawLimit = dt*self.task["max_yaw_rate_rad_s"]
        self.yawSetpoint += max(-yawLimit, min(yawLimit, wrap(yaw-self.yawSetpoint)))
        along = (point[0]-px)*ax+(point[1]-py)*ay
        self.lastStandoffRange = along
        ready = (abs(along-distance) <= RANGE_TOLERANCE_M
                 and math.dist(self.visualGoal[:2], desired) <= .02
                 and math.dist(observation.position, (*desired, z)) <= self.task["position_tolerance_m"]
                 and abs(wrap(yaw-self.currentYaw)) <= self.task["yaw_tolerance_rad"]
                 and math.hypot(*observation.velocity) <= self.task["stable_speed_m_s"])
        self.settleSince = (motionNow if self.settleSince is None else self.settleSince) if ready else None
        if self.settleSince is not None and motionNow-self.settleSince >= HOVER_DWELL_S:
            self.phase = "STANDOFF_HOVER"
            self.hoverReached = self.goal_reached = True
