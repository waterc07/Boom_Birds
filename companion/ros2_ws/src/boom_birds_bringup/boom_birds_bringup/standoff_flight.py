"""前视装甲板撞击：起飞和转向沿用 Tag 任务，末段以固定速度撞向板心。

入口标识沿用历史名称 front_standoff_hold，当前行为**不是**定距悬停。起飞、转向、
下视输入检查和失效保护沿用 TagFlightTask；转向结束后沿"起飞悬停点→板心"的三维
直线前进。前视 YOLO26n 与双目测距给出装甲板世界系三维点，首帧有效观测即切入视觉
引导，继续保持撞击速度；目标丢失后按最后一次观测方向继续冲。命中判定成立后记录
事件并停止下发 setpoint，不主动请求 PX4 Land。

撞击段刻意跳过前向深度走廊的制动/绕行判据：走廊里的目标本身就是装甲板，按障碍
处理会在命中前刹车。走廊保护仍作用于转向和起飞段；实机入口保持 dry-run，不允许
真实撞击。
"""
from dataclasses import dataclass
import math

import numpy as np

from boom_birds_control.attitude_control import wrap

from .lifecycle import State
from .tag_flight_task import TagFlightTask, consecutiveSamples


TASK_NAME = "front_standoff_hold"
OBSERVATION_TOPIC = "/boom_birds/front_standoff/observation"
OBSERVATION_TIMEOUT_S = 0.6
ASSOCIATION_M = 0.35
MIN_RAM_SPEED_M_S = .3
MAX_RAM_SPEED_M_S = 5.
CARROT_M = 0.6
RAM_PHASES = ("RAM_TRANSIT", "RAM_COMMIT")


@dataclass(frozen=True)
class FrontFix:
    """一帧前视观测：板面中心的世界系三维点与沿视线距离。"""
    stamp_ns: int
    sample_at: float
    world_m: tuple
    range_m: float = 0.


def unit(vector):
    length = float(np.linalg.norm(vector))
    if not math.isfinite(length) or length <= 1e-9:
        return None
    return tuple(float(v / length) for v in vector)


class StandoffFlightTask(TagFlightTask):
    def resetTask(self):
        super().resetTask()
        self.frontFix = None
        self.frontReady = False
        self.plateXY = self.plateXYZ = self.axis = None
        self.ramDirection = self.ramGoal = self.ramVelocity = None
        self.ramTarget = None
        self.lastFrontStamp = None
        self.frontSamples = 0
        self.ramCommitted = False
        self.ramSince = self.lastRamTick = None
        self.ramRange = None
        self.ramImpacted = False
        self._ramStageStart = None

    def beginStage(self, now):
        # 上一段的保持点就是撞击段的起点；super() 会把 hold 改成航线目标。
        start = None if self.hold is None else tuple(self.hold)
        super().beginStage(now)
        if self.phase != "MOVE" or start is None:
            return
        forward, left = self.task["plate_xy_m"]
        length = math.hypot(forward, left)
        c, s = math.cos(self.initialYaw), math.sin(self.initialYaw)
        self.axis = ((forward * c - left * s) / length, (forward * s + left * c) / length)
        x, y = self.takeoffOrigin[:2]
        ax, ay = self.axis
        self.plateXY = (x + length * ax, y + length * ay)
        hoverZ = self.groundZ + self.task["height_m"]
        self.plateXYZ = (*self.plateXY, hoverZ - self.task["plate_down_m"])
        delta = np.asarray(self.plateXYZ, dtype=float) - np.asarray(start, dtype=float)
        direction = unit(delta)
        if direction is not None:
            self.ramDirection = direction
            self.ramTarget = tuple(self.plateXYZ)
            self.ramVelocity = tuple(v * self.task["ram_speed_m_s"] for v in direction)
        self._ramStageStart = self.stageMotionSince
        self.phase = "RAM_TRANSIT"

    def confirmedFront(self, now):
        fix = self.frontFix
        if (fix is None or not 0 <= now - fix.sample_at <= OBSERVATION_TIMEOUT_S
                or self.plateXYZ is None
                or math.dist(fix.world_m, self.plateXYZ) > ASSOCIATION_M):
            self.lastFrontStamp, self.frontSamples = None, 0
            return None
        if fix.stamp_ns != self.lastFrontStamp:
            self.frontSamples = consecutiveSamples(
                self.lastFrontStamp, self.frontSamples, fix.stamp_ns, OBSERVATION_TIMEOUT_S * 1e9)
            self.lastFrontStamp = fix.stamp_ns
        return fix.world_m

    def holdSetpoint(self, now):
        if self.state == State.EXECUTING and self.phase in RAM_PHASES and self.ramGoal is not None:
            return tuple(self.ramGoal), tuple(self.ramVelocity), (0.,) * 3
        return super().holdSetpoint(now)

    def _executingActions(self, now, observation):
        if self.phase == "TURN":
            return super()._executingActions(now, observation)
        if self.currentYaw is None or not 0 <= observation.pose_age <= self.config.pose_timeout_s:
            return ["hold_setpoint"]
        if not self.ramImpacted and self.phase in RAM_PHASES:
            return self._ramActions(now, observation)
        if self.avoidance.active or not self.obstacleClear(now) or not self.landingInputsReady:
            return super()._executingActions(now, observation)
        return ["hold_setpoint"]

    def _ramActions(self, now, observation):
        position = tuple(observation.position)
        if len(position) != 3 or not all(math.isfinite(v) for v in position):
            return ["hold_setpoint"]
        motionNow = self.motionTime(now)
        point = self.confirmedFront(now)
        if point is not None:
            if not self.ramCommitted:
                self.ramCommitted = True
                self.ramSince = motionNow
                self.phase = "RAM_COMMIT"
            delta = np.asarray(point, dtype=float) - np.asarray(position, dtype=float)
            self.ramTarget = tuple(float(v) for v in point)
            self.ramRange = float(np.linalg.norm(delta))
            direction = unit(delta)
            if direction is not None:
                self.ramDirection = direction
        if self.ramDirection is None:
            return ["hold_setpoint"]
        dt = 0. if self.lastRamTick is None else max(0., min(motionNow - self.lastRamTick, .1))
        self.lastRamTick = motionNow
        self.ramVelocity = tuple(v * self.task["ram_speed_m_s"] for v in self.ramDirection)
        self.ramGoal = tuple(float(p + v * CARROT_M)
                             for p, v in zip(position, self.ramDirection))
        px, py = position[:2]
        if self.ramTarget is not None:
            yaw = math.atan2(self.ramTarget[1] - py, self.ramTarget[0] - px)
            if math.isfinite(yaw) and self.yawSetpoint is not None:
                limit = dt * self.task["max_yaw_rate_rad_s"]
                self.yawSetpoint += max(-limit, min(limit, wrap(yaw - self.yawSetpoint)))
        if (self.ramTarget is not None
                and math.dist(position, self.ramTarget) <= self.task["impact_radius_m"]):
            self.ramImpacted = True
            self.ramGoal = position
            self.transition(State.COMPLETE, now, "ram_impact")
            return []
        if self.ramCommitted and self.ramSince is not None:
            if motionNow - self.ramSince > self.task["ram_timeout_s"]:
                return self.latch(now, "ram_timeout")
        elif (self._ramStageStart is not None
                and motionNow - self._ramStageStart
                > self.segmentDuration + self.task["stage_timeout_s"]):
            return self.latch(now, "ram_transit_timeout")
        return ["hold_setpoint"]
