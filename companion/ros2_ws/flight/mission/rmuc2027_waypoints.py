"""航点导航。目标 ENU 米，h 从本次起飞机位的静置质心计。"""
import math
import time

import numpy as np

from mission.rmuc2027_guidance import BRIDGING, BrakingMission
from navigation.rmuc2027_recovery import DockAnchor, YAW0
from mission.rmuc2027_leg import LegGuidance, STATIC_TURN
from mission.rmuc2027_return_path import ReturnPath
from mission.rmuc2027_waypoint_file import MAX_WP_SPEED, number, loadPlan
from navigation.rmuc2027_track import wrap
from mission.rmuc2027_armor import choosePlate, enemySide, plates


YAW_TOLERANCE = math.radians(8.)
# 飞后用真值复核 8°。到点判定给航向估计和残余角速度留余量。
ARRIVAL_YAW = math.radians(6.)
ATTACK_SPEED = MAX_WP_SPEED
ATTACK_BACKOFF = 3.5
ATTACK_BACKOFF_OUTPOST = 2.0
ATTACK_RADIUS = .15
ATTACK_TIMEOUT = 10.


class WaypointMission(ReturnPath, LegGuidance):
    """航段推进只读导航估计。恢复后返回被中断的目标，完成最后一点才返航。"""
    time_limit = 240.

    def __init__(self, plan, returnFile=None, *, anchor=None):
        # 箱体位置、尺寸、运动相位和场景编号只留在试验端。
        self.plan = {k: plan[k] for k in ("name", "points", "gap", "fault", "team", "observe", "tmf_size", "attack")
                     if k in plan}
        self.attack = bool(plan.get('attack'))
        self.attackMotion = None
        self.attackPlate = None
        self.attackStart = self.attackPrevious = None
        self.attackPending = False
        self.shockActive = False
        self.backoff = None
        self.retreating = False
        self.attackBest = float('inf')
        self.tmfSize = plan.get("tmf_size", 32)
        self.moving = bool(plan.get('moving'))
        self.crossing = bool(plan.get('crossing'))
        self.customBoxes = bool(plan.get('manual'))
        self.overlap = self.crossing and not self.customBoxes and plan['fault']==1
        self.flowBypass = False
        self.backtrack = False
        self.probeTrim = 0.
        self.egoActive = False
        self.yawFeed = None
        self.egoRef = self.egoAim = None
        self.points = plan["points"]
        self.inject = plan["fault"]
        self.injected = False
        if anchor is None:
            from perception.rmuc2027_downward import RANGE
            from perception.rmuc2027_plates import layout
            from mission.rmuc2027_plan import homeFor
            _, center, yaw = layout(plan.get('team','blue'))[0]
            anchor = DockAnchor(center,yaw,homeFor(plan),RANGE)
        super().__init__("waypoints", self.points[0]["speed"], .5, plan["gap"], "vio", anchor=anchor)
        self.xy = np.array([[p["x"], p["y"]] for p in self.points])
        self.entry, self.outPoint = self.xy[0], self.xy[-1]
        self.base_z = self.dockZ
        self.cruise = self.base_z + self.points[0]["h"]
        self.dockHeight = self.liftProbe = None
        self.surveyDirect = self.surveyThrough = False
        self.index = 0
        self.inside = self.deadline = None
        self.returning = False
        self.surveyMismatch = []
        self.surveyPause = None
        self.surveyGap = None
        self.surveySlip = self.surveyReset = self.surveyReady = None
        self.returnFile = returnFile
        self.rtlAt = self.rtlBrake = None
        self.course = None
        self.turning = False
        self.returnCreep = self.shortBridge = self.departProbe = False
        self.holdAngle = False
        self.speedGuard = self.bypass = None
        self.tofBrake = False
        self.homeTimeout = 15.
        self.dockDetour = self.dockTurnReady = False
        self.dockTurnUntil = None
        self.dockCapture = self.arrivalYaw = False
        self.commandYaw = self.homeYaw
        self.yawRate = 0.
        self.lastYaw = None
        self.turnRate = self.lastTurn = 0.
        self.aligned = True
        # 预设任务的直返段已通过派发校验。加载机位实测坐标后再查一次。
        self._returnNav = self.returnField = None
        self.returnScan = None
        self.directReturn = self.moving and not self.customBoxes
        self.turnOffset = np.zeros(2)
        offset = self.xy[0]-self.home
        self.approach = self.home + offset*min(1., .55/max(np.linalg.norm(offset), 1.e-8))

    @property
    def coldRoute(self):
        return getattr(self,'coldStart',False) and not self.moving and not self.customBoxes

    def updateVioPolicy(self, nav):
        # 无箱体的固定观测也需要返航融合。标签锚定位置时只接收通过一致性校验的前视速度。
        returning = self.stage in ('home','back_entry')
        nav.tagProbe = (self.stage=='probe' and self.crossChecked and self.confirm>=3
                        and self.resetAt is not None and not self.shockActive)
        surveyReturn = returning and 'observe' in self.plan
        aidedLeg = (self.customBoxes and self.stage in ('out','back_entry')
                    and (self.fault is None or self.restored is not None))
        direct = (self.stage=='out' and self.index+1==len(self.points)
                  and np.linalg.norm(self.goal-self.home)<=.01)
        recovered = ((self.coldRoute or getattr(self,'waitForMap',False))
                     and self.crossChecked and self.restored is not None)
        nav.recoveredVio = recovered or surveyReturn or (self.crossing and (
            self.restored is not None or aidedLeg or (self.customBoxes and nav.lowPassage)))
        nav.returnVio = (recovered and returning) or surveyReturn or (self.crossing and (returning or direct or aidedLeg))

    def surveyRestart(self, t, nav, state, obs, attitude, vz):
        """W1 停稳后用下视速度独立判别前视滑移。每次任务最多重启一代。"""
        if self.surveyReset is not None:
            if (self.surveyReady is None and state and state['fresh'] and state['epoch']==nav.epoch
                    and nav.vioReady and self.surveyReset<nav.lastCoupled<=t and t-nav.lastCoupled<=.25):
                self.surveyReady = t
                self.record(t,'survey_vio_ready',str(nav.epoch))
            return False
        flow = obs.get('velocity_flu')
        stable = ('observe' in self.plan and self.stage=='out' and self.rtlAt is None
                  and self.inside is not None and t-self.inside>=.20 and self.holdAngle
                  and nav.locked and nav.epoch==0 and t-nav.lastFix<.35
                  and t-nav.lastFlow<.08 and t-nav.lastAlt<.08
                  and flow is not None and obs['quality']>=55 and np.linalg.norm(flow)<.08
                  and np.linalg.norm(nav.vel[:2])<.08 and vz is not None and abs(vz)<.08
                  and abs(self.yawRate)<.15 and attitude[2,2]>math.cos(.06))
        evidence = self.surveyMismatch
        if not stable or (evidence and t-evidence[-1][0]>.13):
            evidence.clear()
        if not stable:
            return False
        if state and state['current'] and state['fresh'] and state['epoch']==nav.epoch:
            speed = math.hypot(state['vx'],state['vy'])
            if not math.isfinite(speed) or speed<.19:
                evidence.clear()
            elif not evidence or state['updates']>evidence[-1][1]:
                evidence.append((t,state['updates'],speed))
        if len(evidence)<4 or evidence[-1][0]-evidence[0][0]<.18:
            return False
        if self.surveySlip is None:
            self.surveySlip=t
            self.record(t,'survey_vio_slip',round(min(p[2] for p in evidence),3))
        return True

    def waitSurveyReset(self, t):
        # 停留末段才出现的失配可跨过原返航时刻。仍需完整的静止和速度证据。
        if ('observe' not in self.plan or self.surveyReset is not None
                or len(self.surveyMismatch)<2 or t-self.surveyMismatch[-1][0]>.13):
            return False
        if self.surveyPause is None:
            self.surveyPause=t
            self.record(t,'survey_vio_wait',len(self.surveyMismatch))
        return t-self.surveyPause < .22

    def resetSurveyVio(self, t, nav):
        # 保留地图锚、光流和测高历史。新里程计不能继承旧代的连续融合计数。
        locked = nav.locked
        nav.reset()
        nav.locked = locked
        nav.epoch += 1
        self.surveyReset=t
        self.record(t,'survey_vio_reset',str(nav.epoch))

    def change(self, t, stage, reason=''):
        if self.stage == 'takeoff' and stage == 'entry':
            if self.rtlAt is None:
                self.leg(t, 0)
            else:
                self.finalLeg = True
                self.startReturn(t, -1)
        elif self.stage == 'probe' and stage == 'back_entry':
            stopForReturn = self.shockActive and self.rtlAt is not None
            self.shockActive = False
            self.commandYaw = self.homeYaw+self.headingAtSwitch
            self.turnRate, self.lastTurn = 0., t
            if stopForReturn:
                # 探测结束仍有侧向速度。走原有返航制动和净空检查，不跟踪碰撞前的目标。
                self.returning = self.returnCreep = self.holdAngle = self.arrivalYaw = False
                self.rtlBrake = self.returnScan = self.course = None
                self.leg_limit = 4.
                self.goal = self._returnNav.pos[:2].copy()
                super().change(t, 'out', 'shock_return_brake')
            elif self.rtlAt is None:
                self.record(t, 'wp_resume', str(self.index+1))
                self.leg(t, self.index)
            else:
                self.startReturn(t,self.index-1,self._returnNav)
        elif stage == 'align':
            if t-self.since > self.homeTimeout and (
                    (self.dockTurnUntil is None and not self.aligned) or
                    (self.dockTurnUntil is not None and (t>self.dockTurnUntil or not self.dockTurnReady))):
                super().change(t, 'abort', 'dock_heading_timeout')
            elif self.aligned:
                super().change(t, stage, reason)
        else:
            super().change(t, stage, reason)

    def dockTurn(self,t,nav):
        # 只认本次回库实际跟踪过的 EGO 轨迹，不从试验配置读取箱体。
        if self.moving or self.crossing or self.customBoxes or 'observe' in self.plan:
            return
        self.dockDetour |= self.egoActive and self.egoRef is not None
        self.dockTurnReady = (self.dockDetour and self.finalLeg and self.holdAngle
                and self.egoRef is None and self.bypass is None and not self.tofBrake
                and nav.locked and 0<=t-nav.lastTag<.12 and 0<=t-nav.lastFlow<.14 and 0<=t-nav.lastAlt<.14
                and np.linalg.norm(nav.pos[:2]-self.home)<=.10
                and np.linalg.norm(nav.vel[:2])<=.16 and abs(nav.vel[2])<.12)
        end = self.since+self.homeTimeout
        if self.dockTurnReady and not self.aligned and self.dockTurnUntil is None and t<=end:
            # 限速、加减速及姿态跟踪余量。只记一次，不延长找板时间。
            rate,accel = STATIC_TURN
            rotation = abs(wrap(self.homeYaw-nav.yaw))
            until = min(end+3., t+rotation/rate+rate/accel+.7)
            if until>end:
                self.dockTurnUntil = until
                self.record(t,'dock_turn_until',round(until,3))

    def clearReturn(self,t,nav):
        if not nav.locked or not np.isfinite(nav.pos).all():
            return False
        if self.returnScan is None:
            self.scanOrigin = nav.pos.copy()
            self.scanStart = t
            self.returnScan = self.scanReturn(self.scanOrigin)
        if t-self.scanStart>.8 or np.linalg.norm(nav.pos-self.scanOrigin)>.02:
            return False
        deadline = time.monotonic()+.006
        for result in self.returnScan:
            if result is not None:
                return result
            if time.monotonic()>=deadline:
                return None

    def setArmorMotion(self, motion):
        self.attackMotion = motion

    def attackTarget(self, t):
        kind = self.plan.get('observe')
        side = enemySide(self.plan.get('team', 'blue'))
        if kind == 'base':
            return plates('base', side, None, t)[0]
        if kind != 'outpost' or self.attackPlate is None:
            return None
        return plates('outpost', side, self.attackMotion, t)[self.attackPlate]

    def beginAttack(self, t, nav):
        # 基地从观测点后退 3.5 m；前哨先回到通过点，再用更长的直线接近旋转板。
        fromVia = self.attackPending
        self.attackPending = False
        self.returning = False
        self.attackStart = t
        self.attackRunAt = None
        self.attackPrevious = nav.pos.copy()
        self.attackBest = float('inf')
        self.departProbe = self.shortBridge = False
        self.egoRef = self.egoAim = None
        self.bypass = None
        self.tofBrake = False
        kind = self.plan.get('observe')
        side = enemySide(self.plan.get('team', 'blue'))
        if kind == 'outpost':
            self.attackPlate, option = choosePlate('outpost', side, nav.pos,
                                                   self.attackMotion, t)
        elif kind == 'base':
            self.attackPlate = 0
            option = plates('base', side, None, t)[0]
        else:
            self.change(t, 'abort', 'attack_target_missing')
            return
        self.attackLabel = option['label']
        self.attackSpeed = 3.6 if kind == 'outpost' else ATTACK_SPEED
        if kind == 'outpost' and fromVia:
            self.attackBack = nav.pos.copy()
            self.attackPhase = 'run'
            self.attackRunAt = t
            self.record(t, 'attack_runup', self.attackLabel)
        else:
            horizontal = option['center'][:2] - nav.pos[:2]
            distance = float(np.linalg.norm(horizontal))
            backoff = ATTACK_BACKOFF if kind == 'base' else ATTACK_BACKOFF_OUTPOST
            self.attackBack = np.r_[nav.pos[:2] - horizontal / max(distance, 1e-9) * backoff,
                                     nav.pos[2]]
            self.attackPhase = 'back'
        self.speed = self.attackSpeed
        self.turning = False
        self.holdAngle = False
        self.course = None
        self.change(t, 'attack', '')
        self.record(t, 'attack_start', self.attackLabel)

    def beginShock(self, t, nav, event):
        if self.stage == 'attack':
            self.attackPhase = 'recover'
            if event == 'impact':
                self.record(t, 'attack_impact', self.attackLabel)
        self.record(t, 'shock', event)
        self.shockActive = True
        self.waitForMap = False
        self.searchSince = t
        self.activeHeading = None
        self.viewOptions = self.viewJob = None
        self.shockQuiet = False
        self.stableSince = None
        self.fault = self.started = t
        self.outage = 0.
        self.online = self.injected = self.flowBypass = False
        self.restored = self.resetAt = self.firstFrame = self.mapReadyAt = None
        self.stop = self.quietSince = self.scanRetry = None
        self.crossChecked = self.recovered = self.finalLeg = False
        self.confirm = 0
        self.egoRef = self.egoAim = self.bypass = self.course = None
        self.egoActive = False
        self.hoverAccel[:] = 0.
        self.scanYaw = nav.yaw
        self.targetZ = nav.pos[2]
        self.hold = self.goal = nav.pos[:2].copy()
        # 物理接触后不再追逐原来的越界目标。
        if event == 'impact' or self.stage != 'out' or self.returning:
            self.rtlAt = t
        nav.reset()
        self.change(t, 'stabilize')

    def stabilizeStep(self, t, nav):
        if t-self.fault > 2.:
            self.change(t, 'abort', 'shock_aiding_timeout')
            return
        if not self.shockQuiet or t-nav.lastFlow > .12 or t-nav.lastAlt > .12:
            self.stableSince = None
            return
        if self.stableSince is None:
            self.stableSince = t
        if t-self.stableSince < .25:
            return
        self.hold = nav.pos[:2]+.25*nav.vel[:2]
        self.goal = self.hold.copy()
        self.scanAt = t
        self.scanYaw = nav.yaw
        self.extraSweep = self.viewOffset = 0.
        self.change(t, 'brake')
        self.record(t, 'relock_start')

    def attackStep(self, t, nav):
        option = self.attackTarget(t)
        if option is None:
            self.change(t, 'abort', 'attack_target_missing')
            return
        center = option['center']
        if self.attackPhase == 'back':
            self.goal = self.attackBack[:2].copy()
            self.targetZ = float(self.attackBack[2])
            if (np.linalg.norm(nav.pos - self.attackBack) <= .12
                    and np.linalg.norm(nav.vel) <= .18):
                self.attackPhase = 'run'
                self.attackRunAt = t
                self.attackPrevious = nav.pos.copy()
                self.attackBest = float('inf')
                self.record(t, 'attack_runup', self.attackLabel)
                return
            if t - self.attackStart > ATTACK_TIMEOUT:
                self.change(t, 'abort', 'attack_timeout')
            return
        span = nav.pos - self.attackPrevious
        denom = float(span @ span)
        u = 0. if denom < 1e-12 else float(np.clip((center - self.attackPrevious) @ span / denom, 0., 1.))
        closest = float(np.linalg.norm(self.attackPrevious + u * span - center))
        self.attackBest = min(self.attackBest, closest)
        self.goal = center[:2].copy()
        self.targetZ = float(center[2])
        self.attackPrevious = nav.pos.copy()
        if self.attackRunAt is None or t - self.attackRunAt > ATTACK_TIMEOUT:
            self.change(t, 'abort', 'attack_timeout')

    def attackControl(self, t, nav, *, up):
        option = self.attackTarget(t)
        if option is None:
            return 0., 0., self.homeYaw, 0.
        center = option['center']
        if self.plan.get('observe') == 'outpost' and self.attackPhase == 'run':
            # 旋转前哨不能追当前板心；按飞行时间迭代预测拦截点。
            for _ in range(3):
                guess = self.attackTarget(t + float(np.linalg.norm(center - nav.pos)) / self.attackSpeed)
                if guess is None:
                    break
                center = guess['center']
        delta = center - nav.pos
        distance = float(np.linalg.norm(delta))
        heading = self.slewYaw(t, math.atan2(delta[1], delta[0]))
        if self.attackPhase == 'back':
            return self.controller.track(t, nav, None, self.attackBack, heading, None, 'out',
                                         self.dockZ, mission=self, cap=1.5, up=up)
        feed = delta / max(distance, 1e-9) * self.attackSpeed
        attitude = np.array([[math.cos(nav.yaw), -math.sin(nav.yaw), 0.],
                             [math.sin(nav.yaw), math.cos(nav.yaw), 0.],
                             [0., 0., 1.]])
        return self.controller.track(t, nav, attitude, center, heading, feed, 'out', self.dockZ,
                                     mission=self, cap=self.attackSpeed * 1.2, up=up)

    def record(self, t, event, detail=''):
        self.status.append([t, event, detail])
        print(f'{t:.3f} {event} {detail}', flush=True)

    def beginLoss(self, t, nav, *, injected):
        self.fault = t
        self.injected = injected
        self.waitForMap = not self.moving and not self.customBoxes
        self.online = False
        self.scanYaw = nav.yaw
        if not injected:
            self.outage = 0.
        self.record(t, 'vio_off' if injected else 'vio_lost')
        # 只有受控断流试验允许限时跟随已复核的绕行样条。
        self.flowBypass = injected and self.overlap and not getattr(self,'coldStart',False)
        if self.flowBypass:
            self.record(t, 'flow_bypass')

    def advance(self, t, nav):
        if t-self.since > self.leg_limit:
            self.change(t, 'abort', 'waypoint_timeout')
            return
        speed = np.linalg.norm(nav.vel[:2])
        outbound = self.stage=='out' and not self.returning and self.fault is None and self.rtlAt is None
        active = outbound and self.inject == self.index+1
        if (outbound and nav.lastVio >= 0. and t-nav.lastVio > .25 and speed > .25
                and t-nav.lastFlow < .12 and t-nav.lastAlt < .12 and not self.departProbe):
            self.beginLoss(t, nav, injected=False)
            active = False
        if active and self.length > 1.e-6 and self.bypass is None and not self.tofBrake:
            fraction = (nav.pos[:2]-self.origin) @ self.segment/self.length**2
            # 注入窗口随航段伸缩。绕行试验还要求正在跟踪已采纳的样条。
            # 丢位实验立即制动，不沿已作废的地图样条越过障碍区。选择绕行后半程注入。
            begin = .58 if getattr(self,'coldStart',False) else .22
            ready = (self.egoActive and self.egoRef is not None and begin <= fraction <= .70
                     and t-nav.lastFlow<.12 and t-nav.lastAlt<.12) if self.overlap else (
                        fraction >= getattr(self,'triggerFraction',.56 if self.moving else .5))
            if getattr(self,'coldStart',False):
                ready = ready and t-nav.lastFlow<.12 and t-nav.lastAlt<.12
            if ready and speed > (.49 if self.overlap else .45) and nav.vioReady and t-nav.lastCoupled < .15:
                self.beginLoss(t, nav, injected=True)
        if self.fault is not None and self.restored is None:
            if self.flowBypass:
                if t>self.fault and nav.locked:
                    nav.reset()
                # 已通过测距和 CAD 复核的样条仍由 EGO 实时检查。限时越过障碍区再制动。
                remaining = (self.goal-nav.pos[:2]) @ self.segment/self.length
                # 剩余纵向距离须容纳制动，至少预留 TMF 转向和定位余量。
                reserve = max(.75, .25*speed + speed**2/7.2 + .12)
                if (t-self.fault < min(self.outage,2.45) and remaining>reserve and self.egoRef is not None
                        and not self.tofBrake and t-nav.lastFlow<.15 and t-nav.lastAlt<.15):
                    return
                self.flowBypass = False
                self.scanYaw = nav.yaw
                self.record(t, 'flow_brake')
            if t-nav.lastVio > .25:
                self.started = t
                self.hold = nav.pos[:2]+.32*nav.vel[:2]
                self.goal = self.hold.copy()
                nav.reset()
                self.change(t, 'brake')
                self.scanAt = t
                self.status.append([t, 'relock_start', ''])
            return
        if ((t-nav.lastFlow>.42 and t-nav.lastCoupled>.25 and t-nav.lastFix>.25
             and t-nav.lastTag>.18) or (t-nav.lastAlt>.65 and t-nav.lastTag>.18)):
            self.change(t, 'abort', 'return_aiding_lost' if self.returning else 'waypoint_aiding_lost')
            return
        if self.returnScan is not None:
            self.startReturn(t,self.index-1,nav)
            return
        if self.rtlAt is not None and not self.returning:
            if self.rtlBrake is None:
                self.record(t, 'rtl_start')
                self.rtlBrake = t
                self.targetZ = float(nav.pos[2])
            if speed < .20:
                if self.returnField is None and self.index == 0 and np.linalg.norm(nav.pos[:2]-self.home) < .55:
                    self.finalLeg = True
                self.startReturn(t, self.index-1, nav)
            elif t-self.rtlBrake > 3.:
                self.change(t, 'abort', 'rtl_brake_timeout')
            return
        if self.tofBrake or self.bypass is not None:
            self.inside = None
            return
        if (self.returning and not self.attackPending and self.surveyThrough and self.index==0 and self.rtlAt is None
                and (self.surveyGap is None or self.surveyGap.relocked is not None)
                and nav.vioReady and t-nav.lastCoupled<.20
                and abs(nav.pos[2]-self.dockHeight)<.055 and t-nav.lastAlt<.12 and nav.locked
                and np.linalg.norm(nav.pos[:2]-self.goal)<.40 and speed<=.95):
            self.record(t,'survey_pass','1')
            self.leg(t,-1)
            self.turning = False
            return
        if not self.returning and self.index+1 == len(self.points) and np.linalg.norm(self.goal-self.home) <= .01:
            # 显式 P01 末段没有逆序返航的进近点。进入台边前降到同一进近速度。
            distance = np.linalg.norm(nav.pos[:2]-self.home)
            self.dockSpeed = (.42+1.08*max(0.,distance-.52) if self.customBoxes
                              else .46+1.5*max(0.,distance-1.35))
        yaw = self.points[self.index].get("yaw")
        if not self.returning and yaw is not None and np.linalg.norm(nav.pos[:2]-self.goal) <= .10 and speed <= .16:
            self.holdAngle = True
        if (np.linalg.norm(nav.pos[:2]-self.goal) > .10 or abs(nav.pos[2]-self.targetZ) > .06
                or speed > .16 or abs(nav.vel[2]) > .12
                or (not self.returning and yaw is not None
                    and (abs(wrap(nav.yaw-math.radians(yaw))) > ARRIVAL_YAW or abs(self.yawRate) > .35))):
            self.inside = None
            return
        if self.returning:
            self.record(t, 'wp_pass', str(self.index+1))
            if self.attackPending and self.index == 0:
                self.beginAttack(t, nav)
                return
            self.leg(t, self.index-1)
            return
        if active:
            self.change(t, 'abort', 'no_moving_trigger')
            return
        if self.inside is None:
            self.inside = t
        if t-self.inside < self.points[self.index]["hold"] or self.waitSurveyReset(t):
            return
        self.record(t, 'wp_reached', str(self.index+1))
        if self.attack and self.index+1 == len(self.points):
            if self.plan.get('observe') == 'outpost':
                # 前哨会旋转，直线后退 2 m 不够 3 m/s，也留不足追踪时间；沿已验证航线回到通过点再加速。
                self.attackPending = True
                self.returning = True
                self.record(t, 'wp_return')
                self.leg(t, self.index - 1)
            else:
                self.beginAttack(t, nav)
            return
        if self.index+1 < len(self.points):
            self.leg(t, self.index+1)
        elif np.linalg.norm(self.goal-self.home) <= .01:
            self.record(t, 'wp_dock', str(self.index+1))
            self.finalLeg = True
            self.cruise = self.targetZ
            self.startReturn(t, -1)
        else:
            self.startReturn(t, self.index-1, nav)

    def step(self, t, nav, armed, offboard, rangeM):
        if self.returnFile is not None and self.rtlAt is None and self.returnFile.is_file():
            self.rtlAt = t
            self.record(t, 'rtl_requested')
            if self.stage == 'boot' and not armed:
                self.change(t, 'abort', 'rtl_before_arm')
                return
        self.aligned = abs(wrap(nav.yaw-self.homeYaw)) <= YAW_TOLERANCE
        if self.deadline is not None and t>self.deadline and self.stage!='cut':
            self.change(t, 'abort', 'mission_timeout')
            return
        if self.stage == 'attack':
            if not armed or not offboard:
                self.change(t, 'abort', 'control_lost')
            else:
                self.attackStep(t, nav)
            return
        if self.stage == 'stabilize':
            if not armed or not offboard:
                self.change(t, 'abort', 'control_lost')
            else:
                self.stabilizeStep(t, nav)
            return
        if self.stage in ('out', 'back_entry'):
            if not armed or not offboard:
                self.change(t, 'abort', 'control_lost')
            else:
                self.advance(t, nav)
            return
        if self.stage in BRIDGING:
            old = self.stage
            if self.retreating and self.stage == 'settle':
                if np.linalg.norm(nav.pos[:2]-self.hold) < .20 or t-self.since > 6.:
                    self.retreating = False
                    self.hold = self.goal = nav.pos[:2].copy()
                    self.scanAt = t
                    self.searchSince = t
                    self.record(t,'shock_scan')
            # 从当前估计位置和航段方向确定保持点与第二视角。
            self._returnNav = nav
            try:
                BrakingMission.step(self, t, nav, armed, offboard, rangeM)
            finally:
                self._returnNav = None
            direction = self.segment/max(self.length, 1.e-6)
            if ((self.overlap or (getattr(self,'coldStart',False) and not self.moving))
                    and self.stage=='probe' and self.resetAt is not None):
                offset = (self.home if self.shockActive and self.rtlAt is not None else self.xy[self.index])-self.hold
                # retrySeed 已核对地图、光流和高度。首次重试即回退取视差，避免在探测末端悬停。
                retry = nav.epoch==2 and self.crossChecked and self.confirm>=3 and t-nav.lastFix<.21
                stale = (self.mapReadyAt is not None and t-self.mapReadyAt>.40 and
                         t-nav.lastFix>.30 and t-nav.lastCoupled>.42)
                if (not self.backtrack and (retry or stale) and
                        t-nav.lastFlow<.12 and t-nav.lastAlt<.12):
                    self.backtrack = True
                    self.record(t,'probe_reverse')
                reach = .42 if not self.backtrack else .09
                self.goal = self.hold+offset*min(1.,reach/max(.01,np.linalg.norm(offset)))
            elif self.moving and self.stage=='probe' and self.resetAt is not None:
                # 沿已验过的航段平移，给单目重启提供视差。到点前仍须独立双视角复核。
                offset = self.xy[self.index]-self.hold
                # 自定义任务沿已通过的航迹回退取视差，避免进一步逼近场边。
                reach = -.36 if self.customBoxes else .53
                self.goal = self.hold+offset*min(1.,reach/max(.01,np.linalg.norm(offset)))
            elif self.shockActive and old == 'brake' and self.stage == 'settle':
                # 贴网时先向场内转，再从两个独立视角配准。
                if getattr(self,'activeHeading',None) is None:
                    self.scanYaw = math.atan2(-nav.pos[1], -nav.pos[0])
                    if self.backoff is not None:
                        self.retreating = True
                        self.hold = self.hold + self.backoff
                        self.goal = self.hold.copy()
                        self.record(t, 'shock_backoff', round(float(np.linalg.norm(self.backoff)),3))
                        self.backoff = None
            elif self.shockActive and self.stage == 'probe':
                self.goal = self.hold + .26*np.array([math.cos(self.scanYaw), math.sin(self.scanYaw)])
            elif (old == 'brake' and self.stage == 'settle' and self.speed > 1.8
                  and not getattr(self,'coldStart',False)):
                # 高速制动后先沿刚飞过的直线段退离测距换面区。
                if getattr(self,'waitForMap',False) and self.egoRef is None and self.bypass is None:
                    self.hold -= min(.43,max(0.,(self.hold-self.origin)@direction))*direction
                elif not self.moving:
                    self.hold += .04*direction
                self.goal = self.hold.copy()
            elif getattr(self,'waitForMap',False) and self.stage=='probe':
                # 在刚飞过的航段上取视差。停在探测终点仍未确认时沿原路退回保持点。
                if old=='settle':
                    self.probe = self.hold - direction*min(.36, np.linalg.norm(self.hold-self.origin))
                    self.goal = self.probe.copy()
                elif (not self.backtrack and t-self.since>1.6 and t-nav.lastFlow<.12
                      and t-nav.lastAlt<.12 and np.linalg.norm(nav.pos[:2]-self.probe)<.12):
                    self.backtrack = True
                    self.goal = self.hold.copy()
                    self.record(t,'probe_reverse')
                elif (self.backtrack and self.activeHeading is not None and self.crossChecked
                      and self.mapReadyAt is not None and t-nav.lastFix>.30):
                    # VIO 重试依赖新地图确认，不能再用 VIO 更新阻止稳机换角。
                    # refineHeading 检查光流、测距和速度，换角不授予重锁。
                    self.confirm = 0
                    self.refineHeading(t,nav)
            elif old == 'settle' and self.stage == 'probe':
                self.probe = self.hold+.14*np.array([math.cos(self.scanYaw+self.sweep), math.sin(self.scanYaw+self.sweep)])
                self.goal = self.probe.copy()
            return
        if self.stage=='home' and armed and offboard:
            self.dockTurn(t,nav)
        super().step(t, nav, armed, offboard, rangeM)
        if self.stage=='takeoff' and self.dockHeight is not None:
            # 低空悬停时单目缺少视差。只在核过净空的板心垂线上补一次短升降。
            anchored = t-nav.lastTag<.15 and t-nav.lastAlt<.12 and np.linalg.norm(nav.pos[:2]-self.home)<.08
            if (self.liftProbe is None and t-self.since>2.4 and anchored and
                    t-nav.lastVio>=.4 and self.cruise-self.base_z<=.30):
                self.liftProbe = t
                self.record(t,'lift_probe')
            if self.liftProbe is not None and t-self.liftProbe<1.1 and anchored:
                self.targetZ = min(self.cruise+.14,self.dockHeight)
        if self.stage == 'takeoff' and self.deadline is None:
            self.deadline = t+self.time_limit
