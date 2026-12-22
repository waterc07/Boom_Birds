"""航点导航。目标 ENU 米，h 从本次起飞机位的静置质心计。"""
import json
import math
import time
from pathlib import Path

import numpy as np

from mission.rmuc2027_guidance import BRIDGING, BrakingMission, AttitudeMission as GazeboMission
from navigation.rmuc2027_recovery import DockAnchor, YAW0
from rmuc2027_station.mission_plan import MAX_SPEED as MAX_WP_SPEED, MIN_AGL, MIN_HEIGHT
from navigation.rmuc2027_track import wrap


YAW_TOLERANCE = math.radians(8.)
STATIC_TURN = (1.85,5.2)
# 飞后用真值复核 8°。到点判定给航向估计和残余角速度留余量。
ARRIVAL_YAW = math.radians(6.)


def number(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"expected a finite number in [{low}, {high}]")
    return float(value)


def loadPlan(path):
    path = Path(path)
    if not path.is_absolute() or not path.is_file() or path.stat().st_size > 65536:
        raise ValueError("expected an absolute path to a waypoint JSON file")
    plan = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(plan, dict) or not isinstance(plan.get("name"), str):
        raise ValueError("missing mission name")
    points, fault = plan.get("points"), plan.get("fault")
    if not isinstance(points, list) or not 1 <= len(points) <= 12:
        raise ValueError("expected 1 to 12 points")
    if type(fault) is not int or not 0 <= fault <= len(points):
        raise ValueError("fault must be 0 or a 1-based waypoint index")
    if "observe" in plan or "tmf_size" in plan or "team" in plan or "radar_board" in plan:
        from rmuc2027_station.mission_plan import validate_plan
        return validate_plan(plan)
    clean = []
    for p in points:
        if not isinstance(p, dict):
            raise ValueError("expected waypoint object")
        clean.append(dict(x=number(p.get("x"), -math.inf, math.inf),
                          y=number(p.get("y"), -math.inf, math.inf),
                          h=number(p.get("h"), MIN_HEIGHT if clean else MIN_AGL, .85),
                          speed=number(p.get("speed"), .5, MAX_WP_SPEED),
                          hold=number(p.get("hold"), 0., 5.)))
        if p.get("yaw") is not None:
            clean[-1]["yaw"] = number(p["yaw"], -360., 360.)
    result = dict(name=plan["name"], points=clean, fault=fault, gap=number(plan.get("gap"), .25, 6.))
    if "moving" in plan or any(p["h"]<MIN_AGL for p in clean):
        from rmuc2027_station.mission_plan import validate_plan
        return validate_plan(plan)
    if plan.get("obstacle") is True:
        result["obstacle"] = True
    return result


class WaypointMission(GazeboMission):
    """航段推进只读导航估计。恢复后返回被中断的目标，完成最后一点才返航。"""
    time_limit = 240.

    def __init__(self, plan, returnFile=None, *, anchor=None):
        # 箱体位置、尺寸、运动相位和场景编号只留在试验端。
        self.plan = {k: plan[k] for k in ("name", "points", "gap", "fault", "team", "observe", "tmf_size")
                     if k in plan}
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
            from rmuc2027_station.mission_plan import homeFor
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
        surveyReturn = returning and 'observe' in self.plan
        aidedLeg = (self.customBoxes and self.stage in ('out','back_entry')
                    and (self.fault is None or self.restored is not None))
        direct = (self.stage=='out' and self.index+1==len(self.points)
                  and np.linalg.norm(self.goal-self.home)<=.01)
        recovered = self.coldRoute and self.crossChecked and self.restored is not None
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

    def planApproach(self, field):
        from rmuc2027_station.mission_plan import HOME, _obstruction
        # 场地净空接口使用地图的相对高度基准，导航高度以当前机位为准。
        base = self.base_z-HOME[2]
        h = self.points[0]['h']
        start = (*self.xy[0], base+h)
        end = (*self.home, base+h)
        self.returnField = field
        if field is not None:
            last = (*self.xy[-1], base+self.points[-1]['h'])
            self.directReturn = _obstruction(field,last,end) is None


        def bearing(deg):
            yaw = self.homeYaw+math.radians(deg)
            return np.array([math.cos(yaw), math.sin(yaw)])

        if field is not None:
            # 仅在板边余量较小时沿机头前方选净空更大的一侧转向。
            margin = field.margin(np.r_[self.home,self.cruise],0.,False)
            if margin < .09:
                for angle in (0.,-45.,45.):
                    offset = .05*bearing(angle)
                    xy = self.home+offset
                    room = field.margin(np.r_[xy,self.cruise],0.,False)
                    if room > margin and _obstruction(field,end,(*xy,end[2])) is None:
                        self.turnOffset, margin = offset, room
        if math.dist(start, end) >= 1.8:
            for angle in (0.,-20.,10.,-40.,-60.):
                via = (*(self.home+1.25*bearing(angle)),end[2])
                if (_obstruction(field, start, via) is None and
                        _obstruction(field, via, end) is None):
                    self.approach = np.array(via[:2])
                    break
        if h < .40 and math.dist(start, end) > .55:
            # 低空返航在台阶边缘看不全标签。只抬高已核验的 W1 到 P01 进近段。
            high = base+.46
            top = (*start[:2], high)
            mid = (*self.approach, high)
            dock = (*self.home, high)
            if all(_obstruction(field,a,b) is None for a,b in (
                    (start,top),(top,mid),(mid,dock),(start,mid),(dock,end))):
                self.dockHeight = self.base_z+.46
                self.surveyDirect = ('observe' in self.plan and all(_obstruction(field,a,dock) is None
                                                                   for a in (start,top)))
                if self.surveyDirect and len(self.xy)==2:
                    # 检查从低位爬升到 W1 上方的整个走廊，以及 W1 前 40 cm 切向回库的两条边。
                    p = self.xy[1]
                    q = self.xy[0]+.4*(p-self.xy[0])/max(np.linalg.norm(p-self.xy[0]),.4)
                    self.surveyThrough = all(_obstruction(field,u,v) is None for u,v in (
                        ((*p,base+self.points[1]['h']),top),((*q,high),dock),((*p,high),top)))

    def change(self, t, stage, reason=''):
        if self.stage == 'takeoff' and stage == 'entry':
            if self.rtlAt is None:
                self.leg(t, 0)
            else:
                self.finalLeg = True
                self.startReturn(t, -1)
        elif self.stage == 'probe' and stage == 'back_entry':
            self.commandYaw = self.homeYaw+self.headingAtSwitch
            self.turnRate, self.lastTurn = 0., t
            if self.rtlAt is None:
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

    def scanReturn(self, pos):
        # 高度独立收敛。检查整条升降带，覆盖网格间隙和扫描期间 2 cm 的漂移。
        from rmuc2027_station.mission_plan import HOME, MIN_AGL, _groundGap
        bottom,top = min(pos[2]-.02,self.cruise),max(pos[2]+.02,self.cruise)
        if bottom < HOME[2]+MIN_AGL-1.e-8:
            # 低于机库通道时保留原先核过的爬升和进近段。
            yield False
            return
        length = np.linalg.norm(pos[:2]-self.home)
        nx = max(1,math.ceil(length/.035))
        nz = max(1,math.ceil((top-bottom)/.03))
        levels = np.linspace(bottom,top,nz+1)
        guard = .5*math.hypot(length/nx,(top-bottom)/nz)
        # 水平走廊终点固定在 P01，起点误差沿航段线性缩小。
        for i,point in enumerate(np.linspace(pos,(*self.home,self.cruise),nx+1)):
            drift = .02*(1.-max(0,i-.5)/nx)
            for z in levels:
                point[2] = z
                margin = self.returnField.margin(point,guard+drift,False)
                if not margin>0. or (z==bottom and margin<.09 and hasattr(self.returnField,'nearby')
                        and _groundGap(self.returnField,point)<MIN_AGL+.02):
                    yield False
                    return
                yield None
        yield True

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

    def startReturn(self, t, index, nav=None):
        if self.returnField is not None and nav is not None and not self.finalLeg:
            clear = self.clearReturn(t,nav)
            if clear is None and self.stage=='out':
                return
            self.returnScan = None
            self.directReturn = bool(clear)
            if self.directReturn:
                self.homeTimeout = max(self.homeTimeout,9.+np.linalg.norm(nav.pos[:2]-self.home)/.9)
                self.finalLeg, index = True, -1
                self.record(t,'rtl_direct')
            else:
                self.record(t,'rtl_fallback')
        elif self.directReturn and self.rtlAt is None:
            self.finalLeg, index = True, -1
        if self.rtlAt is not None and self.rtlBrake is None:
            self.record(t, 'rtl_start')
        self.returning = True
        if self.returnField is None and self.crossing and self.rtlAt is not None and index<0:
            # 起飞段若提前返回，进近点可能仍在移动障碍一侧。
            self.finalLeg = True
        self.record(t, 'wp_return')
        self.leg(t, index)

    def leg(self, t, index):
        self.inside = None
        self.course = None
        self.turning = True
        self.holdAngle = False
        if index < 0:
            # 拦截点到 P01 段沿用原有 Tag 对准、近地控制和自动上锁。
            self.started = t
            self.dockDetour = self.dockTurnReady = False
            self.dockTurnUntil = None
            if self.restored is None:
                self.restored, self.headingAtSwitch = t, 0.
            self.goal = self.home.copy()
            if self.dockHeight is not None and not self.finalLeg and self.rtlAt is None:
                self.cruise = self.dockHeight
                self.record(t,'dock_height',round(self.cruise-self.base_z,3))
            if self.surveyDirect and self.rtlAt is None:
                self.finalLeg = True
            self.targetZ = self.cruise
            self.change(t, 'home')
            return
        self.index = index
        self.dockSpeed = None
        point = self.points[index]
        self.goal = self.xy[index].copy()
        self.targetZ = self.base_z + point["h"]
        if self.returning:
            self.speed = min(2.3 if 'observe' in self.plan else 1.52, self.points[index+1]["speed"])
            if self.surveyThrough and self.rtlAt is None and index==0:
                self.targetZ = self.dockHeight
            self.origin = self.xy[index+1]
        else:
            self.speed = point["speed"]
            self.origin = self.xy[index-1] if index else self.home
        self.segment = self.goal-self.origin
        self.length = np.linalg.norm(self.segment)
        self.leg_limit = 18. + 2.*self.length/self.speed + point["hold"]
        super().change(t, 'back_entry' if self.returning else 'out', str(index+1))

    def slewYaw(self, t, target):
        dt = min(.12, max(0., t-self.lastTurn))
        self.lastTurn = t
        error = wrap(target-self.commandYaw)
        rate, accel = (3.15,11.5) if self.moving else STATIC_TURN
        if self.coldRoute:
            rate,accel = (2.35,8.) if self.fault is None else (3.05,10.5)
        if 'observe' in self.plan and self.stage in ('out','back_entry') and not self.holdAngle:
            rate, accel = 2.45, 8.
        if self.stage=='home' and self.holdAngle:
            # 机库上方转向时，近处目标在相邻前视帧内移动最快。
            if 'observe' in self.plan:
                rate = 1.25
            elif self.coldRoute:
                rate,accel = 2.02,7.5
            elif self.crossing:
                rate, accel = (1.72, 6.0) if self.customBoxes else (2.02, 7.5)
        desired = np.clip((7.0 if self.moving or self.coldRoute else 4.5)*error, -rate, rate)
        self.turnRate += np.clip(desired-self.turnRate, -accel*dt, accel*dt)
        step = dt*self.turnRate
        if abs(step) >= abs(error) and step*error >= 0.:
            step, self.turnRate = error, 0.
        self.commandYaw += step
        return self.commandYaw

    def canProbeDeparture(self, t, nav):
        # 指定朝向的停点可能把前视视差耗尽。仅在原航段起点附近沿已对准的航向取视差。
        # 双视角重定位后的折返也可能缺视差。仅在地图仍锁定、更新新鲜时沿用 0.32 m/s 探测。
        confirmed = (getattr(self,'coldStart',False) and (self.overlap or self.coldRoute) and self.restored is not None
                     and self.crossChecked and nav.locked and t-nav.lastFix<.24 and t-nav.lastAlt<.12)
        # 首次离台或折返时仅靠转动缺少视差，仍需刚更新的地图或库顶标签。
        starting = (self.coldRoute and self.fault is None and t-nav.lastAlt<.12
                    and (t-nav.lastFix<.24 or t-nav.lastTag<.12))
        return ((starting or ((self.customBoxes or confirmed) and self.index>0))
                and self.stage=='out' and self.speed>1.8
                and self.rtlAt is None and (self.fault is None or self.restored is not None)
                and not self.turning and not self.holdAngle and self.course is not None
                and abs(wrap(self.course-nav.yaw))<.16 and self.egoRef is None
                and self.bypass is None and not self.tofBrake and nav.locked
                and .30<t-self.since<3. and t-nav.lastVio>.125
                and (t-nav.lastCoupled<3.5 or (starting and t-nav.lastTag<.12))
                and (t-nav.lastFix<.38 or (starting and t-nav.lastTag<.12)) and t-nav.lastAlt<.15 and t-nav.lastFlow<.12
                and np.linalg.norm(nav.pos[:2]-self.origin)<.48 and np.linalg.norm(nav.vel[:2])<.45)

    def trimProbe(self, t, nav):
        # 复核完成后在原扫描角容差内小幅对正，避免从探测过渡到航段时二次制动。
        target = 0.
        if (self.overlap and self.stage=='probe' and self.crossChecked and self.mapReadyAt is not None
                and self.resetAt is not None and not self.backtrack and self.scanRetry is None
                and self.rtlAt is None and not self.tofBrake and self.egoRef is self.bypass is None
                and t-nav.lastFlow<.12 and t-nav.lastAlt<.12 and t-nav.lastFix<.32):
            delta = self.goal-nav.pos[:2]
            error = wrap(math.atan2(delta[1],delta[0])-self.scanYaw-self.sweep)
            if self.confirm>=3 and t-nav.lastFix<.24 and np.linalg.norm(delta)>.12 and .29<abs(error)<.45:
                target = math.copysign(.06,error)
            else:
                target = self.probeTrim
        step = .18*min(.06,max(0.,t-self.lastTurn))
        self.probeTrim += float(np.clip(target-self.probeTrim,-step,step))

    def canContinueProbe(self, t, nav):
        # 完成双视角复核后沿原探测方向续飞。转向偏差超过普通航段阈值仍须刹停。
        if not (getattr(self,'coldStart',False) and self.overlap and self.stage=='out'
                and self.turning and not self.backtrack and self.index+1==self.inject
                and self.restored is not None and 0 <= t-self.restored < .85
                and self.course is not None and abs(wrap(nav.yaw-self.course))<.35
                and self.rtlAt is None and not self.tofBrake and self.bypass is None
                and self.egoRef is None and nav.locked and t-nav.lastFlow<.12 and t-nav.lastAlt<.15
                and t-max(nav.lastCoupled,nav.lastFix)<.32):
            return False
        delta = self.goal-nav.pos[:2]
        d = np.linalg.norm(delta)
        return d>.40 and nav.vel[:2]@delta>.10*d

    def bridgeAllowed(self, t, nav):
        # 转向场边后前视视差很小。只允许刚复核的位置支撑短程光流推进。
        return ((self.customBoxes or (self.coldRoute and self.crossChecked and t-nav.lastFix<.24))
                and self.stage=='out' and self.fault is not None
                and self.restored is not None and self.index+1==self.inject
                and 0 <= t-self.restored < 6. and nav.locked and self.rtlAt is None
                and self.egoRef is None and self.bypass is None and not self.tofBrake
                and np.linalg.norm(self.goal-nav.pos[:2])<2.25
                and np.linalg.norm(nav.vel[:2])<.8
                and t-nav.lastFlow<.12 and t-nav.lastAlt<.15
                and t-max(nav.lastFix,nav.lastCoupled)<4.5)

    def control(self, t, nav, *, up):
        self.shortBridge = self.bridgeAllowed(t, nav) and t-nav.lastVio>.125
        if self.lastYaw and t > self.lastYaw[0]:
            rate = wrap(nav.yaw-self.lastYaw[1])/(t-self.lastYaw[0])
            self.yawRate += .55*(rate-self.yawRate)
        self.lastYaw = t, nav.yaw
        self.yawFeed = None
        if self.crossing and self.egoRef is not None:
            # 加速度由估计桨盘法向和阻力计算，按速度方向变化率给 PX4 前馈。
            v = nav.vel[:2]
            a = 9.81*up[:2]-1.2*v
            speed = np.linalg.norm(v)
            if speed>.23:
                rate = (v[0]*a[1]-v[1]*a[0]) / max(.18, v@v)
                aim = v+.06*a
                if aim@v>0:
                    self.egoAim = aim
                    self.yawFeed = float(np.clip(rate,-2.15,2.15))
            else:
                if np.linalg.norm(self.egoAim)>.10:
                    self.yawFeed = 0.
        elif self.egoRef is not None and np.linalg.norm(nav.vel[:2]) > .35:
            # 曲线换轨瞬间以估计速度为主，补偿约 0.3 s 的转向响应。
            projected = nav.vel[:2]+.30*(9.81*up[:2]-1.2*nav.vel[:2])
            if projected@self.egoAim>0.:
                self.egoAim = .66*projected+.34*self.egoAim
        self.guidance(nav)
        self.arrivalYaw = self.dockCapture = False
        if self.customBoxes and self.stage=='home' and self.finalLeg:
            # 绕行样条仍可能有终速。P01 下视锁定后交回位置环，测距制动仍优先。
            d = np.linalg.norm(self.home-nav.pos[:2])
            self.dockCapture = d<.43 and t-nav.lastTag<.12 and t-nav.lastAlt<.14
            if self.dockCapture:
                self.dockSpeed = .42
        if self.customBoxes and self.stage=='out' and self.rtlAt is None and not self.returning:
            d = np.linalg.norm(self.goal-nav.pos[:2])
            dock = self.index+1==len(self.points) and np.linalg.norm(self.goal-self.home)<.01
            self.dockCapture = dock and d<.43 and t-nav.lastTag<.12 and t-nav.lastAlt<.14
            self.arrivalYaw = (self.points[self.index].get('yaw') is not None
                               and self.egoRef is None and self.bypass is None and not self.tofBrake
                               and d<.2 and np.linalg.norm(nav.vel[:2])<.29)
            if self.dockCapture and self.points[self.index].get('yaw') is None and d<.17 and (
                    np.linalg.norm(nav.vel[:2])<.23 and not self.tofBrake and self.bypass is None):
                self.arrivalYaw = True
                self.yawFeed = None
        self.departProbe = self.canProbeDeparture(t,nav)
        self.continueProbe = self.canContinueProbe(t,nav)
        if self.stage=='probe' and getattr(self,'coldStart',False):
            self.trimProbe(t,nav)
        # 返航转向末段保持小幅平移，保留单目视差。受相同的测距和速度上限约束。
        self.returnCreep = (self.crossing and self.stage=='home' and self.finalLeg and self.turning
                            and self.rtlAt is None and not self.tofBrake and self.course is not None
                            and np.linalg.norm(nav.pos[:2]-self.home)>1.35
                            and abs(wrap(nav.yaw-self.course))<1.25)
        if self.surveyGap and self.surveyGap.blocked:
            # 断流时在观察高度制动，避免折返爬升撞上静止初始化的垂速门槛。
            target = self.targetZ
            try:
                self.targetZ = self.base_z+self.points[-1]['h']
                return super().control(t, nav, up=up)
            finally:
                self.targetZ = target
        return super().control(t, nav, up=up)

    def guidance(self, nav):
        # 平移阶段只读导航估计。新段先原地转向，停稳后才能执行指定的到点朝向。
        if self.stage not in ('out', 'back_entry', 'home'):
            return
        target = self.approach if self.stage == 'home' and not self.finalLeg else self.goal
        delta = (target if self.bypass is None else self.bypass)-nav.pos[:2]
        d = np.linalg.norm(delta)
        speed = np.linalg.norm(nav.vel[:2])
        if self.rtlAt is not None and not self.returning:
            return
        if self.fault is not None and self.restored is None and not self.flowBypass:
            return
        if self.egoRef is not None:
            self.turning = False
            if np.linalg.norm(self.egoAim) > .13:
                self.course = math.atan2(self.egoAim[1],self.egoAim[0])
            return
        if (self.moving or self.coldRoute or self.directReturn) and self.stage == 'home' and self.finalLeg:
            self.dockSpeed = min(1.85, .39+1.58*max(0.,d-.66))
        if self.surveyDirect and self.rtlAt is None and self.stage == 'home' and self.finalLeg:
            self.dockSpeed = min(1.3, .46+1.08*max(0.,d-.48))
        if self.stage == 'home' and self.finalLeg and self.bypass is None and (
                (d <= .10 and speed <= .16) or ((self.moving or self.coldRoute or self.surveyThrough) and d < .23 and speed < .38)):
            self.holdAngle = True
        if self.holdAngle:
            self.turning = False
            return
        if d > .20 or self.course is None:
            if d > .10:
                self.course = math.atan2(delta[1],delta[0])
            else:
                self.course = nav.yaw
        if self.turning:
            angle, cmd, rate = (.19,.10,.90) if self.moving or self.coldRoute else (.075,.055,.22)
            if 'observe' in self.plan:
                angle, cmd, rate = .13,.08,.48
            self.turning = (d>.10 and (abs(wrap(nav.yaw-self.course)) > angle
                                      or abs(wrap(self.commandYaw-self.course)) > cmd
                                      or abs(self.yawRate) > rate))
        elif d > .4 and abs(wrap(nav.yaw-self.course)) > .35:
            self.turning = True

    def reference(self, t):
        if self.stage in ('out','back_entry'):
            target, cap = self.goal, self.speed
            if self.dockSpeed is not None:
                cap = min(cap, self.dockSpeed)
            if self.restored is not None:
                cap = min(cap, .36+1.10*(t-self.restored))
        else:
            target,cap,heading = super().reference(t)
            if self.stage in ('brake','settle','probe'):
                if self.stage == 'brake':
                    heading = self.scanYaw
                elif self.stage=='probe' and getattr(self,'coldStart',False):
                    heading += self.probeTrim
                elif self.coldRoute and getattr(self,'activeHeading',None) is not None:
                    heading -= np.clip(.13*self.yawRate,-.23,.23)
                self.commandYaw = heading
                self.turnRate, self.lastTurn = 0., t
                if (self.moving or getattr(self,'coldStart',False)) and self.stage=='probe':
                    # 探测阶段仍需保持双视角基线。侧向取视差时限制横移速度。
                    return target, min(cap,.285 if self.crossing else .34), heading
                return target, min(cap,.16), heading
            if self.stage in ('align','descend'):
                return target,cap,self.slewYaw(t,self.homeYaw)
            if self.stage != 'home':
                return target,cap,heading
        if (self.moving or self.coldRoute or self.surveyDirect or self.directReturn) and self.stage=='home' and self.finalLeg and self.dockSpeed is not None:
            cap = self.dockSpeed
        heading = self.commandYaw if self.course is None else self.course
        if self.arrivalYaw:
            yaw = self.points[self.index].get('yaw')
            heading = self.homeYaw if yaw is None else math.radians(yaw)
        if self.holdAngle:
            heading = self.homeYaw if self.stage=='home' else math.radians(self.points[self.index]['yaw'])
            cap = min(cap,.18)
            if np.linalg.norm(self.goal-self.home) <= .01 and not self.aligned:
                target = self.home+self.turnOffset
        if self.surveyGap and self.surveyGap.blocked:
            # 断流时只允许转向，以当前光流速度制动，测距仍闭环。
            cap = 0.
        if self.turning or (self.rtlAt is not None and not self.returning):
            cap = 0.
            if self.returnCreep:
                nearCourse = self.course is not None and abs(wrap(self.course-self.commandYaw)) < .32
                cap = .28 if nearCourse and not self.customBoxes else .20
            elif getattr(self,'continueProbe',False):
                cap = min(self.speed,.36)
        if self.returnScan is not None:
            cap = 0.
        if self.bypass is not None:
            target = self.bypass
        if self.speedGuard is not None:
            cap = min(cap, self.speedGuard)
        if self.yawFeed is not None:
            self.commandYaw = heading
            self.lastTurn, self.turnRate = t, self.yawFeed
            return target, cap, heading
        damp = (.055 if self.crossing else .14) if self.moving or self.coldRoute else .19
        command = self.slewYaw(t,heading) - np.clip(damp*self.yawRate, -.30, .30)
        return target, cap, command

    def record(self, t, event, detail=''):
        self.status.append([t, event, detail])
        print(f'{t:.3f} {event} {detail}', flush=True)

    def beginLoss(self, t, nav, *, injected):
        self.fault = t
        self.injected = injected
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
        if (self.returning and self.surveyThrough and self.index==0 and self.rtlAt is None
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
        if self.stage in ('out', 'back_entry'):
            if not armed or not offboard:
                self.change(t, 'abort', 'control_lost')
            else:
                self.advance(t, nav)
            return
        if self.stage in BRIDGING:
            old = self.stage
            # 从当前估计位置和航段方向确定保持点与第二视角。
            self._returnNav = nav
            try:
                BrakingMission.step(self, t, nav, armed, offboard, rangeM)
            finally:
                self._returnNav = None
            direction = self.segment/max(self.length, 1.e-6)
            if ((self.overlap or (getattr(self,'coldStart',False) and not self.moving))
                    and self.stage=='probe' and self.resetAt is not None):
                offset = self.xy[self.index]-self.hold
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
            elif (old == 'brake' and self.stage == 'settle' and self.speed > 1.8
                  and not getattr(self,'coldStart',False)):
                self.hold += (.0 if self.moving else .04)*direction
                self.goal = self.hold.copy()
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
