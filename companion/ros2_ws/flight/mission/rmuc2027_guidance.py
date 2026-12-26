"""制动与姿态任务。导航辅助函数保留旧导入名。"""
import numpy as np
from scipy.spatial.transform import Rotation

from control.rmuc2027_flight_core import BRIDGING, FlightCore
from navigation.rmuc2027_recovery import Mission, limit
from navigation.rmuc2027_track import wrap
from navigation.rmuc2027_fusion import (
    TimedNavigator, MovingMap, rangeGeometry, retrySeed, retryVelocity,
    search, seedAfterLoss, slope,
)


class BrakingMission(Mission):
    def __init__(self, route, speed, trigger, outage, fault_mode='camera', *, anchor=None):
        super().__init__(route,speed,trigger,outage,anchor=anchor)
        self.firstFrame = self.headingAtSwitch = None
        self.extraSweep = 0.
        self.scanRetry = None
        self.viewJob = None
        self.viewOptions = None
        self.viewOffset = 0.
        self.scanSign = 1.
        self.scanYaw = self.homeYaw
        self.mode = fault_mode
        self.aided = True
        self.mapReadyAt = None
        self.biasSince = None
        self.dockTrim = False

    def outageAt(self, t):
        if self.stage == 'stabilize':
            return True, False
        lost = getattr(self,'injected',True) and self.fault is not None and t<self.fault+self.outage
        return lost, lost and self.mode=='camera'

    @property
    def sweep(self):
        return self.scanSign*max(np.pi/4 if self.route!='short' else 1.55, self.extraSweep)+self.viewOffset

    def scanHeading(self, t):
        if getattr(self,'activeHeading',None) is not None:
            return self.activeHeading
        dt = 0. if self.firstFrame is None else max(0., t-self.firstFrame-.28)
        rate = 1.20 if getattr(self,'moving',False) else .88
        travel = rate*dt
        if self.scanRetry is not None:
            start,angle = self.scanRetry
            travel = min(travel,angle+rate*max(0.,t-start))
        return self.scanYaw + self.scanSign*min(abs(self.sweep), travel)

    def viewDwell(self):
        # 冲击后相机随机体回摆，留出曝光、配准和连续三帧确认所需时间。
        if getattr(self, 'shockActive', False):
            return 1.35 if self.confirm else .95
        return .68 if self.confirm else .51

    def refineHeading(self,t,nav):
        # 盲解通过后若当前方向一直缺少两类边缘，换角度复核，保持同一局部悬停点。
        dt = np.clip(t-self.refineAt,0.,.06)
        self.refineAt = t
        if (t-nav.lastAlt>.12 or t-nav.lastFlow>.12 or np.linalg.norm(nav.vel)>.20):
            self.viewSince = t
            return
        if abs(wrap(nav.yaw-self.scanYaw-self.sweep))>.09:
            self.viewSince = t
        elif self.confirm<3 and t-self.viewSince>self.viewDwell():
            if self.viewJob is not None:
                if not self.viewJob.done():
                    return
                self.viewOptions = self.viewJob.result()
                self.viewJob = None
            if not self.viewOptions:
                # 无可预测视角时按相对角度续扫，仍受 13 s 上限约束。
                self.viewOffset += .52
            else:
                def cost(candidate):
                    sigma,offset = candidate
                    distance = abs(wrap(offset-self.viewOffset))
                    return max(0.,sigma-.018)*100+distance
                best = min(self.viewOptions,key=cost)
                self.viewOptions.remove(best)
                sigma,self.viewOffset = best
                self.status.append([t,'map_expected_sigma',round(sigma,5)])
            self.viewSince = self.scanAt = t
            self.confirm = 0
            self.status.append([t,'map_turn',round(float(np.degrees(self.sweep)),1)])
        remaining = wrap(self.scanYaw+self.sweep-self.activeHeading)
        self.activeHeading += np.clip(remaining,-1.55*dt,1.55*dt)

    def retryScan(self, t):
        # 重复搜索同一视角不能消除多解。继续沿原方向转动，仍要求独立第二视角。
        angle = abs(self.sweep)
        if self.crossChecked or angle>=1.52:
            return
        self.scanRetry = t,angle
        self.extraSweep = min(1.56,angle+.32)
        self.status.append([t,'scan_retry',round(float(np.degrees(self.sweep)),1)])

    def step(self, t, nav, armed, offboard, rangeM):
        if self.stage not in ('settle','probe') or not armed or not offboard or t-self.started>60:
            old = self.stage
            super().step(t,nav,armed,offboard,rangeM)
            if self.fault==t and self.mode=='vio':
                assert self.status[-1][1]=='camera_off'
                self.status[-1] = [t,'vio_off','']
            if self.stage=='brake' and old!='brake':
                self.scanAt = t
                self.status.append([t,'relock_start',''])
            return
        if t-nav.lastFlow>.42 or t-nav.lastAlt>.65:
            self.change(t,'abort','flow_or_range_lost')
        elif t-self.fault>(30. if getattr(self,'shockActive',False) else 13.):
            self.change(t,'abort','relock_timeout')
        elif self.stage=='settle':
            if self.crossChecked and getattr(self,'activeHeading',None) is not None:
                self.refineHeading(t,nav)
            if np.linalg.norm(nav.vel[:2])>.13 or abs(nav.vel[2])>.10:
                self.quietSince = None
            elif self.quietSince is None:
                self.quietSince = t
            if getattr(self,'shockActive',False) and self.resetAt is None:
                return
            if (self.quietSince is not None and t-self.quietSince>=.22 and self.online
                    and (not getattr(self,'coldStart',False) or
                         (self.mapReadyAt is not None and self.crossChecked and self.confirm>=3
                          and self.resetAt is not None and t-nav.lastFix<.21
                          and t-nav.lastFlow<.12 and t-nav.lastAlt<.12))):
                self.probe = self.hold+limit(self.home-self.hold,.36)
                self.goal = self.probe.copy()
                self.change(t,'probe')
        elif (self.crossChecked and abs(wrap(nav.yaw-self.scanYaw-self.sweep))<.145
              and t-self.since>.75 and self.confirm>=3 and t-nav.lastFix<.21
              and self.resetAt is not None and nav.vioReady and t-nav.lastCoupled<=.25
              and t-nav.lastFlow<.16 and t-nav.lastAlt<.16):
            self.recovered = nav.locked = True
            self.status.append([t,'vio_map',''])
            self.restored = t
            self.pivot = nav.pos[:2].copy()
            self.headingAtSwitch = wrap(nav.yaw-self.homeYaw)
            self.goal = self.entry if self.route!='short' else self.home
            self.change(t,'back_entry' if self.route!='short' else 'home')

    def control(self,t,nav):
        if self.stage=='descend':
            # 距库面 18 至 10 cm 逐步回平，避免临触地才阶跃撤去倾角。
            roll,pitch,heading,thrust = super().control(t,nav)
            gain = np.clip((nav.pos[2]-self.dockZ-.10)/.08,0.,1.)
            return gain*roll,gain*pitch,heading,thrust
        if self.stage in BRIDGING:
            r,p,_,f = super().control(t,nav)
            return r,p,self.scanHeading(t),f
        # 返航经原入口和库前点。提前补偿机体在姿态响应期间的位移。
        if self.stage=='entry' and self.route!='short':
            target,cap,heading = self.entry,1.38,self.homeYaw
        elif self.stage in ('home','back_entry'):
            age = t-self.restored
            heading = self.homeYaw+max(0.,self.headingAtSwitch-.53*age)
            target = self.entry if self.stage=='back_entry' else self.approach
            cap = min(1.32,.24+.83*age)
            if self.finalLeg:
                target,cap = self.home,.34
        else:
            return super().control(t,nav)
        desired = limit(1.21*(target-nav.pos[:2]-.155*nav.vel[:2]),cap)
        a = limit(desired+2.3*(desired-nav.vel[:2]),2.5)
        fwd,left = Rotation.from_euler('z',-nav.yaw).apply(np.r_[a,0.])[:2]
        vz = np.clip((self.targetZ-nav.pos[2])*1.7,-.26,.43)
        az = vz+3.1*(vz-nav.vel[2])
        thrust = np.clip(np.hypot(9.80665+az,np.linalg.norm(a))/20.,.36,.62)
        return -left/9.81,fwd/9.81,heading,thrust


class AttitudeMission(BrakingMission):
    """175g 机体旋翼阻力模型约 1.2 /s。减速点按姿态响应延时前移。"""

    controller = FlightCore()

    def step(self,t,nav,armed,offboard,rangeM):
        old = self.stage
        super().step(t,nav,armed,offboard,rangeM)
        if self.speed>1.8 and self.stage=='settle' and old=='brake':
            # 高速制动后沿来向退回机身和测距视场的余量，不跨入未知平面。
            source = self.home if self.route=='short' else self.entry
            self.hold += limit(source-self.hold,.43)
            self.goal = self.hold.copy()
        if self.speed>1.8 and self.stage=='probe' and old!='probe':
            source = self.home if self.route=='short' else self.entry
            self.probe = self.hold+limit(source-self.hold,.37)
            self.goal = self.probe.copy()
        if self.stage=='descend':
            self.targetZ=max(self.dockZ-.065,self.cruise-(.325 if getattr(self,'moving',False) or getattr(self,'coldRoute',False) else .205)*(t-self.since))

    def centerCorrection(self, t, nav, clearance):
        # 板边余量小。只在下降中段、下视标签连续可用且偏心未收敛时提高位置反馈。
        if (self.stage!='descend' or not getattr(self,'crossing',False)
                or t-self.since<.40 or clearance<.12 or t-nav.lastTag>.10 or t-nav.lastAlt>.12):
            self.biasSince = None
            self.dockTrim = False
            return np.zeros(2)
        delta = self.home-nav.pos[:2]
        v = nav.vel[:2]
        if not self.dockTrim:
            if np.linalg.norm(delta)<.022 or np.linalg.norm(v)>.06:
                self.biasSince = None
            elif self.biasSince is None:
                self.biasSince = t
            elif t-self.biasSince>=.14:
                self.dockTrim = True
                self.status.append([t,'dock_trim',round(1000.*np.linalg.norm(delta),1)])
        if not self.dockTrim:
            return np.zeros(2)
        return limit(7.*delta-1.25*v,.16)

    def reference(self, t):
        stage = self.stage
        heading = self.homeYaw
        target,cap = self.goal,self.speed
        if stage=='entry' and self.route!='short':
            target,cap = self.entry,1.56
        elif stage in ('home','back_entry'):
            age = t-self.restored
            heading += max(0.,self.headingAtSwitch-.61*age)
            target = self.entry if stage=='back_entry' else self.approach
            cap = min(1.52,.36+1.10*age)
            if self.finalLeg:
                target,cap = self.home,.46
        elif stage in BRIDGING:
            heading = self.scanHeading(t)
            cap = .43
        elif stage in ('takeoff','align','descend'):
            cap = .32
        return target,cap,heading

    def control(self,t,nav,*,up):
        stage = self.stage
        if stage in ('boot','cut','complete','abort','touch'):
            return super().control(t,nav)
        target,cap,heading = self.reference(t)
        return self.controller.track(t,nav,None,np.r_[target,self.targetZ],heading,None,stage,
                                     self.dockZ,mission=self,cap=cap,up=up)
