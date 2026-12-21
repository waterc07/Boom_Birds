"""按时间戳融合位置、地图匹配与姿态导引。"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
import rmuc2027_downward as downward
from rmuc2027_recovery import Mission, Navigator, limit
from rmuc2027_relock import relock
from rmuc2027_track import validFix, relockEvidence, wrap, radiansPose, competingYaw


def slope(history, t):
    # 只取过去的定高观测。地形边缘或测距跳变时推迟初始化。
    points = np.array([(a-t, b) for a, b in history if 0 <= t-a <= .45])
    if len(points)<8 or points[-1,0]-points[0,0]<.30 or points[-1,0]<-.06:
        return None
    x,y = points.T
    x = x-x.mean()
    v = x @ (y-y.mean()) / (x @ x)
    if np.sqrt(np.mean((y-y.mean()-v*x)**2)) >= .02:
        return None
    return float(v)


class TimedNavigator(Navigator):
    def __init__(self, terrain, edges, *, anchor=None):
        super().__init__(terrain, edges, anchor=anchor)
        self.shift = np.zeros(4)
        self.altitudes = deque(maxlen=48)
        self.epoch = 0
        self.diff = None

    def applyDelta(self, delta):
        super().applyDelta(delta)
        self.shift += delta

    def snapshot(self, t, attitude):
        return t, self.pose(attitude), self.vel.copy(), self.shift.copy(), self.lastTag

    def accept(self, t, capture, state):
        # 用采集时刻的状态检验增量。对齐期间的地图修正只加一次。
        stamp, pose, vel, shift, tag = capture
        if t-stamp>.16 or state['epoch']!=self.epoch or stamp!=state['t']:
            return False
        change = self.shift-shift
        p, v, yaw, lastTag = self.pos, self.vel, self.yaw, self.lastTag
        origin = pose[:3]+change[:3]
        self.pos, self.vel = origin.copy(), vel.copy()
        self.yaw, self.lastTag = wrap(pose[3]+change[3]), tag
        if state['fresh'] and self.prev is not None and stamp>self.prev[0]:
            inc = radiansPose(state)[:3]-self.prev[1][:3]
            rot = Rotation.from_euler('z',self.ref[3]-self.local[3])
            self.diff = float(np.linalg.norm(rot.apply(inc)/(stamp-self.prev[0])-vel))
        self.processVio(stamp,state)
        self.pos, self.vel = p+(self.pos-origin), v+(self.vel-vel)
        self.yaw, self.lastTag = yaw, lastTag
        return True


def search(edges, gray, prior):
    if hasattr(edges, 'forImage'):
        edges = edges.forImage(gray)
    result = relock(edges,gray,prior)
    if result['ok'] and competingYaw(edges,gray,result['pose']):
        result.update(ok=False, reason='ambiguous')
    return result


def retryVelocity(t, nav, mission):
    # 每次注入最多两次补救。已看到 Tag、缺少独立约束或仍有可信更新时不重启。
    # 横穿任务末点减速时还有平移视差，等转头再启动会错过这段基线。
    early = (mission.stage=='out' and getattr(mission,'overlap',False)
             and mission.index==len(mission.points)-1 and mission.restored is not None
             and mission.rtlAt is None and not mission.turning and nav.locked
             and mission.egoRef is None and mission.bypass is None and not mission.tofBrake
             and np.linalg.norm(mission.goal-nav.pos[:2])<.50
             and .20<=np.linalg.norm(nav.vel[:2])<=1.)
    if ((not early and mission.stage not in ('probe','home','back_entry')) or mission.resetAt is None
            or not mission.crossChecked or nav.epoch>=3 or t-nav.lastTag<.50
            or t-mission.resetAt<1.65 or t-nav.lastCoupled<.65
            or t-nav.lastFlow>.08 or t-nav.lastAlt>.08 or t-nav.lastFix>.21):
        return None
    if mission.stage=='probe' and (t-mission.since>8.5 or mission.confirm<3):
        return None
    vz = slope(nav.altitudes,t)
    if vz is None or abs(vz)>.20 or np.linalg.norm(nav.vel)>1.4:
        return None
    velocity = nav.vel.copy()
    velocity[2] = vz
    return velocity


def retrySeed(t, nav, mission, attitude, velocity):
    locked = nav.locked
    nav.reset()
    nav.locked = locked
    nav.epoch += 1
    mission.resetAt = t
    mission.status.append([t,'retry_epoch',str(nav.epoch)])
    if mission.stage=='probe':
        # 首次启动的基线已用尽，沿原探测段反向移动，不向地图写入 VIO 位姿。
        mission.goal = mission.probe.copy()
        mission.confirm = 0
    return Rotation.from_euler('z',nav.yawOffset).as_matrix() @ attitude, velocity


def rangeGeometry(airframe, obs, attitude):
    """用估计姿态将斜距换算到光流镜头、质心和机脚，各自以水平地面为参考。"""
    distance = obs['distance']
    up = attitude[2]
    if airframe.name == '340g' or not np.isfinite(distance):
        return distance * up[2], distance
    lever = airframe.sensors['range']
    height = distance*up[2] - up@lever
    if obs['velocity_flu'] is not None:
        flow_depth = (height + up@airframe.sensors['flow']) / up[2] if up[2]>.65 else np.nan
        if .08 < flow_depth < 8.:
            obs['velocity_flu'] = downward.measureVelocity(obs['flow'], obs['gyro'], flow_depth, airframe.sensors['flow'])
        else:
            obs['velocity_flu'], obs['quality'] = None, 0
    # Mission 的 55 mm 接地判据是旧测距镜头到停机板的距离，按相同的 SIH 触地平面净空换算。
    return height, height + airframe.foot_z - airframe.clearance + 0.0023983


BRIDGING = ('brake','settle','probe')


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

    def refineHeading(self,t,nav):
        # 盲解通过后若当前方向一直缺少两类边缘，换角度复核，保持同一局部悬停点。
        dt = np.clip(t-self.refineAt,0.,.06)
        self.refineAt = t
        if (t-nav.lastAlt>.12 or t-nav.lastFlow>.12 or np.linalg.norm(nav.vel)>.20):
            self.viewSince = t
            return
        if abs(wrap(nav.yaw-self.scanYaw-self.sweep))>.09:
            self.viewSince = t
        elif self.confirm<3 and t-self.viewSince>(.68 if self.confirm else .51):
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
        elif t-self.fault>13.:
            self.change(t,'abort','relock_timeout')
        elif self.stage=='settle':
            if self.crossChecked and getattr(self,'activeHeading',None) is not None:
                self.refineHeading(t,nav)
            if np.linalg.norm(nav.vel[:2])>.13 or abs(nav.vel[2])>.10:
                self.quietSince = None
            elif self.quietSince is None:
                self.quietSince = t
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
        vel = nav.vel[:2]
        # 自定义航线最后一段位置收敛，保留速度反馈、限速和制动优先级。
        gain = (1.78 if getattr(self,'customBoxes',False) and stage=='out'
                and self.speed>1.8 and getattr(self,'bypass',None) is None else 1.57)
        desired = limit(gain*(target-nav.pos[:2]-.19*vel),cap)
        highSpeed = self.speed>1.8 and stage in ('out','brake')
        # 高速段先按最近一次有效里程计的年龄制动，状态机仍按 250 ms 确认断流。
        slowAided = (getattr(self,'moving',False) and self.restored is not None and
                     np.linalg.norm(target-nav.pos[:2])<.55 and np.linalg.norm(vel)<.45 and
                     t-nav.lastFlow<.12 and t-nav.lastAlt<.12 and t-nav.lastFix<.25)
        if highSpeed and stage=='out' and getattr(self,'departProbe',False):
            slowAided = True
        if slowAided:
            desired = limit(desired,.32)
        if highSpeed and stage=='out' and getattr(self,'shortBridge',False):
            # 仅沿重定位后剩余的短直线低速取视差。避障制动的优先级更高。
            desired = limit(desired,.60)
            slowAided = True
        braking = stage=='brake' or (highSpeed and not slowAided and t-nav.lastVio>.125) or getattr(self, 'tofBrake', False)
        if braking:
            desired = np.zeros(2)
        accelerationLimit = (5.2 if braking else 4.20) if highSpeed else 2.65
        if highSpeed and not braking:
            if self.speed > 3.:
                # 超过 3 m/s 的东线仿真保留制动限幅，放宽加速段的阻力补偿。
                accelerationLimit = min(5.2, 4.45 + 1.2*(self.speed-3.),
                                        3.37 + 1.27*(self.speed-3.) + max(0.,2.8-np.linalg.norm(vel)))
            else:
                accelerationLimit = min(accelerationLimit,3.37+max(0.,2.80-np.linalg.norm(vel)))
        if highSpeed and not braking and getattr(self, 'speedGuard', None) is not None:
            # 限制前冲俯角，在 53° 垂直视场里保留水平航路。
            accelerationLimit = min(accelerationLimit, 3.45)
        accel = limit(1.20*desired+2.40*(desired-vel),accelerationLimit)
        # 末段样条的终速为零，机体仍可能越过板心。标签锁住后由位置环收尾。
        if not braking and getattr(self,'egoRef',None) is not None and not getattr(self,'dockCapture',False):
            p,v,a = self.egoRef
            # 175 g 机型从姿态指令到倾角响应约 0.2 s。误差与样条在同一时刻比较。
            delay = .22
            nowAccel = 9.81*up[:2]-1.2*vel
            predicted = nav.pos[:2]+delay*(vel+.5*delay*nowAccel)
            dv = v-vel-delay*nowAccel
            accel = limit(.94*a+1.2*v+4.1*(p-predicted)+2.15*dv,3.55)
        if stage=='settle' and not getattr(self,'moving',False):
            if self.speed>1.8:
                self.hoverAccel += .35*(limit(accel,.85)-self.hoverAccel)
            else:
                self.hoverAccel += .20*(limit(accel,.40)-self.hoverAccel)
            accel = self.hoverAccel
        if stage=='descend':
            clearance = nav.pos[2]-self.dockZ
            if not braking:
                accel += self.centerCorrection(t,nav,clearance)
            accel *= np.clip((clearance-.08)/.10,0.,1.)
        # set_attitude_target 用同一个四元数传倾角和航向，转弯时按指令航向分解加速度。
        turn = getattr(self,'coldRoute',False) or (stage in BRIDGING and getattr(self,'activeHeading',None) is not None)
        enuYaw = heading if turn or getattr(self,'moving',False) or getattr(self,'egoRef',None) is not None else nav.yaw
        fwd,left = Rotation.from_euler('z',-enuYaw).apply(np.r_[accel,0.])[:2]
        fast = getattr(self,'moving',False) or getattr(self,'coldRoute',False)
        descent = .34 if fast and nav.pos[2]-self.dockZ>.18 else .235
        vz = np.clip((self.targetZ-nav.pos[2])*1.90,-descent,.45)
        az = 3.7*(vz-nav.vel[2])
        thrust = np.clip(np.hypot(9.80665+az,np.linalg.norm(accel))/20.,.36,.62)
        if ((self.speed>1.8 and stage in ('out','brake','settle')) or
                (stage in ('out','home') and getattr(self,'moving',False)) or
                getattr(self,'egoRef',None) is not None):
            # 大倾角时桨盘阻力带有竖直分量，按最近的估计姿态补偿。
            force = (9.80665+az+1.20*nav.vel[2])/max(.75,up[2])-1.20*(up@nav.vel)
            thrust = np.clip(force/20.,.36,.62)
            pitch = np.arctan2(fwd,9.80665+az)
            roll = np.arctan2(-left,np.hypot(9.80665+az,fwd))
            return roll,pitch,heading,thrust
        return -left/9.81,fwd/9.81,heading,thrust


def seedAfterLoss(t, mission, nav, attitude):
    if (mission.stage not in ('settle','probe') or t-nav.lastFlow>.08
            or t-nav.lastAlt>.08 or np.linalg.norm(nav.vel)>.22):
        return None
    vz = slope(nav.altitudes,t)
    if vz is None or abs(vz)>.16:
        return None
    mission.resetAt = t
    mission.status.append([t,'new_epoch',''])
    nav.epoch += 1
    velocity = nav.vel.copy()
    velocity[2] = vz
    return Rotation.from_euler('z',nav.yawOffset).as_matrix() @ attitude, velocity


class MovingMap:
    def __init__(self, pool, edges, events):
        self.pool, self.edges, self.events = pool,edges,events
        self.job = None
        self.firstYaw = None
        self.matched = False
        self.begin = -10.
        self.narrowNext = False


    movingCandidate = False
    firstCorrection = None
    consistentViews = False

    deckPrior = None
    deckStamp = -100.

    def legFix(self, gray, prior, wide):
        from rmuc2027_deck_anchor import estimateDeck
        fix = self.edges.register(gray,prior,wide,rangeAided=True)
        return fix,estimateDeck(gray,prior)

    @staticmethod
    def edgeDelta(fix, sinceExposure, flowAided):
        mixed = min(fix.markings,fix.structure)>=45 and fix.residual<.80
        delta = fix.update-sinceExposure
        delta[3] = wrap(delta[3])
        delta *= .46 if mixed else .21
        delta[:2] = limit(delta[:2],.025 if mixed else .014)
        if flowAided:
            # 转弯时相邻帧可能反复配到同一条错误边缘。仅衰减平移，保留航向校正。
            weight = np.clip((fix.residual-.60)/.12,0.,1.)
            delta[:2] *= 1.-.92*weight
        return delta

    def deckDelta(self, stamp, match, shift, current):
        # 在同一个里程计坐标系比较连续两帧，不重复加上已提交的位移。
        if match is None or not np.isfinite(match[0]).all() or not .67<=match[1]<=1.:
            self.deckPrior = None
            return None
        candidate = shift[:2]+match[0]
        previous = self.deckPrior
        self.deckPrior = stamp,candidate
        if previous is None or not 0<stamp-previous[0]<=.34:
            return None
        if np.linalg.norm(candidate-previous[1])>.075:
            return None
        residual = (.72*candidate+.28*previous[1])-current[:2]
        if np.linalg.norm(residual)>.39:
            return None
        self.deckStamp = stamp
        if np.linalg.norm(residual)<.04:
            return None
        return np.r_[limit(.68*residual,.072),0.,0.]

    def confirmationDelta(self, update, sinceExposure):
        # 局部配准的先验来自曝光时刻。扣掉等待图像和计算期间已生效的地图修正。
        residual = update-sinceExposure
        residual[3] = wrap(residual[3])
        # 两次全局搜索一致时，同一视角连续五帧合用一次局部修正的权重。
        return residual*(.12 if self.consistentViews else .60)

    def scanDirection(self, mission, prior, *, colors=None):
        # 仅用制动目标与地图估算水平视场内两类边缘的数量。遮挡和实际匹配仍由检索验证。
        from rmuc2027_edge_fit import project
        pose = np.array([*mission.hold, prior[2], mission.scanYaw, 0., 0.])
        support = []
        for sign in (1., -1.):
            pose[3] = mission.scanYaw + sign*abs(mission.sweep)
            uv, _, _, z, length = project(self.edges.world, self.edges.direction, pose)
            inside = ((z > .45) & (z < 14.9) & (length > 12) &
                      ((uv > 3) & (uv < [636, 476])).all(axis=1))
            marks = np.count_nonzero(self.edges.kind[self.edges.ids[inside]])
            total = min(marks, int(inside.sum())-marks)
            if colors is not None:
                # 盲解需用红蓝标线排除中心对称解。没有足够彩色标线的视角降权。
                colored = np.count_nonzero(inside & ((colors==1) | (colors==2)))
                total = min(total, 12*colored)
            support.append(total)
        if getattr(mission,'customBoxes',False) and max(support)<400:
            # 靠近边界时 45° 的第二视角可能仍只有墙。向场内扫，留足独立标线。
            mission.extraSweep = 2.45
        return -1. if support[1] > support[0] else 1.

    def send(self, t, capture, gray, mission, nav):
        stamp,prior,_,shift,_ = capture
        if self.job or not 0<=t-stamp<=.16:
            return
        check = mission.stage in BRIDGING
        active = mission.stage in ('takeoff','entry','out','back_entry','home')
        if active and mission.fault is not None and mission.restored is None:
            return
        if not check and not active:
            return
        second = (check and self.matched
                  and not mission.crossChecked and abs(wrap(prior[3]-self.firstYaw))>=.44)
        if (second and getattr(mission,'customBoxes',False) and mission.extraSweep>1.8
                and abs(wrap(prior[3]-mission.scanYaw-mission.sweep))>.32):
            return
        if check and mission.scanRetry is not None and abs(wrap(prior[3]-mission.scanYaw-mission.sweep))>.10:
            return
        full = check and (not self.matched or second)
        if check and (stamp<mission.scanAt or t-nav.lastAlt>.12 or t-nav.lastFlow>.12):
            return
        wide = check or (mission.stage=='home' and t-nav.lastFix>.70
                         and t-nav.lastTag>.25 and np.linalg.norm(nav.vel[:2])<.8)
        # 宽配准超时后只缩小下一帧搜索半径。两次独立盲解必须与相对运动一致。
        if (self.narrowNext and check and not full and getattr(mission,'coldStart',False)
                and mission.crossChecked and self.consistentViews):
            wide = False
        self.narrowNext = False
        if not check and stamp-self.begin<.16:
            return
        self.begin = stamp
        if full:
            if mission.firstFrame is None:
                mission.firstFrame = stamp
                if hasattr(mission, 'plan'):
                    mission.scanSign = self.scanDirection(mission, prior)
                    mission.status.append([t,'scan_deg',round(float(np.degrees(mission.sweep)), 1)])
                mission.status.append([t,'search_sent',str(stamp)])
            future = self.pool.submit(search,self.edges,gray,prior)
        else:
            if (not check and getattr(mission,'customBoxes',False)
                    and mission.stage in ('out','back_entry','home') and nav.locked
                    and t-nav.lastAlt<.12 and t-nav.lastFlow<.12 and t-nav.lastTag>.20):
                future = self.pool.submit(self.legFix,gray,prior,wide)
            else:
                future = self.pool.submit(self.edges.register,gray,prior,wide,rangeAided=t-nav.lastAlt<.12)
        self.job = future,capture,full,second,wide,check

    def poll(self, t, mission, nav):
        if self.job is None or not self.job[0].done():
            return
        future,capture,full,second,wide,check = self.job
        self.job = None
        stamp,prior,_,shift,_ = capture
        age = t-stamp
        result = future.result()
        if (not 0<=age<=(1.85 if full else .24) or (check and mission.stage not in BRIDGING)
                or mission.stage in ('align','descend','touch','cut','complete','abort')
                or (mission.fault is not None and stamp<=mission.fault)
                or (check and (t-nav.lastFlow>.16 or t-nav.lastAlt>.16))):
            self.narrowNext = bool(check and wide and not full and age>.24
                                   and getattr(mission,'coldStart',False))
            self.events.append(dict(t=t,stamp=stamp,stage='late',reason='expired'))
            return
        before = nav.pos[:2].copy()
        if full:
            self.events.append(dict(t=t,stamp=stamp,stage='search',reason=result['reason'],
                               second=second, support=int(result['support']),residual=result['residual']))
            mission.confirm = 0
            if not result['ok'] and result['reason']=='ambiguous':
                # 首次候选有歧义时也要离开重复视角。若还在转向，先用剩余的视差。
                if second or abs(wrap(prior[3]-mission.scanYaw-mission.sweep))<.16:
                    mission.retryScan(t)
            if result['ok']:
                # 将采集帧的残差叠加到当前推算位置，不覆盖刹车期间的位移。
                delta = result['pose'][:4]-prior[:4]-(nav.shift-shift)
                delta[3] = wrap(delta[3])
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                # 刹车时的首解只确定视角。第二次全局检索仍从光流推算的位置出发。
                if not self.matched:
                    self.movingCandidate = (hasattr(mission,'plan') or getattr(mission,'moving',False)
                                            or mission.stop is None or stamp<mission.stop)
                    self.events[-1]['proposal_only'] = self.movingCandidate
                self.events[-1]['innovation'] = delta.tolist()
                if second and self.movingCandidate and np.linalg.norm(delta[:2]) > .18:
                    self.events[-1]['reason'] = 'flow_disagreement'
                    return
                if not self.matched and self.movingCandidate:
                    self.firstCorrection = delta.copy()
                if second and self.firstCorrection is not None:
                    difference = delta-self.firstCorrection
                    self.consistentViews = bool(np.linalg.norm(difference[:2])<.06 and abs(wrap(difference[3]))<.02)
                    self.events[-1]['consistent_views'] = self.consistentViews
                if second or not self.movingCandidate:
                    nav.applyDelta(delta)
                if not self.matched:
                    self.firstYaw = wrap(result['pose'][3])
                    mission.status.append([t,'first_view',str(stamp)])
                    # 首个解若出现在转弯中段，继续转动以保留第二个独立视角。
                    mission.extraSweep = max(mission.extraSweep, min(2.23, mission.scanSign*wrap(self.firstYaw-mission.scanYaw)+.63))
                self.matched = True
                if second:
                    mission.crossChecked=True
                    mission.status.append([t,'second_view',str(stamp)])
        else:
            anchored = isinstance(result,tuple)
            fix,board = result if anchored else (result,None)
            nav.fix = fix
            valid = validFix(fix)
            correction = None
            if anchored and nav.locked and t-nav.lastAlt<.12 and t-nav.lastFlow<.12 and t-nav.lastTag>.20:
                correction = self.deckDelta(stamp,board,shift,nav.shift)
            if anchored and (t-nav.lastTag<=.20 or (stamp-self.deckStamp<.30 and correction is None)):
                valid = False
            # 靠近机库时，拒绝只有单类边缘支持的修正。
            if check and mission.crossChecked and getattr(mission,'customBoxes',False):
                valid = (valid and min(fix.markings,fix.structure)>=45 and fix.residual<.78
                         and np.linalg.norm(fix.update[:2])<.09 and abs(fix.update[3])<.012)
            if (check and not mission.crossChecked) or mission.stage=='home':
                valid = valid and relockEvidence(fix)
            if check and self.movingCandidate and not mission.crossChecked:
                valid = False
            confirming = check and mission.crossChecked and self.movingCandidate
            if confirming and mission.stage=='settle' and getattr(mission,'activeHeading',None) is not None:
                # 几何退化时不能反复把同一视角的偏差积分进光流坐标。
                valid = (valid and relockEvidence(fix) and stamp>=mission.scanAt
                         and abs(wrap(prior[3]-mission.scanYaw-mission.sweep))<.09)
            if correction is not None:
                valid = True
                delta = correction
            elif valid:
                if confirming:
                    delta = self.confirmationDelta(fix.update,nav.shift-shift)
                elif anchored:
                    flowAided = nav.locked and t-nav.lastFlow<.12 and t-nav.lastAlt<.12
                    delta = self.edgeDelta(fix,nav.shift-shift,flowAided)
                else:
                    delta = fix.update*(.60 if wide else .46)
            if valid:
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                nav.applyDelta(delta)
                nav.lastFix = stamp
                nav.goodFix += 1
            if check:
                ok = self.matched and valid and relockEvidence(fix)
                mission.confirm = mission.confirm+1 if ok else 0
                if mission.crossChecked and mission.confirm==3 and mission.mapReadyAt is None:
                    mission.mapReadyAt = t
                    mission.status.append([t,'map_ready',''])
            self.events.append(dict(t=t,stamp=stamp,stage=mission.stage,reason=fix.reason,
                              valid=bool(valid),n=int(fix.count),marks=int(fix.markings),
                              source='front_deck' if correction is not None else 'edges',
                              deck_score=None if board is None else float(board[1]),
                              deck_xy=None if board is None else board[0].tolist(),
                              rms=float(fix.residual),sigma=float(fix.sigma),
                              applied=delta.tolist() if valid else None,
                              delta=None if fix.update is None else fix.update.tolist()))
        if check:
            mission.goal += nav.pos[:2]-before
