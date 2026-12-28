"""27UC 光流、测距与 VIO 融合，航线状态和返航控制。"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from perception.rmuc2027_downward import RANGE, CENTER
from mission.rmuc2027_flight_samples import HOME, ENTRY, BRAKE_POINTS
from dataclasses import dataclass

# 兼容旧 A4 板回放。航点任务显式提供机位和安装参数。
DOCK = np.array([*HOME[:2], HOME[2]-.30])
YAW0 = np.deg2rad(HOME[3])
from navigation.rmuc2027_track import radiansPose, validFix, wrap


from control.rmuc2027_flight_core import limit


def angles(matrix):
    return Rotation.from_matrix(matrix).as_euler('ZYX')


@dataclass(frozen=True)
class DockAnchor:
    """测绘的板中心、板前向和飞机在板上的机体原点。ENU，米、弧度。"""
    center: tuple
    yaw: float
    dock: tuple
    rangeOffset: tuple

    def __post_init__(self):
        for key in ('center','dock','rangeOffset'):
            v = np.asarray(getattr(self,key),dtype=float)
            if v.shape != (3,) or not np.isfinite(v).all():
                raise ValueError(key)
            object.__setattr__(self,key,tuple(v))
        if not np.isfinite(self.yaw) or self.dock[2] < self.center[2]:
            raise ValueError('invalid dock pose')


class Navigator:
    """No access to SIH position, ground truth attitude or reference velocity."""
    def __init__(self, terrain, edges, *, anchor=None):
        self.anchor = anchor or DockAnchor(CENTER,YAW0,DOCK,RANGE)
        self.terrain = terrain
        self.edges = edges
        self.pos = np.array(self.anchor.dock)
        self.vel = np.zeros(3)
        self.yawOffset = 0.
        self.lastDown = None
        self.verifiedPoseAt = -100.
        self.lastAlt = self.lastFlow = self.lastTag = self.lastVio = self.lastFix = -100.
        self.local = self.ref = self.prev = None
        self.tag = None
        self.lowPassage = False
        self.slopeCheck = self.shortBridge = self.surveyHover = False
        self.flowRejectedAt = -100.
        self.slopeStamp = self.flatStamp = -100.
        self.flatUpdates = 0
        self.terrace = deque(maxlen=3)
        self.slopeUpdates = self.scaledTracks = 0
        self.edgeTime = -100.
        self.edgeUpdates = 0
        self.returnVio = self.recoveredVio = False
        self.flowHistory = deque(maxlen=20)
        self.motionWindow = deque(maxlen=20)
        self.rangeBridge = self.tagProbe = False
        self.tagVelocityUpdates = 0
        self.coupled = self.streak = self.updates = 0
        self.ready = self.vioReady = False
        self.accepted = 0
        self.lastCoupled = -100.
        self.goodFlow = self.goodFix = self.goodVio = self.goodTag = 0
        self.yaw = self.anchor.yaw
        self.fix = None
        self.locked = True

    def processDown(self, t, sample, attitude, accel, ground=False, *, relativeFloor=None):
        self.tag = None
        self.yaw = wrap(angles(attitude)[0]+self.yawOffset)
        frame = Rotation.from_euler('z', self.yawOffset).as_matrix() @ attitude
        if (not self.rangeBridge or ground or self.lastDown is None
                or not 0<t-self.lastDown<=.08 or not np.isfinite(sample['distance'])):
            self.terrace.clear()
        if self.lastDown is None or ground:
            self.slopeStamp = self.flatStamp = self.edgeTime = -100.
            self.pos[:] = self.anchor.dock
            self.vel[:] = 0
            self.lastDown = t
            return
        dt = t-self.lastDown
        self.lastDown = t
        a = frame @ accel - [0,0,9.80665]
        self.pos += self.vel*dt + .5*a*dt*dt
        self.vel += dt*limit(a, 6.)
        motion = sample['velocity_flu']
        if motion is not None and sample['quality'] >= 55 and np.isfinite(motion).all():
            if self.slopeCheck and len(sample.get('lk_inliers',()))>=8 and t-self.lastAlt<.20:
                depth = self.terrain.trackDepth(self.pos,frame,sample['lk_inliers'],sample['distance'])
                if depth is not None:
                    from perception.rmuc2027_downward import measureVelocity
                    candidate = measureVelocity(sample['flow'],sample['gyro'],depth,getattr(self.terrain,'flowOffset',None))
                    predicted = (frame.T@self.vel)[:2]
                    if np.linalg.norm(candidate-predicted)<np.linalg.norm(motion-predicted)+.08:
                        motion = candidate
                        self.scaledTracks += 1
            # Optical axis does not measure body z velocity.
            vz = (self.vel[2]-frame[2,:2]@motion)/max(.65,frame[2,2])
            xy = (frame @ np.r_[motion,vz])[:2]
            innovation = np.linalg.norm(xy-self.vel[:2])
            isolated = (self.surveyHover and self.locked and self.vioReady and t-self.lastCoupled<.13
                        and t-self.lastAlt<.08 and t-self.lastFix<.35 and t-self.lastFlow<.055
                        and np.linalg.norm(self.vel[:2])<.10 and np.linalg.norm(a[:2])<1.5
                        and innovation>.26 and t-self.flowRejectedAt>.08)
            if isolated:
                # 静止时先等下一帧。保留原始 LK 数据，不更新 lastFlow。
                self.flowRejectedAt = t
            elif innovation < 1.25:
                dv = xy-self.vel[:2]
                # 进近板沿时，单点斜距会切到板面，光流特征可能还在远处。
                gain = (min(sample['quality']/180.,1.) if self.returnVio and t-self.lastTag<.25 else 1.)
                self.vel[:2] += .47*gain*dv
                self.pos[:2] += .45*gain*dt*dv
                self.lastFlow = t
                self.flowHistory.append((t,sample['quality']))
                self.goodFlow += 1
        distance = sample['distance']
        if not np.isfinite(distance):
            self.slopeStamp = self.flatStamp = self.edgeTime = -100.
        else:
            floor = self.terrain.ground(self.pos, frame) if relativeFloor is None else relativeFloor
            # 只在常规高度更新中断且水平定位仍有效时，连续两帧核验边缘回波。
            if (self.lowPassage and not np.isfinite(floor) and .09 < t-self.lastAlt < .65
                    and t-self.lastFlow < .12 and t-max(self.lastCoupled,self.lastFix,self.lastTag) < .20):
                edge = self.terrain.ground(self.pos,frame,edge_range=distance)
                if np.isfinite(edge):
                    if 0 < t-self.edgeTime <= .09:
                        floor = edge
                        self.edgeUpdates += 1
                    self.edgeTime = t
                else:
                    self.edgeTime = -100.
            else:
                self.edgeTime = -100.
            z = floor + distance*frame[2,2] - (frame@self.anchor.rangeOffset)[2]
            residual = z-self.pos[2]
            ambiguous = self.slopeCheck and (not np.isfinite(z) or abs(residual)>=.045)
            # 跨面时的斜距跳变不直接修正垂速。离开台阶后用连续同平面回波重获高度。
            if self.rangeBridge and not self.terrain.uniformFloor(self.pos,frame,floor):
                # 跨斜面时即使单帧误差很小，连续写入也会造成虚假垂速。
                ambiguous = True
                self.flatStamp = -100.
            elif (self.slopeCheck and .02<=abs(residual)<.18 and t-self.lastAlt<.65
                    and t-self.lastFlow<.12 and t-max(self.lastCoupled,self.lastFix,self.lastTag,self.verifiedPoseAt)<.28):
                if not self.terrain.uniformFloor(self.pos,frame,floor):
                    ambiguous = True
                    self.flatStamp = -100.
                elif ambiguous:
                    if (0<t-self.flatStamp<=.08 and abs(self.flatFloor-floor)<.018
                            and abs(self.flatResidual-residual)<.025):
                        ambiguous = False
                        self.flatUpdates += 1
                    self.flatStamp,self.flatFloor,self.flatResidual = t,floor,residual
                else:
                    self.flatStamp = -100.
            else:
                self.flatStamp = -100.
            steep = (ambiguous and t-self.lastAlt < .65
                     and t-self.lastFlow < .12 and (self.shortBridge or self.rangeBridge
                     or t-max(self.lastCoupled,self.lastFix,self.lastTag)<.28))
            residual = (self.terrain.terraceResidual(self.pos,frame,distance)
                        if steep and self.rangeBridge else None)
            if residual is None:
                self.terrace.clear()
            else:
                self.terrace.append(residual)
                if len(self.terrace)==3 and np.ptp(self.terrace)<.018:
                    # 只校正高度，跨台阶的距离差不能当成垂速。
                    self.pos[2] += np.clip(.25*residual,-.012,.012)
                    self.lastAlt = t
                    self.flatUpdates += 1
            if steep:
                match = self.terrain.slopeMatch(self.pos,frame,distance)
                if match is not None:
                    if 0 < t-self.slopeStamp <= .09 and np.linalg.norm(match-self.slopePrior)<.08:
                        correction = np.clip(.30*match[:2],-.018,.018)
                        # 断流期间只核对邻域是否存在相容回波，不能改写双视角搜索先验。
                        if not self.rangeBridge:
                            self.applyDelta(np.r_[correction,0.,0.])
                        # 斜距只验证当前高度与邻域相容。坡上的水平误差不能反复注入垂速。
                        self.lastAlt = t
                        self.slopeUpdates += 1
                    self.slopePrior,self.slopeStamp = match,t
                else:
                    self.slopeStamp = -100.
            else:
                self.slopeStamp = -100.
            if not ambiguous and np.isfinite(z) and abs(z-self.pos[2]) < .20:
                self.vel[2] += np.clip(2.4*(z-self.pos[2]), -.09, .09)
                self.pos[2] += .42*(z-self.pos[2])
                self.lastAlt = t
        if relativeFloor is None and sample['tag'] is not None:
            position = self.anchor.center - frame@sample['tag']
            if np.linalg.norm(position[:2]-self.pos[:2]) < .35:
                innovation = position-self.pos
                self.vel[:2] += limit(1.7*innovation[:2],.095)
                self.pos[:2] += .55*innovation[:2]
                if t-self.lastAlt>.09 and abs(innovation[2])<.50:
                    self.pos[2]+=.24*innovation[2]
                    self.vel[2]+=np.clip(1.1*innovation[2],-.12,.12)
                self.tag = position
                self.goodTag += 1
                self.lastTag = t

    def reset(self):
        self.verifiedPoseAt = -100.
        self.slopeStamp = self.flatStamp = -100.
        self.motionWindow.clear()
        self.terrace.clear()
        self.locked = False
        self.streak = self.updates = 0
        self.ready = self.vioReady = False
        self.lastCoupled = -100.
        self.local = self.ref = self.prev = None
        self.lastVio = -100.

    def pose(self, attitude):
        a = angles(attitude)
        a[0] = wrap(a[0]+self.yawOffset)
        return np.r_[self.pos,a]

    def processVio(self, t, state):
        self.ready = bool(state['current'] and state['initialized'] and
                          (state['zupt'] or np.linalg.norm([state['vx'],state['vy'],state['vz']])<.16))
        before=self.coupled
        self.integrate(t,state)
        if state['updates']>self.updates:
            self.updates=state['updates']
            if self.coupled>before:
                self.streak+=1
                self.accepted+=1
            else:
                self.streak=0
        if not state['fresh'] or t-self.lastCoupled>.25:
            self.streak=0
        self.vioReady=self.streak>=3

    def flowWeight(self,t):
        # 前视结果异步返回，权重只用曝光前已通过检查的光流。
        for stamp,quality in reversed(self.flowHistory):
            if stamp <= t:
                return min(quality/230.,1.) if t-stamp<=.08 else 0.
        return 0.

    def returnMotionError(self, rot, fallback):
        # MSCKF 修正一步可达数厘米。跨 120–180 ms 比较相同区间的位移，
        # 导航侧按各曝光时刻的速度积分，排除标签和地图对绝对位置的跳变。
        samples = self.motionWindow
        t,local,_,_ = samples[-1]
        span = 0.
        integral = np.zeros(3)
        for i in range(len(samples)-2,-1,-1):
            stamp,origin,velocity,fresh = samples[i]
            dt = samples[i+1][0]-stamp
            integral += .5*dt*(velocity+samples[i+1][2])
            if fresh and t-stamp >= .12-1.e-9:
                span = t-stamp
                error = rot.apply(local-origin)-integral
        return np.linalg.norm(error)/span if span else fallback

    def integrate(self, t, state):
        if not state['current'] or not state['initialized'] or state['x'] is None:
            return
        local = radiansPose(state)
        if self.local is None:
            self.local = local
            self.ref = np.r_[self.pos,self.yaw]
        window = self.motionWindow
        if self.returnVio or self.tagProbe:
            if window and t <= window[-1][0]:
                window.clear()
            while window and t-window[0][0] > .18+1.e-9:
                window.popleft()
            window.append((t,local[:3],self.vel.copy(),state['fresh']))
        else:
            window.clear()
        if not state['fresh']:
            return
        self.lastVio = t
        self.goodVio += 1
        rot = Rotation.from_euler('z', self.ref[3]-self.local[3])
        if self.prev is not None and 0 < t-self.prev[0] <= .23:
            inc = rot.apply(local[:3]-self.prev[1][:3])
            motion = inc / (t-self.prev[0])
            prediction = self.prev[2] + inc
            motionError = np.linalg.norm(motion-self.vel)
            tagged = t-self.lastTag<.25
            # 返航时用光流作独立速度参考。单帧位移跳变只允许融合速度，
            # 且跨帧位移、同戳速度和位置预测必须同时通过。
            useFlow = (self.returnVio and self.recoveredVio and self.locked and
                       not tagged and self.flowWeight(t)>0.)
            velocityOnly = useFlow and motionError >= .38
            tagVelocity = (self.returnVio and self.locked) or (
                self.tagProbe and t-self.lastFix<.21 and t-self.lastFlow<.12 and t-self.lastAlt<.12)
            if (tagVelocity and tagged) or useFlow:
                motionError = self.returnMotionError(rot, motionError)
            if np.linalg.norm(prediction-self.pos) < .12 and motionError < .38:
                if t-self.lastTag<.25:
                    # 标签锚定位置。返航时用前视独立的速度观测阻尼，不向板心写入视觉位移。
                    if tagVelocity and state['updates']>self.updates:
                        velocity = rot.apply([state['vx'],state['vy'],state['vz']])
                        if np.linalg.norm(velocity-self.vel) < .38:
                            self.vel[:2] += .10*(velocity[:2]-self.vel[:2])
                            self.tagVelocityUpdates += 1
                            self.coupled += 1
                            self.lastCoupled = t
                else:
                    alpha = .28 if self.locked else .12
                    beta = .3*alpha
                    if self.recoveredVio and self.locked:
                        # 无地图约束时，连续叠加单目尺度误差会拉偏位置。
                        # LK 质量高时以光流积分为主，仍使用 VIO 估计速度校正漂移。
                        flow = self.flowWeight(t)
                        velocity = rot.apply([state['vx'],state['vy'],state['vz']])
                        error = np.linalg.norm(velocity-self.vel)
                        if not error < .38 or state['updates']<=self.updates:
                            self.prev = (t,local,self.pos.copy())
                            return
                        consistency = 1./(1.+(error/.15)**2)
                        alpha *= 0. if velocityOnly else 1.-flow*(1.-.14*consistency)
                        beta *= 1.-flow*(1.-.75*consistency)
                        motion = velocity
                    if self.slopeCheck and self.locked and abs(t-self.slopeStamp)<.40 and state['updates']>self.updates:
                        # 使用曝光时刻的垂速差。高度仍需测距更新，VIO 不刷新 lastAlt。
                        dvz = state['vz']-self.vel[2]
                        if abs(dvz)<.30:
                            self.vel[2] += .25*dvz
                    self.coupled += 1
                    self.lastCoupled = t
                    self.pos[:2] += alpha*(prediction[:2]-self.pos[:2])
                    self.vel[:2] += beta*(motion[:2]-self.vel[:2])
        self.prev = (t,local,self.pos.copy())

    def align(self, t, img, attitude, wide=False):
        prior = self.pose(attitude)
        fix = self.edges.register(img,prior,wide)
        self.fix = fix
        if not validFix(fix):
            return False
        gain = .60 if wide else .46
        delta = fix.update*gain
        self.applyDelta(delta)
        self.lastFix = t
        self.goodFix += 1
        return True

    def applyDelta(self, delta):
        self.pos += delta[:3]
        self.yawOffset += delta[3]
        self.yaw = wrap(self.yaw+delta[3])
        if self.prev is not None:
            self.prev = self.prev[0], self.prev[1], self.prev[2]+delta[:3]
            self.ref[3] += delta[3]


class Mission:
    def __init__(self, route, speed, trigger, outage, *, anchor=None):
        self.homeYaw = anchor.yaw if anchor else YAW0
        dock = np.asarray(anchor.dock) if anchor else DOCK
        self.dockZ = float(dock[2])
        self.home = dock[:2].copy()
        self.stage = 'boot'
        self.started = None
        self.since = 0.
        self.route = route
        self.speed = speed
        self.trigger = trigger
        self.outage = outage
        self.cruise = self.dockZ + .58
        self.scanAt = None
        self.online = self.quiet = self.crossChecked = False
        self.quietSince = None
        self.fault = self.resetAt = self.stop = self.restored = self.tagAt = None
        self.status = []
        self.hold = self.probe = None
        self.confirm = 0
        self.recovered = False
        self.goal = self.home.copy()
        self.targetZ = self.dockZ
        self.lowAt = None
        self.aided = self.finalLeg = False
        self.approach = self.home + .55*np.array([np.cos(self.homeYaw), np.sin(self.homeYaw)])
        self.hoverAccel = np.zeros(2)
        self.reason = ''
        if route == 'waypoints':
            self.entry = self.outPoint = self.home
        else:
            self.entry = np.array(ENTRY[:2])
            self.outPoint = np.array(BRAKE_POINTS.get(route, ENTRY[:2]))

    def change(self, t, stage, reason=''):
        self.stage = stage
        self.since = t
        self.status.append([t,stage,reason])
        print(f'{t:.3f} {stage} {reason}',flush=True)
        if stage=='abort':
            self.reason=reason

    def step(self, t, nav, armed, offboard, rangeM):
        age = t-self.since
        p, v = nav.pos, nav.vel
        speed = np.linalg.norm(v[:2])
        homeDist = np.linalg.norm(p[:2]-self.home)
        if self.stage == 'boot':
            if armed and offboard:
                self.started = t
                self.change(t,'takeoff')
            return
        if self.stage == 'cut':
            if not armed:
                self.change(t,'complete')
            elif age>9.:
                self.change(t,'abort','no_auto_disarm')
            return
        if not armed or not offboard:
            self.change(t,'abort','control_lost')
            return
        if t-self.started>60:
            self.change(t,'abort','mission_timeout')
            return
        if self.stage=='takeoff':
            self.targetZ = self.cruise
            if abs(p[2]-self.cruise)<.075 and age>(1.88 if getattr(self,'moving',False) else 2.4) and t-nav.lastVio<.4:
                if not getattr(nav,'anchorReady',True):
                    if age>5.:
                        self.change(t,'abort','dock_anchor_missing')
                    return
                self.goal=self.entry
                self.change(t,'entry')
            elif age>8:
                self.change(t,'abort','initial_vio_missing')
        elif self.stage in ('entry','out'):
            start = self.home if self.stage=='entry' else self.entry
            need = self.stage=='out' or self.route=='short'
            if (self.fault is None and need and np.linalg.norm(p[:2]-start)>self.trigger
                    and speed>.45 and nav.vioReady and t-nav.lastCoupled<.15):
                self.fault=t
                self.status.append([t,'camera_off',''])
            if t-nav.lastVio>.25:
                if self.fault is None:
                    self.change(t,'abort','early_vio_loss')
                    return
                self.hold=p[:2]+.32*v[:2]
                self.goal=self.hold
                nav.reset()
                self.change(t,'brake')
            elif not need and np.linalg.norm(p[:2]-self.entry)<.14 and speed<.25:
                self.goal=self.outPoint
                self.change(t,'out')
            elif age>12:
                self.change(t,'abort','no_moving_trigger')
        elif self.stage in ('brake','settle','probe'):
            if round((t-nav.lastFlow)*1e6)>420000 or round((t-nav.lastAlt)*1e6)>650000:
                self.change(t,'abort','flow_or_range_lost')
                return
            if self.stage=='brake':
                if speed<.13 and age>.28:
                    self.stop=t
                    self.hold=p[:2].copy()
                    self.goal=self.hold
                    self.change(t,'settle')
                elif age>3.:
                    self.change(t,'abort','brake_timeout')
            elif self.stage=='settle':
                if speed>.08 or abs(v[2])>.08:
                    self.quietSince=None
                elif self.quietSince is None:
                    self.quietSince=t
                self.quiet=(age>2.25 and self.quietSince is not None and t-self.quietSince>.40)
                if not self.scanAt and age>8.:
                    self.change(t,'abort','not_stationary')
                elif ((self.aided and self.scanAt and t-self.scanAt>1.1)
                      or (self.resetAt and ((t-self.resetAt>3 and nav.ready) or t-self.resetAt>5.))):
                    self.probe=self.hold+limit(self.home-self.hold,.36)
                    self.goal=self.probe
                    self.confirm=0
                    self.change(t,'probe')
            elif self.stage=='probe':
                if (self.confirm>=3 and self.crossChecked and age>=4.9
                        and (not self.aided or (self.resetAt and t-self.resetAt>=1.6))
                        and ((nav.vioReady and t-nav.lastCoupled<=.25)
                             or (t-self.resetAt>3.2 if self.aided else age>=6.))
                        and t-nav.lastFix<.21
                        and t-nav.lastFlow<.16 and t-nav.lastAlt<.16):
                    self.recovered=nav.vioReady and t-nav.lastCoupled<=.25
                    self.status.append([t,'vio_map' if self.recovered else 'map_only',''])
                    nav.locked=True
                    self.restored=t
                    self.pivot=p[:2].copy()
                    self.goal=self.entry if self.route!='short' else self.home
                    self.change(t,'back_entry' if self.route!='short' else 'home')
                elif age>12.:
                    self.change(t,'abort','relock_timeout')
        elif self.stage in ('back_entry','home') and (
                (t-nav.lastFlow>.42 and t-nav.lastCoupled>.25 and t-nav.lastFix>.25
                 and t-nav.lastTag>.18) or (t-nav.lastAlt>.65 and t-nav.lastTag>.18)):
            self.change(t,'abort','return_aiding_lost')
        elif self.stage=='back_entry':
            if np.linalg.norm(p[:2]-self.goal)<.15 and speed<.3:
                self.goal=self.home
                self.change(t,'home')
        elif self.stage=='home':
            free = not getattr(self, 'tofBrake', False) and getattr(self, 'bypass', None) is None
            if (free and self.aided and not self.finalLeg and np.linalg.norm(p[:2]-self.approach)<.12
                    and speed<.25):
                self.finalLeg=True
                self.status.append([t,'dock_approach',''])
            if free and (self.finalLeg or not self.aided) and homeDist<.12 and speed<.17 and t-nav.lastTag<.18:
                self.tagAt=t
                self.change(t,'align')
            elif age>getattr(self, 'homeTimeout', 15.):
                self.change(t,'abort','tag_missing')
        elif self.stage=='align':
            if homeDist<.04 and speed<.07 and t-nav.lastTag<.14 and age>.45:
                self.change(t,'descend')
            elif age>6:
                self.change(t,'abort','tag_alignment_timeout')
        elif self.stage=='descend':
            if t-nav.lastTag>.55 and p[2]>self.dockZ+.14:
                self.change(t,'abort','tag_lost')
                return
            self.targetZ=max(self.dockZ-.065,self.cruise-.17*age)
            if np.isfinite(rangeM) and rangeM<.055 and homeDist<.075:
                self.lowAt=t
                self.change(t,'touch')
        elif self.stage=='touch' and age>.36:
            self.change(t,'cut')

    def control(self, t, nav):
        if self.stage in ('boot','cut','complete','abort'):
            return 0.,0.,self.homeYaw,0.
        vel=nav.vel
        slow=self.stage in ('align','descend','touch','settle','probe')
        desired=limit((self.goal-nav.pos[:2])*1.3, .43 if slow else self.speed)
        if self.stage=='brake':
            desired=np.zeros(2)
        heading=self.homeYaw
        if self.aided and self.stage in ('back_entry','home'):
            # Finish yaw recovery before committing to the return leg.
            age=t-self.restored
            if age<2.2 or abs(wrap(nav.yaw-self.homeYaw))>.14:
                heading+=max(0.,1.55-1.15*age)
                desired=limit(.9*(self.pivot-nav.pos[:2]),.25)
            elif self.stage=='home':
                if self.finalLeg:
                    desired=limit(.85*(self.home-nav.pos[:2]),.20)
                else:
                    desired=limit(.95*(self.approach-nav.pos[:2]),min(self.speed,.90))
        a=limit(desired + 2.3*(desired-vel[:2]), 2.5)
        if self.stage=='settle':
            # Low-pass the LK correction during stationary IMU initialization.
            self.hoverAccel+=.20*(limit(a,.40)-self.hoverAccel)
            a=self.hoverAccel
        if self.stage=='probe' and t-self.since>1.4:
            heading+=min(1.55,.56*(t-self.since-1.4))
        refYaw=heading if self.aided and self.restored is not None else nav.yaw
        fwd,left = Rotation.from_euler('z',-refYaw).apply(np.r_[a,0.])[:2]
        vz=np.clip((self.targetZ-nav.pos[2])*1.7,-.26,.43)
        az=vz + 3.1*(vz-vel[2])
        thrust=np.clip(np.hypot(9.80665+az,np.linalg.norm(a))/20.,.36,.62)
        if self.stage=='touch':
            return 0.,0.,self.homeYaw,.481
        return -left/9.81,fwd/9.81,heading,thrust
