"""机载与回放共用的单目导航周期。时戳用同一单调时钟，机体 FLU，场地 ENU。"""
from collections import deque
from dataclasses import dataclass
from threading import Lock
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from control.rmuc2027_flight_core import REFERENCE_HOVER
from navigation.rmuc2027_fusion import (rangeGeometry, retrySeed,
                              retryVelocity, seedAfterLoss, slope)
from navigation.rmuc2027_recovery import angles
from navigation.rmuc2027_shock import ShockRecovery
from perception.rmuc2027_seed_vio import estimateVector
from navigation.rmuc2027_track import wrap


@dataclass(frozen=True, slots=True)
class Telemetry:
    stamp: float
    attitude: np.ndarray
    imu: object  # [t, wx, wy, wz, ax, ay, az, ...]，rad/s、m/s²
    armed: bool
    offboard: bool
    landed: bool | None = None


def sampleImu(imu, start, end):
    # 积分窗口左开右闭，曝光时刻只送一次。
    raw = np.asarray(imu[-200:])
    count = max(1,round(300*(end-start)))
    t = np.linspace(start, end, count+1)[1:]
    return np.column_stack([t]+[np.interp(t,raw[:,0],raw[:,k]) for k in range(1,7)])


def atExposure(history, stamp):
    """按曝光时刻插值。把位置和偏航先还原到相同的地图修正量。"""
    a = next((s for s in reversed(history) if s[0]<=stamp),history[0])
    b = next((s for s in history if s[0]>=stamp),history[-1])
    if b[0]<=a[0]:
        return (stamp,*a[1:])
    k = (stamp-a[0])/(b[0]-a[0])
    delta = b[1]-a[1]
    delta[:4] -= b[3]-a[3]
    delta[3:] = (delta[3:]+np.pi)%(2*np.pi)-np.pi
    return stamp,a[1]+k*delta,a[2]+k*(b[2]-a[2]),a[3],a[4]


class FrontInput:
    """已经校正到地图模型内参的 640×480 RGB8 或 mono8。"""

    def __init__(self, log=None):
        self.queue = deque(maxlen=6)
        self.history = deque(maxlen=12)
        self.lock = Lock()
        self.last = -1.
        self.count = self.used = self.invalid = 0
        self.log = log

    def push(self, stamp, pixels):
        image = np.asarray(pixels)
        if (not np.isfinite(stamp) or image.dtype != np.uint8
                or image.shape not in ((480,640), (480,640,3))):
            self.invalid += 1
            return False
        item = stamp,image.copy()
        with self.lock:
            self.queue.append(item)
            self.count += 1
        return True

    def pick(self, t, frame):
        with self.lock:
            packet = next((p for p in reversed(self.queue) if self.last < p[0] <= t+1.e-8),None)
        if packet is None or t-packet[0]>.115 or not self.history or packet[0]<self.history[0][0]:
            return None
        stamp,pixels = packet
        prior = min(self.history,key=lambda item:abs(stamp-item[0]))
        if self.log is not None:
            self.log.writerow((frame,stamp,t,t-stamp,prior[0]))
        self.last = stamp
        self.used += 1
        image = np.frombuffer(pixels,'u1').reshape(480,640,3) if isinstance(pixels,bytes) else pixels
        return atExposure(self.history,stamp), image

def processImage(front, image, capture, vio, imu, seed, writer=None, path=None, radar=False, detector=None):
    gray = cv2.cvtColor(image,cv2.COLOR_RGB2GRAY) if image.ndim == 3 else image
    state = None
    if imu is not None:
        if seed is not None:
            vio.resetFromEstimate(*seed)
            imu = imu[-1:]
        state = vio.feed(capture[0],gray,imu)
        if writer is not None:
            writer.writerows([vio.epoch,capture[0],len(imu),*row] for row in imu)
    result = (capture,gray,state)
    if radar:
        from perception.rmuc2027_radar import detect
        result += (detect(gray,*capture[1][4:]),)
    if detector is not None:
        if not radar:
            result += (None,)
        result += (detector(image),)
    if path is None and not hasattr(front,'_trackOverlay') and getattr(front,'log',None) is None:
        return result
    from evaluation.rmuc2027_overlays import recordFrame
    recordFrame(front, image, capture, state, result, radar, path)
    return result


class NavigationRuntime:
    def __init__(self, *, mission, nav, airframe, mapper, pool, front, vio, depth,
                 retry=True, guarded=True, checkAnchor=True, slopeMap=True, root=None,
                 recorded=None, gap=None, cold=None, radar=None, observer=None):
        self.mission, self.nav, self.airframe = mission, nav, airframe
        self.mapper, self.pool, self.front, self.vio = mapper, pool, front, vio
        self.depth, self.retry, self.slopeMap = depth, retry, slopeMap
        self.root, self.recorded, self.gap = root, recorded, gap
        self.cold = cold
        self.radar = radar
        self.observer = observer
        self.shock = ShockRecovery() if hasattr(mission, "beginShock") else None
        self.launchPending = guarded
        self.nextImg = self.lastImg = 0.
        self.frame = self.skipped = self.trackCount = 0
        self.pending = self.lastTick = None
        self.lastNear = None
        self.headings = deque(maxlen=3)
        nav.anchorReady = not checkAnchor
        if (np.linalg.norm(nav.pos[:2]-mission.home)>1e-6 or abs(nav.pos[2]-mission.dockZ)>1e-6
                or abs(wrap(nav.anchor.yaw-mission.homeYaw))>1e-6):
            raise ValueError('mission and navigator must use the same dock')

    def checkDock(self, t, obs):
        nav, m = self.nav, self.mission
        if nav.anchorReady or m.stage != 'takeoff':
            return
        yaw = obs.get('tag_heading')
        if (yaw is None or not np.isfinite(yaw) or nav.lastTag != t
                or np.linalg.norm(nav.tag[:2]-m.home)>.09):
            self.headings.clear()
            return
        self.headings.append(wrap(nav.anchor.yaw+yaw-nav.yaw))
        if len(self.headings)<3 or np.ptp(self.headings)>.035:
            return
        correction = float(np.median(self.headings))
        if abs(correction) > np.deg2rad(12.):
            return
        # 位置已由 processDown 融合。偏差低于角点解算噪声时保留当前航向。
        if abs(correction) > .0035:
            nav.applyDelta(np.array([0.,0.,0.,correction]))
        nav.anchorReady = True
        m.status.append([t,'dock_anchor',round(float(np.rad2deg(correction)),4)])

    def advance(self, data, obs, *, outage=(False,False)):
        """先处理时间对齐的下视量测，再消耗已完成的前视结果，推进任务。"""
        t, attitude = data.stamp, data.attitude
        nav, mission, mapper = self.nav, self.mission, self.mapper
        plan = getattr(mission,'plan',None)
        moving = getattr(mission,'moving',False)
        gap, vio, front = self.gap, self.vio, self.front
        if (not np.isfinite(t) or (self.lastTick is not None and t <= self.lastTick)
                or not len(data.imu) or abs(t-data.imu[-1][0])>.032001):
            raise ValueError('stale navigation input')
        if self.lastTick is not None and t-self.lastTick>.15:
            raise ValueError('telemetry stall')
        if obs.get('image_t') != t:
            raise ValueError('stale downward measurement')
        samples = sampleImu(data.imu,nav.lastDown or t-.01,t)
        if not np.isfinite(samples).all() or not np.isfinite(attitude).all():
            raise ValueError('invalid inertial input')
        if self.lastTick is None:
            self.first = t
            self.lastImg = t-.01
        self.lastTick = t
        height,touch_range = rangeGeometry(self.airframe,obs,attitude)
        if self.shock:
            self.shock.observe(self, data, obs)
        nav.lowPassage = bool(plan and mission.stage in ('out','home','back_entry') and
                              mission.targetZ-mission.base_z < .45)
        nav.slopeCheck = bool(self.slopeMap and plan and (mission.customBoxes or not moving) and
                              mission.stage in ('out','back_entry','brake','settle','probe'))
        nav.shortBridge = bool(plan and mission.bridgeAllowed(t,nav))
        nav.rangeBridge = bool(nav.slopeCheck and getattr(mission,'waitForMap',False)
                               and mission.stage in ('brake','settle','probe')
                               and t-max(nav.lastFix,nav.lastTag,nav.verifiedPoseAt)<4.5
                               and np.linalg.norm(nav.vel[:2])<.8)
        nav.surveyHover = bool(plan and 'observe' in plan and mission.stage=='out'
                               and mission.inside is not None and mission.holdAngle)
        accel = samples[:,4:7].mean(0)
        if mission.stage == 'stabilize' and not self.shock.quiet:
            accel = attitude.T @ np.array([0.,0.,9.80665])
        cold = self.cold
        if (cold and cold.clearAt is None and getattr(mission,'shockActive',False)
                and mission.stage == 'settle' and mission.resetAt is None
                and not mission.retreating and t-max(mission.since,mission.searchSince) > (7. if mission.crossChecked else 4.5)
                and np.linalg.norm(nav.vel) < .20 and t-nav.lastFlow < .12 and t-nav.lastAlt < .12):
            mission.firstFrame = mission.scanRetry = mission.mapReadyAt = None
            mission.crossChecked = False
            mission.confirm = 0
            mission.coldStart = True
            mission.record(t, 'shock_global')
            cold.clear(self, data, obs)
        if cold and cold.checking and obs.get('tag') is not None:
            # 首个盲解仍待复核。已知板心不能参与两帧之间的运动估计。
            obs = dict(obs,tag=None)
        if cold and cold.blind:
            nav.lowPassage = nav.slopeCheck = nav.rangeBridge = False
            floor = cold.relativeFloor(t,nav,attitude,accel,obs['distance'])
            nav.processDown(t,obs,attitude,accel,relativeFloor=floor)
        else:
            nav.processDown(t,obs,attitude,accel,mission.stage=='boot')
        if getattr(mission, 'shockActive', False) and not mission.crossChecked and not (cold and cold.blind):
            self.shock.rangeRate(data, height, nav)
        if plan and nav.flowRejectedAt==t:
            mission.record(t,'hover_flow_rejected')
        if mission.stage=='boot':
            # 同已知库位一样，起飞前机头对准停机板的约定方向。
            nav.yawOffset = wrap(nav.anchor.yaw-angles(attitude)[0])
        self.checkDock(t,obs)
        if nav.lastAlt==t:
            nav.altitudes.append((t,height))
        state = nav.fix = nav.diff = None
        self.downNs = time.monotonic_ns()
        if plan:
            mission.updateVioPolicy(nav)
        if cold and cold.checking:
            cold.poll(self,t,obs['distance'])
        else:
            mapper.poll(t,mission,nav)
        lost,dark = outage
        lost = lost or mission.stage == "stabilize"
        if gap and gap.blocked:
            lost = True
        if self.pending and self.pending.done():
            capture,gray,reply,*extra = self.pending.result()
            self.pending = None
            self.trackCount = len((reply or {}).get('tracks', ()))
            radarObs = extra[0] if extra else None
            if not dark and (mission.fault is None or capture[0]>mission.fault):
                if reply and not lost and nav.accept(t,capture,reply):
                    state = reply
                if not cold or cold.clearAt is None or (cold.verifiedAt is not None and capture[0]>=cold.verifiedAt):
                    if self.radar is not None and radarObs:
                        self.radar.fuse(t,capture,radarObs,nav,mission.stage)
                    mapper.send(t,capture,gray,mission,nav)
                    if self.observer is not None and not lost and len(extra) == 2:
                        self.observer.receive(t, capture, extra[1])
        velocity = retryVelocity(t,nav,mission) if self.retry else None
        surveySeed = False
        if plan and 'observe' in plan:
            vz = slope(nav.altitudes,t) if mission.inside is not None or (gap and gap.blocked) else None
            if gap and gap.begin is not None:
                gap.check(t,nav,state)
            else:
                surveySeed = mission.surveyRestart(t,nav,state,obs,attitude,vz)
        # 本控制周期已经消费了上一代结果，下一周期再切代。
        if (velocity is not None or surveySeed) and state is not None:
            self.nextImg = t+.025
        self.mapNs = time.monotonic_ns()
        front.history.append(nav.snapshot(t,attitude))
        if mission.stage=='boot' and t-self.first>5. and not front.used:
            raise RuntimeError('no front frames')
        if t>=self.nextImg and not dark:
            if self.pending is not None:
                self.skipped += 1
            elif (packet:=front.pick(t,self.frame+1)) is not None:
                self.nextImg = t+.030
                self.frame += 1
                capture,rgb = packet
                stamp = capture[0]
                seed = None
                if cold and cold.checking:
                    cold.send(self,t,capture,rgb)
                if (not lost and mission.fault is not None and mission.resetAt is None
                        and stamp >= mission.fault+mission.outage):
                    if not mission.online:
                        mission.online=True
                        # 前视曝光早于取帧，断流边界和 inputs.csv 都用相机时间。
                        mission.status.append([stamp,'camera_on' if mission.mode=='camera' else 'vio_on',''])
                    stableView = ((getattr(mission,'activeHeading',None) is None
                                   and not getattr(mission,'shockActive',False)
                                   and not getattr(mission,'waitForMap',False))
                                  or (mission.crossChecked and mission.confirm>=3))
                    if getattr(mission,'waitForMap',False):
                        stableView = (stableView and mission.quietSince is not None
                                      and t-mission.quietSince>=.22 and np.linalg.norm(nav.vel[:2])<=.13
                                      and abs(nav.vel[2])<=.10 and t-nav.lastFix<.21)
                    if (stableView and mission.firstFrame is not None
                            and (not cold or (not cold.blind and cold.ready()))):
                        seed = seedAfterLoss(t,mission,nav,attitude)
                elif gap and gap.blocked:
                    initial = gap.reseed(t,capture,nav,vz)
                    if initial is not None:
                        seed = attitude,initial
                elif surveySeed:
                    mission.resetSurveyVio(t,nav)
                    seed = attitude,np.r_[capture[2][:2],vz]
                elif velocity is not None:
                    seed = retrySeed(t,nav,mission,attitude,velocity)
                    if mission.stage=='probe' and nav.epoch==2:
                        mission.goal = mission.hold.copy()
                inertial = None
                if self.launchPending and mission.stage=='takeoff':
                    # 在库顶开始上升时，以已估计的姿态与速度建立局部系。
                    orient = Rotation.from_euler('ZYX',capture[1][3:]).as_matrix()
                    vio.pending = estimateVector(orient,capture[2])
                    mission.status.append([t,'launch_seed',''])
                    self.launchPending = False
                    self.lastImg = stamp-.01
                if seed is not None:
                    orient = Rotation.from_euler('ZYX',capture[1][3:]).as_matrix()
                    seed = orient,np.r_[capture[2][:2],seed[1][2]]
                if (not self.launchPending and not (gap and gap.blocked)
                        and (mission.fault is None or mission.resetAt is not None)):
                    inertial = sampleImu(data.imu,stamp-.01 if seed else self.lastImg,stamp)
                    self.lastImg=stamp
                path = self.root/f'front_{self.frame:04d}.jpg' if self.root is not None and self.frame%5==0 else None
                detector = self.observer.detector() if self.observer is not None else None
                if not cold or cold.ready():
                    self.pending = self.pool.submit(processImage,front,rgb,capture,
                                                   vio,inertial,seed,self.recorded,path,self.radar is not None,detector)
        self.frontNs = time.monotonic_ns()
        if mission.stage == 'descend':
            # 接地前拒绝孤立的短回波。两帧测距和融合高度都应在机库板面附近。
            near = (0. < touch_range < .08 and nav.pos[2]-mission.dockZ < .095
                    and abs(nav.vel[2]) < .48 and t-nav.lastAlt < .12)
            if not near or self.lastNear is None or t-self.lastNear>.09:
                touch_range = np.nan
            self.lastNear = t if near else None
        mission.step(t,nav,data.armed,data.offboard,touch_range)
        if gap and gap.begin is None and mission.returning and mission.rtlAt is None:
            gap.start(t,nav)
            state = None
            lost = True
        self.stepNs = time.monotonic_ns()
        self.state, self.lost = state,lost
        return self.frame

    def finish(self, data, tof=None):
        """即使本周期无新回波，也检查旧轨迹和避障时效。"""
        if self.lastTick != data.stamp or getattr(self,'sent',None)==data.stamp:
            raise ValueError('unpaired navigation cycle')
        self.sent = data.stamp
        nav, m = self.nav, self.mission
        if self.depth is not None:
            self.depth.consume(data.stamp, m, nav, data.attitude, self.frame, tof)
        self.depthNs = time.monotonic_ns()
        up = Rotation.from_euler('z',nav.yawOffset).apply(data.attitude[:,2])
        if hasattr(m,'reference'):
            roll,pitch,heading,thrust = m.control(data.stamp,nav,up=up)
        else:
            roll,pitch,heading,thrust = m.control(data.stamp,nav)
        if m.stage == 'stabilize' and not self.shock.velocityKnown:
            roll = pitch = 0.
        self.heading = heading
        return roll,pitch,wrap(heading-nav.yawOffset),thrust*self.airframe.hover/REFERENCE_HOVER

    def close(self):
        if self.pending:
            self.pending.result()
        if self.mapper.job:
            self.mapper.job[0].result()
        if self.cold:
            self.cold.close()
