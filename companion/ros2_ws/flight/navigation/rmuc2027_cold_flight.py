"""Gazebo 丢位实验。局部里程计只负责制动和补偿盲检索延迟。"""
from collections import deque
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from navigation.rmuc2027_active_scan import difference, selectPair
from navigation.rmuc2027_recovery import angles
from navigation.rmuc2027_track import wrap


def retireVio(pending, vio):
    # 上一帧可能还在 OpenVINS 管道中。控制线程不能在此等待子进程。
    if pending is not None and not pending.cancel():
        pending.result()
    vio.pending = None
    vio.close()


def locateFrame(retriever, rgb, pitch, roll, distance, path):
    start = time.perf_counter()
    result = retriever.locate(rgb, pitch, roll, distance)
    elapsed = (time.perf_counter()-start)*1000.
    # 记原始曝光帧，便于独立复查。写盘时间包含在到控制端的延迟中。
    np.save(path, rgb, allow_pickle=False)
    return result, elapsed


class ColdFlight:
    def __init__(self, retriever, root, stream):
        self.retriever = retriever
        self.root = Path(root)
        self.stream = stream
        self.clearAt = self.fixedAt = self.verifiedAt = None
        self.job = self.retiring = None
        self.attempts = 0
        self.ranges = deque(maxlen=10)
        self.floor = None

    @property
    def blind(self):
        return self.clearAt is not None and self.fixedAt is None

    @property
    def checking(self):
        return self.clearAt is not None and self.verifiedAt is None

    def write(self, **fields):
        self.stream.write(json.dumps(fields, allow_nan=False)+'\n')

    @staticmethod
    def clearDepth(depth):
        if depth is not None:
            # 保留 TMF 原始输入和时延队列，越过坐标系切换的迟到回波没有可配对位姿。
            source = getattr(depth, 'input', depth)
            source.history.clear()
            source.controller.clearHistory()

    def clear(self, runtime, data, sample):
        """记录最后一帧有效导航后立即清空。下一控制周期不再持有场地位姿。"""
        t, attitude = data.stamp, data.attitude
        m, nav, mapper = runtime.mission, runtime.nav, runtime.mapper
        fallback = (getattr(m, 'shockActive', False) and m.stage == 'settle'
                    and m.resetAt is None and m.fault < t)
        if self.clearAt is not None or (not fallback and (t!=m.fault or not m.injected)):
            raise RuntimeError('unexpected blind reset')
        self.clearAt = t
        m.coldStart = True
        self.floorSamples = deque(maxlen=3)
        self.retiring = runtime.pool.submit(retireVio, runtime.pending, runtime.vio)
        runtime.pending = runtime.state = runtime.lastNear = None
        runtime.trackCount = 0
        runtime.headings.clear()
        runtime.front.history.clear()
        if getattr(runtime,'radar',None) is not None:
            runtime.radar.reset()
        if mapper.job:
            mapper.job[0].cancel()
            mapper.job = None
        mapper.deckPrior = mapper.firstCorrection = mapper.firstYaw = None
        mapper.begin = mapper.deckStamp = -100.
        mapper.matched = mapper.movingCandidate = mapper.consistentViews = False
        self.clearDepth(runtime.depth)

        # 仅保留飞控局部坐标下的速度。原点设为丢位瞬间，朝向直接读 PX4。
        nav.vel = Rotation.from_euler('z',-nav.yawOffset).apply(nav.vel)
        nav.pos = np.zeros(3)
        nav.shift[:] = 0.
        nav.yawOffset = 0.
        nav.yaw = float(angles(attitude)[0])
        nav.reset()
        nav.altitudes.clear()
        nav.flowHistory.clear()
        nav.tag = nav.fix = nav.diff = None
        nav.lastTag = nav.lastFix = nav.edgeTime = -100.
        nav.anchorReady = False
        for key in ('slopePrior','flatFloor','flatResidual'):
            vars(nav).pop(key,None)
        m.egoActive = m.flowBypass = False
        m.egoRef = m.egoAim = m.bypass = m.course = None
        m.lastYaw = m.yawFeed = None
        m.yawRate = m.turnRate = 0.
        m.commandYaw = m.scanYaw = nav.yaw
        m.headingAtSwitch = m.probe = None
        m.hoverAccel[:] = 0.
        m.hold = .32*nav.vel[:2]
        m.goal = m.hold.copy()
        m.targetZ = 0.
        m.started = m.scanAt = t
        m.record(t,'global_clear')
        m.change(t,'brake')
        m.record(t,'relock_start')
        self.write(kind='clear', t=t, position=nav.pos.tolist(), yaw_offset=nav.yawOffset,
                   history=len(runtime.front.history), cleared=['map','vio','tag','tof','ego'])
        if not np.isfinite(sample['distance']) or sample['distance']<=0. or attitude[2,2]<=.65:
            m.change(t,'abort','global_range_invalid')
            return
        self.floor = float(attitude[2]@nav.anchor.rangeOffset - sample['distance']*attitude[2,2])
        self.ranges.append((t,float(sample['distance'])))
        runtime.front.history.append(nav.snapshot(t,attitude))

    def relativeFloor(self, t, nav, attitude, accel, distance):
        # 制动横跨台阶时，斜距跳变不能积分成垂速。用短时惯导预测检验回波。
        samples = self.floorSamples
        if not 0. < distance < 6. or attitude[2,2] <= .65:
            samples.clear()
            return np.nan
        dt = t-nav.lastDown
        z = nav.pos[2]+dt*nav.vel[2]+.5*dt*dt*(attitude[2]@accel-9.80665)
        floor = z+attitude[2]@nav.anchor.rangeOffset-distance*attitude[2,2]
        if abs(floor-self.floor)<.04:
            samples.clear()
            return self.floor
        if samples and t-samples[-1][0]>.08:
            samples.clear()
        samples.append((t,float(floor)))
        if len(samples)==3 and t-nav.lastFlow<.12 and t-nav.lastAlt<.65:
            planes = [value for _,value in samples]
            if max(planes)-min(planes)<.018:
                self.floor = float(np.median(planes))
                samples.clear()
                nav.altitudes.clear()
                self.write(kind='floor',t=t,floor=self.floor)
                return self.floor
        return np.nan

    def ready(self):
        if self.retiring is not None:
            if not self.retiring.done():
                return False
            self.retiring.result()
            self.retiring = None
        return True

    def eligible(self, runtime, stamp, local, second):
        m = runtime.mission
        return not second or (stamp>self.fixedAt and abs(wrap(local[3]-runtime.mapper.firstYaw))>=.44
                              and (not m.scanRetry or abs(wrap(local[3]-m.scanYaw-m.sweep))<=.12))

    def send(self, runtime, t, capture, rgb):
        stamp, local = capture[:2]
        if not self.checking or self.job or stamp<=self.clearAt or not 0<=t-stamp<=.115:
            return
        m, nav = runtime.mission, runtime.nav
        if t-nav.lastAlt>.12 or t-nav.lastFlow>.12 or m.stage not in ('brake','settle'):
            return
        second = self.fixedAt is not None
        if not self.eligible(runtime,stamp,local,second):
            return
        # 取包围曝光的斜距。两端来自不同高度平面时放弃插值。
        pair = next(((a,b) for a,b in zip(self.ranges,list(self.ranges)[1:])
                     if a[0]<=stamp<=b[0]), None)
        if pair is None:
            return
        (a,d1),(b,d2) = pair
        if not (b-a<=.09 and d1>0 and d2>0 and abs(d1-d2)<.18):
            return
        distance = float(d1+(d2-d1)*(stamp-a)/(b-a))
        pitch,roll = map(float,local[4:])
        if not self.attempts:
            m.record(t,'search_sent',str(stamp))
        self.attempts += 1
        source = f'global_{self.attempts:03d}.npy'
        task = dict(sent=t,stamp=stamp,pitch=pitch,roll=roll,distance=distance,source=source)
        self.write(kind='verify_request' if second else 'request', **task)
        future = runtime.pool.submit(locateFrame,self.retriever,rgb.copy(),pitch,roll,distance,
                                     self.root/source)
        self.job = future,task,local.copy(),second

    def poll(self, runtime, t, distance):
        if not self.checking:
            return
        self.ranges.append((t,float(distance)))
        if self.job is None or not self.job[0].done():
            return
        future,task,local,second = self.job
        self.job = None
        result,ms = future.result()
        m,nav,mapper = runtime.mission,runtime.nav,runtime.mapper
        stamp = task['stamp']
        pose = np.asarray(result.get('pose'),dtype=float)
        valid = pose.shape==(6,) and np.isfinite(pose).all()
        reason = result['reason']
        if not 0<=t-stamp<=1.85 or t-nav.lastFlow>.16 or t-nav.lastAlt>.16:
            reason = 'expired'
        elif result['ok']:
            reason = 'ok' if valid else 'invalid_pose'
        self.consume(runtime,t,task,local,second,result,ms,pose,valid,reason)

    def consume(self,runtime,t,task,local,second,result,ms,pose,valid,reason):
        m,nav,mapper = runtime.mission,runtime.nav,runtime.mapper
        stamp = task['stamp']
        # 第二帧同样全场检索，不给任何地图坐标。解出后才与曝光时的推算作比较。
        if second and reason=='ok' and valid:
            delta = pose[:4]-local[:4]
            delta[3] = wrap(delta[3])
            if (np.linalg.norm(delta[:2])>.18 or abs(delta[2])>.18 or abs(delta[3])>.126
                    or abs(wrap(pose[3]-mapper.firstYaw))<.44):
                reason = 'flow_disagreement'
        accepted = bool(result['ok'] and reason=='ok' and valid)
        score = result.get('score')
        self.write(kind='verify' if second else 'result', t=t, **task, accepted=accepted, reason=reason, ms=ms,
                   pose=pose.tolist() if valid else None,
                   score=float(score) if score is not None and np.isfinite(score) else None)
        mapper.events.append(dict(t=t,stamp=stamp,stage='search',source='global',reason=reason,
                                  second=second, support=int(result.get('support') or 0),
                                  residual=result.get('residual'),proposal_only=True))
        if not accepted:
            if second:
                if abs(wrap(local[3]-m.scanYaw-m.sweep))<.12:
                    m.retryScan(t)
                return
            # 第一次检索失败后，原地换视角。新检索仍不使用上一帧候选。
            if m.stage=='settle':
                m.scanYaw = nav.yaw
                m.firstFrame = t-.28
            return

        if second:
            self.verifiedAt = t
            mapper.consistentViews = bool(np.linalg.norm(delta[:2])<.06 and abs(delta[3])<.02)
            mapper.events[-1].update(proposal_only=False,innovation=delta.tolist(),
                                     consistent_views=mapper.consistentViews)
            if t-nav.lastAlt<.12:
                delta[2] = 0.
            nav.applyDelta(delta)
            m.goal += delta[:2]
            m.crossChecked = True
            m.confirm = 0
            m.record(t,'second_view',str(stamp))
            return

        # 由曝光时刻的局部状态与盲解确定刚体变换。只把之后的相对位移带到地图系。
        self.fixedAt = t
        self.align(runtime,pose,local)
        m.scanYaw = m.commandYaw = nav.yaw
        m.firstFrame = t
        m.scanAt = t
        colors = getattr(self.retriever,'colors',None) if getattr(self.retriever,'color',False) else None
        m.scanSign = mapper.scanDirection(m,nav.pos,colors=colors)
        m.record(t,'scan_deg',round(float(np.degrees(m.sweep)),1))
        m.record(t,'global_fix',str(stamp))
        m.record(t,'first_view',str(stamp))
        mapper.matched = mapper.movingCandidate = True
        mapper.firstCorrection = np.zeros(4)
        mapper.firstYaw = float(pose[3])
        m.confirm = 0
        assert not nav.locked and not m.crossChecked

    def align(self,runtime,pose,local):
        m,nav = runtime.mission,runtime.nav
        angle = float(wrap(pose[3]-local[3]))
        rot = Rotation.from_euler('z',angle)
        origin = pose[:3]-rot.apply(local[:3])
        nav.pos = origin+rot.apply(nav.pos)
        nav.vel = rot.apply(nav.vel)
        nav.yawOffset = angle
        nav.yaw = wrap(nav.yaw+angle)
        runtime.front.history.clear()
        if getattr(runtime,'radar',None) is not None:
            runtime.radar.reset()
        self.clearDepth(runtime.depth)
        m.hold = origin[:2]+rot.apply(np.r_[m.hold,0.])[:2]
        m.goal = m.hold.copy()
        m.targetZ += origin[2]
        m.hoverAccel[:] = 0.
        m.lastYaw = None
        m.yawRate = m.turnRate = 0.

    def close(self):
        if self.retiring is not None:
            self.retiring.result()
        if self.job:
            self.job[0].result()


def rankViews(edges,position,heading):
    """双盲解通过后再预测可见性。排序只选择复核方向，不计入地图确认次数。"""
    from perception.rmuc2027_edge_fit import project, tiltJacobian
    candidates = []
    for deg in (30,-30,60,-60,90,-90,120,-120,150,-150,180):
        angle = np.radians(deg)
        pose = np.array([*position,heading+angle,0.,0.])
        ids = edges.visible(pose)
        if len(ids)<90:
            continue
        world = edges.world[ids]
        uv,_,jac,_,_ = project(world,edges.direction[ids],pose)
        # 与局部配准相同，密集边缘在同一小块像素上只算一次。
        cells = uv[:,0]//5+128*(uv[:,1]//5)
        keep = np.unique(cells,return_index=True)[1]
        marks = np.count_nonzero(edges.kind[edges.ids[ids[keep]]])
        if min(marks,len(keep)-marks)<45:
            continue
        J = tiltJacobian(world[keep],jac[keep],pose)
        H = J.T@J
        if not np.isfinite(H).all() or np.linalg.matrix_rank(H)<6:
            continue
        sigma = 3.*np.sqrt(max(0.,np.linalg.eigvalsh(np.linalg.inv(H)[:3,:3])[-1]))
        # 理想投影未计误匹配与漏检。优先就近选留有余量的角度。
        candidates.append((float(sigma),float(angle)))
    return candidates


class ScanningFlight(ColdFlight):
    """在 PX4 局部系稳机，直到两个全场盲解与曝光之间的光流位移一致。"""
    step = np.pi/4
    rate = 1.55
    count = 8

    @property
    def blind(self):
        return self.checking

    direction = 1.

    def clear(self, runtime, data, sample):
        m, nav = runtime.mission, runtime.nav
        # 清空前只选扫描方向。贴近边线先向场内转，盲检索不接收该位置或航向。
        if getattr(m,'shockActive',False) and np.any(np.abs(nav.pos[:2]) > [12., 5.5]):
            inward = np.arctan2(-nav.pos[1], -nav.pos[0])
            self.direction = -1. if wrap(inward-nav.yaw)<0 else 1.
        super().clear(runtime,data,sample)
        self.views = []
        self.poses = []
        self.lastTurn = data.stamp
        self.travel = 0.
        runtime.mission.activeHeading = runtime.mission.scanYaw
        runtime.mission.refineAt = runtime.mission.viewSince = data.stamp

    def eligible(self,runtime,stamp,local,second):
        m = runtime.mission
        if self.attempts == 0:
            return True
        return (self.attempts < self.count and m.stage=='settle'
                and abs(wrap(local[3]-m.scanYaw-self.direction*self.attempts*self.step)) < .065)

    def poll(self,runtime,t,distance):
        super().poll(runtime,t,distance)
        m,nav = runtime.mission,runtime.nav
        dt = np.clip(t-self.lastTurn,0.,.06)
        self.lastTurn = t
        if not self.checking or m.stage not in ('brake','settle'):
            return
        if self.attempts == self.count and self.job is None:
            m.change(t,'abort','global_no_consensus')
            return
        if (m.stage!='settle' or t-nav.lastAlt>.12 or t-nav.lastFlow>.12
                or np.linalg.norm(nav.vel[:2])>.20 or abs(nav.vel[2])>.15):
            return
        # 静态盲扫在检索期间继续转到下一候选角。按曝光位姿复核，不倒转回旧航向。
        advance = getattr(m,'waitForMap',False) and not getattr(m,'shockActive',False)
        pending = int(self.job is not None and self.fixedAt is not None and not advance)
        goal = min(self.attempts-pending,self.count-1)*self.step
        self.travel = min(goal,self.travel+self.rate*dt)
        m.activeHeading = m.scanYaw+self.direction*self.travel

    def turn(self,i,j):
        return wrap(self.poses[j][3]-self.poses[i][3])

    def motion(self,i,j):
        return Rotation.from_euler('z',-self.poses[i][3]).apply(self.poses[j][:3]-self.poses[i][:3])

    def consume(self,runtime,t,task,local,second,result,ms,pose,valid,reason):
        m,nav,mapper = runtime.mission,runtime.nav,runtime.mapper
        ok = bool(result['ok'] and valid and reason=='ok')
        self.poses.append(local)
        self.views.append(dict(ok=ok,pose=pose if ok else None,source=task['source']))
        match = selectPair(self.views,self.turn,self.motion)
        if second and ok and not match:
            reason = 'flow_disagreement'
        accepted = ok and (not second or match is not None)
        score = result.get('score')
        self.write(kind='verify' if second else 'result',t=t,**task,ms=ms,reason=reason,
                   accepted=accepted,pose=pose.tolist() if valid else None,
                   score=float(score) if score is not None and np.isfinite(score) else None,
                   **{k:v for k,v in result.items() if k.startswith('radar')},
                   local=local[:4].tolist(),pair_source=self.views[match[0]]['source'] if match else None)
        mapper.events.append(dict(t=t,stamp=task['stamp'],stage='search',source='global',reason=reason,
                                  second=second,support=int(result.get('support') or 0),
                                  residual=result.get('residual'),proposal_only=True))
        m.record(t,'global_scan',round(float(np.degrees(self.direction*(self.attempts-1)*self.step)),1))
        if not accepted:
            return
        if not second:
            self.fixedAt = m.firstFrame = t
            m.record(t,'global_fix',str(task['stamp']))
            m.record(t,'first_view',str(task['stamp']))
            return

        i,j = match
        first = self.views[i]['pose']
        delta = difference(first[:4],pose[:4],self.turn(i,j),self.motion(i,j))
        self.align(runtime,pose,local)
        self.verifiedAt = m.scanAt = m.refineAt = m.viewSince = t
        # 双视角位姿仅供重获测高，不计入局部配准的确认次数。
        nav.verifiedPoseAt = t
        m.scanYaw = wrap(m.scanYaw+nav.yawOffset)
        m.extraSweep = max(j*self.step,self.travel)
        m.scanSign = self.direction
        m.activeHeading = m.commandYaw = m.scanYaw+m.sweep
        if mapper.edges is not None:
            m.viewJob = runtime.pool.submit(rankViews,mapper.edges,nav.pos.copy(),m.activeHeading)
        m.crossChecked = True
        m.confirm = 0
        mapper.matched = mapper.movingCandidate = True
        mapper.firstCorrection = np.zeros(4)
        mapper.firstYaw = float(first[3])
        mapper.consistentViews = bool(np.linalg.norm(delta[:2])<.06 and abs(delta[3])<.02)
        mapper.events[-1].update(proposal_only=False,innovation=delta.tolist(),
                                 consistent_views=mapper.consistentViews)
        m.record(t,'scan_deg',round(float(np.degrees(m.sweep)),1))
        m.record(t,'second_view',str(task['stamp']))
