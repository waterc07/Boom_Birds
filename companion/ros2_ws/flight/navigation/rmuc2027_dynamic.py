"""实时航点控制的 EGO 适配层。规划输入只包含导航估计、固定 CAD 与 TMF 回波。"""
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
import time

import cv2
import numpy as np
from scipy.spatial import cKDTree

from navigation.rmuc2027_avoid import DetourRetry, cruise_limit, modeLimit
from navigation.rmuc2027_recovery import limit
from rmuc2027_station import mission_plan as field
from rmuc2027_station.ego_full import Planner


def crossSection(arena, height):
    """仅投影穿过机身高度带的场地三角面，栅格间距 4 cm。"""
    sections = []
    for triangles in (arena.small, arena.large):
        z = triangles[:,:,2]
        section = triangles[(z.min(1) <= height+.14) & (z.max(1) >= height-.14)]
        if len(section):
            sections.append(np.rint(section[:,:,:2]/.04).astype(np.int32))
    if not sections:
        return np.empty((0,2))
    grid = np.concatenate(sections)
    origin = grid.min(axis=(0,1))
    grid -= origin
    image = np.zeros(tuple(grid.max(axis=(0,1))[::-1]+1), np.uint8)
    for tri in grid:
        cv2.fillConvexPoly(image,tri,1)
    pixels = np.column_stack(np.nonzero(image))[:,::-1]
    return (pixels+origin)*.04


def energySweep(height):
    """两侧灯靶扫掠区。用场地安装尺寸，不读取关节相位或实际转速。"""
    # rmuc2027_field.addContacts 的双盘半径 0.70 + 0.20 m，厚 66 mm。
    dz = max(0.,abs(height-2.599)-.14)
    if dz > .90:
        return np.empty((0,2))
    width = math.sqrt(.90**2-dz**2)
    xy = np.array([(r,z) for r in np.linspace(-width,width,math.ceil(2*width/.04)+1)
                   for z in (-.332,-.299,-.266,.266,.299,.332)])
    return xy@np.array([[1.,1.],[1.,-1.]])/math.sqrt(2.)


def nearestPoint(points, a, b):
    d = b-a
    scale = np.clip((points-a)@d/max(1.e-8,d@d), 0., 1.)
    return np.linalg.norm(points-(a+scale[:,None]*d), axis=1)


class EchoMap:
    """回波聚类，有限时长的轨迹外推。遮挡时保留最后一次观测，不把空读数当净空。"""

    def __init__(self, surface, *, resolution=32):
        self.cad = cKDTree(surface)
        self.tracks = []
        self.nextId = 0
        self.sparse = resolution == 16

    def update(self, t, pos, cloud, boundary=None):
        self.tracks = [x for x in self.tracks if t-x['t'] < (1.6 if x['confirmed'] else .13)]
        if not len(cloud):
            return
        keep = self.cad.query(cloud)[0] > .075
        hits = cloud[keep]
        if not len(hits):
            return
        # 同一 7 cm 栅格的多行回波只投一票。
        hits,ids = np.unique(np.rint(hits/.07).astype(int), axis=0,return_inverse=True)
        hits = hits*.07
        clipped = np.zeros(len(hits),bool)
        if boundary is not None:
            clipped[ids.reshape(-1)[boundary[keep]]] = True
        # 只平移栅格原点，不截断长量程回波。预留一圈给形态膨胀。
        pixels = np.rint((hits-pos)/.07).astype(int)
        pixels -= pixels.min(axis=0)-1
        mask = np.zeros(tuple(pixels.max(axis=0)[::-1]+2), np.uint8)
        mask[pixels[:,1],pixels[:,0]]=1
        count, labels = cv2.connectedComponents(cv2.dilate(mask, np.ones((3,3),np.uint8)))
        groups = labels[pixels[:,1],pixels[:,0]]
        used = set()
        for group in range(1,count):
            sample = hits[groups == group]
            if len(sample) < 2 and not self.sparse:
                continue
            hit = .5*(sample.min(0)+sample.max(0))
            center = hit.copy()
            direction = center-pos
            center += .12*direction/max(.01,np.linalg.norm(direction))
            candidates = [(np.linalg.norm(c['center']-center),i) for i,c in enumerate(self.tracks)
                          if i not in used and (c['confirmed'] or np.linalg.norm(c['center']-center)<=.21)]
            distance, k = min(candidates, default=(math.inf,0))
            if distance > .40:
                k = len(self.tracks)
                self.nextId += 1
                self.tracks.append(dict(center=center, vel=np.zeros(2), t=t, samples=[], history=[],
                                        n=0, id=self.nextId, confirmed=not self.sparse))
            c = self.tracks[k]
            used.add(k)
            dt = t-c['t']
            # 16×16 远处箱面常只有一列。130 ms 内至少两次独立采样才送入 EGO。
            # 近障制动仍直接使用单帧原始航道回波。
            c.update(hit=hit, clipped=bool(clipped[groups==group].any()), cells=len(sample))
            if dt > 0:
                c['confirmed'] = True
            if c['clipped'] and c['n']>0:
                # 目标横向出画，保留实际回波，截断的箱面不再参与中心估速。
                c['center'] = c['center']+dt*c['vel']
                c.update(t=t, samples=[(stamp,p) for stamp,p in c['samples'] if t-stamp<.35]+[(t,sample)])
                continue
            history = [(stamp,xy) for stamp,xy in c['history'] if t-stamp<.70]
            # 限制 30 Hz 两两差分的计算量。关联与占据仍逐帧更新。
            if not self.sparse or not history or t-history[-1][0]>=.05:
                history.append((t,center))
            c['history'] = history
            if dt > 0:
                # 视野边缘只剩部分箱面。短基线帧间差分会把可见面缩小当作横向加速。
                slopes = ([(q-p)/(b-a) for a,p in history for b,q in history if b-a>=.25]
                          if history[-1][0]==t else [])
                if slopes:
                    measured = np.median(np.stack(slopes),axis=0)
                    c['vel'] = limit(.65*c['vel']+.35*measured,.60)
                residual = center-c['center']-dt*c['vel']
                c['center'] = c['center']+dt*c['vel']+.35*limit(residual,.09)
            c.update(t=t, n=c['n']+1)
            c['samples'] = [(stamp,p) for stamp,p in c['samples'] if t-stamp<.35]+[(t,sample)]

    def predict(self, t, *, observedAfter=-math.inf):
        groups = []
        for c in self.tracks:
            if c['t'] <= observedAfter:
                continue
            if not c['confirmed'] or (c['n'] < 2 and t-c['t']>.15):
                continue
            # 补足单面回波背后的未观测区，保留所有最近回波和外推范围。
            p = np.vstack([p for _,p in c['samples']])
            lo = np.minimum(p.min(0), c['center']-.18)
            hi = np.maximum(p.max(0), c['center']+.18)
            v = c['vel'] if c['n'] >= 3 else np.zeros(2)
            motion = v*min(.9,t-c['t']+.8)
            lo += np.minimum(0., motion)-.045
            hi += np.maximum(0., motion)+.045
            grid = np.mgrid[lo[0]:hi[0]+.045:.065,lo[1]:hi[1]+.045:.065]
            groups.append(grid.reshape(2,-1).T)
        return np.vstack(groups) if groups else np.empty((0,2))


def samplePath(path, t, fieldName):
    ts = path['t']
    i = np.clip(np.searchsorted(ts,t), 1,len(ts)-1)
    alpha = np.clip((t-ts[i-1])/(ts[i]-ts[i-1]),0.,1.)
    return (1.-alpha)*path[fieldName][i-1,:2]+alpha*path[fieldName][i,:2]


def obstacleSpeed(mission):
    # 自定义箱体旁急停再转向时，横向误差会积累到下一航点。
    # 制动模型还要给横向占据和姿态响应留余量。
    speed = modeLimit(getattr(mission,'tmfSize',32))
    return min(2.295,speed) if getattr(mission,'customBoxes',False) else speed


def retimeTurn(path):
    # 175 g 机型还要抵消水平阻力。仅延长时间，保留逐点复核过的几何路径。
    v = path['v'][:,:2]
    a = path['a'][:,:2]
    def demand(scale):
        return np.max(np.linalg.norm(.94*scale**2*a + 1.2*scale*v,axis=1))
    if demand(1.)<=3.50:
        return path
    lo,hi = 0.,1.
    for _ in range(9):
        mid = .5*(lo+hi)
        if demand(mid)>3.50:
            hi = mid
        else:
            lo = mid
    if lo<=0.:
        return None
    return dict(path,t=path['t']/lo,v=path['v']*lo,a=path['a']*lo**2)


def retimeDock(path):
    """EGO 可能带非零终速到达板心。保持几何路径，最后一段逐渐降到 0.18 m/s 以下。"""
    t,v,a = path['t'],path['v'],path['a']
    if len(t)<2 or np.any(np.diff(t)<=0.):
        return None
    endSpeed = np.linalg.norm(v[-1,:2])
    if endSpeed<=.18:
        return retimeTurn(path)
    duration = min(1.1,t[-1]-t[0])
    phase = np.clip(1.+(t[:,None]-t[-1])/duration,0.,1.)
    reduction = 1.-.18/endSpeed
    rate = 1.-reduction*phase**2*(3.-2.*phase)
    slope = -6.*reduction*phase*(1.-phase)/duration
    step = 2.*np.diff(t)/(rate[1:,0]+rate[:-1,0])
    return retimeTurn(dict(path,t=np.r_[0.,np.cumsum(step)],v=v*rate,
                           a=a*rate**2+v*rate*slope))


def cruiseMiddle(path, vmax):
    """长绕行只加快中段。起止速度、加速度不变，采样位置不变。"""
    t,v,a = path['t'],path['v'],path['a']
    if t[-1]<5. or np.diff(t).min()<=0.:
        return path
    phase = np.pi*t[:,None]/t[-1]
    for factor in (.90,.60,.30):
        rate = 1.+factor*np.sin(phase)**2
        slope = factor*np.pi/t[-1]*np.sin(2.*phase)
        velocity = v*rate
        acceleration = a*rate**2+v*rate*slope
        if (np.max(np.linalg.norm(velocity[:,:2],axis=1))>vmax or
                np.max(np.linalg.norm(acceleration[:,:2],axis=1))>3.50 or
                np.max(np.linalg.norm((.94*acceleration+1.20*velocity)[:,:2],axis=1))>3.50):
            continue
        step = np.diff(t)*.5*(1./rate[1:,0]+1./rate[:-1,0])
        return dict(path,t=np.r_[0.,np.cumsum(step)],v=velocity,a=acceleration)
    return path


def legClock(path, age, dt, position):
    # 刹车后起步可能落后样条数十厘米。只减慢沿轨进度，横向误差由位置环处理。
    if dt<=0. or not len(path['t']):
        return age
    p = samplePath(path,age,'p')
    v = samplePath(path,age,'v')
    speed = np.linalg.norm(v)
    if speed<.30:
        return age
    lag = (p-position)@v/speed
    delay = min(.9*dt,max(0.,lag-.07)/speed)
    return age-delay


def lateralClearance(cloud, start, goal):
    """给手动航段中部的前向回波补三格侧向余量，保留原始点和端点附近占据。"""
    delta = goal-start
    length = np.linalg.norm(delta)
    if length<1.4 or not len(cloud):
        return cloud
    unit = delta/length
    normal = np.array([unit[1],-unit[0]])
    along = (cloud-start)@unit
    side = (cloud-start)@normal
    mid = cloud[(along>.60)&(along<length-.65)&(np.abs(side)<.60)]
    if not len(mid):
        return cloud
    return np.vstack([cloud]+[mid+normal*offset for offset in (-.21,-.14,-.07,.07,.14,.21)])


def shadowVolume(cloud, origin, unit, length, previous, sweep=None):
    """沿航段补齐近障背后的盲区，保留原始占据。只使用当前估计和上次采纳的样条。"""
    normal = np.array([unit[1],-unit[0]])
    local = (cloud-origin)@np.stack([unit,normal]).T
    band = local[(np.abs(local[:,1])<.32)&(local[:,0]>.30)&(local[:,0]<length-.52)]
    if not len(band):
        return cloud
    start = band[:,0].min()
    lateral = np.median(band[:,1])
    # 飞行中切到另一侧会产生过大的瞬时转率。旧侧仍可用时，在另一侧多预留一格。
    if previous is not None:
        offset = (previous['p'][:,:2]-origin)@normal
        lateral = -offset[np.argmax(np.abs(offset))]
    bias = np.clip(lateral,-.075,.075)
    end = min(length-.83,max(band[:,0].max(),start+1.75))
    if end<=start:
        return cloud
    left,right = bias-.56,bias+.56
    if sweep is not None and len(sweep) and previous is None:
        # 盲区的一侧紧邻灯靶扫掠面时，将两者间的窄缝合并。实测占据保持不变。
        uv = np.mgrid[.4:1.31:.1,.5:.86:.05].reshape(2,-1).T
        tree = cKDTree(sweep)
        blocked = [tree.query(origin+uv@np.stack([unit,sign*normal]))[0].min()<.275
                   for sign in (-1,1)]
        if blocked==[True,False]:
            left,right = -.94,.52
        elif blocked==[False,True]:
            left,right = -.52,.94
    grid = np.mgrid[start:end+.03:.07,left:right+.03:.07]
    shadow = grid.reshape(2,-1).T
    if previous is not None and sweep is not None and abs(lateral)>.32:
        # 换轨时末箱可能仍被前箱挡住。在已选择的绕行侧多留两格，
        # 保持近端 8 格不变，避免把当前位置并入膨胀区。
        side = -1 if lateral > 0. else 1
        edge = grid[:,8:,0 if side<0 else -1].T
        shadow = np.vstack([shadow,edge+[0.,side*.07],edge+[0.,side*.14]])
    return np.vstack([cloud,origin+shadow@np.stack([unit,normal])])


def abruptTurn(path, previous, age, elapsed):
    for horizon in (.28,.55):
        v = samplePath(path,age+horizon,'v')
        old = samplePath(previous,elapsed+horizon,'v')
        scale = np.linalg.norm(v)*np.linalg.norm(old)
        if scale>.08 and old@v < .76*scale:
            return True
    return False


class OnlinePlanner:
    needsEdges = True

    def __init__(self, root, build, stack, height, *, workers=None, resolution=32,
                 arena=None, includeSweep=True):
        self.field = field.terrain() if arena is None else arena
        self.includeSweep = includeSweep
        self.surface = crossSection(self.field,height)
        self.map = EchoMap(self.surface, resolution=resolution)
        self.trackLog = csv.writer(stack.enter_context((root/'tof_tracks.csv').open('x', newline='')))
        self.trackLog.writerow('stamp_s arrival_s track_id x y vx vy n cells clipped confirmed hit_x hit_y'.split())
        self.sweep = None
        if self.includeSweep:
            volume = energySweep(height)
            if len(volume):
                self.sweep = cKDTree(volume)
                self.surface = np.vstack((self.surface,volume))
        self.engine = stack.enter_context(Planner(build=build/'ego_full', log=root/'ego.log', radius=.275))
        self.pool = stack.enter_context(ThreadPoolExecutor(max_workers=1,thread_name_prefix='ego',initializer=workers))
        self.stream = stack.enter_context((root/'ego.jsonl').open('x',buffering=1))
        self.status = 'clear'
        self.last = self.sent = -100.
        self.count = self.seq = 0
        self.pending = self.nearest = self.path = self.leg = self.ms = None
        self.active = False
        self.block = None
        self.state = 'cruise'
        self.dynamic = np.empty((0,2))
        self.trace = []
        self.halted = None
        self.retry = DetourRetry('ego')

    def clearHistory(self):
        self.reset(None)
        self.map.tracks.clear()
        self.dynamic = np.empty((0, 2))
        self.last, self.count, self.nearest = -100., 0, None
        self.status = 'stale'
        self.retry.clearHistory()

    def clear(self, q, guard):
        margin = self.field.margin(q, guard*.5, False)
        return margin > 0 and (margin >= .09 or field._groundGap(self.field,q) >= .20-1.e-8)

    def solve(self, start, velocity, goal, dynamic, vmax):
        before = time.monotonic()
        region = self.surface[np.linalg.norm(self.surface-start[:2],axis=1)<6.]
        # 端点距已知库架只有约 14 cm。静态场地端点改用下方精细包络复核。
        static = region[(np.linalg.norm(region-start[:2],axis=1)>.43) &
                        (np.linalg.norm(region-goal[:2],axis=1)>.43)]
        xy = np.vstack([static,dynamic])
        cloud = np.column_stack((xy,np.full(len(xy),goal[2])))
        start[2] = goal[2]
        velocity[2] = 0.
        result = self.engine.plan(start, velocity, goal, cloud, vmax, 3.5)
        reason = self.engine.reason
        if result is not None:
            p = result['p']
            steps = np.r_[np.linalg.norm(np.diff(p,axis=0),axis=1),0.]
            if (np.linalg.norm(p[0]-start)>.12 or np.linalg.norm(p[-1]-goal)>.15 or
                    np.max(np.abs(p[:,2]-goal[2]))>.06):
                result, reason = None, 'endpoint'
            elif any(not self.clear(q,guard) for q,guard in zip(p,steps)):
                result, reason = None, 'cad'
            elif len(dynamic) and np.any(cKDTree(dynamic).query(p[:,:2])[0] < .12+steps*.5):
                result, reason = None, 'envelope'
        return result, reason, (time.monotonic()-before)*1000

    def reset(self, leg):
        if self.pending:
            self.pending.cancel()
        self.leg, self.pending, self.path, self.block, self.halted = leg,None,None,None,None
        self.trace, self.active = [],False
        self.sent = -100.
        self.replaced = False
        self.waitingForPath = self.goalBlocked = False

    def poll(self,t,m,nav):
        if self.pending is None:
            return
        age = t-self.sent
        if self.pending.done():
            result,reason,self.ms = self.pending.result()
        elif age > .24:
            self.pending.cancel()
            result,reason,self.ms = None,'expired',age*1000.
        else:
            return
        self.pending = None
        if result is not None:
            if getattr(m,'customBoxes',False) and m.stage in ('back_entry','home'):
                result = retimeDock(result) if m.stage=='home' and m.finalLeg else retimeTurn(result)
            elif getattr(m,'customBoxes',False) and m.stage=='out' and m.speed>1.8:
                result = retimeTurn(result)
                if result is not None and self.halted is None:
                    result = cruiseMiddle(result,min(m.speed,obstacleSpeed(m)))
            if result is None:
                reason = 'infeasible'
            elif age>.24 or np.linalg.norm(samplePath(result,age,'p')-nav.pos[:2])>.22:
                result,reason = None,'expired'
            elif self.path is not None and np.linalg.norm(samplePath(result,age,'v')-nav.vel[:2])>.88:
                result,reason = None,'velocity_jump'
            elif (self.path is not None and getattr(m,'crossing',False) and
                  abruptTurn(result,self.path,age,t-self.begin)):
                result,reason = None,'direction_jump'
        self.waitingForPath = result is None and self.path is None
        self.goalBlocked = self.waitingForPath and reason=='goal'
        data = dict(t=t,requested=self.sent,age=age,ms=self.ms,reason=reason,
                    used=result is not None,speed=float(np.linalg.norm(nav.vel[:2])))
        if result is not None:
            first = self.path is None
            self.replaced |= not first and data['speed'] >= .4
            self.seq += 1
            self.path = result
            self.begin = self.sentAtStart = self.sent
            self.lastTrack = t
            self.lagReported = False
            self.active = True
            data.update(seq=self.seq, t_s=result['t'].tolist(),p=result['p'].tolist(),
                        v=result['v'].tolist(),a=result['a'].tolist())
            m.record(t,'ego_start' if first else 'ego_replan',str(self.seq))
        print(json.dumps(data,separators=(',',':')),file=self.stream)
        # 旧样条仍可用时，拒绝一次滚动更新不等于绕行失败。
        if self.waitingForPath and self.block is not None:
            return reason

    def request(self,t,m,nav,target):
        if self.path is None:
            self.retry.started(t,m)
        self.sent = t
        vmax = min(obstacleSpeed(m),m.speed)
        if getattr(m,'customBoxes',False) and self.halted is not None:
            vmax = min(vmax,1.65)
        goal = np.r_[target,m.targetZ]
        cloud = self.dynamic.copy()
        if getattr(m,'customBoxes',False):
            if m.stage=='home' and m.finalLeg:
                vmax = min(vmax,1.20)
            cloud = lateralClearance(cloud,nav.pos[:2],target)
        elif getattr(m,'crossing',False) and m.stage=='out' and len(cloud):
            along = m.segment/max(m.length,.01)
            sweep = energySweep(m.targetZ) if self.includeSweep else None
            cloud = shadowVolume(cloud,m.origin,along,m.length,self.path,sweep)
        self.pending = self.pool.submit(self.solve,nav.pos.copy(),nav.vel.copy(),goal,cloud,vmax)

    def terminalClear(self, pos, target, z):
        # 仅在已绕过障碍且到终点的直线也通过净空检查时，提前退出非零终速样条。
        if len(self.dynamic) and nearestPoint(self.dynamic,pos,target).min()<.47:
            return False
        steps = max(1,math.ceil(np.linalg.norm(target-pos)/.06))
        return all(self.clear(np.r_[q,z],.06) for q in np.linspace(pos,target,steps+1))

    def stop(self,t,m,status):
        self.state = self.status = status
        self.path, self.trace, self.active = None, [], False
        m.speedGuard, m.tofBrake = 0.,True
        if self.halted is None:
            m.record(t,'ego_brake',status)
            self.halted = t
        # 断流仍执行原 2 s 保护，不把坏帧当作重试机会。
        if status=='stale' and t-self.halted>2. and not m.returning and m.rtlAt is None:
            m.rtlAt = t
            m.record(t,'rtl_requested','ego_blocked')

    def failed(self,t,m,reason,distance):
        if self.pending:
            self.pending.cancel()
            self.pending = None
        self.retry.failed(t,m,reason,distance)
        self.stop(t,m,'blocked' if self.retry.exhausted else 'retry')

    def clearDockSweep(self,t,m,nav):
        pos = nav.pos[:2]
        if nearestPoint(self.sweep.data,pos,m.goal).min() <= .35:
            return False
        if m.rtlAt is not None:
            # 等待制动或尚在回撤时不去重。只接受已经切到库位的最终进近。
            return (m.returning and m.finalLeg and getattr(m,'rtlBrake',None) is not None
                    and m.rtlAt<=m.rtlBrake<=t and np.linalg.norm(m.goal-m.home)<=.01
                    and getattr(nav,'locked',False) and not self.active
                    and self.path is None and self.pending is None)
        if m.finalLeg and getattr(m,'surveyDirect',False):
            return self.path is None
        if not getattr(nav,'locked',False):
            return False
        if m.finalLeg and getattr(m,'directReturn',False):
            return self.path is None
        if (not m.returning or np.linalg.norm(m.goal-m.home)>.01 or self.active
                or self.pending is not None):
            return False
        if m.finalLeg:
            return self.path is None
        # 进近点切换目标时保留已有轨迹。提前检查进近点到库位，以及剩余样条。
        if nearestPoint(self.sweep.data,m.approach,m.goal).min() <= .35:
            return False
        radius = self.sweep.query(m.approach)[0]-.35
        if np.linalg.norm(pos-m.approach) >= radius:
            return False
        if self.path is not None:
            i = max(0,np.searchsorted(self.path['t'],t-self.begin)-1)
            remaining = self.path['p'][i:,:2]-m.approach
            if np.any(np.linalg.norm(remaining,axis=1) >= radius):
                return False
        return True

    def tick(self,t,m,nav,observation=None):
        m.tofBrake, m.speedGuard, m.egoRef = False,None,None
        pos = nav.pos[:2]
        speed = np.linalg.norm(nav.vel[:2])
        leg = (m.stage,m.index,m.returning,m.finalLeg,m.rtlAt)
        self.retry.enter(m)
        if leg != self.leg:
            self.reset(leg)
        if observation is not None:
            cloud,lane,*boundary = observation
            stamp = float(boundary.pop()) if len(boundary)==2 else t
            self.last,self.count = stamp,len(lane)
            self.nearest = float(lane.min()) if self.count else None
            scan = getattr(m,'crossing',False) and m.stage=='takeoff' and abs(nav.pos[2]-m.cruise)<.105
            if scan or (abs(nav.pos[2]-m.targetZ)<.20 and m.stage in ('out','home','back_entry','probe')):
                if (self.sweep is not None and len(cloud) and not self.count
                        and m.stage=='home' and self.clearDockSweep(t,m,nav)):
                    # 已在 EGO 静态面保留整个转盘。净空大于规划半径 + 关联误差时，
                    # 不把重合的侧向回波再外推成移动箱。原始制动距离和已有航迹不变。
                    keep = self.sweep.query(cloud)[0]>.075
                    cloud = cloud[keep]
                    if boundary:
                        boundary = [boundary[0][keep]]
                self.map.update(stamp,pos,cloud,*boundary)
                for c in self.map.tracks:
                    if c['t']==stamp:
                        self.trackLog.writerow([stamp,t,c['id'],*c['center'],*c['vel'],c['n'],c['cells'],
                                                int(c['clipped']),int(c['confirmed']),*c['hit']])
            else:
                self.map.update(stamp,pos,np.empty((0,2)))
            self.dynamic = self.map.predict(t)
        self.status = 'clear'
        self.state = 'return' if m.returning else 'cruise'
        m.egoActive = False
        if m.fault is not None and m.restored is None and not getattr(m,'flowBypass',False):
            self.state = 'relock'
            self.path, self.trace, self.active = None, [], False
            if t-self.last>.2 or (self.nearest is not None and self.nearest<.50+speed*.32):
                m.tofBrake = True
                self.status='brake'
            return
        if (m.stage not in ('out','home','back_entry') or m.holdAngle
                or m.rtlAt is not None and not m.returning):
            return
        if t-self.last>.2:
            self.stop(t,m,'stale')
            return
        m.speedGuard = obstacleSpeed(m)
        target = m.approach if m.stage=='home' and not m.finalLeg else m.goal
        delta = target-pos
        distance = np.linalg.norm(delta)
        if distance < .105:
            self.path, self.trace, self.active = None, [], False
            return
        u = delta/distance
        inWay = np.zeros(0,bool)
        if len(self.dynamic):
            inWay = ((self.dynamic-pos)@u > .02) & (nearestPoint(self.dynamic,pos,target)<.235)
        rawBrake = self.nearest is not None and self.nearest<min(distance-.08,.26+.2*speed+speed*speed/7.2)
        if observation is not None:
            clear = not inWay.any() and (self.nearest is None or self.nearest>distance+.14)
            self.retry.observe(self.last,clear,distance)
            if (clear and self.path is None and self.pending is None and self.block is not None
                    and (self.block-pos)@u < -.38):
                self.block = None
        if self.retry.exhausted:
            self.stop(t,m,'blocked')
            return
        rejected = self.poll(t,m,nav)
        if rejected is not None:
            self.failed(t,m,rejected,distance)
            return
        if self.retry.waiting and self.path is None:
            aligned = u @ [math.cos(nav.yaw), math.sin(nav.yaw)] > .99
            if self.pending is None and self.retry.clearFrames>=4 and aligned and speed<.16:
                self.retry.resumed(t,m,'clear')
                self.block = self.halted = None
                self.waitingForPath = self.goalBlocked = False
            else:
                self.stop(t,m,'retry')
                if (self.pending is None and observation is not None and speed<.14
                        and self.retry.ready(t,self.last)):
                    if inWay.any():
                        # 遮挡期间仍按完整占据制动。仅侧方有新回波时，不能拿旧目标耗尽重试。
                        fresh = self.map.predict(t,observedAfter=max(self.retry.failedAt,t-.20))
                        if len(fresh) and np.any(((fresh-pos)@u>.02) & (nearestPoint(fresh,pos,target)<.235)):
                            self.block = np.median(self.dynamic[inWay],axis=0)
                            self.request(t,m,nav,target)
                    elif not clear:
                        # 未形成可绕行的轨迹，保留单帧近障制动。禁止向空点云索要直线路径。
                        self.retry.started(t,m)
                        self.failed(t,m,'close_echo',distance)
                return
        if self.path is not None and getattr(m,'customBoxes',False):
            age = t-self.begin
            adjusted = legClock(self.path,age,t-self.lastTrack,pos)
            self.begin += age-adjusted
            self.lastTrack = t
            if not self.lagReported and self.begin-self.sentAtStart>.1:
                m.record(t,'ego_lag',str(self.seq))
                self.lagReported = True
        if inWay.any():
            if self.block is None:
                self.block = np.median(self.dynamic[inWay],axis=0)
            risk = not self.path or not self.replaced
            if not risk:
                ahead = self.path['p'][self.path['t']>=t-self.begin,:2]
                risk = bool(len(ahead) and np.min(cKDTree(self.dynamic).query(ahead)[0]) < .245)
            if (risk and not self.pending and t-self.sent > (.27 if self.path and self.replaced else
                                                               (.90 if getattr(m,'crossing',False) else 1.00) if self.path else .08) and
                    np.linalg.norm(self.block-pos)>.48 and distance>.6):
                self.request(t,m,nav,target)
        if self.path is None and inWay.any():
            self.state = 'plan'
            nearest = np.min(np.linalg.norm(self.dynamic[inWay]-pos,axis=1))
            if nearest < .28+.22*speed+speed*speed/7.2 or self.halted is not None:
                self.stop(t,m,'brake')
                if self.pending is None and speed<.14 and t-self.halted >= .2:
                    self.failed(t,m,'no_corridor',distance)
                return
            # 避免求解重试期间把起点推进障碍膨胀区。
            cap = .18 if self.waitingForPath else .72
            if (self.goalBlocked and getattr(m,'customBoxes',False) and
                    ((m.stage=='home' and m.finalLeg) or
                     (m.stage=='out' and m.index+1==len(m.points) and np.linalg.norm(target-m.home)<=.01))):
                # 终点膨胀区与起点受阻分开处理。保留近障制动，按可见净距离收速。
                free = nearest if self.nearest is None else min(nearest,self.nearest)
                cap = min(.44, .18+max(0.,free-.49))
            m.speedGuard = min(cap,m.speedGuard)
        if self.path is not None:
            age = t-self.begin
            remaining = self.path['p'][self.path['t']>=age,:2]
            if self.active and self.block is not None and (self.block-pos)@u < -.38:
                m.record(t,'ego_resume',str(self.seq))
                self.active = False
            if age>=self.path['t'][-1] or not len(remaining):
                self.path = None
                self.trace = []
                self.active = False
                return
            if len(self.dynamic):
                # 样条重新定时后不再等间隔。向前至少检查 0.45 s。
                ahead = self.path['t'][self.path['t']>=age]
                imminent = remaining[:max(11,np.searchsorted(ahead,age+.45)+1)]
                if cKDTree(self.dynamic).query(imminent)[0].min() < .115:
                    self.failed(t,m,'path_blocked',distance)
                    return
            self.retry.resumed(t,m,'path')
            self.halted = None
            docking = m.stage=='home' and m.finalLeg
            if (getattr(m,'customBoxes',False) and (docking or (m.stage=='out' and m.speed>1.8))
                    and not self.active and self.pending is None and not inWay.any()
                    and distance<1.05 and nav.vel[:2]@u>.92*speed
                    and (self.nearest is None or self.nearest>=distance)
                    and (docking or np.linalg.norm(self.path['v'][-1,:2])>.32)
                    and self.terminalClear(pos,target,m.targetZ)):
                m.record(t,'ego_finish',str(self.seq))
                self.path,self.trace = None,[]
                return
            self.state,self.status = 'track','bypass'
            m.egoActive = self.active
            self.trace = self.path['p'][self.path['t']>=age][::3].round(3).tolist()
            phase = min(self.path['t'][-1],age+.22)
            m.egoRef = tuple(samplePath(self.path,phase,key) for key in ('p','v','a'))
            lead = .82 if getattr(m,'crossing',False) and age<.55 and speed<.35 else .42
            m.egoAim = samplePath(self.path,age+lead,'v')
        elif rawBrake:
            self.stop(t,m,'brake')
            if self.pending is None and speed<.14 and t-self.halted >= .2:
                self.failed(t,m,'close_echo',distance)
        else:
            self.halted = None
