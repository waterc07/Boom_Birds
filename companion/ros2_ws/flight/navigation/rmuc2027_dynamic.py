"""实时航点控制的 EGO 适配层。规划输入只包含导航估计、固定 CAD 与 TMF 回波。"""
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
import time

import numpy as np
from scipy.spatial import cKDTree

from navigation.rmuc2027_avoid import DetourRetry, cruise_limit, modeLimit
from mission import rmuc2027_plan as field
from planning.ego_full import Planner

from navigation.rmuc2027_echo_map import crossSection, energySweep, nearestPoint, EchoMap
from navigation.rmuc2027_path_timing import (
    samplePath, obstacleSpeed, retimeTurn, retimeDock, cruiseMiddle, legClock,
    lateralClearance, shadowVolume, abruptTurn,
)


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
