"""27UC 航点飞行。仅将测距回波和导航估计传入局部搜索。"""
import ctypes as ct
import math
import time

import cv2
import numpy as np

from rmuc2027_station import mission_plan as field
from onboard.rmuc2027_tof_input import TofFrame, TofInput, project

N, C, STEP = 101, 50, .07


class LocalSearch:
    """EGO-Planner 固定高度搜索。输入 ENU 米，occupancy[y,x] 的原点在当前估计位置。"""

    def __init__(self, library):
        self.search = ct.CDLL(str(library)).bb_search
        self.search.argtypes = [ct.c_void_p] + [ct.c_int]*5 + [ct.c_void_p, ct.c_int]
        self.search.restype = ct.c_int
        self.field = field.terrain()

    def route(self, start, goal, altitude, cloud):
        deadline = time.monotonic()+.30
        vector = goal-start[:2]
        distance = np.linalg.norm(vector)
        if distance < .45 or not len(cloud):
            return []
        direction = vector/distance
        end = start[:2]+direction*min(distance, 3.32)
        grid = np.zeros((N, N), dtype=np.uint8)
        # 单面回波后方保留 54 cm 遮挡区。绕到侧面后仍逐帧检查下一段。
        for depth in np.arange(0., .55, STEP):
            pixels = np.rint((cloud-start[:2]+depth*direction)/STEP).astype(int)+C
            valid = ((pixels >= 0) & (pixels < N)).all(axis=1)
            grid[pixels[valid, 1],pixels[valid, 0]] = 1
        # 搜索时额外留两格，允许八邻接斜边在简化时切过外圈的栅格角。
        inner = cv2.dilate(grid, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9,9)))
        grid = cv2.dilate(grid, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13,13)))
        target = np.rint((end-start[:2])/STEP).astype(int)+C
        out = np.empty((N*N, 2), np.int32)
        self.field.cache.clear()
        for _ in range(6):
            if time.monotonic() > deadline:
                break
            n = self.search(grid.ctypes.data, N, C, C, *target, out.ctypes.data, len(out))
            if n < 2 or n > len(out):
                break
            path = out[:n]
            if not (np.all(path[0] == C) and np.array_equal(path[-1], target)):
                break
            # 只合并全段都未经过膨胀栅格的直线。回到原航段后交还原目标。
            nodes = []
            i = 0
            while i < n-1:
                for j in range(n-1, i, -1):
                    seg = np.rint(np.linspace(path[i], path[j], (j-i)*4+1)).astype(int)
                    if not inner[seg[:,1],seg[:,0]].any():
                        break
                else:
                    return []
                nodes.append(start[:2]+(path[j]-C)*STEP)
                i = j
            nodes[-1] = end
            if distance <= 3.32:
                nodes.pop()
            if not nodes or len(nodes) > 8:
                break
            a = (*start[:2], start[2]-field.HOME[2])
            for point in [*nodes, end]:
                b = (*point, altitude-field.HOME[2])
                try:
                    hit = field._obstruction(self.field, a, b, deadline)
                except ValueError:
                    return []
                if hit is not None:
                    cell = np.rint((hit[:2]-start[:2])/STEP).astype(int)+C
                    cv2.circle(grid, tuple(cell), 5, 1, -1)
                    cv2.circle(inner, tuple(cell), 3, 1, -1)
                    break
                a = b
            else:
                return nodes
        return []


def cruise_limit(max_range=2.30):
    # 预留 0.75 m 给转向和定位误差，0.25 s 包括采样、调度与姿态响应。
    # v*delay + v²/(2*a) <= range - reserve
    a, delay = 3.6, .25
    return math.sqrt((a*delay)**2 + 2.*a*max(0., max_range-.75))-a*delay


def modeLimit(resolution=32):
    # 16×16 仅以 3 m 作为制动预算，远处回波可提前触发规划。
    if type(resolution) is not int or resolution not in (16,32):
        raise ValueError('expected 16 or 32 TMF zones per side')
    return cruise_limit(3. if resolution == 16 else 2.3)


class DetourRetry:
    """一次受阻最多失败三次。等新回波重试，沿原航段实际前进后再放行下一组。"""
    maximum = 3
    delay = 1.

    def __init__(self, source):
        self.source = source
        self.leg = None
        self.reset()

    def reset(self):
        self.failures = self.clearFrames = 0
        self.failedAt = self.measuredAt = -math.inf
        self.remaining = None
        self.waiting = False

    def clearHistory(self):
        # 清掉位置先验时丢弃航段进度，但同一受阻事件已经花掉的次数仍有效。
        self.clearFrames = 0
        self.remaining = None

    def enter(self, m):
        # VIO 恢复的 brake/settle/probe 和临时制动不算下一段。
        if m.stage in ('out', 'back_entry', 'home'):
            key = m.stage, m.index, m.returning, m.finalLeg
            if key != self.leg:
                self.leg = key
                self.reset()

    @property
    def exhausted(self):
        return self.failures >= self.maximum

    def failed(self, t, m, reason, remaining):
        if self.exhausted:
            return
        self.failures += 1
        self.failedAt, self.clearFrames, self.waiting = t, 0, True
        self.remaining = remaining
        m.record(t, self.source+'_attempt_failed', f'{self.failures}/{self.maximum} {reason}')
        if self.exhausted:
            m.record(t, self.source+'_blocked')
            if m.rtlAt is None and not m.returning:
                m.rtlAt = t
                m.record(t, 'rtl_requested', self.source+'_blocked')

    def ready(self, t, stamp):
        return not self.exhausted and (not self.waiting or
            (t-self.failedAt >= self.delay and self.failedAt < stamp <= t and t-stamp <= .2))

    def started(self, t, m):
        if self.waiting:
            m.record(t, self.source+'_retry', f'{self.failures+1}/{self.maximum}')

    def resumed(self, t, m, reason):
        if self.waiting:
            self.waiting = False
            m.record(t, self.source+'_resumed', reason)

    def observe(self, stamp, clear, remaining):
        if not self.failures or stamp <= max(self.failedAt, self.measuredAt):
            return
        if stamp-self.measuredAt > .2:
            self.clearFrames = 0
        self.measuredAt = stamp
        if self.remaining is None:
            self.remaining = remaining
        self.clearFrames = self.clearFrames+1 if clear else 0
        # 通过后连续四帧无阻、目标距离至少缩短 0.6 m。单次有解或回波闪断不重置。
        if not self.waiting and self.clearFrames >= 4 and self.remaining-remaining >= .6:
            self.reset()


class Avoidance:
    def __init__(self, planner, pool, *, resolution=32):
        self.planner, self.pool = planner, pool
        self.pending = self.leg = self.nearest = self.since = None
        self.count = 0
        self.last = -1.
        self.status = 'clear'
        self.path = []
        self.outbound = {}
        self.cloud = np.empty((0, 2))
        self.retry = DetourRetry("tof")
        self.waitFresh = False
        self.limit = modeLimit(resolution)
        self.cleared = 0

    def clearHistory(self):
        if self.pending:
            self.pending.cancel()
        self.pending = self.leg = self.nearest = self.since = None
        self.path.clear()
        self.outbound.clear()
        self.cloud = np.empty((0, 2))
        self.count = self.cleared = 0
        self.last, self.waitFresh = -100., True
        self.status = 'stale'
        self.retry.clearHistory()

    def tick(self, t, mission, nav, observation=None):
        m = mission
        self.retry.enter(m)
        if observation is not None:
            cloud, lane, *stamp = observation
            self.last, self.count = stamp[0] if stamp else t, len(lane)
            self.nearest = float(lane.min()) if len(lane) else None
        leg = (m.stage, m.index, m.returning, m.finalLeg, m.rtlAt)
        if leg != self.leg:
            if self.pending:
                self.pending.cancel()
            self.leg, self.pending, self.since = leg, None, None
            self.path.clear()
            self.status = 'clear'
            m.bypass = None
            if m.returning and (m.stage == 'back_entry' or m.stage == 'home' and not m.finalLeg):
                # 原航段的中间点已实飞到达。反向逐点重走，同时保持前视避障。
                number = m.index+1 if m.stage == 'back_entry' else 0
                self.path = list(reversed(self.outbound.get(number, ())))
                if self.path:
                    m.record(t, 'tof_retrace', [p.tolist() for p in self.path])
                    m.leg_limit += 6.*len(self.path)
                    m.homeTimeout += 6.*len(self.path)
        m.speedGuard, m.tofBrake = None, False
        if m.fault is not None and m.restored is None:
            # 此时禁止启动搜索，光流制动和第二视角探测仍需防撞。
            self.waitFresh = True
            if t-self.last > .2 or self.nearest is not None:
                self.status = 'stale' if t-self.last > .2 else 'brake'
                m.speedGuard, m.tofBrake = 0., True
            return
        if (m.stage not in ('out','back_entry','home') or m.holdAngle
                or (m.rtlAt is not None and not m.returning)):
            return
        if observation is not None:
            self.waitFresh = False
        if t-self.last > .2 or self.waitFresh:
            self.status = 'stale'
            m.speedGuard, m.tofBrake = 0., True
            return
        speed = np.linalg.norm(nav.vel[:2])
        target = m.approach if m.stage == 'home' and not m.finalLeg else m.goal
        if self.path and np.linalg.norm(nav.pos[:2]-self.path[0]) <= .10 and speed < .16:
            reached = self.path.pop(0)
            if not m.returning:
                self.outbound.setdefault(m.index, []).append(reached)
            m.turning, m.course = True, None
            if not self.path:
                m.record(t, 'tof_resume')
        m.bypass = self.path[0] if self.path else None
        remaining = np.linalg.norm(target-nav.pos[:2])
        if observation is not None:
            self.retry.observe(self.last, not self.count, remaining)
        if self.retry.exhausted:
            self.status = 'blocked' if m.returning else 'return'
            m.speedGuard, m.tofBrake = 0., True
            return
        if self.since is None:
            self.status = 'bypass' if self.path else 'clear'
            if self.path:
                m.speedGuard = .92
            elif m.stage == 'out' and m.speed > self.limit:
                m.speedGuard = self.limit
            dist = np.linalg.norm((self.path[0] if self.path else target)-nav.pos[:2])
            if (observation is None or self.nearest is None or self.nearest > dist+.14 or
                    m.turning or dist <= .12):
                return
            direction = ((self.path[0] if self.path else target)-nav.pos[:2])/dist
            delta = cloud-nav.pos[:2]
            along = (delta@direction).clip(0.,dist)
            if speed <= .35 and np.linalg.norm(delta-along[:,None]*direction,axis=1).min() >= .14:
                return
            # 制动优先。航点模式先停稳，再从制动终点起算绕行路径。
            self.status = 'brake'
            self.since = t
            self.cleared = 0
            self.cloud = np.empty((0, 2))
            m.record(t, 'tof_brake', f'{self.nearest:.3f}')
            if self.path:
                self.retry.failed(t, m, 'path_blocked', remaining)
        m.speedGuard, m.tofBrake = 0., True
        if self.retry.exhausted:
            self.status = 'blocked' if m.returning else 'return'
            return
        if observation is not None and self.last > self.retry.failedAt:
            if self.count:
                self.cloud = cloud.copy() if self.retry.waiting else np.vstack((self.cloud[-4096:], cloud))
                self.cleared = 0
            else:
                self.cleared += 1
        if self.cleared >= 4 and speed < .16 and self.pending is None:
            # 仅对准原方向、慢速进近且新测距已连续放行时恢复，避免单帧擦边回波锁死。
            goal = (self.path[0] if self.path else target)-nav.pos[:2]
            aligned = goal @ [math.cos(nav.yaw), math.sin(nav.yaw)] > .99*np.linalg.norm(goal)
            if aligned and (self.retry.waiting and self.retry.clearFrames >= 4
                            or np.linalg.norm(target-m.home) <= .01 and np.linalg.norm(goal) < 1.35):
                self.since, self.status = None, 'clear'
                self.retry.resumed(t,m,'clear')
                m.record(t, 'tof_clear')
                return
        if speed >= .14 or not self.retry.ready(t, self.last):
            return
        if self.pending is None:
            if self.retry.waiting and (observation is None or not self.count):
                return
            self.retry.started(t, m)
            self.sent = t
            self.pending = self.pool.submit(self.planner.route, nav.pos.copy(), target.copy(),
                                            m.targetZ, self.cloud.copy())
        if t-self.sent > .45:
            self.pending.cancel()
            path, reason = [], 'timeout'
        elif not self.pending.done():
            return
        else:
            path, reason = self.pending.result(), 'no_path'
        self.pending = None
        if not path:
            self.retry.failed(t, m, reason, remaining)
            self.cloud, self.cleared = np.empty((0, 2)), 0
            self.status = ('blocked' if m.returning else 'return') if self.retry.exhausted else 'retry'
            return
        self.retry.resumed(t,m,'path')
        self.path, self.since, self.status = path, None, 'bypass'
        m.bypass = path[0]
        m.turning, m.course = True, None
        if m.stage != 'home':
            m.leg_limit += 6.*len(path)
        else:
            m.homeTimeout += 6.*len(path)
        m.record(t, 'tof_bypass', [[round(float(x), 3) for x in p] for p in path])

class DepthStream:
    """仿真测距源与记录器。导航边界为带采集时间的 TofFrame。"""
    columns = 'tof_min tof_count tof_cap tof_state tof_x tof_y tof_age tof_seq vio_tracks lk_tracks tag_count'.split()

    def __init__(self, root, build, mesh, sensors, pool, boxes, stack, *, controller=None, noisy=None, preview=None, resolution=32):
        import json
        from perception.rmuc2027_tmf8829 import Sensor
        self.root = root
        self.preview = preview
        self.sensor = Sensor(mesh, sensors=sensors, boxes=boxes, zones=resolution)
        self.avoid = controller if controller is not None else Avoidance(
            LocalSearch(build/'ego/astar.so'), pool, resolution=resolution)
        self.input = TofInput(self.avoid, rays=self.sensor.rays, offset=self.sensor.offset)
        self.next = self.index = 0
        self.period = 1./self.sensor.sampleHz
        self.stream = stack.enter_context((root/'tof.bin').open('xb'))
        meta = dict(offset_flu_m=self.sensor.offset.tolist(), fov_deg=self.sensor.fovDeg,
                    max_range_m=self.sensor.maxRange, sample_hz=self.sensor.sampleHz, boxes=boxes,
                    zones=self.sensor.zones, cruise_limit_mps=modeLimit(resolution),
                    range_source='DS001140 v3-00 p16, 350 lux 18% grey card center, uniform slant cutoff',
                    format=f'repeated: f64le sim_s, u16le axial_mm[{resolution},{resolution}]; 0 = no echo')
        self.noise = None
        self.timing = []
        if noisy is not None:
            import csv
            from collections import deque
            from perception.rmuc2027_tmf8829 import RangeNoise
            self.noise = RangeNoise(noisy)
            self.queue = deque()
            self.captured = 0
            self.raw = stack.enter_context((root/'tof_raw.bin').open('xb'))
            self.audit = csv.writer(stack.enter_context((root/'tof_timing.csv').open('x',newline='')))
            self.audit.writerow('seq stamp_s ready_s arrival_s latency_ms sigma_mm valid dropped used'.split())
            fields = 'tof_stamp tof_arrival tof_latency_ms tof_sigma_mm tof_dropped'.split()
            self.columns = self.columns+fields
            self.timing = [None]*len(fields)
            meta.update(noise=self.noise.meta, raw='tof_raw.bin', input='tof.bin',
                        timing='tof_timing.csv', timestamp='capture simulation seconds')
            stack.callback(self._flush)
        (root/'tmf8829.json').write_text(json.dumps(meta, indent=2))

    def _flush(self):
        # 关机时尚未到达的采样保留原始值，不能交给控制器。
        while self.queue:
            seq, stamp, ready, _, sigma, valid, dropped = self.queue.popleft()
            self.audit.writerow([seq,stamp,ready,None,None,sigma,valid,dropped,0])

    def sample(self, t, truth, rot):
        """仅仿真调用。按设备帧率采样，每个控制周期最多送达一个新帧。"""
        self.sampled = time.monotonic_ns()
        self.pending = self.mm = None
        if t >= self.next:
            self.next = t+self.period if t-self.next >= self.period else self.next+self.period
            depth = self.sensor.sample(truth, rot)
            self.sampled = time.monotonic_ns()
            packet = np.asarray(t, dtype='<f8').tobytes()
            mm = np.where(np.isfinite(depth), np.rint(depth*1000), 0).astype('<u2')
            if self.noise:
                self.raw.write(packet+mm.tobytes())
                mm, delay, sigma, valid, dropped = self.noise.measure(self.sensor, depth)
                self.captured += 1
                self.queue.append((self.captured,t,t+delay,mm,sigma,valid,dropped))
            self.stream.write(packet+mm.tobytes())
            if not self.noise:
                self.index += 1
                self.mm = mm
                return TofFrame(t, depth, 'axial_m', noReturn=not np.any(mm))
        while self.noise and self.queue and self.queue[0][2] <= t:
            seq, stamp, ready, mm, sigma, valid, dropped = self.queue.popleft()
            delay = 1000*(t-stamp)
            row = [seq,stamp,ready,t,delay,sigma,valid,dropped]
            if self.queue and self.queue[0][2] <= t:
                self.audit.writerow([*row,0])
                continue
            self.pending = row
            self.mm = mm
            return TofFrame(stamp, mm, 'axial_mm', noReturn=not np.any(mm))
        return None

    def _record(self, frame, used):
        projected = time.monotonic_ns()
        if self.pending is not None:
            self.audit.writerow([*self.pending, int(used)])
            if used:
                self.index, stamp, _, t, delay, sigma, _, dropped = self.pending
                self.timing = [stamp,t,delay,sigma,dropped]
        if self.mm is not None:
            if self.preview is None:
                self.writePreview(frame, self.mm)
            else:
                self.preview(self.writePreview, frame, self.mm)
        self.times = self.sampled, projected, time.monotonic_ns()

    def consume(self, t, mission, nav, attitude, frame, sample):
        return self.input.consume(t, mission, nav, attitude, frame, sample, onProjection=self._record)

    def tick(self, t, m, nav, truth, rot, attitude, frame):
        # 兼容旧回放工具。
        return self.consume(t, m, nav, attitude, frame, self.sample(t, truth, rot))

    def writePreview(self, frame, mm):
        value = np.clip(245.-mm*(230./(1000.*self.sensor.maxRange)), 0., 255.).astype(np.uint8)
        heat = cv2.applyColorMap(value, cv2.COLORMAP_TURBO)
        heat[mm==0] = 0
        cv2.imwrite(str(self.root/f'tof_{frame:04d}.png'), cv2.resize(
            heat, (320,320), interpolation=cv2.INTER_NEAREST))

    def row(self, t, mission, obs, count):
        a = self.avoid
        return [a.nearest, a.count, mission.speedGuard, a.status,
                *(mission.bypass if mission.bypass is not None else (None,None)),
                t-a.last, self.index, count, len(obs.get('lk_inliers', ())), len(obs.get('visible_ids', ())),
                *self.timing]
