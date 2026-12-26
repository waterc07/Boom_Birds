"""从机载 IMU、下视速度和 VIO 增量识别冲击。时间单位 s，速度 m/s。"""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation


class ShockRecovery:
    def __init__(self):
        self.last = -np.inf
        self.window = deque()
        self.path = deque(maxlen=36)
        self.flow = deque(maxlen=3)
        self.heights = deque(maxlen=5)
        self.bad = 0
        self.stops = 0
        self.recentSpeed = deque(maxlen=6)
        self.turnAt = -np.inf
        self.quiet = False
        self.rangeStable = False
        self.velocityKnown = True

    def detect(self, t, imu):
        raw = np.asarray(imu[-200:])
        raw = raw[(raw[:, 0] > max(self.last, t-.10)) & (raw[:, 0] <= t)]
        if not len(raw):
            self.quiet = self.rangeStable = False
            return None
        self.last = raw[-1, 0]
        accel = raw[:, 4:7]
        peak = np.linalg.norm(accel, axis=1).max()
        spin = np.linalg.norm(raw[:, 1:4], axis=1).max()
        self.peak, self.spin = float(peak), float(spin)
        if spin > 2.5:
            self.turnAt = t
        self.quiet = peak < 15 and spin < 1.2
        # 转向搜索时偏航率可超过回稳门限。测距只在横滚、俯仰角速度小且斜距连续时使用。
        self.rangeStable = self.quiet or (peak < 15 and spin < 1.8
                                         and np.linalg.norm(raw[:,1:3],axis=1).max() < .35)
        self.window.extend(zip(raw[:, 0], accel))
        while self.window and t-self.window[0][0] > .10:
            self.window.popleft()
        if peak >= 40 or spin >= 8 or (peak >= 20 and spin >= 3.):
            return 'impact'
        if len(self.window) >= 8 and self.window[-1][0]-self.window[0][0] >= .045:
            a = np.array([v for _, v in self.window])
            axis = a[:, a.std(axis=0).argmax()]
            ac = axis-axis.mean()
            if ac.std() > 7 and np.count_nonzero(np.diff(np.signbit(ac))) >= 5:
                return 'vibration'
        return None

    def observe(self, runtime, data, obs):
        m, nav, t = runtime.mission, runtime.nav, data.stamp
        event = self.detect(t, data.imu)
        if m.stage == 'stabilize':
            self.reacquire(nav, data, obs)
            m.shockQuiet = self.quiet and self.velocityKnown and data.attitude[2,2] >= .96
            return
        # 冲击脉冲可能短于 IMU 采样周期。转速突增后检查未经融合门限裁剪的下视速度。
        flow = obs.get('velocity_flu')
        # 软接触也可能没有显著角速度。保留融合前速度，避免第一帧减速抹掉突停证据。
        recent = [speed for stamp,speed in self.recentSpeed if 0 < t-stamp <= .16]
        prior = max(recent, default=0.)
        good = flow is not None and obs['quality'] >= 150 and data.attitude[2,2] > .90
        speed = np.linalg.norm(flow) if good else np.inf
        stopped = (speed < .55 and t-nav.lastFlow < .16 and
                   ((t-self.turnAt < .18 and np.linalg.norm(nav.vel[:2]) > 1.3)
                    or (prior > 1.1 and prior-speed > 1.)))
        if good and np.isfinite(speed):
            self.recentSpeed.append((t,speed))
        self.stops = self.stops+1 if stopped else 0
        if self.stops >= 2:
            event = 'impact'
            self.stops = 0
        # 前视先对着网丢特征，机体可能在制动期间才发生接触。
        brakingImpact = m.stage in ('brake','settle','probe') and event == 'impact' and not m.shockActive
        if not data.armed or not data.offboard or (not brakingImpact and
                m.stage not in ('out','back_entry','home','attack')):
            self.bad = 0
            return
        if not event and t-nav.lastFlow < .10 and t-nav.lastAlt < .10:
            self.path.append((t, nav.pos.copy()))
        if nav.diff is not None:
            self.bad = self.bad+1 if nav.diff > 2 and t-nav.lastFlow < .10 else 0
        if not event and self.bad >= 3:
            event = 'vio_disagreement'
        if not event:
            return
        self.bad = 0
        self.flow.clear()
        self.heights.clear()
        self.velocityKnown = False
        self.origin = nav.pos[:2].copy()
        self.hit = t
        self.impact = event == "impact"
        self.window.clear()
        self.recentSpeed.clear()
        mapper = runtime.mapper
        if mapper.job:
            mapper.job[0].cancel()
            mapper.job = None
        mapper.firstCorrection = mapper.firstYaw = mapper.deckPrior = None
        mapper.matched = mapper.movingCandidate = mapper.consistentViews = False
        nav.altitudes.clear()
        nav.lastFix = nav.lastFlow = -100.
        runtime.front.history.clear()
        m.beginShock(t, nav, event)
        m.record(t, "shock_peak", [round(self.peak,3), round(self.spin,3)])
        # 贴网时斜距会交替落在场边台阶与地胶。只允许沿最近走过的平直航迹短退。
        m.backoff = None
        if self.impact and np.any(np.abs(self.origin) > [13., 6.5]) and not m.moving:
            for stamp, point in reversed(self.path):
                if t-stamp > 1.2 or abs(point[2]-nav.pos[2]) > .15:
                    break
                delta = point[:2]-self.origin
                length = np.linalg.norm(delta)
                if .75 <= length <= .95 and delta @ self.origin < 0:
                    axis = delta/length
                    recent = [v[:2]-self.origin for s,v in self.path if s >= stamp]
                    if max(abs(v @ [-axis[1],axis[0]]) for v in recent) < .08:
                        m.backoff = delta
                    break
        self.path.clear()

    def reacquire(self, nav, data, obs):
        # 碰撞前速度不能用于筛掉反弹后的光流。连续三帧一致才重新建立速度先验。
        if self.velocityKnown:
            return
        v = obs.get('velocity_flu')
        if (not self.quiet or data.attitude[2,2] < .9 or v is None or obs['quality'] < 100
                or not np.isfinite(v).all() or not 0 < obs['distance'] < 10):
            self.flow.clear()
            return
        frame = Rotation.from_euler('z', nav.yawOffset).as_matrix() @ data.attitude
        vz = (nav.vel[2]-frame[2,:2]@v)/frame[2,2]
        self.flow.append((data.stamp, (frame @ np.r_[v,vz])[:2]))
        if len(self.flow) != 3 or data.stamp-self.flow[0][0] > .14:
            return
        values = np.array([xy for _, xy in self.flow])
        if np.linalg.norm(np.ptp(values, axis=0)) < .45:
            nav.vel[:2] = np.median(values, axis=0)
            # 用反弹后首次可信速度回推短时位移，撤销冲击前速度的外推。
            if self.impact and data.stamp-self.hit <= .4:
                nav.pos[:2] = self.origin + nav.vel[:2]*(data.stamp-self.hit)
            self.velocityKnown = True

    def rangeRate(self, data, height, nav):
        # 撞击可能使垂速先验也失效。只在短窗内同一连续表面上估计距离变化率。
        t = data.stamp
        if not .10 < height < 6 or data.attitude[2,2] < .96 or not self.rangeStable:
            self.heights.clear()
            return
        if self.heights:
            dt = t-self.heights[-1][0]
            if dt > .08 or abs(height-self.heights[-1][1]) > 1.6*dt:
                self.heights.clear()
        self.heights.append((t, height))
        if len(self.heights) < 4 or not self.velocityKnown:
            return
        ts, z = np.array(self.heights).T
        dt = ts-ts.mean()
        rate = dt@z/(dt@dt)
        if np.max(np.abs(z-z.mean()-rate*dt)) > .012:
            return
        nav.vel[2] += .45*np.clip(rate-nav.vel[2], -.8, .8)
        if t-nav.lastAlt > .08 and t-nav.lastFlow < .10:
            # 斜距连续但地面归属未定，短时保持相对高度。绝对高度仍由地图复核。
            nav.lastAlt = t
