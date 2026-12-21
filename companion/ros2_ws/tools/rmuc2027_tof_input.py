"""TMF8829 回波到避障器。时钟与导航估计统一，机体系 FLU，场地系 ENU。"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class TofFrame:
    """首行在上，首列在左。stamp 为采样秒，values 为 N×N 单回波。

    slant_mm 为斜距毫米，axial_mm / axial_m 为前轴毫米 / 米。
    驱动按状态位提供 valid 布尔掩码。仅确认本帧无目标时才置 noReturn，
    断流传 None。整帧无效不能当作无目标。
    """
    stamp: float
    values: np.ndarray
    encoding: str = 'slant_mm'
    valid: np.ndarray | None = None
    noReturn: bool = False


@dataclass
class _View:
    stamp: float
    pos: np.ndarray
    rotation: np.ndarray
    yaw: float
    velocity: np.ndarray
    target: np.ndarray
    docking: bool
    epoch: int


class TofInput:
    """rays[i,j] 为前轴深度 1 m 时分区方向向量，offset 为光心偏移，均在机体 FLU 系。"""
    def __init__(self, controller, *, rays, offset):
        self.controller = controller
        self.rays = np.array(rays, dtype=float, copy=True)
        self.offset = np.array(offset, dtype=float, copy=True)
        if (self.rays.shape not in ((16,16,3), (32,32,3)) or self.offset.shape != (3,)
                or not np.isfinite(self.offset).all() or not np.isfinite(self.rays).all()):
            raise ValueError('expected finite 16x16 or 32x32 ray vectors and a 3D offset')
        lengths = np.linalg.norm(self.rays, axis=2)
        if np.any(lengths < 1.-1.e-6):
            raise ValueError('expected rays scaled to one metre of axial depth')
        self.axial = 1./lengths
        self.history = deque()
        self.lastStamp = -math.inf
        self.reason = None

    def _depth(self, sample):
        values = np.asarray(sample.values)
        if values.shape != self.axial.shape or values.dtype.kind not in 'fui':
            raise ValueError('invalid zone data or size')
        valid = np.isfinite(values) & (values > 0)
        if sample.valid is not None:
            mask = np.asarray(sample.valid)
            if mask.shape != values.shape or mask.dtype.kind != 'b' or not mask.any():
                raise ValueError('invalid zone mask')
            valid &= mask
        if sample.encoding in ('slant_mm', 'axial_mm'):
            valid &= values < 65535
            depth = values*.001
            if sample.encoding == 'slant_mm':
                depth *= self.axial
        elif sample.encoding == 'axial_m':
            depth = values
        else:
            raise ValueError('unknown depth encoding')
        if not valid.any() and not sample.noReturn:
            raise ValueError('no valid measurement')
        return np.where(valid, depth, np.inf)

    def _capture(self, t, mission, nav, attitude):
        target = mission.approach if mission.stage == 'home' and not mission.finalLeg else mission.goal
        target = mission.bypass if mission.bypass is not None else target
        docking = np.linalg.norm(target-mission.home) <= .01 and np.linalg.norm(nav.pos[:2]-mission.home) < 1.35
        rotation = Rotation.from_euler('z', nav.yawOffset).as_matrix() @ attitude
        self.history.append(_View(t, nav.pos.copy(), rotation, nav.yaw, nav.vel[:2].copy(),
                                  target.copy(), docking, getattr(nav, 'epoch', 0)))
        while len(self.history)>1 and t-self.history[1].stamp > .2:
            self.history.popleft()

    def _at(self, stamp):
        # 传感器可在两次控制更新之间曝光。任务目标取当时已生效的一侧。
        after = None
        for before in reversed(self.history):
            if stamp == before.stamp:
                return before
            if stamp > before.stamp:
                if after is None or after.epoch != before.epoch or after.stamp-before.stamp > .1:
                    break
                part = (stamp-before.stamp)/(after.stamp-before.stamp)
                delta = Rotation.from_matrix(after.rotation @ before.rotation.T).as_rotvec()
                rotation = Rotation.from_rotvec(part*delta).as_matrix() @ before.rotation
                yaw = before.yaw + part*math.remainder(after.yaw-before.yaw, 2*math.pi)
                return _View(stamp, before.pos + part*(after.pos-before.pos), rotation, yaw,
                             before.velocity + part*(after.velocity-before.velocity),
                             before.target, before.docking, before.epoch)
            after = before
        raise ValueError('missing capture pose')

    def _observe(self, t, sample):
        stamp = sample.stamp
        if not math.isfinite(stamp) or not 0. <= t-stamp <= .2 or stamp <= self.lastStamp:
            raise ValueError('invalid capture time')
        view = self._at(stamp)
        depth = self._depth(sample)
        result = project(self, depth, view.pos, view.rotation, view.yaw, view.velocity,
                         view.target, view.docking, edges=getattr(self.controller, 'needsEdges', False))
        self.lastStamp = stamp
        return (*result, stamp) if stamp < t else result

    def consume(self, t, mission, nav, attitude, frame, sample, *, onProjection=None):
        """每控制周期调用一次。attitude 为 FLU 到本地 ENU 的旋转，nav.yawOffset 对齐场地。"""
        if not math.isfinite(t) or self.history and t <= self.history[-1].stamp:
            raise ValueError('non-monotonic navigation time')
        self._capture(t, mission, nav, attitude)
        observation = None
        self.reason = None
        if sample is not None:
            try:
                observation = self._observe(t, sample)
            except ValueError as error:
                self.reason = str(error)
        if onProjection is not None:
            onProjection(frame, observation is not None)
        # 即使没有收到新帧也运行控制器，以采样时间检查陈旧与触发制动。
        self.controller.tick(t, mission, nav, observation)
        return observation is not None


def project(sensor, depth, position, rotation, yaw, velocity=None, target=None, docking=False, *, edges=False):
    """以估计姿态消除俯仰/横滚，机体前向距离按水平投影计算。"""
    valid = np.isfinite(depth) & (depth > 0)
    local = sensor.rays[valid]*depth[valid, None]+sensor.offset
    delta = local@rotation.T
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    close = np.abs(delta[:, 2]) < .165
    d = delta[close,:2]
    x = d@forward
    lane = (x > 0.) & (np.hypot(d@[-forward[1],forward[0]], delta[close,2]) < .14)
    # 侧滑或机身倾斜时，镜头中轴与航向并不重合。同时覆盖惯性前冲及指令航路。
    if velocity is not None and target is not None:
        speed = np.linalg.norm(velocity)
        goal = target-position[:2]
        length = np.linalg.norm(goal)
        if length > .01:
            # 库位末段低速按 110 mm 机体半径外加 6 mm 检查。
            width = .116 if docking and speed < .8 else .14 + .05*np.clip((speed-.8)/1.4, 0., 1.)
            lane = np.zeros(len(d), dtype=bool)
            x = np.linalg.norm(d, axis=1)
            paths = [(goal/length,length)]
            if speed > .35:
                paths.append((velocity/speed, min(length, .25*speed+speed**2/7.2+.28)))
            for axis, span in paths:
                along = d@axis
                cross = np.linalg.norm(d-np.clip(along,0.,span)[:,None]*axis,axis=1)
                lane |= (along > 0.) & (np.hypot(cross, delta[close,2]) < width)
    if edges:
        columns = np.nonzero(valid)[1][close]
        boundary = (columns==0) | (columns==depth.shape[1]-1)
        return d+position[:2], x[lane], boundary
    return d+position[:2], x[lane]
