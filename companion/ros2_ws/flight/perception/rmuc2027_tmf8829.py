"""175 g 仿真机前视 TMF8829。机体系 FLU，输出相机前轴深度（米）。

DS001140 v3-00 (2026-12-10) 第 16 页，350 lux、18% 灰卡、中心区，16×16 5.0 m / 33 ms，
32×32 2.3 m / 66 ms。仿真沿用 80° 对角视场和 4:3，所有分区都按中心量程截断。
未模拟角落量程下降，远处小目标的回波仅反映射线是否命中。
https://look.ams-osram.com/asset/8da17612-465c-40aa-923f-32bbc82cc400/TMF8829-Time-of-flight-sensor.pdf#page=16
以针孔投影近似每区中心射线，只取最近几何交点，按斜距截断。未模拟多回波、
反射率或曝光。DepthStream 可选叠加测距噪声和链路延迟。sample 不推进时钟。
"""
import math

import numpy as np
from perception import rmuc2027_plates as plates


SAMPLE_HZ = 15.
MAX_RANGE = 2.3
FOV_DEG = tuple(math.degrees(2.*math.atan(k*math.tan(math.radians(40.)))) for k in (.8, .6))
# 二代铝件板 CAD 的前摄左右镜头中心平均值。传入实际机型后从外参重新计算。
OFFSET = (.05608412694438869, .00082871272153067, .01911856477543360)


def modeParams(zones):
    """每边分区数对应的标称帧率 Hz、最大斜距 m。"""
    if type(zones) is not int or zones not in (16, 32):
        raise ValueError('expected 16 or 32 zones per side')
    return (30., 5.0) if zones == 16 else (SAMPLE_HZ, MAX_RANGE)


def vector(values):
    a = np.asarray(values, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError('expected a finite 3-vector')
    return a


def boxHits(origin, rays, half):
    """局部系内的盒体交点。相机已进入障碍物时返回零。"""
    parallel = np.abs(rays) < 1.e-12
    inv = 1. / np.where(parallel, 1., rays)
    a = (-half-origin)*inv
    b = (half-origin)*inv
    enter = np.maximum(0., np.where(parallel, -np.inf, np.minimum(a,b)).max(axis=1))
    leave = np.where(parallel, np.where(np.abs(origin) <= half, np.inf, -np.inf),
                     np.maximum(a,b)).min(axis=1)
    return np.where(leave >= enter, enter, np.inf)


class Sensor:
    """首行在上，首列在机体左侧。每区交点 FLU = offset + rays[row,col]*depth。

    mesh.trace 使用单位方向和 ENU 米。boxes 为附加的轴对齐障碍物
    [(中心 ENU, 完整长宽高), ...]。+inf 表示无回波或超量程，未验证该方向净空。
    """

    def __init__(self, mesh, *, sensors=None, fovDeg=FOV_DEG, maxRange=None, boxes=(), zones=32):
        self.mesh = mesh
        self.offset = (np.array(OFFSET) if sensors is None else
                       (vector(sensors['front_left'])+vector(sensors['front_right']))*.5)
        self.lever = self.offset
        self.fovDeg = tuple(fovDeg)
        self.sampleHz, nominalRange = modeParams(zones)
        self.zones = zones
        self.maxRange = nominalRange if maxRange is None else float(maxRange)
        if (len(self.fovDeg) != 2 or not all(0. < value < 180. for value in self.fovDeg)
                or not np.isfinite(self.maxRange) or self.maxRange <= 0.):
            raise ValueError('expected horizontal/vertical field of view in degrees and positive range')
        width, height = np.tan(np.deg2rad(self.fovDeg)*.5)
        grid = ((zones-1)*.5-np.arange(zones))/(zones*.5)
        left, up = np.meshgrid(grid*width, grid*height)
        self.rays = np.stack((np.ones_like(left), left, up), axis=2)
        unit = self.rays.reshape(-1, 3)
        self.unit = unit / np.linalg.norm(unit, axis=1, keepdims=True)
        self.rays.flags.writeable = False
        self.offset.flags.writeable = False
        self.boxes = []
        for center, size in boxes:
            half = vector(size)*.5
            if np.any(half <= 0.):
                raise ValueError('expected positive box dimensions')
            self.boxes.append((vector(center).copy(), half))
        self.plateHalf = np.r_[plates.SIZE, plates.DEPTH]*.5
        self.plateCenters = np.array([p for _,p,_ in plates.layout()])-[0., 0., plates.DEPTH*.5]

    def sample(self, position, rotation):
        """仅用于生成传感器观测。输入 Gazebo 质心 ENU 和机体 FLU→ENU 旋转。"""
        r = rotation.as_matrix() if hasattr(rotation, 'as_matrix') else np.asarray(rotation, dtype=float)
        if (r.shape != (3, 3) or not np.isfinite(r).all() or not np.allclose(r.T@r, np.eye(3), atol=1.e-5)
                or np.linalg.det(r) <= 0.):
            raise ValueError('expected a proper FLU to ENU rotation')
        eye = vector(position)+r@self.offset
        rays = self.unit@r.T
        dist, _ = self.mesh.trace(np.broadcast_to(eye, rays.shape), rays)
        dist = np.asarray(dist, dtype=float)
        if dist.shape != (len(rays),):
            raise ValueError('mesh.trace must return one distance per ray')
        dist = np.where(dist >= 0., dist, np.inf)
        # 静态场地光线网格未包含后装的四块薄板。保留板缝和四周 12 mm 侧面。
        if np.linalg.norm(eye-plates.ORIGIN) <= self.maxRange+np.linalg.norm(plates.HALF)+plates.DEPTH:
            local = rays@plates.BASIS
            for center in self.plateCenters:
                hit = boxHits((eye-center)@plates.BASIS, local, self.plateHalf)
                np.minimum(dist, hit, out=dist)
        for center, half in self.boxes:
            np.minimum(dist, boxHits(eye-center, rays, half), out=dist)
        depth = np.where(dist <= self.maxRange, dist*self.unit[:,0], np.inf)
        return depth.reshape(self.zones, self.zones).astype(np.float32)


class RangeNoise:
    """交叉障碍试验的扰动参数，单位 mm、ms。未做实机标定。"""
    def __init__(self, seed):
        if type(seed) is not int or seed < 0:
            raise ValueError('expected a non-negative integer TMF seed')
        self.rng = np.random.Generator(np.random.PCG64(seed))
        self.meta = dict(seed=seed, generator='PCG64', calibrated=False,
                         sigma_near_mm=15., sigma_far_mm=30., sigma_far_m=MAX_RANGE, dropout=.015,
                         latency_ms=60., jitter_ms=10.,
                         model='linear sigma vs slant range up to sigma_far_m, then constant, independent Gaussian zones, '
                               'uniform frame jitter plus polling delay')

    def measure(self, sensor, depth):
        cfg = self.meta
        if depth.shape != sensor.rays.shape[:2]:
            raise ValueError('depth shape must match TMF mode')
        axial = sensor.unit[:,0].reshape(depth.shape)
        valid = np.isfinite(depth) & (depth>0.)
        distance = np.divide(depth, axial, out=np.zeros(depth.shape), where=valid)
        sigma = (cfg['sigma_near_mm']+(cfg['sigma_far_mm']-cfg['sigma_near_mm'])
                 *np.minimum(distance, cfg['sigma_far_m'])/cfg['sigma_far_m'])
        # 整帧抽样，某个分区是否有回波不影响后续帧的随机序列。
        sampled = distance + self.rng.standard_normal(depth.shape)*sigma*.001
        missing = valid & (self.rng.random(depth.shape)<cfg['dropout'])
        sampled = np.clip(sampled, .001, sensor.maxRange)
        mm = np.where(valid & ~missing, np.rint(sampled*axial*1000), 0).astype('<u2')
        delay = cfg['latency_ms']+self.rng.uniform(-cfg['jitter_ms'], cfg['jitter_ms'])
        mean = float(sigma[valid].mean()) if valid.any() else None
        return mm, delay*.001, mean, int(valid.sum()), int(missing.sum())
