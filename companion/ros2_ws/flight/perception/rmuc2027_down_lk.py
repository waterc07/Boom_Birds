"""27UC MTF-02P 100×100 下视图像光流。前端只接收图像、斜距、陀螺及帧间隔。

DownwardLK(mesh=mesh, texture_dir=隔离换胶目录) 复用 Downward 的测距与独立 Tag 相机。
blank=True 仅遮挡光流相机。flow 为 PX4 入端 FRD rad/s，速度为 FLU 前、左 m/s。
"""
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception import rmuc2027_plates as plates
from perception.rmuc2027_downward import (BODY_TO_CV, CENTER, DECK, FLOW, FOCAL, FRD, Downward, TagDecoder,
                              leverArm, measureVelocity)


SIZE = 100
MID = (SIZE-1)/2
YY, XX = np.indices((SIZE, SIZE))
RAYS = np.column_stack((((XX-MID)/FOCAL).ravel(), ((YY-MID)/FOCAL).ravel(),
                        np.ones(SIZE*SIZE))) @ BODY_TO_CV
RAYS /= np.linalg.norm(RAYS, axis=1)[:, None]


class LK:
    """静态表面帧间匹配。用测得的 FRD 角速度补偿旋转，不使用仿真位姿。"""

    def __init__(self, flowOffset=None):
        self.flowOffset = leverArm(FLOW if flowOffset is None else flowOffset)
        self.previous = None
        self.lastStamp = None

    def _sample(self, t, distance, gyroFrd):
        if not np.isfinite(t) or (self.lastStamp is not None and t <= self.lastStamp):
            raise ValueError("expected increasing downward sample times")
        gyro = np.zeros(3) if gyroFrd is None else np.array(gyroFrd, dtype=float)
        if gyro.shape != (3,):
            raise ValueError("expected FRD gyro vector")
        dt = 0. if self.lastStamp is None else t-self.lastStamp
        distance = float(distance)
        if np.isfinite(distance) and not .02 <= distance <= 6.:
            distance = np.nan
        return dt, distance, gyro

    def measure(self, t, image, distance, gyroFrd):
        """以采样时刻计帧间隔。无陀螺的帧只保留测距和原图。"""
        dt, distance, gyro = self._sample(t, distance, gyroFrd)
        result = self.update(image, distance, gyro, dt if gyroFrd is not None else 0.)
        self.lastStamp = t
        result.update(distance=distance, gyro=gyro, image_t=t, dt=dt)
        if gyroFrd is None:
            result['lk_reason'] = 'missing_gyro'
        return result

    def rates(self, t, flowFrd, distance, gyroFrd, quality, dt):
        _, distance, gyro = self._sample(t, distance, gyroFrd)
        flow = np.array(flowFrd, dtype=float)
        if flow.shape != (2,) or not 0 <= quality <= 255 or int(quality) != quality:
            raise ValueError('expected FRD flow pair and uint8 quality')
        good = (gyroFrd is not None and .005 <= dt <= .15 and .08 < distance <= 6.
                and quality > 0 and np.isfinite(gyro).all() and np.isfinite(flow).all())
        # 切回图像输入后重新建轨，不能跨过没有图像的时间段做 LK。
        self.previous = None
        self.lastStamp = t
        return dict(velocity_flu=measureVelocity(flow, gyro, distance, self.flowOffset) if good else None,
                    distance=distance, gyro=gyro, flow=flow, quality=int(quality) if good else 0,
                    image_t=t, dt=dt, lk_count=0, lk_inliers=(),
                    lk_reason='external_flow' if good else 'invalid_flow')

    def update(self, image, distance, gyro, dt):
        if image.shape != (SIZE, SIZE) or image.dtype != np.uint8:
            raise ValueError("expected 100x100 uint8")
        old = self.previous
        self.previous = image.copy(), distance
        result = dict(velocity_flu=None, flow=np.zeros(2), quality=0, lk_count=0,
                      lk_reason="initial", flow_image=image, lk_inliers=())
        if old is None or not .005 <= dt <= .15:
            return result
        before, prevRange = old
        if (not .08 < distance < 8. or not .08 < prevRange < 8.
                or abs(distance-prevRange) > max(.10, .16*distance) or not np.isfinite(gyro).all()):
            result["lk_reason"] = "range_or_gyro"
            return result
        result["lk_reason"] = "low_contrast"
        if min(before.std(), image.std()) < 2.:
            return result
        result["lk_reason"] = "few_tracks"
        # 高处同一画面内有强标线和弱地胶梯度，避免相对阈值压掉弱角点。
        # 近板保留原阈值。低对比度与前后匹配检查不变。
        threshold = .004 if distance > .50 else .02
        uv = cv2.goodFeaturesToTrack(before, 100, threshold, 4, blockSize=5)
        if uv is None or len(uv) < 6:
            return result
        delta = Rotation.from_rotvec(dt*gyro*FRD).as_matrix()
        rays = np.column_stack(((uv[:, 0]-MID)/FOCAL, np.ones(len(uv))))
        rotated = rays @ BODY_TO_CV @ delta @ BODY_TO_CV.T
        if (rotated[:, 2] < .2).any():
            result["lk_reason"] = "rotation"
            return result
        shift = FOCAL*rotated[:, :2]/rotated[:, 2:] + MID
        params = dict(winSize=(13, 13), maxLevel=2, minEigThreshold=.0001)
        initial = shift.astype(np.float32).reshape(-1, 1, 2)
        q, ok, err = cv2.calcOpticalFlowPyrLK(before, image, uv, initial,
                                             flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **params)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(image, before, q, None, **params)
        keep = ((ok[:, 0] == 1) & (ok2[:, 0] == 1) & (err[:, 0] < 10.)
                & (np.linalg.norm(uv[:, 0]-back[:, 0], axis=1) < .55)
                & ((q[:, 0] > 2.) & (q[:, 0] < SIZE-3.)).all(axis=1))
        # 图像膨胀项只用于抑制升降串扰，不给位置积分器输出高度。
        coords = shift[keep]-MID
        displacement = q[keep, 0]-shift[keep]
        result["lk_count"] = len(displacement)
        if len(displacement) < 6:
            return result
        velocity = np.median(displacement, axis=0)
        scale = 0.
        for limit in (2., 1., .7):
            residual = np.linalg.norm(displacement-velocity-scale*coords, axis=1)
            use = residual < limit
            result["lk_count"] = int(use.sum())
            if use.sum() < 6:
                result["lk_reason"] = "inconsistent"
                return result
            x, y = coords[use], displacement[use]
            a, b = x-x.mean(0), y-y.mean(0)
            if np.mean(np.sum(a*a, axis=1)) < 32.:
                result["lk_reason"] = "narrow_support"
                return result
            scale = (a*b).sum()/(a*a).sum()
            velocity = np.median(y-scale*x, axis=0)
        if np.linalg.norm(velocity) > 20.:
            result["lk_reason"] = "large_shift"
            return result
        flow = velocity/(dt*FOCAL) + gyro[:2]
        quality = round(230*min(1., len(x)/20)*min(1., 2*len(x)/len(uv)))
        result.update(velocity_flu=measureVelocity(flow, gyro, distance, self.flowOffset), flow=flow,
                      quality=quality, lk_reason="tracked",
                      lk_inliers=np.column_stack((uv[keep,0][use], q[keep,0][use])))
        return result


class DownInput(TagDecoder):
    """同戳输入，t 秒、斜距 m、帧间平均陀螺 FRD rad/s，图像为校正后 mono8。

    光流相机按 100×100、FOCAL、BODY_TO_CV 整流。Tag 相机独立标定。
    """

    def __init__(self, station=1, *, intrinsic=None, cameraOffset=None, bodyToCamera=None,
                 flowOffset=None):
        super().__init__(station, intrinsic=intrinsic, cameraOffset=cameraOffset,
                         bodyToCamera=bodyToCamera)
        self.tracker = LK(flowOffset)

    def update(self, t, flowImage, distance, gyroFrd, tagImage=None):
        tag = self.detect(tagImage)
        state = self.tracker.measure(t, flowImage, distance, gyroFrd)
        state.update(self.tagState(tag, tagImage))
        return state

    def updateRates(self, t, flowFrd, distance, gyroFrd, quality, dt, tagImage=None):
        """光流模块直接输出角速度时使用。flowFrd 为未扣旋转的 FRD 两轴 rad/s，dt 为积分秒。"""
        tag = self.detect(tagImage)
        state = self.tracker.rates(t, flowFrd, distance, gyroFrd, quality, dt)
        state.update(self.tagState(tag, tagImage))
        return state


def _clock():
    return time.monotonic_ns(), time.thread_time_ns()


class DownwardLK(Downward):
    _rangeOnly = True
    _tagPool = None

    def enableProfile(self, root, stack, workers=None):
        """航点仿真。光流光线在控制线程，独立标签相机只读同一帧场景。"""
        self._times = []
        self._tagPool = stack.enter_context(ThreadPoolExecutor(
            max_workers=1, thread_name_prefix='down-tag', initializer=workers))
        stack.callback(self._finish, root)

    def _finish(self, root):
        self._tagPool = None
        with (root/'down_profile.csv').open('x', newline='') as stream:
            writer = csv.writer(stream)
            names = 'start range trace flow lk join tag render decode'.split()
            writer.writerow(['t']+[name+suffix for name in names for suffix in ('_ns','_cpu_ns')])
            writer.writerows(self._times)

    def detect(self, image):
        if self._tagPool is not None:
            self._renderEnd = _clock()
        return super().detect(image)

    def _tagFrame(self, xyz, rotation):
        start = _clock()
        self._renderEnd = None
        tag, image = self.tagView(xyz, rotation)
        end = _clock()
        return tag, image, (*start, *(self._renderEnd or end), *end)

    def __init__(self, seed=20261220, mesh=None, texture_dir=None, blank=False, station=None):
        super().__init__(seed=seed, mesh=mesh, station=station)
        self.tracker = LK(self.flowOffset)
        self.blank = blank
        self.photoNoise = np.random.default_rng(seed+1)
        if texture_dir is None:
            import raymap
            texture_dir = Path(raymap.__file__).resolve().parents[1]/"isolated_pvc"
        folder = Path(texture_dir)
        self.materials = []
        for shade in ("dark", "pale"):
            path = folder/f"{shade}-albedo.png"
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is None or image.shape != (2048, 4096):
                raise ValueError(path)
            self.materials.append(cv2.GaussianBlur(image, (3, 3), .45))
        # 两张地胶使用相同世界 XY 展开。按浅色面三角形在 UV 纹理图上分区。
        mask = np.zeros((2048, 4096), np.uint8)
        verts = []
        with (folder/"pvc_pale.obj").open() as file:
            for line in file:
                if line.startswith("vt "):
                    u, v = map(float, line.split()[1:3])
                    verts.append([round(u*4096-.5), round((1-v)*2048-.5)])
                elif line.startswith("f "):
                    face = [verts[int(s.split("/")[1])-1] for s in line.split()[1:]]
                    cv2.fillConvexPoly(mask, np.int32(face), 1)
        self.texture = np.where(mask, self.materials[1], self.materials[0])
        del self.materials

    def renderFlow(self, xyz, rotation):
        if self.blank:
            return np.full((SIZE, SIZE), 100, np.uint8)
        origin = xyz + rotation @ self.flowOffset
        rays = RAYS @ rotation.T
        depth, pvc = self.mesh.trace(np.broadcast_to(origin, rays.shape), rays)
        if self._tagPool is not None:
            self._traceEnd = _clock()
        visible = np.isfinite(depth) & (depth <= 8.)
        surface = origin + rays*np.where(visible, depth, 0.)[:, None]
        uv = (surface[:, :2]*[128., -128.] + [2047.5, 1023.5]).reshape(SIZE, SIZE, 2)
        gray = cv2.remap(self.texture, uv.astype('f4'), None, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_WRAP).ravel()
        gray[~pvc] = 181
        gray[~visible] = 48
        center, basis = (CENTER, DECK) if self.station is None else (plates.ORIGIN, plates.BASIS)
        distance = (center[2]-origin[2])/np.minimum(rays[:, 2], -1.e-8)
        pt = (origin + rays*distance[:, None]-center) @ basis
        board = (distance < depth) & (distance > 0.) & (rays[:, 2] < 0.)
        if self.station is None:
            board &= (np.abs(pt[:, 0]) < .15) & (np.abs(pt[:, 1]) < .15)
            x = np.floor(420+pt[:, 0]*4000.).astype(int)
            y = np.floor(594-pt[:, 1]*4000.).astype(int)
            paper = board & (x >= 0) & (x < 840) & (y >= 0) & (y < 1188)
            gray[board] = 78
            gray[paper] = self.paper[y[paper], x[paper]]
        else:
            board &= plates.covers(pt)
            if board.any():
                gray[board] = plates.surfaceGray(pt[board])
        gray[np.minimum(depth, np.where(board, distance, np.inf)) < .08] = 48
        image = cv2.GaussianBlur(gray.reshape(SIZE, SIZE), (3, 3), .6)
        return np.clip(np.round(image+self.photoNoise.normal(0., .8, image.shape)), 0, 255).astype('u1')

    def sample(self, t, xyz, rotation, gyro_frd=None):
        xyz, rotation = np.asarray(xyz, float), np.asarray(rotation, float)
        pending = None
        if self._tagPool is not None:
            start = _clock()
            pending = self._tagPool.submit(self._tagFrame, xyz, rotation)
        try:
            state = super().sample(t, xyz, rotation)
            if pending is not None:
                ranged = self._traceEnd = _clock()
            image = self.renderFlow(xyz, rotation)
            if pending is not None:
                rendered = _clock()
            state.update(self.tracker.measure(t, image, state['distance'], gyro_frd))
        finally:
            if pending is not None:
                tracked = _clock()
                tag, photo, timing = pending.result()
        if pending is not None:
            self._times.append((t, *start, *ranged, *self._traceEnd, *rendered,
                                *tracked, *_clock(), *timing))
            state.update(self.tagState(tag, photo))
        return state
