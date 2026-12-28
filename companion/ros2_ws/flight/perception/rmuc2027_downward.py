"""27UC 离线仿真下视组合。MTF-02P 几何光流与斜距，A4 或四板 V1 透视渲染后解码。

传感器 sample 输入为世界系机体质心与 FLU → ENU 旋转。flow、gyro 为
PX4 入端 FRD rad/s，发送积分量前乘以 dt。velocity_flu 从量测反算机体前、左速度。
地面参考 ground 只允许导航端用估计位置调用。噪声和质量分是实验参数。
"""
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception import rmuc2027_plates as plates


FLOW = np.array([-.022209, .000047, -.0305])
RANGE = np.array([-.018, 0., -.0305])
CAMERA = np.array([0., 0., -.0305])
FRD = np.array([1., -1., -1.])
BODY_TO_CV = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
K = np.array([[400., 0., 320.], [0., 400., 240.], [0., 0., 1.]])
CENTER = np.array([1.03237595, 1.03237595, 1.812])
DECK = Rotation.from_euler("z", 45., degrees=True).as_matrix()
CORNER = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
PAPER = CENTER + (CORNER * [.105, .1485, 0.]) @ DECK.T
AXIS = np.array([0., 0., -1.])
FOCAL = 50./np.tan(.733038/2)
SLOPE_OFFSETS = np.array([[x,y,0.] for x in np.arange(-12,13)*.02
                          for y in np.arange(-12,13)*.02 if x*x+y*y<=.0577])
GRID = np.array([[x/FOCAL, y/FOCAL, -1.] for x in range(-32, 33, 16)
                 for y in range(-32, 33, 16)])
GRID /= np.linalg.norm(GRID, axis=1)[:, None]


def printMaster():
    svg = ET.parse(Path(__file__).resolve().parents[4] /
                   "docs/assets/tag36h11-id7-black70mm-a4.svg").getroot()
    image = np.full((1188, 840), 225, np.uint8)
    for rect in svg.findall("{http://www.w3.org/2000/svg}rect"):
        if rect.get("fill") == "black":
            x, y, w, h = (round(float(rect.get(k))*4) for k in ("x", "y", "width", "height"))
            image[y:y+h, x:x+w] = 22
    return image


def leverArm(value):
    offset = np.array(value, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('expected FLU sensor offset in metres')
    return offset


def measureVelocity(flow, gyro, distance, flowOffset=None):
    compensated = (flow-gyro[:2])[::-1]*distance
    return compensated - np.cross(gyro*FRD, FLOW if flowOffset is None else flowOffset)[:2]


class GroundMap:
    """测绘地图上按估计位置查询高度和斜坡。静态面不包含飞行中的障碍物。"""

    rangeOffset = RANGE
    flowOffset = FLOW

    def __init__(self, mesh, station=None, *, center=None, basis=None,
                 rangeOffset=None, flowOffset=None):
        if mesh is None:
            raise ValueError('static terrain is required')
        self.mesh = mesh
        self.station = station
        if station is not None:
            plates.boardIds(station)
        self.rangeOffset = leverArm(RANGE if rangeOffset is None else rangeOffset)
        self.flowOffset = leverArm(FLOW if flowOffset is None else flowOffset)
        fixed = (CENTER, DECK) if station is None else (plates.ORIGIN, plates.BASIS)
        self.center = np.array(fixed[0] if center is None else center, dtype=float)
        self.basis = np.array(fixed[1] if basis is None else basis, dtype=float)
        if (self.center.shape != (3,) or not np.isfinite(self.center).all()
                or self.basis.shape != (3, 3) or not np.allclose(self.basis[:, 2], -AXIS)
                or not np.allclose(self.basis.T @ self.basis, np.eye(3), atol=1.e-5)
                or np.linalg.det(self.basis) < 0):
            raise ValueError('expected horizontal landing deck in ENU')

    def cast(self, origins, directions):
        distance, _ = self.mesh.trace(origins, directions)
        # 旧视觉网格不含单独加载的跨格板。
        center, basis = self.center, self.basis
        dz = directions[:, 2]
        depth = (center[2]-origins[:, 2]) / np.where(dz < -1e-6, dz, -1.)
        deck = (origins + directions*depth[:, None]-center) @ basis
        local = (origins-center) @ basis
        if self.station is None:
            covered = np.all(np.abs(deck[:, :2]) < .15, axis=1)
            over = np.all(np.abs(local[:, :2]) <= .15, axis=1)
        else:
            covered, over = plates.covers(deck), plates.covers(local)
        hit = (dz < -1e-6) & (depth > 0.) & covered
        # SIH 接地会让光心短暂落入 12 mm 实体内。禁止穿板读取后方台体回波。
        inside = (local[:, 2] >= -plates.DEPTH-1.e-9) & (local[:, 2] <= 1.e-9) & over
        closest = np.minimum(distance, np.where(hit, depth, np.inf))
        return np.where(inside, 0., closest)

    def ground(self, xyz, rotation, *, edge_range=None):
        """中心及周边 6 cm 查地图。低空过台阶时用实测中心距排除单个异面邻点。"""
        start = rotation @ self.rangeOffset + xyz
        origins = start + np.array([[0., 0., 0.], [.06, 0., 0.], [-.06, 0., 0.],
                                    [0., .06, 0.], [0., -.06, 0.]])
        axis = -rotation[:, 2]
        distances = self.cast(origins, np.broadcast_to(axis, origins.shape))
        if not np.isfinite(distances).all() or distances[0] < .02 or axis[2] > -.7:
            return np.nan
        if np.ptp(distances) > .06:
            if edge_range is None or not abs(edge_range-distances[0]) <= .025:
                return np.nan
            if not any(np.ptp(np.delete(distances,i))<=.06 for i in range(1,5)):
                return np.nan
        return start[2] + axis[2]*distances[0]

    def uniformFloor(self, xyz, rotation, floor):
        # 机体位置有偏差时，五束射线可能恰好全在台阶另一侧。向外查到 24 cm。
        axis = -rotation[:,2]
        if axis[2]>-.80 or not np.isfinite(floor):
            return False
        start = xyz + rotation@self.rangeOffset
        depth = self.cast(start+SLOPE_OFFSETS,np.broadcast_to(axis,SLOPE_OFFSETS.shape))
        heights = start[2]+axis[2]*depth
        return np.mean(np.abs(heights-floor)<.018)>=.90

    def trackDepth(self, xyz, rotation, tracks, distance):
        """用导航先验投影 LK 内点。射线的参数是沿相机光轴的深度。"""
        if len(tracks)<8 or not .8<distance<4. or rotation[2,2]<.80:
            return None
        origin = xyz+rotation@self.flowOffset
        uv = np.asarray(tracks)[:,2:4]
        rays = np.column_stack(((uv-49.5)/FOCAL,np.ones(len(uv))))@BODY_TO_CV@rotation.T
        lengths = np.linalg.norm(rays,axis=1)
        z = self.cast(np.broadcast_to(origin,rays.shape), rays/lengths[:,None])/lengths
        good = np.isfinite(z) & (z>.20) & (z<6.)
        if good.sum()<max(8,.75*len(tracks)):
            return None
        median = float(np.median(z[good]))
        if (median<distance*1.18 or median>distance*2.2 or
                np.count_nonzero(abs(z-median)<.21*median)<.60*len(tracks)):
            return None
        return median

    def terraceResidual(self, xyz, rotation, distance):
        # 台阶处只接受邻域内唯一、近水平且与惯导高度相容的回波簇。
        axis = -rotation[:,2]
        if axis[2]>-.8 or not .08<distance<6.:
            return None
        offsets = SLOPE_OFFSETS[np.linalg.norm(SLOPE_OFFSETS[:,:2],axis=1)<=.16]
        depth = self.cast(xyz+rotation@self.rangeOffset+offsets,np.broadcast_to(axis,offsets.shape))
        dz = (depth-distance)*axis[2]
        near = dz[np.abs(dz)<.12]
        if len(near)<.20*len(offsets):
            return None
        residual = float(np.median(near))
        if np.mean(np.abs(near-residual)<.012)<.85:
            return None
        return residual

    def slopeMatch(self, xyz, rotation, distance):
        """陡坡上用实测斜距匹配邻域。平台边缘的多解不做水平修正。"""
        axis = -rotation[:,2]
        if axis[2]>-.8 or not .08<distance<6.:
            return None
        start = rotation @ self.rangeOffset + xyz
        offsets = SLOPE_OFFSETS
        depth = self.cast(start+offsets,np.broadcast_to(axis,offsets.shape))
        dz = (depth-distance)*axis[2]
        keep = np.isfinite(dz) & (np.abs(dz)<.055)
        if np.sum(keep)<5:
            return None
        points = offsets[keep,:2]
        weight = np.exp(-.5*((dz[keep]/.035)**2+np.sum(points**2,axis=1)/.10**2))
        if weight.sum()<.55:
            return None
        shift = np.average(points,axis=0,weights=weight)
        z = np.average(dz[keep],weights=weight)
        if np.linalg.norm(shift)>.018:
            along = points@(shift/np.linalg.norm(shift))
            if np.average((along-np.linalg.norm(shift))**2,weights=weight)>.045**2:
                shift[:] = 0.
        return np.r_[shift,z]


class TagDecoder:
    """由校正后灰度图解算板心相对机体的位置和机头相对板前向的偏航角。"""

    def __init__(self, station, *, intrinsic=None, cameraOffset=None, bodyToCamera=None):
        self.station = station
        if station is not None:
            plates.boardIds(station)
        self.intrinsic = np.array(K if intrinsic is None else intrinsic, dtype=float)
        self.cameraOffset = leverArm(CAMERA if cameraOffset is None else cameraOffset)
        self.bodyToCamera = np.array(BODY_TO_CV if bodyToCamera is None else bodyToCamera, dtype=float)
        if (self.intrinsic.shape != (3, 3) or not np.isfinite(self.intrinsic).all()
                or self.intrinsic[0, 0] <= 0 or self.intrinsic[1, 1] <= 0
                or not np.allclose(self.intrinsic[2], [0., 0., 1.])
                or self.bodyToCamera.shape != (3, 3) or not np.isfinite(self.bodyToCamera).all()
                or not np.allclose(self.bodyToCamera.T @ self.bodyToCamera, np.eye(3), atol=1e-5)
                or np.linalg.det(self.bodyToCamera) < 0.):
            raise ValueError('invalid downward camera calibration')
        self.clearTag()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create")
                       else cv2.aruco.DetectorParameters())
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if station is not None:
            # 相邻白边只有数像素，避免亚像素窗口吸附到别的角点。
            self.params.cornerRefinementWinSize = 2
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary, self.params)
                         if hasattr(cv2.aruco, "ArucoDetector") else None)

    def clearTag(self):
        self.visible_ids = self.tag_ids = self.tag_corners = ()
        self.tagHeading = None

    def tagState(self, tag, image):
        if image is None:
            return dict(tag=None, tag_heading=None, tag_ids=(), visible_ids=(),
                        tag_image=None, tag_corners=())
        return dict(tag=tag, tag_heading=self.tagHeading, tag_ids=self.tag_ids,
                    visible_ids=self.visible_ids, tag_image=image, tag_corners=self.tag_corners)

    def _boardPose(self, tv, rotation):
        # 板系 +X 向右、+Y 向前，FLU 机头左转为正。
        forward = rotation.T @ self.bodyToCamera[:, 0]
        if np.hypot(forward[0], forward[1]) > .5:
            self.tagHeading = float(np.arctan2(-forward[0], forward[1]))
        return self.cameraOffset + self.bodyToCamera.T @ tv

    def detect(self, image):
        self.clearTag()
        if image is None:
            return None
        if image.ndim != 2 or image.dtype != np.uint8 or not image.size:
            raise ValueError('expected mono8 Tag image')
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(image, self.dictionary, parameters=self.params)
        else:
            corners, ids, _ = self.detector.detectMarkers(image)
        self.visible_ids = () if ids is None else tuple(map(int, ids.ravel()))
        self.tag_corners = np.asarray(corners, dtype=np.float32).reshape(-1,4,2) if self.visible_ids else ()
        if self.station is not None:
            tv, self.tag_ids, rotation = plates.solve(self.station, corners, self.visible_ids,
                                                     self.intrinsic, withRotation=True)
            return None if tv is None else self._boardPose(tv, rotation)
        if ids is None or np.count_nonzero(ids == 7) != 1:
            return None
        measured = corners[np.argmax(ids == 7)].reshape(4, 2).astype(float)
        if np.linalg.norm(np.roll(measured, -1, axis=0)-measured, axis=1).min() < 16.:
            return None
        ok, rv, tv = cv2.solvePnP(CORNER*.035, measured, self.intrinsic, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not np.isfinite(tv).all() or not .05 <= tv[2, 0] <= 15.:
            return None
        projected = cv2.projectPoints(CORNER*.035, rv, tv, self.intrinsic, None)[0].reshape(4, 2)
        if np.linalg.norm(projected-measured, axis=1).max() > 1.5:
            return None
        self.tag_ids = (7,)
        return self._boardPose(tv[:, 0], cv2.Rodrigues(rv)[0])


class Downward(GroundMap, TagDecoder):
    """传感器仿真。几何光流仅供旧离线对照，LK 入口只渲染测距和图像。"""

    _rangeOnly = False

    def __init__(self, seed=20261220, mesh=None, station=None):
        if mesh is None:
            import raymap
            mesh = raymap.Mesh()
        GroundMap.__init__(self, mesh, station)
        TagDecoder.__init__(self, station)
        self.rng = np.random.default_rng(seed)
        self.previous = None
        if station is None:
            self.paper = printMaster()
        else:
            plates.atlas()

    def tagView(self, xyz, rotation):
        self.clearTag()
        if self.station is not None:
            image = plates.render(xyz + rotation @ CAMERA, BODY_TO_CV @ rotation.T, K, self.cast)
            return (None, None) if image is None else (self.detect(image), image)
        body = (PAPER - xyz) @ rotation - CAMERA
        cv = body @ BODY_TO_CV.T
        if cv[:, 2].min() < .05 or cv[:, 2].max() > 15.:
            return None, None
        points = cv @ K.T
        imageXY = points[:, :2]/points[:, 2:]
        if (imageXY.max(0) < 0.).any() or (imageXY.min(0) > [640., 480.]).any():
            return None, None
        origin = xyz + rotation @ CAMERA
        rays = CENTER + (.035*CORNER) @ DECK.T - origin
        length = np.linalg.norm(rays, axis=1)
        depth = self.cast(np.broadcast_to(origin, rays.shape), rays/length[:, None])
        if np.any(depth < length-.003):
            return None, None
        src = np.float32([[-.5, -.5], [839.5, -.5], [839.5, 1187.5], [-.5, 1187.5]])
        matrix = cv2.getPerspectiveTransform(src, imageXY.astype(np.float32))
        image = cv2.warpPerspective(self.paper, matrix, (640, 480), borderValue=79)
        image = cv2.GaussianBlur(image, (3, 3), .75)
        return self.detect(image), image

    def _range(self, depth):
        return (-np.inf if depth < .02 else np.inf if depth > 6.
                else np.clip(depth + self.rng.normal(0., .003), .02, 6.))

    def sample(self, t, xyz, rotation):
        xyz, rotation = np.asarray(xyz, float), np.asarray(rotation, float)
        if self._rangeOnly:
            origin = xyz + rotation @ self.rangeOffset
            distance = self._range(self.cast(origin[None, :], -rotation[None, :, 2])[0])
            if self._tagPool is not None:
                return dict(distance=distance)
            return dict(distance=distance, **self.tagState(*self.tagView(xyz, rotation)))
        eye = xyz + rotation @ self.flowOffset
        rays = np.vstack([-rotation[:, 2], GRID @ rotation.T])
        origins = np.broadcast_to(eye, rays.shape).copy()
        origins[0] = xyz + rotation @ self.rangeOffset
        hit = self.cast(origins, rays)
        distance = self._range(hit[0])
        depths = -GRID[:, 2]*hit[1:]
        good = np.isfinite(depths) & (depths > .08) & (depths < 8.)
        if np.isfinite(distance):
            good &= np.abs(depths-distance) < max(.06, distance*.16)
        else:
            good[:] = False
        floor = bool(good.sum() >= 19 and np.ptp(depths[good]) < max(.06, .12*distance))
        result = dict(distance=distance, flow=np.zeros(2), gyro=np.zeros(3), quality=0,
                      velocity_flu=None, floor_valid=floor, dt=0., image_t=t,
                      **self.tagState(*self.tagView(xyz, rotation)))
        old = self.previous
        self.previous = (t, eye, rotation.copy(), distance, rays[1:][good]*hit[1:][good, None])
        if old is None:
            return result
        stamp, start, attitude, previousDistance, vectors = old
        dt = t-stamp
        if not .005 <= dt <= .15:
            return result
        gyro = Rotation.from_matrix(attitude.T @ rotation).as_rotvec()/dt * FRD
        result.update(dt=dt, gyro=gyro+self.rng.normal(0., .001, 3))
        if (len(vectors) < 9 or good.sum() < 9 or not np.isfinite([distance, previousDistance]).all()
                or abs(distance-previousDistance) > max(.1, distance*.16)):
            return result
        # 将上一帧地面点投影到当前相机，分离纯旋转引起的像素位移。
        turned = vectors @ rotation @ BODY_TO_CV.T
        now = (vectors + start-eye) @ rotation @ BODY_TO_CV.T
        keep = (turned[:, 2] > .08) & (now[:, 2] > .08)
        if keep.sum() < 9:
            return result
        shift = now[keep, :2]/now[keep, 2:] - turned[keep, :2]/turned[keep, 2:]
        delta = np.median(shift, axis=0)
        if np.linalg.norm(delta)*FOCAL > 20.:
            return result
        flow = delta/dt + gyro[:2] + self.rng.normal(0., .003, 2)
        velocity = measureVelocity(flow, result["gyro"], distance, self.flowOffset)
        result.update(flow=flow, quality=int(230*min(good.sum(), len(shift))/len(GRID)), velocity_flu=velocity)
        return result
