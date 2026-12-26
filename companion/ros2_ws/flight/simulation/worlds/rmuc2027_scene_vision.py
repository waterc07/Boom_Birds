"""从 Gazebo server SDF 读取传感器几何。导航地图只用 mesh.static。"""
import ctypes as ct
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
import weakref
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from simulation.sensors.rmuc2027_fast_front import FastFront
from simulation.sensors.rmuc2027_front_render import PVC, SDF, loadObj, sceneFaces
from simulation.rmuc2027_sim_runtime import SceneMesh

FIELD_MODELS = ('rmuc_outpost_blue', 'rmuc_outpost_red', 'rmuc_dart_blue',
                'rmuc_dart_red', 'rmuc_energy')


class _Mesh(SceneMesh):
    def __init__(self, lib, faces, pvc):
        self.lib = lib
        ptr = ct.c_void_p
        lib.buildMesh.argtypes = (ptr, ptr, ct.c_int)
        lib.buildMesh.restype = ptr
        lib.freeMesh.argtypes = (ptr,)
        lib.freeMesh.restype = None
        lib.traceMesh.argtypes = (ptr, ptr, ptr, ct.c_int, ptr, ptr)
        lib.traceMesh.restype = None
        triangles = np.ascontiguousarray(faces[:, :9], dtype=np.float64)
        mask = np.ascontiguousarray(pvc, dtype=np.uint8)
        self.count = len(triangles)
        self.pvcCount = int(mask.sum())
        if not self.count or mask.shape != (self.count,):
            raise ValueError('empty mesh or invalid PVC mask')
        vertices = triangles.reshape(-1, 3)
        lo, hi = vertices.min(axis=0), vertices.max(axis=0)
        self.center, self.half = (hi+lo)*.5, (hi-lo)*.5
        self.handle = lib.buildMesh(triangles.ctypes.data, mask.ctypes.data, self.count)
        if not self.handle:
            raise RuntimeError('cannot build field mesh')
        self.release = weakref.finalize(self, lib.freeMesh, self.handle)


def _sdf(model, venue=None):
    root = ET.Element('sdf')
    world = ET.SubElement(root, 'world')
    world.append(model)
    if venue is not None:
        world.append(venue)
    return BytesIO(ET.tostring(root))


def _load(lib, model):
    # sceneFaces 按 SDF 顺序拼接。PVC 仅标记地胶，不能用材质明暗区分。
    faces = sceneFaces(_sdf(model), venue=False)
    pvc = np.zeros(len(faces), np.uint8)
    start = 0
    for visual in model.findall('link/visual'):
        path = Path(visual.findtext('geometry/mesh/uri').removeprefix('file://'))
        if visual.get('name') in PVC:
            count = len(loadObj(path))
            pvc[start:start+count] = 1
        else:
            count = (path.stat().st_size-84)//50
        start += count
    if start != len(faces):
        raise ValueError('inconsistent scene layers')
    return _Mesh(lib, faces, pvc)


def _bounds(a):
    if a.strides[0] == 0:
        return a[0].tolist(), a[0].tolist()
    # 光流一次 10000 条射线，按列归约避免逐行 min/max。
    return ([float(c.min()) for c in a.T], [float(c.max()) for c in a.T])


def _intersects(origins, directions, limit, lo, hi):
    # 在任意 t ≥ 0，全部射线都落在 [o_min+t*d_min, o_max+t*d_max]。
    # 求此区间可能与模型 AABB 重合的公共 t，空集才跳过该模型。
    near, far = 0., limit
    for i in range(3):
        upper = hi[i]-origins[0][i]
        lower = lo[i]-origins[1][i]
        slow, fast = directions[0][i], directions[1][i]
        if slow > 0:
            far = min(far, upper/slow)
        elif slow < 0:
            near = max(near, upper/slow)
        elif upper < 0:
            return False
        if fast > 0:
            near = max(near, lower/fast)
        elif fast < 0:
            far = min(far, lower/fast)
        elif lower > 0:
            return False
        if far < near:
            return False
    return True


class FieldMesh:
    def __init__(self, lib, world, terrain):
        self.static = _load(lib, terrain)
        self.count, self.pvcCount = self.static.count, self.static.pvcCount
        self.parts = {}
        self.poses = ()
        for name in FIELD_MODELS:
            model = world.find(f"model[@name='{name}']")
            if model is None:
                continue
            if len(model.findall('link')) != 1 or model.find('link').get('name') != 'moving':
                raise ValueError(f'expected single moving link in {name}')
            # 机构 STL 已在模型局部系。世界位姿只从 Gazebo 同帧观测读取。
            local = ET.Element('model', name='rmuc2027_terrain')
            ET.SubElement(local, 'static').text = 'true'
            local.append(model.find('link'))
            self.parts[name] = _load(lib, local)

    def setPoses(self, poses):
        snapshot = []
        for name, (xyz, rotation) in poses.items():
            if name not in self.parts:
                raise ValueError(f'unknown field part {name}')
            p, r = np.array(xyz, float), np.array(rotation, float)
            if r.shape == (4,):
                r = Rotation.from_quat(r).as_matrix()
            if (p.shape != (3,) or not np.isfinite(p).all() or r.shape != (3, 3)
                    or not np.allclose(r.T @ r, np.eye(3), atol=1.e-5) or np.linalg.det(r) <= 0):
                raise ValueError(f'invalid pose for {name}')
            mesh = self.parts[name]
            center = p + r @ mesh.center
            half = np.abs(r) @ mesh.half + 1.e-6
            snapshot.append((mesh, p, r, (center-half).tolist(), (center+half).tolist()))
        self.poses = tuple(snapshot)

    def trace(self, origins, directions):
        dist, pvc = self.static.trace(origins, directions)
        poses = self.poses
        if not poses or not len(dist):
            return dist, pvc
        origins = np.asarray(origins, dtype=float)
        directions = np.asarray(directions, dtype=float)
        ob, db = _bounds(origins), _bounds(directions)
        far = float(dist.max())
        for mesh, p, r, lo, hi in poses:
            if not _intersects(ob, db, far, lo, hi):
                continue
            if origins.strides[0] == 0:
                origin = np.broadcast_to((origins[0]-p) @ r, origins.shape)
            else:
                origin = (origins-p) @ r
            local, _ = mesh.trace(origin, directions @ r)
            nearer = local < dist
            dist[nearer] = local[nearer]
            pvc[nearer] = False
        return dist, pvc


def loadScene(mesh, front, scene, *, boxes=(), scale=2, radar=None, radarOut=None):
    """输入 ray/fast 动态库路径或实例。GPU 提供前视时传 front=None。"""
    world = ET.parse(Path(scene)/'world.sdf').find('world')
    terrain = world.find("model[@name='rmuc2027_terrain']")
    if terrain is None:
        raise ValueError('missing rmuc2027_terrain')
    lib = mesh.lib if isinstance(mesh, SceneMesh) else ct.CDLL(str(mesh))
    rays = FieldMesh(lib, world, terrain)
    if front is None:
        return rays, None
    venue = world.find("model[@name='rmuc2027_venue']")
    if venue is None:
        venue = ET.parse(SDF).find("world/model[@name='rmuc2027_venue']")
    library = front._lib._name if isinstance(front, FastFront) else front

    def renderScene():
        return FastFront(library, _sdf(terrain, venue), color=getattr(front, 'color', True),
                         scale=scale, boxes=boxes)

    if radar is not None:
        from simulation.worlds.rmuc2027_radar_scene import addRadar
        if radarOut is None:
            # FastFront 初始化时复制顶点，构造后不再读网格。
            with TemporaryDirectory(prefix='rmuc-radar-') as tmp:
                addRadar(venue,radar,tmp)
                return rays, renderScene()
        addRadar(venue,radar,radarOut)
    return rays, renderScene()
