"""27UC 前视单目 CPU 仿真。只读静态几何和材质颜色，地胶不加载贴图。

g++ -O3 -std=c++17 -fPIC -shared rmuc2027_front_render.cpp -o front.so
g++ -O3 -std=c++17 -march=native -DRMUC_MIN_AREA=2.f -fPIC -shared rmuc2027_front_render.cpp -o select.so
传入 FrontRenderer(library=...) 选择对应库。仅支持本场地导出的静态 STL 和地胶 OBJ。
"""
import ctypes as ct
from pathlib import Path
from threading import Lock
import weakref
import xml.etree.ElementTree as et

import numpy as np

LOCAL = Path.home() / "workspace/Boom_Birds-local"
SDF = LOCAL / "bb_data/rmuc2027-track-20261220-01/flat/world.sdf"
LIBRARY = LOCAL / "bb_build/rmuc2027-recovery-20261220-01/front/front.so"
MODELS = Path(__file__).resolve().parents[2] / "src/boom_birds_sim/assets/rmuc2027/models"
LEVER = np.array([.071, 0., .0144])
STL = np.dtype([("normal", "<3f4"), ("tri", "<f4", (3, 3)), ("attr", "<u2")])
PVC = {"pvc_dark": 79., "pvc_pale": 125.}


def loadObj(path):
    xyz, ids = [], []
    with path.open() as stream:
        for line in stream:
            if line.startswith("v "):
                xyz.append(line.split()[1:4])
            elif line.startswith("f "):
                ids.append([int(s.split("/")[0])-1 for s in line.split()[1:]])
    faces = np.asarray(ids)
    if faces.ndim != 2 or faces.shape[1] != 3 or faces.min() < 0:
        raise ValueError(f"expected triangular OBJ with positive indices: {path}")
    return np.asarray(xyz, dtype=np.float32)[faces]


def sceneFaces(sdf, models=MODELS, venue=True, *, color=False):
    layers = []
    names = {"rmuc2027_terrain"}
    if venue:
        names.add("rmuc2027_venue")
    for model in et.parse(sdf).findall(".//model"):
        name = model.get("name")
        if name not in names:
            continue
        names.remove(name)
        if (model.find("pose") is not None or model.find("link/pose") is not None or
                model.findtext("static") not in ("1", "true")):
            raise ValueError(f"expected static world coordinates for {name}")
        for visual in model.findall("link/visual"):
            label = visual.get("name")
            if visual.find("pose") is not None or visual.find(".//scale") is not None:
                raise ValueError(f"unexpected transform for {label}")
            uri = visual.findtext("geometry/mesh/uri")
            path = models / uri[8:] if uri.startswith("model://") else Path(uri.removeprefix("file://"))
            if label in PVC:
                points = loadObj(path)
                value = PVC[label]
            else:
                count, = np.fromfile(path, dtype="<u4", count=1, offset=80)
                if path.stat().st_size != 84 + int(count)*STL.itemsize:
                    raise ValueError(f"invalid binary STL {path}")
                points = np.fromfile(path, dtype=STL, offset=84)["tri"]
                rgb = np.fromstring(visual.findtext("material/diffuse"), sep=" ")[:3]
                rgb = np.clip(rgb, 0., 1.)**.68
                luma = np.dot(rgb, [.299, .587, .114])
                value = 8. + 235.*(rgb if color else luma)
                if visual.find("material/emissive") is not None:
                    if color:
                        # 发光材质过曝时向同亮度的白色压缩，避免蓝色、红色灯带转灰后过暗。
                        value *= 1.3
                        peak = value.max()
                        if peak > 255.:
                            level = min(255., (8.+235.*luma)*1.3)
                            value = level+(value-level)*((255.-level)/(peak-level))
                        value = -value
                    else:
                        value = -min(255., value*1.3)
            data = np.empty((len(points), 12 if color else 10), dtype=np.float32)
            data[:, :9] = points.reshape(-1, 9)
            data[:, 9:] = value
            layers.append(data)
    if names:
        raise ValueError(f"missing models {sorted(names)}")
    result = np.vstack(layers)
    if not np.isfinite(result).all():
        raise ValueError("nonfinite scene")
    return result


_CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
_SIDES = np.array([[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6],
                   [0, 2, 6, 4], [1, 5, 7, 3]])
_TRIANGLES = _SIDES[:, [0, 1, 2, 2, 3, 0]].reshape(12, 3)


def boxFaces(centers, sizes, color):
    centers, sizes = np.asarray(centers, float), np.asarray(sizes, float)
    if (centers.ndim != 2 or centers.shape[1] != 3 or centers.shape != sizes.shape or
            not np.isfinite(centers).all() or not np.isfinite(sizes).all() or
            (sizes <= 0).any() or (sizes > 1000.).any() or (np.abs(centers) > 1000.).any()):
        raise ValueError("expected Nx3 ENU centers and positive full dimensions")
    points = centers[:, None, :] + .5*_CORNERS*sizes[:, None, :]
    faces = np.empty((12*len(centers), 12 if color else 10), np.float32)
    faces[:, :9] = points[:, _TRIANGLES].reshape(-1, 9)
    faces[:, 9:] = [255., 102., 14.] if color else 138.
    return faces


class FrontRenderer:
    """render(xyz, rotation) 输入机体系原点和 FLU→ENU 旋转，输出 480×640 灰度或 RGB uint8。"""

    def __init__(self, library=LIBRARY, sdf=SDF, *, models=MODELS, venue=True, scale=2, color=False, boxes=()):
        if scale not in (1, 2):
            raise ValueError("scale must be 1 or 2")
        lib = ct.CDLL(str(Path(library).resolve()))
        ptr = ct.c_void_p
        self.color = bool(color)
        suffix = "RGB" if self.color else ""
        try:
            make = getattr(lib, "makeScene"+suffix)
            free = getattr(lib, "freeScene"+suffix)
            self._render = getattr(lib, "renderFrame"+suffix)
        except AttributeError as exc:
            raise RuntimeError(f"missing renderer symbols ({suffix or 'gray'}) in {library}") from exc
        make.argtypes = (ptr, ct.c_int, ct.c_int)
        make.restype = ptr
        free.argtypes = (ptr,)
        free.restype = None
        self._render.argtypes = (ptr, ptr, ptr, ptr)
        self._render.restype = None
        faces = sceneFaces(sdf, Path(models), venue, color=self.color)
        boxes = tuple(boxes)
        if boxes:
            centers, sizes = zip(*boxes)
            faces = np.vstack([faces, boxFaces(centers, sizes, self.color)])
        self.count = len(faces)
        self._lock = Lock()
        self._lib = lib
        self._scene = make(faces.ctypes.data, len(faces), int(scale))
        if not self._scene:
            raise RuntimeError("cannot build scene")
        self._cleanup = weakref.finalize(self, free, self._scene)

    def render(self, xyz, rotation):
        xyz = np.asarray(xyz, dtype=np.float64)
        R = np.asarray(rotation, dtype=np.float64)
        if (xyz.shape != (3,) or R.shape != (3, 3) or not np.isfinite(xyz).all()
                or np.max(np.abs(xyz)) > 1000. or not np.isfinite(R).all()
                or not np.allclose(R.T @ R, np.eye(3), atol=1e-4) or np.linalg.det(R) <= 0):
            raise ValueError("expected finite ENU position (m) and proper rotation")
        eye = np.ascontiguousarray(xyz + R @ LEVER, dtype=np.float32)
        rot = np.ascontiguousarray(R, dtype=np.float32)
        image = np.empty((480, 640, 3) if self.color else (480, 640), dtype=np.uint8)
        with self._lock:
            self._render(self._scene, eye.ctypes.data, rot.ctypes.data, image.ctypes.data)
        return image
