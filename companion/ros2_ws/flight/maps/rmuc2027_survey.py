"""机载静态三角网。净空和测距共用 ENU 米制坐标，不读取仿真世界。"""
import ctypes as ct
import weakref

import numpy as np
from scipy.spatial import cKDTree


def nearest(point, faces):
    q = faces-point
    edges = np.roll(q, -1, axis=1)-q
    u = np.clip(-(q*edges).sum(2)/np.maximum((edges*edges).sum(2), 1.e-24), 0., 1.)
    distance = np.min(((q+u[:,:,None]*edges)**2).sum(2))
    normal = np.cross(edges[:,0], edges[:,1])
    norm2 = (normal*normal).sum(1)
    inside = (norm2 > 1.e-24) & ((np.cross(q, edges)*normal[:,None]).sum(2).min(1) >= 0.)
    if inside.any():
        plane = (q[inside,0]*normal[inside]).sum(1)**2/norm2[inside]
        distance = min(distance, plane.min())
    return np.sqrt(distance)


class Survey:
    def __init__(self, triangles, library):
        faces = np.ascontiguousarray(triangles, dtype='f8')
        if (faces.ndim != 3 or faces.shape[1:] != (3,3) or not 0 < len(faces) < 2**30
                or not np.isfinite(faces).all()):
            raise ValueError('invalid surveyed triangles')
        centers = faces.mean(1)
        small = np.max(np.sum((faces-centers[:,None])**2, axis=2), axis=1) <= .25
        self.index = cKDTree(centers[small])
        self.small, self.large = faces[small], faces[~small]
        self.lo, self.hi = self.large.min(1), self.large.max(1)
        self.cache = {}
        lib = ct.CDLL(str(library))
        ptr = ct.c_void_p
        lib.buildMesh.argtypes = [ptr, ptr, ct.c_int]
        lib.buildMesh.restype = ptr
        lib.freeMesh.argtypes = [ptr]
        lib.freeMesh.restype = None
        lib.traceMesh.argtypes = [ptr, ptr, ptr, ct.c_int, ptr, ptr]
        lib.traceMesh.restype = None
        tags = np.zeros(len(faces), np.uint8)
        self.mesh = lib.buildMesh(faces.ctypes.data, tags.ctypes.data, len(faces))
        self.lib = lib
        self.close = weakref.finalize(self, lib.freeMesh, self.mesh)

    def trace(self, origins, directions):
        a, b = (np.ascontiguousarray(x, dtype='f8') for x in (origins, directions))
        if not self.close.alive or a.ndim != 2 or a.shape[1] != 3 or b.shape != a.shape:
            raise ValueError('invalid rays or closed survey')
        distance = np.empty(len(a))
        tags = np.empty(len(a), np.uint8)
        self.lib.traceMesh(self.mesh, a.ctypes.data, b.ctypes.data, len(a),
                           distance.ctypes.data, tags.ctypes.data)
        return distance, tags.astype(bool)

    def nearby(self, point):
        cell = tuple(np.round(point/.15).astype(int))
        if cell not in self.cache:
            center = np.array(cell)*.15
            # 半个栅格对角线 0.130 m，净空查询半径 0.28 m。
            r = .411
            small = self.small[self.index.query_ball_point(center, r+.5)]
            large = self.large[np.all((self.lo <= center+r) & (self.hi >= center-r), axis=1)]
            faces = np.concatenate((small, large))
            self.cache[cell] = faces, faces.min(1), faces.max(1)
        return self.cache[cell]

    def margin(self, point, guard, supported):
        if supported:
            raise ValueError('survey does not exempt supporting surfaces')
        faces, lo, hi = self.nearby(point)
        use = np.all((lo <= point+.28) & (hi >= point-.28), axis=1)
        distance = min(.28, nearest(point, faces[use])) if use.any() else .28
        return distance-guard-.110
