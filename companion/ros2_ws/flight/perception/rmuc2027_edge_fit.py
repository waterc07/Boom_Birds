"""Local registration of the 27UC CAD edges to a front camera, with a VIO prior."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

FOCAL = 365.323744
CENTER = np.array([325.498234, 243.068563])
LEVER = np.array([.071, 0, .0144])


def project(world, direction, pose):
    """Return pixels, edge normal, projection Jacobian w.r.t. XYZ and yaw (rad)."""
    rot = Rotation.from_euler('ZYX', pose[3:]).as_matrix()
    delta = world - pose[:3]
    body = delta @ rot - LEVER
    depth = np.maximum(body[:, 0:1], .05)
    slope = body[:, 1:] / depth
    jac = FOCAL / depth[:, :, None] * (rot.T[1:] - slope[:, :, None]*rot.T[0])
    tangent = -np.einsum('ijk,ik->ij', jac, direction)
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    norm = np.linalg.norm(normal, axis=1)
    normal /= np.maximum(norm, 1e-6)[:, None]
    pos = np.einsum('ij,ijk->ik', normal, jac)
    yaw = pos[:, 1]*delta[:, 0] - pos[:, 0]*delta[:, 1]
    return CENTER - FOCAL*slope, normal, np.column_stack((pos, yaw)), body[:, 0], norm


def tiltJacobian(world, jac, pose):
    """ZYX 欧拉角，俯仰轴为 Rz·Y，横滚轴为 Rz·Ry·X。"""
    tangent = np.cross(world-pose[:3], jac[:,:3])
    pitch = tangent @ np.array([-np.sin(pose[3]),np.cos(pose[3]),0.])
    roll = tangent @ Rotation.from_euler('ZYX',pose[3:]).as_matrix()[:,0]
    return np.column_stack((jac,pitch,roll))


@dataclass
class Fix:
    ok: bool = False
    reason: str = 'no_edges'
    update: object = None
    count: int = 0
    lines: int = 0
    structure: int = 0
    markings: int = 0
    residual: float = np.inf
    sigma: float = np.inf
    matches: object = None
    tilt: object = None


class EdgeMap:
    def __init__(self, path, mesh, subset='both'):
        with np.load(path) as data:
            a, b, kind = data['a'], data['b'], data['kind']
        allow = np.isin(kind, {'both': [0, 1], 'markings': [1], 'structure': [0]}[subset])
        a, b, self.kind = a[allow], b[allow], kind[allow]
        length = np.linalg.norm(b-a, axis=1)
        if not len(a) or not (length > 0).all() or not np.isfinite(length).all():
            raise ValueError('empty or invalid segment map')
        steps = np.maximum(3, np.ceil(length / .085).astype(int))
        self.ids = np.repeat(np.arange(len(a)), steps)
        u = (np.arange(len(self.ids)) + .5 - np.repeat(steps.cumsum()-steps, steps)) / steps[self.ids]
        self.world = a[self.ids] + (b-a)[self.ids]*u[:, None]
        self.direction = ((b-a) / length[:, None])[self.ids]
        self.mesh = mesh

    def visible(self, pose):
        uv, _, _, z, norm = project(self.world, self.direction, pose)
        keep = np.flatnonzero((z > .45) & (z < 14.9) & (norm > 12)
                              & ((uv > 3) & (uv < [636, 476])).all(axis=1))
        if not len(keep):
            return keep
        eye = pose[:3] + Rotation.from_euler('ZYX', pose[3:]).apply(LEVER)
        rays = self.world[keep] - eye
        length = np.linalg.norm(rays, axis=1)
        distance, _ = self.mesh.trace(np.broadcast_to(eye, rays.shape), rays / length[:, None])
        return keep[distance >= length - .025]

    def forImage(self, gray):
        # 一次重定位对同一帧做多次候选配准。KD 树只在本次检索内复用。
        from copy import copy
        frame = copy(self)
        frame._image = gray
        frame._prepared = self._prepare(gray)
        return frame

    @staticmethod
    def _prepare(gray):
        # Use geometry and gradient direction only. No descriptors or PVC keypoints.
        img = cv2.GaussianBlur(gray, (3, 3), .65)
        edges = cv2.Canny(img, 14, 34, L2gradient=True)
        y, x = np.nonzero(edges)
        if len(x) < 20:
            return None
        pixels = np.column_stack((x+.5, y+.5))
        tree = cKDTree(pixels)
        grad = np.column_stack([cv2.Sobel(img, cv2.CV_32F, i, 1-i)[y, x] for i in (1, 0)])
        grad /= np.maximum(1, np.linalg.norm(grad, axis=1))[:, None]
        return x,y,pixels,tree,grad

    def register(self, gray, prior, wide=False, *, rangeAided=False):
        if gray.shape != (480, 640) or not np.isfinite(prior).all():
            raise ValueError('Expected 640x480 front image and finite FLU pose')
        idx = self.visible(prior)
        if len(idx) < 20:
            return Fix(reason='occluded')
        prepared = self._prepared if getattr(self,'_image',None) is gray else self._prepare(gray)
        if prepared is None:
            return Fix()
        x,y,pixels,tree,grad = prepared
        pose = prior.copy()
        reg = np.diag(1 / np.square([.09, .09, .07, .014] if wide else [.045, .045, .035, .006]))
        if rangeAided:
            # 高度受测距约束。允许相机相对估计姿态有小角度误差，避免把倾斜拟合成高度漂移。
            reg = np.diag(1 / np.square([.09 if wide else .045]*2+
                                        [.004, .014 if wide else .006, .009, .009]))
        ids = self.ids[idx]
        radii = ([12., 10., 8., 7.] if wide else []) + [6., 5., 4., 3.5, 3.]
        for radius in radii:
            uv, normal, jac, _, _ = project(self.world[idx], self.direction[idx], pose)
            # Find nearby, similarly oriented image edges. One vote per image cell.
            dist, nn = tree.query(uv, k=10, distance_upper_bound=radius)
            nn = np.minimum(nn, len(pixels)-1)
            orient = np.abs(np.einsum('ijk,ik->ij', grad[nn], normal))
            score = np.where(orient > .934, dist + (1.-orient)*15, np.inf)
            j = score.argmin(axis=1)
            selected = np.flatnonzero(np.isfinite(score.min(axis=1)))
            if len(selected) < 20:
                return Fix(reason='few_neighbors')
            selected = selected[np.argsort(score[selected, j[selected]])]
            point = nn[selected, j[selected]]
            cells = x[point]//4 + (y[point]//4)*160
            selected = selected[np.unique(cells, return_index=True)[1]]
            point = nn[selected, j[selected]]
            gap = pixels[point]-uv[selected]
            residual = np.einsum('ij,ij->i', gap, normal[selected])
            # Reduce support from isolated points along projected edges.
            line = ids[selected]
            inlier = (np.bincount(line)[line] >= 2) & (np.abs(residual) < radius)
            if inlier.sum() < 20:
                return Fix(reason='fragmented')
            choice = selected[inlier]
            line = line[inlier]
            error = residual[inlier]
            weight = (1 - (error / radius)**2)**2
            J = jac[choice]
            if rangeAided:
                J = tiltJacobian(self.world[idx[choice]], J, pose)
            H = (J.T * weight) @ J
            dim = len(reg)
            correction = np.linalg.solve(H + 4*reg, J.T @ (weight*error) - 4*reg@(pose[:dim]-prior[:dim]))
            pose[:dim] += correction
        innovation = pose[:4] - prior[:4]
        marking = np.count_nonzero(self.kind[line])
        distinct = len(np.unique(line))
        sigma = np.sqrt(np.linalg.eigvalsh(np.linalg.pinv(H)[:3, :3])[-1])*3
        rms = np.sqrt(np.average(error**2, weights=weight))
        span = np.ptp(uv[choice], axis=0)
        reason = 'ok'
        if rangeAided and np.linalg.norm(pose[4:]-prior[4:]) > .029:
            reason = 'tilt'
        elif len(line) < 30 or distinct < 6 or min(span) < 45 or max(span) < 130:
            reason = 'coverage'
        elif np.linalg.matrix_rank(H) < len(reg) or sigma > .105 or rms > 1.15:
            reason = 'conditioning'
        elif np.linalg.norm(innovation[:3]) > (.18 if wide else .085) or abs(innovation[3]) > .027:
            reason = 'innovation'
        return Fix(reason == 'ok', reason, innovation, len(line), distinct, len(line)-marking,
                   marking, rms, sigma, (uv[choice], self.kind[line]), pose[4:].copy() if rangeAided else None)
