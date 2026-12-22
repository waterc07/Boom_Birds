"""悬停后的场地重定位。输入一幅前视灰度图及预测位姿，不读取飞行轨迹。"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception.rmuc2027_edge_fit import CENTER, FOCAL, LEVER, project


def _likelihood(gray):
    blur = cv2.GaussianBlur(gray, (3, 3), .65)
    edge = cv2.Canny(blur, 14, 34, L2gradient=True)
    y, x = np.nonzero(edge)
    gx, gy = (cv2.Sobel(blur, cv2.CV_32F, i, 1-i)[y, x] for i in (1, 0))
    angle = np.arctan2(gy, gx)
    maps = []
    for j in range(12):
        use = np.abs(np.cos(angle-j*np.pi/12)) > .935
        field = np.full(gray.shape, 255, dtype=np.uint8)
        field[y[use], x[use]] = 0
        dist = cv2.distanceTransform(field, cv2.DIST_L2, 3)
        maps.append(np.minimum(dist, 16.))
    return np.array(maps, dtype=np.float32).ravel()


def _features(edgeMap, pose, cap):
    idx = edgeMap.visible(pose)
    if len(idx) < 50:
        return None
    world, direction = edgeMap.world[idx], edgeMap.direction[idx]
    uv, normal, _, _, _ = project(world, direction, pose)
    angles = np.rint(np.arctan2(normal[:, 1], normal[:, 0])*12/np.pi).astype(int) % 12
    cells = (uv[:, 0]//7 + 92*(uv[:, 1]//7)).astype(int)
    # 对密集轮廓减权，避免一个物体独占得分。
    weights = 1/np.sqrt(np.bincount(cells)[cells])
    if len(world) > cap:
        use = np.linspace(0, len(world)-1, cap).round().astype(int)
        world, weights, angles = world[use], weights[use], angles[use]
    return (np.ascontiguousarray(world.T, dtype=np.float32),
            np.int32(angles*640*480), np.float32(weights/weights.sum()))


def _scores(poses, features, field):
    points, offsets, weight = features
    scores = []
    for batch in np.array_split(poses, 1+len(poses)//300):
        R = Rotation.from_euler("ZYX", batch[:, 3:]).as_matrix().transpose(0, 2, 1)
        base = np.einsum("ijk,ik->ij", R, batch[:, :3]) + LEVER
        local = np.float32(R.reshape(-1, 3)) @ points
        body = local.reshape(len(batch), 3, -1)
        body -= np.float32(base[:, :, None])
        z = body[:, 0]
        focal = np.float32(FOCAL) / np.maximum(z, .25)
        x = np.int32(np.float32(CENTER[0]) - focal*body[:, 1])
        y = np.int32(np.float32(CENTER[1]) - focal*body[:, 2])
        valid = (x >= 0) & (x < 640) & (y >= 0) & (y < 480) & (z >= .4) & (z < 15)
        ids = np.where(valid, y*640+x+offsets, 0)
        scores.append((field[ids]*valid) @ weight)
    return np.concatenate(scores)


def _leaders(poses, scores, count, radius):
    indices = []
    for i in np.argsort(-scores)[:800]:
        if indices:
            delta = poses[indices, :4] - poses[i, :4]
            delta[:, 3] *= 6.
            if np.min(np.sum(delta**2, axis=1)) < radius**2:
                continue
        indices.append(i)
        if len(indices) == count:
            break
    return poses[indices]


def _grid(n, steps):
    return (np.indices(tuple(2*k+1 for k in n)).reshape(len(n), -1).T - n) * steps


def _search(prior, features, distances):
    offset = _grid((5, 5, 1, 8), (.1, .1, .08, np.deg2rad(.8)))
    offset = offset[np.linalg.norm(offset[:, :2], axis=1) < .56]
    poses = np.tile(prior, (len(offset), 1))
    poses[:, :4] += offset
    for k, (sigma, count, radius) in enumerate(((2.8, 14, .16), (1.8, 10, .12),
                                                 (1.25, 6, .09), (1.05, 4, .078))):
        field = np.exp(-.5*(distances/sigma)**2)
        scores = _scores(poses, features, field)
        best = _leaders(poses, scores, count, radius)
        if k == 3:
            return best, field
        grid = _grid((1, 1, 1, 1), (.055, .055, .04, .007))/2**k
        poses = np.repeat(best, len(grid), axis=0)
        poses[:, :4] += np.tile(grid, (len(best), 1))


def relock(edgeMap, gray, prior):
    prior = np.asarray(prior, dtype=np.float64)
    if prior.shape != (6,) or not np.isfinite(prior).all():
        raise ValueError("expected finite xyz, yaw, pitch, roll in metres and radians")
    if gray.shape != (480, 640) or gray.dtype != np.uint8:
        raise ValueError("expected uint8 640x480 mono image")

    def reject(reason):
        return dict(ok=False, pose=None, reason=reason, support=0, residual=None)
    if np.ptp(gray) < 15:
        return reject("contrast")
    features = _features(edgeMap, prior, 560)
    if features is None:
        return reject("occluded")
    distances = _likelihood(gray)
    best, field = _search(prior, features, distances)
    candidates = []
    for seed in best:
        fix = edgeMap.register(gray, seed, wide=True)
        if not fix.ok:
            continue
        pose = seed.copy()
        pose[:4] += fix.update
        delta = pose[:4] - prior[:4]
        if np.linalg.norm(delta[:2]) > .58 or abs(delta[2]) > .18 or abs(delta[3]) > .126:
            continue
        evidence = _features(edgeMap, pose, 1800)
        if evidence is None:
            continue
        score = float(_scores(pose[None, :], evidence, field)[0])
        candidates.append(dict(ok=True, pose=pose, reason="ok", support=int(fix.count),
                               lines=int(fix.lines), residual=float(fix.residual), score=score))
    if not candidates:
        return reject("no_refined_match")
    candidates.sort(key=lambda c: -c["score"])
    top = candidates[0]
    for other in candidates[1:]:
        delta = other["pose"][:4] - top["pose"][:4]
        if np.linalg.norm(delta[:3]) > .14 or abs(delta[3]) > .028:
            top["rival"] = other["score"]
            break
    if (top["score"] < .48 or top["support"] < 80 or top["lines"] < 10
            or top["residual"] > .92):
        return {**top, "ok": False, "pose": None, "reason": "weak_match"}
    if top.get("rival", 0.) >= top["score"] - .04:
        return {**top, "ok": False, "pose": None, "reason": "ambiguous"}
    return top
