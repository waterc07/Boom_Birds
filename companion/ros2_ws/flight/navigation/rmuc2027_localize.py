#!/usr/bin/env python3
"""27UC 仿真单帧粗定位。输入固定内参的原始 PNG 和离线三维参考库。

Localizer(mapDir, mode) 构建一次索引，重复调用 localize(image, rig)。
p 为场地坐标系下的机体位姿，旋转按 ZYX 顺序。拒绝时 p 为 None。
verified 要求 fused 已接受且至少有两个不同的参考视图支持。
conservative 要求 raw、verified 均接受，且融合前后水平差 ≤0.25 m、航向差 ≤3°。
这是离线开发门限，不用于飞控。
结构模式只剔除建图时标记的 PVC 特征。融合门限来自开发集，不能保证排除误匹配。

可选 heading_check 仅作离线对照，假设机体原点近似不动且相对航向已知。
python3 -sB rmuc2027_localize.py --map kp --mode full --rig mono --image v0.png --plus45 vp.png --minus45 vm.png
"""

import argparse
from collections import Counter
from itertools import combinations
import json
import math
from pathlib import Path
import struct
from zipfile import BadZipFile

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


K = np.array([[365.323744, 0, 325.498234], [0, 365.323744, 243.068563], [0, 0, 1.]])
OPTICAL_TO_BODY = np.array([[0., 0, 1], [-1, 0, 0], [0, -1, 0]])
OFFSETS = {"left": np.array([.071, .03391538, .0144]), "mono": np.array([.071, 0., .0144])}
POSE_ORDER = ["x_m", "y_m", "z_m", "yaw_deg", "pitch_deg", "roll_deg"]
MODES = ("structure", "full")
REF_COUNT = 320


def _readReference(path, mode):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"expected a regular reference file: {path}")
    with np.load(path, allow_pickle=False) as data:
        desc, xyz, points, structure = (data[k] for k in ("desc", "xyz", "points", "structure"))
    count = desc.shape[0] if desc.ndim else 0
    if (desc.shape != (count, 128) or desc.dtype != np.float32
            or xyz.shape != (count, 3) or xyz.dtype != np.float64
            or points.shape != (count, 2) or points.dtype != np.float64
            or structure.shape != (count,) or structure.dtype != np.bool_
            or not all(np.isfinite(a).all() for a in (desc, xyz, points))
            or np.any(desc < 0) or np.any(desc > 1)
            or np.any(points < 0) or np.any(points >= [640, 480])):
        raise ValueError(f"invalid reference arrays: {path}")
    take = structure if mode == "structure" else slice(None)
    return desc[take], xyz[take], points[take]


def _features(image):
    path = Path(image)
    if path.suffix.lower() != ".png" or not path.is_file():
        raise ValueError("expected a PNG file")
    data = path.read_bytes()
    # 在解码前检查 PNG 签名、IHDR、宽高和位深，不缩放或重设内参。
    if (len(data) < 25 or not data.startswith(b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR")
            or struct.unpack_from(">IIB", data, 16) != (640, 480, 8)):
        raise ValueError("expected a 640x480 8-bit PNG")
    raw = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
    if raw is None or raw.shape != (480, 640):
        raise ValueError("cannot decode PNG")
    if raw.min() == raw.max():
        return None, None
    adjusted = cv2.createCLAHE(3., (8, 8)).apply(raw)
    sift = cv2.SIFT_create(nfeatures=1150, contrastThreshold=.012, edgeThreshold=12)
    keys, desc = sift.detectAndCompute(adjusted, None)
    if not keys:
        return None, None
    return np.sqrt(desc / (desc.sum(1, keepdims=True) + 1e-9)), np.array([k.pt for k in keys])


def _matches(matcher, desc, points, refDesc, refPoints):
    pairs = matcher.knnMatch(desc, refDesc, k=2)
    ranked = sorted((a.distance / b.distance, a.queryIdx, a.trainIdx)
                    for a, b in pairs if a.distance < .80 * b.distance and a.distance < .63)
    # 每个 4×4 像素格在查询图和参考图中各最多使用一次。
    usedQuery, usedRef = set(), set()
    query, train = [], []
    for _, i, j in ranked:
        src = tuple(points[i] // 4)
        dst = tuple(refPoints[j] // 4)
        if src in usedQuery or dst in usedRef:
            continue
        usedQuery.add(src)
        usedRef.add(dst)
        query.append(i)
        train.append(j)
    return query, train


def _sigma(local, rotation):
    """独立 2 px 扰动下的局部水平标准差估计，单位 m。"""
    x, y, z = local.T
    jac = np.zeros((len(local), 2, 3))
    jac[:, 0, 0] = jac[:, 1, 1] = 1 / z
    jac[:, 0, 2] = -x / z**2
    jac[:, 1, 2] = -y / z**2
    skew = np.zeros((len(local), 3, 3))
    skew[:, 0, 1], skew[:, 1, 0] = -z, z
    skew[:, 0, 2], skew[:, 2, 0] = y, -y
    skew[:, 1, 2], skew[:, 2, 1] = -x, x
    matrix = np.concatenate([jac @ rotation, jac @ skew], axis=2).reshape(-1, 6) * K[0, 0]
    if np.linalg.cond(matrix) > 1e6:
        return math.inf
    cov = np.linalg.inv(matrix.T @ matrix) * 4.
    return math.sqrt(cov[0, 0] + cov[1, 1])


def _recover(xyz, uv, offset, seed):
    cv2.setRNGSeed(seed)
    ok, rvec, tvec, mask = cv2.solvePnPRansac(
        xyz, uv, K, None, iterationsCount=360, reprojectionError=3.5,
        confidence=.999, flags=cv2.SOLVEPNP_AP3P)
    if not ok or mask is None or len(mask) < 7:
        return None
    mask = mask.ravel()
    for _ in range(2):
        rvec, tvec = cv2.solvePnPRefineLM(xyz[mask], uv[mask], K, None, rvec, tvec)
        rotation = cv2.Rodrigues(rvec)[0]
        local = xyz @ rotation.T + tvec.ravel()
        proj = local @ K.T
        err = np.linalg.norm(proj[:, :2] / (proj[:, 2:] + 1e-12) - uv, axis=1)
        mask = np.flatnonzero((local[:, 2] > .05) & (local[:, 2] < 15) & (err <= 3.25))
        if len(mask) < 7:
            return None
    attitude = rotation.T @ OPTICAL_TO_BODY.T
    body = -(rotation.T @ tvec.ravel()) - attitude @ offset
    if (not np.isfinite(body).all() or abs(body[0]) > 14.15
            or abs(body[1]) > 8.15 or not -.3 < body[2] < 5.0):
        return None
    yaw, pitch, roll = Rotation.from_matrix(attitude).as_euler("ZYX", degrees=True)
    if max(abs(roll), abs(pitch)) > 28:
        return None
    area = cv2.contourArea(cv2.convexHull(uv[mask].astype(np.float32)))
    if area < 1400 or len(mask) < .17 * len(xyz):
        return None
    sigma = _sigma(local[mask], rotation)
    if not math.isfinite(sigma) or sigma > .48:
        return None
    pose = [float(value) for value in (*body, yaw % 360, pitch, roll)]
    return dict(p=pose, inliers=len(mask),
                median=float(np.median(err[mask])), sigma=sigma, mask=mask)


def _wrap(angle):
    return (angle + 180) % 360 - 180


def _raw(solutions):
    if not solutions:
        return dict(p=None, reason="no_consensus")
    best = solutions[0]
    p = best["p"]
    for alt in solutions[1:]:
        if alt["inliers"] < .75 * best["inliers"]:
            continue
        q = alt["p"]
        if math.dist(p[:2], q[:2]) > 1. or abs(_wrap(p[3] - q[3])) > 15:
            return dict(p=None, reason="ambiguous")
    return dict(p=p, reason="accepted")


def _near(p, q):
    return (math.dist(p[:3], q[:3]) <= .9
            and all(abs(_wrap(p[i] - q[i])) <= 10. for i in range(3, 6)))


def _fuse(solutions):
    if not solutions:
        return dict(p=None, reason="no_consensus")
    ordered = sorted(solutions, key=lambda s: (-s["inliers"], s["median"], s["ref"]))
    pts = [s["p"] for s in ordered]
    keys = [{s["q"][i] for i in s["mask"]} for s in ordered]
    groups = [{j for j, q in enumerate(pts) if _near(p, q)} for p in pts]

    def support(group):
        return len(set().union(*(keys[i] for i in group)))

    scores = [support(group) for group in groups]
    best = max(range(len(pts)), key=lambda i: (scores[i], len(groups[i])))
    members = groups[best]
    rival = max(support(group - members) for group in groups)
    info = dict(refs=[ordered[i]["ref"] for i in sorted(members)], support=scores[best], rival=rival)
    if rival >= .75 * scores[best]:
        return dict(info, p=None, reason="conflict")
    if len(members) == 1 and ordered[best]["median"] > 1.5:
        return dict(info, p=None, reason="weak_singleton")

    # 同一查询内点的票在命中的参考视图间平分，角度先绕中心展开。
    counts = Counter(key for i in members for key in keys[i])
    weights = {}
    for i in sorted(members):
        s = ordered[i]
        votes = sum(1 / counts[key] for key in sorted(keys[i]))
        weights[i] = votes / (max(1., s["median"]) * max(.1, s["sigma"]))
    anchor = pts[best]

    def component(i, k):
        return pts[i][k] if k < 3 else anchor[k] + _wrap(pts[i][k] - anchor[k])

    mean = [sum(w * component(i, k) for i, w in weights.items()) / sum(weights.values())
            for k in range(6)]
    mean[3] %= 360
    return dict(info, p=mean, reason="accepted")


def _verified(fused):
    if fused["reason"] != "accepted":
        return dict(p=None, reason=fused["reason"])
    if len(set(fused["refs"])) < 2:
        return dict(p=None, reason="single_reference")
    return dict(p=list(fused["p"]), reason="accepted")


def _conservative(raw, verified):
    # verified 通过时，其位姿就是 fused.p。
    if raw["reason"] != "accepted":
        return dict(p=None, reason="raw_" + raw["reason"])
    if verified["reason"] != "accepted":
        return dict(p=None, reason="verified_" + verified["reason"])
    a, b = raw["p"], verified["p"]
    if math.dist(a[:2], b[:2]) > .25 or abs(_wrap(a[3] - b[3])) > 3.:
        return dict(p=None, reason="fusion_disagreement")
    return dict(p=list(b), reason="accepted")


def headingCheck(center, plus45, minus45):
    """按 0°、+45°、-45° 传入同一机位的三个 localize() 结果，只取 fused.p。

    离线假设机体原点近似不动且相对航向已知。允许俯仰、横滚变化。
    返回首对一致观测的 x、y、z、中心航向，不改写单帧结果，不用于飞控。
    """
    observations = []
    for result, turn in ((center, 0), (plus45, 45), (minus45, -45)):
        pose = result["fused"]["p"]
        if pose is None:
            continue
        p = np.asarray(pose, dtype=float)
        if p.shape != (6,) or not np.isfinite(p).all():
            raise ValueError("expected a finite six-component fused pose")
        observations.append((turn, p[:3], (float(p[3]) - turn) % 360))

    info = dict(pose_order=POSE_ORDER[:4], offline_only=True)
    for (i, xyzA, yawA), (j, xyzB, yawB) in combinations(observations, 2):
        if np.linalg.norm(xyzA - xyzB) <= .45 and abs(_wrap(yawA - yawB)) <= 4:
            xyz = np.mean([xyzA, xyzB], axis=0)
            yaw = (yawA + _wrap(yawB - yawA) / 2) % 360
            return dict(info, pair_deg=[i, j], p=[*xyz, yaw], reason="accepted")
    reason = "insufficient_views" if len(observations) < 2 else "inconsistent_views"
    return dict(info, pair_deg=[], p=None, reason=reason)


class Localizer:
    """每个实例固定一套地图和模式。图像文件名不参与检索。"""

    def __init__(self, mapDir, mode):
        if mode not in MODES:
            raise ValueError(f"invalid mode: {mode}")
        self.mode = mode
        paths = sorted(Path(mapDir).glob("r*.npz"))
        if [p.stem for p in paths] != [f"r{i:03d}" for i in range(REF_COUNT)]:
            raise ValueError(f"expected r000.npz through r{REF_COUNT - 1:03d}.npz")
        self.refs = [_readReference(path, mode) for path in paths]
        counts = [len(d) for d, _, _ in self.refs]
        if sum(counts) < 8 or max(counts) < 7:
            raise ValueError("insufficient map features")
        self.mapping = np.repeat(np.arange(len(counts)), counts)
        self.scale = np.maximum(80, counts)**.35
        self.corpus = np.ascontiguousarray(np.concatenate([d for d, _, _ in self.refs]))
        cv2.setRNGSeed(2027)
        self.index = cv2.flann_Index(self.corpus, dict(algorithm=1, trees=5))

    def _search(self, desc, points, offset):
        indices, dist = self.index.knnSearch(desc, 8, params=dict(checks=78))
        weights = np.maximum(0, 1 - np.sqrt(dist) / .66)**2
        votes = np.bincount(self.mapping[indices.ravel()], weights=weights.ravel(),
                            minlength=len(self.refs)) / self.scale
        matcher = cv2.BFMatcher(cv2.NORM_L2)
        solutions = []
        for i in np.argsort(-votes, kind="stable")[:16]:
            refDesc, xyz, refPoints = self.refs[i]
            if votes[i] <= 0 or len(refDesc) < 7:
                continue
            query, train = _matches(matcher, desc, points, refDesc, refPoints)
            if len(train) < 7:
                continue
            solution = _recover(xyz[train], points[query] + .5, offset, 10001 + int(i))
            if solution:
                solution.update(ref=f"r{i:03d}", q=query)
                solutions.append(solution)
        solutions.sort(key=lambda s: (-s["inliers"], s["median"]))
        return solutions

    def localize(self, image, rig):
        if rig not in OFFSETS:
            raise ValueError(f"invalid camera rig: {rig}")
        desc, points = _features(image)
        solutions = [] if desc is None else self._search(desc, points, OFFSETS[rig])
        raw = _raw(solutions)
        fused = _fuse(solutions)
        verified = _verified(fused)
        return dict(mode=self.mode, rig=rig, pose_order=POSE_ORDER,
                    nfeatures=0 if desc is None else len(desc), candidates=len(solutions),
                    raw=raw, fused=fused, verified=verified,
                    conservative=_conservative(raw, verified))


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def main(argv=None):
    parser = _Parser(description=__doc__, allow_abbrev=False,
                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--map", type=Path, required=True, help="含 r000.npz 至 r319.npz 的目录")
    parser.add_argument("--image", type=Path, required=True, help="640×480 原始 PNG")
    parser.add_argument("--plus45", type=Path, help="同一机位相对主帧 +45° 的 PNG，与 --minus45 同用")
    parser.add_argument("--minus45", type=Path, help="同一机位相对主帧 -45° 的 PNG，与 --plus45 同用")
    parser.add_argument("--rig", choices=tuple(OFFSETS), required=True)
    parser.add_argument("--mode", choices=MODES, required=True)
    try:
        args = parser.parse_args(argv)
        if (args.plus45 is None) != (args.minus45 is None):
            parser.error("--plus45 and --minus45 must be supplied together")
        cv2.setNumThreads(1)
        model = Localizer(args.map, args.mode)
        result = model.localize(args.image, args.rig)
        if args.plus45 is not None:
            plus = model.localize(args.plus45, args.rig)
            minus = model.localize(args.minus45, args.rig)
            result["heading_check"] = headingCheck(result, plus, minus)
        print(json.dumps(result, allow_nan=False))
    except (OSError, EOFError, ValueError, TypeError, KeyError, BadZipFile, cv2.error,
            np.linalg.LinAlgError) as exc:
        reject = dict(p=None, reason="error")
        failure = dict(error=str(exc), raw=reject, fused=reject, verified=reject,
                       conservative=reject)
        print(json.dumps(failure, ensure_ascii=False))
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
