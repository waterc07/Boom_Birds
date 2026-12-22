"""全场独立检索后，用两次曝光之间的相对运动剔除不一致的解。"""
import math

import numpy as np


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _pose(view):
    if view.get('ok') and view.get('pose') is not None:
        pose = np.asarray(view['pose'], dtype=float)
        if pose.ndim == 1 and len(pose) >= 4 and np.isfinite(pose).all():
            return pose[:4]
    return None


def difference(first, last, turn, motion=None):
    """motion 在第一次曝光时的机头水平坐标系表达，分量为前、左、上。"""
    delta = last-first
    if motion is not None:
        x, y, z = motion
        c, s = math.cos(first[3]), math.sin(first[3])
        delta[:3] -= [x*c-y*s, x*s+y*c, z]
    delta[3] = _wrap(delta[3]-turn)
    return delta


def selectPair(views, angle, displacement=None):
    """只复核最新曝光。首解可能错误，保留其余独立候选供后续配对。"""
    j = len(views)-1
    if j < 1 or (last := _pose(views[j])) is None:
        return None
    best = None
    for i in range(j):
        first = _pose(views[i])
        if first is None:
            continue
        turn = angle(i, j)
        if (not math.isfinite(turn) or abs(_wrap(turn)) < .44
                or abs(_wrap(last[3]-first[3])) < .44):
            continue
        motion = displacement(i, j) if displacement is not None else None
        if displacement is not None and (np.shape(motion) != (3,) or not np.isfinite(motion).all()):
            continue
        dx, dy, dz, dyaw = difference(first, last, turn, motion)
        error = max(math.hypot(dx, dy)/.11, abs(dz)/.09, abs(dyaw)/.05)
        if error <= 1. and (best is None or error < best[0]):
            best = (error, i)
    return (best[1], j) if best is not None else None
