"""27UC 装甲板几何与机载前视定位。与网页装甲板练习及场景中的装甲板模型同源。

plates/choosePlate 的 motion 仅用于飞后真值评分或离线几何复核，不进入攻击控制。
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

SLOPE = math.pi / 120.
TILT = math.pi / 12.
LEVELS = (-.132, .072, -.030)
FRONT_FOCAL = 365.323744
FRONT_CENTER = np.array([325.498234, 243.068563])
ARMOR_HEIGHT = {'base': .125, 'outpost': .123}
ARMOR_MIN_RANGE = .25
ARMOR_MAX_RANGE = 6.
ARMOR_LOCK_HITS = 1  # 一个通过距离/姿态校验的检测框即算定位成功。
ARMOR_LOCK_GAP = .6
ARMOR_LOCK_SPREAD = .6
ARMOR_FRESH = .6


def _cross(a, b):
    return np.cross(a, b)


def _outpostPhase(motion, side, t):
    if not motion:
        return 0.
    stops = motion.get("stops", (180., 180.))
    t = max(0., min(float(t), float(stops[0 if side == "blue" else 1])))
    return float(motion.get("outpost", 0)) * .8 * math.pi * (t * t / 10. if t < 5. else t - 2.5)


def plates(kind, side, motion=None, t=0.):
    """指定阵营、场地系米的板心、正交轴和半尺寸。outpost 板随机构转动。"""
    if side not in ("blue", "red") or kind not in ("base", "outpost"):
        raise ValueError("unknown armor plate")
    if kind == "base":
        sign = 1. if side == 'blue' else -1.
        angle = math.radians(27.5)
        normal = np.array([-sign * math.sin(angle), 0., math.cos(angle)])
        across = np.array([0., sign, 0.])
        center = np.array([11.45864, 0., 1.07081]) if side == "blue" else np.array([-11.46024, .00005, 1.07081])
        return [dict(label=("蓝" if side == "blue" else "红") + "方基地中央板 · 1 号板",
                     center=center, axes=np.column_stack([normal, across, _cross(normal, across)]),
                     normal=normal, half=np.array([.00735, .0705, .0625]))]
    numeric = 1. if side == 'blue' else -1.
    phase = _outpostPhase(motion, side, t)
    up = np.array([0., numeric * math.sin(SLOPE), math.cos(SLOPE)])
    result = []
    for index, level in enumerate(LEVELS):
        angle = phase + index * 2. * math.pi / 3.
        s, c = math.sin(angle), math.cos(angle)
        radial = np.array([numeric * c, numeric * s * math.cos(SLOPE), -s * math.sin(SLOPE)])
        normal = math.cos(TILT) * radial - math.sin(TILT) * up
        across = _cross(up, radial)
        center = np.array([numeric * 3.1, numeric * 3.89414, 1.49]) + radial * .268 + up * level
        result.append(dict(label=("蓝" if side == "blue" else "红") + "方前哨 · " + str(index + 1) + " 号板",
                           center=center, axes=np.column_stack([normal, across, _cross(normal, across)]),
                           normal=normal, half=np.array([.021, .07, .0615])))
    return result


def enemySide(team):
    return "red" if team == "blue" else "blue"


def armorLabel(kind, side):
    if kind not in ("base", "outpost") or side not in ("blue", "red"):
        raise ValueError("unknown armor plate")
    return ("红" if side == "red" else "蓝") + (
        "方基地中央板 · 1 号板" if kind == "base" else "方前哨装甲板")


def localizeArmor(detection, pose, lever, kind, side, stamp):
    """把前视检测框换算为粗定位。只用图像框、曝光姿态和固定板面尺寸。"""
    try:
        if detection.get("kind") != kind or detection.get("side") != side:
            return None
        x, y, w, h = (float(value) for value in detection["box"])
        score = float(detection.get("score", 0.))
        if not (np.isfinite([x, y, w, h, score]).all() and w > 0 and h > 0
                and 0 <= x and 0 <= y and x + w <= 640 and y + h <= 480):
            return None
        pose = np.asarray(pose, dtype=float)
        if pose.shape != (6,) or not np.isfinite(pose).all():
            return None
        distance = FRONT_FOCAL * ARMOR_HEIGHT[kind] / h
        if not ARMOR_MIN_RANGE <= distance <= ARMOR_MAX_RANGE:
            return None
        rotation = Rotation.from_euler('ZYX', pose[3:6]).as_matrix()
        ray = np.array([1., -(x + .5 * w - FRONT_CENTER[0]) / FRONT_FOCAL,
                        -(y + .5 * h - FRONT_CENTER[1]) / FRONT_FOCAL])
        ray = rotation @ ray
        ray /= max(float(np.linalg.norm(ray)), 1e-9)
        camera = pose[:3] + rotation @ np.asarray(lever, dtype=float)
        return dict(label=armorLabel(kind, side), center=camera + ray * distance,
                    range_m=float(distance), score=score, box=(x, y, w, h), stamp=float(stamp))
    except (KeyError, TypeError, ValueError):
        return None


class ArmorTracker:
    """连续前视检测的目标定位。只使用检测框、曝光姿态与固定板面尺寸。"""
    def __init__(self, kind, side):
        if kind not in ("base", "outpost") or side not in ("blue", "red"):
            raise ValueError("unknown armor plate")
        self.kind = kind
        self.side = side
        self.fix = None
        self.locked = False
        self.hits = 0
        self.last = None
        self.seen = 0

    def invalidate(self):
        self.fix = self.last = None
        self.hits = 0
        self.locked = False

    def update(self, stamp, detections, pose, lever):
        if not np.isfinite(stamp) or (self.last is not None and stamp <= self.last):
            return None
        best = None
        for detection in detections or ():
            fix = localizeArmor(detection, pose, lever, self.kind, self.side, stamp)
            if fix is not None and (best is None or fix['score'] > best['score']):
                best = fix
        if best is None:
            return None
        if self.last is None or stamp - self.last > ARMOR_LOCK_GAP:
            self.hits = 1
        elif np.linalg.norm(best['center'][:2] - self.fix['center'][:2]) <= ARMOR_LOCK_SPREAD:
            self.hits += 1
        else:
            self.hits = 1
        self.fix = best
        self.last = stamp
        self.seen += 1
        if self.hits >= ARMOR_LOCK_HITS:
            self.locked = True
        return best

    def fresh(self, t, timeout=ARMOR_FRESH):
        return (self.fix is not None and self.last is not None
                and -1e-9 <= t - self.last <= timeout)


def choosePlate(kind, side, position, motion=None, t=0.):
    """离线几何复核用；基地只有一块中央板，前哨取最正对当前视点的板。"""
    options = plates(kind, side, motion, t)
    if kind == "base":
        return 0, options[0]
    position = np.asarray(position, dtype=float)
    def fit(option):
        offset = position - option["center"]
        distance = float(np.linalg.norm(offset))
        return float(offset @ option["normal"]) / max(distance, 1e-9) - .05 * distance
    index = max(range(len(options)), key=lambda i: fit(options[i]))
    return index, options[index]