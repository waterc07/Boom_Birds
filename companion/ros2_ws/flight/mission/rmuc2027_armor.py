"""27UC 装甲板几何。与网页装甲板练习及场景中的装甲板模型同源。"""
import math

import numpy as np

SLOPE = math.pi / 120.
TILT = math.pi / 12.
LEVELS = (-.132, .072, -.030)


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


def choosePlate(kind, side, position, motion=None, t=0.):
    """基地只有一块中央板。前哨取观察点可见且最正对当前视点的板。"""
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