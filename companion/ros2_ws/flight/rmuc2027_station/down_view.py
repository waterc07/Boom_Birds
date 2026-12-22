"""仅供 27UC 回放。用同帧四机位标签估计板平面，投影独立下视 LK 相机的内点。"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

if __package__:
    from .mission_plan import _plates
else:
    from mission_plan import _plates


# 对应 rmuc2027_downward.K、BODY_TO_CV 和 rmuc2027_down_lk.RAYS。
_K = np.array([[400., 0., 320.], [0., 400., 240.], [0., 0., 1.]])
_FOCAL = 50./math.tan(.733038/2)
_BODY_TO_CV = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])


def _record(path):
    if path.resolve() != path or not path.is_file() or path.stat().st_size > 131072:
        raise ValueError
    data = json.loads(path.read_text(encoding='utf-8'))
    if type(data) is not dict:
        raise ValueError
    return data


def _array(values, shape):
    x = np.asarray(values)
    if x.shape != shape or x.dtype.kind not in 'iuf' or not np.isfinite(x).all():
        raise ValueError
    return x.astype(float)


def _pose(plates, ids, corners):
    # 各板共面。相邻板偏航相差 180°，使用渲染器的角点顺序与板间隙。
    xyz = np.vstack([plates.BLACK_CORNERS[((code-100)//10)*8+code%10] for code in ids])
    xyz = (xyz-plates.ORIGIN) @ plates.BASIS
    uv = _array(corners, (len(ids), 4, 2)).reshape(-1, 2)
    if (uv < 0).any() or (uv >= [640, 480]).any():
        raise ValueError
    ok, rv, tv = cv2.solvePnP(xyz, uv, _K, None)
    if not ok:
        raise ValueError
    r = cv2.Rodrigues(rv)[0]
    err = np.linalg.norm(cv2.projectPoints(xyz, rv, tv, _K, None)[0].reshape(-1, 2)-uv, axis=1)
    if not (r[2, 2] < 0 and (xyz @ r[2]+tv[2, 0] > .05).all() and err.max() <= 1.5):
        raise ValueError
    return r, tv[:, 0]


def _project(pairs, baseline, rotation, translation, plates, boards):
    # 两相机平行。用当前帧平面变换箭头两端，保留 LK 原始像素位移。
    uv = pairs.reshape(-1, 2)
    rays = np.column_stack(((uv-49.5)/_FOCAL, np.ones(len(uv))))
    origin = (baseline-translation) @ rotation
    rays_on_deck = rays @ rotation
    depth = np.divide(-origin[2], rays_on_deck[:, 2], out=np.zeros(len(uv)),
                      where=rays_on_deck[:, 2] < -1.e-6)
    xy = origin[:2]+rays_on_deck[:, :2]*depth[:, None]
    camera = baseline+rays*depth[:, None]
    pixels = camera[:, :2]/np.maximum(camera[:, 2:], .001)*400.+[320., 240.]
    valid = ((depth > .08) & (camera[:, 2] > .05) & (pixels >= 0).all(1)
             & (pixels < [640, 480]).all(1) & (uv >= 0).all(1) & (uv < 100).all(1))
    # 只叠在本帧确实看见标签的板上。两个端点不能跨板或落在板缝。
    offsets = plates.OFFSETS[sorted(boards)]
    inside = (np.abs(xy[:, None]-offsets) <= plates.SIZE/2-.001).all(2)
    keep = valid.reshape(-1, 2).all(1) & inside.reshape(-1, 2, len(boards)).all(1).any(1)
    return pixels.reshape(-1, 4)[keep].round(3).tolist()


def deck_flow(folder: Path, frame: int):
    """返回标签图像素坐标。缺少同帧标定时返回 None，有标定但没有板内匹配时返回空列表。"""
    if type(frame) is not int or not 1 <= frame <= 9999999:
        return None
    try:
        folder = Path(folder).absolute()
        photo = _record(folder/f'tags_{frame:04d}.json')
        lk = _record(folder/f'vectors_{frame:04d}.json')
        for row in (photo, lk):
            if (type(row['frame']) is not int or row['frame'] != frame or type(row['count']) is not int
                    or type(row['t']) not in (int, float) or not math.isfinite(row['t'])):
                return None
        if photo['t'] != lk['t']:
            return None
        sensors = _record(folder/'airframe.json')['sensors_flu_m']
        baseline = _BODY_TO_CV @ (_array(sensors['flow'], (3,))-_array(sensors['down'], (3,)))
        ids, used = photo['visible_ids'], photo['tag_ids']
        plates = _plates()
        if (type(ids) is not list or type(used) is not list or not ids or photo['count'] != len(ids)
                or any(type(k) is not int or k not in plates.TAGS for k in ids+used)
                or len(set(ids)) != len(ids) or len(set(used)) != len(used) or not set(used) <= set(ids)):
            return None
        r, t = _pose(plates, ids, photo['corners'])
        points = lk['inliers']
        if type(points) is not list or len(points) != lk['count'] or (points and lk['lk_reason'] != 'tracked'):
            return None
        mapped = []
        if points:
            mapped = _project(_array(points, (len(points), 4)), baseline, r, t, plates,
                              {(code-100)//10 for code in ids})
        return dict(pairs=mapped, visible=len(ids), used=len(used))
    except (OSError, ValueError, KeyError, TypeError, OverflowError, RuntimeError, RecursionError, cv2.error):
        return None
