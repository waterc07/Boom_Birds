"""飞行台读取轨迹、评分、叠图与事件。"""
import csv
from functools import lru_cache
import json
import math
import re


TEXT = {'id', 'stage', 'lk_reason', 'tag_ids', 'visible_ids', 'target_ids', 'team', 'observation_side', 'observation_mode', 'observation_scene', 'observation_note', 'ulog_sha256', 'pose_sha256'}


def scalar(key, value):
    if key in ('movers', 'ego_path'):
        return json.loads(value) if value else []
    if key in TEXT:
        return value
    if not value:
        return None
    try:
        x = float(value)
    except ValueError:
        return value
    return (int(x) if x.is_integer() else x) if math.isfinite(x) else None


def regular(path):
    return path.is_file() and path.resolve() == path


def read_text(path):
    return path.read_text(encoding='utf-8', errors='replace') if regular(path) else ''


@lru_cache(maxsize=8192)
def track_sample(path):
    # 遥测的 vio_tracks 属于异步返回帧，图上计数只读该图的同名检测记录。
    meta = json.loads(read_text(path))
    count = meta['count']
    if type(count) is not int or count < 0:
        raise ValueError('invalid track count')
    return count, meta.get('t')


def overlay_labels(path, overlays=None):
    result = {}
    for line in read_text(path).splitlines():
        try:
            item = json.loads(line)
            frame = item['frame']
            labels = [o['kind'] for o in item['detections']]
            if type(frame) is int and frame>0 and all(k in ('outpost','base') for k in labels):
                result[frame] = labels
                if overlays is not None:
                    overlays[frame] = item
        except (KeyError, ValueError, TypeError, AttributeError):
            continue  # 录制中可能只写了半行。
    return result


def plate_boxes(record, track_t):
    # 同帧号的异步识别结果还须与 VIO 使用同一次曝光。旧记录缺时间戳时只显示原叠图。
    stamp = record.get('stamp')
    if not all(type(t) in (float,int) and math.isfinite(t) for t in (stamp,track_t)):
        return None
    if abs(stamp-track_t)>1.e-6:
        return None
    boxes = []
    for obj in record['detections']:
        box = obj.get('box')
        if (not isinstance(box,list) or len(box)!=4 or
                not all(type(x) in (float,int) and math.isfinite(x) for x in box)):
            return None
        x,y,w,h = box
        if not (0<=x<x+w<=640 and 0<=y<y+h<=480):
            return None
        side = obj.get('side')
        boxes.append([*box,side if side in ('red','blue') else None])
    return boxes


@lru_cache(maxsize=2048)
def deck_overlay(folder, frame):
    # 仅缓存写入完成的同帧结果。None 可能是写入中的 JSON，下一次轮询重试。
    if __package__:
        from .down_view import deck_flow
    else:
        from down_view import deck_flow
    result = deck_flow(folder,frame)
    if result is None:
        raise ValueError('no registered flow')
    return result


def read_rows(path, offset=0):
    # CSV 每行一个样本。仿真正在写入时，未换行的尾记录留给下一次请求。
    lines = read_text(path).splitlines(keepends=True)
    if lines and not lines[-1].endswith('\n'):
        lines.pop()
    if not lines:
        return 0, []
    if offset > len(lines)-1:
        offset = 0
    records = csv.DictReader([lines[0], *lines[1+offset:]])
    return offset, [{k: scalar(k, v) for k, v in row.items() if k and k != 'run_path'}
                    for row in records if None not in row and None not in row.values()]


def score(path, source):
    return next((r for r in read_rows(path)[1] if r.get('id') == source), {})


def events(folder, flight_log):
    try:
        result = json.loads(read_text(folder/'events.json'))
        if isinstance(result, list):
            return result
    except ValueError:
        pass
    changes = []
    for line in flight_log.splitlines():
        match = re.fullmatch(r'(\d+\.\d+)\s+([a-z_]+)\s*([a-z_0-9]*)', line)
        if match:
            changes.append([float(match[1]), match[2], match[3]])
    return changes
