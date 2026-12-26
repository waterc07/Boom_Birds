"""仿真回放叠图。坐标均来自当前检测器，记录原图像素，不向估计器回写。"""
import json
from pathlib import Path

import cv2
import numpy as np


# OpenCV BGR
CYAN = (238, 217, 51)
GREEN = (117, 241, 58)
AMBER = (43, 185, 255)
INK = (27, 23, 18)
WHITE = (247, 246, 245)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def caption(image, label, accent):
    w = cv2.getTextSize(label, FONT, .48, 1)[0][0]+24
    cv2.rectangle(image, (8, 8), (8+w, 36), INK, -1)
    cv2.rectangle(image, (8, 8), (11, 36), accent, -1)
    cv2.putText(image, label, (20, 27), FONT, .48, WHITE, 1, cv2.LINE_AA)


def writeOverlay(path, image, **record):
    if not cv2.imwrite(str(path), image):
        raise OSError(path)
    path.with_suffix('.json').write_text(json.dumps(record, separators=(',', ':'), allow_nan=False))


def save_vectors(root, frame, flow, lkres):
    """每根线连接相邻原图中的匹配点。只画通过最后一轮残差检验的 LK 内点。"""
    if flow is None:
        return
    scale = 4
    raw = cv2.resize(flow, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    image = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    reason = lkres.get('lk_reason', 'unavailable')
    pairs = np.asarray(lkres.get('lk_inliers', ())).reshape(-1, 4) if reason == 'tracked' else np.empty((0,4))
    pixels = np.rint((pairs+.5)*scale-.5).astype(np.int32)
    for x, y, u, v in pixels:
        cv2.line(image, (x,y), (u,v), INK, 3, cv2.LINE_AA)
        cv2.arrowedLine(image, (x,y), (u,v), CYAN, 1, cv2.LINE_AA, tipLength=.24)
        cv2.circle(image, (u,v), 2, GREEN, -1, cv2.LINE_AA)
    caption(image, f'LK   {len(pairs)}   {reason}', CYAN if len(pairs) else AMBER)
    writeOverlay(Path(root)/f'vectors_{frame:04d}.png', image, frame=frame, t=lkres.get('image_t'),
                 dt=lkres.get('dt'), count=len(pairs), lk_reason=reason, quality=int(lkres.get('quality', 0)),
                 scale=scale, inliers=pairs.tolist())


def save_tags(root, frame, obs):
    """绿色框是本帧 PnP 采用的 ID，黄色框只表示检出，不判断导航融合结果。"""
    raw = obs.get('tag_image')
    if raw is None:
        return
    image = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    visible = list(map(int, obs.get('visible_ids', ())))
    used = list(map(int, obs.get('tag_ids', ())))
    corners = np.asarray(obs.get('tag_corners', ())).reshape(-1,4,2)
    for code, quad in zip(visible, corners):
        color = GREEN if code in used else AMBER
        poly = np.rint(quad).astype(np.int32)
        cv2.polylines(image, [poly], True, INK, 3, cv2.LINE_AA)
        cv2.polylines(image, [poly], True, color, 1, cv2.LINE_AA)
        cv2.circle(image, tuple(poly[0]), 2, color, -1, cv2.LINE_AA)
        x, y = np.rint(quad.mean(axis=0)).astype(int)
        label = str(code)
        width = cv2.getTextSize(label, FONT, .38, 1)[0][0]
        cv2.rectangle(image, (x-width//2-2,y-6), (x+width//2+2,y+7), INK, -1)
        cv2.putText(image, label, (x-width//2,y+5), FONT, .38, color, 1, cv2.LINE_AA)
    caption(image, f'AprilTag   {len(visible)} detected    {len(used)} PnP', GREEN if used else AMBER)
    writeOverlay(Path(root)/f'tags_{frame:04d}.jpg', image, frame=frame, t=obs.get('image_t'),
                 count=len(visible), visible_ids=visible, tag_ids=used, corners=corners.tolist())


class FrontTracks:
    """按帧维护同一轮 OpenVINS 的像素足迹。断流和重启后不得重用上一轮 ID。"""

    def __init__(self):
        self.epoch = self.t = None
        self.paths = {}

    def update(self, t, state):
        status = 'paused' if state is None else state.get('track_status', 'legacy')
        state = state or {}
        epoch = state.get('epoch')
        if self.epoch != epoch or self.t is None or not 0. < t-self.t <= .25:
            self.paths.clear()
        fresh = abs(state.get('t', t)-t) < 1.e-6
        if not fresh:
            status = 'stale'
        tracks = state.get('tracks', ()) if fresh and status not in ('seed','imu_only') else ()
        paths = {}
        for point in tracks:
            code, u, v = point[:3]
            if len(point) == 5:
                # prev_u、prev_v 是本次 KLT 提供的前帧点。新点无前帧时不补线。
                previous = tuple(point[3:5])
                old = self.paths.get(code, ())
                tail = old if old and old[-1] == previous else (previous,)
            else:
                tail = self.paths.get(code, ())
            paths[code] = tail[-6:]+((u,v),)
        self.t, self.epoch, self.paths = t, epoch, paths
        self.record = dict(t=t, epoch=epoch, track_status=status, count=len(tracks), tracks=tracks,
                           lost_tracks=state.get('lost_tracks', ()) if fresh else (),
                           fresh=bool(state.get('fresh', False) and fresh))

    def save(self, path, bgr):
        path = Path(path)
        image = bgr.copy() if bgr.ndim == 3 else cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
        trails, tips = [], []
        for trail in self.paths.values():
            xy = np.rint(trail).astype(np.int32)
            if len(xy) > 1:
                trails.append(xy)
            tips.append((tuple(xy[-1]), GREEN if len(xy) > 1 else AMBER))
        if trails:
            cv2.polylines(image, trails, False, INK, 3, cv2.LINE_AA)
            cv2.polylines(image, trails, False, CYAN, 1, cv2.LINE_AA)
        for tip, color in tips:
            cv2.circle(image, tip, 3, INK, -1, cv2.LINE_AA)
            cv2.circle(image, tip, 2, color, -1, cv2.LINE_AA)
        if 'radar_pixels' in self.record:
            dots = np.rint(self.record['radar_pixels']).astype(int)
            for uv in dots:
                cv2.circle(image,tuple(uv),5,(255,75,255),1,cv2.LINE_AA)
            cv2.putText(image,'R7',tuple(dots[0]+[-5,-10]),cv2.FONT_HERSHEY_SIMPLEX,
                        .48,(255,75,255),1,cv2.LINE_AA)
        status = self.record['track_status']
        lost = len(self.record['lost_tracks'])
        caption(image, f'VIO   {status}    {len(tips)} pts    {lost} lost', CYAN if tips else AMBER)
        target = path.with_name('tracks_'+path.stem.removeprefix('front_')+'.jpg')
        writeOverlay(target, image, **self.record)


def recordFrame(front, image, capture, state, result, radar, path):
    if not hasattr(front, '_trackOverlay'):
        front._trackOverlay = FrontTracks()
    front._trackOverlay.update(capture[0],state)
    if path:
        raw = cv2.cvtColor(image,cv2.COLOR_RGB2BGR) if image.ndim == 3 else image
        if not cv2.imwrite(str(path),raw):
            raise OSError(path)
        if radar and result[3] is not None:
            front._trackOverlay.record['radar_pixels'] = result[3].pixels.tolist()
        front._trackOverlay.save(path,raw)
        if getattr(front,'review',None) is not None:
            front.review.submit(path,capture[0],raw)
