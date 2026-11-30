"""前视检测可视化：在彩色图上画 YOLO 框，供 GUI/录屏预览使用。

只依赖 NumPy：检测端不需要 OpenCV 也能出预览图。
"""
import numpy as np


DETECTED = (96, 222, 128)
REJECTED = (255, 190, 96)


def annotate(image, boxes, *, thickness=2, color=DETECTED, rejected=REJECTED, accepted=0):
    """在 bgr 图像副本上画检测框。

    ``accepted`` 之前的框用 ``color``（已配深度、参与引导），其余用 ``rejected``。
    """
    out = np.array(image, dtype=np.uint8, copy=True)
    if out.ndim != 3 or out.shape[2] != 3:
        return out
    height, width = out.shape[:2]
    for index, box in enumerate(boxes):
        values = [float(v) for v in box[:4]]
        x0, y0, x1, y1 = (int(round(v)) for v in values)
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(width, x1), min(height, y1)
        if x1 - x0 < 2 or y1 - y0 < 2:
            continue
        edge = max(1, min(thickness, (min(x1 - x0, y1 - y0) - 1)//2 or 1))
        rgb = color if index < accepted else rejected
        out[y0:y0 + edge, x0:x1] = rgb
        out[y1 - edge:y1, x0:x1] = rgb
        out[y0:y1, x0:x0 + edge] = rgb
        out[y0:y1, x1 - edge:x1] = rgb
    return out


def latestBoxes(candidateLimit, boxes):
    """与检测节点一致的框选择：超过候选上限时一律不显示，避免误导。"""
    return list(boxes) if 0 < len(boxes) <= candidateLimit else []
