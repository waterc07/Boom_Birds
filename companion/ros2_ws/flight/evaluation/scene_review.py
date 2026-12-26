"""27UC 飞后照片复核。仅比较整幅仿真场景与参考缩略图，不输出局部位置。"""
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np


_CARDS = Path(__file__).resolve().parents[1]/'assets/scene_cards'
_CLASSES = ('base', 'outpost')
_SIZE = (64, 48)
_MIN_SCORE = .78
_MIN_MARGIN = .10


def _pool(image):
    return cv2.resize(image, (12, 9), interpolation=cv2.INTER_AREA).ravel()


def _descriptor(thumb):
    pixels = thumb.astype(np.float32)
    mean = _pool(pixels)
    contrast = np.sqrt(np.maximum(0., _pool(pixels*pixels) - mean*mean))
    vectors = [mean, contrast]
    for dx, dy in ((1, 0), (0, 1)):
        gradient = cv2.Sobel(pixels, cv2.CV_32F, dx, dy)
        vectors.append(_pool(cv2.blur(np.abs(gradient), (5, 5))))
    parts = []
    for values, weight in zip(vectors, (.35, .25, .20, .20)):
        delta = values-values.mean()
        parts.append(delta * (weight**.5/max(float(np.linalg.norm(delta)), 1.e-5)))
    return np.concatenate(parts)


@lru_cache(maxsize=1)
def _references():
    banks = []
    for label in _CLASSES:
        bank = []
        for path in sorted(_CARDS.glob(label+'_*.png')):
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.shape != _SIZE[::-1]:
                return ()
            bank.append(_descriptor(gray))
        if not bank:
            return ()
        banks.append(np.stack(bank))
    return tuple(banks)


def classify(image):
    """输入 uint8 灰度或 BGR 照片，返回场景和最高相似度。分数不等于识别概率。"""
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8:
        return 'unknown', 0.
    if image.ndim not in (2, 3) or (image.ndim == 3 and image.shape[2] != 3):
        return 'unknown', 0.
    height, width = image.shape[:2]
    if width < _SIZE[0] or height < _SIZE[1] or 3*width != 4*height:
        return 'unknown', 0.
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    thumb = cv2.resize(gray, _SIZE, interpolation=cv2.INTER_AREA)
    if thumb.std() < 8.:
        return 'unknown', 0.
    banks = _references()
    if not banks:
        return 'unknown', 0.
    query = _descriptor(thumb)
    scores = [float(np.clip((bank @ query).max(), 0., 1.)) for bank in banks]
    best = max(scores)
    if best < _MIN_SCORE or best-min(scores) < _MIN_MARGIN:
        return 'unknown', best
    return _CLASSES[scores.index(best)], best
