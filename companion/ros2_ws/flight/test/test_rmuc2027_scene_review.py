"""飞后整景分类器的输入边界、拒识和分数。泛化另用独立航次复核。"""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import scene_review as review


def _card(label):
    return cv2.imread(str(next(review._CARDS.glob(label+'_*.png'))), cv2.IMREAD_GRAYSCALE)


@pytest.mark.parametrize('label',['base','outpost'])
def test_reference_survives_jpeg_and_intensity_change(label):
    gray = cv2.resize(_card(label), (640,480), interpolation=cv2.INTER_NEAREST)
    bgr = cv2.cvtColor(cv2.convertScaleAbs(gray, alpha=.83, beta=14), cv2.COLOR_GRAY2BGR)
    _, jpeg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 78])
    for image in (gray, cv2.imdecode(jpeg, cv2.IMREAD_COLOR)):
        result, score = review.classify(image)
        assert result==label and .95<score<=1.


@pytest.mark.parametrize('image',[
    None, 0, np.empty((0,0),np.uint8), np.zeros((240,320),np.uint8),
    np.zeros((480,640,4),np.uint8), np.zeros((8,8),np.uint8),
    np.zeros((480,640),np.float32), np.full((48,64,3),230,np.uint8),
])
def test_invalid_flat_and_unreadable_photos_are_unknown(image):
    assert review.classify(image)==('unknown',0.)


def test_texture_without_scene_is_rejected():
    noise = np.random.default_rng(419).integers(0, 256, (48,64), dtype=np.uint8)
    assert review.classify(noise)[0]=='unknown'


def test_equal_scene_scores_must_not_break_ties(monkeypatch):
    image = _card('base')
    feature = np.stack([review._descriptor(image)])
    monkeypatch.setattr(review,'_references',lambda:(feature,feature))
    label, score = review.classify(image)
    assert label=='unknown' and score>.99


def test_incomplete_catalog_is_unavailable(monkeypatch,tmp_path):
    monkeypatch.setattr(review,'_CARDS',tmp_path)
    review._references.cache_clear()
    try:
        assert review.classify(np.tile(np.arange(64,dtype=np.uint8),(48,1)))==('unknown',0.)
    finally:
        review._references.cache_clear()
