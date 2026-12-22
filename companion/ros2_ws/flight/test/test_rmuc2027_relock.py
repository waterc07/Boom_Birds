"""前视重定位的投影方向、姿态范围与拒绝契约。"""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation import rmuc2027_relock as module
from perception.rmuc2027_edge_fit import Fix, project


def test_scores_follow_full_perspective():
    points = np.array([[2., .3, .2], [4., -.1, 1.4], [6., .7, .6]])
    poses = np.array([[0., 0., 0., .01, .02, .03], [.2, -.1, .12, -.1, .01, -.03]])
    uv, _, _, _, _ = project(points, np.zeros_like(points), poses[0])
    x, y = uv.astype(int).T
    field = np.zeros((480, 640), dtype=np.float32)
    field[y, x] = 1.
    features = (points.T.astype(np.float32), np.zeros(3, dtype=np.int32), np.ones(3)/3.)
    assert np.allclose(module._scores(poses, features, field.ravel()), [1., 0.])


def test_constant_image_and_occlusion_have_no_pose():
    class Empty:
        def visible(self, pose):
            return []
    image = np.zeros((480, 640), np.uint8)
    result = module.relock(Empty(), image, np.zeros(6))
    assert not result["ok"] and result["pose"] is None
    image[0, 0] = 255
    assert module.relock(Empty(), image, np.zeros(6))["reason"] == "occluded"


def test_invalid_pose_or_image():
    image = np.zeros((480, 640), np.uint8)
    with pytest.raises(ValueError):
        module.relock(None, image, np.full(6, np.nan))
    with pytest.raises(ValueError):
        module.relock(None, image.astype(float), np.zeros(6))


@pytest.mark.parametrize("rival,result", [(.68, "ambiguous"), (.45, "ok")])
def test_conflicting_hypotheses(monkeypatch, rival, result):
    class Stub:
        def register(self, gray, seed, wide):
            return Fix(ok=True, update=np.zeros(4), count=110, lines=16, residual=.55)
    prior = np.array([1., 2., 2.5, 0., 0., 0.])
    other = prior.copy()
    other[0] += .3
    hypotheses = np.vstack([prior, other])
    monkeypatch.setattr(module, "_features", lambda *a: ())
    monkeypatch.setattr(module, "_likelihood", lambda gray: None)
    monkeypatch.setattr(module, "_search", lambda *a: (hypotheses, None))
    monkeypatch.setattr(module, "_scores",
                        lambda poses, *_: [.70 if poses[0, 0] < 1.1 else rival])
    image = np.zeros((480, 640), np.uint8)
    image[0, 0] = 180
    sol = module.relock(Stub(), image, prior)
    assert sol["reason"] == result
    if result == "ok":
        assert np.allclose(sol["pose"], prior)
    else:
        assert not sol["ok"] and sol["pose"] is None

