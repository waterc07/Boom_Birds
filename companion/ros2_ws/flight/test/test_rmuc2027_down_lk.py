"""输入 100×100 独立图像、陀螺和斜距，不提供几何真值。"""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_down_lk as flow


def randomSurface():
    rng = np.random.default_rng(1529)
    return cv2.GaussianBlur(rng.integers(30, 190, (100, 100), dtype='u1'), (5, 5), 1.)


@pytest.mark.parametrize("u,v", [(0., 2.), (0., -2.), (3., 0.), (-1., 2.)])
def test_known_image_translation(u, v):
    tracker = flow.LK()
    first = randomSurface()
    second = cv2.warpAffine(first, np.float32([[1, 0, u], [0, 1, v]]), (100, 100))
    assert tracker.update(first, 1.3, np.zeros(3), 0.)["quality"] == 0
    state = tracker.update(second, 1.3, np.zeros(3), .04)
    expected = np.array([v, u])*1.3/(flow.FOCAL*.04)
    assert state["velocity_flu"] == pytest.approx(expected, abs=.018)
    assert state["quality"] >= 55


def test_camera_rotation():
    tracker = flow.LK()
    first = randomSurface()
    gyro = np.array([.25, -.17, .4])
    K = np.array([[flow.FOCAL, 0., flow.MID], [0., flow.FOCAL, flow.MID], [0., 0., 1.]])
    turn = Rotation.from_rotvec(.04*gyro*flow.FRD).inv().as_matrix()
    imageTurn = flow.BODY_TO_CV @ turn @ flow.BODY_TO_CV.T
    H = K @ imageTurn @ np.linalg.inv(K)
    second = cv2.warpPerspective(first, H, (100, 100))
    tracker.update(first, 1., gyro, 0.)
    state = tracker.update(second, 1., gyro, .04)
    assert state["flow"] == pytest.approx(gyro[:2], abs=.015)
    assert state["velocity_flu"] == pytest.approx(-np.cross(gyro*flow.FRD, flow.FLOW)[:2], abs=.015)


@pytest.mark.parametrize("height,dt", [(2., .04), (np.inf, .04), (-np.inf, .04), (1., 0.), (1., .2)])
def test_invalid_sample(height, dt):
    tracker = flow.LK()
    first = randomSurface()
    tracker.update(first, 1., np.zeros(3), .04)
    state = tracker.update(first, height, np.zeros(3), dt)
    assert state["quality"] == 0
    assert state["velocity_flu"] is None


def test_no_texture_no_flow():
    tracker = flow.LK()
    blank = np.full((100, 100), 100, np.uint8)
    tracker.update(blank, 1., np.zeros(3), .04)
    state = tracker.update(blank, 1., np.zeros(3), .04)
    assert state["lk_reason"] == "low_contrast"
    assert state["velocity_flu"] is None
    assert state["quality"] == 0


def test_imu_override(monkeypatch):
    from perception.rmuc2027_downward import Downward
    sensor = flow.DownwardLK.__new__(flow.DownwardLK)
    sensor.tracker = flow.LK()
    monkeypatch.setattr(Downward, "sample", lambda *args: dict(distance=1., gyro=np.ones(3), dt=.04))
    monkeypatch.setattr(sensor, "renderFlow", lambda *args: np.zeros((100, 100), np.uint8))
    data = np.array([.03, .04, -.17])
    sample = sensor.sample(0., np.zeros(3), np.eye(3), gyro_frd=data)
    assert np.array_equal(sample["gyro"], data)
    assert sample["quality"] == 0 and sample["velocity_flu"] is None
    with pytest.raises(ValueError):
        sensor.sample(.04, np.zeros(3), np.eye(3), gyro_frd=data[:2])


def test_weak_floor_and_bright_corner():
    rng = np.random.default_rng(1)
    frame = cv2.GaussianBlur(rng.integers(70, 100, (100, 100), dtype="u1"), (3, 3), .8)
    frame[:30, :30] = 205
    shifted = cv2.warpAffine(frame, np.float32([[1, 0, 1], [0, 1, 2]]), (100, 100))
    tracker = flow.LK()
    tracker.update(frame, 2., np.zeros(3), 0.)
    state = tracker.update(shifted, 2., np.zeros(3), .04)
    assert state["quality"] >= 55
    assert state["velocity_flu"] == pytest.approx(np.array([2., 1.])*2./(.04*flow.FOCAL), abs=.035)
