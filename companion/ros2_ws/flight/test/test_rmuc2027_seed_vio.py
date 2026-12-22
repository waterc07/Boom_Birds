"""State reset contract for the SIH-only OpenVINS helper."""
import json
import os
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_seed_vio import SeedVio, estimateVector, decodeTracks


def test_rotation_order_and_copy():
    rotation = Rotation.from_euler("ZYX", [113, -9, 2], degrees=True).as_matrix()
    velocity = np.array([.12, .03, -.08])
    s = estimateVector(rotation, velocity)
    velocity[:] = 0
    assert np.allclose(Rotation.from_quat(s[:4]).as_matrix(), rotation)
    assert np.allclose(s[4:], [.12, .03, -.08])


@pytest.mark.parametrize("matrix,v", [(np.diag([1, 1, -1]), [0.]*3),
                                      (np.zeros((3, 3)), [0.]*3),
                                      (np.eye(3), [1., np.nan, 0.]),
                                      (np.eye(3), [0., 0.])])
def test_invalid_estimates(matrix, v):
    with pytest.raises(ValueError):
        estimateVector(matrix, v)


@pytest.mark.skipif(not (os.getenv("BB_SEED_EXE") and os.getenv("BB_SEED_CONFIG")),
                    reason="needs the isolated OpenVINS build")
def test_load_is_not_a_visual_update(tmp_path):
    rotation = Rotation.from_euler("ZYX", [123., -7., 2.], degrees=True).as_matrix()
    velocity = np.array([.24, -.01, .03])
    with SeedVio(os.environ["BB_SEED_EXE"], os.environ["BB_SEED_CONFIG"], tmp_path) as node:
        node.resetFromEstimate(rotation, velocity)
        rows = np.zeros((30, 7))
        rows[:, 0] = np.arange(1, 31) / 300
        rows[:, 4:] = rotation.T @ [0., 0., 9.8]
        state = node.feed(.1, None, rows)
        assert state["epoch"] == 1 and state["current"] and state["initialized"]
        assert not state["fresh"] and not state["updates"]
        assert np.allclose([state[k] for k in ("vx", "vy", "vz")], velocity)
        assert np.allclose([state[k] for k in ("x", "y", "z")], [0, 0, 0])
        angles = Rotation.from_quat([state[k] for k in ("qx", "qy", "qz", "qw")]).as_matrix()
        assert np.allclose(angles, rotation)
        for k in range(2, 12):
            rows[:, 0] += .1
            result = node.feed(.1*k, np.zeros((480, 640), np.uint8), rows)
            assert not result["fresh"] and not result["updates"]
        seed = json.loads((tmp_path / "epoch-001/navigator.json").read_text())
        assert seed["t"] == .1
        assert np.allclose(seed["velocity_world"], velocity)
        node.reset()
        assert not node.feed(.1, None, rows - np.array([1,0,0,0,0,0,0]))["initialized"]


def test_track_observations_and_dropouts():
    large = 2**53+1
    current, reply = decodeTracks(f"{large} 3 4 7 1 2".encode(), {})
    assert reply == dict(tracks=[[large, 3., 4.], [7, 1., 2.]], lost_tracks=[], track_status="initial")
    current, reply = decodeTracks(b"7 3.1 2.5 8 0 0", current)
    assert reply == dict(tracks=[[7, 3.1, 2.5, 1., 2.], [8, 0., 0.]],
                         lost_tracks=[large], track_status="tracking")
    assert decodeTracks(b"", current) == ({}, dict(tracks=[], lost_tracks=[7, 8], track_status="lost"))


@pytest.mark.parametrize("raw", [b"1 1", b"-1 2 3", b"1 0 0 1 2 2", b"1 640 0", b"1 2 480", b"1 2 nan"])
def test_invalid_observations(raw):
    with pytest.raises(RuntimeError):
        decodeTracks(raw, {})


@pytest.mark.skipif(not (os.getenv("BB_SEED_EXE") and os.getenv("BB_SEED_CONFIG")),
                    reason="needs the isolated OpenVINS build")
def test_mono_observations_match_camera_coordinates(tmp_path):
    gray = np.random.default_rng(1209).integers(0, 256, size=(480, 640), dtype=np.uint8)
    rows = np.zeros((10, 7))
    rows[:, 6] = 9.81
    with SeedVio(os.environ["BB_SEED_EXE"], os.environ["BB_SEED_CONFIG"], tmp_path) as node:
        def feed(k, image):
            rows[:, 0] = np.arange(10*k-9, 10*k+1)/300.
            return node.feed(k/30., image, rows)
        node.resetFromEstimate(np.eye(3), np.zeros(3))
        seed = feed(1, gray)
        assert seed["track_status"] == "seed" and not seed["tracks"]
        first = feed(2, gray)
        if first["track_status"] == "legacy":
            assert not first["tracks"]
            return
        assert first["track_status"] == "initial"
        assert all(len(p) == 3 for p in first["tracks"])
        moved = feed(3, np.roll(gray, 2, axis=1))
        assert moved["track_status"] == "tracking"
        delta = [p[1]-p[3] for p in moved["tracks"] if len(p)==5]
        assert len(delta)>10 and np.median(delta) == pytest.approx(2., abs=.15)
        blackout = feed(4, np.zeros_like(gray))
        assert not blackout["tracks"] and blackout["track_status"] == "lost"
        assert blackout["lost_tracks"] == sorted(row[0] for row in moved["tracks"])
        assert feed(5, None)["track_status"] == "imu_only"
        node.reset()
        assert all(len(p) == 3 for p in feed(1, gray)["tracks"])
