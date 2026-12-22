"""Packet contract for WSL OpenVINS front camera. Run the live integration with the two environment paths."""
import os
from pathlib import Path
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_live_vio import LiveVio, encodePacket, decodeState


def test_correct_timestamp_without_mutation():
    rows = np.array([[0, 0, 0, 0, 0, 0, 9.8], [0.0666666667, 0, 0, 0, 0, 0, 9.8]])
    image = np.arange(640 * 480, dtype=np.uint8).reshape(480, 640)[:, ::-1]
    packet = encodePacket(0.066666667, image, rows, -1.)
    assert struct.unpack_from("<dII", packet) == (0.066666667, 2, 640 * 480)
    assert struct.unpack_from("<d", packet, 16 + 56)[0] == 0.066666667
    assert rows[-1, 0] == 0.0666666667
    assert packet[16 + 112:] == image.tobytes()


@pytest.mark.parametrize("stamp", [0.5, 1.01, float("nan")])
def test_invalid_timestamp(stamp):
    with pytest.raises(ValueError):
        encodePacket(1, None, np.array([[stamp] * 7]), 0.5)


def test_no_camera_has_no_payload():
    rows = np.array([[1, 0, 0, 0, 0, 0, 9.8]])
    packet = encodePacket(1, None, rows, -1.)
    assert len(packet) == 16 + 56
    assert struct.unpack_from("<dII", packet) == (1, 1, 0)
    with pytest.raises(ValueError):
        encodePacket(1, np.zeros((480, 640, 3), dtype=np.uint8), rows, 0.5)


def test_unavailable_pose_never_recycled():
    state = decodeState(b"1 1 0 0 0 8 20 0.2", 1, 2)
    assert state["epoch"] == 2 and state["initialized"]
    assert not state["fresh"] and not state["current"] and state["x"] is None
    with pytest.raises(RuntimeError):
        decodeState(b"1 1 0 1 0 8 20 0.2", 1, 2)
    with pytest.raises(RuntimeError):
        decodeState(b"1 1 0 0 0 8 20 0.2", 1.1, 2)


@pytest.mark.skipif(not all(os.getenv(name) for name in ("BB_LIVE_VIO_EXE", "BB_LIVE_VIO_CONFIG")),
                    reason="requires compiled WSL helper and matching front mono configuration")
def test_real_static_reinit_and_loss(tmp_path):
    image = np.random.default_rng(15573).integers(0, 256, size=(480, 640), dtype=np.uint8)
    with LiveVio(os.environ["BB_LIVE_VIO_EXE"], os.environ["BB_LIVE_VIO_CONFIG"], tmp_path) as vio:
        for epoch, stride in enumerate([20, 30]):
            if epoch:
                vio.reset()
            for i in range(0, 901, stride):
                samples = np.zeros((stride if i else 1, 7))
                samples[:, 0] = np.arange(i + 1 - len(samples), i + 1) / 300
                samples[:, 6] = 9.8
                state = vio.feed(i / 300, image if i < 900 else None, samples)
                assert state["epoch"] == epoch
                if not i:
                    assert not state["initialized"]
                if i == 900 - stride:
                    assert state["initialized"] and state["current"]
            assert state["initialized"] and state["x"] is None and not state["fresh"]
    vio.close()
    with pytest.raises(RuntimeError):
        vio.feed(4, None, samples)
