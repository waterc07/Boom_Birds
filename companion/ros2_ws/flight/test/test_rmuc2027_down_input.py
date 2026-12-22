"""同一帧在渲染器和纯传感器入口的解算结果应相同。"""
from contextlib import ExitStack
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_downward as down
from perception import rmuc2027_plates as plates
from perception.rmuc2027_down_lk import DownInput, DownwardLK, LK


class Empty:
    def trace(self, origins, rays):
        # LK 路径不能再用旧 5x5 几何光流。
        assert len(rays) != 26
        return np.full(len(rays), np.inf), np.zeros(len(rays), bool)


@pytest.mark.parametrize("station,center,yaw", plates.layout())
@pytest.mark.parametrize("parallel", [True, False])
def test_replay_measured_pixels(station, center, yaw, parallel, tmp_path):
    reader = DownInput(station)
    assert not hasattr(reader, "mesh")
    sim = DownwardLK.__new__(DownwardLK)
    down.Downward.__init__(sim, station=station, mesh=Empty())
    sim.tracker = LK()
    frame = np.random.default_rng(33).integers(20, 235, (100, 100), dtype=np.uint8)
    frame = cv2.GaussianBlur(frame, (5, 5), 1.)
    turn = np.deg2rad(31.)
    rotation = Rotation.from_euler("ZYX", [yaw+turn, .02, -.04]).as_matrix()
    with ExitStack() as stack:
        if parallel:
            sim.enableProfile(tmp_path, stack)
        for i in range(2):
            sim.renderFlow = lambda *_: np.roll(frame, i, axis=1)
            t = .04*i
            source = sim.sample(t, center+[.01, .015, .25], rotation, np.zeros(3))
            measured = reader.update(t, source['flow_image'], source['distance'],
                                     source['gyro'], source['tag_image'])
            assert set(source) == set(measured)
            for key in measured:
                assert np.array_equal(measured[key], source[key]), key
            assert 'floor_valid' not in measured
            assert measured['tag_heading'] == pytest.approx(turn, abs=np.deg2rad(.8))
            assert rotation @ measured['tag'] == pytest.approx([-.01, -.015, -.25], abs=.004)
        assert measured['quality'] >= 55
    missing = reader.update(.08, frame, 1., None)
    assert missing['tag_heading'] is missing['tag'] is missing['velocity_flu'] is None
    assert missing['tag_ids'] == missing['visible_ids'] == ()


def test_measured_flow_and_out_of_order_packets():
    reader = DownInput()
    gyro = np.array([.12, .21, -.01])
    rate = [.22, .41]
    measured = reader.updateRates(1., rate, 1.5, gyro, 137, .01)
    expected = np.array([.30, .15])-np.cross(gyro*down.FRD, down.FLOW)[:2]
    assert measured['velocity_flu'] == pytest.approx(expected)
    assert measured['quality'] == 137
    for bad in (1., .8, np.nan):
        with pytest.raises(ValueError):
            reader.updateRates(bad, rate, 1.5, gyro, 137, .01)
    frame = np.zeros((100, 100), np.uint8)
    assert reader.update(1.1, frame, 1., gyro)['lk_reason'] == 'initial'
    for i, item in enumerate(((None, 1., 65, .02), (gyro, 0., 120, .03),
                              (gyro, np.inf, 200, .02), (gyro, 1., 0, .08),
                              (gyro, 1., 200, .52), (gyro, np.nan, 255, .03))):
        imu, distance, quality, dt = item
        state = reader.updateRates(1.2+.05*i, rate, distance, imu, quality, dt)
        assert state['velocity_flu'] is None and not state['quality']


def test_map_does_not_require_a_sensor():
    center = np.array([5.3, -4.8, .73])
    terrain = down.GroundMap(Empty(), station=1, center=center, basis=np.eye(3))
    p = center+[-.1, .09, .45]-down.RANGE
    assert not hasattr(terrain, 'sample')
    assert terrain.ground(p, np.eye(3)) == pytest.approx(center[2])


@pytest.mark.parametrize("bad", [dict(cameraOffset=[0., 0.]), dict(intrinsic=np.zeros((3, 3))),
                                dict(bodyToCamera=np.diag([1., 1., -1.]))])
def test_invalid_calibration(bad):
    with pytest.raises(ValueError):
        DownInput(**bad)


def test_independent_sensor_offsets():
    offset = np.array([.003, -.05, -.025])
    reader = DownInput(flowOffset=offset)
    gyro = np.array([.2, -.1, .7])
    sample = reader.updateRates(10., gyro[:2], 1., gyro, 85, .03)
    assert sample['velocity_flu'] == pytest.approx(-np.cross(gyro*down.FRD, offset)[:2])
    center = np.array([2., -3., 1.])
    terrain = down.GroundMap(Empty(), station=1, center=center, basis=np.eye(3),
                            rangeOffset=[.4, 0., 0.])
    assert terrain.ground(center+[-.5, .09, .4], np.eye(3)) == pytest.approx(1.)
