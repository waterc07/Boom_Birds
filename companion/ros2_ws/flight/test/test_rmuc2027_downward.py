"""MTF-02P 几何光流、ToF 台阶与标签投影的脱机检查。"""
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_downward as down


class Plane:
    def __init__(self, z=0.):
        self.z = z

    def trace(self, origins, directions):
        length = (self.z - origins[:, 2]) / directions[:, 2]
        return np.where(length >= 0., length, np.inf), np.zeros(len(length), dtype=bool)


class Step:
    def trace(self, origins, directions):
        low, _ = Plane().trace(origins, directions)
        high, _ = Plane(.8).trace(origins, directions)
        right = origins[:, 0]+high*directions[:, 0] >= -5.
        return np.where(right, high, low), np.zeros(len(low), dtype=bool)


@pytest.mark.parametrize("vx,vy", [(1., 0.), (0., 1.), (-1., 0.), (0., -1.), (.3, -.6)])
def test_px4_frd_sign_and_scale(vx, vy):
    sensor = down.Downward(mesh=Plane())
    p = np.array([-6., -4., 1.8])
    r = Rotation.from_euler('z', 72, degrees=True).as_matrix()
    start = sensor.sample(0., p, r)
    assert start['velocity_flu'] is None and not start['quality']
    state = sensor.sample(.04, p+r @ np.array([vx*.04, vy*.04, 0.]), r)
    assert state['quality'] >= 150
    assert state['flow'] == pytest.approx(np.array([vy, vx])/1.7695, abs=.012)
    assert state['velocity_flu'] == pytest.approx([vx, vy], abs=.025)


@pytest.mark.parametrize("rate", [[.9, 0., 0.], [0., .9, 0.], [0., 0., .9]])
def test_rotate_about_cog(rate):
    sensor = down.Downward(mesh=Plane())
    p = np.array([-6., -4., 1.8])
    r = Rotation.from_rotvec(np.multiply(rate, .04)).as_matrix()
    sensor.sample(0., p, np.eye(3))
    state = sensor.sample(.04, p, r)
    assert state["gyro"] == pytest.approx(down.FRD*rate, abs=.01)
    assert state['velocity_flu'] == pytest.approx([0., 0.], abs=.025)


@pytest.mark.parametrize("dx,dy,height,yaw", [(.04, -.025, .34, 135.), (0., .02, .16, 315.),
                                             (.015, -.005, .12, 135.), (0., 0., .6, 120.)])
def test_tag_decoder_and_body_transform(dx, dy, height, yaw):
    sensor = down.Downward(mesh=Plane())
    r = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    offset = r @ [dx, dy, height]
    state = sensor.sample(0., down.CENTER + offset, r)
    assert state['tag'] == pytest.approx([-dx, -dy, -height], abs=.016)
    assert sensor.detect(np.zeros_like(state['tag_image'])) is None
    assert sensor.ground(down.CENTER + offset, r) == pytest.approx(down.CENTER[2])


def test_near_occlusion_and_dropout():
    sensor = down.Downward(mesh=Plane())
    for i, h in enumerate((.16, .08, .04)):
        state = sensor.sample(.04*i, down.CENTER+[0., 0., h], np.eye(3))
    assert state['distance'] == -np.inf and state['tag'] is None
    assert not state['quality'] and state['velocity_flu'] is None
    assert down.Downward(mesh=Plane(1.92)).sample(0., down.CENTER+[0., 0., .34], np.eye(3))['tag'] is None


def test_step_range_is_not_vehicle_altitude():
    sensor = down.Downward(mesh=Step())
    r = np.eye(3)
    positions = [np.array([x, -3., 1.5]) for x in (-5.2, -5.01, -4.95, -4.8)]
    readings = [sensor.sample(.04*i, p, r) for i, p in enumerate(positions)]
    assert .76 < readings[0]['distance'] - readings[-1]['distance'] < .84
    assert not readings[2]['quality'] and readings[2]['velocity_flu'] is None
    assert np.isnan(sensor.ground(positions[1], r))
    for i in (0, 3):
        z = sensor.ground(positions[i], r) + readings[i]['distance'] - down.RANGE[2]
        assert abs(z-1.5) < .01


def test_range_limits_and_missing_updates():
    sensor = down.Downward(mesh=Plane())
    p = np.array([-6., -4., 1.8])
    r = np.eye(3)
    assert sensor.sample(0., p+[0., 0., 6.], r)['distance'] == np.inf
    assert sensor.sample(.04, p, r)['quality'] == 0
    assert sensor.sample(.08, p, r)['quality'] > 0
    assert sensor.sample(.08, p, r)['quality'] == 0
    assert sensor.sample(.34, p, r)['quality'] == 0


@pytest.mark.parametrize("penetration", [0., .001, .010, .012])
def test_deck_volume_terminates_rays(penetration):
    sensor = down.Downward(mesh=Plane(1.76))
    p = down.CENTER-down.RANGE-[0., 0., penetration]
    state = sensor.sample(0., p, np.eye(3))
    assert state["distance"] == -np.inf
    assert np.isnan(sensor.ground(p, np.eye(3)))
    assert state["velocity_flu"] is None
    # 相同高度，跳出台面投影后应读取下方结构。
    state = sensor.sample(.04, p+[.35, 0., 0.], np.eye(3))
    assert np.isfinite(state["distance"])
