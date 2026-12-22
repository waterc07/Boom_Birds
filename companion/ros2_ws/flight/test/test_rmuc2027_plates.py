"""V1 四机位的打印方向、目标板筛选、投影与光流共用几何。"""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_downward as down
from perception import rmuc2027_plates as plates


class Plane:
    def __init__(self, z=0.):
        self.z = z

    def trace(self, origins, directions):
        t = (self.z-origins[:, 2])/directions[:, 2]
        return np.where(t < 0, np.inf, t), np.zeros(len(t), bool)


@pytest.mark.parametrize("station,center,yaw", plates.layout())
def test_tag_grid_and_corner_order(station, center, yaw):
    sensor = down.Downward(mesh=Plane(), station=station)
    image = plates.texture(station)
    assert image.shape == (1660, 1880)
    if sensor.detector is not None:
        corners, ids, _ = sensor.detector.detectMarkers(image)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(image, sensor.dictionary, parameters=sensor.params)
    assert sorted(ids.ravel()) == list(plates.boardIds(station))
    # 逐个比较四角，防止码表同 ID 但角点错转半圈。
    for pts, code in zip(corners, ids.ravel()):
        mm = (pts.reshape(4, 2)-[939.5, 829.5])*[.1, -.1]
        assert mm == pytest.approx(1000*plates.tagCorners(plates.TAGS[code])[:, :2], abs=.12)
    expected = 135. if station in (1, 3) else -45.
    assert yaw == pytest.approx(np.deg2rad(expected))
    right, front = ((-.1, .09), (-.1, -.09), (.1, .09), (.1, -.09))[station-1]
    assert center == pytest.approx(plates.ORIGIN + plates.BASIS @ [right, front, 0.])


@pytest.mark.parametrize("yaw", [0., 90., 180., 270.])
def test_four_stations_in_same_frame(yaw):
    rot = Rotation.from_euler("ZYX", [yaw, 3., -4.], degrees=True).as_matrix()
    xyz = plates.ORIGIN + [.025, -.022, .43]
    image = down.Downward(mesh=Plane(), station=1).tagView(xyz, rot)[1]
    for station, center, _ in plates.layout():
        sensor = down.Downward(mesh=Plane(), station=station)
        offset = sensor.detect(image)
        assert xyz + rot @ offset == pytest.approx(center, abs=.004)
        assert len(sensor.tag_ids) >= 2
        assert set(sensor.tag_ids) <= set(plates.boardIds(station))
        assert len(sensor.visible_ids) > len(sensor.tag_ids)


@pytest.mark.parametrize("station,center,yaw", plates.layout())
def test_wrong_station_and_stale_sample(station, center, yaw):
    rot = Rotation.from_euler("z", yaw).as_matrix()
    sensor = down.Downward(mesh=Plane(), station=station)
    state = sensor.sample(0., center+[0., 0., .14], rot)
    assert state["tag"] == pytest.approx([0., 0., -.14], abs=.002)
    assert state["tag_ids"] and set(state["tag_ids"]) <= set(state["visible_ids"])
    for other in range(1, 5):
        if station != other:
            wrong = down.Downward(mesh=Plane(), station=other)
            assert wrong.detect(state["tag_image"]) is None
            assert not wrong.tag_ids and wrong.visible_ids
    state = sensor.sample(.04, center+[1., 1., .14], rot)
    assert state["tag"] is state["tag_image"] is None
    assert state["tag_ids"] == state["visible_ids"] == ()


def test_single_tag_recovers_design_center_and_rejects_bad_geometry():
    # 主码中心偏右 5 mm，101 中心偏左 30 mm。仅给黑边角点。
    def project(x, size):
        corners = down.CORNER[:, :2]*[1., -1.]*size*.5 + [x, 0.]
        return [320., 240.] + corners*(400./.20)

    main, small = project(.005, .044), project(-.030, .010)
    for code, points in ((100, main), (101, small)):
        tv, used = plates.solve(1, (points,), (code,), down.K)
        assert tv == pytest.approx([0., 0., .20], abs=1.e-6)
        assert used == (code,)
    assert plates.solve(1, (main, main), (100, 100), down.K) == (None, ())
    assert plates.solve(1, (main, small+[50., 0.]), (100, 101), down.K) == (None, ())
    with pytest.raises(ValueError):
        down.Downward(mesh=Plane(), station=5)


def test_sensor_origin_does_not_move_layout_and_gaps_are_open(monkeypatch):
    sensor = down.Downward(mesh=Plane(1.76), station=1)
    monkeypatch.setattr(down, "CENTER", plates.layout()[0][1])
    uv = np.array([[0., 0., .3], [0., .09, .3], [.1, 0., .3], [.1, .09, .3],
                   [.1, -.09, .3], [-.1, -.09, .3], [-.1, .09, .3]])
    pos = plates.ORIGIN + uv @ plates.BASIS.T
    ranges = sensor.cast(pos, np.broadcast_to(down.AXIS, pos.shape))
    assert ranges == pytest.approx([.352]*3 + [.30]*4)
    assert plates.surfaceGray(uv[:3]).tolist() == [79]*3
    black = uv[3:].copy()
    black[:, 0] -= .015*np.sign(black[:, 1])  # 四个主码的左黑边
    assert plates.surfaceGray(black).tolist() == [22]*4
    blocked = down.Downward(mesh=Plane(1.92), station=1)
    assert blocked.tagView(pos[6], np.eye(3)) == (None, None)
