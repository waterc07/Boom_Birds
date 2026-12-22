"""TMF8829 双模式的原生射线、加噪和飞行日志。"""
from contextlib import ExitStack
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_avoid import DepthStream, project
from perception.rmuc2027_tmf8829 import FOV_DEG, RangeNoise, Sensor, modeParams


class Wall:
    def __init__(self, x, zones):
        self.x, self.zones = x, zones

    def trace(self, origins, directions):
        assert origins.shape == directions.shape == (self.zones**2, 3)
        assert np.allclose(np.linalg.norm(directions, axis=1), 1.)
        return (self.x-origins[:,0])/directions[:,0], None


@pytest.mark.parametrize('zones,hz,limit', [(16,30,5.0), (32,15,2.3)])
def test_mode_geometry(zones, hz, limit):
    wall = Wall(10.+limit, zones)
    sensor = Sensor(wall, zones=zones)
    assert (sensor.sampleHz, sensor.maxRange) == modeParams(zones) == (hz, limit)
    extents = np.tan(np.deg2rad(FOV_DEG)*.5)
    assert np.allclose(sensor.rays[0,0,1:], (1.-1./zones)*extents)
    depth = sensor.sample([10., 0., 2.], np.eye(3))
    assert depth.shape == (zones,zones) and depth.dtype == np.float32
    assert depth[zones//2,zones//2] == pytest.approx(limit-sensor.offset[0])
    assert np.isposinf(depth[0,0])
    assert np.isposinf(sensor.sample([9., 0., 2.], np.eye(3))).all()


def test_sparse_box_between_center_rays():
    # 距正面 4 m 时 16×16 两列中心相距 33.6 cm。箱体平移后只能命中一列。
    sensor = Sensor(Wall(20., 16), zones=16,
                    boxes=[([14.15,0.,2.], [.30,.30,.74])])
    body = np.array([10.,0.,2.])-sensor.offset
    assert np.isposinf(sensor.sample(body, np.eye(3))).all()
    depth = sensor.sample(body+[0.,.04,0.], np.eye(3))
    assert np.count_nonzero(np.isfinite(depth).any(axis=0)) == 1
    assert np.min(depth) == pytest.approx(4.)


@pytest.mark.parametrize('zones', [8, 16., '16', True, None])
def test_bad_mode(zones):
    with pytest.raises(ValueError):
        Sensor(None, zones=zones)


def test_common_noise_curve_and_rejection_of_mismatched_frame():
    noise = RangeNoise(129)
    for zones, distance, sigma in ((16,1.15,22.5), (32,1.15,22.5), (16,5.,30.)):
        sensor = Sensor(None, zones=zones)
        depth = distance*sensor.unit[:,0].reshape(zones,zones)
        mm, delay, measured, valid, dropped = noise.measure(sensor, depth)
        assert mm.shape == depth.shape and np.count_nonzero(mm) == valid-dropped
        assert measured == pytest.approx(sigma) and .05 <= delay <= .07
    with pytest.raises(ValueError):
        noise.measure(sensor, np.ones((32,32)))


def test_16_zone_delayed_projection_and_recording(tmp_path):
    frames = []
    reader = SimpleNamespace(needsEdges=True, tick=lambda t,m,n,obs: frames.append(obs))
    mission = SimpleNamespace(goal=np.array([15.,0.]), home=np.zeros(2), bypass=None, stage='out')
    pos = np.array([10.,0.,2.])
    nav = SimpleNamespace(pos=pos.copy(), yaw=0., yawOffset=0., vel=np.zeros(3))
    with ExitStack() as stack:
        stream = DepthStream(tmp_path,None,Wall(14.,16),None,None,[],stack,
                             controller=reader,noisy=7,resolution=16)
        for frame, t in enumerate((1., 1.034, 1.071)):
            stream.tick(t, mission, nav, pos, np.eye(3), np.eye(3), frame)
            nav.pos[1] = 1.
    assert frames[:2] == [None,None] and frames[2][3] == 1.
    meta = json.loads((tmp_path/'tmf8829.json').read_text())
    assert (meta['zones'], meta['sample_hz'], meta['max_range_m']) == (16,30,5.0)
    dtype = [('t','<f8'),('mm','<u2',(16,16))]
    raw, noisy = [np.fromfile(tmp_path/path,dtype=dtype) for path in ('tof_raw.bin','tof.bin')]
    assert raw['t'].tolist() == noisy['t'].tolist() == [1.,1.034,1.071]
    # 正前方墙面轴向 3.944 m，四角斜距约 5.018 m，超过 5 m 的截断距离。
    expectedDepth = np.full((16,16),3944)
    expectedDepth[::15,::15] = 0
    np.testing.assert_array_equal(raw['mm'],np.broadcast_to(expectedDepth,(3,16,16)))
    mm = noisy['mm'][0]
    expected = project(stream.sensor,np.where(mm,mm*.001,np.inf),pos,np.eye(3),0.,
                       nav.vel[:2],mission.goal,edges=True)
    assert len(expected[0]) and all(np.array_equal(a,b) for a,b in zip(expected,frames[2][:3],strict=True))
    assert (tmp_path/'tof_0002.png').exists()
