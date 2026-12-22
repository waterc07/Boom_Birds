"""TMF8829 方向、量程和交点测试，不启动 Gazebo。"""
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_plates as plates
from perception.rmuc2027_tmf8829 import FOV_DEG, MAX_RANGE, SAMPLE_HZ, Sensor, boxHits


class Empty:
    def trace(self, origins, directions):
        assert origins.shape == directions.shape == (1024, 3)
        assert np.allclose(np.linalg.norm(directions, axis=1), 1.)
        return np.full(len(origins), np.inf), None


class Wall:
    def __init__(self, normal, offset):
        self.normal = normal
        self.offset = offset

    def trace(self, origins, directions):
        distance = (self.offset-origins@self.normal)/(directions@self.normal)
        return np.where(distance >= 0., distance, np.inf), None


def test_projection_and_midpoint():
    left = np.array([.056, .033, .019])
    right = np.array([.056, -.031, .019])
    s = Sensor(Empty(), sensors=dict(front_left=left, front_right=right))
    assert np.allclose(s.offset, [.056, .001, .019])
    assert SAMPLE_HZ == 15 and MAX_RANGE == 2.3
    assert np.allclose(s.rays[:, :, 0], 1.)
    assert s.rays.shape == (32, 32, 3)
    assert (s.rays[0, :, 2] > 0.).all() and (s.rays[-1, :, 2] < 0.).all()
    assert (s.rays[:, 0, 1] > 0.).all() and (s.rays[:, -1, 1] < 0.).all()
    assert np.allclose(s.rays[::-1, ::-1, 1:], -s.rays[:, :, 1:])
    extents = np.tan(np.deg2rad(FOV_DEG)*.5)
    assert extents[0]/extents[1] == pytest.approx(4/3)
    assert np.linalg.norm(extents) == pytest.approx(np.tan(np.deg2rad(40.)))
    assert np.allclose(s.rays[0, 0, 1:], (31/32)*extents)


def test_default_offset_matches_175g_cad():
    from simulation.rmuc2027_airframe175 import MODEL, load
    if not (Path(MODEL)/'model.sdf').exists():
        pytest.skip('175g CAD unavailable')
    assert np.allclose(Sensor(Empty()).offset, Sensor(Empty(), sensors=load().sensors).offset, atol=1.e-12, rtol=0.)


@pytest.mark.parametrize('angles', [(0.,0.,0.), (90.,0.,0.), (179.,-17.,33.)])
def test_wall_has_constant_axial_depth_with_full_rotation(angles):
    rot = Rotation.from_euler('ZYX', angles, degrees=True)
    xyz = np.array([-7., -3., 2.3])
    forward = rot.apply([1.,0.,0.])
    s = Sensor(Wall(forward, forward@xyz+1.))
    depth = s.sample(xyz, rot)
    assert depth.shape == (32, 32) and depth.dtype == np.float32
    assert np.allclose(depth, 1.-s.offset[0])
    assert np.array_equal(depth, s.sample(xyz, rot.as_matrix()))
    flu = s.offset+s.rays*depth[..., None]
    enu = xyz+flu@rot.as_matrix().T
    assert np.allclose((enu-xyz)@forward, 1.)


def test_range_limit_uses_slant_and_invalid_areas_remain_unknown():
    s = Sensor(Wall([1.,0.,0.], 2.3))
    depth = s.sample([0.,-4.,2.], np.eye(3))
    assert depth[15, 16] == pytest.approx(2.3-s.offset[0])
    assert np.isposinf(depth[0, 0])
    assert np.isposinf(s.sample([-1., -4., 2.], np.eye(3))).all()


def test_small_box_on_left_above_image_center_occludes_wall():
    s = Sensor(Wall([1.,0.,0.], 1.5), boxes=[([.9,-3.8,2.2], [.1,.1,.1])])
    depth = s.sample([0.,-4.,2.], np.eye(3))
    mask = depth < 1.
    v, u = np.nonzero(mask)
    assert len(u) and (u < 16).all() and (v < 16).all()
    assert depth[mask].min() == pytest.approx(.85-s.offset[0])
    assert np.allclose(depth[~mask], 1.5-s.offset[0])


def test_parallel_rays_and_start_inside_box():
    rays = np.eye(3)
    assert np.allclose(boxHits(np.zeros(3), rays, np.ones(3)), 0.)
    assert np.allclose(boxHits(np.array([-2.,1.,0.]), rays, np.ones(3)), [1., np.inf, np.inf])


def test_downward_view_recovers_four_separate_decks_and_gaps():
    # 机头朝下，图中水平轴平行板右轴，垂直轴平行板前轴。
    R = np.column_stack(([0.,0.,-1.], -plates.BASIS[:,0], plates.BASIS[:,1]))
    s = Sensor(Empty())
    eye = plates.ORIGIN+[0.,0.,.45]
    d = s.sample(eye-R@s.offset, R)
    points = eye+(s.rays@R.T)*.45
    local = (points-plates.ORIGIN)@plates.BASIS
    expected = plates.covers(local.reshape(-1,3)).reshape(32,32)
    assert np.isfinite(d).any() and (~np.isfinite(d)).any()
    assert np.allclose(d[expected], .45)
    # 斜射光可以从板缝命中 12 mm 的侧面。
    assert np.isposinf(d[~expected]).any()
    for center in plates.OFFSETS:
        near = np.linalg.norm(local[:,:,:2]-center, axis=2) < .035
        assert near.any() and np.allclose(d[near], .45)


def test_thin_plate_side_and_unfilled_gap():
    s = Sensor(Empty())
    rot = plates.BASIS
    eye = plates.ORIGIN+rot@[-.25, .09, -.006]
    depths = s.sample(eye-rot@s.offset, rot)
    assert depths[15, 15] == pytest.approx(.056)
    eye = plates.ORIGIN+rot@[-.25, -.005, -.006]
    assert np.isposinf(s.sample(eye-rot@s.offset, rot)[15,15])


@pytest.mark.parametrize('kwargs', [dict(maxRange=0), dict(maxRange=np.nan), dict(fovDeg=(180.,60.)),
                                    dict(boxes=[([1.,2.,3.], [1.,0.,1.])])])
def test_reject_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        Sensor(Empty(), **kwargs)


@pytest.mark.parametrize('position,rot', [([0.,0.,np.nan],np.eye(3)), ([1.,2.,3.],-np.eye(3)),
                                          ([1.,2.,3.], np.ones((3,3)))])
def test_reject_invalid_sensor_pose(position, rot):
    with pytest.raises(ValueError):
        Sensor(Empty()).sample(position, rot)
