"""盲测样本对称性、观测边界、测距和相机安装。"""
from collections import defaultdict
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import rmuc2027_global_scenes as scenes


@pytest.mark.parametrize('yaw', [-np.pi, -.05, 0., 2.7])
def test_mirror_yaw_and_tilt(yaw):
    pose = np.array([2., -3., 1.4, yaw, .03, -.05])
    other = scenes.mirrorPose(pose)
    np.testing.assert_array_equal(other[:3], [-2., 3., 1.4])
    np.testing.assert_allclose(scenes.mirrorPose(other), pose)
    assert -np.pi <= other[3] < np.pi
    opposite = np.diag([-1., -1., 1.]) @ Rotation.from_euler('ZYX', pose[3:]).as_matrix()
    np.testing.assert_allclose(Rotation.from_euler('ZYX', other[3:]).as_matrix(), opposite, atol=1.e-12)


def test_split_contract():
    def valid(pose):
        if pose[0] < -9:
            return None
        return pose[2]-.02, pose[2], pose[2]-.03
    obs, truth, draws = scenes.samplePairs(80, 1245, valid)
    assert (obs, truth, draws) == scenes.samplePairs(80, 1245, valid)
    assert obs != scenes.samplePairs(80, 1254, valid)[0]
    assert len(obs) == len(truth) == 160 and draws > 80
    assert scenes.OBS == ['id', 'pitch', 'roll', 'distance']
    pairs = defaultdict(list)
    errors = []
    for i, (sample, label) in enumerate(zip(obs, truth)):
        assert len(label) == len(scenes.TRUTH) and len(sample) == len(scenes.OBS)
        assert sample[0] == label[0] == f'{i:04d}'
        assert abs(label[2]) <= 9
        pairs[label[1]].append(label[2:8])
        errors.append(np.subtract(sample[1:], label[6:9]))
    np.testing.assert_allclose(np.std(errors, axis=0), [scenes.TILT_SIGMA]*2+[scenes.RANGE_SIGMA], rtol=.25)
    assert len(pairs) == 80 and list(pairs) != list(range(80))
    for x, y in pairs.values():
        np.testing.assert_allclose(scenes.mirrorPose(x), y)


def test_slant_from_body_origin():
    pose = np.array([3., 2., 2.5, .5, -.11, .08])
    lever = np.array([.02, -.04, -.03])
    def cast(origins, rays):
        return -origins[:, 2]/rays[:, 2]
    ground = SimpleNamespace(rangeOffset=lever, cast=cast)
    cad = SimpleNamespace(margin=lambda *args: .10)
    distance, agl, gap = scenes.validPose(ground, cad, pose)
    rot = Rotation.from_euler('ZYX', pose[3:]).as_matrix()
    assert agl == gap == pose[2]
    assert distance == pytest.approx((pose[2]+rot[2]@lever)/rot[2,2])
    pose[2] = .14
    assert scenes.validPose(ground, cad, pose) is None
    pose[2] = 1.2
    cad.margin = lambda *args: -.001
    assert scenes.validPose(ground, cad, pose) is None


def test_texture_only_on_visible_pvc():
    class Camera:
        def render(self, xyz, rotation):
            scene = np.zeros((480, 640, 3), np.uint8)
            scene[300, 100:103] = 77
            scene[301, 102] = [77, 122, 5]
            return scene
    eye = []
    def trace(origins, directions):
        eye.append(origins[0])
        return np.array([2., 2., np.inf]), np.array([True, False, False])
    camera = scenes.TexturedCamera.__new__(scenes.TexturedCamera)
    camera.mesh, camera.camera = SimpleNamespace(trace=trace), Camera()
    camera.front = np.array([.05, .03, .02])
    camera.texture = [np.broadcast_to(np.uint8(c), (2048, 4096)) for c in [56, 146]]
    rgb = camera.render(np.array([1., 2., 3., 0., 0., 0.]))
    np.testing.assert_allclose(eye[0], [1.05, 2.03, 3.02])
    np.testing.assert_array_equal(rgb[300, 100:103, 0], [56, 77, 77])
    np.testing.assert_array_equal(rgb[301, 102], [77, 122, 5])
