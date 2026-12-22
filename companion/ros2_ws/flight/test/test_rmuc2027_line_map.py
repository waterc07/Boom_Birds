"""几何提取与遮挡筛选单元测试。不需要场地网格或 Gazebo。"""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_line_map as lines


def stripe():
    return np.array([[[0., 0., 0.], [1., 0., 0.], [1., .04, 0.]],
                     [[0., 0., 0.], [1., .04, 0.], [0., .04, 0.]]], dtype=np.float32)


def test_stripe_edges_exclude_floor_and_diagonal():
    t = stripe()
    edges = lines.meshEdges(t, True, .18)
    assert edges.shape == (2, 6)
    assert np.allclose(lines.stripWidths(edges), .04)
    assert len(lines.meshEdges(t + [0., 0., 1.], True, .18)) == 0
    assert len(lines.meshEdges(t[:, ::-1], True, .18)) == 0
    tilted = t + np.array([0., 2., .2])
    tilted[:, :, 2] -= tilted[:, :, 1]*np.tan(np.deg2rad(1.5))
    assert len(lines.meshEdges(tilted, True, .18)) == 2


def test_surface_join_vs_corner():
    plane = stripe()
    assert len(lines.meshEdges(plane, False, .18)) == 2
    plane[1, 2, 2] += .09
    assert len(lines.meshEdges(plane, False, .18)) == 3
    assert len(lines.meshEdges(np.zeros_like(plane), False, .18)) == 0


def test_only_parallel_overlapping_pairs():
    edge = np.array([[0., 0., 0., 1., 0., 0.]])
    assert not lines.stripWidths(edge).any()
    for other in ([1., .04, 0., 2., .04, 0.],
                  [0., .02, 0., 1., .10, 0.],
                  [0., .04, 1., 1., .04, 1.],
                  [0., .13, 0., 1., .13, 0.]):
        assert not lines.stripWidths(np.vstack([edge, other])).any()


def test_parallel_markings_survive_suppression():
    edges = np.array([[0., 0., 0., 1., 0., 0., 45., .04],
                      [0., .003, 0., 1., .003, 0., 45., .04],
                      [0., .04, 0., 1., .04, 0., 45., .04],
                      [0., 0., 0., 1., 0., 0., 18., 0.]])
    assert set(lines.distinctIndices(edges, np.array([4, 5, 2, 1]))) == {1, 2, 3}


@pytest.mark.parametrize("scene", ["blocked", "empty", "flat", "step", "depth"])
def test_requires_visible_discontinuity_or_material_boundary(scene):
    class Mesh:
        def trace(self, pos, direction):
            assert np.allclose(np.linalg.norm(direction, axis=1), 1.)
            depth = -pos[:, 2] / direction[:, 2]
            if scene == "blocked":
                depth.fill(.05)
            if scene == "empty":
                depth.fill(np.inf)
            if scene == "depth":
                depth[pos[:, 1] + direction[:, 1]*depth > 0.] += .22
            if scene == "step":
                return depth, pos[:, 1] + direction[:, 1]*depth > 0.
            return depth, np.zeros(len(pos), dtype=bool)
    support = lines.shapeSupport(np.array([[-.5, 0., 0., .5, 0., 0.]]), Mesh(), strictStep=True)
    assert (support[0] > 0) == (scene in ("step", "depth"))


def test_nonidentity_pose_is_not_silently_ignored(tmp_path):
    sdf = tmp_path / "model.sdf"
    sdf.write_text('<sdf><world><model name="rmuc2027_terrain"><static>true</static>'
                   '<pose>1 0 0 0 0 0</pose></model></world></sdf>')
    with pytest.raises(ValueError, match="world frame"):
        list(lines.loadMeshes(sdf, tmp_path))



def test_map_is_independent_of_albedo_and_other_models(tmp_path, monkeypatch):
    monkeypatch.setattr(lines, "PAINT", {45})
    monkeypatch.setattr(lines, "BODY", set())
    stl = tmp_path / "visual_045.stl"
    records = np.zeros(2, dtype=lines.STL)
    records["tri"] = stripe()
    stl.write_bytes(bytes(80) + bytes([2, 0, 0, 0]) + records.tobytes())
    sdf = tmp_path / "arena.sdf"
    sdf.write_text(f"""<sdf><world>
      <model name="rmuc2027_terrain"><static>true</static><link>
        <visual name="visual_045"><geometry><mesh>
          <uri>{stl.as_uri()}</uri></mesh></geometry></visual>
        <visual name="pvc_dark"><material><albedo_map>missing.png</albedo_map></material></visual>
      </link></model>
      <model name="arena"><link><visual name="visual_045"/></link></model>
    </world></sdf>""")
    arrays, digests = lines.extract(sdf)
    assert list(arrays["kind"]) == [1, 1]
    assert list(arrays["views"]) == [-1, -1]
    assert set(digests) == {str(sdf), str(stl)}
