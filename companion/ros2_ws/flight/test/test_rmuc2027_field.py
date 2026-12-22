"""V1.0.0 机构分件、接触基元与运动配置。"""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_field import addContacts, motionConfig, movingParts, PARTS, simplify
from simulation.rmuc2027_visuals import FACET, compactVisual, writeTriangles


def test_schedule():
    cfg = motionConfig(2027, stops=(9, 180))
    assert cfg == motionConfig(2027, stops=(9, 180))
    assert cfg["outpost"] in (-1, 1) and cfg["energy"] in (-1, 1)
    assert cfg["speed"] == .28 and cfg["stops"] == (9, 180)
    assert [row[0] for row in cfg["windows"]] == [180, 255, 330]
    for _, dt, a, w in cfg["windows"]:
        assert dt == 20 and .780 <= a <= 1.045 and 1.884 <= w <= 2.
    assert len({tuple(row[2:]) for row in cfg["windows"]}) == 3
    assert not motionConfig(windows=[])["windows"]


@pytest.mark.parametrize("values", [
    dict(speed=0), dict(speed=np.nan), dict(stops=(181, 150)),
    dict(windows=[(179, 20)]), dict(windows=[(180, 21)]),
    dict(windows=[(180, 10), (185, 10)]), dict(windows=[(410, 11)])])
def test_invalid_schedule(values):
    with pytest.raises(ValueError):
        motionConfig(**values)


def test_assembly_split():
    points = np.array([
        [3.368, 3.891, 1.358], [3.10, 3.894, 1.490], [2.93, 3.90, 1.68],
        [3.1, 3.7, 1.12], [11.49, 0, 1.23], [11.6, .32, 1.2],
        [.211, -.211, 3.3], [.347, -.347, 2.6], [.6, .6, 2.8]], dtype='f4')
    mesh = points[:, None, :] + np.array([[0., 0., 0.], [.001, 0., 0.], [0., 0., .001]])
    np.testing.assert_array_equal(movingParts(mesh), [1, 1, 0, 0, 3, 0, 5, 0, 0])
    np.testing.assert_array_equal(movingParts(mesh*[-1, -1, 1]), [2, 2, 0, 0, 4, 0, 5, 0, 0])


def test_guide_rail_is_not_sliced():
    # 第一片位于滑块下方，但与第二片固定导轨连续。
    rail = np.array([[[11.61, 0., 1.22], [11.62, 0., 1.22], [11.62, .03, 1.22]],
                     [[11.62, .03, 1.22], [11.62, 0., 1.22], [11.62, .41, 1.22]]])
    assert not movingParts(rail).any()


def test_collision_proxies():
    for name, (_, axis) in PARTS.items():
        assert np.isclose(np.linalg.norm(axis), 1.)
        body = ET.Element("link")
        addContacts(body, name)
        contacts = body.findall("collision")
        assert len(contacts) == {"energy": 22, "outpost": 7, "dart": 2}[name.split("_")[0]]
        assert len(set(c.get("name") for c in contacts)) == len(contacts)
        for collision in contacts:
            assert collision.find("geometry/mesh") is None
            assert collision.findtext("surface/contact/collide_bitmask") == "2"


def test_simplify_preserves_large_face_and_lights(tmp_path):
    triangles = np.array([[[0., 0., .149], [.3, 0., .149], [0., .3, .149]],
                          [[.001, 0., .149], [0., 0., .149], [.3, 0., .149]]], dtype='f4')
    np.testing.assert_array_equal(compactVisual(triangles, "visual_005", 1, None), triangles)
    compact = simplify(np.repeat(triangles, 2, axis=0), .015)
    np.testing.assert_array_equal(compact, triangles[:1])
    path = tmp_path/"out.stl"
    assert writeTriangles(path, triangles) == 1
    assert np.fromfile(path, dtype=FACET, offset=84)["normal"].tolist() == [[0., 0., 1.]]
