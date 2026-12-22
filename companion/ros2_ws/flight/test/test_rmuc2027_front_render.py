"""用临时网格测试 27UC 前视投影。无需 ROS 2、Gazebo 和完整场地。"""
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_front_render as front


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    folder = tmp_path_factory.mktemp("front-render")
    library = folder / "select.so"
    subprocess.run(["g++", "-std=c++17", "-O3", "-DRMUC_MIN_AREA=2.f",
                    "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
                    str(Path(__file__).resolve().parents[1]/"native/rmuc2027_front_render.cpp"), "-o", str(library)], check=True)
    return library


def scene(folder):
    items = []
    for depth, width, color in [(2., .2, .8), (4., 1.8, .3), (.01, .01, 1.), (18., 13., .7)]:
        mesh = folder / f"wall-{depth}.stl"
        records = np.zeros(2, dtype=front.STL)
        p = np.array([[depth, y*width, z*width] for y, z in
                      [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
        records["tri"] = p[[[0, 1, 2], [0, 2, 3]]]
        mesh.write_bytes(bytes(80)+bytes([2, 0, 0, 0])+records.tobytes())
        items.append(f"""<visual name="panel"><geometry><mesh><uri>{mesh.as_uri()}</uri>
                     </mesh></geometry><material><diffuse>{color} {color} {color} 1</diffuse>
                     </material></visual>""")
    sdf = folder/"world.sdf"
    sdf.write_text('<sdf><world><model name="rmuc2027_terrain"><static>true</static><link>'
                   + "".join(items) + '</link></model></world></sdf>')
    return sdf


@pytest.mark.parametrize("scale", [1, 2])
def test_projection_depth_and_fluscale(lib, tmp_path, scale):
    r = front.FrontRenderer(lib, scene(tmp_path), scale=scale, venue=False)
    img = r.render(-front.LEVER, np.eye(3))
    assert img.shape == (480, 640) and img.dtype == np.uint8
    assert img[243, 325] > img[243, 401] > img[100, 10] == 15
    near = img > (int(img[243, 325]) + int(img[243, 401])) / 2
    y, x = np.where(near)
    assert np.max(np.abs([x.mean()+.5-325.498234, y.mean()+.5-243.068563])) < .7
    assert abs(len(np.unique(x))-365.323744*.2) < 1.5
    backwards = r.render(np.zeros(3), np.diag([-1., -1., 1.]))
    assert np.all(backwards == 15)
    assert np.array_equal(img, r.render(-front.LEVER, np.eye(3)))


@pytest.mark.parametrize("position,orientation", [
    (np.full(3, np.nan), np.eye(3)),
    (np.zeros(3), np.diag([-1., 1., 1.])),
    (np.zeros(3), np.zeros((3, 3))),
    (np.zeros(2), np.eye(3)),
])
def test_invalid_pose_rejected(lib, tmp_path, position, orientation):
    r = front.FrontRenderer(lib, scene(tmp_path), venue=False)
    with pytest.raises(ValueError):
        r.render(position, orientation)

