"""检查 V1 四板的世界坐标、碰撞盒与贴图方向。"""

from pathlib import Path
import sys
from urllib.parse import urlparse, unquote
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_deck
from perception import rmuc2027_plates
from simulation import run_aircraft_motor_sitl as sim


def localFile(uri):
    parsed = urlparse(uri)
    assert parsed.scheme == "file"
    return Path(unquote(parsed.path))


def test_four_surfaces_and_code_images(tmp_path):
    scene = dict(spawn_pose=[0., 0., 1.843, 0., 0., 0.],
                 landing_deck=dict(pose=[0., 0., 1.806, 0., 0., 0.],
                                   size_m=[.30, .30, .012], apriltag_svg="old.svg"))
    rmuc2027_deck.configure(scene)
    base = tmp_path/"base.sdf"
    base.write_text('<sdf version="1.9"><world name="test"/></sdf>')
    sim.writeWorld(base, tmp_path/"world.sdf", ET.Element("model", name="aircraft"), scene)
    world = ET.parse(tmp_path/"world.sdf").find("world")
    assert len(world.findall("model")) == 5
    assert world.find(".//visual[@name='tag_cell_0']") is None
    local = [(-.1,.09), (-.1,-.09), (.1,.09), (.1,-.09)]
    basis = np.array([[1., -1.], [1., 1.]])/np.sqrt(2)
    for station, xy in enumerate(local, 1):
        name = "aircraft_landing_deck" + ("" if station == 1 else f"_P{station:02d}")
        model = world.find(f"model[@name='{name}']")
        assert model.findtext("static") == "true"
        position = 1.03237595 + basis @ xy
        yaw = np.pi/4 if station in (1,3) else -3*np.pi/4
        pose = np.fromstring(model.findtext("pose"), sep=" ")
        np.testing.assert_allclose(pose, [*position, 1.806, 0, 0, yaw], atol=1e-10)
        if station == 1:
            spawn = np.fromstring(world.findtext("model[@name='aircraft']/pose"), sep=" ")
            np.testing.assert_allclose(spawn, [*position, 1.843, 0, 0, yaw+np.pi/2])
        surface, = model.findall("link/collision")
        assert np.fromstring(surface.findtext("geometry/box/size"), sep=" ") == pytest.approx([.188,.166,.012])
        visual = model.find(f"link/visual[@name='print_P{station:02d}']")
        png = localFile(visual.findtext("material/pbr/metal/albedo_map"))
        np.testing.assert_array_equal(np.asarray(Image.open(png).convert("L")), rmuc2027_plates.texture(station))
        obj = localFile(visual.findtext("geometry/mesh/uri"))
        assert f"map_Kd {png.name}" in obj.with_suffix(".mtl").read_text()
        lines = obj.read_text().splitlines()
        vertices = np.array([line.split()[1:] for line in lines if line.startswith("v ")], float)
        uv = np.array([line.split()[1:] for line in lines if line.startswith("vt ")], float)
        np.testing.assert_allclose(vertices[:,:2], (uv-.5)*[.188,.166])
        np.testing.assert_allclose(vertices[:,2]+pose[2], 1.812)


def test_gazebo_world_uses_px4_magnetometer_frame():
    world = ET.parse(sim.SIM/"worlds/rmuc2027.sdf").find("world")
    magnetometer = world.find("plugin[@filename='gz-sim-magnetometer-system']")
    assert magnetometer.findtext("use_units_gauss") == "false"
    assert magnetometer.findtext("use_earth_frame_ned") == "false"
