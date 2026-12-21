"""WSL 175 g 启动、传感器契约和测距边界。无需显示器或飞控。"""

import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import gazebo_render as render
import run_aircraft_motor_sitl as sim
from check_gazebo_sensors import summary


@pytest.fixture
def args():
    return argparse.Namespace(airframe="175g", renderer="auto", scene="rmuc2027", generate_only=False)


def test_auto_preserves_existing_launches(monkeypatch, args):
    monkeypatch.setattr(render, "nvidiaAvailable", lambda _: True)
    assert render.selectRenderer(args, {}) == "wsl-nvidia"
    for env in ({"LIBGL_ALWAYS_SOFTWARE": "1"}, {"GALLIUM_DRIVER": "llvmpipe"}):
        assert render.selectRenderer(args, env) == "ogre2"
    args.generate_only = True
    assert render.selectRenderer(args, {}) == "ogre2"
    args.generate_only = False
    args.airframe = "340g"
    assert render.selectRenderer(args, {}) == "ogre2"
    args.airframe = "175g"
    args.scene = "empty"
    assert render.selectRenderer(args, {}) == "ogre2"
    args.renderer = "wsl-nvidia"
    with pytest.raises(ValueError):
        render.selectRenderer(args, {})


def test_missing_backend(monkeypatch, args):
    monkeypatch.setattr(render, "nvidiaAvailable", lambda _: False)
    assert render.selectRenderer(args, {}) == "ogre2"
    args.renderer = "wsl-nvidia"
    with pytest.raises(ValueError):
        render.selectRenderer(args, {})


def test_child_environment(tmp_path, monkeypatch):
    monkeypatch.setattr(render, "D3D_CORE", tmp_path/"driver")
    monkeypatch.setattr(render, "BOOST_THREAD", tmp_path/"thread")
    render.D3D_CORE.touch()
    render.BOOST_THREAD.touch()
    env = dict(DISPLAY=":0", LIBGL_ALWAYS_SOFTWARE="1", LD_PRELOAD="existing.so")
    assert render.gazeboEnv(env, "ogre2") == env
    gpu = render.gazeboEnv(env, "wsl-nvidia")
    assert gpu["GALLIUM_DRIVER"] == "d3d12"
    assert gpu["MESA_D3D12_DEFAULT_ADAPTER_NAME"] == "NVIDIA"
    assert gpu["LD_PRELOAD"].split(":") == [str(render.D3D_CORE), str(render.BOOST_THREAD), "existing.so"]
    assert "LIBGL_ALWAYS_SOFTWARE" not in gpu
    assert env == dict(DISPLAY=":0", LIBGL_ALWAYS_SOFTWARE="1", LD_PRELOAD="existing.so")
    legacy = render.gazeboEnv({"DISPLAY": ":0"}, "ogre2")
    assert legacy["LD_PRELOAD"].split(":") == [str(render.D3D_CORE), str(render.BOOST_THREAD)]


def test_grid_and_rate():
    import yaml
    config = yaml.safe_load((sim.SIM/"config/aircraft_340g.yaml").read_text())
    model = ET.Element("model")
    sim.addSensors(model, ET.SubElement(model, "link"), config)
    original = [ET.tostring(s) for s in model.findall(".//sensor") if s.get("name") in ("left", "right", "downward")]
    render.configureSensors(model)
    assert len(original) == 3
    assert original == [ET.tostring(s) for s in model.findall(".//sensor") if s.get("name") in ("left", "right", "downward")]
    scan = model.find(".//sensor[@name='down_range']")
    assert scan.findtext("topic").endswith("/down_range_grid")
    assert int(scan.findtext("update_rate")) == 30
    for direction in scan.findall("lidar/scan/*"):
        assert int(direction.findtext("samples")) == render.GRID
        assert float(direction.findtext("min_angle")) == -float(direction.findtext("max_angle")) < 0
    assert int(model.findtext(".//sensor[@name='flow_camera']/update_rate")) == 50


@pytest.mark.parametrize("distance,expected", [(.0055,-math.inf), (.02,.02), (.8076,.8076),
                                                (6.,6.), (6.1,math.inf)])
def test_range_relay(distance, expected):
    size = render.GRID ** 2
    scan = argparse.Namespace(count=render.GRID, vertical_count=render.GRID, ranges=[.001]*size,
                              intensities=list(range(size)), range_min=.0001, range_max=6.)
    scan.ranges[size//2] = distance
    relay = sim.DownRangeRelay.__new__(sim.DownRangeRelay)
    relay.minimum, relay.maximum = .02, 6.
    published = []
    relay.raw = relay.publisher = argparse.Namespace(
        publish=lambda msg: published.append((msg.count, msg.vertical_count, list(msg.ranges), msg.range_min)))
    relay.receive(scan)
    assert published == [(1,1,[distance],.0001), (1,1,[expected],.02)]
    assert scan.intensities == [size//2]
    assert scan.angle_max == scan.vertical_angle_max == 0.
    with pytest.raises(ValueError):
        render.centerRay(scan)


def test_pacing_keeps_timestep():
    world = ET.fromstring('<world><physics><max_step_size>0.002</max_step_size>'
                          '<real_time_factor>1</real_time_factor></physics></world>')
    with pytest.raises(ValueError):
        render.configurePacing(world)
    ET.SubElement(ET.SubElement(world, "model"), "plugin", name="boom_birds::FieldDrive",
                  filename="/test/field.so")
    render.configurePacing(world)
    assert world.findtext("physics/max_step_size") == "0.002"
    assert world.find("plugin[@name='boom_birds::RealtimePacer']").get("filename") == "/test/field.so"


def test_clock_metrics():
    rows = [(3.,0.,None),(3.1,.05,None),(3.2,.10,None)]
    r = summary(rows,3.,3.3)
    assert r["wallHz"] == pytest.approx(10.)
    assert r["simHz"] == pytest.approx(20.)
    assert r["maxSimGapMs"] == pytest.approx(50.)
    assert "simHz" not in summary([(1,None,1),(2,None,2)],1,3)
