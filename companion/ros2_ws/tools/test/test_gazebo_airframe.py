"""Gazebo 场景生成回归，只操作临时 SDF 与配置。"""

import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import gazebo_airframe as frame
from simulation import run_aircraft_motor_sitl as sim
from perception import rmuc2027_mono as mono


def argsFor(root, *args):
    parser = argparse.ArgumentParser()
    frame.addAirframeOptions(parser)
    return parser.parse_args(["--assets", str(root), *args])


@pytest.fixture
def modelFiles(tmp_path):
    base = tmp_path/"models/aircraft_175g_collision"
    base.mkdir(parents=True)
    (base/"model.sdf").write_text("""
<sdf version="1.9"><model name="aircraft_175g_collision"><link name="base_link">
  <inertial><pose>0 0 0 0 0 0</pose><mass>0.175</mass><inertia>
    <ixx>0.00022</ixx><iyy>0.00030</iyy><izz>0.00045</izz>
    <ixy>0.000001</ixy><ixz>-0.000002</ixz><iyz>0</iyz>
  </inertia></inertial>
  <collision name="foot_test"><pose>0 0 -.025 0 0 0</pose><geometry>
    <cylinder><radius>.003</radius><length>.010</length></cylinder>
  </geometry></collision>
</link></model></sdf>""")
    (base/"motor_thrust.yaml").write_text(yaml.safe_dump(dict(
        interpolation="linear", curve=[dict(throttle=t,thrust_n=f) for t,f in [(0,0),(.3,.38),(1,1.4)]])))
    data = dict(rotors_flu_m=[[.04,-.05,.005],[-.045,.05,.005],[.04,.05,.005],[-.045,-.05,.005]],
                moment_constant_m=.018, tau_up_s=.013, tau_down_s=.023,
                px4_params={"MC_ROLLRATE_K":.4}, sensors_flu_m=dict(
                    front_left=[.054,.03,.02],front_right=[.054,-.028,.02],
                    flow=[.02,0,-.018],range=[.02,0,-.019],down=[.023,.001,-.01]))
    (tmp_path/"dynamics.json").write_text(json.dumps(data))
    x500 = tmp_path/"Tools/simulation/gz/models/x500_base"
    x500.mkdir(parents=True)
    sensors = "".join(f'<sensor name="{s}"/>' for s in (
        "air_pressure_sensor","magnetometer_sensor","navsat_sensor","imu_sensor"))
    (x500/"model.sdf").write_text(
        f'<sdf><model><link name="base_link">{sensors}</link></model></sdf>')
    assets, path, config = frame.loadAirframe(argsFor(tmp_path))
    return assets, sim.ThrustCurve(path/"motor_thrust.yaml"), config


def test_full_vehicle_mass_tensor_and_center(modelFiles):
    root, curve, config = modelFiles
    model, params = sim.buildModel(root, root, curve, config)
    assert model.get("name") == "aircraft_175g"
    assert len(model.findall("link")) == 7
    mass = 0.
    moment = np.zeros(3)
    tensor = np.zeros((3,3))
    for link in model.findall("link"):
        m = float(link.findtext("inertial/mass"))
        pos = np.fromstring(link.findtext("pose","0 0 0"), sep=" ")[:3]
        pos += np.fromstring(link.findtext("inertial/pose","0 0 0"), sep=" ")[:3]
        mass += m
        moment += m*pos
        inertia = link.find("inertial/inertia")
        for i,a in enumerate("xyz"):
            for j,b in enumerate("xyz"):
                tensor[i,j] += float(inertia.findtext("i"+"".join(sorted(a+b)), "0"))
        tensor += m*(np.eye(3)*np.dot(pos,pos) - np.outer(pos,pos))
    assert mass == pytest.approx(.175)
    np.testing.assert_allclose(moment,0.,atol=1e-15)
    np.testing.assert_allclose(tensor, [[.00022,1e-6,-2e-6],[1e-6,.00030,0],[-2e-6,0,.00045]], atol=1e-15)
    assert config["scenes"]["rmuc2027"]["spawn_pose"][2] == pytest.approx(1.844)
    assert curve.force(params["MPC_THR_HOVER"]) * 4 == pytest.approx(.175*9.80665)
    assert config["hover_throttle"] == params["MPC_THR_HOVER"]
    assert params["MC_ROLLRATE_K"] == .4 and params["THR_MDL_FAC"] == 0
    slope = (1.4-.38)/.7
    assert params["MC_PITCHRATE_K"] == pytest.approx(2.6*40*.00030/(slope*.0425))
    assert params["MC_YAWRATE_K"] == pytest.approx((.1/.03)*.00045/(slope*.018))


def test_gazebo_roll_pitch_tuning_and_overrides(modelFiles):
    root, curve, config = modelFiles
    config["dynamics"]["px4_params"] = {}
    _, params = sim.buildModel(root, root, curve, config)
    slope = (1.4-.38)/.7
    assert params["MC_ROLLRATE_K"] == pytest.approx(2.6*40*.00022/(slope*.05))
    for axis in ("ROLL", "PITCH"):
        assert params[f"MC_{axis}_P"] == 5.5
        assert params[f"MC_{axis}RATE_I"] == .12
    assert "MC_YAW_P" not in params and "MC_YAWRATE_I" not in params
    overrides = {"MC_PITCH_P": 4.8, "MC_ROLLRATE_I": .15, "MC_ROLLRATE_K": .4}
    config["dynamics"]["px4_params"] = overrides
    _, adjusted = sim.buildModel(root, root, curve, config)
    assert adjusted == {**params, **overrides}


def test_rotors_and_topics(modelFiles):
    root, curve, config = modelFiles
    model, params = sim.buildModel(root, root, curve, config)
    for i, (x,y,z) in enumerate(config["dynamics"]["rotors_flu_m"]):
        plugin = model.findall(f"plugin[@filename='{sim.PLUGIN}']")[i]
        pose = model.findtext(f"link[@name='rotor_{i}']/pose")
        np.testing.assert_allclose(np.fromstring(pose,sep=" ")[:3], [x,y,z])
        assert [params[f"CA_ROTOR{i}_P{axis}"] for axis in "XYZ"] == [x,-y,-z]
        assert params[f"CA_ROTOR{i}_KM"] == (.018 if i<2 else -.018)
        assert plugin.findtext("turningDirection") == ("ccw" if i<2 else "cw")
        assert float(plugin.findtext("timeConstantUp")) == .013
        assert float(plugin.findtext("timeConstantDown")) == .023
        assert float(plugin.findtext("motorConstant")) * curve.speed(1000)**2 == pytest.approx(1.4)
    sim.exportModel(root, model, config)
    stored = frame.runConfig(root)
    assert stored["aircraft_name"] == "aircraft_175g"
    assert stored["downward"]["pose"][:3] == [.023,.001,-.01]
    assert stored["flow_ranging_module"]["rangefinder"]["pose"][:3] == [.02,0,-.019]
    assert stored["stereo"]["baseline_m"] == pytest.approx(.058)
    assert ET.parse(root/"flyable.sdf").find("model").get("name") == stored["aircraft_name"]
    assert "340g" not in (root/"flyable.sdf").read_text()
    rows = sim.bridgeConfig("test", model.get("name"))
    assert all("aircraft_175g" in r["gz_topic_name"] for r in rows[1:])


def test_derived_mono_mount(modelFiles):
    root, curve, config = modelFiles
    model, _ = sim.buildModel(root, root, curve, config)
    scene = root/"empty.sdf"
    scene.write_text('<sdf version="1.9"><world name="test"/></sdf>')
    sim.writeWorld(scene, root/"world.sdf", model, config["scenes"]["empty"])
    (root/"bridge.yaml").write_text(yaml.safe_dump(sim.bridgeConfig("test",model.get("name"))))
    mono.generate(root, root/"mono")
    sensor = ET.parse(root/"mono/world.sdf").find(".//sensor[@name='front_mono']")
    assert sensor.findtext("topic") == "/aircraft_175g/front_mono/image"
    np.testing.assert_allclose(np.fromstring(sensor.findtext("pose"),sep=" ")[:3], [.054,.001,.02])
    calib = yaml.safe_load((root/"mono/front_mono.yaml").read_text())
    np.testing.assert_allclose(np.array(calib["T_base_link_optical"])[:3,3], [.054,.001,.02])


def test_no_silent_fallback(modelFiles):
    root, curve, config = modelFiles
    with pytest.raises(FileNotFoundError):
        frame.loadAirframe(argsFor(root, "--airframe", "340g"))
    config["dynamics"]["rotors_flu_m"].reverse()
    with pytest.raises(ValueError, match="rotor order"):
        sim.buildModel(root, root, curve, config)
    with pytest.raises(ValueError, match="motor limit"):
        curve.throttle(curve.forces[-1])
    (root/"aircraft-config.yaml").write_text("aircraft_name: other\n")
    with pytest.raises(ValueError, match="Unknown"):
        frame.runConfig(root)

