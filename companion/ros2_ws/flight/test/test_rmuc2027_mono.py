"""27UC 前视单目派生配置。只检查 SDF、桥接和标定，不启动仿真。"""

from copy import deepcopy
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_mono as mono


LEFT = """<sensor name="left" type="camera">
  <pose>0.071 0.03391538 0.0144 0 0 0</pose>
  <topic>/aircraft_340g/left/image</topic>
  <gz_frame_id>cam0</gz_frame_id>
  <update_rate>15</update_rate>
  <camera name="left">
    <camera_info_topic>/aircraft_340g/left/camera_info</camera_info_topic>
    <horizontal_fov>1.4387190768650975</horizontal_fov>
    <image><width>640</width><height>480</height><format>L8</format></image>
    <lens>
      <intrinsics><fx>365</fx><fy>366</fy><cx>325</cx><cy>243</cy><s>0</s></intrinsics>
      <projection><p_fx>365</p_fx><p_fy>366</p_fy><p_cx>325</p_cx><p_cy>243</p_cy><tx>0</tx></projection>
    </lens>
    <clip><near>0.05</near><far>15</far></clip>
  </camera>
</sensor>"""


def test_sensor_copy_preserves_lens_and_image():
    left = ET.fromstring(LEFT)
    old = ET.tostring(left)
    out = mono.makeMonoSensor(left)
    assert ET.tostring(left) == old
    assert out.get("name") == out.find("camera").get("name") == "front_mono"
    assert out.findtext("pose") == "0.071 0 0.0144 0 0 0"
    assert out.findtext("gz_frame_id") == "front_mono_optical"
    assert out.findtext("topic") == "/aircraft_340g/front_mono/image"
    assert out.findtext("camera/camera_info_topic") == "/aircraft_340g/front_mono/camera_info"
    for path in ("camera/lens", "camera/image", "camera/clip", "camera/horizontal_fov", "update_rate"):
        assert ET.tostring(out.find(path)) == ET.tostring(left.find(path))


@pytest.mark.parametrize("name", ["right", "downward", "front_mono"])
def test_reject_non_left_camera(name):
    with pytest.raises(ValueError, match="left camera"):
        mono.makeMonoSensor(ET.fromstring(LEFT.replace("left", name)))


@pytest.fixture
def task3(tmp_path):
    source = tmp_path / "task3"
    source.mkdir()
    world = ET.fromstring("""<sdf version="1.9" xmlns:gz="http://gazebosim.org">
      <world name="rmuc2027_arena"><model name="aircraft_340g">
        <link name="base_link">
          <collision name="stereo_housing"/>
          <sensor name="imu_sensor" type="imu"/>
          <sensor name="down_range" type="gpu_lidar"/>
          <sensor name="right" type="camera"/>
        </link>
        <link name="downward_camera_link"><sensor name="downward" type="camera"/></link>
        <link name="flow_link"><sensor name="optical_flow" type="custom" gz:type="optical_flow"/></link>
      </model></world></sdf>""")
    world.find(".//link").append(ET.fromstring(LEFT))
    ET.ElementTree(world).write(source / "world.sdf")
    rows = [{"ros_topic_name": "/clock", "gz_topic_name": "/world/rmuc2027_arena/clock"},
            {"ros_topic_name": "/boom_birds/platform/range", "gz_topic_name": "/aircraft_340g/down_range"}]
    for side in ("left", "right"):
        for name in ("image", "camera_info"):
            rows.append({"gz_topic_name": f"/aircraft_340g/{side}/{name}",
                         "ros_topic_name": f"/boom_birds/stereo/{side}/{name}"})
    rows.append({"gz_topic_name": "/aircraft_340g/depth", "ros_topic_name": "/boom_birds/stereo/depth"})
    (source / "bridge.yaml").write_text(yaml.safe_dump(rows))
    (source / "estimator_config.yaml").write_text("use_stereo: true\n")
    return source


def test_generated_files_keep_unrelated_sensors_and_remove_stereo(task3, tmp_path):
    original = {p: p.read_bytes() for p in task3.iterdir()}
    target = tmp_path / "mono"
    mono.generate(task3, target)
    assert {p: p.read_bytes() for p in task3.iterdir()} == original
    assert {p.name for p in target.iterdir()} == {"world.sdf", "bridge.yaml", "front_mono.yaml"}
    out = ET.parse(target / "world.sdf")
    assert [s.get("name") for s in out.findall(".//sensor")] == [
        "imu_sensor", "down_range", "front_mono", "downward", "optical_flow"]
    assert out.find(".//collision").get("name") == "stereo_housing"
    assert 'gz:type="optical_flow"' in (target / "world.sdf").read_text()
    rows = yaml.safe_load((target / "bridge.yaml").read_text())
    assert rows[:2] == yaml.safe_load(original[task3 / "bridge.yaml"])[:2]
    assert [r["ros_topic_name"] for r in rows[2:]] == [
        "/boom_birds/front_mono/image_raw", "/boom_birds/front_mono/camera_info"]
    sensor = out.find(".//sensor[@name='front_mono']")
    assert [r["gz_topic_name"] for r in rows[2:]] == [
        sensor.findtext("topic"), sensor.findtext("camera/camera_info_topic")]
    assert [r["ros_type_name"] for r in rows[2:]] == ["sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo"]
    info = yaml.safe_load((target / "front_mono.yaml").read_text())
    assert info["simulation_only"] and not info["stereo_vio_compatible"]
    assert info["intrinsics"] == [365, 366, 325, 243]
    assert info["resolution"] == [640, 480]
    assert info["T_base_link_optical"] == [
        [0, 0, 1, .071], [-1, 0, 0, 0], [0, -1, 0, .0144], [0, 0, 0, 1]]
    with pytest.raises(FileExistsError):
        mono.generate(task3, target)


@pytest.mark.parametrize("fault", ["missing_right", "duplicate_left", "wrong_projection"])
def test_invalid_source_does_not_write_partial_output(task3, tmp_path, fault):
    world = ET.parse(task3 / "world.sdf")
    link = world.find(".//link")
    if fault == "missing_right":
        link.remove(link.find("sensor[@name='right']"))
    elif fault == "duplicate_left":
        link.append(deepcopy(link.find("sensor[@name='left']")))
    else:
        link.find(".//p_fx").text = "100"
    world.write(task3 / "world.sdf")
    with pytest.raises(ValueError):
        mono.generate(task3, tmp_path / "mono")
    assert not (tmp_path / "mono").exists()


@pytest.fixture
def vioSource(task3):
    world = ET.parse(task3 / "world.sdf")
    imu = world.find(".//sensor[@name='imu_sensor']")
    ET.SubElement(imu, "gz_frame_id").text = "base_link"
    ET.SubElement(imu, "update_rate").text = "500"
    world.write(task3 / "world.sdf")
    rows = yaml.safe_load((task3 / "bridge.yaml").read_text())
    rows.append({
        "gz_topic_name": "/world/rmuc2027_arena/model/aircraft_340g/link/base_link/sensor/imu_sensor/imu",
        "ros_topic_name": "/boom_birds/sim/imu_flu",
        "ros_type_name": "sensor_msgs/msg/Imu", "gz_type_name": "gz.msgs.IMU", "direction": "GZ_TO_ROS",
    })
    (task3 / "bridge.yaml").write_text(yaml.safe_dump(rows))
    (task3 / "kalibr_imu_chain.yaml").write_text("""%YAML:1.0
---
imu0:
  T_i_b: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
  update_rate: 500.0
  rostopic: /boom_birds/sim/imu_flu
  time_offset: 0.0
  accelerometer_noise_density: 0.00030678852651297114
""")
    (task3 / "estimator_config.yaml").write_text("""%YAML:1.0 # OpenCV
# /boom_birds/stereo/right_raw
use_stereo: true # stereo
max_cameras: 2
stereo_geometry_check: true
relative_config_imu: "/wrong/imu.yaml"
relative_config_imucam: "../stereo.yaml"
gravity_mag: 9.8
""")
    return task3


def test_openvins_cli_generates_independent_sim_config(vioSource, tmp_path, monkeypatch):
    original = {p: p.read_bytes() for p in vioSource.iterdir()}
    target = tmp_path / "mono"
    monkeypatch.setattr(sys, "argv", ["mono", "--source", str(vioSource), "--output", str(target), "--openvins"])
    mono.main()
    assert {p: p.read_bytes() for p in vioSource.iterdir()} == original
    config = target / "openvins"
    assert sorted(p.name for p in config.iterdir()) == [
        "estimator_config.yaml", "kalibr_imu_chain.yaml", "kalibr_imucam_chain.yaml"]
    text = (config / "estimator_config.yaml").read_text()
    assert text.startswith("%YAML:1.0\n# SIMULATION ONLY") and "/stereo/" not in text
    settings = yaml.safe_load(text.split("\n", 1)[1])
    assert settings["max_cameras"] == 1 and settings["use_stereo"] is False
    assert settings["stereo_geometry_check"] is False and settings["gravity_mag"] == 9.8
    assert (config / settings["relative_config_imu"]).read_bytes() == original[vioSource / "kalibr_imu_chain.yaml"]
    cams = yaml.safe_load((config / settings["relative_config_imucam"]).read_text().split("\n", 1)[1])
    assert list(cams) == ["cam0"]
    cam = cams["cam0"]
    info = yaml.safe_load((target / "front_mono.yaml").read_text())
    assert cam["T_imu_cam"] == info["T_base_link_optical"]
    assert cam["T_imu_cam"][1][3] == 0 and cam["timeshift_cam_imu"] == 0
    assert cam["rostopic"] == info["image_topic"] == "/boom_birds/front_mono/image_raw"
    for key in ("intrinsics", "resolution", "camera_model", "distortion_model", "distortion_coeffs"):
        assert cam[key] == info[key]


@pytest.mark.parametrize("name,before,after", [
    ("world.sdf", "<gz_frame_id>base_link", "<pose>0.1 0 0 0 0 0</pose><gz_frame_id>base_link"),
    ("bridge.yaml", "/boom_birds/sim/imu_flu", "/boom_birds/imu"),
    ("kalibr_imu_chain.yaml", "500.0", "200.0"),
    ("kalibr_imu_chain.yaml", "[1, 0, 0, 0]", "[1, 0, 0, 0.03]"),
    ("kalibr_imu_chain.yaml", "time_offset: 0.0", "time_offset: 0.03"),
    ("estimator_config.yaml", "max_cameras: 2", "max_cameras: 2\nmax_cameras: 2"),
    ("estimator_config.yaml", "stereo_geometry_check: true", ""),
])
def test_openvins_rejects_incompatible_source(vioSource, tmp_path, name, before, after):
    path = vioSource / name
    assert before in path.read_text()
    path.write_text(path.read_text().replace(before, after))
    with pytest.raises(ValueError):
        mono.generate(vioSource, tmp_path / "mono", openvins=True)
    assert not (tmp_path / "mono").exists()
