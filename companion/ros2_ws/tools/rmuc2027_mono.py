#!/usr/bin/env python3
"""将 27UC Task 3 仿真世界派生为机体中线前视单目。场地网格沿用源文件引用。"""

import argparse
from copy import deepcopy
import math
import re
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


NAME = "front_mono"
FRAME = "front_mono_optical"
ROS = f"/boom_birds/{NAME}"
POSITION = (0.071, 0, 0.0144)


def _one(parent, path):
    matches = parent.findall(path)
    if len(matches) != 1:
        raise ValueError(f"expected one {path}, got {len(matches)}")
    return matches[0]


def _value(parent, path):
    value = (_one(parent, path).text or "").strip()
    if not value:
        raise ValueError(f"empty {path}")
    return value


def makeMonoSensor(leftSensor: ET.Element, aircraft="aircraft_340g", position=POSITION) -> ET.Element:
    """复制 Task 3 左目，输出相对 base_link 的单个 SDF sensor。"""
    if (leftSensor.tag, leftSensor.get("type"), leftSensor.get("name")) != ("sensor", "camera", "left"):
        raise ValueError("expected the left camera sensor")
    sensor = deepcopy(leftSensor)
    sensor.set("name", NAME)
    pose = _one(sensor, "pose")
    pose.attrib.clear()
    pose.text = " ".join(map(str, (*position, 0, 0, 0)))
    _one(sensor, "topic").text = f"/{aircraft}/{NAME}/image"
    _one(sensor, "gz_frame_id").text = FRAME
    camera = _one(sensor, "camera")
    camera.set("name", NAME)
    _one(camera, "camera_info_topic").text = f"/{aircraft}/{NAME}/camera_info"
    projection = _one(camera, "lens/projection")
    for key in ("tx", "ty"):
        if (offset := projection.find(key)) is not None:
            offset.text = "0"
    return sensor


def _calibration(sensor):
    camera = _one(sensor, "camera")
    intrinsics = _one(camera, "lens/intrinsics")
    projection = _one(camera, "lens/projection")
    keys = ("fx", "fy", "cx", "cy")
    k = [float(_value(intrinsics, key)) for key in keys]
    p = [float(_value(projection, "p_" + key)) for key in keys]
    size = [int(_value(camera, "image/" + key)) for key in ("width", "height")]
    if (k != p or not all(map(math.isfinite, k)) or min(k[:2]) <= 0 or min(size) <= 0
            or float(intrinsics.findtext("s", "0")) != 0 or camera.find("distortion") is not None):
        raise ValueError("expected the undistorted Task 3 pinhole camera with P[:3,:3] = K")
    x, y, z = [float(v) for v in _value(sensor, "pose").split()[:3]]
    return {
        "simulation_only": True,
        "stereo_vio_compatible": False,
        "frame_id": FRAME,
        "image_topic": f"{ROS}/image_raw",
        "camera_info_topic": f"{ROS}/camera_info",
        "resolution": size,
        "camera_model": "pinhole",
        "intrinsics": k,
        "distortion_model": "radtan",
        "distortion_coeffs": [0., 0., 0., 0.],
        # 光学系右、下、前 → base_link 前、左、上，平移单位 m。
        "T_base_link_optical": [[0, 0, 1, x], [-1, 0, 0, y], [0, -1, 0, z], [0, 0, 0, 1]],
    }


def _monoBridge(rows, aircraft):
    if not isinstance(rows, list) or not all(isinstance(row, dict) for row in rows):
        raise ValueError("expected a list of ros_gz_bridge mappings")
    result = []
    for row in rows:
        ros = row["ros_topic_name"]
        gz = row["gz_topic_name"]
        if ros.startswith(ROS + "/") or gz.startswith(f"/{aircraft}/{NAME}/"):
            raise ValueError("front_mono bridge already exists")
        if (ros.startswith(("/boom_birds/stereo/", "/boom_birds/depth/"))
                or gz.startswith((f"/{aircraft}/left/", f"/{aircraft}/right/"))):
            continue
        result.append(row)
    for imageName, rosName, msg in (("image", "image_raw", "Image"),
                                    ("camera_info", "camera_info", "CameraInfo")):
        result.append({
            "gz_topic_name": f"/{aircraft}/{NAME}/{imageName}",
            "ros_topic_name": f"{ROS}/{rosName}",
            "ros_type_name": f"sensor_msgs/msg/{msg}",
            "gz_type_name": f"gz.msgs.{msg}",
            "direction": "GZ_TO_ROS",
        })
    return result


def _openvinsFiles(source, base, worldName, rows, calibration, aircraft):
    """只接受 Task 3 的同轴同原点仿真 IMU。时钟与相机均为仿真时间。"""
    imu = _one(base, "sensor[@name='imu_sensor']")
    pose = imu.find("pose")
    if (imu.get("type") != "imu" or _value(imu, "gz_frame_id") != "base_link"
            or (pose is not None and (pose.attrib or list(map(float, _value(imu, "pose").split())) != [0] * 6))):
        raise ValueError("expected Task 3 IMU at base_link origin, aligned FLU")
    topic = "/boom_birds/sim/imu_flu"
    gzTopic = f"/world/{worldName}/model/{aircraft}/link/base_link/sensor/imu_sensor/imu"
    imuRows = [row for row in rows if row["ros_topic_name"] == topic]
    if (len(imuRows) != 1 or imuRows[0]["gz_topic_name"] != gzTopic
            or imu.findtext("topic", gzTopic) != gzTopic
            or imuRows[0].get("direction") != "GZ_TO_ROS"
            or imuRows[0].get("ros_type_name") != "sensor_msgs/msg/Imu"
            or imuRows[0].get("gz_type_name") != "gz.msgs.IMU"):
        raise ValueError(f"expected one Task 3 IMU bridge to {topic}")

    imuText = (source / "kalibr_imu_chain.yaml").read_text(encoding="utf-8")
    imuChain = yaml.safe_load(imuText.removeprefix("%YAML:1.0\n"))
    identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    rate = float(_value(imu, "update_rate"))
    if (not imuText.startswith("%YAML:1.0\n") or set(imuChain) != {"imu0"}
            or imuChain["imu0"].get("T_i_b") != identity or imuChain["imu0"].get("rostopic") != topic
            or imuChain["imu0"].get("time_offset") != 0 or not math.isfinite(rate)
            or rate <= 0 or imuChain["imu0"].get("update_rate") != rate):
        raise ValueError("inconsistent Task 3 IMU calibration")

    # 上面已核对 T_i_b = I，故 T_imu_cam = T_base_link_optical，不能套用左目横向偏置。
    cam = {"T_imu_cam": [list(map(float, row)) for row in calibration["T_base_link_optical"]]}
    for key in ("camera_model", "distortion_model", "distortion_coeffs", "intrinsics", "resolution"):
        cam[key] = calibration[key]
    cam.update(rostopic=calibration["image_topic"], timeshift_cam_imu=0.0)

    class ChainDumper(yaml.SafeDumper):
        pass

    ChainDumper.add_representer(list, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True))
    camText = "%YAML:1.0\n---\n" + yaml.dump({"cam0": cam}, Dumper=ChainDumper, sort_keys=False, width=1000)

    # OpenCV FileStorage 对字符串和浮点格式敏感，保留 Task 3 其余参数的原始文本。
    header, _, config = (source / "estimator_config.yaml").read_text(encoding="utf-8").partition("\n")
    if header.partition("#")[0].strip() != "%YAML:1.0":
        raise ValueError("expected OpenCV Task 3 estimator_config.yaml")
    config = "\n".join(line for line in config.splitlines() if line.strip() and not line.lstrip().startswith("#"))
    for key, value in (("use_stereo", "false"), ("max_cameras", "1"), ("stereo_geometry_check", "false"),
                       ("relative_config_imu", '"kalibr_imu_chain.yaml"'),
                       ("relative_config_imucam", '"kalibr_imucam_chain.yaml"')):
        config, count = re.subn(rf"^{key}:.*$", f"{key}: {value}", config, flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f"expected one Task 3 estimator setting {key}")
    config = "%YAML:1.0\n# SIMULATION ONLY: Task 3 front mono + FLU IMU\n" + config
    return {"estimator_config.yaml": config + "\n", "kalibr_imu_chain.yaml": imuText,
            "kalibr_imucam_chain.yaml": camText}


def generate(source: Path, output: Path, *, openvins: bool = False) -> None:
    """只写新目录。可选生成独立单目 VIO 参数，无飞控参数。"""
    world = ET.parse(source / "world.sdf")
    names = [m.get("name") for m in world.findall("./world/model")
             if m.get("name") in ("aircraft_175g", "aircraft_340g")]
    if len(names) != 1:
        raise ValueError("expected one supported aircraft")
    aircraft = names[0]
    base = _one(world, f"./world/model[@name='{aircraft}']/link[@name='base_link']")
    if base.find(f"sensor[@name='{NAME}']") is not None:
        raise ValueError("front_mono sensor already exists")
    left = _one(base, "sensor[@name='left']")
    right = _one(base, "sensor[@name='right']")
    if right.get("type") != "camera":
        raise ValueError("expected the right camera sensor")
    position = POSITION
    if aircraft == "aircraft_175g":
        pair = [[float(v) for v in _value(camera, "pose").split()[:3]] for camera in (left, right)]
        position = tuple((a+b)/2 for a, b in zip(*pair))
    sensor = makeMonoSensor(left, aircraft, position)
    base[list(base).index(left)] = sensor
    base.remove(right)
    calibration = _calibration(sensor)
    rows = _monoBridge(yaml.safe_load((source / "bridge.yaml").read_text(encoding="utf-8")), aircraft)

    if openvins:
        configs = _openvinsFiles(source, base, _one(world, "world").get("name"), rows, calibration, aircraft)

    ET.register_namespace("gz", "http://gazebosim.org")
    output.mkdir(parents=True, exist_ok=False)
    world.write(output / "world.sdf", encoding="utf-8", xml_declaration=True)
    for name, config in (("bridge.yaml", rows), ("front_mono.yaml", calibration)):
        (output / name).write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    if openvins:
        (output / "openvins").mkdir()
        for name, text in configs.items():
            (output / "openvins" / name).write_text(text, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path, help="Task 3 的 world.sdf 和 bridge.yaml 所在目录")
    parser.add_argument("--output", required=True, type=Path, help="尚不存在的仿真输出目录")
    parser.add_argument("--openvins", action="store_true", help="使用 Task 3 仿真 IMU 生成单目 OpenVINS 参数")
    args = parser.parse_args()
    generate(args.source, args.output, openvins=args.openvins)
    print(f"{args.output}  仿真单目 {ROS}/image_raw，禁止复用双目 VIO 配置。")


if __name__ == "__main__":
    main()
