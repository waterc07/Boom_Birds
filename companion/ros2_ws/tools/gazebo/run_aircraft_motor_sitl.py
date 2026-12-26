"""生成 175 g 或 340 g 机体及传感器配置，启动独立 Gazebo/PX4 SITL。"""

import argparse
from bisect import bisect_left
from contextlib import ExitStack
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import sys
import subprocess
from threading import Lock
import time
import xml.etree.ElementTree as ET

import yaml

if __package__:
    from . import gazebo_render as render
    from .gazebo_airframe import addAirframeOptions, loadAirframe, xyz
else:
    import gazebo_render as render
    from gazebo_airframe import addAirframeOptions, loadAirframe, xyz

WS = Path(__file__).resolve().parents[2]
sys.path.append(str(WS / "flight"))
SIM = WS / "src/boom_birds_sim"
ACTUATOR_SCALE = 1000
REFERENCE_SPEED = 1000.0  # Equivalent Gazebo speed at full thrust. No RPM measurement.
SENSOR_LINK_MASS = 0.00001
ROTOR_MASS = 0.0001  # Numerical inertia for links. Included in the aircraft total.
ROTORS = (
    ("front_right", "ccw"),
    ("rear_left", "ccw"),
    ("front_left", "cw"),
    ("rear_right", "cw"),
)
PLUGIN = "gz-sim-multicopter-motor-model-system"


class ThrustCurve:
    def __init__(self, path):
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.throttles = [float(point["throttle"]) for point in config["curve"]]
        self.forces = [float(point["thrust_n"]) for point in config["curve"]]
        if not (
            config["interpolation"] == "linear"
            and len(self.throttles) >= 2
            and all(math.isfinite(value) for value in self.throttles + self.forces)
            and self.throttles[0] == 0 and self.throttles[-1] == 1
            and self.forces[0] == 0
            and all(a < b for a, b in zip(self.throttles, self.throttles[1:]))
            and all(a < b for a, b in zip(self.forces, self.forces[1:]))
        ):
            raise ValueError("Expected increasing throttle and thrust starting at zero")

    def force(self, throttle):
        throttle = max(0.0, min(1.0, throttle))
        right = max(1, bisect_left(self.throttles, throttle))
        left = right - 1
        fraction = (throttle - self.throttles[left]) / (self.throttles[right] - self.throttles[left])
        return self.forces[left] + fraction * (self.forces[right] - self.forces[left])

    def throttle(self, force):
        if not 0 < force < self.forces[-1]:
            raise ValueError("hover requires thrust below the motor limit")
        right = bisect_left(self.forces, force)
        left = right-1
        ratio = (force-self.forces[left]) / (self.forces[right]-self.forces[left])
        return self.throttles[left] + ratio*(self.throttles[right]-self.throttles[left])

    def slope(self, throttle):
        right = max(1, bisect_left(self.throttles, throttle))
        return ((self.forces[right] - self.forces[right-1])
                / (self.throttles[right] - self.throttles[right-1]))

    @property
    def motorConstant(self):
        return self.forces[-1] / REFERENCE_SPEED**2

    def speed(self, actuator):
        return math.sqrt(self.force(actuator / ACTUATOR_SCALE) / self.motorConstant)


def put(parent, tag, value=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    if value is not None:
        item.text = str(value)
    return item


def addRotor(model, index, position, direction, curve, dynamics):
    name = f"rotor_{index}"
    rotor = put(model, "link", name=name)
    put(rotor, "pose", vector((*position, 0, 0, 0)))
    inertial = put(rotor, "inertial")
    put(inertial, "mass", ROTOR_MASS)
    tensor = put(inertial, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        put(tensor, axis, 1e-8)
    joint = put(model, "joint", name=f"{name}_joint", type="revolute")
    put(joint, "parent", "base_link")
    put(joint, "child", name)
    axis = put(joint, "axis")
    put(axis, "xyz", "0 0 1")
    limit = put(axis, "limit")
    put(limit, "lower", -1e16)
    put(limit, "upper", 1e16)
    plugin = put(model, "plugin", filename=PLUGIN, name="gz::sim::systems::MulticopterMotorModel")
    for tag, value in {
        "jointName": f"{name}_joint",
        "linkName": name,
        "turningDirection": direction,
        "actuator_number": index,
        "commandSubTopic": "command/calibrated_motor_speed",
        "motorType": "velocity",
        "motorConstant": curve.motorConstant,
        "maxRotVelocity": REFERENCE_SPEED,
        "momentConstant": dynamics["moment_constant_m"],
        "timeConstantUp": dynamics["tau_up_s"],
        "timeConstantDown": dynamics["tau_down_s"],
        "rotorVelocitySlowdownSim": 10,
    }.items():
        put(plugin, tag, value)



def vector(values):
    return " ".join(str(value) for value in values)


def sensorTopic(aircraft, name):
    return f"/{aircraft}/{name}"


def addCamera(aircraft, body, name, pose, config, opticalFrame, baseline=0.0):
    width, height = config["resolution"]
    fx, fy, cx, cy = config["intrinsics"]
    near, far = config["clip_m"]
    topic = sensorTopic(aircraft, name)
    sensor = put(body, "sensor", name=name, type="camera")
    put(sensor, "pose", vector(pose))
    put(sensor, "topic", f"{topic}/image")
    put(sensor, "gz_frame_id", opticalFrame)
    put(sensor, "always_on", 1)
    put(sensor, "update_rate", config["rate_hz"])
    camera = put(sensor, "camera", name=name)
    put(camera, "camera_info_topic", f"{topic}/camera_info")
    put(camera, "horizontal_fov", 2 * math.atan(width / (2 * fx)))
    image = put(camera, "image")
    put(image, "width", width)
    put(image, "height", height)
    put(image, "format", config.get("image_format", "L8"))
    put(image, "anti_aliasing", 0)
    lens = put(camera, "lens")
    intrinsics = put(lens, "intrinsics")
    for key, value in (("fx", fx), ("fy", fy), ("cx", cx), ("cy", cy), ("s", 0)):
        put(intrinsics, key, value)
    projection = put(lens, "projection")
    for key, value in (("p_fx", fx), ("p_fy", fy), ("p_cx", cx), ("p_cy", cy), ("tx", -fx * baseline)):
        put(projection, key, value)
    clip = put(camera, "clip")
    put(clip, "near", near)
    put(clip, "far", far)


def stereoPositions(config):
    x, y, z = config["center_m"]
    half = config["baseline_m"] / 2
    return (x, y + half, z), (x, y - half, z)


def sensorMount(model, name, pose):
    mount = put(model, "link", name=name)
    put(mount, "pose", vector(pose), relative_to="base_link")
    inertial = put(mount, "inertial")
    put(inertial, "mass", SENSOR_LINK_MASS)
    tensor = put(inertial, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        put(tensor, axis, 1e-9)
    joint = put(model, "joint", name=f"{name}_joint", type="fixed")
    put(joint, "parent", "base_link")
    put(joint, "child", name)
    return mount


def addOpticalFlow(model, config):
    mount = sensorMount(model, "flow_link", config["pose"])
    sensor = put(mount, "sensor", name="flow_camera", type="camera")
    put(sensor, "always_on", 1)
    put(sensor, "update_rate", config["rate_hz"])
    camera = put(sensor, "camera")
    put(camera, "horizontal_fov", config["horizontal_fov_rad"])
    image = put(camera, "image")
    put(image, "width", config["resolution"][0])
    put(image, "height", config["resolution"][1])
    put(image, "format", "R8G8B8")
    clip = put(camera, "clip")
    put(clip, "near", config["clip_m"][0])
    put(clip, "far", config["clip_m"][1])

    flow = put(mount, "sensor", name="optical_flow", type="custom", **{"gz:type": "optical_flow"})
    put(flow, "always_on", 1)
    put(flow, "update_rate", config["rate_hz"])


def addSensors(model, body, config):
    aircraft = model.get("name")
    stereo = config["stereo"]
    for index, (name, position) in enumerate(zip(("left", "right"), stereoPositions(stereo))):
        addCamera(aircraft, body, name, (*position, 0, 0, 0), stereo, f"cam{index}", index * stereo["baseline_m"])
    downward = config["downward"]
    mount = sensorMount(model, "downward_camera_link", downward["pose"])
    addCamera(aircraft, mount, "downward", (0, 0, 0, 0, 0, 0), downward, "downward_optical")

    module = config["flow_ranging_module"]
    addOpticalFlow(model, module["optical_flow"])
    ranging = module["rangefinder"]
    sensor = put(body, "sensor", name="down_range", type="gpu_lidar")
    put(sensor, "pose", vector(ranging["pose"]))
    put(sensor, "topic", sensorTopic(aircraft, "down_range_raw"))
    put(sensor, "gz_frame_id", "range_sensor")
    put(sensor, "always_on", 1)
    put(sensor, "update_rate", ranging["rate_hz"])
    lidar = put(sensor, "lidar")
    scan = put(lidar, "scan")
    for dimension in ("horizontal", "vertical"):
        direction = put(scan, dimension)
        for key, value in (("samples", 1), ("resolution", 1), ("min_angle", 0), ("max_angle", 0)):
            put(direction, key, value)
    limits = put(lidar, "range")
    rayNear = float(ranging.get("ray_near_m", 0.0001))
    physicalMin, physicalMax = ranging["limits_m"]
    if not 0 < rayNear < physicalMin < physicalMax < math.inf:
        raise ValueError("Expected ray_near_m < minimum ToF range < maximum ToF range")
    put(limits, "min", rayNear)
    put(limits, "max", physicalMax)
    put(limits, "resolution", 0.001)


def bridgeConfig(world, aircraft):
    rows = []

    def add(gazebo, ros, rosType, gazeboType):
        rows.append(dict(gz_topic_name=gazebo, ros_topic_name=ros, ros_type_name=rosType,
                         gz_type_name=f"gz.msgs.{gazeboType}", direction="GZ_TO_ROS"))

    add(f"/world/{world}/clock", "/clock", "rosgraph_msgs/msg/Clock", "Clock")
    for name, image, info in (
        ("left", "/boom_birds/stereo/left_raw", "/boom_birds/stereo/left/camera_info"),
        ("right", "/boom_birds/stereo/right_raw", "/boom_birds/stereo/right/camera_info"),
        ("downward", "/boom_birds/downward/image", "/boom_birds/downward/camera_info"),
    ):
        add(f"{sensorTopic(aircraft, name)}/image", image, "sensor_msgs/msg/Image", "Image")
        add(f"{sensorTopic(aircraft, name)}/camera_info", info, "sensor_msgs/msg/CameraInfo", "CameraInfo")
    add(sensorTopic(aircraft, "down_range"), "/boom_birds/platform/range", "sensor_msgs/msg/Range", "LaserScan")
    imu = f"/world/{world}/model/{aircraft}/link/base_link/sensor/imu_sensor/imu"
    add(imu, "/boom_birds/sim/imu_flu", "sensor_msgs/msg/Imu", "IMU")
    return rows


def saveStereoCalibration(out, config):
    import numpy as np

    fx, fy, cx, cy = config["intrinsics"]
    k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    rotation = np.eye(3)
    translation = np.array([[-config["baseline_m"]], [0.0], [0.0]])
    projection = np.column_stack((k, np.zeros(3)))
    rightProjection = projection.copy()
    rightProjection[0, 3] = -fx * config["baseline_m"]
    np.savez(
        out / "stereo_sim.npz", image_size=np.array(config["resolution"]),
        K1=k, K2=k, D1=np.zeros(5), D2=np.zeros(5), R=rotation, T=translation,
        R1=rotation, R2=rotation, P1=projection, P2=rightProjection,
    )
    # T_imu_cam expresses the optical axes in the FRD IMU frame at the body origin.
    lines = ["%YAML:1.0", "---"]
    for index, (x, y, z) in enumerate(stereoPositions(config)):
        topic = ("left_raw", "right_raw")[index]
        lines.extend((
            f"cam{index}:",
            "  T_imu_cam:",
            f"    - [0.0, 0.0, 1.0, {x}]",
            f"    - [1.0, 0.0, 0.0, {-y}]",
            f"    - [0.0, 1.0, 0.0, {-z}]",
            "    - [0.0, 0.0, 0.0, 1.0]",
            "  camera_model: pinhole",
            "  distortion_model: radtan",
            "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]",
            f"  intrinsics: {json.dumps(config['intrinsics'])}",
            f"  resolution: {json.dumps(config['resolution'])}",
            f"  rostopic: /boom_birds/stereo/{topic}",
        ))
    (out / "stereo_imu_frd.yaml").write_text("\n".join(lines) + "\n")

def reserveLinkInertia(body, model):
    """质量、质心和惯量均以原始 CAD 模型为准，扣除附加关节的数值质量。"""
    import numpy as np

    inertial = body.find("inertial")
    pose = [float(v) for v in inertial.findtext("pose", "0 0 0 0 0 0").split()]
    if len(pose) != 6 or any(pose[:3]):
        raise ValueError("175 g CAD origin must be its centre of mass")
    cr, cp, cy = np.cos(pose[3:])
    sr, sp, sy = np.sin(pose[3:])
    axes = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    tensor = inertial.find("inertia")
    entries = [["i" + "".join(sorted(a+b)) for a in "xyz"] for b in "xyz"]
    inertia = np.array([[float(tensor.findtext(k, "0")) for k in row] for row in entries])
    fullTensor = axes @ inertia @ axes.T
    mass = float(inertial.findtext("mass"))
    moment = np.zeros(3)

    def shift(m, p):
        return m * (np.eye(3) * (p @ p) - np.outer(p, p))

    for link in model.findall("link"):
        if link is body:
            continue
        position = np.fromstring(link.findtext("pose"), sep=" ")[:3]
        m = float(link.findtext("inertial/mass"))
        mass -= m
        moment += m * position
        # 各附加 link 的惯量为各向同性，安装旋转不影响其在本体系的惯量。
        inertia -= np.eye(3)*float(link.findtext("inertial/inertia/ixx"))
        inertia -= shift(m, axes.T @ position)
    center = -moment / mass
    inertia -= shift(mass, axes.T @ center)
    eigen = np.linalg.eigvalsh(inertia)
    if eigen[0] <= 0. or sum(eigen[:2]) < eigen[2]:
        raise ValueError("invalid base_link inertia after link mass correction")
    inertial.find("mass").text = str(mass)
    if inertial.find("pose") is None:
        put(inertial, "pose")
    inertial.find("pose").text = vector((*center, *pose[3:]))
    for i, row in enumerate(entries):
        for j in range(i, 3):
            node = tensor.find(row[j])
            if node is None:
                node = put(tensor, row[j])
            node.text = str(inertia[i, j])
    return fullTensor


def buildModel(px4, assets, curve, config):
    aircraft = config["aircraft_name"]
    collision = aircraft + "_collision"
    model = ET.parse(assets / "models" / collision / "model.sdf").getroot().find("model")
    if model.get("name") != collision or len(model.findall("link")) != 1:
        raise ValueError("expected a single-link " + collision + " template")
    model.set("name", aircraft)
    body = model.find("link[@name='base_link']")
    mass = body.find("inertial/mass")
    expectedMass = .175 if aircraft == "aircraft_175g" else .340
    if not math.isclose(float(mass.text), expectedMass, abs_tol=1.e-7):
        raise ValueError(f"{aircraft}: expected mass {expectedMass} kg")
    x500 = ET.parse(px4 / "Tools/simulation/gz/models/x500_base/model.sdf")
    sensor_names = {"imu_sensor", "air_pressure_sensor", "magnetometer_sensor", "navsat_sensor"}
    sensors = x500.findall("./model/link[@name='base_link']/sensor")
    for sensor in sensors:
        if sensor.get("name") in sensor_names:
            body.append(deepcopy(sensor))
    if {sensor.get("name") for sensor in body.findall("sensor")} != sensor_names:
        raise RuntimeError("X500 simulator sensor definitions were not found")
    addSensors(model, body, config)
    if aircraft == "aircraft_175g":
        dynamics = config["dynamics"]
        rotors = [xyz(p) for p in dynamics["rotors_flu_m"]]
        if len(rotors) != 4:
            raise ValueError("expected four rotor positions")
        for key in ("moment_constant_m", "tau_up_s", "tau_down_s"):
            if not 0 < dynamics[key] < math.inf:
                raise ValueError("invalid " + key)
        feet = [c for c in body.findall("collision") if c.get("name").startswith("foot_")]
        levels = [float(c.findtext("pose").split()[2]) - float(c.findtext("geometry/cylinder/length"))/2
                  for c in feet]
        if not levels or max(levels) - min(levels) > .0001:
            raise ValueError("expected level landing feet")
        scene = config["scenes"]["rmuc2027"]
        deck = scene["landing_deck"]
        scene["spawn_pose"][2] = deck["pose"][2] + deck["size_m"][2]/2 - min(levels) + .002
        params = dict(dynamics.get("px4_params", {}))
    else:
        shapes = json.loads((assets / "collision-geometry.json").read_text())["shapes"]
        rotors = [(*shapes[f"guard_{name}"]["center_m"][:2], -.0008983) for name, _ in ROTORS]
        dynamics = dict(moment_constant_m=.016, tau_up_s=.0125, tau_down_s=.025)
        params = {}
    params.update(MPC_THR_HOVER=curve.throttle(expectedMass * 9.80665 / 4), THR_MDL_FAC=0)
    config["hover_throttle"] = params["MPC_THR_HOVER"]
    for index, ((location, direction), position) in enumerate(zip(ROTORS, rotors)):
        x, y, z = position
        if x * (1 if location.startswith("front") else -1) <= 0 or y * (1 if location.endswith("left") else -1) <= 0:
            raise ValueError(f"unexpected rotor order at {location}")
        addRotor(model, index, position, direction, curve, dynamics)
        params.update({
            f"CA_ROTOR{index}_PX": x,
            f"CA_ROTOR{index}_PY": -y,
            f"CA_ROTOR{index}_PZ": -z,
            f"CA_ROTOR{index}_KM": dynamics["moment_constant_m"] * (1 if direction == "ccw" else -1),
            f"SIM_GZ_EC_MIN{index+1}": 0,
            f"SIM_GZ_EC_MAX{index+1}": ACTUATOR_SCALE,
        })
    if aircraft == "aircraft_175g":
        fullTensor = reserveLinkInertia(body, model)
        # 参照 SIH 1 kg 默认机体的单位控制角加速度，用悬停段单电机增量推力换算。
        slope = curve.slope(params["MPC_THR_HOVER"])
        roll = sum(abs(p[1]) for p in rotors) / 4
        pitch = sum(abs(p[0]) for p in rotors) / 4
        arm = (roll, pitch, dynamics["moment_constant_m"])
        nominal = (.2*5./.025, .2*5./.025, .1/.030)
        for i, axis in enumerate(("ROLL", "PITCH", "YAW")):
            gain = nominal[i] * float(fullTensor[i, i]) / (slope * arm[i])
            # 175 g Gazebo 旋翼响应慢于 SIH。东线回库和 0.8 m 定点复测只调横滚、俯仰。
            if axis != "YAW":
                gain *= 2.6
            gain = params.setdefault("MC_" + axis + "RATE_K", gain)
            if not .01 <= gain <= 5.:
                raise ValueError(f"unsupported {axis} rate gain")
        for axis in ("ROLL", "PITCH"):
            params.setdefault("MC_" + axis + "_P", 5.5)
            params.setdefault("MC_" + axis + "RATE_I", .12)
    else:
        mass.text = str(float(mass.text) - len(ROTORS) * ROTOR_MASS - 2 * SENSOR_LINK_MASS)
    put(model, "plugin", filename="gz-sim-joint-state-publisher-system",
        name="gz::sim::systems::JointStatePublisher")
    return model, params


def exportModel(out, model, config):
    root = ET.Element("sdf", version="1.9", **{"xmlns:gz": "http://gazebosim.org"})
    root.append(deepcopy(model))
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(out / "flyable.sdf", encoding="utf-8", xml_declaration=True)
    (out / "aircraft-config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))


class ThrustRelay:
    def __init__(self, node, curve, aircraft):
        from gz.msgs10.actuators_pb2 import Actuators
        self.messageType = Actuators
        self.publisher = node.advertise(sensorTopic(aircraft, "command/calibrated_motor_speed"), Actuators)
        self.curve = curve
        self.lock = Lock()
        self.latest = None
        command = sensorTopic(aircraft, "command/motor_speed")
        if not node.subscribe(Actuators, command, self.receive):
            raise RuntimeError(f"Could not subscribe to {command}")

    def receive(self, message):
        values = list(message.velocity)
        valid = len(values) == len(ROTORS) and all(math.isfinite(value) for value in values)
        with self.lock:
            self.latest = (time.monotonic(), values) if valid else None

    def tick(self):
        with self.lock:
            data = self.latest
        speeds = [0.0] * len(ROTORS)
        if data is not None and time.monotonic() - data[0] <= 0.3:
            speeds = [self.curve.speed(raw) for raw in data[1]]
        message = self.messageType()
        message.velocity.extend(speeds)
        self.publisher.publish(message)


class DownRangeRelay:
    def __init__(self, node, limits, aircraft, *, grid=False):
        from gz.msgs10.laserscan_pb2 import LaserScan

        self.minimum, self.maximum = map(float, limits)
        self.publisher = node.advertise(sensorTopic(aircraft, "down_range"), LaserScan)
        self.raw = node.advertise(sensorTopic(aircraft, "down_range_raw"), LaserScan) if grid else None
        source = "down_range_grid" if grid else "down_range_raw"
        if not node.subscribe(LaserScan, sensorTopic(aircraft, source), self.receive):
            raise RuntimeError("Could not subscribe to the raw downward laser scan")

    def receive(self, scan):
        if self.raw is not None:
            render.centerRay(scan)
            self.raw.publish(scan)
        scan.range_min = self.minimum
        scan.range_max = self.maximum
        # The nearest surface still occludes the background inside the ToF blind zone.
        for index, distance in enumerate(scan.ranges):
            if distance < self.minimum:
                scan.ranges[index] = -math.inf
            elif distance > self.maximum:
                scan.ranges[index] = math.inf
        self.publisher.publish(scan)


def addDeckTag(link, config):
    # Use the checked-in print master as geometry, with no texture or collision.
    svg = ET.parse(WS.parents[1] / config["apriltag_svg"]).getroot()
    x0, y0, width, height = map(float, svg.get("viewBox").split())
    deckX, deckY, deckHeight = config["size_m"]
    if width / 1000 > deckX or height / 1000 > deckY:
        raise ValueError("AprilTag paper does not fit the landing deck")
    rects = svg.findall("{http://www.w3.org/2000/svg}rect")
    ink = [rect for rect in rects if rect.get("fill") == "black"]
    if not ink:
        raise ValueError("AprilTag SVG has no black cells")
    for index, item in enumerate(rects):
        color = item.get("fill")
        if color not in ("white", "black"):
            continue
        x = float(item.get("x", x0)) - x0
        y = float(item.get("y", y0)) - y0
        w, h = float(item.get("width")), float(item.get("height"))
        xy = ((x + w / 2 - width / 2) / 1000, (height / 2 - y - h / 2) / 1000)
        # Keep the black ink above the white layer to avoid coplanar rendering.
        heightOffset = 0.0001 if color == "white" else 0.0003
        visual = put(link, "visual", name=f"tag_cell_{index}")
        put(visual, "pose", vector([*xy, deckHeight / 2 + heightOffset, 0, 0, 0]))
        box = put(put(visual, "geometry"), "box")
        put(box, "size", vector([w / 1000, h / 1000, 0.0002]))
        material = put(visual, "material")
        rgba = "1 1 1 1" if color == "white" else "0 0 0 1"
        put(material, "ambient", rgba)
        put(material, "diffuse", rgba)
        put(material, "emissive", rgba)


def addLandingDeck(world, config, *, directory=None):
    station = config.get("station")
    name = "aircraft_landing_deck"
    if station and station != 1:
        name += f"_P{station:02d}"
    deck = put(world, "model", name=name)
    put(deck, "static", "true")
    put(deck, "pose", vector(config["pose"]))
    link = put(deck, "link", name="deck")
    collision = put(link, "collision", name="surface")
    visual = put(link, "visual", name="surface_visual")
    for item in (collision, visual):
        geometry = put(item, "geometry")
        put(put(geometry, "box"), "size", vector(config["size_m"]))
    material = put(visual, "material")
    put(material, "ambient", "0.16 0.20 0.24 1")
    put(material, "diffuse", "0.25 0.32 0.39 1")
    if station:
        from simulation.rmuc2027_deck import addPrint
        addPrint(link, config, directory)
    elif "apriltag_svg" in config:
        addDeckTag(link, config)


def writeWorld(source, target, model, sceneConfig, *, renderer="ogre2"):
    root = ET.parse(source).getroot()
    root.set("xmlns:gz", "http://gazebosim.org")
    world = root.find("world")
    if world is None:
        raise ValueError("Expected a Gazebo world")
    if world.findtext("include/uri") == "model://rmuc2027_terrain":
        from simulation.rmuc2027_visuals import prepareTerrainVisuals
        prepareTerrainVisuals(SIM / "assets/rmuc2027/models/rmuc2027_terrain", world, target.parent)
    if renderer == "wsl-nvidia":
        render.configurePacing(world)
    if "landing_deck" in sceneConfig:
        for deck in (sceneConfig["landing_deck"], *sceneConfig.get("other_decks", ())):
            addLandingDeck(world, deck, directory=target.parent.resolve())
    put(model, "pose", vector(sceneConfig["spawn_pose"]))
    if world.findall("plugin") and world.find("plugin[@name='gz::sim::systems::Sensors']") is None:
        sensors = put(world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
        put(sensors, "render_engine", "ogre" if renderer == "wsl-nvidia" else "ogre2")
    if world.findall("plugin"):
        put(world, "plugin", filename="libOpticalFlowSystem.so", name="custom::OpticalFlowSystem")
    world.append(model)
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(target, encoding="utf-8", xml_declaration=True)
    return world.get("name")


def start(stack, args, logfile, cwd, *, env=None):
    log = stack.enter_context(logfile.open("w"))
    process = subprocess.Popen(args, cwd=cwd, env=env, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)

    def stop():
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12 if env is not None else 5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        (logfile.with_suffix(".exit")).write_text(f"{process.returncode}\n")

    stack.callback(stop)
    return process


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=Path("/home/waterc/workspace/PX4-Autopilot"))
    addAirframeOptions(parser)
    parser.add_argument("--out", type=Path, required=True, help="new run directory")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--renderer", choices=("auto", "ogre2", "wsl-nvidia"), default="auto",
                        help="auto selects WSLg NVIDIA for a running 175g rmuc2027 simulation")
    parser.add_argument("--scene", choices=("empty", "rmuc2027"), default="empty")
    parser.add_argument("--deck", choices=("v1", "single"),
                        help="RMUC2027: four A12 boards (175g default) or legacy ID 7 (340g default)")
    parser.add_argument("--ros-domain", type=int, default=193,
                        help="isolated local ROS domain used by the Gazebo/ROS bridge")
    parser.add_argument("--no-ros", action="store_true", help="skip ROS bridge and MAVROS")
    parser.add_argument("--generate-only", action="store_true", help="only write the runtime configuration")
    args = parser.parse_args()
    if args.deck and args.scene != "rmuc2027":
        parser.error("--deck requires --scene rmuc2027")
    try:
        renderer = render.selectRenderer(args, os.environ)
    except ValueError as error:
        parser.error(str(error))
    accelerated = renderer == "wsl-nvidia"
    px4 = args.px4.resolve()
    assets, modelPath, config = loadAirframe(args)
    aircraft = config["aircraft_name"]
    build = px4 / "build/px4_sitl_default"
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    curve = ThrustCurve(modelPath / "motor_thrust.yaml")
    model, params = buildModel(px4, assets, curve, config)
    deck = args.deck or ("v1" if args.airframe == "175g" else "single")
    if args.scene == "rmuc2027" and deck == "v1":
        from simulation.rmuc2027_deck import configure
        configure(config["scenes"]["rmuc2027"])
    if accelerated:
        render.configureSensors(model)
    (out / "renderer.txt").write_text(renderer + "\n")
    exportModel(out, model, config)
    sourceWorld = (SIM / "worlds/rmuc2027.sdf" if args.scene == "rmuc2027"
                   else px4 / "Tools/simulation/gz/worlds/default.sdf")
    world = writeWorld(sourceWorld, out / "world.sdf", model, config["scenes"][args.scene],
                       renderer=renderer)
    (out / "bridge.yaml").write_text(yaml.safe_dump(bridgeConfig(world, aircraft), sort_keys=False))
    saveStereoCalibration(out, config["stereo"])
    print(out, flush=True)
    (out / "px4-params.json").write_text(json.dumps(params, indent=2) + "\n")
    if args.generate_only:
        return
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    for key in tuple(os.environ):
        if key.startswith("PX4_PARAM_"):
            del os.environ[key]
    os.environ.update({
        "GZ_PARTITION": f"bb_{args.airframe}_{os.getpid()}",
        "GZ_IP": "127.0.0.1",
        "GZ_SIM_RESOURCE_PATH": ":".join(str(path) for path in (
            assets / "models", px4 / "Tools/simulation/gz/models", SIM / "assets/rmuc2027/models",
        )),
        "ROS_DOMAIN_ID": str(args.ros_domain),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "GZ_SIM_SERVER_CONFIG_PATH": str(px4 / "src/modules/simulation/gz_bridge/server.config"),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": str(build / "src/modules/simulation/gz_plugins"),
        "PX4_GZ_STANDALONE": "1",
        "PX4_GZ_WORLD": world,
        "PX4_GZ_MODEL_NAME": aircraft,
        "PX4_SYS_AUTOSTART": "4001",
        "PX4_SIM_MODEL": "gz_x500",
        "HEADLESS": "1",
        **{f"PX4_PARAM_{key}": str(value) for key, value in params.items()},
    })
    (out / "gazebo-partition.txt").write_text(os.environ["GZ_PARTITION"] + "\n")
    from gz.transport13 import Node
    node = Node()
    relay = ThrustRelay(node, curve, aircraft)
    rangeRelay = DownRangeRelay(node, config["flow_ranging_module"]["rangefinder"]["limits_m"],
                                aircraft, grid=accelerated)
    try:
        with ExitStack() as stack:
            serverArgs = ["gz", "sim", "-s", "-r"]
            gzEnv = render.gazeboEnv(os.environ, renderer)
            if not args.gui and not accelerated:
                serverArgs.append("--headless-rendering")
            server = start(stack, serverArgs + [str(out / "world.sdf")], out / "gazebo.log", out,
                           env=gzEnv)
            if args.gui:
                guiArgs = ["gz", "sim", "-g"]
                if accelerated:
                    guiArgs.extend(["--gui-config", str(SIM / "config/gazebo/foreground_gui.config")])
                gui = start(stack, guiArgs, out / "gazebo-gui.log", out, env=gzEnv)
            autopilot = start(stack, [str(build / "bin/px4"), str(build / "etc"), "-d", "-i", "0"],
                              out / "px4.log", out)
            processes = [server, autopilot]
            if not args.no_ros:
                rosEnv = ["bash", "-c", 'PATH="/usr/bin:$PATH"; source /opt/ros/jazzy/setup.bash && exec "$@"',
                          "ros-env"]
                bridge = start(stack, rosEnv + [
                    "ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args",
                    "-p", f"config_file:={out / 'bridge.yaml'}",
                ], out / "bridge.log", out)
                mavros = start(stack, rosEnv + [
                    "ros2", "run", "mavros", "mavros_node", "--ros-args",
                    "--params-file", str(WS / "src/boom_birds_bringup/config/mavros.yaml"),
                    "-p", "fcu_url:=udp://127.0.0.1:14540@127.0.0.1:14580",
                    "-p", "use_sim_time:=true",
                    "-p", "tgt_system:=1", "-p", "tgt_component:=1", "-p", 'gcs_url:=""',
                ], out / "mavros.log", out)
                processes.extend((bridge, mavros))
            while True:
                if any(process.poll() is not None for process in processes):
                    raise RuntimeError(f"A simulator or bridge process stopped. Logs: {out}")
                if args.gui and gui.poll() is not None:
                    if gui.returncode:
                        raise RuntimeError(f"Gazebo GUI stopped with {gui.returncode}. Logs: {out}")
                    break
                relay.tick()
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
