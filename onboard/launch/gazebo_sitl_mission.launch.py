#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Gazebo + PX4 SITL + MAVROS + bb_onboard 的组合启动入口（仅仿真/离线）。

本文件只负责进程编排、环境变量、桥接与前置条件校验，不生成机体/世界，也不修改 PX4 参数。
默认拒绝没有机体模型的 world（迁移的 rmuc2027.sdf 仅含地形）；完整任务还需要迁移的机体世界、
对应 PX4 参数以及外部 VIO/TMF 发布端。详细前置条件与已知缺口见 onboard/simulation/gazebo/README.md。
"""

import os
import re
import shutil
import sys
import tempfile
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

launchDir = str(Path(__file__).resolve().parent)
if launchDir not in sys.path:
    sys.path.insert(0, launchDir)

from gazebo_server import boostThreadArgument, gazeboServer  # noqa: E402
from px4_sitl_common import _resolveFcuUrl  # noqa: E402

ONBOARD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = ONBOARD_DIR.parent
DEFAULT_WORLD = ONBOARD_DIR / "simulation/gazebo/worlds/rmuc2027.sdf"
DEFAULT_BRIDGE_TEMPLATE = ONBOARD_DIR / "launch/gazebo_airframe_bridge.yaml.in"
DEFAULT_ONBOARD_CONFIG = ONBOARD_DIR / "config/runtime/onboard.yaml"
DEFAULT_GUI_CONFIG = ONBOARD_DIR / "launch/gazebo_foreground_gui.config"


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _bool(value, name):
    text = value.strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off"):
        return False
    raise RuntimeError(f"{name} must be a boolean (true/false), got '{value}'")


def _default_onboard_binary():
    env_value = os.environ.get("BB_ONBOARD_BINARY", "").strip()
    if env_value:
        return env_value
    if ONBOARD_DIR.name == "boom_birds_onboard" and ONBOARD_DIR.parent.name == "share":
        return str(ONBOARD_DIR.parent.parent / "bin" / "bb_onboard")
    candidates = [
        ONBOARD_DIR / "build" / "bb_onboard",
        REPO_ROOT.parent / "Boom_Birds-local/refactor-20261229-01/build-ros/bb_onboard",
        REPO_ROOT.parent / "Boom_Birds-local/refactor-20261229-01/build/bb_onboard",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)
    return str(candidates[0])


def _resolve_gz():
    for candidate in ("/usr/bin/gz", shutil.which("gz")):
        if candidate and Path(candidate).is_file():
            return candidate
    raise RuntimeError("未找到 Gazebo CLI（gz）；需要 Gazebo Harmonic，不能启动仿真。")


def _resolve_tool(primary, fallback):
    for candidate in (primary, fallback):
        if candidate and Path(candidate).is_file():
            return str(candidate)
    raise RuntimeError(f"未找到必需可执行文件：{primary}")


def _default_resource_paths():
    candidates = [
        REPO_ROOT / "companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models",
        Path("/home/waterc/workspace/PX4-Autopilot/Tools/simulation/gz/models"),
    ]
    for variable in ("BB_GAZEBO_175G_ASSETS", "BB_GAZEBO_340G_ASSETS"):
        path = os.environ.get(variable, "").strip()
        if path:
            candidates.append(Path(path) / "models")
    for variable in ("GZ_SIM_RESOURCE_PATH", "SDF_PATH"):
        for entry in os.environ.get(variable, "").split(":"):
            if entry:
                candidates.append(Path(entry))
    seen = []
    for candidate in candidates:
        resolved = str(candidate)
        if candidate.is_dir() and resolved not in seen:
            seen.append(resolved)
    return ":".join(seen)


def _world_name(xml_text, world_path):
    match = re.search(r"<world\s+name=['\"]([^'\"]+)['\"]", xml_text)
    if not match:
        raise RuntimeError(f"cannot infer world name from {world_path}; pass world_name:=...")
    return match.group(1)


def _validate_airframe_world(xml_text, aircraft, world_path):
    pattern = r"<model\s+name=['\"]" + re.escape(aircraft) + r"['\"]"
    if not re.search(pattern, xml_text):
        raise RuntimeError(
            f"world 中未找到机体模型 '{aircraft}'：{world_path}。本入口需要含机体与传感器的生成世界"
            "（旧 run_aircraft_motor_sitl.py / prepare_task1_gazebo.py 的 world.sdf）；迁移的 rmuc2027.sdf 仅含地形。"
            "本轮未迁移机体生成与 PX4 参数覆盖，故拒绝用仅地形世界启动 PX4/MAVROS/bb_onboard。"
        )


def _shutdown_handler(process, label):
    return RegisterEventHandler(
        OnProcessExit(
            target_action=process,
            on_exit=[
                LogInfo(msg=f"[gazebo-sitl] {label} 退出，关闭本组进程。"),
                EmitEvent(event=Shutdown(reason=f"{label} exited")),
            ],
        )
    )


def _setup(context, *args, **kwargs):
    world_text = _arg(context, "world").strip()
    if not world_text:
        raise RuntimeError(
            "必须给出 world:=<含机体/相机的 world.sdf>（或 BB_GAZEBO_WORLD）。"
            f"默认的 {DEFAULT_WORLD} 仅含 RMUC2027 地形，没有机体模型与传感器；"
            "旧机体世界生成工具尚未迁入 onboard/simulation/gazebo（BLOCKED），不能假装可直接全链运行。"
        )
    world = Path(world_text).expanduser().resolve()
    if not world.is_file():
        raise RuntimeError(f"world 文件不存在：{world}")
    xml_text = world.read_text(encoding="utf-8", errors="replace")
    inferred_world_name = _world_name(xml_text, world)
    requested_world_name = _arg(context, "world_name").strip()
    world_name = requested_world_name or inferred_world_name
    if requested_world_name and requested_world_name != inferred_world_name:
        raise RuntimeError(f"world_name='{requested_world_name}' 与 SDF 内世界名 '{inferred_world_name}' 不一致")
    aircraft = _arg(context, "aircraft").strip()
    if not aircraft:
        raise RuntimeError("aircraft 不能为空（例如 aircraft_175g / aircraft_340g）")
    _validate_airframe_world(xml_text, aircraft, world)

    gui = _bool(_arg(context, "gui"), "gui")
    headless = _bool(_arg(context, "headless_rendering"), "headless_rendering")
    launch_px4 = _bool(_arg(context, "launch_px4"), "launch_px4")
    launch_mavros = _bool(_arg(context, "launch_mavros"), "launch_mavros")
    launch_onboard = _bool(_arg(context, "launch_onboard"), "launch_onboard")
    gz = _resolve_gz()
    output_dir = Path(_arg(context, "output_dir")).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    gui_config = Path(_arg(context, "gui_config")).expanduser().resolve()
    if gui and not gui_config.is_file():
        raise RuntimeError(f"gui=true 需要存在的 gui_config：{gui_config}")

    # 桥接：显式 bridge_config 优先；否则按机体模板渲染到本轮输出目录（不修改源码模板）。
    explicit_bridge = _arg(context, "bridge_config").strip()
    if explicit_bridge:
        bridge_path = Path(explicit_bridge).expanduser().resolve()
        if not bridge_path.is_file():
            raise RuntimeError(f"bridge_config 不存在：{bridge_path}")
    else:
        template = Path(_arg(context, "bridge_template")).expanduser().resolve()
        if not template.is_file():
            raise RuntimeError(f"bridge_template 不存在：{template}")
        for topic in (f"/{aircraft}/left/image", f"/{aircraft}/downward/image"):
            if topic not in xml_text:
                raise RuntimeError(
                    f"world 与机体桥接模板不匹配：缺少传感器话题 {topic}（{world}）。"
                    "请使用含相机/IMU 的生成世界，或显式传入匹配的 bridge_config。"
                )
        rendered = template.read_text(encoding="utf-8").replace("@WORLD@", world_name).replace("@AIRCRAFT@", aircraft)
        bridge_path = output_dir / "bridge.yaml"
        if f"/{aircraft}/down_range_grid" in xml_text and f"/{aircraft}/down_range_grid" not in rendered:
            # ROS LaserScan 只保留水平扫描线，不能当作完整的二维阵列或单点 Range。
            rendered += (
                f"\n- gz_topic_name: /{aircraft}/down_range_grid\n"
                "  ros_topic_name: /boom_birds/sim/down_range_grid\n"
                "  ros_type_name: sensor_msgs/msg/LaserScan\n"
                "  gz_type_name: gz.msgs.LaserScan\n"
                "  direction: GZ_TO_ROS\n"
                "  qos_profile: SENSOR_DATA\n"
            )
        if f"/{aircraft}/tmf_axial" in xml_text:
            rendered += (
                f"\n- gz_topic_name: /{aircraft}/tmf_axial\n"
                "  ros_topic_name: /boom_birds/sim/tmf_axial\n"
                "  ros_type_name: sensor_msgs/msg/Image\n"
                "  gz_type_name: gz.msgs.Image\n"
                "  direction: GZ_TO_ROS\n"
                "  qos_profile: SENSOR_DATA\n"
            )
        bridge_path.write_text(rendered, encoding="utf-8")
    bridge_binary = _resolve_tool("/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge", shutil.which("parameter_bridge"))
    mavros_binary = None
    if launch_mavros:
        mavros_binary = _resolve_tool("/opt/ros/jazzy/lib/mavros/mavros_node", shutil.which("mavros_node"))
    onboard_binary = None
    onboard_config = Path(_arg(context, "onboard_config")).expanduser().resolve()
    if launch_onboard:
        onboard_binary = Path(_arg(context, "onboard_binary")).expanduser().resolve()
        if not onboard_binary.is_file():
            raise RuntimeError(
                f"bb_onboard 可执行文件不存在：{onboard_binary}。请先用带 ROS 2 的构建生成 bb_onboard，"
                "并通过 onboard_binary:=... 或 BB_ONBOARD_BINARY 指定；仅编译无 ROS 的 Debug 构建无法运行本入口。"
            )
        if not onboard_config.is_file():
            raise RuntimeError(f"onboard_config 不存在：{onboard_config}")
        if not os.access(onboard_binary, os.X_OK):
            raise RuntimeError(f"bb_onboard 不可执行：{onboard_binary}")

    resources = _arg(context, "resource_paths").strip() or _default_resource_paths()
    gz_config_path = _arg(context, "gz_config_path").strip() or "/usr/share/gz"
    domain_id = _arg(context, "ros_domain_id").strip() or "193"
    partition = _arg(context, "gz_partition").strip() or f"bb_mission_{os.getpid()}"
    overrides = {
        "GZ_CONFIG_PATH": gz_config_path,
        "GZ_SIM_RESOURCE_PATH": resources,
        "SDF_PATH": resources,
        "GZ_PARTITION": partition,
        "GZ_IP": _arg(context, "gz_ip").strip() or "127.0.0.1",
        "ROS_DOMAIN_ID": domain_id,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "OPENBLAS_NUM_THREADS": "1",
    }

    px4_cwd = None
    px4_env = {}
    if launch_px4:
        px4_dir = Path(_arg(context, "px4_dir")).expanduser().resolve()
        px4_build = px4_dir / "build/px4_sitl_default"
        px4_binary = px4_build / "bin/px4"
        px4_etc = px4_build / "etc"
        px4_plugins = px4_build / "src/modules/simulation/gz_plugins"
        px4_server_config = px4_dir / "src/modules/simulation/gz_bridge/server.config"
        for label, path in (("PX4 binary", px4_binary), ("PX4 etc", px4_etc)):
            if not path.exists():
                raise RuntimeError(f"{label} 不存在：{path}（px4_dir={px4_dir}）")
        if not px4_plugins.is_dir():
            raise RuntimeError(f"PX4 Gazebo 插件目录不存在：{px4_plugins}；请先完成 PX4 SITL 构建。")
        existing_plugins = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").strip()
        plugin_path = str(px4_plugins) + (":" + existing_plugins if existing_plugins else "")
        overrides["GZ_SIM_SYSTEM_PLUGIN_PATH"] = plugin_path
        if px4_server_config.is_file():
            overrides["GZ_SIM_SERVER_CONFIG_PATH"] = str(px4_server_config)
        px4_env = {
            **overrides,
            "HEADLESS": "1",
            "PX4_ROS2_MIDDLEWARE": "none",
            "PX4_SIM_MODEL": _arg(context, "px4_model").strip() or "gz_x500",
            "PX4_SYS_AUTOSTART": _arg(context, "px4_sys_autostart").strip() or "4001",
            "PX4_SIM_SPEED_FACTOR": _arg(context, "px4_speed_factor").strip() or "1",
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_WORLD": world_name,
            "PX4_GZ_MODEL_NAME": aircraft,
        }
        if not _bool(_arg(context, "preflight_only"), "preflight_only"):
            px4_cwd = tempfile.mkdtemp(prefix="px4-", dir=output_dir)
    else:
        px4_binary = None

    mavros_params = _arg(context, "mavros_params").strip()
    if mavros_params:
        mavros_params_path = Path(mavros_params).expanduser().resolve()
        if not mavros_params_path.is_file():
            raise RuntimeError(f"mavros_params 不存在：{mavros_params_path}")
    else:
        mavros_params_path = None

    actions = [
        LogInfo(
            msg=(
                f"[gazebo-sitl] world={world} world_name={world_name} aircraft={aircraft} "
                f"bridge={bridge_path} partition={partition} ros_domain={domain_id} output={output_dir}"
            )
        ),
        LogInfo(
            msg=(
                "[gazebo-sitl] bb_onboard 只使用 /clock 与 dry_run，外部节点提供 VIO 与 TMF。"
            )
        ),
    ]

    server = gazeboServer(context, gz, world, headless, overrides)
    actions.append(server)
    actions.append(_shutdown_handler(server, "Gazebo server"))
    if gui:
        gui_process = ExecuteProcess(
            cmd=[gz, "sim", "-g", "--gui-config", str(gui_config)],
            name="gazebo_gui",
            output="screen",
            additional_env=overrides,
        )
        actions.append(gui_process)
    actions.append(
        ExecuteProcess(
            cmd=[bridge_binary, "--ros-args", "-p", f"config_file:={bridge_path}"],
            name="ros_gz_bridge",
            output="screen",
            additional_env=overrides,
        )
    )
    if launch_px4:
        px4_process = ExecuteProcess(
            cmd=[str(px4_binary), "-d", str(px4_etc)],
            name="px4_sitl",
            cwd=str(px4_cwd),
            output="screen",
            additional_env=px4_env,
        )
        actions.append(px4_process)
        actions.append(_shutdown_handler(px4_process, "PX4 SITL"))
    if launch_mavros:
        mavros_cmd = [
            str(mavros_binary),
            "--ros-args",
            "-p",
            f"fcu_url:={_resolveFcuUrl(0, _arg(context, 'mavros_fcu_url'))}",
            "-p",
            "use_sim_time:=true",
            "-p",
            f"tgt_system:={_arg(context, 'mavros_target_system')}",
            "-p",
            "tgt_component:=1",
        ]
        allowlist = _arg(context, "mavros_plugin_allowlist").strip()
        if allowlist:
            mavros_cmd.extend(["-p", f"plugin_allowlist:={allowlist}"])
        if mavros_params_path is not None:
            mavros_cmd[2:2] = ["--params-file", str(mavros_params_path)]
        actions.append(
            ExecuteProcess(
                cmd=mavros_cmd,
                name="mavros",
                output="screen",
                additional_env=overrides,
            )
        )
    if launch_onboard:
        onboard_process = ExecuteProcess(
            cmd=[str(onboard_binary), "--gazebo-clock", "--config", str(onboard_config), "--output-dir", str(output_dir)],
            name="bb_onboard",
            output="screen",
            additional_env=overrides,
        )
        actions.append(onboard_process)
        actions.append(_shutdown_handler(onboard_process, "bb_onboard"))
    if _bool(_arg(context, "preflight_only"), "preflight_only"):
        return [LogInfo(
            msg=(
                f"[gazebo-sitl] preflight OK（未启动进程）：world={world} world_name={world_name} "
                f"aircraft={aircraft} bridge={bridge_path} px4={launch_px4} mavros={launch_mavros} "
                f"onboard={launch_onboard} output={output_dir}"
            )
        )]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=os.environ.get("BB_GAZEBO_WORLD", ""),
            description="含机体/相机/IMU 的 world.sdf；空则明确拒绝（迁移的 rmuc2027.sdf 无机体）",
        ),
        DeclareLaunchArgument("aircraft", default_value="aircraft_175g", description="world 内机体模型名"),
        DeclareLaunchArgument("world_name", default_value="", description="world 名；空则从 SDF 推断，必须与 SDF 一致"),
        DeclareLaunchArgument("px4_dir", default_value=os.environ.get("BOOM_BIRDS_PX4_DIR", "/home/waterc/workspace/PX4-Autopilot"), description="PX4-Autopilot 根目录"),
        DeclareLaunchArgument("px4_model", default_value="gz_x500", description="PX4_SIM_MODEL"),
        DeclareLaunchArgument("px4_sys_autostart", default_value="4001", description="PX4_SYS_AUTOSTART"),
        DeclareLaunchArgument("px4_speed_factor", default_value="1", description="PX4_SIM_SPEED_FACTOR（仅仿真）"),
        DeclareLaunchArgument("mavros_fcu_url", default_value="udp://127.0.0.1:14540@127.0.0.1:14580", description="MAVROS fcu_url"),
        DeclareLaunchArgument("mavros_target_system", default_value="1", description="MAVROS tgt_system"),
        DeclareLaunchArgument("mavros_plugin_allowlist", default_value="[sys_status,sys_time,command,imu,local_position,setpoint_raw]", description="MAVROS plugin_allowlist"),
        DeclareLaunchArgument("mavros_params", default_value="", description="可选 MAVROS 参数 YAML"),
        DeclareLaunchArgument("bridge_config", default_value="", description="显式 bridge.yaml；空则渲染 bridge_template"),
        DeclareLaunchArgument("bridge_template", default_value=str(DEFAULT_BRIDGE_TEMPLATE), description="机体桥接模板（@WORLD@/@AIRCRAFT@）"),
        DeclareLaunchArgument("onboard_config", default_value=str(DEFAULT_ONBOARD_CONFIG), description="bb_onboard --config YAML"),
        DeclareLaunchArgument("onboard_binary", default_value=_default_onboard_binary(), description="ROS 2 构建的 bb_onboard 可执行文件"),
        DeclareLaunchArgument("output_dir", default_value=os.environ.get("BB_GAZEBO_OUTPUT_DIR", f"/tmp/boom_birds_gazebo_run_{os.getpid()}"), description="本轮输出/渲染 bridge 目录"),
        DeclareLaunchArgument("gui", default_value="false", description="是否额外启动 Gazebo GUI"),
        boostThreadArgument(),
        DeclareLaunchArgument("headless_rendering", default_value="true", description="服务端使用 --headless-rendering"),
        DeclareLaunchArgument("gui_config", default_value=str(DEFAULT_GUI_CONFIG), description="Gazebo GUI 配置"),
        DeclareLaunchArgument("launch_px4", default_value="true", description="启动 PX4 SITL"),
        DeclareLaunchArgument("launch_mavros", default_value="true", description="启动 MAVROS"),
        DeclareLaunchArgument("launch_onboard", default_value="true", description="启动 bb_onboard"),
        DeclareLaunchArgument("resource_paths", default_value="", description="GZ_SIM_RESOURCE_PATH/SDF_PATH（冒号分隔；空则自动组合）"),
        DeclareLaunchArgument("gz_config_path", default_value="/usr/share/gz", description="GZ_CONFIG_PATH"),
        DeclareLaunchArgument("gz_partition", default_value="", description="独占 Gazebo partition；空则按 PID 生成"),
        DeclareLaunchArgument("gz_ip", default_value="127.0.0.1", description="Gazebo 绑定地址"),
        DeclareLaunchArgument("ros_domain_id", default_value=os.environ.get("ROS_DOMAIN_ID", "193"), description="ROS domain id"),
        DeclareLaunchArgument("preflight_only", default_value="false", description="仅校验参数/资产并打印摘要，不启动任何进程"),
        OpaqueFunction(function=_setup),
    ])
