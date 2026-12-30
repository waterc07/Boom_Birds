#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Gazebo 传感器基准启动：Gazebo + ros_gz_bridge + 固定 bridge.yaml。

仅用于仿真/离线评测，不连接硬件、不启动 PX4/MAVROS/bb_onboard。世界必须是包含相机/IMU
传感器的生成世界（旧 gazebo_fixture.prepare 的 sensor_world.sdf 或其等价物）；
迁移的 rmuc2027.sdf 仅含场地地形，不满足传感器基准条件，本入口会拒绝启动并说明原因。
"""

import os
import re
import shutil
import sys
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

ONBOARD_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = ONBOARD_DIR.parent
DEFAULT_BRIDGE = ONBOARD_DIR / "launch" / "gazebo_bridge.yaml"
DEFAULT_GUI_CONFIG = ONBOARD_DIR / "launch" / "gazebo_foreground_gui.config"


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _bool(value, name):
    text = value.strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off"):
        return False
    raise RuntimeError(f"{name} must be a boolean (true/false), got '{value}'")


def _default_resource_paths():
    """按旧脚本语义组合模型搜索路径；只加入实际存在的目录，避免虚假引用。"""
    candidates = [
        REPO_ROOT / "companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models",
        Path("/home/waterc/workspace/PX4-Autopilot/Tools/simulation/gz/models"),
    ]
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


def _resolve_gz():
    """ROS vendor 的 gz wrapper 需要 GZ_CONFIG_PATH；优先系统 gz，缺失时明确失败。"""
    for candidate in ("/usr/bin/gz", shutil.which("gz")):
        if candidate and Path(candidate).is_file():
            return candidate
    raise RuntimeError("未找到 Gazebo CLI（gz）；本机需要 Gazebo Harmonic，不能继续启动。")


def _setup(context, *args, **kwargs):
    world_text = _arg(context, "world").strip()
    if not world_text:
        raise RuntimeError(
            "必须给出 world:=<sensor_world.sdf>（或设置 BB_GAZEBO_SENSOR_WORLD）。"
            "迁移的 RMUC2027 场地世界只有地形，没有相机/IMU；旧 gazebo_fixture.prepare 生成的传感器世界未随本轮复制。"
        )
    world = Path(world_text).expanduser().resolve()
    if not world.is_file():
        raise RuntimeError(f"world 文件不存在：{world}")
    world_xml = world.read_text(encoding="utf-8", errors="replace")
    if not re.search(r"<sensor[^>]*type=['\"]camera['\"]", world_xml):
        raise RuntimeError(
            f"world 中没有相机传感器：{world}。传感器基准需要含 camera/IMU 的世界；"
            "请提供旧 gazebo_fixture.prepare 生成的世界或等价资源，而不是仅地形世界。"
        )
    bridge = Path(_arg(context, "bridge_config")).expanduser().resolve()
    if not bridge.is_file():
        raise RuntimeError(f"bridge_config 不存在：{bridge}")
    if bridge == DEFAULT_BRIDGE.resolve():
        for topic in ("/gz/bb/left/image", "/gz/bb/imu", "/gz/bb/truth"):
            if topic not in world_xml:
                raise RuntimeError(
                    f"world 与默认 sensor-rig bridge 不匹配：缺少 Gazebo 话题 {topic}（{world}）。"
                    "请使用旧 gazebo_fixture.prepare 生成的 sensor_world.sdf，或显式传入匹配的 bridge_config。"
                )
    gui = _bool(_arg(context, "gui"), "gui")
    headless = _bool(_arg(context, "headless_rendering"), "headless_rendering")
    gui_config = Path(_arg(context, "gui_config")).expanduser().resolve()
    if gui and not gui_config.is_file():
        raise RuntimeError(f"gui=true 需要存在的 gui_config：{gui_config}")
    gz = _resolve_gz()
    resources = _arg(context, "resource_paths").strip() or _default_resource_paths()
    gz_config_path = _arg(context, "gz_config_path").strip() or "/usr/share/gz"
    domain_id = _arg(context, "ros_domain_id").strip() or "193"
    partition = _arg(context, "gz_partition").strip() or f"bb_sensor_{os.getpid()}"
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
    actions = [
        LogInfo(msg=f"[gazebo-sensor-bench] world={world} bridge={bridge} partition={partition} ros_domain={domain_id}"),
    ]
    server = gazeboServer(context, gz, world, headless, overrides)
    actions.append(server)
    actions.append(
        ExecuteProcess(
            cmd=[
                "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
                "--ros-args",
                "-p",
                f"config_file:={bridge}",
            ],
            name="ros_gz_bridge",
            output="screen",
            additional_env=overrides,
        )
    )
    if gui:
        actions.append(
            ExecuteProcess(
                cmd=[gz, "sim", "-g", "--gui-config", str(gui_config)],
                name="gazebo_gui",
                output="screen",
                additional_env=overrides,
            )
        )
    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=server,
                on_exit=[
                    LogInfo(msg="[gazebo-sensor-bench] Gazebo server 退出，关闭本组进程。"),
                    EmitEvent(event=Shutdown(reason="gazebo server exited")),
                ],
            )
        )
    )
    actions.append(LogInfo(msg="[gazebo-sensor-bench] 真值话题仅用于录制/离线评价；不向业务节点发布。"))
    if _bool(_arg(context, "preflight_only"), "preflight_only"):
        return [LogInfo(msg=f"[gazebo-sensor-bench] preflight OK（未启动进程）：world={world} bridge={bridge} gui={gui}")]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=os.environ.get("BB_GAZEBO_SENSOR_WORLD", ""),
            description="含相机/IMU 的 sensor_world.sdf（旧 gazebo_fixture.prepare 生成或等价物）",
        ),
        DeclareLaunchArgument("bridge_config", default_value=str(DEFAULT_BRIDGE), description="ros_gz_bridge bridge.yaml"),
        DeclareLaunchArgument("gui", default_value="false", description="是否额外启动 Gazebo GUI"),
        boostThreadArgument(),
        DeclareLaunchArgument("headless_rendering", default_value="true", description="服务端使用 --headless-rendering"),
        DeclareLaunchArgument("gui_config", default_value=str(DEFAULT_GUI_CONFIG), description="Gazebo GUI 配置"),
        DeclareLaunchArgument("resource_paths", default_value="", description="GZ_SIM_RESOURCE_PATH/SDF_PATH（冒号分隔；空则自动组合）"),
        DeclareLaunchArgument("gz_config_path", default_value="/usr/share/gz", description="GZ_CONFIG_PATH"),
        DeclareLaunchArgument("gz_partition", default_value="", description="独占 Gazebo partition；空则按 PID 生成"),
        DeclareLaunchArgument("gz_ip", default_value="127.0.0.1", description="Gazebo 绑定地址"),
        DeclareLaunchArgument("ros_domain_id", default_value=os.environ.get("ROS_DOMAIN_ID", "193"), description="ROS domain id"),
        DeclareLaunchArgument("preflight_only", default_value="false", description="仅校验参数/资产并打印摘要，不启动 Gazebo"),
        OpaqueFunction(function=_setup),
    ])
