# ******************************************************************************
# @file           : onboard_ros.launch.py
# @brief          : 启动 onboard 栈：bb_onboard（内部监督 bb_core onboard + bb_vision）。
# ******************************************************************************
"""Boom Birds onboard ROS 2 启动入口（E1）。

薄封装：以参数组装并执行同目录/PATH 中的 `bb_onboard`；bb_onboard 负责启动
`bb_core --mode onboard` 与 `bb_vision`（无 shell，SIGINT/SIGTERM 转发）。
本 launch 不直接连接 MAVROS/PX4、不解锁、不切换模式；真实输出仍由
ApplicationConfig + --allow-real-output 双重门槛控制，默认 dry_run 且不授权真实输出。
独立的 PX4 SITL/SIH、Gazebo 与 MAVROS 启动由 C1/C2 维护的 px4_*/gazebo_* launch 负责；
本文件不与其重名，也不自动包含它们。
"""
from pathlib import Path
import os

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

# 源码树：onboard/launch/../config/runtime/onboard.yaml；
# 若未来 CMake 安装 launch 到 share/boom_birds_onboard/launch，同一相对路径也成立。
ONBOARD_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = str(ONBOARD_ROOT / "config" / "runtime" / "onboard.yaml")


def _boolean(name, raw):
    value = raw.strip().lower()
    if value not in ("true", "false"):
        raise ValueError(name + " must be 'true' or 'false' (got '" + raw + "')")
    return value == "true"


def _launch(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    config = get("config").strip()
    mission = get("mission").strip()
    output_dir = get("output_dir").strip()
    executable = get("executable").strip()
    allow_real_output = _boolean("allow_real_output", get("allow_real_output"))
    exit_after_session = _boolean("exit_after_session", get("exit_after_session"))
    if not config:
        raise ValueError("config must not be empty")
    if not executable:
        raise ValueError("executable must not be empty")

    command = [executable, "--config", config]
    if mission:
        command += ["--mission", mission]
    if output_dir:
        command += ["--output-dir", output_dir]
    if allow_real_output:
        command += ["--allow-real-output"]
    if exit_after_session:
        command += ["--exit-after-session"]

    process = ExecuteProcess(cmd=command, output="screen", name="bb_onboard")
    return [
        LogInfo(
            msg=[
                "[onboard_ros] executable=",
                executable,
                " config=",
                config,
                " mission=",
                mission or "<config mission_file>",
                " output_dir=",
                output_dir or "<config logging.directory>",
                " allow_real_output=",
                "true" if allow_real_output else "false",
                " (dry_run requires config authorization=dry_run; real output requires "
                "real_hardware + hardware_verified + measured calibration)",
            ]
        ),
        process,
        # bb_onboard 是监督器：它退出即整个 onboard 栈结束，launch 随之退出（不重启子进程）。
        RegisterEventHandler(
            OnProcessExit(
                target_action=process,
                on_exit=[EmitEvent(event=Shutdown(reason="bb_onboard exited"))],
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=DEFAULT_CONFIG,
                description="Application config YAML (mode=onboard); default onboard/config/runtime/onboard.yaml",
            ),
            DeclareLaunchArgument(
                "mission",
                default_value="",
                description="Optional mission/task-pack YAML overriding config mission_file (CWD-relative or absolute)",
            ),
            DeclareLaunchArgument(
                "output_dir",
                default_value="",
                description="Optional output dir; logs go to <dir>/logs; passed to bb_vision as well",
            ),
            DeclareLaunchArgument(
                "executable",
                default_value=os.environ.get("BB_ONBOARD_EXE", "bb_onboard"),
                description="bb_onboard executable: absolute path, or name resolved via PATH/install bin",
            ),
            DeclareLaunchArgument(
                "allow_real_output",
                default_value="false",
                description="Explicit real-hardware authorization; still requires config real_hardware + "
                "hardware_verified + measured calibration + BB_BUILD_ROS2 build; default false",
            ),
            DeclareLaunchArgument(
                "exit_after_session",
                default_value="false",
                description="Exit after the flight session reaches a terminal state (onboard only; default false)",
            ),
            OpaqueFunction(function=_launch),
        ]
    )
