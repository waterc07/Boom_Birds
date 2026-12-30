"""Server-only settings shared by the two ROS 2 sensor launches."""
from ctypes.util import find_library
import os

from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def boostThreadArgument():
    return DeclareLaunchArgument("keep_boost_thread", default_value="false",
                                 description="Keep Boost.Thread loaded in gz sim until process exit")


def gazeboServer(context, gz, world, headless, overrides):
    command = [gz, "sim", "-s", "-r"]
    if headless:
        command.append("--headless-rendering")
    command.append(str(world))
    env = dict(overrides)
    keepBoost = LaunchConfiguration("keep_boost_thread").perform(context).lower()
    if keepBoost not in ("true", "false"):
        raise RuntimeError("keep_boost_thread must be true or false")
    if keepBoost == "true":
        # 在本机 Harmonic 卸载插件后，渲染线程退出时仍需访问 Boost.Thread。
        library = find_library("boost_thread")
        if not library:
            raise RuntimeError("keep_boost_thread requires the system Boost.Thread library")
        env["LD_PRELOAD"] = ":".join(filter(None, (library, os.environ.get("LD_PRELOAD"))))
    return ExecuteProcess(cmd=command, name="gazebo_server", output="screen", additional_env=env)
