# ******************************************************************************
# @file           : px4_sitl.launch.py
# @brief          : C1 PX4 SITL (Gazebo Harmonic gz_x500) + MAVROS + bb_onboard 启动入口。
# ******************************************************************************
#
# 只用于本机仿真：默认压入独立 ROS_DOMAIN_ID=194、ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST，
# MAVLink 只允许回环 UDP；不连接真机、不改 PX4 参数、不解锁、不发送 setpoint。
# 用法（ROS 2 Jazzy 已 source，且已构建 BB_BUILD_ROS2=ON 的 bb_onboard）：
#   ros2 launch onboard/launch/px4_sitl.launch.py [gazebo_world:=...] [px4_instance:=0] ...
#   ros2 launch onboard/launch/px4_sitl.launch.py --show-args
#
# 环境授权：bb_onboard 由本 launch 显式传入 --environment sitl，经 OnboardDriver 启动预检后创建
# test-only 本地 MAVROS sink（mavros_test_only）：强制 hardware_verified=false、禁止 --allow-real-output
# 与 measured 标定，仍受全部 prestream/回读/Guard/速度/会话门约束。真实硬件授权不受影响。
# 本 launch 不传 --allow-real-output，也不通过环境变量开启 test-only；授权只来自显式 --environment。
from pathlib import Path
import sys

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

import px4_sitl_common  # noqa: E402


def generate_launch_description():
    return px4_sitl_common.generateLaunchDescription("sitl")
