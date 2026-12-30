# ******************************************************************************
# @file           : px4_sih.launch.py
# @brief          : C1 PX4 SIH (sihsim_quadx / autostart 10040) + MAVROS + bb_onboard 启动入口。
# ******************************************************************************
#
# 只用于本机 SIH：PX4_SIM_MODEL=sihsim_quadx、PX4_SIMULATOR=sihsim、PX4_SYS_AUTOSTART=10040，
# 默认 ROS_DOMAIN_ID=194 且 MAVLink 仅回环 UDP；不启动 Gazebo、不连接真机、不改 PX4 参数、
# 不解锁。bb_core 按 test-only 授权发布速度。
# SIH PID 传递：本 launch 用 px4_sih_wrapper.sh 启动 PX4（exec 前原子写入 $$ 到默认
# px4-*/sih.pid 或 sih_pid_file 指定路径），并把 --sih-pid-file 传给 bb_onboard；
# bb_onboard 调 evaluateStartupEnvironment 经 /proc 校验 PID/exe/PX4_SIM_* 后才创建 test-only MAVROS sink。
# 外部已运行的 SIH：传 start_px4:=false 且 sih_pid:=<pid> 或 sih_pid_file:=<path>（二者互斥）；缺失则拒绝启动。
# 环境授权：bb_onboard 显式 --environment sih（test-only 本地 MAVROS sink，hardware_verified=false，
# 禁止 --allow-real-output 与 measured，保留全部安全门）。不通过环境变量开启，不连接真机。
# 用法：
#   ros2 launch onboard/launch/px4_sih.launch.py [px4_instance:=0] [fcu_url:=...] ...
#   ros2 launch onboard/launch/px4_sih.launch.py --show-args
from pathlib import Path
import sys

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

import px4_sitl_common  # noqa: E402


def generate_launch_description():
    return px4_sitl_common.generateLaunchDescription("sih")
