#!/usr/bin/env bash
# ******************************************************************************
# @file           : platform_env.sh
# @brief          : 为平台降落工具加载 ROS 2、OpenVINS 和项目包，并选用本机 ROS 域。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

BB_PLATFORM_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${BB_PLATFORM_WS}/tools/activate_python_env.sh"
BB_PLATFORM_PREFIX="${BB_PLATFORM_PREFIX:-${BB_PLATFORM_WS%/companion/ros2_ws}/.build/ros2/install}"
if [[ -f "${BB_PLATFORM_PREFIX}/setup.bash" ]]; then
  source "${BB_PLATFORM_PREFIX}/setup.bash"
fi
BB_PLATFORM_OV_PREFIX="${OV_INSTALL:-${BB_PLATFORM_WS%/companion/ros2_ws}/.build/ros2/install}"
if [[ "${BB_PLATFORM_OV_PREFIX}" != "${BB_PLATFORM_PREFIX}" && -f "${BB_PLATFORM_OV_PREFIX}/local_setup.bash" ]]; then
  source "${BB_PLATFORM_OV_PREFIX}/local_setup.bash"
fi
BB_PLATFORM_SOURCE="${BB_PLATFORM_WS}/src"
export PYTHONPATH="${BB_PLATFORM_WS}:${BB_PLATFORM_SOURCE}/boom_birds_control:${BB_PLATFORM_SOURCE}/boom_birds_sensing:${BB_PLATFORM_SOURCE}/boom_birds_bringup:${BB_PLATFORM_SOURCE}/boom_birds_nav:${BB_PLATFORM_SOURCE}/boom_birds_sim:${PYTHONPATH:-}"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-197}"
