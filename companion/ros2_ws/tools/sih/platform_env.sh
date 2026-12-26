#!/usr/bin/env bash
# ******************************************************************************
# @file           : platform_env.sh
# @brief          : 为平台降落工具加载 ROS 2、OpenVINS 和项目包，并选用本机 ROS 域。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

BB_PLATFORM_WS="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.." && pwd)"
BB_PLATFORM_PREFIX="${BB_PLATFORM_PREFIX:-${INSTALL_BASE:-${BB_PLATFORM_WS%/companion/ros2_ws}/.build/ros2/install}}"
INSTALL_BASE="$BB_PLATFORM_PREFIX" source "${BB_PLATFORM_WS}/tools/activate_development_env.sh" || return 1
BB_PLATFORM_OV_PREFIX="${OV_INSTALL:-${BB_PLATFORM_PREFIX}}"
if [[ "${BB_PLATFORM_OV_PREFIX}" != "${BB_PLATFORM_PREFIX}" ]]; then
  source "${BB_PLATFORM_OV_PREFIX}/local_setup.bash" || return 1
fi
BB_PLATFORM_SOURCE="${BB_PLATFORM_WS}/src"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-197}"
