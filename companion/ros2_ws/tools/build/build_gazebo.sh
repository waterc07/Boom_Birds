#!/usr/bin/env bash
# ******************************************************************************
# @file           : build_gazebo.sh
# @brief          : 构建 Gazebo 感知基准所需的 OpenVINS、感知包和运动插件。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

set -eo pipefail
root="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../../../.." && pwd)"
INSTALL_BASE="${BB_NAV_INSTALL:-${INSTALL_BASE:-${root}/.build/ros2/install}}" source "${root}/companion/ros2_ws/tools/activate_development_env.sh"
if [[ -n "${BB_OV_INSTALL:-}" ]]; then
  source "${BB_OV_INSTALL}/local_setup.bash"
fi
BB_GAZEBO_BUILD_ROOT="${BB_GAZEBO_BUILD_ROOT:-${HOME}/workspace/Boom_Birds-local/bb_build/gazebo-workspace}"
BUILD_BASE="${BB_GAZEBO_BUILD_ROOT}/build" INSTALL_BASE="${BB_GAZEBO_BUILD_ROOT}/install" \
  LOG_BASE="${BB_GAZEBO_BUILD_ROOT}/log" \
  bash "${root}/companion/ros2_ws/tools/build_all.sh" \
  --base-paths "${root}/companion/ros2_ws/src/stereo_depth" \
  "${root}/companion/ros2_ws/src/boom_birds_sensing" \
  "${root}/companion/ros2_ws/src/boom_birds_sim" \
  --packages-select stereo_depth boom_birds_sensing boom_birds_sim \
  --cmake-args -DBB_BUILD_GAZEBO_MOTION=ON
