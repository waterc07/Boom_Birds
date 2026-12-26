#!/usr/bin/env bash
# ******************************************************************************
# @file           : run_px4_sitl_forest_goal_visible.sh
# @brief          : 在本机森林仿真进入 Offboard 后启动目标规划。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

# 森林场景的目标规划在 SIH 进入 OFFBOARD 后启动。
set -euo pipefail
BB_PROJECT_ROOT="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../../../.." && pwd)"
cd "$BB_PROJECT_ROOT"
if [ "$#" -eq 0 ]; then
  set -- goal_x:=4.0 goal_y:=-3.0 goal_z:=1.5
fi
exec bash companion/ros2_ws/tools/run_px4_sitl_mockamap_goal_visible.sh "$@"
