#!/usr/bin/env bash
# ******************************************************************************
# @file           : run_gazebo.sh
# @brief          : 加载独立仿真环境并分发 Gazebo 采集、回放和评估子命令。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

set -eo pipefail
root="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../../../.." && pwd)"
INSTALL_BASE="${BB_NAV_INSTALL:-${INSTALL_BASE:-${root}/.build/ros2/install}}" source "${root}/companion/ros2_ws/tools/activate_development_env.sh"
if [[ -n "${BB_OV_INSTALL:-}" ]]; then
  source "${BB_OV_INSTALL}/local_setup.bash"
fi
source "${BB_GAZEBO_BUILD_ROOT:-${HOME}/workspace/Boom_Birds-local/bb_build/gazebo-workspace}/install/local_setup.bash"
# 仅显式调试时从源码覆盖已安装的 Python 包。
if [[ "${BB_GAZEBO_SOURCE_OVERLAY:-0}" == 1 ]]; then
export PYTHONPATH="${root}/companion/ros2_ws/src/boom_birds_sim:${root}/companion/ros2_ws/src/boom_birds_control:${root}/companion/ros2_ws/src/boom_birds_sensing:${root}/companion/ros2_ws/src/stereo_depth:${PYTHONPATH:-}"
fi
if [[ -n "${BB_GAZEBO_MIDDLEWARE_ENV:-}" ]]; then
  source "${BB_GAZEBO_MIDDLEWARE_ENV}"
fi
export OPENBLAS_NUM_THREADS=1
case "${1:-}" in
  session)
    shift
    exec python3 -m boom_birds_sim.gazebo_session "$@";;
  baseline|capture)
    exec python3 -m boom_birds_sim.gazebo_run "$@";;
  replay)
    shift
    exec python3 -m boom_birds_sim.gazebo_replay "$@";;
  matrix)
    shift
    exec python3 -m boom_birds_sim.gazebo_matrix "$@";;
  evaluate)
    shift
    exec python3 -m boom_birds_sim.gazebo_evaluate "$@";;
  *)
    echo "用法：$0 session|baseline|capture|replay|evaluate|matrix [参数]" >&2
    exit 2;;
esac
