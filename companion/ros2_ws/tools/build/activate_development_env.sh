#!/usr/bin/env bash
# ******************************************************************************
# @file           : activate_development_env.sh
# @brief          : 加载指定运行安装树，并将源码工具加入开发环境。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

# 加载源码工具；运行包从指定的安装前缀导入。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "请用 source 加载此脚本" >&2
  exit 2
fi
_bbDevWs="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.." && pwd)"
_bbDevInstall="${INSTALL_BASE:-${_bbDevWs%/companion/ros2_ws}/.build/ros2/install}"
if [[ ! -f "${_bbDevInstall}/setup.bash" ]]; then
  echo "缺少 ${_bbDevInstall}/setup.bash，请先运行 tools/build_all.sh 或指定 INSTALL_BASE" >&2
  unset _bbDevWs _bbDevInstall
  return 1
fi
# 在修改当前 shell 的路径之前校验安装副本。兼容 colcon 的独立和合并安装。
_bbCheckVioInstall() {
  local module package file
  for module in boom_birds_bringup/tag_task_launch.py boom_birds_bringup/compute_profile.py boom_birds_sensing/stereo_source.py; do
    package="${module%%/*}"
    for file in "$_bbDevInstall"{,/"$package"}/lib/python*/site-packages/"$module"; do
      if [[ -f "$file" ]] && ! cmp -s "$_bbDevWs/src/$package/$module" "$file"; then
        echo "安装版本与源码不一致：$file，请用 build_all.sh 重建 $package" >&2
        return 1
      fi
    done
  done
}
if ! _bbCheckVioInstall; then
  unset -f _bbCheckVioInstall
  unset _bbDevWs _bbDevInstall
  return 1
fi
unset -f _bbCheckVioInstall
source "${_bbDevWs}/tools/activate_python_env.sh" || return 1
source "${_bbDevInstall}/setup.bash" || return 1
export PYTHONPATH="${_bbDevWs}${PYTHONPATH:+:${PYTHONPATH}}"
unset _bbDevWs _bbDevInstall
