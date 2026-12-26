#!/usr/bin/env bash
# ******************************************************************************
# @file           : check_offline.sh
# @brief          : 加载构建产物并运行脱机回归，保存检查报告。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

# 不启动 SIH、不连接设备；构建后执行，报告留在 Git 忽略的 log 目录。
set -eo pipefail
wsRoot="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.." && pwd)"
# 检查期间不允许有 SIH/PX4 任务在跑：同一套 ROS 话题与域上，SIH 链路的合成
# 深度/位姿发布器会注进被测话题，产出"看起来是失败、其实是被污染"的报告
# （实测：navigation 组收到 30 Hz 深度流，159 条输出 vs 测试自发的 5 张图，
#  两个用例因此假失败）。宁可拒绝运行，也不要留下一份污染的失败证据。
busy="$(pgrep -af "px4|run_sih_mission|sih_record|traj_server" || true)"
if [[ -n "${busy}" && "${BB_ALLOW_BUSY_CHECK:-0}" != "1" ]]; then
  echo "错误：检测到 SIH/PX4 相关进程，脱机检查会被污染，已拒绝运行：" >&2
  echo "${busy}" >&2
  echo "      确认这些进程是历史遗留、或确实要并发时，可设 BB_ALLOW_BUSY_CHECK=1 强制运行。" >&2
  exit 3
fi

installPrefix="${INSTALL_BASE:-${wsRoot%/companion/ros2_ws}/.build/ros2/install}"
# 安装前缀必须真的是本次构建的那个：默认值为仓库根目录的 .build/ros2，与手动指定的
# 独立前缀路径不同，忘了覆盖就会去陈旧安装树里跑检查，
# 表现成一整片 "Package not found" 假失败（实测）。这里直接停下并说清怎么修，
# 而不是 source 一个不存在的文件后继续跑。
if [[ ! -f "${installPrefix}/setup.bash" ]]; then
  echo "错误：安装前缀里没有 setup.bash：${installPrefix}" >&2
  echo "      请把 INSTALL_BASE 指向本次构建的 install 前缀（与 build_all.sh 用的一致）。" >&2
  exit 2
fi
source "${wsRoot}/tools/activate_development_env.sh"
export OV_INSTALL="${OV_INSTALL:-${installPrefix}}"
if [[ "${OV_INSTALL}" != "${installPrefix}" ]]; then
  source "${OV_INSTALL}/local_setup.bash"
fi
# 分开的 Python/EGO 构建前缀须显式加载配套 EGO 库，不能落回旧 underlay。
if [[ -n "${EGO_INSTALL:-}" ]]; then
  if [[ ! -f "${EGO_INSTALL}/local_setup.bash" ]]; then
    echo "错误：EGO_INSTALL 中没有 local_setup.bash：${EGO_INSTALL}" >&2
    exit 2
  fi
  source "${EGO_INSTALL}/local_setup.bash"
fi
if [[ -z "${RMW_IMPLEMENTATION:-}" ]] && ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
if [[ "${RMW_IMPLEMENTATION:-}" == rmw_cyclonedds_cpp ]]; then
  export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://${wsRoot}/tools/offline_cyclonedds.xml}"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-194}"
export ROS_LOCALHOST_ONLY=1
exec python3 "${wsRoot}/tools/check_offline.py" "$@"
