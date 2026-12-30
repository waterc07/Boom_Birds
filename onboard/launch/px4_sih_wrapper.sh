#!/usr/bin/env bash
# ******************************************************************************
# @file           : px4_sih_wrapper.sh
# @brief          : C1 PX4 SIH 启动包装：原子写入真实 PID 后 exec PX4（PID 不变）。
# ******************************************************************************
# 用法：px4_sih_wrapper.sh <pid_file> <px4_bin> <px4_etc> <instance> <speed>
# 只用于本机 SIH（sihsim_quadx / sihsim / 10040）：不改 PX4 参数、不解锁、不发送 setpoint。
# 说明：$$ 是当前 shell 的 PID；exec 不更换 PID，因此写入的 PID 就是随后 PX4 进程的 PID。
# 先写临时文件再 mv 原子替换，避免 bb_onboard 读到半截内容；不猜测、不伪造 PID。
set -euo pipefail

if [ "$#" -ne 5 ]; then
    echo "usage: $0 <pid_file> <px4_bin> <px4_etc> <instance> <speed>" >&2
    exit 2
fi
pid_file="$1"
px4_bin="$2"
px4_etc="$3"
instance="$4"
speed="$5"

case "$instance" in
    ''|*[!0-9]*) echo "sih_wrapper_invalid_instance:$instance" >&2; exit 2 ;;
esac
case "$pid_file" in
    /*) ;;
    *) pid_file="$(pwd)/$pid_file" ;;
esac
mkdir -p "$(dirname "$pid_file")"
tmp="${pid_file}.tmp.$$"
printf '%s\n' "$$" > "$tmp"
mv -f "$tmp" "$pid_file"

test -d "$px4_etc"
exec env \
    PX4_SIM_MODEL=sihsim_quadx \
    PX4_SIMULATOR=sihsim \
    PX4_SYS_AUTOSTART=10040 \
    PX4_SIM_SPEED_FACTOR="$speed" \
    "$px4_bin" -d -i "$instance" "$px4_etc"
