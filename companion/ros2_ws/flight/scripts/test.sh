#!/usr/bin/env bash
# 传入已生成的 OpenVINS 配置，同时跑 flight 和通用工具回归。
set -euo pipefail
cd "$(dirname "$0")/.."
build="${BB_BUILD_ROOT:-$HOME/workspace/Boom_Birds-local/bb_build}"
runtime="$build/runtime/install"
export BB_LIVE_VIO_EXE="${BB_LIVE_VIO_EXE:-$build/rmuc2027-recovery-20261220-01/vio/live_vio}"
export BB_SEED_EXE="${BB_SEED_EXE:-$build/rmuc2027-autopath-20261220-01/vio/seed_vio}"
export BB_SEED_CONFIG="${BB_SEED_CONFIG:?set BB_SEED_CONFIG to an absolute estimator_config.yaml path}"
export BB_LIVE_VIO_CONFIG="${BB_LIVE_VIO_CONFIG:-$BB_SEED_CONFIG}"
for file in "$BB_SEED_CONFIG" "$BB_LIVE_VIO_CONFIG" "$BB_LIVE_VIO_EXE" "$BB_SEED_EXE"; do
    if [[ "$file" != /* || ! -f "$file" ]]; then
        echo "Missing VIO input or relative path: $file" >&2
        exit 1
    fi
done
export LD_LIBRARY_PATH="$runtime/ov_msckf/lib:$runtime/ov_init/lib:$runtime/ov_core/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu:/opt/ros/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export AMENT_PREFIX_PATH="$runtime/ov_msckf:$runtime/ov_core:$runtime/ov_init:/opt/ros/jazzy"
export PYTHONPATH="$PWD:$PWD/rmuc2027_station:$PWD/../.venv/lib/python3.12/site-packages:/opt/ros/jazzy/lib/python3.12/site-packages"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec python3 -Bs -m pytest -p no:cacheprovider -q --tb=short -rs test ../tools/test "$@"
