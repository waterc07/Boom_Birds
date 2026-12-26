#!/usr/bin/env bash
# 不需要场地网格、OpenVINS 构建或历史航次。
set -euo pipefail
cd "$(dirname "$0")/.."
command -v node >/dev/null || { echo "Node.js is required for route import checks" >&2; exit 2; }
export PYTHONPATH="$PWD:$PWD/../.venv/lib/python3.12/site-packages"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 -Bs -m pytest -p no:cacheprovider -q --tb=short -rs \
    test/test_flight_{layout,boundaries}.py \
    test/test_rmuc2027_{flight,onboard,station_offline,cross_control,flat_navigation}.py "$@"
