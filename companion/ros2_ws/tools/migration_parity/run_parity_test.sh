#!/usr/bin/env bash
# 运行 MigrationParityTest 并保存日志；直接传播测试退出码（不把 tail 当成功判据）。
set -uo pipefail
BE="${BE:-/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01}"
BIN="$BE/build/tests/unit_MigrationParityTest"
LOG="$BE/evidence/dev-parity/migration-parity-run.log"
mkdir -p "$(dirname "$LOG")"
if [[ ! -x "$BIN" ]]; then
    echo "missing test binary: $BIN" >&2
    exit 2
fi
"$BIN" --gtest_color=no > "$LOG" 2>&1
rc=$?
echo "unit_MigrationParityTest rc=$rc (log: $LOG)"
exit "$rc"
