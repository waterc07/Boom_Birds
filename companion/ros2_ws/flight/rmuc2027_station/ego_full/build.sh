#!/bin/bash
set -euo pipefail
# 只读取已构建的 Jazzy 依赖和原规划器编译参数。独立可执行文件不覆盖安装树。
here="$(cd "$(dirname "$0")" && pwd -P)"
out="$(realpath -m "${1:?output directory}")"
runtime="${2:-$HOME/workspace/Boom_Birds-local/bb_build/runtime}"
mkdir -p "$out"
test ! -e "$out/ego_bridge"
python3 -Bs - "$runtime" "$here" "$out" <<'PY'
from pathlib import Path
import hashlib
import shlex
import subprocess
import sys
tree, here, out = map(Path, sys.argv[1:])
cm = tree/'build/ego_planner/CMakeFiles/ego_planner_node.dir'
flags = {}
for line in (cm/'flags.make').read_text().splitlines():
    key,_,value = line.partition(' = ')
    flags[key] = shlex.split(value)
link = shlex.split((cm/'link.txt').read_text())
deps = link[link.index('-o')+2:]
manager = cm/'src/planner_manager.cpp.o'
source = here.parents[2]/'src/ego-planner-swarm/src/planner/plan_manage/src/planner_manager.cpp'
if source.stat().st_mtime > manager.stat().st_mtime:
    raise SystemExit('Rebuild the EGO planner before linking this adapter')
cmd = ['clang++','-std=c++17','-O2','-g0',*flags['CXX_DEFINES'],*flags['CXX_INCLUDES'],
       str(here/'bridge.cpp'), str(manager), '-o',str(out/'ego_bridge'),*deps]
print(shlex.join(cmd),flush=True)
subprocess.run(cmd,check=True)
with (out/'runtime.sha256').open('w') as f:
    for p in (source,manager,cm/'flags.make',cm/'link.txt',here/'bridge.cpp',out/'ego_bridge',
              *(Path(x) for x in deps if x.startswith(str(tree)))):
        print(hashlib.sha256(p.read_bytes()).hexdigest(),str(p),sep='  ',file=f)
PY
