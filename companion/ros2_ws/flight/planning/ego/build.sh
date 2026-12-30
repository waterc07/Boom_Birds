#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
search="$here/../../../src/ego-planner-swarm/src/planner/path_searching"
ros=/opt/ros/jazzy
out=$1
mkdir -p "$out"
if [[ -e "$out/astar.so" || -L "$out/astar.so" ]]; then
    echo "Refusing to overwrite $out/astar.so" >&2
    exit 1
fi
includes=()
for dir in "$ros"/include/*; do
    if [[ -d "$dir" ]]; then includes+=(-isystem "$dir"); fi
done
# Older EGO revisions read the goal index before assignment. Keep zero initialization for those builds.
clang++ -O2 -std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden -shared \
    -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -I"$here/adapter" -I"$search/include" \
    -isystem /usr/include/eigen3 "${includes[@]}" "$here/bridge.cpp" "$search/src/dyn_a_star.cpp" \
    -L"$ros/lib" -lrclcpp -lrcl -lrcutils -pthread -Wl,-z,defs \
    -Wl,--disable-new-dtags,-rpath,"$ros/lib:$ros/lib/x86_64-linux-gnu" -o "$out/astar.so"
