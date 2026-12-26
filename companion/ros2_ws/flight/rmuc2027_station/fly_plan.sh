#!/bin/bash
set -euo pipefail
station="$(cd "$(dirname "$0")" && pwd -P)"
export D8="$(realpath "$1")"
[[ "$2" =~ ^rerun-web-live-[0-9]{8}-[0-9]{6}-WP-[a-f0-9]{8}$ ]]
[[ "$3" == "$D8/station-api/${2#rerun-web-}.json" && ! -L "$3" ]]
root="$D8/$2"
mkdir "$root"
exec 3>&1 >"$root/WP.log" 2>&1
trap 'tail -n 10 "$root/WP.log" >&3' EXIT
base="$HOME/workspace/Boom_Birds-local"
lock="$base/.locks/px4-gazebo-7"
mkdir "$lock"
printf '27UC web WP %s %s %s\n' "$BASHPID" "$root" "$(date -Iseconds)" >"$lock/owner"
trap 'unlink "$lock/owner";rmdir "$lock";tail -n 12 "$root/WP.log" >&3' EXIT
cd "$station/../../../.."
tools="$station/.."
bash "$D8/reproduce.sh" high check
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
paths=$(python3 -Bs "$tools/config/runtime.py" autopath runtime ego landmark track overlap gpu global_index)
mapfile -t paths <<< "$paths"
j="${paths[0]}"
m="${paths[1]}"
live="${paths[2]}"
export PYTHONPATH="$tools:${paths[3]}/ray:$tools/../.venv/lib/python3.12/site-packages"
export LD_LIBRARY_PATH="$m/install/ov_msckf/lib:$m/install/ov_init/lib:$m/install/ov_core/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu:/opt/ros/jazzy/lib"
export AMENT_PREFIX_PATH="$m/install/ov_msckf:$m/install/ov_core:$m/install/ov_init:/opt/ros/jazzy"
cp "$3" "$root/plan.json"
sha256sum "$root/plan.json" "$j"/{front/fast.so,vio/seed_vio,ego/astar.so} "$station"/fly_plan.sh >"$root/flight.sha256"
# 递归收录迁移后的仿真、任务和评分实现，排除测试和缓存。
find "$tools"/{config,control,evaluation,maps,mission,navigation,onboard,perception,planning,rmuc2027_station,scripts,simulation} \
    -type f \( -name '*.py' -o -name '*.json' \) ! -name 'test_*' -print0 |
    LC_ALL=C sort -z | xargs -0 -r sha256sum >>"$root/flight.sha256"
if [[ -n "${BB_FLIGHT_PATHS:-}" ]]; then
    sha256sum "$BB_FLIGHT_PATHS" >>"$root/flight.sha256"
fi
sha256sum "${BB_RADAR_BOARD:-$tools/assets/rmuc2027_radar_sim.json}" >>"$root/flight.sha256"
if [[ -n "${BB_GLOBAL_INDEX:-}" ]]; then
    sha256sum "$BB_GLOBAL_INDEX" "$(dirname "$BB_GLOBAL_INDEX")/global.so" "$tools/native/rmuc2027_global.cpp" \
      "${paths[4]}/map/segments.npz" >>"$root/flight.sha256"
fi
for cards in scene_cards panel_cards inspection_cards red_cards; do
    if [[ -d "$tools/assets/$cards" ]]; then
        sha256sum "$tools/assets/$cards"/*.png >>"$root/flight.sha256"
    fi
done
if [[ -f "$live/ego_full/ready" && -f "$live/front/fast.so" ]]; then
    sha256sum "$live"/front/fast.so "$tools"/planning/ego_full/*.py >>"$root/flight.sha256"
    sha256sum --quiet -c "$live/ego_full/ready"
    cat "$live/ego_full/ready" >>"$root/flight.sha256"
else
    live="$j"
fi
ray="${paths[5]}"
if [[ -f "$ray/ready" ]]; then
    sha256sum --quiet -c "$ray/ready"
    cat "$ray/ready" >>"$root/flight.sha256"
    export BB_RAY_LIBRARY="$ray/ray.so"
fi
export BB_GPU_SCENE="${paths[6]}/server"
sha256sum "$BB_GPU_SCENE/world.sdf" "$BB_GPU_SCENE"/terrain-visuals/{field.json,libFieldDrive.so} "$tools/simulation/gazebo_render.py" >> "$root/flight.sha256"
shock_index="${paths[7]}/index2.npz"
if [[ -f "$shock_index" && -f "${shock_index%/*}/global.so" && -z "${BB_GLOBAL_INDEX:-}" ]]; then
    export BB_SHOCK_INDEX="${BB_SHOCK_INDEX:-$shock_index}"
    sha256sum "$BB_SHOCK_INDEX" "${BB_SHOCK_INDEX%/*}/global.so" >>"$root/flight.sha256"
fi
gap=$(python3 -Bs -c 'import json,sys; print(json.load(open(sys.argv[1]))["gap"])' "$root/plan.json")
if grep -q '"observe":' "$root/plan.json"; then
    echo live > "$root/screen.mode"
fi
result=0
OMP_WAIT_POLICY=PASSIVE python3 -suB "$tools/scripts/rmuc2027_braking.py" --mission "$root/plan.json" --deck v1 --gazebo-scene "$D8/final-scene" \
  --fault-mode vio --sim-only --retry --guarded --instance 7 --build "$live" --vio "$j/vio/seed_vio" \
  --out "$root/WP" --speed 1.2 --trigger .5 --gap "$gap" --seed 4086 --flow lk || result=$?
python3 -Bs -m evaluation.score_plan "$D8" "$root"
exit "$result"
