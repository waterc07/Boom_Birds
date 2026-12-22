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
j="$base/bb_build/rmuc2027-autopath-20261220-01"
m="$base/bb_build/runtime"
live="$base/bb_build/rmuc2027-ego-moving-20261220-01"
export PYTHONPATH="$tools:$base/bb_data/rmuc2027-landmark-20261220-01/ray:$HOME/workspace/Boom_Birds/companion/ros2_ws/.venv/lib/python3.12/site-packages"
export LD_LIBRARY_PATH="$m/install/ov_msckf/lib:$m/install/ov_init/lib:$m/install/ov_core/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu:/opt/ros/jazzy/lib"
export AMENT_PREFIX_PATH="$m/install/ov_msckf:$m/install/ov_core:$m/install/ov_init:/opt/ros/jazzy"
cp "$3" "$root/plan.json"
sha256sum "$root/plan.json" "$j"/{front/fast.so,vio/seed_vio,ego/astar.so} "$tools"/*/rmuc2027_*.py "$station"/*.py "$station"/fly_plan.sh >"$root/flight.sha256"
if [[ -n "${BB_RADAR_BOARD:-}" ]] || grep -Eq '"radar_board":[[:space:]]*true' "$root/plan.json"; then
    sha256sum "${BB_RADAR_BOARD:-$tools/assets/rmuc2027_radar_sim.json}" >>"$root/flight.sha256"
fi
if [[ -n "${BB_GLOBAL_INDEX:-}" ]]; then
    sha256sum "$BB_GLOBAL_INDEX" "$(dirname "$BB_GLOBAL_INDEX")/global.so" "$tools/native/rmuc2027_global.cpp" \
      "$base/bb_data/rmuc2027-track-20261220-01/map/segments.npz" >>"$root/flight.sha256"
fi
if [[ -d "$station/scene_cards" ]]; then
    sha256sum "$station"/scene_cards/*.png >>"$root/flight.sha256"
fi
if [[ -d "$station/panel_cards" ]]; then
    sha256sum "$station"/panel_cards/*.png >>"$root/flight.sha256"
fi
if [[ -d "$station/inspection_cards" ]]; then
    sha256sum "$station"/inspection_cards/*.png >>"$root/flight.sha256"
fi
if [[ -d "$station/red_cards" ]]; then
    sha256sum "$station"/red_cards/*.png >>"$root/flight.sha256"
fi
if [[ -f "$live/ego_full/ready" && -f "$live/front/fast.so" ]]; then
    sha256sum "$live"/front/fast.so "$station"/ego_full/*.py >>"$root/flight.sha256"
    sha256sum --quiet -c "$live/ego_full/ready"
    cat "$live/ego_full/ready" >>"$root/flight.sha256"
else
    live="$j"
fi
ray="$base/bb_build/rmuc2027-overlap-20261220-01"
if [[ -f "$ray/ready" ]]; then
    sha256sum --quiet -c "$ray/ready"
    cat "$ray/ready" >>"$root/flight.sha256"
    export BB_RAY_LIBRARY="$ray/ray.so"
fi
export BB_GPU_SCENE="$base/bb_build/rmuc2027-gpu-20261220-01/server"
sha256sum "$BB_GPU_SCENE/world.sdf" "$BB_GPU_SCENE"/terrain-visuals/{field.json,libFieldDrive.so} "$tools/simulation/gazebo_render.py" >> "$root/flight.sha256"
gap=$(python3 -Bs -c 'import json,sys; print(json.load(open(sys.argv[1]))["gap"])' "$root/plan.json")
if grep -q '"observe":' "$root/plan.json"; then
    echo live > "$root/screen.mode"
fi
result=0
OMP_WAIT_POLICY=PASSIVE python3 -suB "$tools/scripts/rmuc2027_braking.py" --mission "$root/plan.json" --deck v1 --gazebo-scene "$D8/final-scene" \
  --fault-mode vio --sim-only --retry --guarded --instance 7 --build "$live" --vio "$j/vio/seed_vio" \
  --out "$root/WP" --speed 1.2 --trigger .5 --gap "$gap" --seed 4086 --flow lk || result=$?
python3 -Bs "$station/score_plan.py" "$D8" "$root"
exit "$result"
