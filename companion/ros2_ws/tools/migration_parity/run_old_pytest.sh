#!/usr/bin/env bash
# 运行旧 Python 对照测试（只读旧实现），日志写入批次 evidence/dev-parity/。
set -uo pipefail
WS=/home/waterc/workspace/Boom_Birds/companion/ros2_ws
FLIGHT="$WS/flight"
PY="$WS/.venv/bin/python"
OUT="${1:-/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/evidence/dev-parity}"
mkdir -p "$OUT"

run_flight() {
    local name="$1"; shift
    (cd "$FLIGHT" && env \
        PYTHONPATH="$FLIGHT:$WS/.venv/lib/python3.12/site-packages" \
        PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
        timeout 300 "$PY" -Bs -m pytest -p no:cacheprovider -q --tb=short -rs "$@") \
        > "$OUT/old-$name.log" 2>&1
    local rc=$?
    echo "old-$name rc=$rc :: $(tail -n 1 "$OUT/old-$name.log")"
}

run_pkg() {
    local name="$1"; shift
    (cd "$WS" && env \
        PYTHONPATH="$WS/src/boom_birds_control:$WS/src/boom_birds_nav:$WS/src/boom_birds_sim:$WS/src/boom_birds_bringup:$WS/src/boom_birds_sensing" \
        PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
        timeout 300 "$PY" -Bs -m pytest -p no:cacheprovider -q --tb=short -rs "$@") \
        > "$OUT/old-$name.log" 2>&1
    local rc=$?
    echo "old-$name rc=$rc :: $(tail -n 1 "$OUT/old-$name.log")"
}

run_flight tmf test/test_rmuc2027_tof_input.py test/test_rmuc2027_tmf8829.py test/test_rmuc2027_tmf_modes.py test/test_rmuc2027_tof_delay.py test/test_rmuc2027_tmf_audit.py
run_flight session test/test_rmuc2027_flight.py test/test_rmuc2027_flat_navigation.py
run_flight waypoints-route test/test_rmuc2027_waypoints.py test/test_rmuc2027_route_geometry.py
run_flight dynamic test/test_rmuc2027_dynamic.py
run_pkg frames src/boom_birds_nav/test/test_frames.py
run_pkg velocity src/boom_birds_control/test/test_velocity_guidance.py
run_pkg velocity-pure src/boom_birds_control/test/test_velocity_guidance.py -k "not (velocity_node_output_uses_current_health_and_never_calls_attitude or velocity_ros_controller_constructs_and_ticks_without_attitude_or_thrust_output or px4_local_velocity_output_does_not_require_vio or px4_local_clock_step_recovers_only_before_session or px4_local_frame_reset_waits_for_new_pose_only_in_manual_land or vertical_lift_uses_native_vertical_velocity_ramp_and_has_timeout or vertical_lift_switches_once_after_aiding_is_ready or vertical_lift_brakes_before_aborting_on_overspeed or land_open_session_checks_current_manual_mode_and_reference)"
