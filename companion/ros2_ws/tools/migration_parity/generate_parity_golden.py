#!/usr/bin/env python3
"""从旧 Python 实现生成新旧迁移对照金样（只读旧实现，不修改正式源码）。

用法（WSL，旧 venv）：
  cd /home/waterc/workspace/Boom_Birds/companion/ros2_ws
  .venv/bin/python -B tools/migration_parity/generate_parity_golden.py

输出目录：onboard/tests/fixtures/parity/。
金样全部由旧 Python 在固定输入下实际运行得到；新实现未参与生成。
只有 label/expectation 列是测试期望，不冒充旧输出。生成后请检查 git diff。
"""
from __future__ import annotations

import importlib.util
import json
import math
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

SCRIPT = Path(__file__).resolve()
REPO = SCRIPT.parents[4]
ROS2_WS = REPO / "companion" / "ros2_ws"
FLIGHT = ROS2_WS / "flight"
CONTROL_SRC = ROS2_WS / "src" / "boom_birds_control"
FIXTURES = REPO / "onboard" / "tests" / "fixtures" / "parity"
for entry in (FLIGHT, CONTROL_SRC):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from perception.rmuc2027_tmf8829 import FOV_DEG, MAX_RANGE, SAMPLE_HZ, Sensor
from perception.rmuc2027_tof_input import TofFrame, TofInput, project
from navigation.rmuc2027_session import FlightSession
from boom_birds_control.velocity_guidance import (
    VelocityConfig,
    VelocityGuidance,
    VelocitySetpoint,
    velocityToNed,
)
from boom_birds_control.px4_frames import TypeMask
from navigation.rmuc2027_path_timing import (
    abruptTurn,
    cruiseMiddle,
    legClock,
    obstacleSpeed,
    retimeDock,
    retimeTurn,
    samplePath,
)
from navigation.rmuc2027_avoid import modeLimit
from mission.rmuc2027_route import guidanceMode, readRoute, routePackage, waypointOptions
from mission.rmuc2027_waypoints import WaypointMission, loadPlan
from scripts.rmuc2027_braking import TimedNavigator
from onboard.rmuc2027_onboard import px4Telemetry


def fmt(value) -> str:
    value = float(value)
    if value == 0.0:
        value = 0.0
    return format(value, ".17g")


def write_text(name: str, lines: list[str]) -> None:
    FIXTURES.mkdir(parents=True, exist_ok=True)
    path = FIXTURES / name
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {path.relative_to(REPO)} ({len(lines)} lines)")


def jsonable(value):
    if isinstance(value, np.ndarray):
        return [jsonable(v) for v in value.tolist()]
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, (np.bool_,)):
        return bool(value)
    return value


# ---------------------------------------------------------------------------
# 1. TMF8829 geometry / decode / freshness
# ---------------------------------------------------------------------------
OLD_SENSORS = {16: Sensor(None, zones=16), 32: Sensor(None, zones=32)}


def write_tmf_geometry() -> None:
    meta = ["zones,offset_x,offset_y,offset_z,tan_half_h,tan_half_v,max_slant_range_m,sample_hz"]
    for zones, sensor in sorted(OLD_SENSORS.items()):
        rays = sensor.rays.reshape(-1, 3)
        unit = np.asarray(sensor.unit, dtype=float).reshape(-1, 3)
        axial = 1.0 / np.linalg.norm(rays, axis=1)
        meta.append(
            ",".join(
                [
                    str(zones),
                    fmt(sensor.offset[0]),
                    fmt(sensor.offset[1]),
                    fmt(sensor.offset[2]),
                    fmt(math.tan(math.radians(FOV_DEG[0] * 0.5))),
                    fmt(math.tan(math.radians(FOV_DEG[1] * 0.5))),
                    fmt(sensor.maxRange),
                    fmt(sensor.sampleHz),
                ]
            )
        )
        rows = ["index,row,col,ray_x,ray_y,ray_z,unit_x,unit_y,unit_z,axial_factor"]
        for row in range(zones):
            for col in range(zones):
                index = row * zones + col
                rows.append(
                    ",".join(
                        [str(index), str(row), str(col)]
                        + [fmt(v) for v in rays[index]]
                        + [fmt(v) for v in unit[index]]
                        + [fmt(axial[index])]
                    )
                )
        write_text(f"tmf_geometry_{zones}.csv", rows)
    write_text("tmf_geometry_meta.csv", meta)


class _DummyController:
    needsEdges = False


def old_tof_stream(zones: int) -> TofInput:
    sensor = OLD_SENSORS[zones]
    return TofInput(_DummyController(), rays=sensor.rays, offset=sensor.offset)


def write_tmf_decode() -> None:
    cases = []

    def add_case(name, zones, encoding, no_return, values, mask=None, frame_valid=1):
        cases.append(
            dict(
                name=name,
                zones=zones,
                encoding=encoding,
                no_return=no_return,
                frame_valid=frame_valid,
                values=values,
                mask=mask,
            )
        )

    values = np.zeros(16 * 16, dtype=float)
    values[7 * 16 + 0] = 1250.0
    values[7 * 16 + 2] = 1250.0
    values[8 * 16 + 8] = 65535.0
    values[10 * 16 + 10] = 500.0
    mask = np.ones(16 * 16, dtype=int)
    mask[7 * 16 + 2] = 0
    add_case("slant_16_masked", 16, "slant_mm", 0, values, mask)

    values = np.zeros(16 * 16, dtype=float)
    values[7 * 16 + 0] = 1000.0
    add_case("axial_mm_16", 16, "axial_mm", 0, values)

    values = np.zeros(32 * 32, dtype=float)
    values[8 * 32 + 8] = 1.0
    add_case("axial_m_32", 32, "axial_m", 0, values)

    values = np.zeros(16 * 16, dtype=float)
    values[7 * 16 + 0] = 1250.0
    add_case("mixed_16_no_return", 16, "slant_mm", 1, values)

    add_case("all_zero_no_return_16", 16, "slant_mm", 1, np.zeros(16 * 16))

    add_case("all_zero_unconfirmed_16", 16, "slant_mm", 0, np.zeros(16 * 16))

    values = np.zeros(32 * 32, dtype=float)
    values[5 * 32 + 5] = 2000.0
    values[6 * 32 + 6] = 65535.0
    values[7 * 32 + 7] = np.nan
    values[8 * 32 + 8] = -5.0
    add_case("pollution_32", 32, "slant_mm", 0, values)

    values = np.zeros(16 * 16, dtype=float)
    values[8 * 16 + 8] = 1000.0
    add_case("mask_all_zero_16", 16, "slant_mm", 0, values, np.zeros(16 * 16, dtype=int))

    values = np.zeros(16 * 16, dtype=float)
    values[7 * 16 + 0] = 1250.0
    values[7 * 16 + 2] = 65535.0
    add_case("no_return_with_pollution_16", 16, "slant_mm", 1, values)

    lines = [
        "# generated from old flight/perception/rmuc2027_tof_input.py TofInput._depth and rmuc2027_tmf8829.Sensor",
        "# old_valid entries are index:axial_depth_m for zones the old _depth returned finite; old_error is the old exception text",
    ]
    for case in cases:
        zones = case["zones"]
        stream = old_tof_stream(zones)
        sample = TofFrame(
            1.0,
            np.asarray(case["values"], dtype=float).reshape(zones, zones),
            encoding=case["encoding"],
            valid=(None if case["mask"] is None else np.asarray(case["mask"], dtype=bool).reshape(zones, zones)),
            noReturn=bool(case["no_return"]),
        )
        old_valid: list[str] = []
        old_error = "-"
        try:
            depth = stream._depth(sample)
            for index, value in enumerate(np.asarray(depth).reshape(-1)):
                if np.isfinite(value):
                    old_valid.append(f"{index}:{fmt(value)}")
        except Exception as error:  # 记录旧实现的拒绝文本，不隐藏
            old_error = str(error) or type(error).__name__
        lines.append(f"case {case['name']}")
        lines.append(f"zones {zones}")
        lines.append(f"encoding {case['encoding']}")
        lines.append(f"no_return {int(case['no_return'])}")
        lines.append(f"frame_valid {case['frame_valid']}")
        lines.append("values " + " ".join(fmt(v) for v in case["values"]))
        if case["mask"] is not None:
            lines.append("mask " + " ".join(str(int(v)) for v in case["mask"]))
        if old_valid:
            lines.append(f"old_valid {len(old_valid)} " + " ".join(old_valid))
        else:
            lines.append("old_valid 0")
        lines.append(f"old_error {old_error}")
    write_text("tmf_decode_cases.txt", lines)


def write_tmf_freshness() -> None:
    rows = ["age,stamp,now,old_ok,old_error"]
    mission = SimpleNamespace(
        stage="out", approach=np.zeros(2), finalLeg=False, goal=np.array([3.0, 0.0]),
        home=np.zeros(2), bypass=None,
    )
    nav = SimpleNamespace(pos=np.array([0.0, 0.0, 1.0]), vel=np.zeros(3), yaw=0.0, yawOffset=0.0, epoch=0)
    zeros = np.zeros((16, 16), dtype=float)
    for age in (-0.1, -0.001, 0.0, 0.1, 0.199999, 0.2, 0.200001, 0.5):
        stream = old_tof_stream(16)
        stamp = 1.0
        now = stamp + age
        stream._capture(stamp, mission, nav, np.eye(3))
        sample = TofFrame(stamp, zeros, noReturn=True)
        try:
            stream._observe(now, sample)
            ok, error = 1, "-"
        except Exception as exc:
            ok, error = 0, str(exc) or type(exc).__name__
        rows.append(",".join([fmt(age), fmt(stamp), fmt(now), str(ok), error]))
    write_text("tmf_freshness_cases.csv", rows)


def write_guard_cases() -> None:
    header = (
        "case,zones,docking,target_set,target_x,target_y,yaw,pos_x,pos_y,speed,"
        "obs_row,obs_col,obs_depth_m,no_return,old_lane_count,old_nearest,old_decision,"
        "new_expect_lane_count,new_expect_nearest,new_expect_status,new_expect_reason,"
        "classification,note"
    )
    rows = [header]

    def add(
        name, zones, docking, target_set, target, yaw, pos, speed, obs_row, obs_col, obs_depth,
        no_return=1, expected_difference=None, note="",
    ):
        sensor = OLD_SENSORS[zones]
        values = np.zeros(zones * zones, dtype=float)
        values[obs_row * zones + obs_col] = obs_depth
        depth = np.where(values > 0.0, values, np.inf).reshape(zones, zones)
        target_array = np.array(target, dtype=float) if target_set else None
        velocity = np.array([speed, 0.0], dtype=float)
        _, lane = project(
            sensor, depth, np.array([pos[0], pos[1], 0.5]), np.eye(3), yaw, velocity,
            target_array, bool(docking),
        )
        old_lane_count = int(len(lane))
        old_nearest = float(np.min(lane)) if old_lane_count else None
        target_length = math.hypot(target[0] - pos[0], target[1] - pos[1]) if target_set else 0.0
        # 旧 Avoidance.tick 的制动判据（单点、完整覆盖；仅用于本组用例的 clear/obstacle 判定）：
        # nearest <= dist + 0.14 且 dist > 0.12。新 Guard 目标腿使用 targetLength + laneHalfWidth。
        old_decision = (
            "obstacle"
            if old_nearest is not None and target_set and target_length > 0.12 and old_nearest <= target_length + 0.14
            else "clear"
        )
        # 新 Guard 期望由迁移后的语义（含 Old-equivalent 制动参数）计算；与旧输出分列。
        required_stop = speed * 0.2 + (speed * speed) / (2.0 * 3.6) + 0.15
        if target_set:
            within_stop = old_nearest is not None and old_nearest <= required_stop
            within_target = old_nearest is not None and old_nearest <= target_length + 0.14
            obstacle = within_stop or within_target
        else:
            obstacle = old_nearest is not None and (old_nearest <= required_stop or old_nearest <= 0.14)
        if old_nearest is None:
            obstacle = False
        if expected_difference is None:
            new_status = "obstacle" if obstacle else "clear"
            if obstacle:
                if within_stop and within_target:
                    new_reason = "obstacle_within_stop_distance_and_target_leg"
                elif within_stop:
                    new_reason = "obstacle_within_stop_distance"
                else:
                    new_reason = "obstacle_in_target_leg"
            else:
                new_reason = "clear"
            new_lane_count = old_lane_count
            new_nearest = old_nearest
            classification = "parity"
        else:
            new_status, new_reason, new_lane_count, new_nearest, classification = expected_difference
        label = lambda v: "" if v is None else fmt(v)
        rows.append(
            ",".join(
                [
                    name, str(zones), str(int(docking)), str(int(target_set)), fmt(target[0]), fmt(target[1]),
                    fmt(yaw), fmt(pos[0]), fmt(pos[1]), fmt(speed), str(obs_row), str(obs_col), fmt(obs_depth),
                    str(int(no_return)), str(old_lane_count), label(old_nearest), old_decision,
                    str(new_lane_count), label(new_nearest), new_status, new_reason, classification, note,
                ]
            )
        )

    add("target_center_0p8", 32, 0, 1, (2.0, 0.0), 0.0, (0.0, 0.0), 0.0, 16, 16, 0.8, note="old project lane vs new Guard nearest")
    add("target_beyond_leg", 32, 0, 1, (0.2, 0.0), 0.0, (0.0, 0.0), 0.0, 16, 16, 0.8, note="target 0.2 m nearer than obstacle")
    add("static_center_0p8", 32, 0, 0, (0.0, 0.0), 0.0, (0.0, 0.0), 0.0, 16, 16, 0.8, note="old project target=None vs new inactive mission fallback")
    add("off_lane_high_2m", 32, 0, 1, (2.0, 0.0), 0.0, (0.0, 0.0), 0.0, 0, 16, 2.0, note="row0 above vertical height band")
    add("docking_narrow_excluded", 32, 1, 1, (1.0, 0.0), 0.0, (0.0, 0.0), 0.2, 16, 12, 0.8, note="lateral 0.118 m between 0.116 and 0.14")
    add("docking_wide_included", 32, 0, 1, (1.0, 0.0), 0.0, (0.0, 0.0), 0.2, 16, 12, 0.8, note="same point with ordinary 0.14 lane")
    add("velocity_path_clear", 32, 0, 1, (1.0, 0.0), 0.0, (0.0, 0.0), 1.0, 16, 16, 2.0, note="obstacle at 2 m outside legacy span")
    add(
        "coverage_gap_unconfirmed", 16, 0, 1, (2.0, 0.0), 0.0, (0.0, 0.0), 0.0, 8, 8, 0.8,
        no_return=0,
        expected_difference=("invalid_data", "insufficient_valid_zone_coverage", 0, None, "expected_difference"),
        note="G-01 documented coverage fail-closed; old project ignores unconfirmed zeros",
    )
    write_text("guard_projection_cases.csv", rows)


# ---------------------------------------------------------------------------
# 2. Velocity controller and MAVROS mapper
# ---------------------------------------------------------------------------
def rz(angle: float) -> np.ndarray:
    return Rotation.from_euler("z", angle).as_matrix()


def aligned_old_guidance(offset: float, feedforward: bool) -> VelocityGuidance:
    guidance = VelocityGuidance(VelocityConfig(acceleration_feedforward=feedforward))
    for i in range(10):
        guidance.observe((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), rz(offset), 0.8 + 0.02 * i, False)
    if not guidance.ready or guidance.offset is None or abs(guidance.offset - offset) > 1e-9:
        raise RuntimeError(f"old alignment failed: ready={guidance.ready} offset={guidance.offset} latched={guidance.latched}")
    return guidance


def write_velocity_cases() -> None:
    scenarios = [
        ("default", 0.0, False, 0.0),
        ("offset", 0.5, False, 0.7),
        ("feedforward", 0.0, True, 0.0),
        ("brake", 0.0, False, 0.0),
        ("gap", 0.0, False, 0.0),
        ("limits", 0.0, False, 0.0),
        ("limits_recovery", 0.0, False, 0.0),
        ("tilt", 0.0, False, 0.0),
    ]
    scenario_lines = ["scenario,offset_rad,acceleration_feedforward,yaw_rad"]
    for name, offset, feedforward, yaw in scenarios:
        scenario_lines.append(",".join([name, fmt(offset), str(int(feedforward)), fmt(yaw)]))
    write_text("velocity_scenarios.csv", scenario_lines)

    header = (
        "scenario,step,now,dp_x,dp_y,dp_z,dv_x,dv_y,dv_z,da_x,da_y,da_z,"
        "pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,qx,qy,qz,qw,valid,reason,vx,vy,vz,ax,ay,az,yaw"
    )
    rows = [header]
    tilt_q = Rotation.from_euler("x", 30.0, degrees=True).as_quat()

    def run_scenario(name, offset, feedforward, yaw, steps):
        guidance = aligned_old_guidance(offset, feedforward)
        for step, item in enumerate(steps, 1):
            now = item["now"]
            dp = item.get("dp", (1.0, 0.0, 0.0))
            dv = item.get("dv", (0.0, 0.0, 0.0))
            da = item.get("da", (0.0, 0.0, 0.0))
            pos = item.get("pos", (0.0, 0.0, 0.0))
            vel = item.get("vel", (0.0, 0.0, 0.0))
            q = item.get("q", (0.0, 0.0, 0.0, 1.0))
            desired = SimpleNamespace(
                position_m=dp, velocity_m_s=dv, acceleration_m_s2=da, yaw_rad=yaw
            )
            valid, reason, out_v, out_a, out_yaw = 1, "", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0
            try:
                result = guidance.calculate(desired, pos, vel, q, now=now)
                out_v, out_a, out_yaw = result.velocity_m_s, result.acceleration_m_s2, result.yaw_rad
            except Exception as exc:
                valid, reason = 0, str(exc) or type(exc).__name__
            rows.append(
                ",".join(
                    [name, str(step), fmt(now), *[fmt(v) for v in dp], *[fmt(v) for v in dv], *[fmt(v) for v in da],
                     *[fmt(v) for v in pos], *[fmt(v) for v in vel], *[fmt(v) for v in q],
                     str(valid), reason, *[fmt(v) for v in out_v], *[fmt(v) for v in out_a], fmt(out_yaw)]
                )
            )

    run_scenario("default", 0.0, False, 0.0, [dict(now=1.0 + 0.02 * i) for i in range(100)])
    run_scenario("offset", 0.5, False, 0.7, [dict(now=1.0 + 0.02 * i, dp=(0.25, 0.0, 0.0)) for i in range(3)])
    run_scenario("feedforward", 0.0, True, 0.0, [dict(now=1.0 + 0.02 * i, da=(0.1, 0.0, 0.0)) for i in range(3)])
    run_scenario("brake", 0.0, False, 0.0, [dict(now=1.0 + 0.02 * i, dp=(0.05, 0.0, 0.0), vel=(0.2, 0.0, 0.0)) for i in range(3)])
    run_scenario(
        "gap", 0.0, False, 0.0,
        [dict(now=1.0, dp=(1.0, 0.0, 0.0)), dict(now=2.0, dp=(1.0, 0.0, 0.0)),
         dict(now=2.02, dp=(1.0, 0.0, 0.0)), dict(now=2.04, dp=(1.0, 0.0, 0.0))],
    )
    run_scenario(
        "limits", 0.0, False, 0.0,
        [dict(now=1.0, dp=(1.1, 0.0, 0.0)), dict(now=1.02, dv=(0.31, 0.0, 0.0)),
         dict(now=1.04, da=(0.31, 0.0, 0.0)), dict(now=1.06, vel=(2.1, 0.0, 0.0)),
         dict(now=1.08, q=tuple(tilt_q))],
    )
    run_scenario(
        "limits_recovery", 0.0, False, 0.0,
        [dict(now=1.0), dict(now=1.02, dp=(1.1, 0.0, 0.0)), dict(now=1.04)],
    )
    run_scenario(
        "tilt", 0.0, False, 0.0,
        [dict(now=1.0, q=(math.sin(math.radians(15.0)), 0.0, 0.0, math.cos(math.radians(15.0))))],
    )
    # 对齐场景单独带一行：old observe 已完成；C++ 侧用同样 10 个样本对齐后再 compute。
    write_text("velocity_steps.csv", rows)


def write_velocity_mapper_cases() -> None:
    header = "case,offset,vx,vy,vz,ax,ay,az,yaw,sequence,session,mask,exp_vx,exp_vy,exp_vz,exp_ax,exp_ay,exp_az,exp_yaw"
    rows = [header]
    cases = [
        ("offset_0", 0.0, (0.1, 0.0, 0.2), (0.0, 0.0, 0.0), 0.0, 7, 11),
        ("offset_pi2", math.pi / 2.0, (0.1, 0.0, 0.2), (0.0, 0.0, 0.0), 0.0, 8, 12),
        ("offset_pi", math.pi, (0.1, 0.0, 0.2), (0.0, 0.0, 0.0), 0.0, 9, 13),
        ("offset_0p37_accel", 0.37, (0.31, -0.17, 0.42), (0.05, 0.02, -0.03), 0.61, 42, 99),
        ("offset_neg_2p1", -2.1, (0.1, -0.05, 0.02), (0.0, 0.0, 0.0), 1.25, 15, 16),
        ("zero", 0.4, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 1, 2),
    ]
    for name, offset, velocity, acceleration, yaw, sequence, session in cases:
        setpoint = velocityToNed(VelocitySetpoint(velocity, acceleration, yaw), offset)
        mode = "velocity_acceleration" if any(v != 0.0 for v in acceleration) else "velocity"
        mask = int(TypeMask.forMode(mode, "yaw"))
        rows.append(
            ",".join(
                [name, fmt(offset), *[fmt(v) for v in velocity], *[fmt(v) for v in acceleration], fmt(yaw),
                 str(sequence), str(session), str(mask), *[fmt(v) for v in setpoint.velocity_m_s],
                 *[fmt(v) for v in setpoint.acceleration_m_s2], fmt(setpoint.yaw_rad)]
            )
        )
    write_text("velocity_mapper_cases.csv", rows)


# ---------------------------------------------------------------------------
# 3. FlightSession state sequences
# ---------------------------------------------------------------------------
def write_session_cases() -> None:
    header = "scenario,step,op,a,b,c,d,e,ok,state,phase,reason,stopped,active"
    rows = [header]

    def record(name: str, ops: list[tuple[str, tuple]]) -> None:
        session = FlightSession()
        for step, (op, args) in enumerate(ops, 1):
            ok = 1
            try:
                if op == "begin":
                    stamp, armed, offboard, landed_known, landed = args
                    session.checkStamp(float(stamp))
                    session.lastStamp = float(stamp)
                    session.observeControl(bool(armed), bool(offboard), bool(landed) if landed_known else None)
                elif op == "check":
                    stamp, _epoch = args
                    session.checkStamp(float(stamp))
                elif op == "control":
                    armed, offboard, landed_known, landed = args
                    session.observeControl(bool(armed), bool(offboard), bool(landed) if landed_known else None)
                elif op == "task":
                    phase, landing, waiting_disarm = args
                    session.taskPhase(phase, landing=bool(landing), waitingDisarm=bool(waiting_disarm))
                elif op == "track":
                    phase, reason = args
                    session.trackPhase(phase, reason)
                elif op == "fail":
                    session.fail(args[0])
                else:
                    raise ValueError(f"unknown op {op}")
            except Exception:
                ok = 0
            resolved = {
                "begin": lambda: (args[0], args[1], args[2], args[3], args[4]),
                "check": lambda: (args[0], args[1], "", "", ""),
                "control": lambda: (args[0], args[1], args[2], args[3], ""),
                "task": lambda: (args[0], args[1], args[2], "", ""),
                "track": lambda: (args[0], args[1], "", "", ""),
                "fail": lambda: (args[0], "", "", "", ""),
            }[op]()
            rows.append(
                ",".join(
                    [name, str(step), op, *[str(v) for v in resolved], str(ok), session.state, session.phase,
                     session.reason or "-", str(int(session.stopped)), str(int(session.active))]
                )
            )

    record("normal", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)),
        ("track", ("out", "")), ("track", ("brake", "vio_lost")), ("track", ("settle", "")),
        ("track", ("probe", "")), ("track", ("out", "")), ("track", ("align", "")),
        ("track", ("descend", "")), ("track", ("touch", "")), ("track", ("cut", "")),
        ("control", (0, 0, 1, 1)), ("control", (1, 1, 1, 0)),
    ])
    record("stall", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.2, 0, 0, 0, 0)), ("begin", (1.3, 0, 0, 0, 0)),
    ])
    record("clock_duplicate", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.1, 0, 0, 0, 0)),
    ])
    record("clock_backwards", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (0.99, 0, 0, 0, 0)),
    ])
    record("offboard_lost", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)),
        ("control", (1, 0, 0, 0)), ("control", (1, 1, 0, 0)),
    ])
    record("unexpected_disarm", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)), ("control", (0, 1, 0, 0)),
    ])
    record("landing_unconfirmed", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)), ("track", ("cut", "")),
        ("control", (0, 0, 1, 0)), ("control", (0, 0, 1, 1)),
    ])
    record("unexpected_phase_after_touch", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)), ("track", ("cut", "")),
        ("track", ("out", "")),
    ])
    record("recovery_phases", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)),
        ("track", ("brake", "vio_lost")), ("track", ("settle", "")), ("track", ("probe", "")),
        ("track", ("stabilize", "")), ("track", ("out", "")),
    ])
    record("task_landing", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.02, 1, 1, 0, 0)),
        ("task", ("align", 1, 0)), ("task", ("land", 1, 0)), ("task", ("cut", 0, 1)),
        ("control", (0, 0, 1, 1)),
    ])
    record("fail_explicit", [
        ("begin", (1.0, 0, 0, 0, 0)), ("fail", ("mission_abort",)),
        ("fail", ("other",)), ("begin", (1.1, 0, 0, 0, 0)),
    ])
    record("check_series", [
        ("begin", (1.0, 0, 0, 0, 0)), ("begin", (1.15, 0, 0, 0, 0)),
        ("begin", (1.301, 0, 0, 0, 0)), ("begin", (1.4, 0, 0, 0, 0)),
    ])
    record("check_backwards", [("begin", (1.0, 0, 0, 0, 0)), ("begin", (0.99, 0, 0, 0, 0))])
    record("waiting_only", [
        ("begin", (1.0, 0, 0, 0, 0)), ("control", (1, 0, 0, 0)), ("control", (0, 1, 0, 0)),
        ("control", (1, 1, 0, 0)), ("control", (1, 1, 0, 0)),
    ])
    write_text("session_sequences.csv", rows)


# ---------------------------------------------------------------------------
# 4. Path timing / route / waypoint (pending A1 trajectory module)
# ---------------------------------------------------------------------------
def path_to_json(path):
    return {
        "t": [float(v) for v in path["t"]],
        "p": np.asarray(path["p"], dtype=float).tolist(),
        "v": np.asarray(path["v"], dtype=float).tolist(),
        "a": np.asarray(path["a"], dtype=float).tolist(),
    }


def write_path_timing() -> None:
    cases = {}

    t = np.arange(0.0, 2.04, 0.04)
    v = np.column_stack([np.full(len(t), 1.2), np.zeros((len(t), 2))])
    dock_input = dict(t=t.copy(), v=v.copy(), p=t[:, None] * v, a=np.zeros_like(v))
    cases["retimeDock_high_speed"] = {
        "old_test": "flight/test/test_rmuc2027_tmf_audit.py::test_last_turn_ends_at_low_speed_with_thrust_margin (lines 35-44)",
        "input": path_to_json(dock_input),
        "output": path_to_json(retimeDock(dock_input)),
    }
    t2 = np.arange(0.0, 2.04, 0.04)
    v2 = np.column_stack([np.full(len(t2), 0.1), np.zeros((len(t2), 2))])
    slow_input = dict(t=t2.copy(), v=v2.copy(), p=t2[:, None] * v2, a=np.zeros_like(v2))
    cases["retimeDock_already_slow"] = {
        "input": path_to_json(slow_input),
        "output": path_to_json(retimeDock(slow_input)),
    }
    bad_time = dict(t=np.zeros(5), v=np.ones((5, 3)), p=np.zeros((5, 3)), a=np.zeros((5, 3)))
    cases["retimeDock_bad_time"] = {"input": path_to_json(bad_time), "output": retimeDock(bad_time)}

    t3 = np.arange(0.0, 2.04, 0.04)
    v3 = np.column_stack([np.full(len(t3), 3.2), np.zeros((len(t3), 2))])
    turn_input = dict(t=t3.copy(), v=v3.copy(), p=t3[:, None] * v3, a=np.zeros_like(v3))
    cases["retimeTurn_demand_above_3p5"] = {
        "input": path_to_json(turn_input),
        "output": path_to_json(retimeTurn(turn_input)),
    }
    t4 = np.arange(0.0, 2.04, 0.04)
    v4 = np.column_stack([np.full(len(t4), 1.0), np.zeros((len(t4), 2))])
    unchanged_input = dict(t=t4.copy(), v=v4.copy(), p=t4[:, None] * v4, a=np.zeros_like(v4))
    cases["retimeTurn_unchanged"] = {
        "input": path_to_json(unchanged_input),
        "output": path_to_json(retimeTurn(unchanged_input)),
    }

    t5 = np.linspace(0.0, 6.0, 61)
    v5 = np.column_stack([np.full(len(t5), 0.9), np.zeros((len(t5), 2))])
    cruise_input = dict(t=t5.copy(), v=v5.copy(), p=t5[:, None] * v5, a=np.zeros_like(v5))
    cases["cruiseMiddle_scaled"] = {
        "input": {**path_to_json(cruise_input), "vmax": 2.3},
        "output": path_to_json(cruiseMiddle(cruise_input, 2.3)),
    }
    cases["cruiseMiddle_budget_blocks_all_factors"] = {
        "input": {**path_to_json(cruise_input), "vmax": 0.9},
        "output": path_to_json(cruiseMiddle(cruise_input, 0.9)),
    }

    t6 = np.linspace(0.0, 4.0, 41)
    v6 = np.column_stack([np.ones(len(t6)), np.zeros((len(t6), 2))])
    leg_input = dict(t=t6.copy(), v=v6.copy(), p=t6[:, None] * v6, a=np.zeros_like(v6))
    cases["legClock_lag"] = {
        "input": {"path": path_to_json(leg_input), "age": 1.0, "dt": 0.1, "position": [0.5, 0.0]},
        "output": legClock(leg_input, 1.0, 0.1, np.array([0.5, 0.0])),
    }
    v_slow = np.column_stack([np.full(len(t6), 0.2), np.zeros((len(t6), 2))])
    slow_leg = dict(t=t6.copy(), v=v_slow.copy(), p=t6[:, None] * v_slow, a=np.zeros_like(v_slow))
    cases["legClock_slow_returns_age"] = {
        "input": {"path": path_to_json(slow_leg), "age": 1.0, "dt": 0.1, "position": [0.5, 0.0]},
        "output": legClock(slow_leg, 1.0, 0.1, np.array([0.5, 0.0])),
    }
    cases["legClock_zero_dt_returns_age"] = {
        "input": {"path": path_to_json(leg_input), "age": 1.0, "dt": 0.0, "position": [0.5, 0.0]},
        "output": legClock(leg_input, 1.0, 0.0, np.array([0.5, 0.0])),
    }

    tt = np.linspace(0.0, 3.0, 31)
    vx = np.column_stack([np.ones(len(tt)), np.zeros((len(tt), 2))])
    vy = np.column_stack([np.zeros(len(tt)), np.ones(len(tt)), np.zeros(len(tt))])
    pvx = dict(t=tt.copy(), v=vx.copy(), p=tt[:, None] * vx, a=np.zeros_like(vx))
    pvy = dict(t=tt.copy(), v=vy.copy(), p=tt[:, None] * vy, a=np.zeros_like(vy))
    cases["abruptTurn_true"] = {
        "input": {"current": path_to_json(pvy), "previous": path_to_json(pvx), "age": 1.0, "elapsed": 1.0},
        "output": bool(abruptTurn(pvy, pvx, 1.0, 1.0)),
    }
    cases["abruptTurn_false"] = {
        "input": {"current": path_to_json(pvx), "previous": path_to_json(pvx), "age": 1.0, "elapsed": 1.0},
        "output": bool(abruptTurn(pvx, pvx, 1.0, 1.0)),
    }

    cases["obstacleSpeed"] = {
        "input": {"tmfSize": 32, "customBoxes": False},
        "value": float(obstacleSpeed(SimpleNamespace(tmfSize=32, customBoxes=False))),
    }
    cases["obstacleSpeed_custom_capped"] = {
        "input": {"tmfSize": 32, "customBoxes": True},
        "value": float(obstacleSpeed(SimpleNamespace(tmfSize=32, customBoxes=True))),
    }
    cases["modeLimit"] = {"input": {"16": 16, "32": 32}, "value": {"16": float(modeLimit(16)), "32": float(modeLimit(32))}}
    sample_input = dict(t=np.linspace(0.0, 2.0, 9), p=np.column_stack([np.linspace(0.0, 2.0, 9), np.zeros(9), np.zeros(9)]),
                        v=np.tile([1.0, 0.0, 0.0], (9, 1)), a=np.zeros((9, 3)))
    cases["samplePath"] = {
        "input": {"path": path_to_json(sample_input), "t": 0.75, "field": "p"},
        "output": samplePath(sample_input, 0.75, "p").tolist(),
    }
    payload = {
        "source": {
            "old_modules": ["flight/navigation/rmuc2027_path_timing.py", "flight/navigation/rmuc2027_avoid.py (modeLimit/cruise_limit)"],
            "old_tests": [
                "flight/test/test_rmuc2027_tmf_audit.py::test_last_turn_ends_at_low_speed_with_thrust_margin",
                "flight/test/test_rmuc2027_dynamic.py",
                "flight/test/test_rmuc2027_route_geometry.py",
            ],
            "note": "A1 onboard/navigation/trajectory was not present at generation time; old_navigation functions only; no new C++ output.",
        },
        "cases": cases,
    }
    (FIXTURES / "path_timing_golden.json").write_text(json.dumps(jsonable(payload), ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print("wrote path_timing_golden.json")


def error_result(fn):
    try:
        return {"result": jsonable(fn())}
    except Exception as exc:
        return {"error": f"{type(exc).__name__}: {exc}"}


def write_route_waypoint_goldens() -> None:
    flat_plan = dict(
        name="flat", terrain="flat", team="blue", start=dict(x=0, y=0, yaw=30),
        points=[dict(x=1, y=1, h=0.8, speed=1.0, hold=0)], target=None,
        radar=dict(x=6.0, y=2.5, z=1.3, yaw=180.0),
    )
    uc_plan = dict(
        name="uc", team="red", tmf_size=16, radar_board=True,
        points=[dict(x=1, y=2, h=0.5, speed=1.0, hold=0)],
    )
    payload = {
        "source": {
            "old_modules": [
                "flight/mission/rmuc2027_route.py",
                "flight/mission/rmuc2027_waypoint_file.py",
                "flight/mission/rmuc2027_flat_plan.py (readRoute flat path)",
                "flight/mission/rmuc2027_waypoints.py (loadPlan)",
            ],
            "old_tests": [
                "flight/test/test_rmuc2027_waypoints.py",
                "flight/test/test_rmuc2027_route_geometry.py",
                "flight/test/test_rmuc2027_flight.py::test_task_parity",
            ],
            "note": "A1 target module not present at generation time; golden only.",
        },
        "guidanceMode": [
            {"plan": plan, "mode": guidanceMode(plan)}
            for plan in ({}, {"manual": True}, {"crossing": [{"x": 1}]}, {"moving": 1})
        ],
        "inputs": {
            "flat_plan": flat_plan,
            "uc_plan": uc_plan,
            "route_package_27uc_waypoints": dict(
                schema="boom-birds.route.v1", terrain="27uc",
                mission=routePackage("27uc", uc_plan)["mission"], guidance="waypoints",
            ),
        },
        "loadPlan_inputs": {},
        "routePackage_flat": routePackage("flat", flat_plan),
        "routePackage_27uc": routePackage("27uc", uc_plan),
        "readRoute_27uc": list(readRoute(routePackage("27uc", uc_plan))),
        "readRoute_flat": list(readRoute(routePackage("flat", flat_plan))),
        "waypointOptions": {
            "default": waypointOptions(routePackage("27uc", uc_plan)["mission"]),
            "moving": waypointOptions(routePackage("27uc", dict(uc_plan, moving=1))["mission"]),
            "crossing": waypointOptions(routePackage("27uc", dict(uc_plan, crossing=[{"x": 1}]))["mission"]),
            "experiment": waypointOptions(
                routePackage("27uc", uc_plan)["mission"],
                experiment={"fault": 2, "gap": 2.2},
            ),
        },
        "waypointOptions_errors": {
            "attack_without_experiment": error_result(lambda: waypointOptions({"attack": True})),
            "invalid_observation": error_result(lambda: waypointOptions({"observe": "base", "observe_side": "red"})),
            "invalid_guidance": error_result(lambda: waypointOptions({"guidance": "unknown"})),
        },
        "loadPlan": {},
    }
    plans = {
        "valid": dict(name="东线", fault=0, gap=2.2, points=[
            dict(x=-1.4, y=4.0, h=0.58, speed=1.2, hold=0.0),
            dict(x=1.6, y=4.0, h=0.65, speed=1.1, hold=0.0),
            dict(x=2.0, y=4.3, h=0.55, speed=0.9, hold=0.5),
        ]),
        "flat_spacing_below_025": dict(name="东线", fault=0, gap=2.2, points=[
            dict(x=-1.4, y=4.0, h=0.58, speed=1.2, hold=0.0),
            dict(x=1.6, y=4.0, h=0.65, speed=1.1, hold=0.0),
            dict(x=1.7, y=4.1, h=0.55, speed=0.9, hold=0.5),
        ]),
        "obstacle_flag": dict(name="障碍", fault=0, gap=0.5, obstacle=True, points=[
            dict(x=3.0, y=0.0, h=0.5, speed=1.0, hold=0.0),
            dict(x=4.0, y=0.0, h=0.5, speed=1.0, hold=0.0),
        ]),
        "missing_name": dict(fault=0, gap=1.0, points=[dict(x=1.0, y=2.0, h=0.5, speed=1.0, hold=0.0)]),
        "bad_fault": dict(name="bad", fault=2, gap=1.0, points=[dict(x=1.0, y=2.0, h=0.5, speed=1.0, hold=0.0)]),
        "too_many_points": dict(name="many", fault=0, gap=1.0, points=[
            dict(x=float(i), y=0.0, h=0.5, speed=1.0, hold=0.0) for i in range(13)
        ]),
    }
    payload["loadPlan_inputs"] = plans
    full_package = dict(
        schema="boom-birds.route.v1", terrain="27uc",
        mission=routePackage("27uc", uc_plan)["mission"], guidance="waypoints",
    )
    (FIXTURES / "input_route_package_27uc.json").write_text(
        json.dumps(full_package, ensure_ascii=False), encoding="utf-8"
    )
    for name, plan in plans.items():
        (FIXTURES / ("input_loadPlan_" + name + ".json")).write_text(
            json.dumps(plan, ensure_ascii=False), encoding="utf-8"
        )
    with tempfile.TemporaryDirectory() as directory:
        for name, plan in plans.items():
            path = Path(directory) / (name + ".json")
            path.write_text(json.dumps(plan), encoding="utf-8")
            payload["loadPlan"][name] = error_result(lambda path=path: loadPlan(path))
    (FIXTURES / "route_waypoint_golden.json").write_text(
        json.dumps(jsonable(payload), ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    print("wrote route_waypoint_golden.json")


def write_waypoint_mission_golden() -> None:
    spec = dict(
        name="东线", fault=0, gap=2.2,
        points=[
            dict(x=-1.4, y=4.0, h=0.58, speed=1.2, hold=0.0),
            dict(x=1.6, y=4.0, h=0.65, speed=1.1, hold=0.0),
            dict(x=1.7, y=4.1, h=0.55, speed=0.9, hold=0.5),
        ],
    )
    mission = WaypointMission(spec)
    navigation = TimedNavigator(None, None)
    snapshots = []

    def tick(m, nav, t):
        nav.lastFlow = nav.lastAlt = nav.lastFix = t
        m.step(t, nav, True, True, 0.58)

    def snap(label, m, nav, t=None):
        entry = {
            "label": label,
            "stamp": None if t is None else float(t),
            "stage": m.stage,
            "index": int(m.index),
            "deadline": float(m.deadline),
            "cruise": float(m.cruise),
            "targetZ": float(m.targetZ),
            "fault": None if m.fault is None else float(m.fault),
            "finalLeg": bool(m.finalLeg),
            "returning": bool(m.returning),
            "goal": [float(v) for v in m.goal],
            "approach": [float(v) for v in m.approach],
            "home": [float(v) for v in m.home],
            "status": [[float(row[0]), str(row[1]), str(row[2])] for row in m.status],
        }
        if t is not None:
            target, cap, heading = m.reference(t)
            entry["reference"] = {
                "target": [float(v) for v in target],
                "cap": float(cap),
                "heading": float(heading),
            }
            entry["control"] = [float(v) for v in m.control(t, nav, up=np.array([0.0, 0.0, 1.0]))]
        snapshots.append(jsonable(entry))

    def at_goal(m, nav):
        nav.pos = np.r_[m.goal, m.targetZ]
        nav.vel[:] = 0.0

    tick(mission, navigation, 1.0)
    snap("after_takeoff_tick_1.0", mission, navigation, 1.0)
    navigation.lastVio = navigation.lastCoupled = 3.5
    navigation.pos[2] = mission.cruise
    navigation.vioReady = True
    tick(mission, navigation, 3.5)
    snap("after_tick_3.5", mission, navigation, 3.5)
    for i, t in enumerate((6.0, 9.0, 10.0)):
        at_goal(mission, navigation)
        tick(mission, navigation, t)
        snap(f"after_waypoint_{i + 1}_tick_{t}", mission, navigation, t)
    tick(mission, navigation, 10.51)
    snap("after_waypoint_3_resume_tick_10.51", mission, navigation, 10.51)
    for i, t in ((1, 11.0), (0, 13.0)):
        at_goal(mission, navigation)
        tick(mission, navigation, t)
        snap(f"back_entry_{i}_tick_{t}", mission, navigation, t)
    navigation.pos[:2] = mission.approach
    tick(mission, navigation, 15.0)
    snap("approach_tick_15.0", mission, navigation, 15.0)
    navigation.pos[:2] = mission.home
    navigation.lastTag = 17.0
    tick(mission, navigation, 17.0)
    snap("home_tick_17.0", mission, navigation, 17.0)
    navigation.lastTag = 17.51
    tick(mission, navigation, 17.51)
    snap("align_tick_17.51", mission, navigation, 17.51)
    navigation.lastTag = 20.0
    mission.step(20.0, navigation, True, True, 0.04)
    snap("descend_tick_20.0", mission, navigation, 20.0)
    tick(mission, navigation, 20.4)
    snap("touch_tick_20.4", mission, navigation, 20.4)
    tick(mission, navigation, 21.0)
    snap("cut_tick_21.0", mission, navigation, 21.0)
    mission.step(22.0, navigation, False, False, float("nan"))
    snap("complete_tick_22.0", mission, navigation)
    payload = {
        "source": {
            "old_module": "flight/mission/rmuc2027_waypoints.py::WaypointMission (with scripts.rmuc2027_braking.TimedNavigator)",
            "old_test": "flight/test/test_rmuc2027_waypoints.py::test_no_fault_visits_all_points_before_retracing_and_waits_for_px4 (lines 48-86)",
            "note": "A1 onboard/navigation/trajectory not present at generation time; golden only. Values are old Python state, reference() and control() outputs at deterministic ticks.",
        },
        "plan": spec,
        "snapshots": snapshots,
    }
    (FIXTURES / "waypoint_mission_golden.json").write_text(
        json.dumps(jsonable(payload), ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    print("wrote waypoint_mission_golden.json")


def write_waypoint_semantics_golden() -> None:
    """旧 WaypointMission/FlightSession 的非完整航次语义：guard、提前返航、取消、超时、意外上锁。"""
    import tempfile
    from navigation.rmuc2027_session import FlightSession

    test_path = FLIGHT / "test" / "test_rmuc2027_waypoints.py"
    spec = importlib.util.spec_from_file_location("old_test_rmuc2027_waypoints", test_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    payload = {
        "source": {
            "old_modules": [
                "flight/mission/rmuc2027_waypoints.py (WaypointMission)",
                "flight/test/test_rmuc2027_waypoints.py (plan/launch/at_goal/tick helpers)",
                "flight/navigation/rmuc2027_session.py (FlightSession)",
            ],
            "old_tests": [
                "flight/test/test_rmuc2027_waypoints.py::test_no_fault_visits_all_points_before_retracing_and_waits_for_px4",
                "flight/test/test_rmuc2027_waypoints.py::test_early_return_brakes_before_retracing_only_visited_points",
                "flight/test/test_rmuc2027_waypoints.py::test_cancel_before_arming",
                "flight/test/test_rmuc2027_waypoints.py::test_loss_and_timeouts_are_not_completion",
            ],
            "note": "old values are actual Python runs; new_contract strings are mapping notes, not old outputs.",
        },
        "plan": module.plan(),
        "guardBlocked": {},
        "earlyReturn": {},
        "cancelBeforeArm": {},
        "timeouts": {},
        "unexpectedDisarm": {},
    }

    def reference_summary(mission, t):
        target, cap, heading = mission.reference(t)
        return {
            "target": [float(target[0]), float(target[1])],
            "cap": float(cap),
            "heading": float(heading),
            "stage": mission.stage,
            "index": int(mission.index),
            "returning": bool(mission.returning),
            "finalLeg": bool(mission.finalLeg),
        }

    # guardBlocked 对照：隔离旧 turning 影响；旧 Guard 通过 speedGuard=0/tofBrake 暂停。
    guard_mission, guard_nav = module.launch(module.plan())
    guard_mission.course = None
    guard_mission.turning = False
    guard_mission.holdAngle = False
    guard_mission.speedGuard = None
    guard_mission.tofBrake = False
    payload["guardBlocked"]["oldUnblocked"] = reference_summary(guard_mission, 4.0)
    guard_mission.speedGuard = 0.0
    guard_mission.tofBrake = True
    payload["guardBlocked"]["oldGuarded"] = reference_summary(guard_mission, 4.0)
    payload["guardBlocked"]["newContract"] = {
        "guardBlocked": True,
        "targetPositionEnuM": "current navigation position (if finite; else phase target)",
        "maxCommandSpeedMps": "unchanged phase speed (takeoff/transit/hold/return)",
        "landingPhases": "guardBlocked ignored",
        "classification": "expected_difference: old keeps target goal and sets cap=0; new holds current nav and keeps phase cap",
    }

    # 坐标约定旧证据：旧 WaypointMission 直接使用 plan x/y 作为场地 ENU 绝对坐标（home 不叠加）。
    valid_plan = dict(name="东线", fault=0, gap=2.2, points=[
        dict(x=-1.4, y=4.0, h=0.58, speed=1.2, hold=0.0),
        dict(x=1.6, y=4.0, h=0.65, speed=1.1, hold=0.0),
        dict(x=2.0, y=4.3, h=0.55, speed=0.9, hold=0.5),
    ])
    coord_mission, _ = module.launch(valid_plan)
    coord_ref = reference_summary(coord_mission, 3.5)
    payload["coordinateConvention"] = {
        "oldHome": [float(coord_mission.home[0]), float(coord_mission.home[1])],
        "oldHomeYaw": float(coord_mission.homeYaw),
        "oldWaypoint0Target": coord_ref["target"],
        "oldWaypoint0TargetZ": float(coord_mission.targetZ),
        "oldPointsRaw": [[float(p["x"]), float(p["y"])] for p in valid_plan["points"]],
        "note": "old target equals raw plan x/y; A1 routePlanFromWaypointPlan was fixed by lead to absolute ENU (x, y, home.z+h) and is locked by MigrationParityTest.WaypointPlanAbsoluteCoordinateMappingMatchesOldGolden.",
    }

    # 提前返航（旧 returnFile/RTL）：返航制动后逆序经过已访问航点；新 requestLand 立即 Landing(home)。
    early_mission, early_nav = module.launch(module.plan(3))
    for stamp in (5.0, 8.0):
        module.at_goal(early_mission, early_nav)
        module.tick(early_mission, early_nav, stamp)
    early_nav.pos[:2] = 0.5 * (early_mission.origin + early_mission.goal)
    early_nav.vel[0] = 1.2
    early_nav.lastVio = early_nav.lastCoupled = 9.0
    with tempfile.TemporaryDirectory() as directory:
        early_mission.returnFile = Path(directory) / "return.request"
        early_mission.returnFile.touch()
        module.tick(early_mission, early_nav, 9.0)
        payload["earlyReturn"]["oldAtBrake"] = reference_summary(early_mission, 9.0)
        payload["earlyReturn"]["oldAtBrake"]["events"] = [event for _, event, _ in early_mission.status[-3:]]
        early_nav.vel[:] = 0.0
        module.tick(early_mission, early_nav, 9.6)
        payload["earlyReturn"]["oldAfterBrake"] = reference_summary(early_mission, 9.6)
        payload["earlyReturn"]["oldAfterBrake"]["events"] = [event for _, event, _ in early_mission.status[-4:]]
    payload["earlyReturn"]["newContract"] = {
        "requestLand": "Active non-landing -> Landing target home docking=true immediately; no reverse-waypoint retrace",
        "classification": "expected_difference: old returnFile is RTL/retrace; new requestLand is Land; old return path is modeled by automatic Return at end",
    }

    # 取消（旧 returnFile 在解锁前）：abort/rtl_before_arm；新 player 无 boot/pre-arm，取消由调用方 fail()。
    with tempfile.TemporaryDirectory() as directory:
        signal = Path(directory) / "return.request"
        signal.touch()
        cancel_mission = module.WaypointMission(module.plan(), signal)
        cancel_nav = module.TimedNavigator(None, None)
        cancel_mission.step(0.1, cancel_nav, False, False, 0.05)
        payload["cancelBeforeArm"] = {
            "oldStage": cancel_mission.stage,
            "oldReason": cancel_mission.reason,
            "oldStatus": [[float(row[0]), str(row[1]), str(row[2])] for row in cancel_mission.status],
            "newContract": "player has no boot/pre-arm state; begin() starts Active/Takeoff; caller fail('mission_cancelled') latches Failed. Old rtl_before_arm is caller-level.",
        }

    # 超时/失败（旧 player 内含 leg_limit/deadline；新 player 无定时器，由 runtime/调用方 fail()）。
    timeout_mission, timeout_nav = module.launch(module.plan())
    module.tick(timeout_mission, timeout_nav, 50.0)
    payload["timeouts"]["waypointTimeout"] = {
        "oldStage": timeout_mission.stage,
        "oldReason": timeout_mission.reason,
    }
    timeout_mission2, timeout_nav2 = module.launch(module.plan())
    module.tick(timeout_mission2, timeout_nav2, 242.0)
    payload["timeouts"]["missionTimeout"] = {
        "oldStage": timeout_mission2.stage,
        "oldReason": timeout_mission2.reason,
    }
    payload["timeouts"]["newContract"] = (
        "TrajectoryReferencePlayer has no leg/mission timeout timer; caller must fail('waypoint_timeout') "
        "or fail('mission_timeout'), which latches Failed and is sticky."
    )

    # 会话意外上锁：旧 FlightSession 在执行中 armed=false 即闭锁；新 player 只在 Landing/WaitDisarm 检查，
    # 执行中上锁由 FlightSession/MissionManager 负责。
    session = FlightSession()
    session.checkStamp(1.0)
    session.lastStamp = 1.0
    session.observeControl(True, True, None)
    session.observeControl(False, True, None)
    payload["unexpectedDisarm"] = {
        "oldSession": {
            "state": session.state,
            "phase": session.phase,
            "reason": session.reason,
        },
        "oldMissionStage": "out (mission step itself does not latch on armed flag)",
        "newContract": (
            "TrajectoryReferencePlayer only fails unexpected_disarm in Landing/WaitDisarm when sessionActive; "
            "executing-segment disarm latch remains FlightSession/MissionManager responsibility."
        ),
    }

    (FIXTURES / "waypoint_semantics_golden.json").write_text(
        json.dumps(jsonable(payload), ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    print("wrote waypoint_semantics_golden.json")

# ---------------------------------------------------------------------------
# 5. Old replay input interpretation (new format compatibility pending D)
# ---------------------------------------------------------------------------
def write_old_replay_sample() -> None:
    test_path = FLIGHT / "test" / "test_rmuc2027_flight.py"
    spec = importlib.util.spec_from_file_location("old_test_rmuc2027_flight", test_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    frames = [module.measurement(t) for t in (1.0, 1.04, 1.08, 1.12)]
    lines = [json.dumps(row, allow_nan=False) for row in frames]
    write_text("old_replay_frames.jsonl", lines)
    header = "stamp,attitude_r00,attitude_r01,attitude_r02,attitude_r10,attitude_r11,attitude_r12,attitude_r20,attitude_r21,attitude_r22,armed,offboard,landed,imu_rows,last_imu_stamp,last_imu_gx,last_imu_gy,last_imu_gz,last_imu_ax,last_imu_ay,last_imu_az"
    rows = [header]
    for row in frames:
        telemetry = px4Telemetry(
            row["stamp"], row["attitude_wxyz"], row["imu_frd"], armed=row["armed"], offboard=row["offboard"],
            landed=row.get("landed"),
        )
        last_imu = np.asarray(telemetry.imu[-1], dtype=float)
        rows.append(
            ",".join(
                [fmt(telemetry.stamp)]
                + [fmt(v) for v in np.asarray(telemetry.attitude, dtype=float).reshape(-1)]
                + [str(int(telemetry.armed)), str(int(telemetry.offboard)), "" if telemetry.landed is None else str(int(telemetry.landed)),
                   str(len(telemetry.imu)), *[fmt(v) for v in last_imu]]
            )
        )
    write_text("old_replay_telemetry.csv", rows)


# ---------------------------------------------------------------------------
# 6. Provenance
# ---------------------------------------------------------------------------
def write_provenance() -> None:
    import platform
    import subprocess

    try:
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
    except Exception as exc:
        head = f"unknown ({exc})"
    lines = [
        "Parity golden provenance (generated from legacy Python, read-only).",
        "Repository: " + str(REPO),
        "Old baseline HEAD: " + head,
        "Generator: companion/ros2_ws/tools/migration_parity/generate_parity_golden.py",
        "Generation command:",
        "  cd /home/waterc/workspace/Boom_Birds/companion/ros2_ws",
        "  .venv/bin/python -B tools/migration_parity/generate_parity_golden.py",
        "Runtime: " + sys.version.split()[0] + " numpy=" + np.__version__ + " platform=" + platform.platform(),
        "Source files used (old implementation):",
        "  flight/perception/rmuc2027_tmf8829.py (Sensor, FOV_DEG, MAX_RANGE, SAMPLE_HZ)",
        "  flight/perception/rmuc2027_tof_input.py (TofFrame, TofInput._depth/_capture/_observe, project)",
        "  flight/navigation/rmuc2027_session.py (FlightSession.checkStamp/observeControl/taskPhase/trackPhase/fail)",
        "  src/boom_birds_control/boom_birds_control/velocity_guidance.py (VelocityGuidance.observe/calculate, velocityToNed)",
        "  src/boom_birds_control/boom_birds_control/px4_frames.py (TypeMask.forMode)",
        "  flight/navigation/rmuc2027_path_timing.py (retimeDock/retimeTurn/cruiseMiddle/legClock/abruptTurn/obstacleSpeed/samplePath)",
        "  flight/navigation/rmuc2027_avoid.py (modeLimit/cruise_limit)",
        "  flight/mission/rmuc2027_route.py (guidanceMode/routePackage/readRoute/waypointOptions)",
        "  flight/mission/rmuc2027_waypoints.py (WaypointMission/loadPlan)",
        "  flight/test/test_rmuc2027_waypoints.py (plan/launch/at_goal/tick helpers for waypoint_mission_golden.json and waypoint_semantics_golden.json)",
        "  flight/onboard/rmuc2027_onboard.py (px4Telemetry)",
        "  flight/test/test_rmuc2027_flight.py (measurement helper)",
        "Old tests referenced in JSON metadata: see path_timing_golden.json/route_waypoint_golden.json/waypoint_mission_golden.json/waypoint_semantics_golden.json.",
        "Note: old outputs are real runs; columns named new_expect/expectation are test expectations, not old outputs.",
    ]
    write_text("PROVENANCE.txt", lines)


def main() -> int:
    write_tmf_geometry()
    write_tmf_decode()
    write_tmf_freshness()
    write_guard_cases()
    write_velocity_cases()
    write_velocity_mapper_cases()
    write_session_cases()
    write_path_timing()
    write_route_waypoint_goldens()
    write_waypoint_mission_golden()
    write_waypoint_semantics_golden()
    write_old_replay_sample()
    write_provenance()
    print("done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
