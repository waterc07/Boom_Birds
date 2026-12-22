#!/usr/bin/env python3
"""Audit one completed 27UC SIH run from its PX4 ULog. Never connects to PX4."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

# PX4 msg/versioned/VehicleStatus.msg at 15bc5709
ARMED, DISARMED, OFFBOARD, LAND_REASON = 2, 1, 14, 6
HOME = np.array([1.03237595, 1.03237595, 1.8448983])
C, S = np.cos(np.deg2rad(135.)), np.sin(np.deg2rad(135.))
WORLD = np.array([[C, S, 0.], [S, -C, 0.], [0., 0., -1.]])
PARAMS = set("""
    SYS_AUTOSTART MAV_SYS_ID EKF2_GPS_CTRL SENS_EN_GPSSIM EKF2_RNG_CTRL SIH_DISTSNSR_EN
    EKF2_EV_CTRL EKF2_OF_CTRL EKF2_HGT_REF EKF2_BARO_CTRL SENS_EN_BAROSIM COM_OF_LOSS_T
    COM_DISARM_LAND COM_DISARM_PRFLT SIH_LOC_LAT0 SIH_LOC_LON0 SIH_LOC_H0 SIH_LOC_YAW0
    SIH_MASS SIH_T_MAX SIH_VEHICLE_TYPE MPC_THR_HOVER
""".split())
GNSS_FLAGS = ["cs_gnss_pos", "cs_gnss_vel", "cs_gnss_yaw", "cs_gps_hgt"]


def first(data, key, expected, after=-1):
    for stamp, value in zip(data.get("timestamp", []), data.get(key, [])):
        if after is not None and stamp > after and value == expected:
            return int(stamp)
    return None


def interval(data, start, stop):
    if start is None or "timestamp" not in data:
        return []
    stamps = data["timestamp"].astype(np.int64)
    end = stamps[-1] if stop is None else stop
    # Carry the previous value into the interval; these are event-driven topics.
    lo = max(int(np.searchsorted(stamps, start, side="right")) - 1, 0)
    return np.arange(lo, np.searchsorted(stamps, end))


def held(data, key, value, start, stop):
    idx = interval(data, start, stop)
    if not len(idx) or key not in data or data["timestamp"][idx[0]] > start:
        return None
    return bool(np.all(data[key][idx] == value))


def seconds(stamp):
    return None if stamp is None else stamp / 1e6


def runHome(run):
    """旧批次未记录机型时沿用当时的停机板原点。"""
    path = run / "airframe.json"
    if not path.exists():
        return HOME.copy()
    home = np.asarray(json.loads(path.read_text())["dock_world_m"], dtype=float)
    if home.shape != (3,) or not np.isfinite(home).all():
        raise ValueError(f"invalid dock_world_m in {path}")
    return home


def geometry(gt, armed, disarmed, home=None):
    home = HOME if home is None else np.asarray(home, dtype=float)
    if not all(key in gt for key in ("timestamp", "x", "y", "z", "vx", "vy", "vz")):
        return None
    stamps = gt["timestamp"].astype(np.int64)
    ned = np.column_stack([gt[k] for k in ("x", "y", "z")]).astype(float)
    velocity = np.column_stack([gt[k] for k in ("vx", "vy", "vz")]).astype(float)
    if not len(stamps) or not np.isfinite(ned).all() or not np.isfinite(velocity).all():
        return None
    position = home + (ned - ned[0]) @ WORLD.T
    speed = np.linalg.norm(velocity, axis=1)
    horizontal = np.linalg.norm(velocity[:, :2], axis=1)
    height = position[:, 2] - home[2]
    down = velocity[:, 2]

    def at(i):
        return dict(t_s=seconds(int(stamps[i])), ned_m=ned[i].tolist(),
                    xyz_m=position[i].tolist(), v_ned_m_s=velocity[i].tolist(),
                    v_xyz_m_s=(WORLD @ velocity[i]).tolist(), speed_m_s=float(speed[i]),
                    down_m_s=float(down[i]), horizontal_m_s=float(horizontal[i]),
                    error_xy_m=float(np.linalg.norm(position[i, :2] - home[:2])))

    result = dict(home_m=home.tolist(), ned_to_xyz=WORLD.tolist(), origin_ned_m=ned[0].tolist(),
                  ref={k: float(gt[k][0]) for k in ("ref_lat", "ref_lon", "ref_alt")
                       if k in gt and np.isfinite(gt[k][0])}, end=at(-1),
                  max_gap_s=float(np.diff(stamps).max(initial=0) / 1e6),
                  contact=None)
    idx = interval(gt, armed, disarmed)
    if not len(idx):
        return result
    peak = idx[height[idx].argmax()]
    result.update(height_max_m=float(height[peak]), height_max_t_s=seconds(int(stamps[peak])),
                  peak_speed=at(idx[speed[idx].argmax()]), peak_down=at(idx[down[idx].argmax()]))
    if height[peak] < .05:
        return result
    # SIH arrests downward motion at its flat ground. This is a sampled bracket, not a contact switch.
    for i in idx[idx > peak]:
        if (abs(height[i]) <= .04 and down[i-1] > .005 and abs(down[i]) <= .005
                and 0 < stamps[i] - stamps[i-1] <= 60000):
            near = idx[(stamps[idx] >= stamps[i]-250000) & (idx < i)]
            if not len(near):
                continue
            result["contact"] = dict(before=at(i-1), stopped=at(i),
                                     peak_last_250ms=at(near[speed[near].argmax()]),
                                     peak_down_last_250ms=at(near[down[near].argmax()]))
            break
    return result


def inspectLog(path, home=None):
    log = ULog(str(path))
    topics = {entry.name: entry.data for entry in log.data_list if entry.multi_id == 0}
    status = topics.get("vehicle_status", {})
    land = topics.get("vehicle_land_detected", {})
    actuators = topics.get("actuator_armed", {})
    control = topics.get("vehicle_control_mode", {})
    offboard = topics.get("offboard_control_mode", {})
    armed = first(status, "arming_state", ARMED)
    disarmed = first(status, "arming_state", DISARMED, armed)
    takeoff = first(land, "landed", 0, armed)
    ground = first(land, "ground_contact", 1, takeoff)
    landed = first(land, "landed", 1, takeoff)
    reason = None
    if disarmed is not None and "latest_disarming_reason" in status:
        reason = int(status["latest_disarming_reason"][status["timestamp"] == disarmed][0])
    fail = first(status, "failsafe", 1)
    offboardChecks = dict(nav=held(status, "nav_state", OFFBOARD, armed, disarmed),
                          control=held(control, "flag_control_offboard_enabled", 1, armed, disarmed),
                          attitude=held(control, "flag_control_attitude_enabled", 1, armed, disarmed),
                          attitude_setpoints=held(offboard, "attitude", 1, armed, disarmed))
    param = {k: v for k, v in log.initial_parameters.items() if k in PARAMS}
    changes = [(seconds(int(t)), k, v) for t, k, v in log.changed_parameters if k in PARAMS]
    fusion = {}
    for entry in log.data_list:
        if entry.name == "estimator_status_flags":
            fusion[str(entry.multi_id)] = {
                key: bool(np.any(entry.data[key])) if key in entry.data else None for key in GNSS_FLAGS}
    gpsOff = (param.get("EKF2_GPS_CTRL") == 0 and
              not any(k == "EKF2_GPS_CTRL" and v != 0 for _, k, v in changes)
              and bool(fusion) and all(x is False for flags in fusion.values() for x in flags.values()))
    hasFlight = takeoff is not None and (disarmed is None or takeoff < disarmed)
    hasLanding = hasFlight and landed is not None and (disarmed is None or landed <= disarmed)
    motorOff = first(actuators, "armed", 0, armed)
    hasDisarm = (hasLanding and disarmed is not None and motorOff is not None and
                 motorOff >= landed and first(actuators, "armed", 1) is not None)
    events = dict(armed=armed, takeoff=takeoff, ground_contact=ground, landed=landed, disarmed=disarmed,
                  actuator_disarmed=motorOff, failsafe=fail)
    truth = geometry(topics.get("vehicle_local_position_groundtruth", {}), armed, disarmed, home)
    flags = topics.get("failsafe_flags", {})
    zone = interval(flags, armed, disarmed)
    conditions = [k for k, values in flags.items()
                  if k != "timestamp" and not k.startswith("mode_req_") and len(zone) and values[zone].any()]
    return dict(ulog=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                file_corruption=bool(log.file_corruption), dropouts=len(log.dropouts),
                events_s={k: seconds(v) for k, v in events.items()},
                armed=armed is not None, takeoff=hasFlight, landed=hasLanding,
                disarmed=hasDisarm, auto_disarmed=hasDisarm and reason == LAND_REASON,
                disarm_reason=reason, failsafe=fail is not None if "failsafe" in status else None,
                failsafe_conditions_while_armed=conditions,
                offboard_while_armed=all(value is True for value in offboardChecks.values()),
                offboard_checks=offboardChecks, gps_fusion_off=gpsOff, gnss_flags_ever=fusion,
                params=param, param_changes=changes, groundtruth=truth,
                commander=[dict(t_s=seconds(int(m.timestamp)), message=m.message.strip())
                           for m in log.logged_messages if "[commander]" in m.message],
                topic_samples={f"{topic.name}:{topic.multi_id}": len(topic.data["timestamp"])
                               for topic in log.data_list})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    run = parser.parse_args().run.resolve()
    logs = list((run / "root/fs/log").glob("*/*.ulg"))
    if len(logs) != 1 or not logs[0].resolve().is_relative_to(run):
        parser.error(f"expected a single ULog in {run}, got {len(logs)}")
    result = inspectLog(logs[0], home=runHome(run))
    text = json.dumps(result, indent=2, allow_nan=False)
    output = run / "audit.json"
    with output.open("x") as file:
        file.write(text + "\n")
    print(output)


if __name__ == "__main__":
    main()
