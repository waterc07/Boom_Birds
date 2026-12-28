"""装甲板攻击模式：任务选项、视觉接近锁定状态机与离线评分。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import mission_plan as mp
from rmuc2027_station.score_plan import assess_attack
from mission.rmuc2027_armor import (ARMOR_HEIGHT, ArmorTracker, FRONT_CENTER,
                                    FRONT_FOCAL, enemySide, localizeArmor, plates)
from mission.rmuc2027_waypoints import WaypointMission
from scripts.rmuc2027_braking import ArmorObserver, TimedNavigator


def test_attack_requires_fixed_observation_template():
    p = mp._normalize({"observe": "base", "attack": True})
    assert p["attack"] is True and p["observe"] == "base"
    assert mp._normalize({"observe": "outpost", "attack": True})["attack"] is True
    with pytest.raises(ValueError):
        mp._normalize({"observe": "base", "attack": True, "editable": True})
    with pytest.raises(ValueError):
        mp._normalize({"attack": True})
    with pytest.raises(ValueError):
        mp._normalize({"observe": "base", "attack": 1})


def projected_detection(kind, side, target, pose, lever, score=.9):
    """从目标板心和位姿反投影出与检测框同中心的合成检测。"""
    rotation = Rotation.from_euler('ZYX', pose[3:6]).as_matrix()
    body = rotation.T @ (np.asarray(target) - pose[:3]) - lever
    u = FRONT_CENTER[0] - FRONT_FOCAL * body[1] / body[0]
    v = FRONT_CENTER[1] - FRONT_FOCAL * body[2] / body[0]
    distance = float(np.linalg.norm(target - (pose[:3] + rotation @ lever)))
    height = FRONT_FOCAL * ARMOR_HEIGHT[kind] / distance
    width = height * 1.2
    return dict(kind=kind, side=side,
                box=[float(u - width / 2), float(v - height / 2), float(width), float(height)],
                score=score)


def mission_at_last_point(kind='base'):
    m = WaypointMission(mp._normalize({"observe": kind, "attack": True}))
    n = TimedNavigator(None, None)

    def tick(t):
        n.lastFlow = n.lastAlt = n.lastFix = n.lastVio = n.lastCoupled = t
        m.step(t, n, True, True, .58)

    def goal(t, yaw=None):
        n.pos = np.r_[m.goal, m.targetZ]
        n.vel[:] = 0
        if yaw is not None:
            n.yaw = np.deg2rad(yaw)
        tick(t)

    tick(1.)
    n.lastVio = n.lastCoupled = 3.5
    n.pos[2] = m.cruise
    n.vioReady = True
    tick(3.5)
    goal(5.)
    goal(7., m.points[m.index].get("yaw"))
    return m, n, tick


def test_armor_localization_uses_detection_pose_and_fixed_size():
    center = plates('base', 'red')[0]['center']
    pose = np.array([-10.55, -.12, 1.39, 2.96, 0., 0.])
    lever = np.array([.0560841269, .0333287127, .0191185648])
    detection = projected_detection('base', 'red', center, pose, lever)
    fix = localizeArmor(detection, pose, lever, 'base', 'red', 4.2)
    assert fix is not None
    assert np.allclose(fix['center'], center, atol=1e-6)
    assert fix['stamp'] == 4.2
    assert localizeArmor(detection, pose, lever, 'base', 'blue', 4.2) is None
    assert localizeArmor(detection, pose, lever, 'outpost', 'red', 4.2) is None
    assert localizeArmor({**detection, 'box': [0., 0., 0., 20.]}, pose, lever,
                         'base', 'red', 4.2) is None


def test_armor_tracker_locks_after_one_localized_detection():
    center = plates('base', 'red')[0]['center']
    pose = np.array([-10.55, -.12, 1.39, 2.96, 0., 0.])
    lever = np.array([.0560841269, .0333287127, .0191185648])
    detection = projected_detection('base', 'red', center, pose, lever)
    tracker = ArmorTracker('base', 'red')
    assert tracker.update(4.2, [detection], pose, lever)
    assert tracker.hits == 1 and tracker.locked is True
    assert tracker.update(4.45, [detection], pose, lever)
    assert tracker.hits == 2 and tracker.locked is True
    assert tracker.fresh(4.6)
    assert not tracker.fresh(5.1)


def test_approach_detection_switches_to_tracking_attack():
    m, n, tick = mission_at_last_point('base')
    assert m.stage == 'out' and m.index == 1

    center = plates('base', 'red')[0]['center']
    pose = np.r_[n.pos, n.yaw, 0., 0.]
    lever = np.array([.0560841269, .0333287127, .0191185648])
    detection = projected_detection('base', 'red', center, pose, lever)

    assert m.observeArmor(7.2, [detection], pose, lever)
    assert m.armor.locked
    tick(7.25)

    assert m.stage == 'attack' and m.attackPhase == 'track'
    assert m.attackStart == pytest.approx(7.25)
    assert m.attackSpeed == pytest.approx(m.speed)
    assert np.allclose(m.goal, center[:2], atol=.02)
    assert not hasattr(m, 'attackBack')
    assert not any(e[1] == 'attack_runup' for e in m.status)
    assert any(e[1] == 'attack_start' for e in m.status)
    assert np.isfinite(m.control(7.3, n, up=np.array([0., 0., 1.]))).all()

    moved = center + np.array([0., .05, 0.])
    moved_det = projected_detection('base', 'red', moved, pose, lever)
    assert m.observeArmor(7.35, [moved_det], pose, lever)
    tick(7.4)
    assert np.allclose(m.goal, m.armor.fix['center'][:2], atol=1e-9)


def test_attack_without_detection_does_not_start():
    m, n, tick = mission_at_last_point('base')
    tick(10.)
    tick(12.2)
    assert m.stage != 'attack'
    assert not any(e[1] in ('attack', 'attack_start', 'attack_runup') for e in m.status)
    assert m.status[-1][1] in ('back_entry', 'out')


def test_observation_only_mission_has_no_armor_tracker():
    m = WaypointMission(mp._normalize({"observe": "base"}))
    assert m.armor is None
    assert m.observeArmor(1., [], [0., 0., 1., 0., 0., 0.], np.zeros(3)) is None


def write_score(path, rows):
    (path/"field.json").write_text(json.dumps({"motion": {"outpost": 1, "stops": [180., 180.]}}))
    keys = ["t", "tx", "ty", "tz", "tvx", "tvy", "tvz"]
    lines = [",".join(keys)] + [",".join(str(r[k]) for k in keys) for r in rows]
    (path/"track.csv").write_text("\n".join(lines) + "\n")


@pytest.mark.parametrize("speed,note,ok", [(3.6, "ok", 1), (2.9, "too_slow", 0)])
def test_truth_attack_verdict_uses_precontact_speed(tmp_path, speed, note, ok):
    rows = [dict(t=.9, tx=-11.25, ty=0., tz=1.07, tvx=-speed, tvy=0., tvz=0.),
            dict(t=1., tx=-11.46, ty=.0, tz=1.07, tvx=0., tvy=0., tvz=0.)]
    write_score(tmp_path, rows)
    row = {}
    assess_attack(row, {"observe": "base", "attack": True}, {"attack_start": .5}, rows, tmp_path, tmp_path)
    assert row["attack_ok"] == ok and row["attack_note"] == note
    assert row["attack_speed_mps"] == pytest.approx(speed)


def test_truth_attack_without_impact_is_not_success(tmp_path):
    rows = [dict(t=.9, tx=-8., ty=0., tz=1.07, tvx=-3.6, tvy=0., tvz=0.)]
    write_score(tmp_path, rows)
    row = {}
    assess_attack(row, {"observe": "base", "attack": True}, {"attack_start": .5}, rows, tmp_path, tmp_path)
    assert row["attack_ok"] == 0 and row["attack_note"] == "no_impact"
    assert row["success"] == 0


def test_attack_verdict_reports_not_started(tmp_path):
    row = {}
    assess_attack(row, {"observe": "base", "attack": True}, {}, [], tmp_path, tmp_path)
    assert row["attack_ok"] == 0 and row["attack_note"] == "not_started"
    assert row["success"] == 0


def test_process_image_appends_armor_detection():
    from navigation.rmuc2027_navigation import FrontInput, processImage
    capture = (1., np.array([0., 0., 1., 0., 0., 0.]), np.zeros(3), np.zeros(4), None)
    m, _, _ = mission_at_last_point()
    observer = ArmorObserver(m, np.zeros(3))
    result = processImage(FrontInput(), np.zeros((480, 640, 3), np.uint8), capture,
                          None, None, None, detector=observer.detector())
    assert result[3] is None and isinstance(result[4], list)


def active_observation():
    m, n, tick = mission_at_last_point()
    pose = np.r_[n.pos, n.yaw, 0., 0.]
    lever = np.array([.0560841269, .0333287127, .0191185648])
    detection = projected_detection('base', 'red', plates('base', 'red')[0]['center'], pose, lever)
    observer = ArmorObserver(m, lever)
    observer.receive(7.23, (7.2, pose), [detection])
    tick(7.25)
    assert m.stage == 'attack'
    return m, n, observer, pose, detection


@pytest.mark.parametrize('stamp', [7.1, 7.2, 7.5, np.nan, np.inf])
def test_invalid_capture_does_not_extend_observation(stamp):
    m, _, observer, pose, detection = active_observation()
    observer.receive(7.3, (stamp, pose), [detection])
    assert m.armor.last == 7.2 and m.armor.seen == 1


@pytest.mark.parametrize('failure', ['empty', 'late', 'vio', 'flow', 'alt', 'unlock', 'offboard', 'stall'])
def test_observation_gap_and_session_faults(failure):
    from types import SimpleNamespace
    from navigation.rmuc2027_flight import WaypointFlight
    from navigation.rmuc2027_navigation import Telemetry

    m, n, observer, pose, detection = active_observation()
    def advance(data, down):
        t = data.stamp
        n.lastVio = n.lastFlow = n.lastAlt = t
        if failure in ('vio', 'flow', 'alt'):
            setattr(n, 'last'+failure.title(), t-1.)
        if failure == 'unlock':
            n.locked = False
        if failure == 'late' and t >= 7.81:
            observer.receive(t, (t-.01, pose), [detection])
        else:
            observer.receive(t, (t-.01, pose), [])
        m.step(t, n, data.armed, data.offboard, .58)

    flight = WaypointFlight(SimpleNamespace(mission=m, advance=advance,
                                             finish=lambda d, _: m.control(d.stamp, n, up=np.eye(3)[2])))
    def cycle(t, offboard=True):
        return flight.cycle(Telemetry(t, np.eye(3), None, True, offboard), {})
    flight.observeControl(True, True, False)
    flight.lastStamp = 7.25
    if failure == 'stall':
        with pytest.raises(ValueError, match='interrupted'):
            cycle(7.41)
        expected = 'telemetry_stall'
    elif failure in ('empty', 'late'):
        for t in (7.35, 7.45, 7.55, 7.65, 7.75):
            assert cycle(t) is not None
        assert cycle(7.81) is not None
        assert flight.state == 'EXECUTING' and m.stage == 'attack'
        assert m.armor.last == pytest.approx(7.8 if failure == 'late' else 7.2)
        return
    else:
        assert cycle(7.35, failure != 'offboard') is None
        expected = 'offboard_lost' if failure == 'offboard' else 'observation_interrupted'
    assert (flight.state, flight.reason) == ('FAULT_LATCHED', expected)
    assert cycle(7.9) is None
    assert flight.reason == expected


def test_shock_requires_fresh_height_and_clears_observation():
    m, n, observer, pose, detection = active_observation()
    m.beginShock(7.3, n, 'impact')
    observer.receive(7.32, (7.29, pose), [detection])
    assert m.armor.fix is None and not m.armor.locked and not m.crossChecked
    m.shockQuiet = True
    for t in (7.5, 7.8, 8., 9.31):
        n.lastFlow, n.lastAlt = t, 7.2
        m.stabilizeStep(t, n)
    assert m.stage == 'abort' and m.reason == 'shock_aiding_timeout'


@pytest.mark.parametrize('log,passed', [
    (None, 0),
    ('{', 0),
    ('{"state":"RECOVERING"}', 0),
    ('{"state":"FAULT_LATCHED","reason":"offboard_lost"}\n'
     '{"state":"COMPLETE","reason":"landed_disarmed"}', 0),
    ('{"state":"COMPLETE","reason":"landed_disarmed"}', 1),
])
def test_plate_score_cannot_override_session(tmp_path, log, passed):
    rows = [dict(t=.9, tx=-11.25, ty=0., tz=1.07, tvx=-3.6, tvy=0., tvz=0.),
            dict(t=1., tx=-11.46, ty=0., tz=1.07, tvx=0., tvy=0., tvz=0.)]
    write_score(tmp_path, rows)
    if log is not None:
        (tmp_path/'session.jsonl').write_text(log)
    row = dict(success=1, pass_30=1, wall_pass_30=1)
    assess_attack(row, {"observe": "base", "attack": True}, {"attack_start": .5}, rows, tmp_path, tmp_path)
    assert row['attack_ok'] == 1
    assert row['success'] == row['success_30'] == row['wall_success_30'] == passed
