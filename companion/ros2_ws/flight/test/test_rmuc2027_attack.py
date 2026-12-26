"""装甲板攻击模式：任务选项、状态机与离线评分。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import mission_plan as mp
from rmuc2027_station.score_plan import assess_attack
from mission.rmuc2027_waypoints import WaypointMission
from scripts.rmuc2027_braking import TimedNavigator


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


def test_attack_returns_to_backoff_then_runs_to_hit():
    m = WaypointMission(mp._normalize({"observe": "base", "attack": True}))
    n = TimedNavigator(None, None)
    def tick(t):
        n.lastFlow = n.lastAlt = n.lastFix = n.lastVio = n.lastCoupled = t
        m.step(t, n, True, True, .58)
    def goal(t, yaw=None):
        n.pos = np.r_[m.goal, m.targetZ]; n.vel[:] = 0
        if yaw is not None: n.yaw = np.deg2rad(yaw)
        tick(t)
    tick(1.); n.lastVio = n.lastCoupled = 3.5; n.pos[2] = m.cruise; n.vioReady = True; tick(3.5)
    goal(5.)
    goal(7., m.points[m.index].get("yaw"))
    tick(10.)
    tick(12.2)
    assert m.stage == "attack" and m.attackPhase == "back"
    assert all(np.isfinite(m.control(12.3, n, up=np.array([0., 0., 1.]))))
    stop = np.array([m.points[-1]['x'], m.points[-1]['y']])
    assert np.linalg.norm(m.attackBack[:2] - stop) == pytest.approx(3.5)
    assert m.attackBack[2] == pytest.approx(m.dockZ + m.points[-1]['h'])
    n.pos = m.attackBack.copy(); n.vel[:] = 0; n.yaw = np.deg2rad(170.); tick(14.)
    assert m.attackPhase == "run"
    assert all(np.isfinite(m.control(14.1, n, up=np.array([0., 0., 1.]))))
    center = m.attackTarget(14.2)["center"]; n.pos[:] = center; n.vel[:] = 0; tick(14.2)
    # 导航按传感器冲击事件恢复，命中另由评分端核对。
    assert m.stage == "attack" and m.attackPhase == "run"
    m.beginShock(14.2, n, "impact")
    assert m.stage == "stabilize" and m.shockActive
    assert m.outageAt(14.2)[0]  # 稳住姿态前 VIO 不作为参考
    assert [e for e in m.status if e[1] == "attack_impact"]
    m.shockQuiet = True
    n.lastFlow = n.lastAlt = 14.3
    m.step(14.3, n, True, True, .58)
    assert m.stage == "stabilize"
    n.lastFlow = n.lastAlt = 14.56
    m.step(14.56, n, True, True, .58)
    assert m.stage == "brake" and m.rtlAt == 14.2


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