"""用可计算的障碍物距离覆盖绕行、进近和故障段编号。"""
from copy import deepcopy
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"rmuc2027_station"))
import mission_plan as m


def point(x, y, h=.58, speed=1.2, **opts):
    return dict(x=x, y=y, h=h, speed=speed, hold=0., **opts)


def route(*points, fault=0):
    return dict(name="回库", points=list(points), fault=fault, gap=2.2)


def scene(monkeypatch, distance):
    def margin(p, guard, supported):
        assert not supported
        return distance(p[0], p[1])-guard
    field = SimpleNamespace(cache={}, margin=margin)
    monkeypatch.setattr(m, "terrain", lambda: field)


def resolve(raw):
    before = deepcopy(raw)
    expected = m._normalize(raw)
    result, inserted = m.resolve_plan(raw)
    assert raw == before
    assert [p for i, p in enumerate(result["points"], 1) if i not in inserted] == expected["points"]
    assert result == m.validate_plan(result)
    assert (result, []) == m.resolve_plan(result)
    for index in inserted:
        p = result["points"][index-1]
        assert "yaw" not in p and p["hold"] == 0.
        assert math.dist([p["x"], p["y"]], [result["points"][index][k] for k in ("x", "y")]) >= 1.20
    return result, inserted


@pytest.mark.parametrize("speed", [1.2, m.MAX_SPEED])
@pytest.mark.parametrize("h", [.45, .58])
@pytest.mark.parametrize("home", [m.HOME[:2], (.90, 1.03)])
def test_northwest_approach(monkeypatch, speed, h, home):
    scene(monkeypatch, lambda x, y: math.hypot(x-.74, y-1.01)-.055)
    raw = route(point(-.43, 2.01, .58, speed, yaw=-178.2),
                point(-8.57, -.01, .45, speed, yaw=179.2), point(*home, h, speed, yaw=135.))
    with pytest.raises(ValueError, match="第 3 段"):
        m.validate_plan(raw)
    result, inserted = resolve(raw)
    assert inserted == [3]
    assert result["points"][2] == pytest.approx(dict(x=.0141421851, y=1.90918836, h=h, speed=speed, hold=0.))


def test_replans_grazing_dock_only(monkeypatch):
    scene(monkeypatch, lambda x, y: math.hypot(x-.785, y-1.064)+.032)
    p = point(-1.55, 1.74, .45, m.MAX_SPEED, yaw=15.5)
    raw = route(p, point(.9, 1.03, .45, yaw=135.))
    assert m.validate_plan(raw) == raw
    assert resolve(raw)[1] == [2]
    assert resolve(route(point(1., 3.), raw["points"][1]))[1] == []


def test_shift_fault_after_detour_preserve_hold(monkeypatch):
    scene(monkeypatch, lambda x, y: math.hypot(x-4., y-3.)-.35)
    raw = route(point(1., 3.), point(7., 3., .45, 2., yaw=-90.), point(7., 6.1), fault=3)
    raw["points"][1]["hold"] = .7
    result, inserted = resolve(raw)
    assert inserted == [2] and result["fault"] == 4
    assert result["points"][1]["speed"] == 2.
    with pytest.raises(ValueError, match="故障段 2"):
        m.resolve_plan(dict(raw, fault=2))


def test_needs_two_turns(monkeypatch):
    scene(monkeypatch, lambda x, y: max(abs(x-5.)-3.65, abs(y-3.)-.7))
    raw = route(point(1., 3.), point(9., 3.), point(9., 6.), fault=3)
    result, inserted = resolve(raw)
    assert inserted == [2, 3] and result["fault"] == 5


def test_wall_point_and_count_limit(monkeypatch):
    scene(monkeypatch, lambda x, y: abs(x-4.)-.1)
    with pytest.raises(ValueError, match="未找到"):
        m.resolve_plan(route(point(7., 3.)))
    with pytest.raises(ValueError, match="本身"):
        m.resolve_plan(route(point(4., 3.)))
    with pytest.raises(ValueError, match="超过 12"):
        m.resolve_plan(route(*(point(7., float(i)) for i in range(-5, 7))))


def test_search_budget(monkeypatch):
    scene(monkeypatch, lambda x, y: abs(x-4.)-.1)
    clock = iter((0., 2.))
    monkeypatch.setattr(m, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    with pytest.raises(ValueError, match="搜索超时"):
        m.resolve_plan(route(point(7., 3.)))


def test_explicit_or_segment_heading(monkeypatch):
    yaw = []
    def sample(p):
        yaw.append(p["yaw"])
        return np.ones((9, 5))
    monkeypatch.setattr(m, "range_samples", sample)
    mission = route(point(3., m.HOME[1]), point(3., 4., yaw=None), point(1., 4., yaw=-35.))
    before = deepcopy(mission)
    assert m.terrain_warnings(mission) == []
    assert yaw == pytest.approx([0., 90., -35.])
    assert mission == before
