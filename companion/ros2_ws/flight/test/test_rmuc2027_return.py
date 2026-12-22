"""27UC 回库状态机、冻结坐标系评分和静态障碍。"""
import csv
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import rmuc2027_return as ret


def sample(t, dx=0., yaw=135., epoch="0", valid=True, anchor=False):
    return ret.Fix(t, ret.HOME_XYZ+[dx, 0., 0.], yaw, epoch, valid, anchor)


def initialized():
    gate = ret.ReturnGate()
    for t in (0., .07, .14):
        status = gate.update(sample(t), t)
    assert status == "ready"
    return gate


def test_epoch_change_requires_new_anchor_and_confirmation():
    gate = initialized()
    assert gate.update(sample(.21, epoch="1"), .21) == "no_anchor"
    assert gate.update(sample(.28, epoch="1", anchor=True), .28) == "confirming"
    assert gate.update(sample(.35, epoch="1"), .35) == "confirming"
    assert gate.route(.35) is None
    assert gate.update(sample(.42, epoch="1"), .42) == "ready"
    assert gate.route(.42) is not None
    assert gate.route(.63) is None


def test_reference_impossible_jump_and_duplicate():
    gate = initialized()
    assert gate.update(sample(.21, yaw=-45.), .21) == "jump"
    assert gate.update(sample(.28, yaw=-45., anchor=True), .28) == "outside_hold"
    assert gate.update(sample(.35, dx=3., anchor=True), .35) == "outside_hold"
    assert gate.update(sample(.42), .42) == "no_anchor"
    assert gate.update(sample(.42), .42) == "clock"
    assert gate.route(.42) is None


@pytest.mark.parametrize("fix,now,cause", [
    (sample(.21, valid=False), .21, "invalid"),
    (sample(.21, dx=np.inf), .21, "invalid"),
    (sample(.21, epoch=""), .21, "invalid"),
    (sample(.21), .42, "stale"),
    (sample(.21), .20, "stale"),
    (sample(.40), .40, "no_anchor"),
    (sample(.13), .15, "clock"),
    (sample(np.nan), .15, "clock"),
])
def test_bad_input_revokes_route(fix, now, cause):
    gate = initialized()
    assert gate.update(fix, now) == cause
    assert not gate.ready
    assert gate.route(now) is None


def test_reacquisition_must_be_continuous():
    gate = initialized()
    for t in (.21, .28, .35):
        gate.update(sample(t, valid=False), t)
    assert gate.update(sample(.42, anchor=True), .42) == "confirming"
    assert gate.update(sample(.49, dx=1.), .49) == "jump"
    assert gate.update(sample(.56), .56) == "no_anchor"
    assert gate.update(sample(.63, anchor=True), .63) == "confirming"
    assert gate.update(sample(.70, epoch="1"), .70) == "no_anchor"
    assert not gate.ready


def test_terrain_crossing_deck_and_large_triangle():
    terrain = ret.Terrain([[[0., 0., 2.], [4., 0., 2.], [0., 4., 2.]],
                           [[9., 1., 1.3], [9., 1.2, 1.9], [9., 1., 1.8]]])
    assert terrain.firstBlocked([[0., -1., 2.], [1., 1., 2.]]) == 0
    assert terrain.firstBlocked([[1., 1., 2.4]]) is None
    assert terrain.firstBlocked([[1., 1., 1.80]]) == 0
    assert terrain.firstBlocked([[8., 1., 1.6], [10., 1., 1.6]]) == 0
    assert terrain.firstBlocked([[8., 1., 2.4], [10., 1., 2.4]]) is None


def test_heading_error_propagates_over_return_distance():
    route = np.vstack([ret.HOME_XYZ+[10., 0., 0.], ret.HOME_XYZ])
    modeled = ret.follow(route, 135.)
    truth = ret.frozenFrame(modeled, np.r_[route[0], 136.])
    assert ret.homeScore(modeled[-1])["in_window"]
    assert not ret.homeScore(truth[-1])["in_window"]
    assert .17 < ret.homeScore(truth[-1])["xy_m"] < .19


@pytest.mark.parametrize("epoch,anchor,dx,expect", [
    ("1", True, 0., True), ("1", False, 0., False), ("0", True, 0., False), ("1", True, 2., False)])
def test_reset_replay(tmp_path, epoch, anchor, dx, expect):
    track = [sample(t) for t in (13.70, 13.77, 13.84, 13.91)]
    track.append(sample(14., valid=False))
    track.extend(sample(t, dx=dx, epoch=epoch, anchor=anchor) for t in (15., 15.07, 15.14))
    result, path = ret.replay(iter(track), "reset", tmp_path)
    assert (path is not None) == expect
    if expect:
        assert result["release_s"] == 15.14
    with (tmp_path/"gate.csv").open() as f:
        assert len(list(csv.DictReader(f))) == len(track)


def test_no_stale_hold_after_long_outage():
    gate = initialized()
    assert gate.update(sample(9., epoch="1", anchor=True), 9.) == "hold_expired"
    assert not gate.ready
    assert gate.route(9.) is None


def test_epoch_regression_after_restart():
    gate = initialized()
    assert gate.update(sample(.21, epoch="1", valid=False), .21) == "invalid"
    for t in (.28, .35, .42):
        assert gate.update(sample(t, epoch="0", anchor=True), t) == "old_epoch"
    assert gate.route(.42) is None


def test_anchor_arrives_too_late_for_confirmation():
    gate = initialized()
    assert gate.update(sample(8.10, epoch="1", anchor=True), 8.10) == "confirming"
    assert gate.update(sample(8.17, epoch="1"), 8.17) == "hold_expired"
    assert gate.route(8.17) is None


@pytest.mark.parametrize("case,anchor,release", [("black", True, True), ("black", False, False),
                                                ("black_reset", True, False)])
def test_blackout_without_new_epoch(tmp_path, case, anchor, release):
    track = [sample(t) for t in (14., 14.07, 14.14, 14.21)]
    track.append(sample(14.4, valid=False))
    track.extend(sample(t, anchor=anchor) for t in (19.8, 19.87, 19.94))
    result, path = ret.replay(iter(track), case, tmp_path)
    assert (path is not None) == release
    if release:
        assert result["release_s"] == 19.94
