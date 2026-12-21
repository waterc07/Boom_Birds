"""飞行台的航线校验和独立到点复核。仅使用合成 CSV 记录及可控的地形距离。"""
from copy import deepcopy
from pathlib import Path
import sys

import numpy as np
import pytest

STATION = Path(__file__).resolve().parents[1]/"rmuc2027_station"
sys.path.insert(0, str(STATION))
import mission_plan
from score_plan import audit_points, window_stats


def point(x, y, h=.58, speed=1.2, hold=0.):
    return dict(x=x, y=y, h=h, speed=speed, hold=hold)


def route():
    return dict(name="  东线双点  ", points=[point(-1.4, 4), point(1.6, 4)], fault=2, gap=2.2)


class Ground:
    def __init__(self):
        self.cache = {"old": True}
        self.samples = []
        self.obstructed = False

    def margin(self, xyz, guard, supported):
        assert not self.cache and supported is False
        self.samples.append((xyz.copy(), guard))
        return 0. if self.obstructed and abs(xyz[0]-.1)<.025 and abs(xyz[1]-4.)<.025 else .12


@pytest.fixture
def field(monkeypatch):
    grid = Ground()
    monkeypatch.setattr(mission_plan, "terrain", lambda: grid)
    return grid


def test_points_normalized_without_changing_input(field):
    plan = route()
    plan["points"][1].update(h=.85, hold=5, speed=3)
    original = deepcopy(plan)
    result = mission_plan.validate_plan(plan)
    assert plan == original
    assert result == {**original, "name":"东线双点"}
    assert result["points"][0] is not plan["points"][0]
    assert all(type(v) is float for p in result["points"] for v in p.values())
    xyz, guards = zip(*field.samples)
    x0, y0, z0 = mission_plan.HOME
    assert xyz[0] == pytest.approx([x0,y0,z0+.58])
    assert xyz[-1] == pytest.approx([1.6,4.,z0+.85])
    assert any(np.allclose(p,[-1.4,4.,z0+.58]) for p in xyz)
    assert max(np.linalg.norm(np.diff(xyz,axis=0),axis=1)) <= .040001
    assert min(guards)>0. and max(guards)<=.020001


def test_checks_inside_leg_even_when_endpoints_are_clear(field):
    field.obstructed = True
    with pytest.raises(ValueError, match="第 2 段"):
        mission_plan.validate_plan(route())
    assert abs(field.samples[-1][0][0]-.1)<.025


def test_boundary_positions_speed_height_hold_count_and_no_fault(field):
    points = [point(-13.9,-7.4,.45,.5,0), point(13.9,7.4,.85,3.,5.)]
    points += [point(i*.25,2.) for i in range(10)]
    result = mission_plan.validate_plan(dict(name='边'*32, points=points, fault=0, gap=6))
    assert len(result["points"])==12 and result["fault"]==0


def test_fault_is_one_based_and_only_target_leg_needs_speed_and_length(field):
    spec = dict(name="东", fault=2, gap=.25,
                points=[point(0.,0.,speed=.5),point(2.5,0.,speed=.85),point(2.75,0.,speed=.5)])
    assert mission_plan.validate_plan(spec)==spec
    for key,val in (("speed",.849),("x",2.499)):
        invalid=deepcopy(spec)
        invalid["points"][1][key]=val
        with pytest.raises(ValueError, match="故障段 2"):
            mission_plan.validate_plan(invalid)


@pytest.mark.parametrize("changes", [
    {"points":[]}, {"points":[point(1,1)]*13}, {"points":{}},
    {"name":"\n"}, {"name":" "}, {"name":"x"*33}, {"name":"a\nb"},
    {"fault":-1}, {"fault":3}, {"fault":True}, {"fault":1.0},
    {"gap":.249}, {"gap":6.01}, {"gap":float("nan")}, {"other":True},
])
def test_bad_envelope_fails_before_cad(field,changes):
    with pytest.raises(ValueError):
        mission_plan.validate_plan({**route(),**changes})
    assert not field.samples


@pytest.mark.parametrize("changes", [
    {"x":-14.}, {"x":14.}, {"y":-7.41}, {"y":7.41},
    {"x":False}, {"y":"4."}, {"h":float("inf")}, {"x":float("nan")},
    {"h":.199}, {"h":.851}, {"speed":.499}, {"speed":mission_plan.MAX_SPEED+.001},
    {"hold":-.01}, {"hold":5.01}, {"unexpected":1},
])
def test_invalid_point_fails_before_cad(field,changes):
    plan=route()
    plan["points"][0].update(changes)
    with pytest.raises(ValueError):
        mission_plan.validate_plan(plan)
    assert not field.samples


def test_horizontal_separation_includes_first_leg_and_ignores_height(field):
    x,y,_=mission_plan.HOME
    for points in ([point(x+.1,y)], [point(1.,3.,.45),point(1.,3.2,.85)]):
        with pytest.raises(ValueError, match="0.25 m"):
            mission_plan.validate_plan(dict(name="过近",points=points,fault=0,gap=1.))
    assert not field.samples


def sample(t,p,dx=0.,dy=0.,dz=0.):
    z=mission_plan.HOME[2]+p['h']
    row=dict(t=t, tx=p['x']+dx, ty=p['y']+dy, tz=z+dz, x=p['x'], y=p['y'], z=z,
             vx=0.,vy=0.,vz=0.,tvx=0.,tvy=0.,tvz=0.)
    return {k:str(v) for k,v in row.items()}


def test_nearest_truth_uses_p01_body_origin_and_ignores_non_arrival_events():
    points=route()["points"]
    events=[[1.,"out","1"],[3.,"wp_reached","1"],[3.,"out","2"],[4.,"vio_off",""],
            [7.,"vio_map",""],[7.,"wp_resume","2"],[9.,"wp_reached","2"],
            [9.,"wp_return",""],[13.,"wp_pass","1"]]
    track=[sample(1.,points[0],dx=.7),sample(3.,points[0],.08,.06,-.035),
           sample(8.94,points[1],dx=.34),sample(9.01,points[1],-.10,.10,.075)]
    ok,visits=audit_points(points,events,track)
    assert ok and [v["index"] for v in visits]==[1,2]
    assert [v["xy_m"] for v in visits]==pytest.approx([.1,np.sqrt(.02)])
    assert [v["z_m"] for v in visits]==pytest.approx([.035,.075])


@pytest.mark.parametrize("dt,dx,dy,dz",[(0.,.15,.15,0.),(0.,0.,0.,-.121),(.051,0.,0.,0.)])
def test_estimate_alone_cannot_verify_visit(dt,dx,dy,dz):
    p=point(1.,1.)
    ok,_=audit_points([p],[[2.,"wp_reached","1"]],[sample(2.+dt,p,dx,dy,dz)])
    assert not ok


@pytest.mark.parametrize("sequence",[[],[1],[1,1],[1,2,2],[2,1]])
def test_requires_one_visit_per_destination_in_order(sequence):
    points=route()["points"]
    events=[[float(t),"wp_reached",str(i)] for t,i in enumerate(sequence,1)]
    track=[sample(t,points[i-1]) for t,i in enumerate(sequence,1)]
    ok,_=audit_points(points,events,track)
    assert not ok


@pytest.mark.parametrize("index", ["0", "2", "-1", "bad", "1.2", 1.1, None, True])
def test_invalid_index_fails_without_indexing_other_points(index):
    p = point(1., 2.)
    ok, visits = audit_points([p], [[1., "wp_reached", index]], [sample(1., p)])
    assert not ok and not visits


@pytest.mark.parametrize("times", [[], [1., 1.], [2., 1.], [float("nan")], [float("inf")]])
def test_empty_repeated_or_regressing_track_cannot_verify_event(times):
    p = point(1., 2.)
    ok, visits = audit_points([p], [[1., "wp_reached", 1]], [sample(t, p) for t in times])
    assert not ok and not visits


def test_events_must_be_in_increasing_time_order():
    a, b = route()["points"]
    events = [[2., "wp_reached", "1"], [1., "wp_reached", "2"]]
    ok, _ = audit_points([a, b], events, [sample(1., b), sample(2., a)])
    assert not ok


@pytest.mark.parametrize("changed", [
    {"vx":.14, "vy":.08}, {"vz":-.121}, {"vx":"nan"}, {"x":1.1001},
    {"z":mission_plan.HOME[2]+.65}, {"tz":mission_plan.HOME[2]+.72}, {"ty":1.79},
])
def test_hold_cannot_hide_midpoint_overspeed_or_drift(changed):
    p = point(1., 2., hold=.3)
    track = [sample(t, p) for t in (.65, .7, .8, .9, 1.)]
    track[0].update(changed)
    events = [[1., "wp_reached", "1"]]
    ok, visits = audit_points([p], events, track)
    assert ok and visits[0]['window_s'] == pytest.approx(.3)
    track[2].update(changed)
    ok, _ = audit_points([p], events, track)
    assert not ok


@pytest.mark.parametrize("times", [(.72, .8, .9, 1.), (.69, .9, 1.)])
def test_hold_requires_enough_time_and_unbroken_telemetry(times):
    p = point(1., 2., hold=.3)
    ok, _ = audit_points([p], [[1., "wp_reached", "1"]], [sample(t, p) for t in times])
    assert not ok


def coverage_track():
    p = point(1., 2.)
    rows = []
    for i, (t, gate, dx) in enumerate([(1,1,.01), (2,0,.03), (3,1,.02), (4,1,.4),
                                        (5,1,.01), (6,0,.03), (8,1,.02), (9,0,.3)]):
        row = sample(t, p, dx)
        row.update(vio_ok=gate, wall=t*1.1+.02*i, queue_s=.02*i, coupled=2*i,
                   last_flow=.2 if t in (2,4) else 0., last_alt=.3 if t == 4 else 0.,
                   last_coupled=0., yaw=.01, tyaw=0., locked=1)
        rows.append(row)
    return rows


@pytest.mark.parametrize("injection", [False, True])
def test_coverage_includes_whole_return_with_or_without_injection(injection):
    phase = dict(wp_return=5., back_entry=8., align=9.)
    row = dict(return_s=1., return_time_pct=100.)
    if injection:
        phase.update(vio_off=1., vio_map=3., second_view=2.8, map_ready=3.)
        row.update(fault_vio=1, fault_speed=.6, stopped_s=.5, search_hits=2, vio_cut=1, vio_gate_errors=0)
    window_stats(row, phase, coverage_track(), {4., 5., 6., 8., 9.})
    assert row["return_s"] == 4. and row["ok_s"] == 2.
    assert row["return_n"] == 3 and row["ok_n"] == 2
    assert row["return_strict_pct"] == pytest.approx(100*2/3)
    assert row["return_time_pct"] == 50.
    assert row["return_bad_s"] == row["return_max_bad_s"] == 2.
    assert row["return_vio_hz"] == .75
    assert row["return_xy_p95_m"] == pytest.approx(.029)
    if injection:
        assert row["recovery_s"] == 2. and row["wall_recovery_s"] == pytest.approx(2.2)
        assert row["recovery_xy_m"] == pytest.approx(.02)
        assert row["bridge_p95_m"] == pytest.approx(.029)
        assert row["bridge_max_m"] == pytest.approx(.03)
        assert row["flow_pct"] == row["flow_time_pct"] == 50.
        assert row["range_pct"] == row["range_time_pct"] == 100.
        assert row["vio_ok"] == row["relocked"] == 1
    else:
        assert row["restored_s"] is None and row["wall_recovery_s"] is None


def test_missing_recovery_event_cannot_use_back_entry_as_relock():
    row = dict(relocked=1, vio_ok=1, recovery_s=4., wall_recovery_s=4.4, restored_s=5.)
    phase = dict(vio_off=1., wp_return=5., back_entry=5., align=9.)
    window_stats(row, phase, coverage_track(), set())
    assert row["relocked"] == row["vio_ok"] == 0
    assert row["recovery_s"] is None and row["wall_recovery_s"] is None and row["restored_s"] is None


def test_explicit_yaw_checks_truth_and_estimate_across_wrap():
    p = dict(point(1., 2., hold=.2), yaw=179.)
    rows = [sample(t, p) for t in (.8, .9, 1.)]
    for r in rows:
        r.update(tyaw=np.deg2rad(-179.), yaw=np.deg2rad(-173.))
    rows[1]['tyaw'] = np.deg2rad(173.)
    events = [[1., 'wp_reached', '1']]
    ok, visits = audit_points([p], events, rows)
    assert ok
    assert visits[0]['max_yaw_deg'] == pytest.approx(6.)
    assert visits[0]['yaw_error_deg'] == pytest.approx(2.)
    assert visits[0]['max_estimate_yaw_deg'] == pytest.approx(8.)
    assert visits[0]['estimate_yaw_deg'] == pytest.approx(-173.)


@pytest.mark.parametrize('key', ['yaw', 'tyaw'])
@pytest.mark.parametrize('bad', [np.deg2rad(8.01), np.deg2rad(-8.01), 'nan', 'inf', None])
def test_explicit_yaw_cannot_hide_hold_error(key, bad):
    p = dict(point(1., 2., hold=.2), yaw=0.)
    rows = [dict(sample(t, p), tyaw=.01, yaw=.02) for t in (.8, .9, 1.)]
    rows[1][key] = bad
    assert not audit_points([p], [[1., 'wp_reached', '1']], rows)[0]


def test_unspecified_heading_needs_no_yaw_column():
    p = dict(point(1., 2.), yaw=None)
    ok, visits = audit_points([p], [[1., 'wp_reached', '1']], [sample(1., p)])
    assert ok and 'max_yaw_deg' not in visits[0]


def landed_row():
    return dict(touch_s=11., auto_disarm=1, px4_ok=1, tag_ok=1, cad_ok=1, land_ok=1,
                ok_n=3, return_time_pct=87., pass_30=1, wall_pass_30=1)


def test_partial_mission_can_land_on_return_without_completing_waypoints():
    from score_plan import classify
    selected = route()
    row = landed_row()
    phase = dict(rtl_requested=5., rtl_start=5.2, wp_return=6.)
    visits = [dict(xy_m=.05, z_m=.01, max_yaw_deg=5.)]
    classify(row, selected, phase, False, visits)
    assert row['wp_count'] == 2 and row['wp_reached'] == 1
    assert row['wp_ok'] == row['success'] == row['success_30'] == 0
    assert row['rtl_success'] == row['rtl_requested'] == row['rtl_started'] == 1
    assert row['wp_max_yaw_deg'] == 5. and row['relocked'] is None
    assert row['mode'] == 'none'


@pytest.mark.parametrize('fail', ['land_ok', 'px4_ok', 'cad_ok', 'tag_ok', 'auto_disarm'])
def test_return_needs_clean_landing_and_autodisarm(fail):
    from score_plan import classify
    row = landed_row()
    row[fail] = 0
    classify(row, route(), dict(rtl_requested=5., rtl_start=5.2, wp_return=6.), False, [])
    assert row['rtl_success'] == 0 and row['wp_max_yaw_deg'] is None


def test_late_return_request_does_not_erase_completed_task():
    from score_plan import classify
    row = landed_row()
    visits = [dict(xy_m=.03, z_m=.01)] * 2
    phase = dict(wp_return=6., rtl_requested=7.)
    classify(row, dict(route(), fault=0), phase, True, visits)
    assert row['success'] == row['wp_ok'] == row['success_30'] == 1
    assert row['rtl_requested'] == 1 and row['rtl_started'] == 0 and row['rtl_success'] is None


@pytest.mark.parametrize('restore,expected', [(None, 4.), (2., 4.), (6., 2.)])
def test_dock_as_final_waypoint_scores_actual_return(restore, expected):
    phase = dict(out=4., wp_dock=8., wp_reached=8., wp_return=8., align=8.1)
    if restore is not None:
        phase.update(vio_map=restore)
    row = {}
    window_stats(row, phase, coverage_track(), {4., 5., 6., 8., 9.})
    assert row['return_s'] == expected


@pytest.mark.parametrize('raw,wrapped', [
    (-360., 0.), (-181., 179.), (-180., -180.), (-45., -45.), (0., 0.),
    (135., 135.), (180., -180.), (270., -90.), (360., 0.),
])
def test_optional_yaw_normalization(field, raw, wrapped):
    plan = route()
    plan['points'][0]['yaw'] = raw
    normalized = mission_plan.validate_plan(plan)
    assert normalized['points'][0]['yaw'] == pytest.approx(wrapped)
    assert 'yaw' not in normalized['points'][1]
    assert plan['points'][0]['yaw'] == raw
    plan['points'][0]['yaw'] = None
    assert 'yaw' not in mission_plan.validate_plan(plan)['points'][0]


@pytest.mark.parametrize('bad', [-360.01, 360.01, '90', True, np.nan, np.inf, []])
def test_yaw_outside_range_or_wrong_type_fails_before_cad(field, bad):
    plan = route()
    plan['points'][0]['yaw'] = bad
    with pytest.raises(ValueError, match='yaw'):
        mission_plan.validate_plan(plan)
    assert not field.samples


def test_range_samples_rotate_lever_and_select_deck(monkeypatch):
    class Mesh:
        @staticmethod
        def trace(origins, directions):
            np.testing.assert_allclose(origins[0], [1.05, 2.01, mission_plan.HOME[2]+.56])
            np.testing.assert_allclose(origins[1]-origins[0], [.06, 0., 0.])
            np.testing.assert_allclose(origins[5]-origins[0], [0., -.04, 0.])
            assert origins.shape == (45, 3)
            assert np.all(directions == [0., 0., -1.])
            return np.full(len(origins), 2.), None

    class Deck:
        ORIGIN = np.array([0.,0.,1.8])
        BASIS = np.eye(3)

        @staticmethod
        def covers(local):
            return local[:,0] > 1.1
    monkeypatch.setattr(mission_plan, 'range_model', lambda:(Mesh(), Deck(), [.01,-.05,-.02]))
    depths = mission_plan.range_samples(dict(point(1., 2.), yaw=90.))
    assert depths.shape == (9, 5)
    assert depths[0,0] == 2.
    assert depths[0,1] == pytest.approx(mission_plan.HOME[2]+.56-1.8)


def test_range_warning_checks_endpoint_and_small_offsets(monkeypatch):
    samples = np.full((9,5), 1.2)
    monkeypatch.setattr(mission_plan, 'range_samples', lambda _:samples)
    plan = dict(points=[point(-11.47, 1.3)])
    assert mission_plan.terrain_warnings(plan) == []
    samples[8,3] += .12
    assert '偏移' in mission_plan.terrain_warnings(plan)[0]
    samples[0,1] += .179
    assert '17.9 cm' in mission_plan.terrain_warnings(plan)[0]
    samples[0,1] = np.inf
    assert '回波' in mission_plan.terrain_warnings(plan)[0]
    plan['points'] = [point(*mission_plan.HOME[:2])]
    assert mission_plan.terrain_warnings(plan) == []


def test_unavailable_range_map_is_advisory(monkeypatch):
    def missing():
        raise FileNotFoundError
    monkeypatch.setattr(mission_plan, 'range_model', missing)
    assert '测距模型不可用' in mission_plan.terrain_warnings(route())[0]


@pytest.mark.parametrize('rise,blocked',[(.0,False),(.001,True)])
def test_minimum_height_above_local_ground(rise,blocked):
    class Surface:
        def margin(self,*args):
            return .08

        def nearby(self,point):
            z=mission_plan.HOME[2]+rise
            faces=np.array([[[-1.,-1.,z],[1.,-1.,z],[.0,1.,z]],
                            [[0.,-1.,z],[0.,1.,z],[0.,0.,z+.04]]])
            return faces,faces.min(axis=1),faces.max(axis=1)
    hit=mission_plan._obstruction(Surface(),(.0,.0,.2),(.1,.0,.2))
    assert (hit is not None)==blocked
