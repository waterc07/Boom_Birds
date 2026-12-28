"""自定义 Gazebo 航点的输入与状态机测试，不启动 PX4。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_braking import arguments, TimedNavigator, YAW0
from mission.rmuc2027_waypoints import WaypointMission, loadPlan


def plan(fault=0):
    return dict(name="东线", fault=fault, gap=2.2, points=[
        dict(x=-1.4, y=4., h=.58, speed=1.2, hold=0.),
        dict(x=1.6, y=4., h=.65, speed=1.1, hold=0.),
        dict(x=1.7, y=4.1, h=.55, speed=.9, hold=.5)])


def tick(m, nav, t):
    nav.lastFlow = nav.lastAlt = nav.lastFix = t
    m.step(t,nav,True,True,.58)


def launch(spec):
    m = WaypointMission(spec)
    nav = TimedNavigator(None,None)
    tick(m,nav,1.)
    nav.lastVio = nav.lastCoupled = 3.5
    nav.pos[2] = m.cruise
    nav.vioReady = True
    tick(m,nav,3.5)
    assert m.stage=='out'
    assert m.deadline==241.
    return m,nav


def at_goal(m, nav):
    nav.pos = np.r_[m.goal, m.targetZ]
    nav.vel[:] = 0.


def events(m, key):
    return [extra for _,name,extra in m.status if name==key]


def test_no_fault_visits_all_points_before_retracing_and_waits_for_px4():
    m,n = launch(plan())
    for i,t in enumerate((6.,9.,10.)):
        assert m.index==i
        assert m.targetZ==pytest.approx(m.base_z+m.points[i]["h"])
        assert np.isfinite(m.control(t,n,up=np.array([0.,0.,1.]))).all()
        at_goal(m,n)
        tick(m,n,t)
    assert events(m,'wp_reached')==['1','2']
    tick(m,n,10.51)
    assert events(m,'wp_reached')==['1','2','3']
    assert events(m,'wp_return')==[''] and m.fault is None
    for i,t in ((1,11.),(0,13.)):
        assert m.stage=='back_entry'
        assert np.allclose(m.reference(t)[0], m.xy[i])
        at_goal(m,n)
        tick(m,n,t)
    assert m.stage=='home' and events(m,'wp_pass')==['2','1']
    assert not events(m,'vio_off') and not events(m,'vio_map')
    n.pos[:2]=m.approach
    tick(m,n,15.)
    assert m.finalLeg
    n.pos[:2]=m.home
    n.lastTag=17.
    tick(m,n,17.)
    assert m.stage=='align'
    n.lastTag=17.51
    tick(m,n,17.51)
    assert m.stage=='descend'
    n.lastTag=20.
    m.step(20.,n,True,True,.04)
    assert m.stage=='touch'
    tick(m,n,20.4)
    assert m.stage=='cut'
    tick(m,n,21.)
    assert m.stage=='cut'
    m.step(22.,n,False,False,np.nan)
    assert m.stage=='complete'


@pytest.mark.parametrize('field,delta', [('x',.105),('z',.065),('vx',.165),('vz',.125)])
def test_must_stay_inside_for_entire_hold(field,delta):
    spec=plan()
    spec["points"][0]["hold"]=1.
    m,n=launch(spec)
    at_goal(m,n)
    tick(m,n,8.)
    vector=n.vel if field.startswith('v') else n.pos
    vector[0 if field.endswith('x') else 2]+=delta
    tick(m,n,8.99)
    at_goal(m,n)
    tick(m,n,9.02)
    tick(m,n,10.)
    assert not events(m,'wp_reached')
    tick(m,n,10.03)
    assert events(m,'wp_reached')==['1']


def test_fault_on_second_leg_requires_relock_and_resumes_same_destination():
    m,n=launch(plan(2))
    at_goal(m,n)
    tick(m,n,7.)
    n.vel[0]=1.
    n.pos[0]=.09
    n.lastVio=n.lastCoupled=8.
    tick(m,n,8.)
    assert m.fault is None
    n.pos[0]=.11
    tick(m,n,8.04)
    assert m.fault==8.04 and m.outageAt(9.)==(True,False)
    tick(m,n,8.27)
    assert m.stage=='brake' and not n.locked and events(m,'relock_start')==['']
    n.vel[:] = 0.
    tick(m,n,9.)
    assert m.stage=='settle'
    tick(m,n,10.)
    m.online=True
    tick(m,n,10.25)
    assert m.stage=='settle'
    n.yaw=YAW0+m.sweep
    m.crossChecked=True
    m.confirm=3
    m.mapReadyAt=m.resetAt=10.3
    tick(m,n,10.3)
    assert m.stage=='probe'
    tick(m,n,11.2)
    assert m.stage=='probe'
    n.vioReady=True
    n.lastCoupled=n.lastVio=11.3
    tick(m,n,11.3)
    assert events(m,'vio_map')==[''] and events(m,'wp_resume')==['2']
    assert m.stage=='out' and np.allclose(m.goal,m.xy[1])
    assert m.reference(11.3)[2]==pytest.approx(n.yaw)
    assert not events(m,'wp_return') and not events(m,'back_entry')
    at_goal(m,n)
    tick(m,n,14.)
    assert m.index==2 and events(m,'wp_reached')==['1','2']
    assert events(m,'vio_off')==['']


@pytest.mark.parametrize('bad',[None, 'map', 'velocity', 'stale', 'updates'])
def test_tag_probe_requires_independent_velocity_without_moving_anchor(bad):
    m,n = launch(plan())
    m.beginLoss(6.,n,injected=False)
    n.reset()
    m.stage, m.crossChecked, m.confirm, m.resetAt = 'probe', True, 2 if bad=='map' else 3, 6.1
    m.updateVioPolicy(n)
    origin = n.pos.copy()
    for i in range(4):
        t = 6.2+i*.05
        n.lastTag = n.lastFlow = n.lastAlt = t
        n.lastFix = t-(.3 if bad=='stale' else .06)
        state = dict(t=t,current=True,initialized=True,fresh=True,epoch=n.epoch,zupt=False,
                     x=i*.004,y=0.,z=0.,qx=0.,qy=0.,qz=0.,qw=1.,vx=1. if bad=='velocity' else .08,
                     vy=0.,vz=0.,updates=1 if bad=='updates' else i+1)
        assert n.accept(t+.04,n.snapshot(t,np.eye(3)),state)
    assert n.vioReady == (bad is None)
    assert n.tagVelocityUpdates == (3 if bad is None else 0)
    np.testing.assert_array_equal(n.pos,origin)


def test_single_leg_return_can_start_after_sixty_seconds():
    spec=plan()
    spec['points']=spec['points'][:1]
    m,n=launch(spec)
    m.since=63.
    at_goal(m,n)
    tick(m,n,65.)
    assert m.stage=='home'
    tick(m,n,65.1)
    assert m.stage=='home' and events(m,'wp_return')==['']
    assert np.isfinite(m.control(65.2,n,up=np.array([0.,0.,1.]))).all()


def test_loss_and_timeouts_are_not_completion():
    m,n=launch(plan(1))
    at_goal(m,n)
    tick(m,n,5.)
    assert m.reason=='no_moving_trigger' and not events(m,'wp_reached')
    m,n=launch(plan())
    m.step(4.,n,True,False,.55)
    assert m.reason=='control_lost'
    m,n=launch(plan())
    tick(m,n,50.)
    assert m.reason=='waypoint_timeout'
    m,n=launch(plan())
    tick(m,n,242.)
    assert m.reason=='mission_timeout'
    m,n=launch(plan())
    m.step(5.,n,True,True,np.nan)
    assert m.reason=='waypoint_aiding_lost'


@pytest.mark.parametrize('key,value', [('x',float('inf')),('y',None),('h',.19),('h',.86),
                                      ('speed',.49),('speed',8.01),('hold',-1.),('hold',5.1)])
def test_point_schema(tmp_path,key,value):
    spec=plan()
    p=tmp_path/'mission.json'
    p.write_text(json.dumps(spec))
    assert loadPlan(p)==spec
    spec['points'][1][key]=value
    p.write_text(json.dumps(spec))
    with pytest.raises(ValueError):
        loadPlan(p)


@pytest.mark.parametrize('key,value', [('points',[]),('points',plan()['points']*5),('fault',-1),
                                      ('fault',4),('fault',True),('gap',.2),('gap',6.01)])
def test_plan_schema(tmp_path,key,value):
    spec=plan()
    spec[key]=value
    p=tmp_path/'mission.json'
    p.write_text(json.dumps(spec))
    with pytest.raises(ValueError):
        loadPlan(p)


def test_cli_requires_local_gazebo(tmp_path):
    flags='--sim-only --retry --guarded --build . --vio . --out test --instance 7 --route east --fault-mode vio'.split()
    assert arguments(flags).mission is None
    path=tmp_path/'plan.json'
    with pytest.raises(SystemExit):
        arguments(flags+['--mission',str(path)])
    result=arguments(flags+['--mission',str(path),'--gazebo-scene','./scene'])
    assert result.mission==path


@pytest.mark.parametrize('value', [True, "90", 360.01, -360.01, float('nan'), float('inf')])
def test_yaw_rejects_non_numeric_and_out_of_range(tmp_path, value):
    spec = plan()
    spec['points'][0]['yaw'] = value
    src = tmp_path/'mission.json'
    src.write_text(json.dumps(spec))
    with pytest.raises(ValueError):
        loadPlan(src)


@pytest.mark.parametrize('value', [None, 0., -360., 360., -179.])
def test_yaw_optional_and_speed_limit_only_for_waypoints(tmp_path, value):
    from scripts.rmuc2027_braking import _run
    from mission.rmuc2027_waypoints import MAX_WP_SPEED
    spec = plan()
    spec["points"][0].update(speed=MAX_WP_SPEED, yaw=value)
    src = tmp_path/'mission.json'
    src.write_text(json.dumps(spec))
    saved = loadPlan(src)
    assert saved['points'][0].get('yaw') == value
    assert saved['points'][0]['speed'] == MAX_WP_SPEED
    # 已存在的输出目录在校验后中止，不创建场景或启动 PX4。
    flags = '--sim-only --retry --guarded --build . --vio . --instance 7 --route east --fault-mode vio'.split()
    flags += ['--gazebo-scene', './scene', '--out', str(tmp_path), '--speed', str(MAX_WP_SPEED)]
    with pytest.raises(FileExistsError):
        _run(arguments(flags+['--mission', str(src)]), None)
    with pytest.raises(ValueError, match='invalid outage'):
        _run(arguments(flags+['--speed', '3.01']), None)


def test_yaw_takes_short_arc_across_pi_with_bounded_rate():
    spec = plan()
    spec['points'][0]['yaw'] = -165.
    m, n = launch(spec)
    m.lastTurn = 3.5
    headings = np.array([m.slewYaw(3.5+i*.04, np.deg2rad(spec['points'][0]['yaw'])) for i in range(101)])
    rates = np.diff(headings)/.04
    assert headings[0] == pytest.approx(YAW0)
    assert np.min(rates) >= -1.e-8 and np.max(rates) <= 1.850001
    assert np.max(np.abs(np.diff(rates))/.04) <= 5.200001
    assert np.rad2deg(headings[-1]) == pytest.approx(195., abs=.02)


def test_arrival_leaves_heading_margin_and_waits_until_turn_finishes():
    spec = plan()
    spec['points'][0].update(yaw=90.)
    m,n = launch(spec)
    at_goal(m,n)
    n.yaw = np.deg2rad(82.2)
    tick(m,n,5.)
    assert m.inside is None
    n.yaw = np.deg2rad(87.)
    m.yawRate = .8
    tick(m,n,5.1)
    assert not events(m,'wp_reached')
    m.yawRate = .1
    tick(m,n,5.2)
    assert events(m,'wp_reached') == ['1']


def test_heading_must_remain_close_for_entire_hold():
    spec = plan()
    spec['points'][0].update(yaw=-179., hold=.5)
    m, n = launch(spec)
    at_goal(m, n)
    tick(m, n, 5.)
    assert m.inside is None
    n.yaw = np.deg2rad(176.)
    tick(m, n, 5.3)
    n.yaw = np.deg2rad(172.)
    tick(m, n, 5.79)
    assert m.inside is None
    n.yaw = np.deg2rad(179.)
    tick(m, n, 5.81)
    tick(m, n, 6.3)
    assert not events(m, 'wp_reached')
    tick(m, n, 6.32)
    assert events(m, 'wp_reached') == ['1']


def test_null_yaw_keeps_original_arrival_behavior():
    spec = plan()
    spec["points"][0]["yaw"] = None
    m, n = launch(spec)
    at_goal(m, n)
    n.yaw = 0.
    assert m.reference(4.)[2] == pytest.approx(YAW0)
    tick(m, n, 4.)
    assert events(m, 'wp_reached') == ['1']


def test_armed_departure_command_waits_for_vio_then_lands_at_p01(tmp_path):
    signal = tmp_path/'return.request'
    m = WaypointMission(plan(2), signal)
    n = TimedNavigator(None, None)
    tick(m, n, 1.)
    signal.touch()
    tick(m, n, 1.1)
    assert m.stage == 'takeoff' and not events(m, 'rtl_start')
    n.pos[2] = m.cruise
    n.lastVio = 3.5
    tick(m, n, 3.5)
    assert m.stage == 'home' and m.finalLeg
    assert np.allclose(m.reference(3.5)[0], m.home)
    assert events(m, 'rtl_start') == [''] and events(m, 'wp_return') == ['']
    assert not events(m, 'out') and not events(m, 'vio_off')


def test_cancel_before_arming(tmp_path):
    signal = tmp_path/'return.request'
    signal.touch()
    m = WaypointMission(plan(), signal)
    n = TimedNavigator(None, None)
    m.step(.1, n, False, False, .05)
    assert m.stage == 'abort' and m.reason == 'rtl_before_arm'
    assert m.status[0] == [.1, 'rtl_requested', '']
    assert not events(m, 'takeoff')


def test_early_return_brakes_before_retracing_only_visited_points(tmp_path):
    m, n = launch(plan(3))
    for t in (5., 8.):
        at_goal(m, n)
        tick(m, n, t)
    assert m.index == 2
    n.pos[:2] = .5*(m.origin+m.goal)
    n.vel[0] = 1.2
    n.lastVio = n.lastCoupled = 9.
    m.returnFile = tmp_path/'return.request'
    m.returnFile.touch()
    tick(m, n, 9.)
    assert m.reference(9.)[1] == 0. and not events(m, 'vio_off')
    assert events(m, 'rtl_requested') == events(m, 'rtl_start') == ['']
    assert not events(m, 'wp_return')
    n.vel[:] = 0.
    tick(m, n, 9.6)
    assert m.stage == 'back_entry' and m.index == 1
    for i,t in ((1, 10.), (0, 12.)):
        assert np.allclose(m.reference(t)[0], m.xy[i])
        at_goal(m, n)
        tick(m, n, t)
    assert m.stage == 'home'
    assert events(m, 'wp_return') == events(m, 'rtl_requested') == events(m, 'rtl_start') == ['']
    assert events(m, 'wp_reached') == ['1', '2']
    assert events(m, 'wp_pass') == ['2', '1']


def test_rtl_waits_for_relocalization_without_resuming_interrupted_leg(tmp_path):
    spec = plan(2)
    spec['points'][0]['yaw'] = 90.
    spec['points'][1]['yaw'] = -30.
    m, n = launch(spec)
    at_goal(m, n)
    m.commandYaw = n.yaw = np.deg2rad(90.)
    tick(m, n, 7.)
    m.guidance(n)
    assert m.turning and m.reference(7.)[1] == 0.
    m.commandYaw = n.yaw = 0.
    tick(m, n, 8.)
    m.guidance(n)
    assert not m.turning and np.allclose(m.reference(8.)[0], m.xy[1])
    assert m.reference(8.)[1] > 0.
    n.vel[0] = 1.
    n.pos[0] = .11
    n.lastCoupled = n.lastVio = 9.
    tick(m, n, 9.)
    assert events(m, 'vio_off') == ['']
    m.returnFile = tmp_path/'return.request'
    m.returnFile.touch()
    tick(m, n, 9.05)
    assert not events(m, 'rtl_start') and m.reference(9.05)[1] == 0.
    tick(m, n, 9.27)
    assert m.stage == 'brake' and not n.locked
    n.vel[:] = 0.
    tick(m, n, 10.)
    tick(m, n, 11.)
    m.online = True
    assert m.scanYaw == pytest.approx(0.)
    n.yaw = m.scanYaw+m.sweep
    m.crossChecked = True
    m.confirm = 3
    m.mapReadyAt = m.resetAt = 11.3
    tick(m, n, 11.3)
    assert m.stage == 'probe'
    tick(m, n, 12.2)
    assert not events(m, 'rtl_start')
    n.vioReady = True
    n.lastVio = n.lastCoupled = 12.3
    tick(m, n, 12.3)
    assert n.locked and m.stage == 'back_entry' and m.index == 0
    assert [event for _, event, _ in m.status[-4:]] == ['vio_map','rtl_start','wp_return','back_entry']
    assert not events(m, 'wp_resume')
    assert m.reference(12.3)[2] == pytest.approx(n.yaw)


def test_explicit_p01_skips_return_detour_and_restores_heading_before_alignment():
    m, n = launch(plan())
    m.xy[-1] = m.home
    m.hasHeading = True
    m.points[-1].update(yaw=0., h=.71)
    for t in (6., 8., 11., 11.6):
        at_goal(m, n)
        if m.index == 2:
            m.commandYaw = n.yaw = 0.
        tick(m, n, t)
    assert events(m, 'wp_dock') == ['3'] and not events(m, 'back_entry')
    assert m.finalLeg and m.stage == 'home'
    assert np.allclose(m.reference(11.6)[0], m.home)
    assert m.targetZ == pytest.approx(m.base_z+.71)
    n.lastTag = 12.
    tick(m, n, 12.)
    assert m.stage == 'home'
    n.yaw = YAW0
    n.lastTag = 15.
    tick(m, n, 15.)
    assert m.stage == 'align'


def test_already_returning_request_is_idempotent(tmp_path):
    spec = plan()
    spec['points'] = spec['points'][:1]
    m, n = launch(spec)
    at_goal(m, n)
    tick(m, n, 7.)
    m.returnFile = tmp_path/'return.request'
    m.returnFile.touch()
    tick(m, n, 7.1)
    tick(m, n, 7.2)
    assert m.stage == 'home' and events(m, 'wp_return') == events(m, 'rtl_requested') == ['']
    assert not events(m, 'rtl_start')


def test_early_return_does_not_override_navigation_loss(tmp_path):
    m, n = launch(plan())
    m.returnFile = tmp_path/'return.request'
    m.returnFile.touch()
    m.step(5., n, True, True, np.nan)
    assert m.reason == 'waypoint_aiding_lost' and not events(m, 'wp_return')


def test_explicit_p01_slows_before_plate_edge_and_respects_lower_requested_speed():
    m, n = launch(plan())
    m.xy[-1] = m.home
    m.leg(6., len(m.points)-1)
    for i, (distance, cap) in enumerate(((1.8,.9),(1.53,.73),(1.25,.46),(.9,.46),(.68,.46))):
        n.pos[:2] = m.home+[0.,distance]
        n.yaw = m.commandYaw = -np.pi/2
        tick(m, n, 6.+i*.1)
        m.guidance(n)
        assert m.reference(6.+i*.1)[1] == pytest.approx(cap)


@pytest.mark.parametrize("age,dist,brake,lock,turn",[
    (.04,.15,False,True,True),(.14,.15,False,False,False),
    (.04,.35,False,True,False),(.04,.6,False,False,False),(.04,.15,True,True,False)])
def test_manual_dock_needs_tag_and_leaves_brake_in_charge(age,dist,brake,lock,turn):
    m,n = launch(dict(plan(),manual=True,moving=2,crossing=[{}]))
    m.xy[-1] = m.home
    m.leg(6.,len(m.points)-1)
    n.pos[:2] = m.home+[0.,dist]
    n.lastTag = 6.1-age
    n.lastVio = n.lastFlow = n.lastAlt = 6.1
    m.tofBrake = brake
    n.vel[:] = 0.
    m.control(6.1,n,up=np.array([0.,0.,1.]))
    assert bool(m.dockCapture) == lock
    assert bool(m.arrivalYaw) == turn
    assert m.tofBrake == brake


def test_speed_above_web_limit_is_rejected_by_runner(tmp_path):
    from rmuc2027_station.mission_plan import MAX_SPEED
    spec = plan()
    spec["points"][1]["speed"] = MAX_SPEED+.001
    src = tmp_path/"waypoint.json"
    src.write_text(json.dumps(spec))
    with pytest.raises(ValueError):
        loadPlan(src)


@pytest.mark.parametrize('age,dist,capture',[(.04,.30,True),(.18,.30,False),(.04,.50,False)])
def test_return_to_p01_hands_off_on_recent_tag(age,dist,capture):
    m,n = launch(dict(plan(),manual=True,moving=2,crossing=[{}]))
    m.finalLeg=True
    m.startReturn(6.,-1)
    n.pos[:2] = m.home+[0.,dist]
    n.lastTag,n.lastAlt = 6.1-age,6.1
    n.lastVio = n.lastFlow = 6.1
    n.vel[:] = 0.
    m.egoRef = (m.home.copy(),np.array([0.,-.70]),np.zeros(2))
    m.egoAim = np.array([0.,-.70])
    m.control(6.1,n,up=np.array([0.,0.,1.]))
    assert bool(m.dockCapture)==capture
    if capture:
        assert m.dockSpeed <= .42


@pytest.mark.parametrize('clear,locked', [(True,True),(False,True),(True,False)])
def test_blocked_rtl_from_stopped_position(clear,locked):
    from types import SimpleNamespace
    from navigation.rmuc2027_avoid import DetourRetry
    m,n=launch(plan())
    m.leg(4.,1)
    n.pos=np.r_[.3,4.,m.cruise]
    n.locked=locked
    samples=[]
    def margin(p,guard,supported):
        samples.append(p.copy())
        return 1. if clear or p[1]>3. else -.1
    m.returnField=SimpleNamespace(margin=margin)
    retry=DetourRetry('tof')
    for t in (5.,6.,7.):
        retry.failed(t,m,'blocked',1.)
    assert m.rtlAt==7.
    n.vel[0]=.4
    tick(m,n,7.1)
    assert not m.returning
    n.vel[:]=0.
    tick(m,n,7.6)
    assert m.returning
    if clear and locked:
        assert m.stage=='home' and m.finalLeg and events(m,'rtl_direct')
        np.testing.assert_allclose(samples[0][:2],n.pos[:2])
        np.testing.assert_allclose(m.reference(7.6)[0],m.home)
    else:
        assert m.stage=='back_entry' and m.index==0 and events(m,'rtl_fallback')


def test_normal_home_skips_previous_waypoints():
    from types import SimpleNamespace
    m,n=launch(plan())
    m.returnField=SimpleNamespace(margin=lambda *args:1.)
    m.leg(4.,2)
    at_goal(m,n)
    tick(m,n,5.)
    tick(m,n,5.6)
    assert m.returning and m.finalLeg and m.stage=='home'
    assert events(m,'rtl_direct')


def test_return_scan_holds_until_clear(monkeypatch):
    from types import SimpleNamespace
    from itertools import count
    from mission import rmuc2027_waypoints as wp
    m,n=launch(plan())
    m.leg(4.,1)
    n.pos=np.r_[.3,4.,m.cruise]
    n.vel[:]=0.
    m.returnField=SimpleNamespace(margin=lambda *args:1.)
    m.rtlAt=5.
    monkeypatch.setattr(wp,'time',SimpleNamespace(monotonic=count(0.,.0002).__next__))
    tick(m,n,5.)
    assert not m.returning and m.reference(5.)[1]==0.
    for i in range(1,60):
        tick(m,n,5.+i*.01)
        if m.returning:
            break
    assert m.stage=='home' and events(m,'rtl_direct')


@pytest.mark.parametrize('blocked', [None,'flow','alt','moving','map'])
def test_probe_can_refresh_map_when_both_vio_and_registration_stop(blocked):
    m,n = launch(plan())
    m.stage,m.fault,m.since = 'probe',5.,8.
    m.waitForMap=m.crossChecked=m.backtrack=True
    m.mapReadyAt=None if blocked=='map' else 8.
    m.resetAt,m.refineAt,m.viewSince,m.scanAt=8.,9.9,8.,8.
    m.confirm=0
    n.locked=n.vioReady=False
    n.lastCoupled=n.lastFix=8.7
    n.lastFlow=9.8 if blocked=='flow' else 10.
    n.lastAlt=9.8 if blocked=='alt' else 10.
    n.vel[:]=[.25 if blocked=='moving' else 0.,0.,0.]
    n.yaw=m.activeHeading=m.scanYaw+m.sweep
    m.step(10.,n,True,True,.58)
    assert bool(events(m,'map_turn'))==(blocked is None)
    assert not n.locked and m.stage=='probe' and m.confirm==0
