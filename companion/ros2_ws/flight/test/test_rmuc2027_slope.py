"""下视陡坡匹配及重定位后短段的传感器互锁。"""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_downward import Downward, RANGE
from scripts.rmuc2027_realtime import TimedNavigator
from mission.rmuc2027_waypoints import WaypointMission


def slope():
    d=object.__new__(Downward)
    d.cast=lambda xyz,axes: 1.6+2.5*(xyz[:,0]-RANGE[0])
    return d


def test_match_steep_slope_without_vertical_jump():
    d=slope()
    pos=np.array([0.,0.,2.4])
    assert np.isnan(d.ground(pos,np.eye(3)))
    delta=d.slopeMatch(pos,np.eye(3),1.35)
    assert delta[0]==pytest.approx(-.1,abs=.015)
    assert abs(delta[1])<.01 and abs(delta[2])<.01
    for invalid in (np.inf,np.nan,0.,.40,3.5):
        assert d.slopeMatch(pos,np.eye(3),invalid) is None


@pytest.mark.parametrize('missing',['position','flow','alt','enable',None])
def test_slope_needs_two_readings_and_current_aids(missing):
    n=TimedNavigator(slope(),None)
    n.slopeCheck=missing!='enable'
    n.pos[:]=0.,0.,2.4
    n.lastDown=1.
    n.lastAlt=0. if missing=='alt' else 1.
    n.lastCoupled=0. if missing=='position' else 1.
    n.lastFlow=0. if missing=='flow' else 1.
    obs=dict(velocity_flu=None,tag=None,distance=1.35)
    for t in (1.04,1.08):
        n.processDown(t,obs,np.eye(3),np.array([0.,0.,9.80665]))
        valid=missing is None and t>1.05
        assert n.slopeUpdates==int(valid)
        assert (n.pos[0]<0)==valid
        assert abs(n.pos[2]-2.4)<.002


@pytest.mark.parametrize('lost',['range','flow','position','brake','expired','rtl','other_leg','fast','far',None])
def test_manual_bridge_guards(lost):
    m=WaypointMission(dict(name='two',manual=True,moving=2,crossing=True,fault=1,gap=2.2,
                            points=[dict(x=-4.,y=0.,speed=3.,h=.58,hold=0.)]))
    m.leg(4.,0)
    m.fault=5.
    m.restored=6. if lost=='expired' else 11.
    n=TimedNavigator(None,None)
    n.pos[:2]=m.goal+[3. if lost=='far' else 1.5,0.]
    n.vel[0]=1. if lost=='fast' else .3
    n.lastAlt=11. if lost=='range' else 11.96
    n.lastFlow=11. if lost=='flow' else 11.96
    n.lastFix=5. if lost=='position' else 10.
    m.tofBrake=lost=='brake'
    if lost=='rtl':
        m.rtlAt=11.9
    if lost=='other_leg':
        m.inject=3
    assert bool(m.bridgeAllowed(12.,n))==(lost is None)


def test_optical_axis_depth_of_tracked_features():
    s=object.__new__(Downward)
    uv=np.array([[x,y,x,y] for x in range(6,94,10) for y in (15,36,58,86)])
    s.cast=lambda xy,rays: -2.3/rays[:,2]
    depth=s.trackDepth(np.zeros(3),np.eye(3),uv,1.32)
    assert depth==pytest.approx(2.30)
    assert s.trackDepth(np.zeros(3),np.eye(3),uv,2.23) is None
    assert s.trackDepth(np.zeros(3),np.eye(3),uv[:6],1.32) is None
    s.cast=lambda xy,rays: np.full(len(xy),np.inf)
    assert s.trackDepth(np.zeros(3),np.eye(3),uv,1.32) is None
    s.cast=lambda xy,rays: np.where(np.arange(len(xy))%2==0,-1.4,-2.7)/rays[:,2]
    assert s.trackDepth(np.zeros(3),np.eye(3),uv,1.32) is None

@pytest.mark.parametrize('manual,error,limit,cap',[
    (True,.14,None,.20),(False,.34,None,.20),(False,.18,None,.28),
    (False,2*np.pi-.11,.12,.12),(False,2*np.pi-.11,None,.28)])
def test_return_speed_near_course(manual,error,limit,cap):
    m=WaypointMission(dict(name='turn',manual=manual,moving=2,crossing=True,fault=1,gap=2.2,
                            points=[dict(x=-4.,y=0.,speed=1.6,h=.58,hold=0.)]))
    m.leg(4.,0)
    m.stage='home'
    m.goal=m.home
    m.restored,m.headingAtSwitch=5.,0.
    m.turning=m.finalLeg=m.returnCreep=True
    m.course=m.commandYaw+error
    m.speedGuard=limit
    assert m.reference(6.)[1]==pytest.approx(cap)

@pytest.mark.parametrize('block',[None,'age','yaw','range','flow','map','loss','turn','brake','position','rtl','speed','recent'])
def test_departure_after_yaw(block):
    m=WaypointMission(dict(name='turn',manual=True,moving=2,crossing=True,fault=3,gap=2.2,
                            points=[dict(x=x,y=0.,speed=3.,h=.58,hold=0.) for x in (0.,4.,7.)]))
    m.leg(5.,1)
    m.turning=block=='turn'
    m.course=0.
    if block=='loss':m.fault=5.1
    if block=='rtl':m.rtlAt=5.2
    m.tofBrake=block=='brake'
    n=TimedNavigator(None,None)
    n.pos[:2]=m.origin+[.5 if block=='position' else .08,0.]
    n.vel[0]=.55 if block=='speed' else .04
    n.yaw=.20 if block=='yaw' else .05
    t=8.1 if block=='age' else 6.
    n.lastFlow=t-(.2 if block=='flow' else .03)
    n.lastAlt=t-(.2 if block=='range' else .03)
    n.lastFix=t-(.4 if block=='map' else .21)
    n.lastVio=n.lastCoupled=t-(.04 if block=='recent' else .6)
    assert bool(m.canProbeDeparture(t,n))==(block is None)

def test_repeated_slant_ranges_do_not_create_vertical_velocity():
    d=slope()
    d.slopeMatch=lambda *args:np.array([-.01,0.,-.034])
    n=TimedNavigator(d,None)
    n.slopeCheck=True
    n.pos[:]=0.,0.,2.4
    n.lastDown=n.lastAlt=1.
    obs=dict(velocity_flu=None,tag=None,distance=1.35)
    for t in np.arange(1.04,2.4,.04):
        n.lastFlow=n.lastFix=t
        n.processDown(t,obs,np.eye(3),np.array([0.,0.,9.80665]))
    assert n.slopeUpdates>25
    assert n.vel[2]==pytest.approx(0.)
    assert n.pos[2]==pytest.approx(2.4)

@pytest.mark.parametrize('enabled,dvz,want',[(True,.16,.04),(True,.32,0.),(False,.16,0.)])
def test_vio_vertical_innovation_does_not_refresh_range(enabled,dvz,want):
    n=TimedNavigator(None,None)
    n.slopeCheck=enabled
    n.lastAlt=n.slopeStamp=5.
    state=dict(current=True,initialized=True,fresh=True,updates=1,vx=0.,vy=0.,vz=dvz,x=0.,y=0.,z=0.,yaw=0.,qx=0.,qy=0.,qz=0.,qw=1.,zupt=False)
    n.processVio(5.01,state)
    n.processVio(5.06,dict(state,updates=2))
    assert n.vel[2]==pytest.approx(want)
    assert n.lastAlt==5.



@pytest.mark.parametrize('bad',[None,'step','jump','alt','flow','pose','outlier','stale','nan','inf','reset','level'])
def test_reacquire_level_terrain_after_step(bad):
    d=object.__new__(Downward)
    d.cast=lambda xyz,axes: 2.35+np.where((xyz[:,0]-RANGE[0]>.10)&(bad=='step'),.27,0.)
    n=TimedNavigator(d,None)
    n.slopeCheck=True
    n.pos[:]=0.,0.,2.4
    n.lastDown=1.
    n.lastAlt=0. if bad=='alt' else 1.
    for i,t in enumerate((1.04,1.14 if bad=='stale' else 1.08)):
        n.lastCoupled=t-(.4 if bad=='pose' else .05)
        n.lastFlow=t-(.16 if bad=='flow' else .02)
        if i and bad in ('nan','inf'):
            missing=dict(velocity_flu=None,tag=None,distance=float(bad))
            n.processDown(1.06,missing,np.eye(3),np.array([0.,0.,9.80665]))
        if i and bad=='reset':
            n.reset()
            n.lastCoupled=t-.05
        base=2.31 if i and bad=='level' else 2.35
        if i and bad=='level':
            d.cast=lambda xyz,axes: np.full(len(xyz),base)
        dist=base-(.23 if bad=='outlier' else .13 if i and bad=='jump' else .075)
        n.processDown(t,dict(velocity_flu=None,tag=None,distance=dist),np.eye(3),np.array([0.,0.,9.80665]))
        assert n.flatUpdates==int(i==1 and bad is None)
    if bad is None:
        assert n.lastAlt==t and n.vel[2]<0.
    else:
        assert n.lastAlt<=1.


@pytest.mark.parametrize('case', ['flat','two_levels','slant','missing','stale','gap','unverified'])
def test_terrace_recovery_requires_one_level_and_three_current_returns(case):
    d = slope()
    def cast(origins, axes):
        if case == 'two_levels':
            return np.where(origins[:,0]>RANGE[0],1.52,1.62)
        if case == 'slant':
            return 1.58 + 2.*(origins[:,0]-RANGE[0])
        return np.full(len(origins),1.52)
    d.cast = cast
    n = TimedNavigator(d,None)
    n.slopeCheck = True
    n.rangeBridge = case!='unverified'
    n.pos[:] = 0.,0.,2.4
    n.lastDown = n.lastAlt = 1.
    for j,t in enumerate((1.04,1.08,1.20 if case=='gap' else 1.12)):
        n.lastFlow = t if case!='stale' else .5
        sample = dict(velocity_flu=None,tag=None,distance=np.nan if case=='missing' and j==1 else 1.60)
        n.processDown(t,sample,np.eye(3),np.array([0.,0.,9.80665]))
        assert n.flatUpdates == int(case=='flat' and j==2)
    assert n.vel[2] == pytest.approx(0.)
    assert n.pos[2] == pytest.approx(2.412 if case=='flat' else 2.4)
