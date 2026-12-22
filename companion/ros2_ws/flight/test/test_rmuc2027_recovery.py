"""Simulation-only state transitions, recovery and evidence boundaries."""
from pathlib import Path
import sys

import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_recovery import Mission, Navigator
from simulation.rmuc2027_sih import Vehicle, DOCK, WORLD, YAW0
from scripts.rmuc2027_closed_loop import simImu


def setup_flight():
    m = Mission('short',1.,1.6,1.8)
    n = Navigator(None,None)
    m.started = 1.
    m.change(5., 'entry')
    n.pos[0] -= 1.7
    n.vel[0] = -1.
    n.lastVio = n.lastCoupled = 5.
    n.vioReady = True
    n.lastAlt = n.lastFlow = 5.
    return m,n


def test_delayed_stale_watchdog():
    m,n = setup_flight()
    m.step(5.,n,True,True,1.)
    assert m.fault == 5. and m.stage=='entry' and n.locked
    m.step(5.24,n,True,True,1.)
    assert m.stage=='entry'
    m.step(5.28,n,True,True,1.)
    assert m.stage=='brake' and not n.locked and not n.vioReady
    n.vel[:]=0.
    n.lastFlow = n.lastAlt = 5.8
    m.step(5.8,n,True,True,1.)
    assert m.stage=='settle' and not m.quiet


@pytest.mark.parametrize('source,cut',[('lastFlow',.42),('lastAlt',.65)])
def test_loss_boundary(source,cut):
    m,n = setup_flight()
    m.stage='brake'
    n.lastFlow=n.lastAlt=6.
    setattr(n,source,6.-cut)
    m.step(6.,n,True,True,1.)
    assert m.stage=='brake'
    m.step(6.001,n,True,True,1.)
    assert m.reason=='flow_or_range_lost'


def test_fresh_is_not_a_new_update():
    m,n=setup_flight()
    n.vel[:]=0.
    n.reset()
    state=dict(zupt=False,initialized=True,current=True,updates=1,fresh=True,
               x=0.,y=0.,z=0.,vx=0.,vy=0.,vz=0.,qw=1.,qx=0.,qy=0.,qz=0.)
    for t in np.arange(6.,6.5,.1):
        n.processVio(t,state)
    assert not n.vioReady
    for t,count in [(6.5,2),(6.6,3),(6.7,4)]:
        n.processVio(t,dict(state,updates=count))
    assert n.vioReady
    n.processVio(6.8,dict(state,x=1.,updates=5))
    assert n.streak==0 and not n.vioReady
    assert np.linalg.norm(n.pos[:2]-DOCK[:2])==pytest.approx(1.7)


def test_require_second_view_and_separate_vio():
    m,n=setup_flight()
    m.change(6.,'probe')
    m.confirm=5
    n.lastFix=n.lastFlow=n.lastAlt=12.2
    n.vioReady=False
    m.step(12.2,n,True,True,1.)
    assert m.stage=='probe'
    m.crossChecked=True
    m.step(12.24,n,True,True,1.)
    assert m.stage=='home' and not m.recovered and m.status[-2][1]=='map_only'


def test_tag_required():
    m,n=setup_flight()
    n.pos[:]=DOCK
    n.vel[:]=0.
    m.change(7.,'home')
    n.lastAlt=n.lastFlow=8.
    m.step(8.,n,True,True,.6)
    assert m.stage=='home'
    n.lastTag=8.
    m.step(8.,n,True,True,.6)
    assert m.stage=='align'


def test_local_sih_only(tmp_path):
    with pytest.raises(ValueError):
        Vehicle(tmp_path,0,1.)
    assert np.allclose(WORLD[:,0], [np.cos(YAW0),np.sin(YAW0),0])
    assert np.allclose(WORLD[:,2],[0.,0.,-1.])


def test_imu_no_reused_endpoint():
    imu=np.arange(20)[:,None]*np.ones((20,7))
    imu[:,0]/=100
    a=simImu(imu,.01,.08)
    b=simImu(imu,.08,.18)
    assert a[-1,0]==.08 and b[-1,0]==.18
    assert np.all(np.diff(np.r_[a[:,0],b[:,0]])>0)
    assert np.allclose(a[:,1],100*a[:,0])
