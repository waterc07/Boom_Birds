from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_closed_loop import vision
from navigation.rmuc2027_recovery import Mission, Navigator
from simulation.rmuc2027_sih import YAW0, ALIGN


def home():
    n=Navigator(None,None)
    m=Mission('short',1.,1.6,1.8)
    m.started=2.
    m.aided=True
    m.restored=15.
    m.change(15.,'home')
    n.pos[:2]+=np.array([-1.,2.])
    m.pivot=n.pos[:2].copy()
    return m,n


def test_no_return_acceleration_during_turn():
    m,n=home()
    n.yaw=YAW0+1.55
    r,p,y,_=m.control(15.,n)
    assert np.hypot(r,p)<1e-7 and y==pytest.approx(YAW0+1.55)
    assert np.linalg.norm(m.control(18.,n)[:2])<1e-7
    n.yaw=YAW0
    assert np.linalg.norm(m.control(18.,n)[:2])>.05


def test_approach_speed_and_tag_required():
    m,n=home()
    n.pos[:2]=m.approach
    n.lastAlt=n.lastFlow=18.
    m.step(18.,n,True,True,.58)
    assert m.finalLeg and m.stage=='home'
    assert np.linalg.norm(m.control(18.,n)[:2])==pytest.approx(.2*3.3/9.81)
    n.pos[:2]=m.home
    m.step(18.04,n,True,True,.58)
    assert m.stage=='home'
    n.lastTag=18.08
    m.step(18.08,n,True,True,.58)
    assert m.stage=='align'


def test_reset_uses_estimate_not_truth():
    m,n=home()
    m.fault=5.
    m.change(7.,'settle')
    n.vel[:]=[.02,.04,.01]
    calls=[]
    vio=SimpleNamespace(resetFromEstimate=lambda r,v:calls.append((r,v)),
                        feed=lambda *a:dict(current=False,initialized=False,fresh=False,updates=0))
    args=(np.zeros((480,640),'u1'),[],vio,m,n,ALIGN)
    assert vision(7.,*args) is None
    assert not calls
    m.quiet=True
    assert vision(9.,*args) is None
    assert m.scanAt==9. and not calls
    m.quiet=False
    m.change(10.,'probe')
    m.hold=m.pivot.copy()
    m.crossChecked=True
    m.confirm=3
    assert not vision(15.2,*args)['fresh']
    assert np.allclose(calls[0][0],ALIGN)
    assert np.allclose(calls[0][1],n.vel)
    assert not n.vioReady and n.coupled==0
