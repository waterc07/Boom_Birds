from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_realtime import TimedNavigator
from rmuc2027_station.mission_plan import survey_plan
from mission.rmuc2027_waypoints import WaypointMission
from mission.rmuc2027_survey_gap import SurveyGap


def fixtureGap():
    m=WaypointMission(dict(survey_plan("base"),observe="base"))
    m.surveyGap=SurveyGap(.50,m.record)
    n=TimedNavigator(None,None)
    n.lastAlt=n.lastFlow=n.lastFix=5.
    n.lastCoupled=4.99
    n.vioReady=True
    n.streak=7
    m.startReturn(5.,-1)
    m.surveyGap.start(5.,n)
    return m,n


@pytest.mark.parametrize('gap',[-1,0,.10,3.1,float('nan'),float('inf')])
def test_bad_duration(gap):
    with pytest.raises(ValueError):
        SurveyGap(gap,None)


def test_real_exposure_and_seed_requirements():
    m,n=fixtureGap()
    g=m.surveyGap
    assert not n.vioReady and not n.streak and n.locked and n.lastFlow==5.
    assert [e[:2] for e in m.status if e[1] in ('wp_return','survey_gap_begin')]==[[5.,'wp_return'],[5.,'survey_gap_begin']]
    m.turning=False
    assert m.reference(5.1)[1]==0.
    assert g.blocked and not n.epoch
    f=n.snapshot(5.51,np.eye(3))
    assert g.reseed(5.52,f,n,0.) is None
    n.lastAlt=n.lastFlow=5.52
    assert g.reseed(5.52,n.snapshot(5.49,np.eye(3)),n,0.) is None
    assert g.reseed(5.52,f,n,None) is None
    assert g.reseed(5.52,f,n,.23) is None
    n.vel[0]=.8
    assert g.reseed(5.52,n.snapshot(5.51,np.eye(3)),n,0.) is None
    np.testing.assert_allclose(g.reseed(5.52,f,n,.02),[0.,0.,.02])
    assert g.reseed(5.54,f,n,0.) is None and not g.blocked and n.epoch==1


def test_new_epoch_and_independent_anchor():
    m,n=fixtureGap()
    g=m.surveyGap
    n.lastFlow=n.lastAlt=5.51
    g.reseed(5.51,n.snapshot(5.50,np.eye(3)),n,0.)
    m.updateVioPolicy(n)
    for i in range(6):
        t=5.50+i*.04
        n.lastFlow=n.lastAlt=t
        if i==5:
            n.lastFix=t-.01
        f=n.snapshot(t,np.eye(3))
        s=dict(t=t,current=True,initialized=True,fresh=i>0,epoch=1,zupt=False,
               x=0.,y=0.,z=0.,qx=0.,qy=0.,qz=0.,qw=1.,vx=0.,vy=0.,vz=0.,updates=i)
        assert not n.accept(t+.02,f,dict(s,epoch=0))
        assert n.accept(t+.02,f,s)
        g.check(t+.02,n,s)
        assert (g.first is not None)==(i>0)
        assert (g.ready is not None)==(i>=4)
        assert (g.relocked is not None)==(i==5)
    assert [e[1] for e in m.status if e[1].startswith('survey_gap')]==[
        'survey_gap_begin','survey_gap_reset','survey_gap_first','survey_gap_ready','survey_gap_relocked']
