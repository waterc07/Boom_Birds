"""普通航段相对 P01 的负高度和有限板域接触复核。"""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station import mission_plan as plans
from rmuc2027_station.deck_audit import _footGap, gradeDeck
from mission.rmuc2027_waypoints import loadPlan


class Floor:
    def __init__(self, level=0.):
        self.cache={}
        self.level=level

    def nearby(self, p):
        z=self.level
        faces=np.array([[[-9.,-9.,z],[9.,-9.,z],[0.,9.,z]]])
        return faces,faces.min(1),faces.max(1)

    def margin(self,p,pad,supported):
        return abs(p[2]-self.level)-.11-pad


def route(h):
    return dict(name="普通巡航",points=[
        dict(x=0.,y=2.5,h=.4,speed=1.,hold=0.),
        dict(x=-1.,y=2.5,h=h,speed=1.,hold=0.)],fault=0,gap=.5)


@pytest.mark.parametrize("level",[0.,.6,1.3])
def test_floor_intersection_accepts_exactly_twenty_cm(monkeypatch,tmp_path,level):
    field=Floor(level)
    monkeypatch.setattr(plans,'terrain',lambda:field)
    h=level+.20-plans.HOME[2]
    mission=route(h)
    file=tmp_path/'example.json'
    file.write_text(json.dumps(mission))
    assert plans.validate_plan(mission)==loadPlan(file)==mission
    assert plans.resolve_plan(mission)==(mission,[])
    mission['points'][1]['h']-=.001
    file.write_text(json.dumps(mission))
    for entry in (plans.validate_plan,plans.resolve_plan):
        with pytest.raises(ValueError):
            entry(mission)
    with pytest.raises(ValueError):
        loadPlan(file)


@pytest.mark.parametrize('h',[.19,-.05])
def test_first_still_above_deck(h,tmp_path):
    mission=route(.2)
    mission['points'][0]['h']=h
    with pytest.raises(ValueError):
        plans.validate_plan(mission)
    file=tmp_path/'example.json'
    file.write_text(json.dumps(mission))
    with pytest.raises(ValueError):
        loadPlan(file)


@pytest.mark.parametrize('reverse',[True,False])
def test_height_change_sweeps_column_both_directions(reverse):
    class Obstacle(Floor):
        def margin(self,p,pad,supported):
            return min(super().margin(p,pad,supported),
                       np.hypot(p[0]-.02,p[2]-1.37)-.11-pad)
    ends=[(0.,1.,.4),(2.,1.,-.8)]
    if reverse:
        ends.reverse()
    assert plans._obstruction(Obstacle(),*ends) is not None
    assert plans._obstruction(Floor(),*ends) is None


def test_deck_outside_center_keeps_near_edge_and_other_pads():
    xyz=np.array([[0.,0.,1.8],[.18,0.,1.8],[1.,0.,1.8],[.8,2.,.4]])
    shoe=np.array([-.002,-.03,-.05,-1.4])
    pads=[(np.array([x,0.,1.8]),np.eye(3),np.array([.094,.083,.006])) for x in (0.,1.)]
    current=_footGap(xyz,shoe,pads,.110)
    np.testing.assert_allclose(current[:3],shoe[:3])
    assert current[3]>.006 and shoe[3]==-1.4


def test_high_gates_preserve_grader(monkeypatch,tmp_path):
    original=object()
    api=SimpleNamespace(Aircraft=original)
    def originalGrade(path,dest,arena,index):
        assert api.Aircraft is original
        return 17
    grade=SimpleNamespace(grade=originalGrade,audit_gz=api,cad=SimpleNamespace(Clearance=SimpleNamespace(arena=lambda:None)))
    assert gradeDeck(grade,tmp_path,tmp_path,route(.2))==17


@pytest.mark.parametrize("kind", ["base", "outpost"])
def test_survey_hold_through_flight_loader(monkeypatch, tmp_path, kind):
    monkeypatch.setattr(plans, "check_lines", lambda plan: None)
    mission = plans.validate_plan({"observe": kind})
    file = tmp_path/"mission.json"
    file.write_text(json.dumps(mission))
    assert loadPlan(file) == mission
    assert mission["points"][-1]["hold"] == plans.SURVEY_HOLD > 5.
    mission.pop("observe")
    mission.pop("observe_side")
    file.write_text(json.dumps(mission))
    with pytest.raises(ValueError):
        loadPlan(file)
