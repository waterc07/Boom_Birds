"""非接触观测固定路线、相机时间窗与飞后评分。"""
import csv
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rmuc2027_station'))
import mission_plan as plans
import score_plan as score
import scene_review


@pytest.mark.parametrize('kind',['base','outpost'])
def test_preview_matches_start_without_editable_positions(monkeypatch,kind):
    checks=[]
    monkeypatch.setattr(plans,'check_lines',checks.append)
    spec={'observe':kind}
    preview,added=plans.resolve_plan(spec)
    assert not added and plans.validate_plan(spec)==preview==plans.validate_plan(preview)
    assert len(checks)==3 and preview['points'][-1]['hold']==5.1
    assert preview['observe_side']=='red'
    assert plans.HOME[0]>0 and preview['points'][-1]['x']<0
    preview['points'][0]['x']+=.5
    with pytest.raises(ValueError):
        plans.validate_plan(preview)


@pytest.mark.parametrize('bad',[None,[],1,'','other'])
def test_unknown_or_incomplete_template(bad):
    with pytest.raises(ValueError):
        plans._normalize({'observe':bad})
    with pytest.raises(ValueError):
        plans._normalize({'observe':'outpost','fault':1})


def evaluate(path, monkeypatch, answers, *, hold=True, disarm=True, secs=24., stamps=None,
             spec=None, image_shape=(480,640), returned=10., clock_ok=True):
    spec=spec or plans._normalize({'observe':'outpost'})
    row=dict(success=1,cad_ok=1,touch_s=18.,clock_ok=clock_ok,px4_ok=1,land_ok=1,tag_ok=1,auto_disarm=int(disarm),
             wall_arm_to_disarm_s=secs,arm_to_disarm_s=22.)
    with (path/'rgb.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['frame','stamp'])
        for i,t in enumerate(stamps or [9.,9.2,9.4,9.6,9.8],1):
            w.writerow([5*i,t])
            assert cv2.imwrite(str(path/f'front_{5*i:04d}.jpg'),np.zeros(image_shape,np.uint8))
    results=iter(answers)
    monkeypatch.setattr(scene_review,'classify',lambda im:(next(results),.9))
    score.assess_observation(row,spec,dict(wp_return=returned),[dict(index=len(spec['points']),t=10.,ok=hold)],path,path)
    return row


@pytest.mark.parametrize('matches,confirmed',[(2,0),(3,1),(5,1)])
def test_frame_vote_separate_from_return(tmp_path,monkeypatch,matches,confirmed):
    row=evaluate(tmp_path,monkeypatch,['outpost']*matches+['base']*(5-matches))
    assert row['observation_ok']==row['success']==row['observation_wall30']==confirmed
    assert row['observation_frames']==matches and row['observation_total']==5
    assert row['observation_return_ok']==row['flight_success']==1


@pytest.mark.parametrize('disarm,secs',[(False,22.),(True,30.01)])
def test_wall_time_and_return_gates(tmp_path,monkeypatch,disarm,secs):
    r=evaluate(tmp_path,monkeypatch,['outpost']*5,disarm=disarm,secs=secs)
    assert r['observation_ok']==1 and r['observation_return_ok']==int(disarm)
    assert not r['observation_wall30']


def test_only_distinct_exposures_while_stopped(tmp_path,monkeypatch):
    r=evaluate(tmp_path,monkeypatch,['outpost']*3,stamps=[10.-plans.SURVEY_HOLD-.01,9.,9.,9.1,9.2,10.01])
    assert r['observation_total']==3 and r['observation_ok']==0


def test_unverified_stop_no_credit(tmp_path,monkeypatch):
    r=evaluate(tmp_path,monkeypatch,[],hold=False)
    assert r['observation_total']==r['observation_ok']==0
    assert r['observation_frame'] is None


@pytest.mark.parametrize('kind',['unknown','outpost'])
def test_modified_template_cannot_confirm(tmp_path,monkeypatch,kind):
    spec=plans._normalize({'observe':'outpost'})
    spec.update(observe=kind,gap=3.)
    r=evaluate(tmp_path,monkeypatch,[],spec=spec)
    assert not r['success'] and r['observation_note']=='invalid_plan'


@pytest.mark.parametrize('kind',['outpost','base'])
@pytest.mark.parametrize('side',[None,'blue'])
def test_legacy_and_blue_plans_are_not_red_observations(tmp_path,monkeypatch,kind,side):
    spec=plans._normalize({'observe':kind})
    if side is None:
        del spec['observe_side']
    else:
        spec['observe_side']=side
    with pytest.raises(ValueError):
        plans.validate_plan(spec)
    r=evaluate(tmp_path,monkeypatch,[kind]*5,spec=spec)
    assert r['observation_note']=='invalid_plan'
    assert r['observation_ok']==r['success']==r['observation_wall30']==0


@pytest.mark.parametrize('returned',[9.9,19.])
def test_return_order(tmp_path,monkeypatch,returned):
    r=evaluate(tmp_path,monkeypatch,[],returned=returned)
    assert not r['observation_return_ok'] and not r['success']


def test_thumbnail_no_credit(tmp_path,monkeypatch):
    r=evaluate(tmp_path,monkeypatch,[],image_shape=(48,64))
    assert r['observation_total']==5 and not r['observation_ok']


def test_unsynchronized_clocks(tmp_path,monkeypatch):
    r=evaluate(tmp_path,monkeypatch,['outpost']*5,clock_ok=False)
    assert r['success'] and not r['observation_wall30']


@pytest.mark.parametrize('duration,fix,start,boxed,near,passed',[
    (5.,6.5,5.,1,1,1), (4.999,6.5,5.,1,1,0), (5.,7.,5.,1,1,0),
    (5.,6.5,4.9,1,1,0), (5.,6.5,5.,0,1,0), (5.,6.5,5.,1,0,0)])
def test_gap_and_hold_gate(tmp_path,monkeypatch,duration,fix,start,boxed,near,passed):
    import inspection_audit
    monkeypatch.setattr(inspection_audit,'auditRange',lambda *args:dict(range_ok=near,box50_ok=boxed))
    (tmp_path/'case.json').write_text('{"survey_gap_s":0.50}')
    keys=('success','wall_success_30','success_30','observation_wall30')
    row=dict.fromkeys(keys,1)
    events=[[5.,'wp_return',None],[start,'survey_gap_begin',[.5,0]],
            [5.6,'survey_gap_reset',[1,5.55]],[5.9,'survey_gap_first',5.85],
            [6.25,'survey_gap_ready',[1,3,6.2]],[fix,'survey_gap_relocked',['map',6.45]],
            [7.,'align',None]]
    score.survey_gate(row,tmp_path,events,[dict(ok=True,window_s=duration,hold_wall_s=duration)],'base',[])
    assert all(row[k]==passed for k in keys)
