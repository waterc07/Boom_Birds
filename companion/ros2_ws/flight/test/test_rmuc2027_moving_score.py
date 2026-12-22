"""从 Gazebo 同戳真值复核绕障，不使用规划器输出作为实飞航迹。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(TOOLS/'rmuc2027_station'))
from mission_plan import HOME
from simulation.rmuc2027_movers import parameters, saveMovers
from score_plan import classify, moving_stats


PLAN = dict(moving=1, points=[dict(x=-1.4, y=4., speed=1.5), dict(x=1.6,y=4.,speed=2.)],
            fault=2, gap=2.2)
EVENTS = [(1.,'out',''), (2.2,'ego_start','1'), (2.6,'ego_replan','2'), (5.,'wp_reached','1'),
          (6.,'vio_off',''), (8.8,'vio_map',''), (9.,'wp_reached','2'), (9.1,'wp_return','')]


def record(folder, *, shift=.75, stall=False, freeze=False, skew=False):
    cfg = parameters(PLAN['moving'])
    (folder/'movers.json').write_text(json.dumps(cfg))
    t = np.arange(0.,11.,.01)
    axes = np.asarray(cfg['axes'])
    displacement = -np.cos(2*np.pi*t[:,None]/cfg['periods'])*cfg['amplitudes']
    boxes = cfg['centers']+axes*displacement[:,:,None]
    if freeze:
        boxes[:,2] = boxes[0,2]
    saveMovers(folder, np.c_[t+float(skew)*.001,boxes.reshape(len(t),9)])
    direction = np.array([-1.4,4.])-HOME[:2]
    direction /= np.linalg.norm(direction)
    along = np.clip(t-3.,-1.8,1.8)
    if stall:
        along[(t>=3.) & (t<3.2)] = 0.
        along[t>=3.2] -= .2
    pos = np.array(cfg['centers'])[0]+axes[0]*shift+np.outer(along,[*direction,0.])
    np.savetxt(folder/'pose.csv',np.c_[t,pos,np.tile([0.,0.,0.,1.],(len(t),1))],
               delimiter=',',header='t,x,y,z,qx,qy,qz,qw')
    replies = [dict(t=2.,ms=15.,used=False,speed=.4),
               dict(t=2.2,ms=5.,used=True,speed=.2,seq=1),
               dict(t=2.6,ms=6.,used=True,speed=.7,seq=2)]
    (folder/'ego.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in replies))


def score(folder, events=EVENTS, **changes):
    row = dict(cad_ok=1,px4_ok=1,tag_ok=1,land_ok=1,relocked=1,vio_cut=1,vio_ok=1,
               return_time_pct=99.,auto_disarm=1,arm_to_disarm_s=29.,wall_arm_to_disarm_s=30.)
    moving_stats(row,folder,PLAN,events)
    row.update(changes)
    classify(row,PLAN,{name:t for t,name,_ in events},True,[])
    return row


def test_passage_and_clock(tmp_path):
    record(tmp_path)
    r = score(tmp_path)
    assert r['success'] == r['strict_30'] == r['ego_continuous'] == r['ego_inflight'] == 1
    assert r['ego_requests'] == 3 and r['ego_plans'] == 2
    assert r['ego_p95_ms'] == pytest.approx(14.1)
    assert r['ego_min_mps'] == pytest.approx(1.)
    assert 2.48 < r['ego_entry_s'] < 2.52 < r['ego_nearest_s'] < 3.48 < r['ego_exit_s'] < 3.52
    assert r['moving_box'] == 1 and r['moving_guard_m'] > 0 and r['moving_margin_m'] > .25
    assert r['moving_gap_s'] == pytest.approx(.01)
    assert r['moving_span1_m'] == pytest.approx(.24)
    assert abs(r['moving_nearest_s']-3.) < .2
    for key in ('arm_to_disarm_s','wall_arm_to_disarm_s'):
        late = score(tmp_path, **{key:30.001},pass_30=1,wall_pass_30=1)
        assert late['success'] and not late['strict_30']
        assert not late['wall_success_30' if key.startswith('wall') else 'success_30']


@pytest.mark.parametrize('case', ['freeze','collision','no_ego','no_cut','no_lock'])
def test_failed_evidence(tmp_path,case):
    record(tmp_path,shift=0. if case=='collision' else .75,freeze=case=='freeze')
    if case=='no_ego':
        (tmp_path/'ego.jsonl').write_text('')
    row = score(tmp_path,vio_cut=int(case!='no_cut'),auto_disarm=int(case!='no_lock'))
    assert row['success'] == row['strict_30'] == 0
    assert (row['moving_margin_m'] < 0) == (case=='collision')
    assert row['moving_motion_ok'] == int(case!='freeze')


def test_no_nearest_time_matching(tmp_path):
    record(tmp_path,skew=True)
    with pytest.raises(ValueError,match='unsynchronised'):
        score(tmp_path)


@pytest.mark.parametrize('case',['brake','stall','hover_plan'])
def test_continuity_is_stricter_than_success(tmp_path,case):
    record(tmp_path,stall=case=='stall')
    events = EVENTS + ([(3.,'ego_brake','stale')] if case=='brake' else [])
    row = score(tmp_path,events,**({'ego_inflight':0} if case=='hover_plan' else {}))
    assert row['success'] and not row['strict_30']
    assert row['ego_continuous'] == int(case=='hover_plan')
    assert row['ego_brakes'] == int(case=='brake')
    if case=='stall':
        assert row['ego_min_mps'] == 0.



def test_no_gaps_or_late_evidence(tmp_path):
    record(tmp_path)
    row = dict(disarm_s=12.)
    moving_stats(row,tmp_path,PLAN,EVENTS)
    assert row['moving_trace_ok'] == 0
    for name in ('movers.csv','pose.csv'):
        source = tmp_path/name
        rows = source.read_text().splitlines(keepends=True)
        source.write_text(''.join(rows[:310]+rows[321:]))
    row = score(tmp_path)
    assert row['moving_gap_s'] > .1 and not row['moving_trace_ok'] and not row['success']


def test_plan_received_only_after_passing_box(tmp_path):
    record(tmp_path)
    (tmp_path/'ego.jsonl').write_text(json.dumps(dict(t=6.,ms=2.,used=True,speed=.4,seq=1)))
    row = score(tmp_path)
    assert row['ego_plans'] == 1 and row['ego_first_plans'] == row['success'] == 0



@pytest.mark.parametrize('kind,seq,ok', [
    ('tof_bypass','',1), ('ego_start','1',1), ('ego_start','',0), ('ego_replan','2',0)])
def test_fixed_obstacle_counts_ego_starts_not_replans(kind,seq,ok):
    from score_plan import course_and_clearance
    plan = dict(obstacle=True,points=[dict(x=HOME[0]+6.,y=HOME[1],h=.58)])
    track = [dict(tvx=1.,tvy=0.,tyaw=0.,tx=HOME[0]+x,ty=HOME[1]+1.,tz=HOME[2]+.58)
             for x in range(7)]
    row = {}
    events = [(1.,kind,seq), (2.,'ego_replan','3'), (3.,'ego_brake','stale'),
              (5.,'tof_brake',''), (6.,'brake','')]
    course_and_clearance(row,plan,track,events)
    assert row['obstacle_margin_m'] > 0 and row['obstacle_ok'] == row['bypasses'] == ok
    assert row['brakes'] == 2
    course_and_clearance(row,plan,track,events+[(7.,'tof_blocked','')])
    assert row['obstacle_ok'] == 0
    track[3]['ty'] = HOME[1]
    course_and_clearance(row,plan,track,events)
    assert row['obstacle_margin_m'] <= 0 and row['obstacle_ok'] == 0
