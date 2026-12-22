"""三箱同步横穿、手动布置及真值计分，不启动 SITL。"""
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(TOOLS))
sys.path.insert(0,str(TOOLS/'rmuc2027_station'))
from mission_plan import HOME,_normalize
from simulation import rmuc2027_movers as movers
from score_plan import moving_stats,classify,course_and_clearance


def plan(variant=1):
    return dict(name='三箱横穿',moving=variant,crossing=movers.crossingPreset(variant),
                points=[dict(x=x,y=4.,h=.58,speed=v,hold=0.) for x,v in ((-1.4,1.56),(1.6,2.5))],
                fault=2,gap=2.2)


@pytest.mark.parametrize('variant',[1,2,3])
@pytest.mark.parametrize('manual',[True,False])
def test_joint_geometry(tmp_path,variant,manual):
    p=plan(variant)
    if manual:
        p['crossing'][0].update(phase=180.,axis=-145.,amp=.12,sx=.25,sy=.23,sz=.88)
        p['crossing'][2].update(amp=0.)
    assert _normalize(p)==p
    world=ET.Element('world')
    movers.addMovers(world,tmp_path,variant,p['crossing'])
    assert len(world)==3
    for i,item in enumerate(world):
        spec=p['crossing'][i]
        pose=np.fromstring(item.findtext('pose'),sep=' ')[:3]
        axis=np.fromstring(item.findtext('joint/axis/xyz'),sep=' ')
        amp=float(item.findtext('joint/axis/dynamics/spring_reference'))
        k=float(item.findtext('joint/axis/dynamics/spring_stiffness'))
        assert amp==pytest.approx(-spec['amp']*np.cos(np.radians(spec['phase'])))
        assert 2*np.pi*np.sqrt(movers.MASS/k)==pytest.approx(spec['period'])
        np.testing.assert_allclose(axis,[np.cos(np.radians(spec['axis'])),np.sin(np.radians(spec['axis'])),0.])
        np.testing.assert_allclose(pose+amp*axis,[spec['x'],spec['y'],2.422])
        for name in ('collision','visual'):
            size=np.fromstring(item.findtext(f'link/{name}/geometry/box/size'),sep=' ')
            np.testing.assert_allclose(size,[spec['sx'],spec['sy'],spec['sz']])


@pytest.mark.parametrize('override',[
    dict(x=14.),dict(y=-7.25),dict(axis=361.),dict(amplitude=1),
    dict(phase=90.),dict(amp=-.2),dict(period=0.),dict(sx=.02),
    dict(sy=1.2),dict(sz=float('nan')),dict(sx=True),dict(y='3'),
    dict(x=HOME[0],y=HOME[1]),dict(x=-1.4,y=4.),dict(x=1.6,y=4.),
    dict(x=HOME[0]+1.,y=HOME[1],axis=0.,amp=.9),
    dict(x=-.2513,y=2.5131),dict(x=-.8,y=2.5131,amp=.6,axis=0.,period=4.9),
])
def test_bad_sweep(override):
    p=plan()
    p['crossing'][0].update(override)
    with pytest.raises(ValueError):
        _normalize(p)


@pytest.mark.parametrize('invalid',['length','variant','keys','incomplete','fault','legacy'])
def test_reject_ambiguous_inputs(invalid):
    p=plan()
    if invalid=='length':
        p['crossing'].pop()
    elif invalid=='variant':
        p.pop('moving')
    elif invalid=='keys':
        p['crossing'][1].pop('axis')
    elif invalid=='incomplete':
        p['crossing']=None
    elif invalid=='fault':
        p['fault']=0
    else:
        p['obstacle']=True
    with pytest.raises(ValueError):
        _normalize(p)


def exercise(folder,variant=1,manual=False,stall=False,delay=0.,post=False,legacy=False,noPlan=False):
    p=plan(variant)
    if legacy:
        p['crossing']=movers.crossingPreset(variant,version=1)
    if manual:
        p['crossing'][0]['amp']=0.
    cfg=movers.parameters(variant,p['crossing'])
    if legacy:
        folder.mkdir()
        cfg.pop('rules')
    (folder/'movers.json').write_text(json.dumps(cfg))
    t=np.arange(0.,10.,.01)
    projection=-np.cos(2*np.pi*(t[:,None]-np.array([0.,delay,0.]))/cfg['periods'])*cfg['amplitudes']
    xyz=cfg['centers']+projection[:,:,None]*np.asarray(cfg['axes'])
    movers.saveMovers(folder,np.c_[t,xyz.reshape(len(t),9)])
    u=np.array([-1.4,4.])-HOME[:2]
    u/=np.linalg.norm(u)
    along=np.clip(t-1.,0.,3.76)
    if stall:
        along-=np.clip(t-3.6,0.,.2)
    xy=np.array(HOME[:2])+.99*np.array([u[1],-u[0]])+along[:,None]*u
    np.savetxt(folder/'pose.csv',np.c_[t,xy,np.full(len(t),2.422),np.tile([0,0,0,1],(len(t),1))],
               delimiter=',',header='t,x,y,z,qx,qy,qz,qw')
    events=[(1.,'out','1'),(5.,'wp_reached','1'),(6.,'vio_off',''),(9.,'wp_return','')]
    log=[dict(t=1.1,used=True,ms=12.,speed=.0),dict(t=7. if post else 2.,used=True,ms=5.,speed=.8)]
    if noPlan:
        log=[]
    (folder/'ego.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in log))
    row=dict(cad_ok=1,px4_ok=1,tag_ok=1,land_ok=1,relocked=1,vio_cut=1,vio_ok=1,
             return_time_pct=95.,auto_disarm=1,arm_to_disarm_s=29.,wall_arm_to_disarm_s=29.)
    moving_stats(row,folder,p,events)
    classify(row,p,{k:t for t,k,_ in events},True,[])
    return row


@pytest.mark.parametrize('variant',[1,2,3])
def test_all_crossing(tmp_path,variant):
    r=exercise(tmp_path,variant)
    assert r['crossing_preset']==r['crossing_sync']==1
    assert r['strict_30']==int(variant<=2)
    assert r['crossing_version']==2 and r['crossing_manual']==0
    assert r['crossing_count']==2
    assert r['crossing_spread_ms']<1.
    assert r['crossing_pass_count']==int(variant<=2)
    if variant==3:
        old=exercise(tmp_path/'legacy',variant,legacy=True)
        assert old['strict_30']==old['crossing_preset']==old['crossing_version']==1
        assert old['crossing_pass_count']==0
    assert r['ego_entry_s']==pytest.approx(1.77,abs=.011)
    assert r['ego_exit_s']==pytest.approx(3.99,abs=.011)
    assert r['moving_margin_m']==min(r[f'moving_margin{i}_m'] for i in range(1,4))


@pytest.mark.parametrize('case',['manual','delay','stall','post'])
def test_crossing_exclusions(tmp_path,case):
    r=exercise(tmp_path,**{case:.105 if case=='delay' else True})
    if case=='manual':
        assert r['strict_30'] is None and r['success'] and r['crossing_manual']
        assert r['crossing_preset']==0 and r['crossing_sync']==0
        return
    assert r['strict_30']==0
    if case=='delay':
        assert r['crossing_count']==0
    elif case=='stall':
        assert r['ego_min_mps']==0
    else:
        assert r['ego_first_inflight']==0


def test_manual_outside_path_has_no_preset_grade(tmp_path):
    r=exercise(tmp_path,manual=True,noPlan=True)
    assert r['strict_30'] is None and r['success'] and r['crossing_sync']==0


def test_abort_stops_crossing_count(tmp_path):
    exercise(tmp_path)
    events=[(1.,'out','1'),(1.3,'rtl_start',''),(1.4,'wp_return',''),(8.,'abort','')]
    row={}
    moving_stats(row,tmp_path,plan(),events)
    assert row['crossing_count']==1 and row['crossing_pass_count']==0
    assert not row['ego_continuous']


@pytest.mark.parametrize('rate,speed,valid',[(45.,1.,True),(-50.,1.,True),(23.,1.,False),(65.,.2,False)])
def test_course_turn(rate,speed,valid):
    # 速度方向跨越 ±180°，机头始终滞后 5°。
    t=np.linspace(0.,1.,51)
    angle=np.radians(180.+(t-.5)*rate)
    track=[dict(t=x,tvx=speed*np.cos(a),tvy=speed*np.sin(a),tyaw=a-np.radians(5.))
           for x,a in zip(t,angle)]
    row={}
    course_and_clearance(row,{},track,[])
    if valid:
        assert row['turn_samples']==41
        assert row['turn_p95_deg']==pytest.approx(5.)
        assert row['turn_max_deg']==pytest.approx(5.)
    else:
        assert row['turn_samples']==0 and row['turn_p95_deg'] is None



def grade_overlap(folder, cut=2.5, extra=(), stall=False, start=True, accepted=True, brake=3.):
    row=exercise(folder,stall=stall,noPlan=not accepted)
    events=[(1.,'out','1'),(cut,'vio_off',''),(brake,'brake',''),(4.3,'vio_map',''),
            (5.,'wp_reached','1'),(9.,'wp_return',''),*extra]
    if start:
        events.append((1.1,'ego_start','1'))
    events.sort()
    p=dict(plan(),fault=1)
    assert _normalize(p)==p
    moving_stats(row,folder,p,events)
    classify(row,p,{k:t for t,k,_ in events},True,[])
    return row


def test_protected_stop_only(tmp_path):
    row=grade_overlap(tmp_path,stall=True)
    assert row['ego_entry_s']<2.5<row['ego_exit_s']
    assert row['fault_in_ego']==row['strict_30']==row['ego_unforced_ok']==1
    assert row['fault_ego_speed']==pytest.approx(1.)
    assert row['fault_crossing_delta_s']==pytest.approx(2.5-row['crossing_pass_s'])
    assert row['ego_continuous']==0


@pytest.mark.parametrize('config',[
    dict(cut=1.2),dict(cut=4.9),dict(start=False),dict(accepted=False),
    dict(cut=3.70,stall=True,brake=3.8),
    dict(extra=[(2.4,'ego_resume','')]),dict(extra=[(2.4,'ego_brake','')]),
    dict(extra=[(2.6,'vio_off','')])])
def test_fault_requires_active_detour(tmp_path,config):
    row=grade_overlap(tmp_path,**config)
    assert row['fault_in_ego']==row['success']==row['strict_30']==0


@pytest.mark.parametrize('config',[dict(extra=[(3.1,'ego_brake','')]),dict(stall=True,brake=3.85)])
def test_unplanned_stop_fails_grade(tmp_path,config):
    row=grade_overlap(tmp_path,**config)
    assert row['fault_in_ego']==1
    assert row['ego_unforced_ok']==row['strict_30']==0


@pytest.mark.parametrize('count',[1,2,3])
def test_manual_without_fault(tmp_path,count):
    exercise(tmp_path,noPlan=True)
    p=plan()
    p.update(crossing=p['crossing'][:count],manual=True,fault=0,points=p['points'][:1])
    p['points'][0].update(h=.2,y=3.98)
    p=_normalize(p)
    assert p['crossing'][0]['z']==2.422
    (tmp_path/'movers.json').write_text(json.dumps(movers.parameters(1,p['crossing'])))
    samples=np.loadtxt(tmp_path/'movers.csv',delimiter=',',skiprows=1)
    (tmp_path/'movers.csv').rename(tmp_path/'all_boxes.csv')
    movers.saveMovers(tmp_path,samples[:,:1+3*count])
    row=dict(cad_ok=1,px4_ok=1,tag_ok=1,land_ok=1,ok_n=1,return_time_pct=95.,auto_disarm=1,
             arm_to_disarm_s=29.,wall_arm_to_disarm_s=29.)
    moving_stats(row,tmp_path,p,[])
    classify(row,p,dict(wp_return=9.),True,[])
    assert row['success']==row['success_30']==row['crossing_manual']==1
    assert row['strict_30'] is None and row['ego_continuous'] is None
    assert row['moving_count']==count and row[f'moving_margin{count}_m']>0.
    assert 'fault_in_ego' not in row and 'crossing_sync' not in row


@pytest.mark.parametrize('fields',[dict(manual=1),dict(manual=True,crossing=[]),
                                    dict(manual=True,crossing=plan()['crossing']*2)])
def test_invalid_manual(fields):
    with pytest.raises(ValueError):
        _normalize(dict(plan(),**fields))
