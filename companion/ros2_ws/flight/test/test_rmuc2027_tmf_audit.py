"""送达回波的飞后真值关联、移动障碍物回库末端控制。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rmuc2027_station'))
from score_plan import detectionStats
from navigation.rmuc2027_dynamic import retimeDock


@pytest.mark.parametrize('gap,confirmed,secondId,match', [
    (False,1,4,True), (True,1,4,False), (False,0,4,False), (False,1,5,False)])
def test_detection_needs_adjacent_updates_at_delivery(tmp_path,gap,confirmed,secondId,match):
    (tmp_path/'tmf8829.json').write_text(json.dumps(dict(zones=16,offset_flu_m=[.05,0.,0.])))
    timing = 'stamp_s,arrival_s,used\n0,0.06,1\n0.05,0.11,%s\n0.1,0.16,1\n'%int(gap)
    (tmp_path/'tof_timing.csv').write_text(timing)
    rows = f'stamp_s,arrival_s,track_id,x,y,confirmed\n0,0.06,4,2,0,0\n0.1,0.16,{secondId},2,0,{confirmed}\n'
    (tmp_path/'tof_tracks.csv').write_text(rows)
    t = np.arange(0.,.21,.01)
    pose = np.zeros((len(t),8))
    pose[:,0],pose[:,1],pose[:,7] = t,t,1.
    xyz = np.tile([2.,0.,0.],(len(t),1,1))
    row = {}
    detectionStats(row,tmp_path,pose,xyz,np.array([[.3,.3,.74]]),.2)
    assert row['tmf_boxes']==int(match)
    if match:
        assert row['tmf_detection_m']==pytest.approx(2.-.16-.05-.15)
    else:
        assert row['tmf_detection_m'] is None


def test_last_turn_ends_at_low_speed_with_thrust_margin():
    t = np.arange(0.,2.04,.04)
    v = np.column_stack([np.full(len(t),1.2),np.zeros((len(t),2))])
    p = dict(t=t,v=v,p=t[:,None]*v,a=np.zeros_like(v))
    q = retimeDock(p)
    assert q['p'] is p['p']
    assert np.linalg.norm(q['v'][-1])<=.180001
    assert np.all(np.diff(q['t'])>=np.diff(t)-1e-8)
    assert np.linalg.norm(.94*q['a']+1.2*q['v'],axis=1).max()<=3.5
    assert retimeDock(dict(p,t=np.zeros_like(t))) is None


def test_shutdown_retries_isolated_server_without_faking_exit(tmp_path):
    import subprocess
    from types import SimpleNamespace
    from unittest.mock import Mock
    from simulation import rmuc2027_gz_hover as gz
    pytest.importorskip('gz.msgs10.server_control_pb2')
    server,node = Mock(),Mock()
    server.poll.side_effect = [None,None,0]
    server.wait.side_effect = [subprocess.TimeoutExpired('gz',5),0]
    node.request.return_value = True,SimpleNamespace(data=True)
    gz.GazeboVehicle.stopRenderer(SimpleNamespace(folder=tmp_path,server=server,node=node))
    assert node.request.call_count==2
    assert json.loads((tmp_path/'renderer-stop.json').read_text())['request']=='retry_accepted'
    assert not (tmp_path/'gazebo.exit').exists()
