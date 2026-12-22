"""交叉障碍试验的 TMF 噪声、时间戳和按采集姿态投影。"""
from contextlib import ExitStack
import csv
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation.rmuc2027_avoid import DepthStream, project
from perception.rmuc2027_tmf8829 import RangeNoise, Sensor


class Wall:
    def trace(self, origins, directions):
        return (11.-origins[:,0])/directions[:,0],None


class Reader:
    needsEdges = True
    nearest = None
    count = 0
    status = 'clear'
    last = -100.

    def __init__(self):
        self.frames = []

    def tick(self,t,m,nav,observation):
        if observation is not None:
            self.frames.append((t,observation))
            self.last = t if len(observation)==3 else observation[3]


def makeStream(tmp_path,stack,seed=0):
    r = Reader()
    stream = DepthStream(tmp_path,None,Wall(),None,None,[],stack,controller=r,noisy=seed)
    m = SimpleNamespace(approach=np.array([14.,0.]),goal=np.array([14.,0.]),home=np.zeros(2),
                        bypass=None,speedGuard=None,stage='out')
    nav = SimpleNamespace(pos=np.array([10.,0.,2.]),yaw=0.,yawOffset=0.,vel=np.zeros(3))
    return stream,r,m,nav


def records(tmp_path):
    with (tmp_path/'tof_timing.csv').open() as f:
        return list(csv.DictReader(f))


def packets(path):
    return np.fromfile(path,dtype=[('stamp','<f8'),('mm','<u2',(32,32))])


@pytest.mark.parametrize('seed',[True,-5,1.0,'32',None])
def test_invalid_seed(seed):
    with pytest.raises(ValueError):
        RangeNoise(seed)


@pytest.mark.parametrize('distance',[.5,1.2,2.1])
def test_noise_distribution_in_slant_coordinates(distance):
    sensor = Sensor(None)
    n = RangeNoise(717)
    ratio = sensor.unit[:,0].reshape(32,32)
    values = []
    delays = []
    for _ in range(100):
        mm,delay,sigma,valid,dropped = n.measure(sensor,distance*ratio)
        assert valid==1024
        assert np.count_nonzero(mm)==1024-dropped
        values.extend((mm/ratio).ravel())
        delays.append(delay)
    values = np.array(values)
    assert 0.012<np.mean(values==0)<0.018
    errors = values[values>0]-1000*distance
    assert sigma==pytest.approx(15.+15.*distance/2.3)
    assert abs(errors.mean())<.3
    assert errors.std()==pytest.approx(sigma,rel=.015)
    assert .05<=min(delays)<.053<=.067<max(delays)<=.07


def test_no_echo_not_converted_to_hits():
    n = RangeNoise(501)
    mm,delay,sigma,valid,dropped = n.measure(Sensor(None),np.full((32,32),np.inf))
    assert not mm.any() and (sigma,valid,dropped)==(None,0,0)
    assert .05<=delay<=.07


def test_reproducible_frame_rng_despite_different_scene():
    s = Sensor(None)
    first,second = RangeNoise(2),RangeNoise(2)
    x = np.ones((32,32))
    first.measure(s,x)
    second.measure(s,x*np.inf)
    a,b = first.measure(s,x),second.measure(s,x)
    assert np.array_equal(a[0],b[0]) and a[1:]==b[1:]
    assert not np.array_equal(a[0],RangeNoise(3).measure(s,x)[0])


def test_arrival_is_causal_and_projection_uses_capture_pose(tmp_path):
    with ExitStack() as stack:
        stream,r,m,n = makeStream(tmp_path,stack)
        xyz = n.pos.copy()
        stream.tick(1.,m,n,xyz,np.eye(3),np.eye(3),1)
        row = dict(zip(stream.columns,stream.row(1.,m,{},0),strict=True))
        assert not r.frames and row['tof_seq']==0 and row['tof_stamp'] is None
        assert not (tmp_path/'tof_0001.png').exists()
        n.pos[:2] = [11.,1.]
        n.yaw = n.yawOffset = np.pi/2
        stream.tick(1.049,m,n,xyz,np.eye(3),np.eye(3),2)
        assert not r.frames and not (tmp_path/'tof_0002.png').exists()
        stream.tick(1.08,m,n,xyz,np.eye(3),np.eye(3),3)
        assert (tmp_path/'tof_0003.png').exists()
        row = dict(zip(stream.columns,stream.row(1.08,m,{},0),strict=True))
        assert row['tof_seq']==1
        assert (row['tof_stamp'],row['tof_arrival'])==(1.,1.08)
        assert row['tof_latency_ms']==pytest.approx(80.)
        assert row['tof_age']==pytest.approx(.08)
    (when,obs),=r.frames
    assert when==1.08 and obs[3]==1.
    assert np.allclose(obs[0][:,0],11.,atol=.12)
    assert np.max(abs(obs[0][:,1]))<.8
    raw = packets(tmp_path/'tof_raw.bin')
    noisy = packets(tmp_path/'tof.bin')
    assert len(raw)==len(noisy)==2
    assert np.all(raw['mm'][0]==944)
    assert raw['stamp'].tolist()==noisy['stamp'].tolist()==[1.,1.08]
    assert np.count_nonzero(noisy['mm'][0]==0)==row['tof_dropped']
    depth = np.where(noisy['mm'][0],noisy['mm'][0]*.001,np.inf)
    replay = project(stream.sensor,depth,xyz,np.eye(3),0.,n.vel[:2],m.goal,edges=True)
    assert all(np.array_equal(a,b) for a,b in zip(replay,obs[:3],strict=True))
    first,last = records(tmp_path)
    assert first['used']=='1' and first['arrival_s']=='1.08'
    assert last['used']=='0' and last['arrival_s']==''
    meta=json.loads((tmp_path/'tmf8829.json').read_text())
    assert meta['noise']['seed']==0 and meta['noise']['calibrated'] is False


def test_late_control_cycle_publishes_newest_once(tmp_path):
    with ExitStack() as stack:
        stream,r,m,n=makeStream(tmp_path,stack)
        # 前两帧在控制周期缺失期间同时到期。
        for i,t in enumerate((1.,1.067,1.20,1.21),1):
            stream.tick(t,m,n,n.pos,np.eye(3),np.eye(3),i)
    log = records(tmp_path)
    assert [t for t,_ in r.frames].count(1.20)==1
    assert r.frames[-1][1][3]==1.067
    assert len([row for row in log if row['used']=='1'])==len(r.frames)
    for row in log:
        if row['arrival_s']:
            assert float(row['stamp_s'])<float(row['ready_s'])<=float(row['arrival_s'])


def test_legacy_no_noise_no_delay(tmp_path):
    with ExitStack() as stack:
        stream,r,m,n=makeStream(tmp_path,stack,None)
        stream.tick(1.,m,n,n.pos,np.eye(3),np.eye(3),1)
        assert stream.columns==DepthStream.columns and len(stream.row(1.,m,{},0))==len(stream.columns)
    assert 'noise' not in json.loads((tmp_path/'tmf8829.json').read_text())
    assert not (tmp_path/'tof_raw.bin').exists() and not (tmp_path/'tof_timing.csv').exists()
    assert len(r.frames)==1 and len(r.frames[0][1])==3
    assert np.all(packets(tmp_path/'tof.bin')['mm']==944)
