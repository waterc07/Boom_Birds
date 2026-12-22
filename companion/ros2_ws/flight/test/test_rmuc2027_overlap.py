"""175 g 航点的失锁接管、回放与进程分核。"""
from concurrent.futures import Future
from contextlib import ExitStack
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.rmuc2027_braking import DownReplay, TimedNavigator
from simulation.rmuc2027_movers import crossingPreset
from simulation.rmuc2027_sim_runtime import cpuGroups
from mission.rmuc2027_waypoints import WaypointMission


def flying(along=1.):
    m = WaypointMission(dict(name="东线", moving=2, crossing=crossingPreset(2),
                             fault=1, gap=2.2, points=[dict(x=-1.4,y=4.,h=.58,speed=1.56,hold=0.)]))
    nav = TimedNavigator(None,None)
    m.leg(3.,0)
    unit = m.segment/m.length
    nav.pos = np.r_[m.home + unit*along, m.cruise]
    nav.vel = np.r_[unit*.9,0.]
    nav.locked = nav.vioReady = m.egoActive = True
    nav.lastVio = nav.lastCoupled = nav.lastFlow = nav.lastAlt = 4.
    m.egoRef = object()
    return m,nav


@pytest.mark.parametrize("condition",["slow","inactive","no_path","no_vio","stale_vio",
                                      "stale_flow","stale_alt","early","late","brake"])
def test_no_injection(condition):
    m,n = flying(dict(early=.8,late=2.7).get(condition,1.))
    if condition=="slow":
        n.vel[:] = 0.
    elif condition=="inactive":
        m.egoActive = False
    elif condition=="no_path":
        m.egoRef = None
    elif condition=="brake":
        m.tofBrake = True
    elif condition=="no_vio":
        n.vioReady = False
    elif condition.startswith("stale_"):
        setattr(n, dict(stale_alt="lastAlt",stale_flow="lastFlow",stale_vio="lastCoupled")[condition],3.81)
    m.advance(4.,n)
    assert m.fault is None and not m.flowBypass


@pytest.mark.parametrize("stop",["alt","flow","range","timeout","progress","path"])
def test_flow_bridge(stop):
    m,n = flying()
    m.advance(4.,n)
    assert m.fault==4. and m.flowBypass
    m.advance(4.05,n)
    assert m.stage=='out' and not n.locked and not n.vioReady
    t = 6.21 if stop=='timeout' else 4.28
    n.lastFlow = 4. if stop=='flow' else t
    n.lastAlt = 4. if stop=='alt' else t
    if stop=='range':
        m.tofBrake = True
    if stop=='path':
        m.egoRef = None
    if stop=='progress':
        n.pos[:2] = m.home + m.segment*3.04/m.length
    m.advance(t,n)
    assert m.stage=='brake' and not m.flowBypass
    assert [k for _,k,_ in m.status].count('vio_off')==1


def test_cores():
    assert cpuGroups({1,5,6})=={}
    available = set(range(2,24,1))
    groups = cpuGroups(available)
    assert set().union(*groups.values())==available
    assert sum(map(len,groups.values()))==len(available)


def test_replay_owns_pixels_and_drains(tmp_path):
    pixels = np.ones((2,2))
    with ExitStack() as stack:
        worker = DownReplay(tmp_path,stack)
        saved = []
        worker.write = lambda frame,obs:saved.append(obs['flow_image'])
        worker.record(5,dict(flow_image=pixels))
        pixels[:] = 0
    assert len(saved)==1 and saved[0].min()==1
    assert json.loads((tmp_path/'replay.json').read_text())['dropped_down_frames']==0


def test_slow_replay_drops_only_preview(tmp_path):
    with ExitStack() as stack:
        worker = DownReplay(tmp_path,stack)
        worker.jobs = [Future() for _ in range(4)]
        worker.record(10,{})
        assert len(worker.jobs)==4 and worker.drops==1
        for job in worker.jobs:
            job.set_result(None)


def test_depth_replay_queue_owns_pixels_and_limits_work(tmp_path):
    saved = []
    with ExitStack() as stack:
        worker = DownReplay(tmp_path,stack)
        pixels = np.ones((32,32),dtype=np.uint16)
        worker.depth(lambda frame,m:saved.append(m),7,pixels)
        pixels[:] = 0
        worker.depthJobs[0].result()
        worker.depthJobs = [Future() for _ in range(4)]
        worker.depth(None,8,pixels)
        assert worker.depthDrops==1 and worker.drops==0
        for job in worker.depthJobs:
            job.set_result(None)
    assert len(saved)==1 and saved[0].min()==1
    assert json.loads((tmp_path/'replay.json').read_text())['dropped_tof_frames']==1


def test_edge_consensus():
    from perception.rmuc2027_downward import Downward
    sensor = object.__new__(Downward)
    distances = np.array([1.717,1.725,1.709,1.727,1.459])
    sensor.cast = lambda *a: distances
    def valid(measured=None):
        return np.isfinite(sensor.ground(np.array([0.,0.,2.]),np.eye(3),edge_range=measured))
    assert not valid() and valid(1.721)
    assert not valid(1.78) and not valid(np.nan)
    distances[[0,4]] = distances[[4,0]]
    assert not valid(1.459)
    distances[0] = distances[1] = 1.5
    assert not valid(1.502)
    distances[:] = 1.70
    assert valid()


def test_edge_requires_recent_height_and_flow():
    class Terrain:
        def ground(self, pos, rot, *, edge_range=None):
            return np.nan if edge_range is None else pos[2]-edge_range-.0305
    n = TimedNavigator(Terrain(),None)
    n.lowPassage = True
    def tick(t,d=1.72):
        n.lastFix = t
        n.processDown(t,dict(velocity_flu=None,distance=d,tag=None),np.eye(3),np.r_[0.,0.,9.80665])
    tick(1.)
    n.lastFlow = n.lastAlt = 1.
    tick(1.25)
    tick(1.28)
    assert n.edgeUpdates==0
    n.lastFlow = 1.36
    tick(1.36)
    tick(1.39,np.nan)
    tick(1.42)
    assert n.edgeUpdates==0
    tick(1.46)
    assert n.lastAlt==1.46 and n.edgeUpdates==1
    n.lastFlow = 2.2
    tick(2.2)
    tick(2.24)
    assert n.edgeUpdates==1


def test_energy_sweep_respects_geometry_and_raw_obstacles():
    from navigation.rmuc2027_dynamic import energySweep, shadowVolume
    home = np.r_[.898,1.025]
    direction = np.r_[-1.4,4.]-home
    length = np.linalg.norm(direction)
    unit = direction/length
    normal = np.r_[unit[1],-unit[0]]
    hits = home + np.array([[1.26,.05],[1.36,.23],[1.6,.29]])@np.stack([unit,normal])
    low = energySweep(1.)
    assert not len(low)
    s = energySweep(2.422)
    assert len(s)>20
    original = shadowVolume(hits,home,unit,length,None)
    calm = shadowVolume(hits,home,unit,length,None,low)
    swept = shadowVolume(hits,home,unit,length,None,s)
    assert np.array_equal(swept[:len(hits)],hits)
    assert np.array_equal(calm,original)
    assert ((swept-home)@normal).min()<-.89
    assert ((swept-home)@normal).max()>.46
    path = dict(p=home[None,:]+np.stack([unit,normal]))
    base = shadowVolume(hits,home,unit,length,path)
    padded = shadowVolume(hits,home,unit,length,path,s)
    # 已选侧重规划不再随机构位置换侧，只在外沿追加两格。
    assert np.array_equal(padded,shadowVolume(hits,home,unit,length,path,low))
    assert np.array_equal(padded[:len(base)],base)
    assert np.isclose(((padded-home)@normal).max()-((base-home)@normal).max(),.14)
