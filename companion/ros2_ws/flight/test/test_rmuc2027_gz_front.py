"""用内存图像和导航快照验证前视时钟、重定位和低空回库。"""
from contextlib import ExitStack
import csv
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_gz_front import atExposure, FrontStream
from scripts.rmuc2027_realtime import camera, TimedNavigator
from rmuc2027_station import mission_plan
from mission.rmuc2027_waypoints import WaypointMission


def history():
    return [(1., np.r_[1., 2., 3., np.deg2rad(179.), 0., .1], np.zeros(3), np.zeros(4), .8),
            (1.1, np.r_[1.12, 2.03, 3.04, np.deg2rad(-178.), .1, -.1], np.ones(3),
             np.r_[.02, .03, .04, np.deg2rad(1.)], 1.08)]


def test_exposure_removes_map_jump_and_wraps_yaw():
    snapshots = history()
    t, pose, vel, shift, tag = atExposure(snapshots, 1.05)
    assert t == 1.05 and tag == .8
    np.testing.assert_allclose(shift, 0.)
    np.testing.assert_allclose(pose, [1.05,2.,3.,np.pi,.05,0.], atol=1.e-12)
    np.testing.assert_allclose(vel, .5)
    # 接收时 TimedNavigator.accept 会再加一次 shift 差。
    np.testing.assert_allclose(pose[:3]+snapshots[1][3][:3]-shift[:3], [1.07,2.03,3.04])
    for current, original in zip(snapshots,history()):
        for a,b in zip(current,original):
            np.testing.assert_equal(a,b)


@pytest.mark.parametrize('stamp,index',[(1.,0),(1.1,1)])
def test_exact_exposure_preserves_tag_and_shift(stamp,index):
    snapshots = history()
    for value,expected in zip(atExposure(snapshots,stamp),snapshots[index]):
        np.testing.assert_equal(value,expected)


def message(ns=50_000_000, **changes):
    stamp = SimpleNamespace(sec=1,nsec=ns)
    attrs = dict(width=640,height=480,step=1920,header=SimpleNamespace(stamp=stamp),
                 data=bytes([255,0,0])*(640*480))
    return SimpleNamespace(**{**attrs,**changes})


@pytest.fixture
def stream(tmp_path,monkeypatch):
    image = object()
    monkeypatch.setitem(sys.modules,'gz.msgs10.image_pb2',SimpleNamespace(Image=image))
    node = SimpleNamespace(subscribe=Mock(return_value=True))
    with ExitStack() as stack:
        front = FrontStream(node,stack,tmp_path)
        node.subscribe.assert_called_once_with(image,'/aircraft_175g/left/image',front.receive)
        front.history.extend(history())
        yield front,stack


def test_rgb_protobuf_payload_read_once(stream):
    front,_=stream
    template=message()
    accesses=[]
    class Image:
        header=template.header
        width,height,step=template.width,template.height,template.step
        @property
        def data(self):
            accesses.append(1)
            return template.data
    front.receive(Image())
    assert len(accesses)==1
    assert front.queue[-1][1] is template.data


def test_delayed_rgb_uses_exposure_clock_and_never_reuses_a_frame(stream,tmp_path):
    front,stack = stream
    front.receive(message(10_000_000))
    front.receive(message())
    front.receive(message(95_000_000))
    capture, rgb = front.pick(1.08,9)
    assert capture[0] == pytest.approx(1.05)
    assert capture[1][0] == pytest.approx(1.05)
    assert rgb.shape == (480,640,3)
    np.testing.assert_array_equal(rgb[0,0],[255,0,0])
    assert front.pick(1.08,10) is None
    assert front.pick(1.095,10)[0][0] == pytest.approx(1.095)
    stack.close()
    with (tmp_path/'rgb.csv').open() as log:
        rows = list(csv.DictReader(log))
    assert len(rows)==2 and float(rows[0]['age']) == pytest.approx(.03)
    counts = json.loads((tmp_path/'rgb.json').read_text())
    assert (counts['received'],counts['used'],counts['invalid'])==(3,2,0)


@pytest.mark.parametrize('changes',[dict(width=641),dict(height=481),dict(step=640),dict(data=b'')])
def test_reject_malformed_rgb_and_stale_packet(stream,changes):
    front,_ = stream
    front.receive(message(**changes))
    assert front.pick(1.08,1) is None and front.invalid==1 and front.count==0
    front.receive(message())
    assert front.pick(1.166,1) is None and front.used==0


def test_gpu_pixels_feed_vio_with_exposure_time_and_only_seed_imu(stream):
    front,_ = stream
    front.receive(message())
    capture,rgb = front.pick(1.08,1)
    vio = SimpleNamespace(epoch=1,resetFromEstimate=Mock(),
                          feed=Mock(return_value=dict(epoch=1,t=1.05,fresh=False)))
    imu = np.array([[1.04,0.,0.,0.,0.,0.,9.81],[1.05,0.,0.,0.,0.,0.,9.81]])
    seed = (np.eye(3),capture[2])
    output = io.StringIO()
    new,gray,state = camera(front,None,None,capture,vio,imu,seed,csv.writer(output),None,rgb)
    assert new is capture and state['epoch']==1 and gray.shape==(480,640)
    assert gray[0,0]==76
    vio.resetFromEstimate.assert_called_once_with(*seed)
    stamp,pixels,packet = vio.feed.call_args.args
    assert stamp==1.05 and pixels is gray
    np.testing.assert_equal(packet,imu[-1:])
    np.testing.assert_allclose(np.fromstring(output.getvalue(),sep=','),np.r_[1,1.05,1,imu[-1]])
    camera(front,None,None,capture,vio,None,None,None,None,rgb)
    assert vio.feed.call_count==1 and front._trackOverlay.record['track_status']=='paused'


def mission(height=.58, crossing=False):
    return WaypointMission(dict(name='east',fault=int(crossing),gap=2.2,moving=int(crossing),
        crossing=crossing,points=[dict(x=-1.4,y=4.,h=height,speed=1.56,hold=0.)]))


def probe():
    m = mission(crossing=True)
    m.started,m.fault,m.resetAt,m.mapReadyAt = 1.,5.,7.,8.
    m.leg(2.,0)
    m.change(7.5,'probe')
    m.crossChecked = True
    m.hold = m.xy[0]-[0.,.70]
    m.scanYaw = 0.
    nav = TimedNavigator(None,None)
    nav.lastFix=nav.lastCoupled=8.
    nav.lastAlt=nav.lastFlow=8.49
    return m,nav


def test_confirmed_retry_reverses_before_map_goes_stale():
    m,n = probe()
    m.confirm = 3
    m.mapReadyAt = n.lastFix = 8.48
    n.epoch = 2
    n.lastCoupled = -100.
    m.step(8.50,n,True,True,.58)
    assert m.backtrack and m.stage=='probe' and m.restored is None
    np.testing.assert_allclose(m.goal,m.hold+[0.,.09])


def test_probe_reverses_once_only_along_observed_segment():
    m,n = probe()
    for t in (8.5,8.55):
        m.step(t,n,True,True,.58)
        np.testing.assert_allclose(m.goal,m.hold+[0.,.09])
    assert m.stage=='probe' and m.restored is None
    assert [event for _,event,_ in m.status].count('probe_reverse')==1


@pytest.mark.parametrize('key', ['lastFix','lastCoupled','lastFlow','lastAlt','mapReadyAt'])
def test_probe_no_reverse_with_good_solution_or_missing_aids(key):
    m,n = probe()
    if key=='mapReadyAt':
        m.mapReadyAt = None
    else:
        setattr(n,key,8.3 if key in ('lastFlow','lastAlt') else 8.48)
    m.step(8.5,n,True,True,.58)
    assert not m.backtrack
    np.testing.assert_allclose(m.goal,m.hold+[0.,.42])


@pytest.mark.parametrize('height,blocked,expected',[(.20,False,.46),(.20,True,.20),(.40,False,.40)])
def test_raise_dock_approach_only_after_clearance_check(monkeypatch,height,blocked,expected):
    m = mission(height)
    def obstruction(field,a,b):
        if blocked and a[2]==.46 and b[2]==height:
            return 'blocked'
        return None
    monkeypatch.setattr(mission_plan,'_obstruction',obstruction)
    m.planApproach(None)
    m.leg(1.,0)
    assert m.targetZ==pytest.approx(m.base_z+height)
    m.startReturn(2.,-1)
    assert m.stage=='home' and m.targetZ==pytest.approx(m.base_z+expected)
    assert [d for _,e,d in m.status if e=='dock_height']==([.46] if expected>height else [])


@pytest.mark.parametrize('manual', [True,False])
def test_dock_height_skipped_on_rtl_or_direct_final_leg(manual):
    m = mission(.20)
    m.dockHeight = m.base_z+.46
    m.rtlAt = 2. if manual else None
    m.finalLeg = not manual
    m.startReturn(2.1,-1)
    assert m.targetZ==pytest.approx(m.base_z+.20)


@pytest.mark.parametrize('heights,hz',[([.40],30),([.58,.39],20),([.20],20)])
def test_front_rate_follows_lowest_waypoint(tmp_path,monkeypatch,heights,hz):
    from xml.etree import ElementTree as ET
    from simulation.rmuc2027_gz_front import prepare
    monkeypatch.setattr('simulation.gazebo_render.configurePacing',lambda world: None)
    monkeypatch.setattr('simulation.rmuc2027_scene_upgrade.upgrade',lambda *args:{})
    world = ET.fromstring("""<world><model name="rmuc2027_venue"><link name="hall"/></model>
        <model name="aircraft_175g"><link><sensor name="left"><update_rate/>
        <camera><image><format/></image></camera></sensor></link></model>
        <plugin name="gz::sim::systems::Sensors"><render_engine/></plugin></world>""")
    (tmp_path/'mission.json').write_text(json.dumps(dict(points=[dict(h=h) for h in heights])))
    prepare(world,None,tmp_path)
    assert len(world.findall(".//link[@name='hall']/collision")) == 4
    assert int(world.findtext('.//update_rate'))==hz
    assert json.loads((tmp_path/'scene.json').read_text())['front_hz']==hz


@pytest.mark.parametrize('missing',['clearance','tag','range','center',None])
def test_low_takeoff_probe_once_and_keep_vio_timeout(missing):
    m,n = mission(.20,True),TimedNavigator(None,None)
    m.step(1.,n,True,True,.2)
    if missing!='clearance':
        m.dockHeight = m.base_z+.46
    n.pos[:2] = m.home
    n.pos[2] = m.cruise
    if missing=='center':
        n.pos[0] += .10
    for t in (3.6,3.8,4.9,5.6):
        n.lastTag = t-(.3 if missing=='tag' else .01)
        n.lastAlt = t-(.3 if missing=='range' else .01)
        m.step(t,n,True,True,.2)
        assert m.stage=='takeoff'
        assert m.targetZ==pytest.approx(m.cruise+(.14 if not missing and t<4.7 else 0))
    assert sum(k=='lift_probe' for _,k,_ in m.status)==int(not missing)
    m.step(9.2,n,True,True,.2)
    assert m.stage=='abort' and m.status[-1][2]=='initial_vio_missing'
