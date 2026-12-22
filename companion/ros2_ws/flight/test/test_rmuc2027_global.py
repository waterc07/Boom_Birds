"""盲检索输入边界、几何镜像、拒识与统计口径。"""
import inspect
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_edge_fit as camera
from navigation.rmuc2027_global import GlobalRetriever, mirror, poseDistance, cylinder, N
from evaluation.rmuc2027_global_eval import classify, summarize, score


def test_no_position_or_yaw_input():
    for f in (GlobalRetriever.locate,GlobalRetriever.inspectFrame):
        assert list(inspect.signature(f).parameters)==['self','rgb','pitch','roll','distance']


@pytest.mark.parametrize('yaw',[0.,-np.pi,np.pi,2.95,-2.87])
def test_pose_folding(yaw):
    pose=np.array([2.,-1.,1.2,yaw,.1,.04])
    opposite=mirror(pose)
    assert classify(pose,opposite)[0]=='mirror'
    assert classify(pose,mirror(opposite))[0]=='correct'
    np.testing.assert_allclose(opposite[:3],[-2.,1.,1.2])
    assert np.max(np.abs(poseDistance(pose,mirror(opposite))))<1.e-10
    assert classify(pose,[*pose[:3],yaw+np.deg2rad(5.01),0,0])[0]=='other'
    assert classify(pose,pose+[0,0,.21,0,0,0])[0]=='other'


def test_reject_cannot_publish_coordinates(monkeypatch):
    nav=object.__new__(GlobalRetriever)
    monkeypatch.setattr(nav,'inspectFrame',lambda *args:dict(ok=False,reason='ambiguous',pose=[1.]*6))
    reply=nav.locate(None,0.,0.,1.)
    assert reply['pose'] is None and reply['reason']=='ambiguous'


@pytest.mark.parametrize('pitch,roll,distance',[(0.,0.,-1.),(np.nan,.2,1.),(0.,.6,1.),(0.,.2,np.inf)])
def test_bad_sensor(pitch,roll,distance):
    nav=object.__new__(GlobalRetriever)
    nav.lever=camera.LEVER.copy()
    assert nav.locate(np.zeros((480,640,3),'u1'),pitch,roll,distance)['reason']=='input'


def test_flat_image_not_a_match():
    nav=object.__new__(GlobalRetriever)
    nav.lever=camera.LEVER.copy()
    assert nav.locate(np.zeros((480,640,3),'u1'),0.,0.,1.)['reason']=='contrast'


def test_constant_camera_calibration():
    nav=object.__new__(GlobalRetriever)
    nav.lever=camera.LEVER.copy()+.01
    with pytest.raises(RuntimeError):
        nav.locate(None,0.,0.,1.)


def test_cylinder_wrap_and_layout():
    values=np.full((N+3,480,640),40.,'f4')
    values[:,241:246,323:328]=0.
    t=cylinder(np.eye(3),values)
    assert t.shape==(11,400,240) and t.flags.c_contiguous and t.dtype==np.float32
    assert t[6,200,20]==1. and t[6,200,0]==0.


def test_projection_score_has_360_degrees():
    nav=object.__new__(GlobalRetriever)
    nav.color=False
    nav.grid=np.array([[0.,0.,0.]])
    raw=np.zeros((1,120,2))
    for i in range(120):
        raw[:]=0.
        raw[0,i,0]=3.
        angles=nav.seeds(raw,1.,0.,0.,1)[0][3:]
        assert np.cos(angles[0]-np.deg2rad((i-20)*3.))>1.-1.e-8


def test_incomplete_score_rejected(tmp_path):
    truth,part=tmp_path/'truth.csv',tmp_path/'part.jsonl'
    truth.write_text('id,pair\n0001,0\n')
    part.write_text('{"id":"0001","color":true}\n')
    with pytest.raises(ValueError,match='incomplete'):
        score(SimpleNamespace(truth=truth,inputs=[part]))


def test_statistics_dont_hide_wrong_output():
    base=dict(pair='p',elapsedMs=150.,yaw_deg=1.,xy_m=.06,xyz_m=.08,opposite=False)
    rows=[dict(base,ok=True,result='correct',raw='correct',reason='ok'),
          dict(base,ok=False,result='reject',raw='mirror',reason='ambiguous'),
          dict(base,pair='q',ok=True,result='other',raw='other',reason='ok',xyz_m=2.),
          dict(base,pair='q',ok=True,result='mirror',raw='mirror',reason='ok',xyz_m=10.,opposite=True)]
    report=summarize(rows)
    assert report['n']==4 and report['result']['reject']==1
    assert report['result']['mirror']==1 and report['raw']['mirror']==2
    assert report['xyz']['max']==.08 and report['acceptedXYZ']['max']==10.
