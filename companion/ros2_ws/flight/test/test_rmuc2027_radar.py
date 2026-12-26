"""从原图到双板补偿，含盲检索候选、时间对齐和拒绝路径。"""
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_edge_fit as camera
from perception.rmuc2027_radar import RadarAid, Observation, detect, project, position
from perception.rmuc2027_radar_board import DOTS, PANELS, SIZE, loadBoard
from navigation.rmuc2027_global import GlobalRetriever, mirror
from navigation.rmuc2027_navigation import processImage

CFG = Path(__file__).resolve().parents[1]/'assets/rmuc2027_radar_sim.json'


def scene(team='blue'):
    b = loadBoard(CFG,team)
    yaw = np.arctan2(-b.normal[1],-b.normal[0])
    p = np.r_[b.center+8*b.normal,yaw,0.,0.]
    # 使用独立的整像素掩膜，整张图只给检测端提供俯仰和滚转。
    x,y = np.meshgrid(np.arange(640),np.arange(480))
    x = (x-325)*8/365.323744
    y = (242.568563-y)*8/365.323744
    gray = np.full(x.shape,16,'u1')
    for c in PANELS:
        gray[(abs(x-c)<SIZE[0]/2)&(abs(y)<SIZE[1]/2)] = 128
    for u,v in DOTS:
        gray[(x-u)**2+(y-v)**2<=.09**2] = 3
    return b,p,gray


@pytest.mark.parametrize('team',['red','blue'])
def test_decode(team):
    b,p,im = scene(team)
    o = detect(im,0.,0.)
    assert o.contrast>70.
    np.testing.assert_allclose(o.pixels,project(b,p,np.zeros(3)),atol=.35)
    xy,rms = position(b,o,p,np.zeros(3))
    assert rms<.3 and np.linalg.norm(xy-p[:2])<.025
    assert position(b,o,mirror(p),np.zeros(3)) is None
    assert position(b,Observation(o.pixels[::-1],o.contrast,o.span),p,np.zeros(3)) is None
    assert project(b,mirror(p),np.zeros(3)) is None
    for invalid in (im[:,::-1],im[::-1],im[::-1,::-1],np.zeros_like(im)):
        assert detect(invalid,0.,0.) is None
    im[:,:325] = 0
    assert detect(im,0.,0.) is None


def test_raw_overlay(tmp_path):
    b,p,gray = scene()
    raw = cv2.cvtColor(gray,cv2.COLOR_GRAY2RGB)
    front = SimpleNamespace()
    file = tmp_path/'front_0010.jpg'
    capture = (1.,p,None,np.zeros(4),-100.)
    result = processImage(front,raw,capture,None,None,None,path=file,radar=True)
    assert result[3] and len(json.loads((tmp_path/'tracks_0010.json').read_text())['radar_pixels'])==7
    np.testing.assert_array_equal(result[1],gray)
    np.testing.assert_array_equal(raw[:,:,0],gray)
    processImage(front,raw,capture,None,None,None,path=file)
    assert 'radar_pixels' not in json.loads((tmp_path/'tracks_0010.json').read_text())


def test_survey(tmp_path):
    with pytest.raises(ValueError):
        loadBoard(CFG,'blue',requireSurvey=True)
    with pytest.raises(ValueError):
        RadarAid(loadBoard(CFG,'red'),np.zeros(3))
    cfg = json.loads(CFG.read_text())
    file = tmp_path/'board.json'
    cfg['blue']['source']='surveyed'
    file.write_text(json.dumps(cfg))
    RadarAid(loadBoard(file,'blue',requireSurvey=True),np.zeros(3))
    for row in ({'inward_deg':0.},{'face_center_m':[14.58,.16,3.7]},
                {'face_center_m':[14.58,0.,3.75]},{'face_center_m':[14.58,0.,3.65]},
                {'face_center_m':[np.nan,0,3.7]},cfg['red']):
        file.write_text(json.dumps({**cfg,'blue':{**cfg['blue'],**row}}))
        with pytest.raises(ValueError):
            loadBoard(file,'blue')


def test_filter():
    b,p,gray = scene()
    aid = RadarAid(b,np.zeros(3),io.StringIO(),simulation=True)
    obs = detect(gray,0.,0.)
    shift = np.zeros(4)
    nav = SimpleNamespace(locked=True,lastTag=-10.,lastFlow=1.,lastAlt=1.,lastFix=-10.,
                          shift=shift,applyDelta=lambda d:np.add(shift,d,out=shift))
    def fuse(t,dx=.22,stage='out',lag=.03):
        pose = p.copy()
        pose[0]+=dx
        nav.lastFlow=nav.lastAlt=t
        return aid.fuse(t,(t-lag,pose,None,np.zeros(4),-10.),obs,nav,stage)
    assert fuse(1.)=='confirm'
    assert fuse(1.04)=='applied'
    assert -.020001<shift[0]<-.01 and np.all(shift[2:]==0.)
    saved = shift.copy()
    assert fuse(1.04)=='stale'
    assert fuse(1.25,lag=.18)=='stale'
    assert fuse(1.3,stage='descend')=='guard'
    assert fuse(1.4,dx=.6)=='innovation'
    assert fuse(1.5)=='confirm'
    assert fuse(1.55,dx=-.1)=='confirm'
    nav.lastTag=1.6
    assert fuse(1.6)=='guard'
    nav.locked=False
    assert fuse(2.)=='guard'
    np.testing.assert_array_equal(shift,saved)


def test_blind_filter():
    b,p,im = scene()
    rgb = cv2.cvtColor(im,cv2.COLOR_GRAY2RGB)
    nav = object.__new__(GlobalRetriever)
    nav.color=True
    nav.lever=camera.LEVER.copy()
    p[:3]-=nav.lever
    nav.coarse=lambda *a:(0.,0.)
    nav.seeds=lambda *a:[]
    nav.refine=lambda *a:[mirror(p),p]
    nav.quality=lambda *a:(.9,.8,60,60)
    nav.rangeDelta=lambda *a:0.
    fix=SimpleNamespace(update=np.zeros(4),reason='ok',ok=True,count=98,lines=40,
                        markings=8,structure=23,residual=.2,sigma=.01)
    nav.edges=SimpleNamespace(forImage=lambda gray:SimpleNamespace(register=lambda *a,**kw:fix))
    assert nav.locate(rgb,0.,0.,1.)['reason']=='ambiguous'
    nav.radar=b
    reply=nav.locate(rgb,0.,0.,1.)
    assert reply['ok'] and reply['radarDiscarded']==1
    np.testing.assert_allclose(reply['pose'],p)
    nav.refine=lambda *a:[mirror(p)]
    reply=nav.locate(rgb,0.,0.,1.)
    assert reply['reason']=='radar_conflict' and reply['pose'] is None


@pytest.mark.parametrize('team',['red','blue'])
def test_coplanar_xyz(team):
    from perception.rmuc2027_radar import position3d
    board,pose,_ = scene(team)
    pose[1:] += [.25,-.35,.032,-.05,.02]
    lever = np.array([.056,.03,.018])
    pixels = project(board,pose,lever)
    obs = Observation(pixels,80.,np.ptp(pixels[:,0]))
    xyz,rms = position3d(board,obs,pose[3:],lever)
    np.testing.assert_allclose(xyz,pose[:3],atol=1e-8)
    assert rms < 1e-8
    pose[2] += .2
    assert position(board,obs,pose,lever) is None
