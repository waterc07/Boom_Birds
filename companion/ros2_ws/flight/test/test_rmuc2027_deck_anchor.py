"""左目固定板阵列复测。输入只含模拟白板和板缝。"""
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from perception import rmuc2027_edge_fit as camera
from perception import rmuc2027_plates as plates
from navigation.rmuc2027_deck_anchor import estimateDeck


def panelImage(pose, missing=False, solid=False):
    rot = Rotation.from_euler('ZYX',pose[3:]).as_matrix()
    origin = pose[:3]+rot@camera.LEVER
    yy,xx = np.mgrid[:480,:640]
    rays = np.stack([np.ones_like(xx),(camera.CENTER[0]-.5-xx)/camera.FOCAL,
                     (camera.CENTER[1]-.5-yy)/camera.FOCAL],axis=-1)@rot.T
    scale = (plates.ORIGIN[2]-origin[2])/np.minimum(-.01,rays[:,:,2])
    local = (origin+scale[:,:,None]*rays-plates.ORIGIN)@plates.BASIS
    x,y = local[:,:,0],local[:,:,1]
    if solid:
        panel = (np.abs(x)<plates.HALF[0])&(np.abs(y)<plates.HALF[1])
    else:
        panel = plates.covers(local.reshape(-1,3)).reshape(480,640)
        if missing:
            panel[(x<0)&(y>0)] = False
    return np.where(panel,245,85).astype(np.uint8)


@pytest.mark.parametrize("delta",[(.17,.02),(-.1,.13),(0.,0.)])
def test_deck_position_in_world_axes(delta,monkeypatch):
    monkeypatch.setattr(camera,'LEVER',np.array([.056,.033,.019]))
    pose = np.array([-.26,1.88,2.435,-.35,.09,-.04])
    prior = pose.copy()
    prior[:2] += delta
    correction,quality = estimateDeck(panelImage(pose),prior)
    assert .6<quality<=1.
    assert np.linalg.norm(correction + np.asarray(delta))<.025
    np.testing.assert_allclose(prior[:2]-pose[:2],delta,atol=1.e-12)


@pytest.mark.parametrize("issue",['missing','solid','bright','empty','behind','below','nonfinite','size'])
def test_deck_rejects_ambiguous_inputs(issue):
    prior = np.array([-.24,1.91,2.43,-.45,.08,.01])
    image = panelImage(prior,missing=issue=='missing',solid=issue=='solid')
    if issue=='bright':
        image.fill(255)
    if issue=='empty':
        image.fill(0)
    if issue=='behind':
        prior[3]+=np.pi
    if issue=='below':
        prior[2]=1.70
    if issue=='nonfinite':
        prior[1]=np.nan
    if issue=='size':
        image=image[:,::2]
    assert estimateDeck(image,prior) is None
