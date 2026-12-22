"""核对相机输出与检测叠图的同帧关系，不启动 PX4。"""
import csv
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.rmuc2027_down_lk import LK
from perception.rmuc2027_downward import Downward
from evaluation.rmuc2027_overlays import FrontTracks, save_tags, save_vectors
from perception.rmuc2027_plates import layout
from scripts.rmuc2027_realtime import camera


class Empty:
    def trace(self, origins, rays):
        return np.full(len(origins), np.inf), np.zeros(len(origins), bool)


def read(root, stem):
    return json.loads((root/(stem+'.json')).read_text())


@pytest.mark.parametrize('color', [True, False])
def test_tracks_overlay_does_not_alter_source_or_estimator_input(tmp_path, color):
    rgb = np.full((480,640,3), [223,91,28], np.uint8)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    source = rgb.copy() if color else gray.copy()
    front = SimpleNamespace(render=lambda xyz, rot: source)
    sent = []
    def feed(t, image, imu):
        sent.append(image)
        return dict(t=t, epoch=1, fresh=True, tracks=[[44,302.,210.,300.,200.]],
                    track_status='tracking', lost_tracks=[1,2])
    vio = SimpleNamespace(feed=feed, epoch=1)
    writer = csv.writer(io.StringIO())
    imu = np.ones((3,7))
    _, nav, state = camera(front, None, None, (7.,), vio, imu, None, writer, tmp_path/'front_0005.jpg')
    assert np.array_equal(source, rgb if color else gray)
    assert np.array_equal(nav,gray) and sent[0] is nav
    raw = cv2.imread(str(tmp_path/'front_0005.jpg'))
    overlay = cv2.imread(str(tmp_path/'tracks_0005.jpg'))
    assert np.max(np.abs(raw[210,302].astype(float)-(rgb[0,0,::-1] if color else gray[0,0]))) <= 2
    assert np.max(np.abs(raw.astype(float)-overlay)[198:220,295:315])>50.
    record = read(tmp_path, 'tracks_0005')
    assert record["count"] == 1 and record["tracks"] == state["tracks"]
    assert record["lost_tracks"] == [1,2] and record["t"] == 7. and record['fresh']
    _, _, reply = camera(front, None, None, (7.04,), vio, None, None, writer, tmp_path/'front_0010.jpg')
    assert reply is None and len(sent)==1
    record = read(tmp_path, 'tracks_0010')
    assert record['track_status']=='paused' and record['count']==0 and not record['tracks']
    assert not front._trackOverlay.paths


@pytest.mark.parametrize('status', ['imu_only', 'seed', 'legacy', 'lost', 'initial'])
def test_no_ghost_track_from_previous_frame(tmp_path,status):
    front = FrontTracks()
    front.update(1., dict(epoch=1, tracks=[[7,100.,120.]], track_status='initial'))
    front.update(1.04, dict(epoch=1, tracks=[], track_status=status, lost_tracks=[7]))
    front.save(tmp_path/'front_0010.jpg', np.zeros((480,640), np.uint8))
    data = read(tmp_path, 'tracks_0010')
    assert data['count'] == 0 and data['lost_tracks']==[7] and data['track_status']==status
    assert not front.paths


def test_no_connection_across_epoch_gap_or_stale_reply():
    overlay = FrontTracks()
    for k in range(8):
        overlay.update(1.+k*.04, dict(epoch=2, tracks=[[91,100+k,120]], track_status='tracking'))
    assert len(overlay.paths[91]) == 7 and overlay.paths[91][-1] == (107,120)
    overlay.update(1.32, dict(epoch=3, tracks=[[91,70,10]], track_status='initial'))
    assert overlay.paths[91] == ((70,10),)
    overlay.update(1.65, dict(epoch=3, tracks=[[91,87,9]], track_status='initial'))
    assert overlay.paths[91] == ((87,9),)
    overlay.update(1.68, dict(t=1.60, epoch=3, tracks=[[91,90,25]], fresh=True))
    assert not overlay.paths and not overlay.record['fresh'] and overlay.record['track_status']=='stale'


def test_lk_overlay_uses_only_reported_image_inliers(tmp_path):
    lk = LK()
    rng = np.random.default_rng(7)
    first = cv2.GaussianBlur(rng.integers(10,220, (100,100), dtype=np.uint8), (5,5), 1.)
    current = cv2.warpAffine(first, np.float32([[1,0,3],[0,1,-2]]), (100,100))
    original = current.copy()
    lk.update(first,1.,np.zeros(3),0.)
    result = lk.update(current,1.,np.zeros(3),.04)
    save_vectors(tmp_path, 5, current, dict(result, dt=.04, image_t=1.))
    data = read(tmp_path, 'vectors_0005')
    pairs = np.array(data['inliers'])
    assert data['count']==result['lk_count'] and data['count']>=6 and data['t']==1.
    assert np.median(pairs[:,2:]-pairs[:,:2], axis=0) == pytest.approx([3.,-2.], abs=.1)
    assert np.array_equal(current,original)
    assert cv2.imread(str(tmp_path/'vectors_0005.png')).shape == (400,400,3)
    bad = lk.update(np.full_like(current,100),1.,np.zeros(3),.04)
    save_vectors(tmp_path, 6, bad['flow_image'], bad)
    rejected = read(tmp_path,'vectors_0006')
    assert rejected['count']==0 and rejected['lk_reason']=='low_contrast'


def test_four_decks_report_detected_and_pnp_ids_without_mutating_source(tmp_path):
    sensor = Downward(mesh=Empty(), station=1)
    _, center, yaw = layout()[0]
    r = Rotation.from_euler('z',yaw).as_matrix()
    obs = sensor.sample(2., center+[0.,0.,.50], r)
    original = obs['tag_image'].copy()
    save_tags(tmp_path, 9, obs)
    data = read(tmp_path, 'tags_0009')
    assert data['t']==2. and data['count']==len(obs['visible_ids'])==len(data['corners'])
    assert data['visible_ids']==list(obs['visible_ids']) and data['tag_ids']==list(obs['tag_ids'])
    assert len(set(data['visible_ids'])-set(data['tag_ids']))>0
    assert len(data['tag_ids'])>0 and set(data['tag_ids']).issubset(range(100,108))
    assert np.array_equal(original,obs['tag_image'])
    assert np.array_equal(np.array(data['corners']),obs['tag_corners'])
    outside = sensor.sample(2.1, center+[5.,5.,.50], r)
    assert not outside['visible_ids'] and not outside['tag_ids'] and not outside['tag_corners']
    save_tags(tmp_path, 10, outside)
    assert not (tmp_path/'tags_0010.jpg').exists()


def test_missing_images_do_not_create_files(tmp_path):
    save_tags(tmp_path, 0, {})
    save_vectors(tmp_path, 0, None, {})
    assert not list(tmp_path.iterdir())
