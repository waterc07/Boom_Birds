"""独立下视光心与板上标签同帧配准。"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027_station.down_view import deck_flow


@pytest.fixture
def capture(tmp_path):
    wp = tmp_path/'WP'
    wp.mkdir()
    # 正对 P01 板心，深度 0.4 m，标签图 1 px/mm。光流光心在 CV 系偏移 (20,-5,10) mm。
    airframe = dict(sensors_flu_m=dict(flow=[.007, -.021, -.03], down=[.002, -.001, -.02]))
    tags = dict(frame=5, t=1.25, count=2, visible_ids=[100, 101], tag_ids=[100], corners=[
        [[303, 218], [347, 218], [347, 262], [303, 262]],
        [[285, 235], [295, 235], [295, 245], [285, 245]]])
    flow = dict(frame=5, t=1.25, lk_reason='tracked', count=3, inliers=[
        [48.5, 48.5, 49.5, 49.5], [90, 90, 91, 91], [49.5, 49.5, 95, 95]])
    for name, data in [('airframe', airframe), ('tags_0005', tags), ('vectors_0005', flow)]:
        (wp/(name+'.json')).write_text(json.dumps(data))
    return wp


def change(folder, name, **fields):
    path = folder/(name+'.json')
    path.write_text(json.dumps(dict(json.loads(path.read_text()), **fields)))


def test_down_parallax_and_board_edge(capture):
    result = deck_flow(capture, 5)
    assert result['visible'] == 2 and result['used'] == 1
    assert len(result['pairs']) == 1
    offset = .39*1000*np.tan(.733038/2)/50
    assert result['pairs'][0] == pytest.approx([340-offset, 235-offset, 340, 235], abs=.001)


def test_no_lk_matches_still_has_labels(capture):
    change(capture, 'vectors_0005', lk_reason='range_or_gyro', count=0, inliers=[])
    assert deck_flow(capture, 5) == dict(pairs=[], visible=2, used=1)


@pytest.mark.parametrize('name,fields', [
    ('airframe', dict(sensors_flu_m={})),
    ('airframe', dict(sensors_flu_m=dict(flow=[0, 0, np.inf], down=[0, 0, 0]))),
    ('vectors_0005', dict(t=1.26)),
    ('vectors_0005', dict(frame=6)),
    ('vectors_0005', dict(count=1, inliers=[[48, 48, np.nan, 49]])),
    ('vectors_0005', dict(count=3, lk_reason='inconsistent')),
    ('tags_0005', dict(t=np.nan)),
    ('tags_0005', dict(count=0, corners=[], visible_ids=[], tag_ids=[])),
    ('tags_0005', dict(visible_ids=[100, 100])),
    ('tags_0005', dict(visible_ids=[100, 102])),
    ('tags_0005', dict(tag_ids=[110])),
    ('tags_0005', dict(corners=[[[1, 1]]*4]*2)),
])
def test_invalid_alignment(capture, name, fields):
    change(capture, name, **fields)
    assert deck_flow(capture, 5) is None


def test_no_cross_run_read(capture):
    assert deck_flow(capture, '../other') is None
    assert deck_flow(capture, 6) is None
    link = capture.parent/'linked'
    link.symlink_to(capture, target_is_directory=True)
    assert deck_flow(link, 5) is None
    item = capture/'vectors_0005.json'
    external = capture.parent/'other.json'
    item.rename(external)
    item.symlink_to(external)
    assert deck_flow(capture, 5) is None
