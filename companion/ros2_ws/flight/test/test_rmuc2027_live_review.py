"""27UC 单目实时观测，原始照片与叠图仅按同一次曝光计分。"""
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

tools = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(tools))
sys.path.insert(0,str(tools/'rmuc2027_station'))
from rmuc2027_station import live_review as live, panel_view, server
import mission_plan
import score_plan


def photo_set(dest):
    folder = dest/'WP'
    folder.mkdir()
    (dest/'screen.mode').write_text('live')
    records = []
    ticks = []
    rgb = []
    for i in range(5):
        frame = (i+1)*5
        stamp = 9.+i*.2
        start = round(1.e9*stamp)
        ticks.append((stamp,start))
        rgb.append((stamp,frame,stamp))
        record = dict(frame=frame,stamp=stamp,submit_ns=start+5_000_000,ready_ns=start+40_000_000,
                      detections=[dict(kind='base',side='red',box=[7,9,4,3],score=.9)])
        for name,key in [('front','photo'),('plates','overlay')]:
            path = folder/f'{name}_{frame:04d}.jpg'
            assert cv2.imwrite(str(path),np.full((480,640),frame+len(name),np.uint8))
            record[key] = sha256(path.read_bytes()).hexdigest()
        records.append(record)
    ticks.append((10.,10_000_000_000))
    for name,header,rows in [('loop',['t','start_ns'],ticks),('rgb',['stamp','frame','control'],rgb)]:
        with (folder/(name+'.csv')).open('w') as f:
            csv.writer(f).writerows([header,*rows])
    return folder,records


def review(folder,records):
    (folder/'plates.jsonl').write_text(''.join(json.dumps(q)+'\n' for q in records))
    spec = mission_plan._normalize({'observe':'base'})
    row = dict(success=1,touch_s=22.,cad_ok=1,px4_ok=1,land_ok=1,clock_ok=1,tag_ok=1,
               auto_disarm=1,arm_to_disarm_s=25.,wall_arm_to_disarm_s=25.)
    score_plan.assess_observation(row,spec,dict(wp_return=10.),[dict(index=len(spec['points']),t=10.,ok=True)],folder,folder)
    return row


@pytest.mark.parametrize('plan,side', [({},'red'), (dict(team='red',observe_side='blue'),'blue'),
                                      (dict(observe_side='red'),'red')])
def test_live_overlay_does_not_change_source(tmp_path,monkeypatch,plan,side):
    if plan:
        (tmp_path/'mission.json').write_text(json.dumps(plan))
    image = np.zeros((480,640,3),np.uint8)
    photo = tmp_path/'front_0010.jpg'
    assert cv2.imwrite(str(photo),image)
    monkeypatch.setattr(live,'detect',lambda bgr,target:[dict(kind='outpost',side=target,box=[50,42,18,17],score=.91)])
    with live.ScreenReview(tmp_path) as worker:
        worker.submit(photo,8.24,image)
    report = json.loads((tmp_path/'plates.jsonl').read_text())
    assert (report['frame'],report['stamp'])==(10,8.24)
    assert report['ready_ns']>=report['submit_ns']
    assert report['detections'][0]['side']==side
    assert report['photo']==sha256(photo.read_bytes()).hexdigest()
    assert not image.any() and not cv2.imread(str(photo)).any()
    assert cv2.imread(str(tmp_path/'plates_0010.jpg')).any()
    assert server.overlay_labels(tmp_path/'plates.jsonl')=={10:['outpost']}


@pytest.mark.parametrize('mode',['late','too_slow','missing','repeat','stamp','overlay','photo','outside','wrong_kind'])
def test_reject_non_live_credit(tmp_path,mode):
    folder,records = photo_set(tmp_path)
    for item in records[:3]:
        if mode=='late':
            item['ready_ns']=10_100_000_000
        elif mode=='too_slow':
            item['ready_ns']=item['submit_ns']+150_000_000
        elif mode=='stamp':
            item['stamp']+=.04
        elif mode=='outside':
            item['detections'][0]['box'][0]=-1
        elif mode=='wrong_kind':
            item['detections'][0]['kind']='outpost'
        elif mode in ('photo','overlay'):
            item[mode]=''
    if mode=='missing':
        records=[]
    elif mode=='repeat':
        records.append(records[1])
    result = review(folder,records)
    assert result['observation_mode']=='live'
    assert result['observation_ok']==result['success']==0
    assert result['observation_return_ok']==1
    assert result['observation_frames']<=2


@pytest.mark.parametrize('side',['blue',None])
def test_wrong_or_missing_side_cannot_win_same_class_vote(tmp_path,side):
    folder,records = photo_set(tmp_path)
    for item in records[:3]:
        detection = item['detections'][0]
        if side is None:
            del detection['side']
        else:
            detection['side'] = side
    result = review(folder,records)
    assert result['observation_side']=='red'
    assert result['observation_ready']==result['observation_total']==5
    assert result['observation_frames']==2
    assert result['observation_ok']==result['success']==result['observation_wall30']==0
    assert result['observation_return_ok']==1


def test_hold_only_counts_live_frames(tmp_path,monkeypatch):
    folder,records = photo_set(tmp_path)
    monkeypatch.setattr(panel_view,'detect',lambda *_:pytest.fail('no second inference'))
    result = review(folder,records[1:-1])
    assert result['observation_frames']==3 and result['observation_total']==5
    assert result['observation_ok']==result['observation_wall30']==1
    assert result['observation_frame']==10


def test_no_detections_from_empty_or_unrecognized_image():
    assert not panel_view.detect(np.zeros((480,640,3),np.uint8))
    assert not panel_view.detect(np.zeros((24,32,3),np.uint8))
    assert not panel_view.detect(np.random.default_rng(45).integers(0,255,(480,640,3),np.uint8))


def test_display_labels_ignore_partial_records(tmp_path):
    path=tmp_path/'plates.jsonl'
    path.write_text('{"frame":5,"detections":[]}\n{"frame":10,"detections":[{"kind":"base"')
    assert server.overlay_labels(path)=={5:[]}
    assert server.scalar('observation_mode','live')=='live'



@pytest.mark.parametrize('team,side', [('red','red'), ('blue','blue'), ('unknown','blue'), ('red',None)])
def test_live_rejects_wrong_side(tmp_path,team,side):
    (tmp_path/'mission.json').write_text(json.dumps(dict(team=team,observe_side=side)))
    with pytest.raises(ValueError,match='inspection side'):
        live.ScreenReview(tmp_path)


@pytest.mark.parametrize('side,folder', [('red','red_cards'), ('blue','inspection_cards')])
def test_actual_card_rejects_other_team_color(side,folder):
    directory = tools/'rmuc2027_station'/folder
    scene = cv2.imread(str(directory/'scene_base_1.png'))
    image = cv2.resize(scene,(640,480),interpolation=cv2.INTER_CUBIC)
    patch = cv2.imread(str(directory/'base_00.png'))
    h,w = patch.shape[:2]
    image[258:258+h,316:316+w] = patch
    result, = panel_view.detect(image,side)
    assert result['side']==side and result['kind']=='base'
    assert not panel_view.detect(image,'red' if side=='blue' else 'blue')
    assert not panel_view.detect(cv2.cvtColor(image,cv2.COLOR_BGR2RGB),side)
