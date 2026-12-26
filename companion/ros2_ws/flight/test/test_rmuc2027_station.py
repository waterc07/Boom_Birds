"""网页飞行台 API。临时批次的复飞脚本只写 CSV，不启动 Gazebo/PX4。"""
from http.client import HTTPConnection
import json
from pathlib import Path
import sys
import threading
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027_station.server import create_server


@pytest.fixture
def station(tmp_path):
    public = tmp_path/'public'
    public.mkdir()
    (public/'index.html').write_text('index')
    (public/'style.css').write_text('body{}')
    (tmp_path/'secret.json').write_text('private')
    (public/'public.json').symlink_to(tmp_path/'secret.json')
    source = tmp_path/'high/F1'
    source.mkdir(parents=True)
    (tmp_path/'high/plan.csv').write_text('id,speed,gap,trigger\nF1,3,2.2,1.9\n')
    (source/'track.csv').write_text(
        't,stage,distance,tag_ids,visible_ids\n1.0,boot,-inf,,\n1.1,entry,0.6,100,100 110\n1.2,ou')
    (source/'events.json').write_text('[[1.1,"complete",""]]')
    (source/'flow_0005.png').write_bytes(b'image')
    (source/'flow_0010.png').symlink_to(tmp_path/'secret.json')
    (tmp_path/'station-assets').mkdir()
    (tmp_path/'station-assets/arena.bin').write_bytes(b'mesh')
    (tmp_path/'reproduce.sh').write_text("""set -eu
test "$1" = high
test "$3" = F1
mkdir -p "$2/$3"
cp high/F1/track.csv "$2/$3"
echo '1.1 entry ' > "$2/$3.log"
for i in {1..100};do test ! -e go || break; sleep .03; done
cp high/F1/events.json "$2/$3"
mkdir "$2/score"
echo 'id,success,success_30' > "$2/score/summary.csv"
echo 'F1,1,0' >> "$2/score/summary.csv"
""")
    srv = create_server(tmp_path, 0, public)
    thread = threading.Thread(target=srv.serve_forever, kwargs={'poll_interval': .02}, daemon=True)
    thread.start()

    def fetch(path, status=200, *, post=None, headers=None):
        conn = HTTPConnection('127.0.0.1', srv.server_port, timeout=5)
        if post is None:
            conn.request('GET', path, headers=headers or {})
        else:
            auth = {'Origin': f'http://127.0.0.1:{srv.server_port}',
                    'Content-Type': 'application/json', 'X-BB-Token': srv.api.token}
            conn.request('POST', path, json.dumps(post), {**auth, **(headers or {})})
        reply = conn.getresponse()
        data = reply.read()
        conn.close()
        assert reply.status == status
        return json.loads(data) if 'application/json' in reply.getheader('Content-Type') else data

    try:
        yield fetch, tmp_path
    finally:
        (tmp_path/'go').touch()
        srv.shutdown()
        thread.join()
        srv.server_close()


def test_detection_files_and_matching_counts(station):
    get, root = station
    folder = root/'high/F1'
    for frame in ('tracks_0100.jpg', 'tags_0100.jpg', 'vectors_0100.png', 'tof_0100.png'):
        (folder/frame).write_bytes(b'pixels')
        assert get('/api/image/F1/'+frame) == b'pixels'
    stats = folder/'tracks_0100.json'
    stats.write_text('{"count":')
    assert get('/api/run/F1')['images']['tracks'][0][2] is None
    stats.write_text('{"count":37}')
    images = get('/api/run/F1')['images']
    assert images['tracks'] == [[100, '/api/image/F1/tracks_0100.jpg', 37]]
    assert images['tof'] == [[100, '/api/image/F1/tof_0100.png']]
    get('/api/image/F1/tracks_0100.json', 404)


def test_run_incremental(station):
    get, root = station
    item = get('/api/runs')['runs'][0]
    assert item['id'] == 'F1' and item['state'] == 'complete' and item['speed'] == 3
    flight = get('/api/run/F1')
    assert flight['offset'] == 0 and flight['next'] == 2
    assert flight['rows'][0]['distance'] is None
    assert flight['rows'][1]['tag_ids'] == '100'
    assert get('/api/run/F1?after=2')['rows'] == []
    with (root/'high/F1/track.csv').open('a') as f:
        f.write('t,0.7,,\n')
    updates = get('/api/run/F1?after=2')
    assert updates['next'] == 3 and updates['rows'][0]['stage'] == 'out'
    assert len(updates['images']['flow']) == 1
    assert get(updates['images']['flow'][0][1]) == b'image'
    assert get('/') == b'index'
    assert get('/assets/arena.bin') == b'mesh'


def test_read_boundaries(station):
    get, _ = station
    for path in ['/public.json', '/../secret.json', '/%2e%2e/secret.json',
                 '/assets/%2e%2e/secret.json', '/assets//etc/passwd', '/api/run/F0',
                 '/api/image/F1/flow_0010.png', '/api/image/F1/track.csv', '/reproduce.sh']:
        get(path, 404)
    get('/api/run/F1?after=-1', 400)
    get('/api/runs', 403, headers={'Host': 'third-party.invalid'})


def test_post_requirements(station):
    send, root = station
    for source in ['F0', 'F7', '../F1', 'E1;true', 'live-F1', [], None]:
        send('/api/start', 400, post={'id': source})
    send('/api/start', 400, post={'id':'F1', 'cmd':'other'})
    send('/api/start', 403, post={'id':'F1'}, headers={'X-BB-Token': ''})
    send('/api/start', 403, post={'id':'F1'}, headers={'Origin': 'https://127.0.0.1'})
    send('/api/start', 403, post={'id':'F1'}, headers={'Host': 'third-party.invalid'})
    send('/api/start', 415, post={'id':'F1'}, headers={'Content-Type': 'text/plain'})
    assert not list(root.glob('rerun*'))


def test_one_job_at_a_time(station):
    send, root = station
    name = send('/api/start', 202, post={'id':'F1'})['id']
    send('/api/start', 409, post={'id':'F1'})
    assert send('/api/runs')['active'] == name
    for _ in range(80):
        run = send('/api/run/'+name)
        if run['state'] == 'running':
            break
        time.sleep(.02)
    assert run['state'] == 'running' and run['rows']
    (root/'go').touch()
    for _ in range(80):
        if send('/api/runs')['active'] is None:
            break
        time.sleep(.02)
    run = send('/api/run/'+name)
    assert run['state'] == 'complete' and run['summary']['success_30'] == 0
    assert run['source'] == 'F1' and run['events'][0][1] == 'complete'


def test_failed_lock_message(station):
    send, root = station
    (root/'reproduce.sh').write_text('echo "mkdir .locks/px4-gazebo-7 failed"\nexit 1\n')
    name = send('/api/start', 202, post={'id':'F1'})['id']
    for _ in range(80):
        if send('/api/runs')['active'] is None:
            break
        time.sleep(.02)
    run = send('/api/run/'+name)
    assert run['state'] == 'failed' and '占用' in run['message']


def test_job_lock_does_not_follow_symlink(station):
    send, root = station
    (root/'station-api/active').symlink_to(root/'secret.json')
    send('/api/start', 500, post={'id':'F1'})
    assert (root/'secret.json').read_text() == 'private'
    assert not list(root.glob('rerun*'))


@pytest.fixture
def custom(station, monkeypatch):
    from rmuc2027_station import server

    send, root = station

    def validate(value):
        if not value.get('points'):
            raise ValueError('请添加航点')
        return {**value, 'radar_board':True, 'name':value['name'].strip()}

    monkeypatch.setattr(server, 'normalize_mission', validate)
    monkeypatch.setattr(server.mission_plan, 'resolve_plan', lambda p: (validate(p), []))
    monkeypatch.setattr(server.mission_plan, 'terrain_warnings', lambda mission: [])
    runner = root/'fly_plan.sh'
    runner.write_text("""set -eu
test "$PWD" = "$1"
test "$3" = "$1/station-api/${2#rerun-web-}.json"
test -s "$3"
mkdir -p "$2/WP"
cp high/F1/track.csv "$2/WP"
echo '1.1 entry ' > "$2/WP.log"
for i in {1..100};do test ! -e go || break; sleep .03; done
cp high/F1/events.json "$2/WP"
mkdir "$2/score"
echo 'id,success,success_30' > "$2/score/summary.csv"
echo 'WP,1,1' >> "$2/score/summary.csv"
""")
    monkeypatch.setattr(server, 'WAYPOINT_SCRIPT', runner)
    points = [{'x':i+1, 'y':2, 'h':.8, 'speed':1+i*.25, 'hold':.5} for i in range(5)]
    mission = {'name':' 测试航线 ', 'points':points, 'fault':0, 'gap':2.3}
    return send, root, mission


def test_validate_without_writing(custom):
    send, root, plan = custom
    response = send('/api/validate', post={'mission':plan})
    assert response['warnings'] == []
    assert response['mission']['name'] == '测试航线'
    assert response['mission']['points'] == plan['points']
    send('/api/validate', 403, post={'mission':plan}, headers={'X-BB-Token': ''})
    send('/api/validate', 413, post={'mission':{'name':'Z'*16384}})
    send('/api/validate', 400, post={'id':'F1'})
    send('/api/start', 400, post={'id':'F1', 'mission':plan})
    send('/api/start', 400, post={'id':'WP'})
    for endpoint in ('/api/validate','/api/start'):
        assert send(endpoint, 400, post={'mission':{}})['error'] == '请添加航点'
    assert not list((root/'station-api').iterdir())
    assert not list(root.glob('rerun*'))


@pytest.mark.parametrize('fault,gap', [(0, 0), (2, 2.3)])
def test_custom_plan_lifecycle(custom, fault, gap):
    send, root, plan = custom
    plan['fault'] = fault
    accepted = send('/api/validate', post={'mission':plan})['mission']
    name = send('/api/start', 202, post={'mission':plan})['id']
    assert '-WP-' in name
    stored = root/'station-api'/(name+'.json')
    assert json.loads(stored.read_text()) == accepted
    send('/api/start', 409, post={'id':'F3'})
    send('/api/start', 409, post={'mission':plan})
    assert len(list(stored.parent.glob('*.json'))) == 1
    active = send('/api/runs')
    assert active['active'] == name
    item = next(r for r in active['runs'] if r['id'] == name)
    assert item['source'] == 'WP' and item['mission'] == accepted
    assert item['speed'] == 2 and item['gap'] == gap
    (root/'go').touch()
    for _ in range(80):
        if send('/api/runs')['active'] is None:
            break
        time.sleep(.02)
    run = send('/api/run/'+name)
    assert run['state'] == 'complete' and run['summary']['success_30'] == 1
    assert run['source'] == 'WP' and run['mission'] == accepted and len(run['rows']) == 2
    assert run['speed'] == 2 and run['gap'] == gap


def wait_running(send, name):
    for _ in range(80):
        run = send('/api/run/'+name)
        if run['state'] == 'running':
            return run
        time.sleep(.02)
    pytest.fail('temporary mission did not enter running')


def test_only_current_waypoint_run_can_request_return(custom):
    send, root, plan = custom
    send('/api/return', 409, post={'id':'F1'})
    send('/api/return', 400, post={'id':None})
    name = send('/api/start', 202, post={'mission':plan})['id']
    assert not wait_running(send, name)['return_requested']
    marker = root/('rerun-web-'+name)/'WP/return.request'
    body = {'id':name}
    send('/api/return', 403, post=body, headers={'X-BB-Token':''})
    send('/api/return', 403, post=body, headers={'Origin':'https://other.invalid'})
    send('/api/return', 409, post={'id':name+'../other'})
    send('/api/return', 400, post={'id':name, 'path':'other'})
    assert not marker.exists()
    assert send('/api/return', 202, post=body) == {'id':name,'return_requested':True}
    original = marker.stat()
    assert send('/api/return', 202, post=body)['return_requested']
    assert marker.stat().st_mtime_ns == original.st_mtime_ns
    assert send('/api/run/'+name)['return_requested']
    requested = [r['id'] for r in send('/api/runs')['runs'] if r['return_requested']]
    assert requested == [name]
    (root/'go').touch()
    for _ in range(80):
        if send('/api/runs')['active'] is None:
            break
        time.sleep(.02)
    send('/api/return', 409, post=body)
    assert send('/api/run/'+name)['return_requested']


def test_return_rejects_active_fixed_run(station):
    send, root = station
    name = send('/api/start', 202, post={'id':'F1'})['id']
    wait_running(send, name)
    send('/api/return', 409, post={'id':name})
    assert not list(root.rglob('return.request'))


def test_return_does_not_follow_symlink(custom):
    send, root, plan = custom
    name = send('/api/start', 202, post={'mission':plan})['id']
    wait_running(send, name)
    marker = root/('rerun-web-'+name)/'WP/return.request'
    marker.symlink_to(root/'secret.json')
    send('/api/return', 409, post={'id':name})
    assert not send('/api/run/'+name)['return_requested']
    assert (root/'secret.json').read_text() == 'private'


def test_validate_includes_terrain_advice(custom, monkeypatch):
    from rmuc2027_station import server
    send, root, plan = custom
    monkeypatch.setattr(server.mission_plan, 'terrain_warnings',
                        lambda m: [m['name']+' 第 1 段靠近边缘'], raising=False)
    answer = send('/api/validate', post={'mission':plan})
    assert answer['warnings'] == ['测试航线 第 1 段靠近边缘']
    assert not list(root.glob('rerun*'))


def test_combined_camera_requires_one_exposure(tmp_path):
    from rmuc2027_station.server import overlay_labels, plate_boxes
    path = tmp_path/'plates.jsonl'
    first = dict(kind='outpost', box=[70, 110, 24, 32], side='red')
    entry = dict(frame=30, stamp=15.25, detections=[first])
    path.write_text(json.dumps(entry)+'\n{"frame": 35')
    frames = {}
    assert overlay_labels(path,frames)=={30:['outpost']}
    assert plate_boxes(frames[30],15.25)==[[70,110,24,32,'red']]
    assert plate_boxes(frames[30],15.26) is None
    assert plate_boxes(frames[30],None) is None
    for bad in (None,[1,1,-2,10],[640,400,6,4],[float('nan'),4,6,8]):
        first['box']=bad
        assert plate_boxes(entry,15.25) is None
