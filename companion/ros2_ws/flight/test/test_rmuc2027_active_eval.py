"""主动转头回放的可见观测、计时、对称位置与拒识口径。"""
import csv
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import rmuc2027_active_eval as ev

TURNS = {k:(int(k[1])-int(k[0]))*math.pi/4 for k in ev.TURN_KEYS}


def frame(i, ok=True, x=2., yaw=0.):
    return dict(id='1234'+str(i), ok=ok, reason='ok' if ok else 'weak', elapsedMs=1.+i,
                pose=[x, 1., 1., float(ev.wrap(yaw+i*math.pi/4)), 0., 0.])


def test_old_order_and_clock():
    frames = [frame(i) for i in range(8)]
    result = ev.choose(frames, TURNS, ev.ORDERS['baseline'], ev.previousPair)
    assert (result['views'], result['turnDeg'], result['elapsedMs']) == ('01', 45, 3.)
    frames[0]['ok'] = False
    result = ev.choose(frames, TURNS, ev.ORDERS['baseline'], ev.previousPair)
    assert (result['views'], result['turnDeg'], result['elapsedMs']) == ('17', 135, 11.)
    assert result['pose'] == frames[7]['pose']
    assert ev.angleBetween(TURNS, 7, 1) == pytest.approx(math.pi/2)


def test_seen_only():
    def policy(views, angle):
        assert all('id' not in v for v in views)
        assert views[0]['pose'] is None
        with pytest.raises(IndexError):
            angle(0, len(views))
        return ev.previousPair(views, angle)

    frames = [frame(i, i in (2, 5)) for i in range(8)]
    active = ev.choose(frames, TURNS, ev.ORDERS['active'], policy)
    assert (active['views'], active['turnDeg'], active['elapsedMs']) == ('25', 225, 21.)
    assert frames[0]['pose'] is not None
    reject = ev.choose(frames, TURNS, ev.ORDERS['three'], policy)
    assert reject['pose'] is None and reject['elapsedMs'] == 6.
    with pytest.raises(ValueError, match='accepted frames'):
        ev.choose(frames, TURNS, ev.ORDERS['active'], lambda views, angle:(0, 1))


@pytest.mark.parametrize('axis,delta', [(0,.181), (2,.181), (3,.127)])
def test_gate(axis, delta):
    frames = [frame(0), frame(1)]
    frames[1]['pose'][axis] += delta
    assert ev.choose(frames, TURNS, (0,1), ev.previousPair)['pose'] is None
    if axis==3:
        turns = dict(TURNS, **{'01':TURNS['01']+.004})
        assert ev.choose(frames, turns, (0,1), ev.previousPair)['views'] == '01'


def test_mirror_and_rejection():
    truth = dict(id='1234', pair=1, band=0, x=-2., y=-1., z=1., yaw=-math.pi, pitch=0., roll=0.)
    records = []
    for ok in (True, False):
        item = ev.choose([frame(i,ok) for i in range(8)], TURNS, ev.ORDERS['active'], ev.previousPair)
        records.append(ev.evaluate(truth,item,'active'))
    assert records[0]['direction']=='out' and records[0]['opposite']
    report = ev.summarize(records)
    assert report['mirror']==report['reject']==report['wrong']==1
    assert report['wrongPct']==50. and report['wrongPerAcceptedPct']==100.
    assert report['ms']['mean']==19.5 and report['acceptedMs']['mean']==3.


def test_file_replay(tmp_path,monkeypatch):
    monkeypatch.setitem(sys.modules,'rmuc2027_active_scan',SimpleNamespace(selectPair=ev.previousPair))
    args = SimpleNamespace(turns=tmp_path/'turns.csv',inputs=[tmp_path/'frames.jsonl'],
                           out=tmp_path/'votes.jsonl')
    with args.turns.open('w') as stream:
        ev.writeCsv(tmp_path/'truth.csv', [
            dict(id=k,pair=1,band=0,x=x,y=y,z=1.,yaw=yaw,pitch=0.,roll=0.)
            for k,x,y,yaw in [('1234',2.,1.,0.),('6789',-2.,-1.,-math.pi)]])
        writer = csv.DictWriter(stream,fieldnames=['id',*ev.TURN_KEYS])
        writer.writeheader()
        for key in ('1234','6789'):
            writer.writerow(dict(id=key,**TURNS))
    with args.inputs[0].open('w') as stream:
        for i in range(8):
            row = frame(i, i in (2,5))
            print(json.dumps(row),file=stream)
    with pytest.raises(ValueError,match='incomplete views'):
        ev.vote(args)
    with args.inputs[0].open('a') as stream:
        for i in range(8):
            row = frame(i)
            row.update(id='6789'+str(i),pose=[-2.,-1.,1.,i*math.pi/4-math.pi,0.,0.])
            print(json.dumps(row),file=stream)
    ev.vote(args)
    report = tmp_path/'report'
    ev.score(SimpleNamespace(votes=args.out,truth=tmp_path/'truth.csv',out=report))
    summary = json.loads((report/'summary.json').read_text())
    assert summary['baseline']['all']['correct']==summary['three']['all']['correct']==1
    assert summary['active']['out']['correctPerPair']=={'2':1}
    assert summary['transitions']['active']['reject->correct']==1
    with pytest.raises(ValueError,match='duplicate'):
        ev.readUnique([{'id':'1234'},{'id':'1234'}])
