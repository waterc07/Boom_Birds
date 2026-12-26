"""平地坐标、板架净空、观测停点与返航。"""
from pathlib import Path
import sys

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rmuc2027_station.flat_plan import preview,generate


@pytest.fixture
def mission():
    return dict(name='flat',terrain='flat',team='red',start=dict(x=1,y=-3,yaw=90),
                points=[dict(x=1,y=-.5,h=.9,speed=1.1,hold=.2)],
                target=dict(kind='outpost',x=1,y=3,z=1.15,yaw=-90),
                radar=dict(x=-1.6,y=5,z=1.45,yaw=-90))


def test_flat_survey(mission,tmp_path):
    r=generate(tmp_path,dict(mission=mission))
    assert (tmp_path/'flat-runs'/r['id']/'world.sdf').is_file()
    assert r['observed_s']==5.2
    obs=[f for f in r['frames'] if f['stage']=='observe']
    assert all(f['visible'] and f['z']==1.15 and f['y']==2.15 for f in obs)
    assert any(f['radar'] for f in r['frames'])


@pytest.mark.parametrize('t',[0,.5,1.4,3,6,8])
def test_midair_return(mission,t):
    frames=preview(mission,t)['frames']
    assert frames[-1]['stage']=='complete'
    assert (frames[-1]['x'],frames[-1]['y'],frames[-1]['z'])==(1,-3,0)
    assert not any(f['stage']=='observe' and f['t']>t for f in frames)


@pytest.mark.parametrize('key,val',[('yaw',None),('x',20),('speed',4),('hold',True),('h',.19),('h',float('nan'))])
def test_invalid(mission,key,val):
    mission['points'][0][key]=val
    with pytest.raises(ValueError):
        preview(mission)


def test_obstruction(mission):
    mission['radar'].update(x=1,y=-1)
    with pytest.raises(ValueError,match='板架'):
        preview(mission)
    mission.update(target=None,radar=None)
    with pytest.raises(ValueError,match='双板'):
        preview(mission)
    mission['radar']=dict(x=-1.6,y=5,z=1.45,yaw=-90)
    assert preview(mission)['observed_s']==0
    mission['points']=[]
    with pytest.raises(ValueError):
        preview(mission)


@pytest.mark.parametrize('blocked',[False,True])
def test_home_shortcut(mission,blocked):
    mission['points']=[dict(x=4,y=y,h=1,speed=1.2,hold=0) for y in (-3,2.15)]
    if blocked:
        mission['radar'].update(x=1,y=0)
    frames=preview(mission)['frames']
    home=[f for f in frames if f['stage']=='home']
    assert max(f['x'] for f in home)==(4 if blocked else 1)
    assert (home[-1]['x'],home[-1]['y'])==(1,-3)
    if blocked:
        assert all(f['x']>=2.78 for f in home if abs(f['y'])<.31)


def test_manual_home_uses_estimate(mission):
    frames=preview(mission,2.,(1.12,-2.1,.91,90.))['frames']
    home=[f for f in frames if f['stage']=='home']
    assert (home[0]['x'],home[0]['y'])==(1.12,-2.1)
    assert all(abs((f['x']-1)*.9-(f['y']+3)*.12)<1.e-5 for f in home)
