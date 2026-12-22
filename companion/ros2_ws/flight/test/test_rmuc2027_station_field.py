"""网页网格按 SDF 关节分组，回放相位按 Gazebo 时间计算。"""

import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1]
STATION = TOOLS / 'rmuc2027_station'
sys.path.insert(0, str(TOOLS))
from simulation.rmuc2027_field import PARTS, motionConfig
from rmuc2027_station.make_arena import fieldDrives


def test_export_drives():
    world = ET.Element('world')
    assert not fieldDrives(world)
    for key, (origin, axis) in PARTS.items():
        model = ET.SubElement(world, "model", name='rmuc_'+key)
        ET.SubElement(model, 'pose').text = ' '.join(map(str, origin))+' 0 0 0'
        drive = ET.SubElement(model, 'joint', name='drive')
        ET.SubElement(ET.SubElement(drive, 'axis'), 'xyz').text = ' '.join(map(str, axis))
    joints = fieldDrives(world)
    assert joints.keys() == PARTS.keys()
    for key, (origin, axis) in PARTS.items():
        np.testing.assert_array_equal(joints[key]['origin'], origin)
        np.testing.assert_array_equal(joints[key]['axis'], axis)
    world.remove(model)
    with pytest.raises(ValueError, match='partial'):
        fieldDrives(world)


@pytest.fixture(scope='module')
def replay():
    if not shutil.which('node'):
        pytest.skip('web motion checks require Node.js')
    cfg = motionConfig(2027, stops=(4., 180.), windows=[(180., 20.), (240., 10.)])
    cfg.update(outpost=-1, energy=-1)
    times = [-1., 0., 1., 2., 3., 4., 5., 20., 180., 182., 200., 210., 242., 420., 1.]
    data = json.dumps(dict(names=list(PARTS), t=times, cfg=cfg))
    code = (STATION/'public/field_motion.js').read_text()+f'\nconst {{names,t,cfg}}={data};'+"""
const out={};
for(const name of names){
  out[name]=t.map(s=>displacement(name,cfg,s));
  if(displacement(name,null,3)!==0)throw Error('legacy run');
}
console.log(JSON.stringify(out));
"""
    result = subprocess.check_output(['node', '--input-type=module', '-e', code], text=True)
    return times, cfg, json.loads(result)


def test_prismatic_replay(replay):
    times, _, rows = replay
    for key in ('dart_blue', 'dart_red'):
        np.testing.assert_allclose(rows[key][:8], [0, 0, .28, 0, -.28, 0, .28, 0], atol=1.e-12)
        assert rows[key][-1] == rows[key][times.index(1.)]


def test_outpost_braking(replay):
    times, _, rows = replay
    blue, red = rows['outpost_blue'], rows['outpost_red']
    assert blue[times.index(2.)] == pytest.approx(-.32*math.pi)
    assert blue[times.index(180.)] == pytest.approx(-1.28*math.pi)
    assert red[times.index(5.)] == pytest.approx(-2*math.pi)
    assert red[times.index(420.)] == pytest.approx(-71*2*math.pi)


def test_energy_windows(replay):
    times, cfg, rows = replay
    for t, value in zip(times, rows['energy']):
        idle = max(t, 0.)
        active = 0.
        for start, duration, amplitude, frequency in cfg['windows']:
            dt = min(duration, max(t-start, 0.))
            idle -= dt
            x = (np.arange(40000)+.5)*dt/40000
            active += dt*np.mean(2.090-amplitude+amplitude*np.sin(frequency*x))
        assert value == pytest.approx(-(active+idle*math.pi/3), abs=1.e-7)
