"""场地替换只操作 SDF 和资源路径，测试不加载 Gazebo 插件。"""
from copy import deepcopy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation.rmuc2027_field import PARTS
from simulation.rmuc2027_scene_upgrade import DECKS, DRIVES, TERRAIN, upgrade


@pytest.fixture
def scene(tmp_path):
    server = tmp_path/'server'
    assets = server/'terrain-visuals'
    assets.mkdir(parents=True)
    for name in ('libFieldDrive.so','deck.stl','dark.png'):
        (assets/name).touch()
    (assets/'field.json').write_text(json.dumps({'motion': {'seed': 777}}))
    world = ET.fromstring("""
        <world name="rmuc2027_arena">
          <physics><real_time_factor>1</real_time_factor></physics>
          <plugin name="gz::sim::systems::Sensors"><render_engine>ogre</render_engine></plugin>
          <scene><shadows>true</shadows></scene>
          <light name="sun"><cast_shadows>true</cast_shadows></light>
          <model name="rmuc2027_terrain"><link name="terrain"><collision name="old"/></link></model>
          <model name="aircraft_175g"><link name="body"><sensor name="left" type="camera"/></link></model>
          <model name="bb_mover_1"/>
          <model name="arena_net"/>
        </world>
    """)
    for i,name in enumerate(DECKS):
        ET.SubElement(ET.SubElement(world,'model',name=name),'pose').text = f'{i} 1 1.806 0 0 0'
    source = deepcopy(world)
    source.find('physics/real_time_factor').text = '1.5'
    source.find('scene/shadows').text = 'false'
    source.find("model[@name='aircraft_175g']/link/sensor").set('name','right')
    link = source.find(f"model[@name='{TERRAIN}']/link")
    link.clear()
    link.append(ET.fromstring("""
        <visual name="floor">
          <geometry><mesh><uri>file:///old/export/terrain-visuals/deck.stl</uri></mesh></geometry>
          <material><albedo_map>terrain-visuals/dark.png</albedo_map></material>
        </visual>
    """))
    ET.SubElement(link,'collision',name='new')
    for part,(origin,axis) in PARTS.items():
        kind = part.split('_')[0]
        model = ET.SubElement(source,'model',name='rmuc_'+part)
        ET.SubElement(model,'pose').text = ' '.join(map(str,origin))+' 0 0 0'
        ET.SubElement(ET.SubElement(model,'link',name='moving'),'collision',name='body')
        joint = ET.SubElement(model,'joint',name='drive',type='prismatic' if kind=='dart' else 'revolute')
        ET.SubElement(joint,'parent').text = 'world'
        ET.SubElement(joint,'child').text = 'moving'
        ET.SubElement(ET.SubElement(joint,'axis'),'xyz').text = ' '.join(map(str,axis))
        drive = ET.SubElement(model,'plugin',name='boom_birds::FieldDrive',
                              filename='/old/export/terrain-visuals/libFieldDrive.so')
        ET.SubElement(drive,'kind').text = kind
    sdf = ET.Element('sdf')
    sdf.append(source)
    ET.ElementTree(sdf).write(server/'world.sdf')
    return world,server,tmp_path/'WP'


def test_replace_field_twice(scene):
    world,server,out = scene
    keep = [q for q in world if q.tag not in ('scene','light') and q.get('name') != TERRAIN]
    before = [ET.tostring(q) for q in keep]
    info = upgrade(world,server,out)
    assert info['models'] == list(DRIVES)
    assert info['motion']['seed'] == 777
    assert info['moving_collisions'] == 5
    assert world.findtext('scene/shadows') == 'false'
    assert (out/'field.json').read_bytes() == (server/'terrain-visuals/field.json').read_bytes()
    assert world.findtext('.//mesh/uri') == (server/'terrain-visuals/deck.stl').as_uri()
    assert world.findtext('.//albedo_map') == str(server/'terrain-visuals/dark.png')
    assert world.find(".//collision[@name='old']") is None
    for q in world.findall("model/plugin[@name='boom_birds::FieldDrive']"):
        assert q.get('filename') == str(server/'terrain-visuals/libFieldDrive.so')
    once = ET.tostring(world)
    assert upgrade(world,str(server),out) == info
    assert ET.tostring(world) == once
    assert [ET.tostring(q) for q in world if q in keep] == before


@pytest.mark.parametrize('problem', ['missing_mesh','wrong_frame','wrong_axis','wrong_deck','duplicate','partial','conflict'])
def test_reject_without_partial_update(scene,problem):
    world,server,out = scene
    if problem == 'missing_mesh':
        (server/'terrain-visuals/deck.stl').unlink()
    elif problem == 'wrong_frame':
        world.find(f"model[@name='{TERRAIN}']").append(ET.fromstring('<pose>1 0 0 0 0 0</pose>'))
    elif problem == 'wrong_axis':
        tree = ET.parse(server/'world.sdf')
        tree.find('world/model/joint/axis/xyz').text = '1 0 0'
        tree.write(server/'world.sdf')
    elif problem == 'wrong_deck':
        world.find(f"model[@name='{DECKS[-1]}']/pose").text = '5 6 3 0 0 0'
    elif problem == 'duplicate':
        ET.SubElement(world,'model',name=TERRAIN)
    elif problem == 'partial':
        ET.SubElement(world,'model',name=DRIVES[0])
    else:
        out.mkdir()
        (out/'field.json').write_text('other scene')
    before = ET.tostring(world)
    with pytest.raises((ValueError, FileNotFoundError, FileExistsError)):
        upgrade(world,server,out)
    assert ET.tostring(world) == before
    if problem == 'conflict':
        assert (out/'field.json').read_text() == 'other scene'
    else:
        assert not (out/'field.json').exists()
