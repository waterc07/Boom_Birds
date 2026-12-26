"""把导出的 27UC 场地及其五个关节模型作为一组替换，不导入飞行器和世界插件。"""
from hashlib import sha256
import json
from math import isclose
from pathlib import Path
from urllib.parse import unquote
import xml.etree.ElementTree as ET

from simulation.worlds.rmuc2027_field import PARTS


TERRAIN = 'rmuc2027_terrain'
DRIVES = tuple('rmuc_'+part for part in PARTS)
DECKS = tuple('aircraft_landing_deck'+suffix for suffix in ('', '_P02', '_P03', '_P04'))
MESHES = Path(__file__).resolve().parents[3]/'src/boom_birds_sim/assets/rmuc2027/models'/TERRAIN/'meshes'


def _models(world):
    if world is None or world.tag != 'world' or world.get('name') != 'rmuc2027_arena':
        raise ValueError('expected the rmuc2027_arena world')
    nodes = world.findall('model')
    models = {node.get('name'): node for node in nodes}
    if len(models) != len(nodes):
        raise ValueError('duplicate model in RMUC world')
    for name in (TERRAIN, *DECKS):
        if name not in models:
            raise ValueError(f'missing {name}')
    return models


def _vector(node, tag, default=''):
    element = node.find(tag)
    if element is not None and (element.get('relative_to') or element.get('expressed_in')
                                or element.get('degrees') in ('true', '1')):
        raise ValueError(f'unexpected reference frame in {tag}')
    return tuple(map(float, node.findtext(tag, default).split()))


def _check(actual, expected, name):
    if len(actual) != len(expected) or not all(isclose(a,b,abs_tol=1.e-8)
                                                for a,b in zip(actual,expected)):
        raise ValueError(f'coordinate mismatch for {name}')


def _drive(model, name):
    part = name.removeprefix('rmuc_')
    origin, axis = PARTS[part]
    kind = part.split('_')[0]
    joint = model.find("joint[@name='drive']")
    plugin = model.find("plugin[@name='boom_birds::FieldDrive']")
    if (joint is None or plugin is None or plugin.findtext('kind') != kind
            or joint.get('type') != ('prismatic' if kind == 'dart' else 'revolute')
            or joint.findtext('parent') != 'world' or joint.findtext('child') != 'moving'
            or model.find("link[@name='moving']/collision") is None):
        raise ValueError(f'incompatible field model {name}')
    _check(_vector(model, 'pose'), (*origin,0,0,0), name)
    _check(_vector(joint, 'axis/xyz'), axis, name)
    for node in (joint, model.find("link[@name='moving']")):
        _check(_vector(node, 'pose', '0 0 0 0 0 0'), (0,)*6, name)


def _asset(root, text):
    # server/ 可整体迁移。旧导出还含主工程未经切分的碰撞 STL 绝对路径。
    isUri = text.startswith('file://')
    path = Path(unquote(text[7:]) if isUri else text)
    if 'terrain-visuals' in path.parts:
        path = root.joinpath(*path.parts[path.parts.index('terrain-visuals'):])
    elif path.parts[-3:-1] == (TERRAIN,'meshes'):
        path = MESHES/path.name
    else:
        path = root/path
    if not path.is_file():
        raise FileNotFoundError(path)
    if path.suffix == '.obj' and path.name.startswith('pvc_') and not path.with_suffix('.mtl').is_file():
        raise FileNotFoundError(path.with_suffix('.mtl'))
    return path.as_uri() if isUri else str(path)


def upgrade(world, scene_dir, out=None):
    """原地更新 world。out 非空时把场地运动参数和网格清单另存到 out/field.json。"""
    root = Path(scene_dir).resolve()
    source = ET.parse(root/'world.sdf').find('world')
    old, new = _models(world), _models(source)
    for name in DECKS:
        _check(_vector(old[name], 'pose'), _vector(new[name], 'pose'), name)
    for terrain in (old[TERRAIN], new[TERRAIN]):
        for node in [terrain, *terrain.findall('link')]:
            _check(_vector(node, 'pose', '0 0 0 0 0 0'), (0,)*6, TERRAIN)
    if any(k in old for k in DRIVES) and not all(k in old for k in DRIVES):
        raise ValueError('partial set of field models')
    for name in DRIVES:
        if name not in new:
            raise ValueError(f'missing field model {name}')
        _drive(new[name], name)
        if name in old:
            _drive(old[name], name)
    field = [new[k] for k in (*DRIVES,TERRAIN)]
    for model in field:
        for node in model.iter():
            if node.tag == 'uri' or node.tag.endswith('_map'):
                node.text = _asset(root, node.text.strip())
            if node.tag == 'plugin':
                node.set('filename', _asset(root, node.get('filename')))
    payload = (root/'terrain-visuals/field.json').read_bytes()
    motion = json.loads(payload)['motion']
    if out is not None:
        target = Path(out)/'field.json'
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.exists():
            if target.read_bytes() != payload:
                raise FileExistsError(f'conflicting field export {target}')
        else:
            with target.open('xb') as stream:
                stream.write(payload)
    # 旧静态网格含机关。必须整组换掉，不能保留原碰撞面再叠一组动态件。
    for name in DRIVES:
        if name in old:
            world.remove(old[name])
    pos = list(world).index(old[TERRAIN])
    world[pos:pos+1] = field
    for tag in ('scene/shadows', "light[@name='sun']/cast_shadows"):
        dest = world.find(tag)
        if dest is not None and source.find(tag) is not None:
            dest.text = source.findtext(tag)
    return dict(scene_dir=str(root), field_sha256=sha256(payload).hexdigest(), motion=motion,
                models=list(DRIVES), terrain_visuals=len(new[TERRAIN].findall('link/visual')),
                terrain_collisions=len(new[TERRAIN].findall('link/collision')),
                moving_visuals=sum(len(new[k].findall('link/visual')) for k in DRIVES),
                moving_collisions=sum(len(new[k].findall('link/collision')) for k in DRIVES))
