"""从 27UC V1.0.0 的世界系网格拆出两座前哨、两个基地靶和共轴能量机关。"""

from copy import deepcopy
from math import cos, radians, sin, sqrt
from pathlib import Path
from random import Random
import secrets
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


SLOPE = radians(1.5)
# 名称、关节原点、轴向。东北为蓝方，杆身与底座法向一致。
PARTS = {
    "outpost_blue": ((3.100, 3.89414, 1.490), (0, sin(SLOPE), cos(SLOPE))),
    "outpost_red": ((-3.100, -3.89414, 1.490), (0, -sin(SLOPE), cos(SLOPE))),
    "dart_blue": ((11.6, 0, 1.25), (0, 1, 0)),
    "dart_red": ((-11.6, 0, 1.25), (0, -1, 0)),
    "energy": ((0, 0, 2.599), (sqrt(.5), -sqrt(.5), 0)),
}


def motionConfig(seed=None, speed=.28, stops=(180., 180.), windows=((180., 20.), (255., 20.), (330., 20.))):
    """windows 是模拟的正在激活区间，stops 是蓝、红前哨首次触发停转的秒数。"""
    if not 0 < speed < float('inf') or len(stops) != 2 or not all(0 <= t <= 180 for t in stops):
        raise ValueError("invalid target speed or outpost stop time")
    seed = secrets.randbits(32) if seed is None else seed
    rng = Random(seed)
    config = dict(seed=seed, speed=speed, stops=stops, outpost=rng.choice((-1, 1)),
                  energy=rng.choice((-1, 1)), windows=[])
    end = 180.
    for start, duration in windows:
        if not end <= start <= 420-duration or not 0 < duration <= 20:
            raise ValueError("expected ordered large-rune windows in [180, 420], at most 20 s")
        config["windows"].append([start, duration, rng.uniform(.780, 1.045), rng.uniform(1.884, 2.)])
        end = start+duration
    return config


def _components(triangles):
    # 同色零件可能只有几毫米间距。按共享顶点分组，避免裁断底座、导轨及装甲安装臂。
    points = np.rint(triangles.reshape(-1, 3)*1.e5).astype(np.int32)
    _, ids = np.unique(points.view("V12"), return_inverse=True)
    ids = ids.reshape(-1, 3)
    shape = (ids.max()+1,)*2
    edges = coo_matrix((np.ones(len(ids)*2, dtype='u1'),
                        (ids[:, :2].ravel(), ids[:, 1:].ravel())), shape=shape)
    count, group = connected_components(edges, directed=False)
    return count, group[ids[:, 0]]


def movingParts(triangles):
    """返回每个三角形的刚体编号。0 为固定件。两侧对称，先转到东北侧坐标。"""
    labels = np.zeros(len(triangles), dtype=np.uint8)
    x, y, z = triangles.mean(1).T
    side = np.sign(x)
    tower = (abs(abs(x)-3.1) < .42) & (abs(y*side-3.894) < .42) & (z > .72)
    base = (abs(abs(x)-11.6) < .4) & (abs(y) < .60) & (z > .95)
    if tower.any() or base.any():
        index = np.flatnonzero(tower | base)
        part = triangles[index]
        count, group = _components(part)

        def bounds(values):
            lo, hi = np.full(count, np.inf), np.full(count, -np.inf)
            np.minimum.at(lo, group, values.min(1))
            np.maximum.at(hi, group, values.max(1))
            return lo[group], hi[group]

        px, py, pz = part.transpose(2, 0, 1)
        dx, dy = abs(px)-3.1, py*side[index, None]-3.89414
        height = pz-1.49
        low, high = bounds(height*cos(SLOPE)+dy*sin(SLOPE))
        _, radius = bounds(np.hypot(dx, dy*cos(SLOPE)-height*sin(SLOPE)))
        # 转盘厚 6 mm，上面是固定的飞镖检测模块，下面是带竖灯的塔身。
        disk = (low >= -.005) & (high <= .005)
        armor = (radius > .217) & (low > -.235) & (high < .155)
        lowest, _ = bounds(pz)
        _, width = bounds(abs(py))
        carriage = (lowest > 1.165) & (width < .122)
        labels[index] = np.where(tower[index] & (disk | armor), 1+(x[index] < 0),
                                 np.where(base[index] & carriage, 3+(x[index] < 0), 0))

    # 轴向内侧是支架；外侧的 R 标志和端盖固定。两面灯臂和连接盘只用一个关节。
    axial = abs(x-y)*np.float32(sqrt(.5))
    radial = np.hypot((x+y)*np.float32(sqrt(.5)), z-2.599)
    labels[(radial < .94) & (axial > .232) & (axial < .405)] = 5
    return labels


def simplify(vertices, step):
    """单元内优先保留大面的原顶点，地面与标线不吸附到网格中心。"""
    if not len(vertices) or not step:
        return vertices
    xyz = vertices.reshape(-1, 3)
    cells = np.rint(xyz/step).astype('<i2')
    _, cell = np.unique(cells.view('V6'), return_inverse=True)
    cell = cell.ravel()
    a, b, c = vertices.transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    order = np.einsum("ij,ij->i", normal, normal).argsort()
    ids = (order[:, None]*3 + np.arange(3)).ravel()
    largest = np.zeros(cell.max()+1, dtype=np.int32)
    np.maximum.at(largest, cell[ids], np.arange(len(ids), dtype=np.int32))
    faces = ids[largest[cell]].reshape(-1, 3).astype(np.int32)
    valid = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
    faces = faces[valid]
    _, unique = np.unique(np.sort(faces, axis=1).view('V12'), return_index=True)
    return xyz[faces[np.sort(unique)]]


def _vector(values):
    return " ".join(map(str, values))


def buildDrives(world, directory, config):
    source = Path(__file__).resolve().parents[2]/"native/rmuc2027_mechanism.cpp"
    plugin = directory / "libFieldDrive.so"
    flags = subprocess.check_output(["pkg-config", "--cflags", "--libs", "gz-sim8",
                                     "gz-plugin2-register"], text=True).split()
    subprocess.run(["g++", "-std=c++17", "-O2", "-fPIC", "-shared", str(source), "-o", str(plugin),
                    *flags], check=True)
    bodies = {}
    for i, (name, (origin, axis)) in enumerate(PARTS.items(), 1):
        kind = name.split('_')[0]
        model = ET.SubElement(world, 'model', name='rmuc_'+name)
        ET.SubElement(model, 'pose').text = _vector(origin)+' 0 0 0'
        body = ET.SubElement(model, 'link', name='moving')
        ET.SubElement(body, 'gravity').text = 'false'
        joint = ET.SubElement(model, 'joint', name='drive',
                              type='prismatic' if kind == 'dart' else 'revolute')
        ET.SubElement(joint, 'parent').text = 'world'
        ET.SubElement(joint, 'child').text = 'moving'
        ET.SubElement(ET.SubElement(joint, 'axis'), 'xyz').text = _vector(axis)
        drive = ET.SubElement(model, 'plugin', name='boom_birds::FieldDrive', filename=str(plugin))
        ET.SubElement(drive, 'kind').text = kind
        ET.SubElement(drive, 'direction').text = str(config.get(kind, 1))
        if kind == 'dart':
            ET.SubElement(drive, 'speed').text = str(config['speed'])
        elif kind == 'outpost':
            ET.SubElement(drive, 'stop').text = str(config['stops'][i-1])
        elif config['windows']:
            ET.SubElement(drive, 'windows').text = _vector(v for w in config['windows'] for v in w)
        addContacts(body, name)
        bodies[i] = body
    return bodies


def exportParts(link, bodies, terrain, directory, item, vertices, write, compact):
    kind = item.tag
    name = item.get('name')
    labels = movingParts(vertices)
    counts = {}
    for index in np.unique(labels):
        if index and kind == "collision":
            continue
        target = item
        path = directory
        part = vertices[labels == index]
        if index:
            key = tuple(PARTS)[index-1]
            target = deepcopy(item)
            bodies[index].append(target)
            path = directory / key
            path.mkdir(exist_ok=True)
        if kind == 'visual':
            part = compact(part, name, index)
        else:
            # 避免装配面互相推挤。默认掩码 0xffff 的机体仍与两组碰撞。
            contact = ET.SubElement(target.find('surface'), 'contact')
            ET.SubElement(contact, 'collide_bitmask').text = '1'
        if index:
            part = part - np.asarray(PARTS[key][0], dtype=np.float32)
        uri = target.find('geometry/mesh/uri')
        if not index and kind == 'collision' and len(part) == len(vertices):
            uri.text = str(terrain/'meshes'/f'{name}.stl')
        else:
            uri.text = str(path/f'{name}.stl')
            counts[int(index)] = write(Path(uri.text), part)
            continue
        counts[int(index)] = len(part)
    if 0 not in counts:
        link.remove(item)
    return counts


def addContacts(body, name):
    """ODE 只做动态基元与静态网格的接触。尺寸单位 m，姿态在各关节零位下定义。"""
    from scipy.spatial.transform import Rotation

    def part(label, center, rotation, size):
        item = ET.SubElement(body, "collision", name=label)
        ET.SubElement(item, "pose").text = _vector((*center, *rotation.as_euler("xyz")))
        geometry = ET.SubElement(item, "geometry")
        if len(size) == 3:
            ET.SubElement(ET.SubElement(geometry, "box"), "size").text = _vector(size)
        else:
            cylinder = ET.SubElement(geometry, "cylinder")
            ET.SubElement(cylinder, "radius").text = str(size[0])
            ET.SubElement(cylinder, "length").text = str(size[1])
        contact = ET.SubElement(ET.SubElement(item, "surface"), "contact")
        ET.SubElement(contact, "collide_bitmask").text = "2"

    def rot(axis, angle):
        return Rotation.from_euler(axis, angle, degrees=True)

    side = rot("z", 180 if name.endswith("red") else 0)
    if name.startswith("dart"):
        part("plate", side.apply([.009, 0, .046]), side*rot("y", -20), (.19, .24, .086))
        part("guide", side.apply([-.085, 0, -.012]), side*rot("y", -20), (.052, .14, .084))
    elif name.startswith("outpost"):
        base = side*rot("x", -1.5)
        part("disk", [0, 0, 0], base, (.19, .006))
        for i, height in enumerate((-.132, .072, -.030)):
            face = base*rot("z", 120*i)
            part(f"armor_{i}", face.apply([.268, 0, height]), face*rot("y", 15), (.042, .14, .123))
            part(f"arm_{i}", face.apply([.211, 0, height/2]), face,
                 (.063, .070, abs(height)+.015))
    else:
        # 灯靶中心距轴 700 mm，保留相邻灯臂之间的空隙。
        for sign in (-1, 1):
            face = rot("z", 45)*rot("x", 90)
            origin = face.apply([0, 0, sign*.299])
            part(f"hub_{sign}", origin, face, (.162, .065))
            for i in range(5):
                arm = face * rot("z", 72*i)
                part(f"ring_{sign}_{i}", origin+arm.apply([0, .70, 0]), arm, (.20, .066))
                part(f"arm_{sign}_{i}", origin+arm.apply([0, .34, 0]), arm, (.155, .44, .064))
