"""V212.12 铝件板总装。STEP 长度为 mm，输出机体坐标 FLU、质心原点、SI 单位。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

MASS = 0.175
FRAME = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
NAME = 'aircraft_175g_collision'
ORDER = ['front_right', 'rear_left', 'front_left', 'rear_right']
PALETTE = dict(frame='0.18 0.22 0.26', pcb='0.04 0.30 0.26', motor='0.19 0.25 0.32',
               metal='0.64 0.69 0.73', camera='0.055 0.08 0.11', cell='0.84 0.39 0.08',
               feet='0.23 0.25 0.29', glass='0.08 0.34 0.48')


def material(name):
    for prefix, key in [('双层', 'frame'), ('桨叶', 'motor'), ('起落架', 'feet'),
                        ('电池', 'cell'), ('深度', 'camera'), ('下摄', 'camera'),
                        ('光流传感', 'camera'), ('M2', 'metal'), ('光流相机垫', 'metal')]:
        if name.startswith(prefix):
            return key
    return 'metal' if '固定CNC' in name else 'pcb'


def loadSolids(src):
    with (src/'bodies.tsv').open(encoding='utf8') as f:
        rows = [r for r in csv.DictReader(f, delimiter='\t') if r['properties'] and r['hidden']=='False']
    xyz = []
    for row in rows:
        a = np.fromstring(row['matrix'], sep=' ')
        u = np.fromstring(row['properties'], sep=' ')
        xyz.append(1000*(u[:3]@a[:9].reshape(3,3)+a[9:12]))
    with np.load(src/'solids.npz') as data:
        p, counts = data['props'], data['counts']
        raw = np.split(data['triangles'], counts.cumsum()[:-1])
    dist, labels = cKDTree(xyz).query(p[:,1:4])
    keep = np.sort(np.unique(p.round(5), axis=0, return_index=True)[1])
    # 两个 Mirror 支架同位置，不能给装配重复件再加一份质量。
    if len(p)!=366 or len(rows)!=366 or len(keep)!=365 or max(dist)>.002:
        raise ValueError('unexpected STEP or assembly revision')
    dup, = set(range(len(p))) - set(keep)
    anchor, = np.where(np.all(np.isclose(p[keep], p[dup], rtol=0, atol=1e-5), axis=1))[0]
    if 'Mirror' not in rows[labels[dup]]['name'] or not np.allclose(raw[dup], raw[keep[anchor]]):
        raise ValueError('unexpected duplicate solid')
    p = p[keep]
    names = [rows[labels[i]]['name'] for i in keep]
    volumes = p[:,0]
    if np.any(volumes <= 0):
        raise ValueError('nonpositive volume')
    centre = np.average(p[:,1:4], 0, volumes)
    offsets = p[:,1:4] - centre
    shift = np.eye(3)*np.sum(offsets**2*volumes[:,None]) - offsets.T@(offsets*volumes[:,None])
    tensor = FRAME @ (p[:,4:].sum(0).reshape(3,3) + shift) @ FRAME.T
    tensor *= MASS*1e-6/volumes.sum()
    meshes = [(raw[i]-centre)@FRAME.T*.001 for i in keep]
    return names, meshes, centre, tensor, volumes.sum()


def bounds(pts):
    return pts.min(0), pts.max(0)


def geometry(names, meshes):
    def parts(prefix):
        return [v.reshape(-1,3) for n,v in zip(names,meshes) if n.startswith(prefix)]

    def corner(c):
        return ('front' if c[0]>0 else 'rear') + ('_left' if c[1]>0 else '_right')

    def middle(pts):
        lo,hi = bounds(pts)
        return (lo+hi)/2

    shapes, rotors = {}, {}
    def box(key, pts):
        lo, hi = bounds(pts)
        shapes[key] = dict(center_m=middle(pts).tolist(), shape='box', size=vector(hi-lo))

    def cylinder(key, p, c):
        lo,hi = bounds(p)
        radius = np.linalg.norm(p[:,:2]-c[:2],axis=1).max()
        shapes[key] = dict(center_m=[*c[:2],(hi[2]+lo[2])/2], shape='cylinder',
                           radius=float(radius), length=float(hi[2]-lo[2]))

    # 碰撞层保留上下机架、四个旋翼扫掠区、顶面板卡与四个独立支脚。
    box('body', np.concatenate(parts('双层机架')+parts('小接收器')+parts('M2')))
    box('stereo_housing', np.concatenate(parts('深度')+parts('Mirror')+parts('双目相机固定')))
    mounts = [p for p in parts('光流相机垫柱') if middle(p)[2]>0]
    box('core', np.concatenate(parts('RK3576') + mounts))
    for key,prefix in [('battery','电池'), ('pcb','3D_PCB'), ('optics','光流传感')]:
        box(key, np.concatenate(parts(prefix)))
    for p in parts('桨叶电机'):
        disk = p[p[:,2] < p[:,2].min()+.00501]
        c = middle(disk)
        rotors[corner(c)] = c.tolist()
        cylinder('guard_'+corner(c), disk, c)
    feet = []
    for p in parts('起落架'):
        c = middle(p)
        cylinder('foot_'+corner(c), p, c)
        feet.append(p[:,2].min())
    if len(feet)!=4 or np.ptp(feet)>1e-6 or len(rotors)!=4:
        raise ValueError('expected four feet and motors')
    # 简化实体未标光心。前视取镜筒前端，下视取镜头最低面，光流取双孔外包络中心。
    front, = parts('深度')
    face = front[front[:,0] > front[:,0].max()-1.e-6]
    a,b = middle(face[face[:,1]>0]),middle(face[face[:,1]<0])
    down, = parts('下摄像头')
    board, = parts('光流传感')
    base = board[board[:,2]<board[:,2].min()+1e-6]
    flow,tof = middle(base[base[:,0]>0]),middle(base[base[:,0]<0])
    sensors = dict(front_left=a.tolist(), front_right=b.tolist(), flow=flow.tolist(),
                   range=tof.tolist(), down=middle(down[down[:,2]<down[:,2].min()+1e-6]).tolist())
    if abs(a[1]-b[1]-.065)>1e-5 or not np.allclose(a[[0,2]],b[[0,2]],atol=1e-6):
        raise ValueError('front sensor geometry')
    return shapes, dict(rotors_flu_m=[rotors[k] for k in ORDER], sensors_flu_m=sensors,
                        foot_z_m=float(min(feet)), max_thrust_n=1.495514125,
                        moment_constant_m=.016, tau_up_s=.0125, tau_down_s=.025)


def vector(x):
    return ' '.join(f'{a:.12g}' for a in x)


def sdf(dest, tensor, shapes):
    def field(node, tag, value):
        ET.SubElement(node, tag).text = str(value)
    root = ET.Element('sdf',version='1.9')
    model = ET.SubElement(root,'model',name=NAME)
    field(model,'static','false')
    link = ET.SubElement(model,'link',name='base_link')
    prop = ET.SubElement(link,'inertial')
    field(prop,'pose','0 0 0 0 0 0')
    field(prop,'mass',MASS)
    m = ET.SubElement(prop,'inertia')
    for i,a in enumerate('xyz'):
        for j in range(i,3):
            field(m,'i'+a+'xyz'[j],f'{tensor[i,j]:.14g}')
    visual = ET.SubElement(link,'visual',name='assembly')
    mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
    field(mesh,'uri','model://'+NAME+'/meshes/aircraft.obj')
    for name,shape in shapes.items():
        col = ET.SubElement(link,'collision',name=name)
        field(col,'pose',vector(shape['center_m'])+' 0 0 0')
        geo = ET.SubElement(ET.SubElement(col,'geometry'),shape['shape'])
        for key in ('size','radius','length'):
            if key in shape:
                field(geo,key,shape[key])
    ET.indent(root)
    ET.ElementTree(root).write(dest/'model.sdf',encoding='utf-8',xml_declaration=True)
    (dest/'model.config').write_text(f'<model><name>{NAME}</name><version>1.0</version>'
        '<sdf version="1.9">model.sdf</sdf><description>V212.12 FLU, 175 g</description></model>\n')


def visual(dest, names, meshes):
    dest.mkdir()
    with (dest/'aircraft.mtl').open('w') as f:
        for mat,rgb in PALETTE.items():
            f.write(f'newmtl {mat}\nKa {rgb}\nKd {rgb}\nKs 0.12 0.12 0.12\nNs 24\nd 1\n\n')
    with (dest/'aircraft.obj').open('w') as f:
        f.write('mtllib aircraft.mtl\n')
        offset = 1
        for mat in PALETTE:
            group = [g for n,g in zip(names,meshes) if material(n)==mat]
            if not group:
                continue
            g = np.concatenate(group)
            v,i = np.unique(g.reshape(-1,3).round(9),axis=0,return_inverse=True)
            ix = i.reshape(-1,3)
            ix = ix[(ix[:,0]!=ix[:,1])&(ix[:,0]!=ix[:,2])&(ix[:,1]!=ix[:,2])]
            f.write(f'o {mat}\nusemtl {mat}\ns off\n')
            np.savetxt(f,v,fmt='v %.9f %.9f %.9f')
            np.savetxt(f,ix+offset,fmt='f %d %d %d')
            offset += len(v)


def build(src, out, curve):
    names, meshes, centre, tensor, volume = loadSolids(src)
    shapes, dyn = geometry(names, meshes)
    digest = hashlib.sha256((src/'assembly.step').read_bytes()).hexdigest()
    allPoints = np.concatenate(meshes).reshape(-1,3)
    dyn.update(mass_kg=MASS, inertia_flu_kg_m2=tensor.tolist(), cad_com_mm=centre.tolist(),
               cad_to_flu=FRAME.tolist(), volume_mm3=volume, solid_count=len(names),
               bounds_flu_m=[p.tolist() for p in bounds(allPoints)], source_sha256=digest,
               calibration='Legacy thrust estimate. Sensor face centres are CAD approximations.')
    geo = dict(source_sha256=digest, frame='FLU', collision_count=len(shapes), shapes=shapes)
    dest = out/'models'/NAME
    dest.mkdir(parents=True)
    visual(dest/'meshes', names, meshes)
    sdf(dest,tensor,shapes)
    (dest/'motor_thrust.yaml').write_text('# 175 g 仿真暂借旧动力数据，未实测新机推力。\n'+curve.read_text())
    for key,data in [('collision-geometry',geo),('dynamics',dyn)]:
        with (out/(key+'.json')).open('x') as f:
            json.dump(data, f, indent=2, allow_nan=False)
            f.write('\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('src','out','curve'):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    build(args.src, args.out, args.curve)
