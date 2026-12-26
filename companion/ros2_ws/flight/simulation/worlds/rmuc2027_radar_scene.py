"""雷达标识的世界坐标 STL。只加入前视场景，不进入定位地图和碰撞体。"""
from hashlib import sha256
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import Delaunay

from simulation.sensors.rmuc2027_front_render import STL, boxFaces
from perception.rmuc2027_radar_board import CORNER, DESIGN, DOTS, PANELS, RADIUS, SIZE, UP


def _panels(board):
    half = .5*np.asarray(SIZE)
    # 24 边形在半径 90 mm 时弦高不足 0.8 mm。圆点和面板共边，避免远距离深度冲突。
    a = np.arange(24)*np.pi/12
    ring = RADIUS*np.column_stack([np.cos(a),np.sin(a)])
    outline = []
    for i,sign in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
        a = np.linspace(i,i+1,5)*np.pi/2
        outline.extend((half-CORNER)*sign + CORNER*np.column_stack([np.cos(a),np.sin(a)]))
    outline = np.asarray(outline)
    paper,ink = [],[]
    for offset in PANELS:
        center = board.center+offset*board.right
        dots = DOTS[np.abs(DOTS[:,0]-offset)<half[0]]-[offset,0.]
        # 三角剖分只保留白色区域，圆内使用等角扇形，避免细长三角形被渲染器剔除。
        contours = [outline,*(dot+ring for dot in dots)]
        flat = np.vstack(contours)
        group = np.repeat(np.arange(len(contours)),[len(q) for q in contours])
        idx = Delaunay(flat).simplices
        inside = (group[idx].min(axis=1)>0) & (np.ptp(group[idx],axis=1)==0)
        vertices = center+flat[:,:1]*board.right+flat[:,1:]*UP
        paper.append(vertices[idx[~inside]])
        for i,dot in enumerate(dots,1):
            rim = vertices[group==i]
            origin = center+dot[0]*board.right+dot[1]*UP
            ink.append(np.stack([np.broadcast_to(origin,rim.shape),rim,np.roll(rim,-1,axis=0)],axis=1))
        front = vertices[:len(outline)]
        back = front-.003*board.normal
        adjacent = np.roll(front,-1,axis=0)
        aft = np.roll(back,-1,axis=0)
        paper.extend([np.stack([np.broadcast_to(center-.003*board.normal,back.shape),aft,back],axis=1),
                      np.stack([front,back,aft],axis=1),np.stack([front,aft,adjacent],axis=1)])
    if len(ink)!=len(DOTS):
        raise ValueError('radar dots outside the panels')
    return np.vstack(paper),np.vstack(ink)


def _frame(board):
    # 图 4-18/19 的护栏在板前，支架在板后。横向尺寸和高度均为米。
    base = np.array([*board.center[:2],board.deckZ])
    axes = np.stack([board.right,UP,board.normal])
    pieces = []

    def box(x,z,depth,width,height,thick):
        faces = boxFaces([[0.,0.,0.]],[[width,height,thick]],False)[:,:9].reshape(-1,3,3)
        pieces.append(base+np.array([x,z,depth])@axes+faces@axes)

    rail = .155
    box(0.,1.08,rail,3.40,.04,.04)
    for x in np.arange(-8,9)*.20:
        box(x,.53,rail,.04,1.06,.04)
    for x in PANELS:
        top = board.center[2]-board.deckZ+SIZE[1]/2
        box(x,top/2,-.023,.04,top,.04)
    return np.vstack(pieces)


def _stl(faces):
    records = np.zeros(len(faces),dtype=STL)
    normal = np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
    length = np.linalg.norm(normal,axis=1)
    if not np.isfinite(length).all() or (length<=1.e-12).any():
        raise ValueError('invalid radar geometry')
    records['normal'] = normal/length[:,None]
    records['tri'] = faces
    return struct.pack('<80sI',b'27UC radar visual',len(faces))+records.tobytes()


def addRadar(venue,board,out):
    """两条渲染路径共用各材质的三角面，重复生成只复用内容一致的文件。"""
    if venue is None or venue.get('name')!='rmuc2027_venue' or venue.find('link') is None:
        raise ValueError('radar needs a venue')
    link = venue.find('link')
    if link.find("visual[@name='radar_paper']") is not None:
        raise ValueError('duplicate radar visuals')
    root = Path(out).resolve()/'radar-visuals'
    root.mkdir(parents=True,exist_ok=True)
    paper,ink = _panels(board)
    hashes = {}
    for name,faces,gray in [('radar_paper',paper,.86),('radar_ink',ink,.007),
                            ('radar_frame',_frame(board),.045)]:
        path = root/(board.team+'_'+name+'.stl')
        payload = _stl(faces)
        try:
            with path.open('xb') as stream:
                stream.write(payload)
        except FileExistsError:
            if path.read_bytes()!=payload:
                raise ValueError(f'radar mesh changed: {path}')
        hashes[path.name] = sha256(payload).hexdigest()
        visual = ET.SubElement(link,'visual',name=name)
        ET.SubElement(visual,'cast_shadows').text = 'false'
        mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
        ET.SubElement(mesh,'uri').text = str(path)
        material = ET.SubElement(visual,'material')
        for field in ('ambient','diffuse'):
            ET.SubElement(material,field).text = f'{gray} {gray} {gray} 1'
        ET.SubElement(material,'specular').text = '0 0 0 1'
    return dict(team=board.team,design=DESIGN,source=board.source,
                center_m=board.center.tolist(),normal=board.normal.tolist(),
                right=board.right.tolist(),deck_z_m=board.deckZ,meshes_sha256=hashes)
