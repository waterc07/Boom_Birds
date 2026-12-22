"""从已校验的空地计划导出单文件 Gazebo 世界。模型原点为机体质心，板位为正面中心。"""
from copy import deepcopy
from math import isclose, isfinite, pi, radians
from pathlib import Path
import xml.etree.ElementTree as ET

from perception.rmuc2027_radar_board import DOTS, PANELS, RADIUS, SIZE


TEMPLATE = Path.home()/'workspace/Boom_Birds-local/bb_build/rmuc2027-gpu-20261220-01/server/world.sdf'
DARK = (.075,.085,.105)
SILVER = (.56,.59,.62)
PLATES = {'base':(.0147,.141,.125),'outpost':(.042,.14,.123)}


def _xyz(values):
    if not all(isfinite(x) for x in values):
        raise ValueError('non-finite world coordinate')
    return ' '.join(format(x,'.14g') for x in values)


def _pose(x,y,z,yaw=0.,pitch=0.):
    return _xyz((x,y,z,0.,pitch,yaw))


def _paint(visual,rgb):
    material = ET.SubElement(visual,'material')
    for field in ('ambient','diffuse'):
        ET.SubElement(material,field).text = _xyz((*rgb,1.))
    ET.SubElement(material,'specular').text = '0 0 0 1'


def _static(world,name,pose):
    model = ET.SubElement(world,'model',name=name)
    ET.SubElement(model,'pose').text = pose
    ET.SubElement(model,'static').text = 'true'
    return ET.SubElement(model,'link',name='body')


def _box(link,name,pose,size,rgb,solid=True):
    for tag in (('visual','collision') if solid else ('visual',)):
        item = ET.SubElement(link,tag,name=name+'_'+tag)
        ET.SubElement(item,'pose').text = pose
        box = ET.SubElement(ET.SubElement(item,'geometry'),'box')
        ET.SubElement(box,'size').text = _xyz(size)
        if tag=='visual':
            _paint(item,rgb)


def _stand(link,offset,height,back=0.):
    _box(link,'post'+str(offset),_pose(-back-.012,offset,-height/2),(.024,.024,height),DARK)


def _face(row):
    return _pose(row['x'],row['y'],row['z'],radians(row['yaw']))


def _panels(world,row):
    link = _static(world,'radar_panels',_face(row))
    for i,offset in enumerate(PANELS):
        _stand(link,offset,row['z'],.003)
        _box(link,f'panel_{i}',_pose(-.0015,offset,0.),(.003,*SIZE),(.86,)*3)
    for i,(u,v) in enumerate(DOTS):
        mark = ET.SubElement(link,'visual',name=f'dot_{i}')
        ET.SubElement(mark,'pose').text = _pose(.00025,u,v,pitch=pi/2)
        disk = ET.SubElement(ET.SubElement(mark,'geometry'),'cylinder')
        ET.SubElement(disk,'radius').text = str(RADIUS)
        ET.SubElement(disk,'length').text = '.0005'
        _paint(mark,(.007,)*3)


def _target(world,row,team):
    kind = row['kind']
    depth,width,height = PLATES[kind]
    link = _static(world,kind+'_plate',_face(row))
    _stand(link,0.,row['z'],depth)
    _box(link,'plate',_pose(-depth/2,0.,0.),(depth,width,height),DARK)
    color = (.88,.04,.02) if team=='blue' else (.02,.15,.94)
    for i,sign in enumerate((-1,1)):
        _box(link,f'edge_{i}',_pose(.00025,sign*(width/2-.009),0.),
             (.0005,.009,height*.8),color,False)


def _aircraft(world,start):
    model = world.find("model[@name='aircraft_175g']")
    if model is None or not isclose(sum(float(x.text) for x in model.findall('link/inertial/mass')),
                                    .175,abs_tol=1.e-8):
        raise ValueError('missing 175 g template')
    for link in model.findall('link'):
        for sensor in link.findall("sensor[@type='custom']"):
            link.remove(sensor)
    body = model.find("link[@name='base_link']")
    body.find("sensor[@name='left']/camera/image/format").text = 'R8G8B8'
    # 保留原碰撞、惯量和四个电机。预览通过碰撞体轮廓显示机身，下载后无需 CAD 网格。
    body.remove(body.find("visual[@name='assembly']"))
    feet = []
    for part in body.findall('collision'):
        name = part.get('name')
        if name.startswith('foot_'):
            feet.append(float(part.findtext('pose').split()[2])-
                        .5*float(part.findtext('geometry/cylinder/length')))
        visual = ET.SubElement(body,'visual',name=name+'_shell')
        visual.extend([deepcopy(part.find('pose')),deepcopy(part.find('geometry'))])
        _paint(visual,(.97,.5,.1) if name=='stereo_housing' else
               SILVER if name.startswith('guard_') else DARK)
    if len(feet)!=4 or max(feet)-min(feet)>1.e-6:
        raise ValueError('inconsistent landing gear')
    model.find('pose').text = _pose(start['x'],start['y'],-min(feet),radians(start['yaw']))


def buildWorld(plan,out):
    """调用方提供空地计划与独占目录；只写 world.sdf，不启动飞控。"""
    if plan['terrain']!='flat':
        raise ValueError('expected flat terrain')
    root = ET.parse(TEMPLATE).getroot()
    world = root.find('world')
    world.set('name','flat_test')
    for item in list(world):
        if item.tag=='model' and item.get('name')=='aircraft_175g':
            continue
        if item.tag=='plugin' and item.get('filename','').startswith('gz-sim-'):
            continue
        if item.tag not in ('light','physics','scene'):
            world.remove(item)
    world.find('physics/real_time_factor').text = '1'
    _aircraft(world,plan['start'])
    floor = _static(world,'ground',_pose(0.,0.,0.))
    _box(floor,'floor',_pose(0.,0.,-.025),(28.,15.,.05),(.30,.33,.36))
    if plan['target']:
        _target(world,plan['target'],plan['team'])
    if plan['radar']:
        _panels(world,plan['radar'])
    if world.find('.//uri') is not None:
        raise ValueError('unexpected external asset')
    ET.indent(root)
    path = Path(out)/'world.sdf'
    with path.open('xb') as stream:
        ET.ElementTree(root).write(stream,encoding='utf-8',xml_declaration=True)
    return path
