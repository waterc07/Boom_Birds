"""27UC 三个单轴往复试验箱。仅仿真装置和飞后复核可读取其轨迹。"""
import csv
import json
import math
from xml.etree import ElementTree as ET

import numpy as np


NAMES = ('bb_mover_1', 'bb_mover_2', 'bb_mover_3')
SIZES = np.tile([.32,.32,.74], (3,1))
CENTERS = np.array([[-.25,2.51,2.43],[.20,5.25,2.43],[-2.60,3.25,2.43]])
AXES = np.array([[2.975,2.298,0.],[1.,0.,0.],[0.,1.,0.]])
AXES /= np.linalg.norm(AXES,axis=1)[:,None]
MASS = 10.


def crossingPreset(variant, *, version=2):
    """P01 到东线 W1，沿航段 1.27、1.88、2.49 m 处同时横穿。"""
    if type(variant) is not int or variant not in (1,2,3):
        raise ValueError('三箱同步预设仅支持 1–3')
    centers = ((.1216,2.0303),(-.2513,2.5131),(-.6242,2.9958))
    # 6 s 周期将第三档过线相位从 15.4 s 移到 16.5 s。旧录包仍用 5.6 s。
    period = (4.4,5.,5.6 if version==1 else 6.)[variant-1]
    return [dict(x=x,y=y,axis=37.68,amp=(.26,.32,.38)[variant-1],
                 period=period,phase=0.,sx=.30,sy=.30,sz=.74)
            for x,y in centers]


def crossingAxes(crossing):
    angles = np.radians([p['axis'] for p in crossing])
    return np.column_stack((np.cos(angles),np.sin(angles),np.zeros(len(crossing))))


def checkSweep(crossing, points):
    axes = crossingAxes(crossing)[:,:2]
    centers = np.array([[p['x'],p['y']] for p in crossing])
    sizes = np.array([[p['sx'],p['sy']] for p in crossing])
    half = sizes*.5
    vectors = axes*np.array([p['amp'] for p in crossing])[:,None]
    if np.any(np.abs(centers)+np.abs(vectors)+half > [13.9,7.4]):
        raise ValueError('箱体全行程须在场内')
    for i,p in enumerate(crossing):
        proj = (points-centers[i])@axes[i]
        nearest = centers[i]+np.clip(proj,-p['amp'],p['amp'])[:,None]*axes[i]
        if np.any(np.linalg.norm(points-nearest,axis=1)<=np.linalg.norm(half[i])+np.r_[.42,np.full(len(points)-1,.18)]):
            raise ValueError(f'箱 {i+1} 的行程过于接近起降点或航点')
        for j in range(i):
            # 扫掠区域为矩形与一条线段的 Minkowski 和。分离轴是矩形法线及行程法线。
            normal = np.vstack((np.eye(2),axes[[i,j]][:,::-1]*[1.,-1.]))
            motion = vectors[[i,j]]
            if p['period']==crossing[j]['period']:
                # 同周期的相对运动仍是一条线段，允许同向移动时路径重叠。
                sign = 1. if p['phase']==crossing[j]['phase'] else -1.
                motion = (vectors[i]-sign*vectors[j])[None,:]
                normal = np.vstack((normal,motion[:,::-1]*[1.,-1.]))
            extent = np.abs(normal)@(half[i]+half[j]+.02)+np.abs(normal@motion.T).sum(axis=1)
            if not np.any(np.abs(normal@(centers[i]-centers[j]))>extent):
                raise ValueError(f'箱 {j+1} 和箱 {i+1} 的行程可能相撞')


def parameters(variant, crossing=None):
    if type(variant) is not int or variant not in (1,2,3):
        raise ValueError('expected moving obstacle variant 1, 2 or 3')
    if crossing is not None:
        # 零初速弹簧从 center - amp * axis 出发，phase=0 的 q(0) 为正。
        return dict(variant=variant,names=NAMES[:len(crossing)],rules=2,
                    sizes=[[p['sx'],p['sy'],p['sz']] for p in crossing],
                    centers=[[p['x'],p['y'],p.get('z',2.422)] for p in crossing],
                    axes=crossingAxes(crossing).tolist(),
                    amplitudes=[-p['amp'] if p['phase']==0 else p['amp'] for p in crossing],
                    periods=[p['period'] for p in crossing])
    amplitudes = np.array([(.12,.13,.14)[variant-1],.36,.35])
    signs = [(1.,-1.,1.),(-1.,1.,-1.),(1.,1.,-1.)][variant-1]
    periods = np.array([5.6-.8*(variant-1), 6.4-.6*(variant-1), 4.7+.5*(variant-1)])
    return dict(variant=variant, names=NAMES, sizes=SIZES.tolist(), centers=CENTERS.tolist(),
                axes=AXES.tolist(), amplitudes=(amplitudes*signs).tolist(), periods=periods.tolist())


def _values(vector):
    return ' '.join(str(float(x)) for x in vector)


def addMovers(world, folder, variant, crossing=None):
    """Gazebo 按 m·q''+k(q−q0)=0 积分。碰撞会改变弹簧运动，传感器取实际位姿。"""
    m = parameters(variant,crossing)
    for i, name in enumerate(m['names']):
        box = ET.SubElement(world,'model',name=name)
        size = np.array(m['sizes'][i])
        amp = m['amplitudes'][i]
        start = m['centers'][i]-amp*np.array(m['axes'][i])
        ET.SubElement(box,'pose').text = _values(start)+' 0 0 0'
        body = ET.SubElement(box,'link',name=name+'_body')
        inertia = ET.SubElement(body,'inertial')
        ET.SubElement(inertia,'mass').text = str(MASS)
        tensor = ET.SubElement(inertia,'inertia')
        moments = MASS*((size@size)-size**2)/12
        for axis,value in zip(('ixx','iyy','izz'), moments):
            ET.SubElement(tensor,axis).text = str(value)
        for kind in ('visual','collision'):
            part = ET.SubElement(body,kind,name=kind)
            geom = ET.SubElement(ET.SubElement(part,'geometry'),'box')
            ET.SubElement(geom,'size').text = _values(size)
            if kind == 'visual':
                ET.SubElement(ET.SubElement(part,'material'),'diffuse').text = '1 .25 .02 1'
        slide = ET.SubElement(box,'joint',name='slide',type='prismatic')
        ET.SubElement(slide,'parent').text = 'world'
        ET.SubElement(slide,'child').text = body.get('name')
        axis = ET.SubElement(slide,'axis')
        ET.SubElement(axis,'xyz').text = _values(m['axes'][i])
        limits = ET.SubElement(axis,'limit')
        ET.SubElement(limits,'lower').text = str(min(0.,2*amp)-.02)
        ET.SubElement(limits,'upper').text = str(max(0.,2*amp)+.02)
        dyn = ET.SubElement(axis,'dynamics')
        ET.SubElement(dyn,'spring_reference').text = str(amp)
        ET.SubElement(dyn,'spring_stiffness').text = str(MASS*(2*math.pi/m['periods'][i])**2)
        ET.SubElement(dyn,'damping').text = '0'
    (folder/'movers.json').write_text(json.dumps(m, indent=2))


def saveMovers(folder, rows):
    with (folder/'movers.csv').open('x') as out:
        writer = csv.writer(out)
        count = (len(rows[0])-1)//3 if len(rows) else len(NAMES)
        writer.writerow(['t']+[f'{axis}{i+1}' for i in range(count) for axis in 'xyz'])
        writer.writerows(rows)

