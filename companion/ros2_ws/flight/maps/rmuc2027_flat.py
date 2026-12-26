"""空地坐标变换。角度从东向北为正。"""
from math import cos, sin, radians


def world(p,normal=0.,right=0.,up=0.):
    a=radians(p['yaw'])
    return (p['x']+normal*cos(a)-right*sin(a),p['y']+normal*sin(a)+right*cos(a),p.get('z',0.)+up)


def local(p,x,y):
    a=radians(p['yaw'])
    dx,dy=x-p['x'],y-p['y']
    return dx*cos(a)+dy*sin(a),dy*cos(a)-dx*sin(a)
