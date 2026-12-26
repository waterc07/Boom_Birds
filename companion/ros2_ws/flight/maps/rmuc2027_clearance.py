"""场地 ENU 坐标与静态净空。高度零点取蓝方 P01 静置质心。"""
import math
import time

from config.runtime import profile


_ARENA = profile('environments/27uc')
HOME = tuple(_ARENA['home_enu_m'])
MIN_AGL = _ARENA['min_agl_m']
MIN_HEIGHT = MIN_AGL-HOME[2]


def homeFor(plan):
    return (-HOME[0],-HOME[1],HOME[2]) if plan.get('team')=='red' else HOME


def _groundGap(field, point):
    # 最近向下交点，忽略垂直面。复用 110 mm 包络检查已缓存的 CAD 三角形。
    import numpy as np
    point = np.asarray(point,dtype=float)
    faces,lo,hi = field.nearby(point)
    use = (np.all(lo[:,:2]<=point[:2],axis=1) & np.all(hi[:,:2]>=point[:2],axis=1)
           & (lo[:,2]<=point[2]))
    a,b,c = faces[use].transpose(1,0,2)
    def det(u,v):
        return u[:,0]*v[:,1]-u[:,1]*v[:,0]
    d = det(b-a,c-a)
    valid = np.abs(d)>1.e-14
    u = det(point-a,c-a)[valid]/d[valid]
    v = det(b-a,point-a)[valid]/d[valid]
    heights = ((1-u-v)*a[valid,2]+u*b[valid,2]+v*c[valid,2])
    inside = (u>=-1.e-9)&(v>=-1.e-9)&(u+v<=1.+1.e-9)&(heights<=point[2])
    floor = np.max(heights[inside], initial=-np.inf)
    plates = getattr(field,'plates',None)
    if plates is not None and plates.ORIGIN[2]<=point[2]<plates.ORIGIN[2]+MIN_AGL:
        local = (point-plates.ORIGIN) @ plates.BASIS
        if plates.covers(local[None,:])[0]:
            floor = max(floor,plates.ORIGIN[2])
    return point[2]-floor


def _lowBand(field, start, end, deadline):
    """控制器切段时直接切高度。低空升降和逆序回库都要扫过整段上下界。"""
    import numpy as np
    bottom,top = sorted((start[2]+HOME[2],end[2]+HOME[2]))
    length = math.dist(start[:2], end[:2])
    nx = max(1,math.ceil(length/.04))
    nz = max(1,math.ceil((top-bottom)/.10))
    # 任一点到最近网格节点的距离不超过半个网格对角线。
    guard = .5*math.hypot(length/nx,(top-bottom)/nz)
    levels = np.linspace(bottom,top,nz+1) if top>bottom else [bottom]
    plates = getattr(field,'plates',None)
    for j,p in enumerate(np.linspace(start,end,nx+1)):
        if deadline and j%4==0 and time.monotonic()>deadline:
            raise ValueError('绕行搜索超时，请在障碍旁补充航点')
        p[2] = bottom
        if plates is not None:
            local = (p-plates.ORIGIN) @ plates.BASIS
            edge = np.maximum(np.abs(local[:2])-plates.HALF,0.)
            if (np.hypot(*edge)<=.11+guard and bottom<plates.ORIGIN[2]+MIN_AGL-1.e-8
                    and top>=plates.ORIGIN[2]-plates.DEPTH-.11-guard):
                return p
        if hasattr(field,'nearby') and _groundGap(field,p)<MIN_AGL-1.e-8:
            return p
        for z in levels:
            p[2]=z
            if not field.margin(p,guard,False)>0.:
                return p
    return None


def _obstruction(field, start, end, deadline=None):
    """水平坐标和相对高度用米，计算净空前将高度换到场地系。"""
    import numpy as np
    if min(start[2],end[2])<MIN_AGL:
        return _lowBand(field,start,end,deadline)
    length = math.dist(start, end)
    count = max(1, math.ceil(length/.04))
    # 110 mm 包络，加半个采样步长，覆盖相邻两点间的直线。
    samples = np.linspace(start, end, count+1)
    samples[:, 2] += HOME[2]
    for j, p in enumerate(samples):
        if deadline and j % 16 == 0 and time.monotonic() > deadline:
            raise ValueError('绕行搜索超时，请在障碍旁补充航点')
        margin = field.margin(p, length/(2*count), False)
        if not margin > 0:
            return p
        if margin<.09 and hasattr(field,'nearby') and _groundGap(field,p)<.20-1.e-8:
            return p
    return None
