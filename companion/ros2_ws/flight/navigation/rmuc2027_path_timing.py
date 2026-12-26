"""轨迹采样、限速和转向复核。"""
import numpy as np
from scipy.spatial import cKDTree
from navigation.rmuc2027_avoid import modeLimit


def samplePath(path, t, fieldName):
    ts = path['t']
    i = np.clip(np.searchsorted(ts,t), 1,len(ts)-1)
    alpha = np.clip((t-ts[i-1])/(ts[i]-ts[i-1]),0.,1.)
    return (1.-alpha)*path[fieldName][i-1,:2]+alpha*path[fieldName][i,:2]


def obstacleSpeed(mission):
    # 自定义箱体旁急停再转向时，横向误差会积累到下一航点。
    # 制动模型还要给横向占据和姿态响应留余量。
    speed = modeLimit(getattr(mission,'tmfSize',32))
    return min(2.295,speed) if getattr(mission,'customBoxes',False) else speed


def retimeTurn(path):
    # 175 g 机型还要抵消水平阻力。仅延长时间，保留逐点复核过的几何路径。
    v = path['v'][:,:2]
    a = path['a'][:,:2]
    def demand(scale):
        return np.max(np.linalg.norm(.94*scale**2*a + 1.2*scale*v,axis=1))
    if demand(1.)<=3.50:
        return path
    lo,hi = 0.,1.
    for _ in range(9):
        mid = .5*(lo+hi)
        if demand(mid)>3.50:
            hi = mid
        else:
            lo = mid
    if lo<=0.:
        return None
    return dict(path,t=path['t']/lo,v=path['v']*lo,a=path['a']*lo**2)


def retimeDock(path):
    """EGO 可能带非零终速到达板心。保持几何路径，最后一段逐渐降到 0.18 m/s 以下。"""
    t,v,a = path['t'],path['v'],path['a']
    if len(t)<2 or np.any(np.diff(t)<=0.):
        return None
    endSpeed = np.linalg.norm(v[-1,:2])
    if endSpeed<=.18:
        return retimeTurn(path)
    duration = min(1.1,t[-1]-t[0])
    phase = np.clip(1.+(t[:,None]-t[-1])/duration,0.,1.)
    reduction = 1.-.18/endSpeed
    rate = 1.-reduction*phase**2*(3.-2.*phase)
    slope = -6.*reduction*phase*(1.-phase)/duration
    step = 2.*np.diff(t)/(rate[1:,0]+rate[:-1,0])
    return retimeTurn(dict(path,t=np.r_[0.,np.cumsum(step)],v=v*rate,
                           a=a*rate**2+v*rate*slope))


def cruiseMiddle(path, vmax):
    """长绕行只加快中段。起止速度、加速度不变，采样位置不变。"""
    t,v,a = path['t'],path['v'],path['a']
    if t[-1]<5. or np.diff(t).min()<=0.:
        return path
    phase = np.pi*t[:,None]/t[-1]
    for factor in (.90,.60,.30):
        rate = 1.+factor*np.sin(phase)**2
        slope = factor*np.pi/t[-1]*np.sin(2.*phase)
        velocity = v*rate
        acceleration = a*rate**2+v*rate*slope
        if (np.max(np.linalg.norm(velocity[:,:2],axis=1))>vmax or
                np.max(np.linalg.norm(acceleration[:,:2],axis=1))>3.50 or
                np.max(np.linalg.norm((.94*acceleration+1.20*velocity)[:,:2],axis=1))>3.50):
            continue
        step = np.diff(t)*.5*(1./rate[1:,0]+1./rate[:-1,0])
        return dict(path,t=np.r_[0.,np.cumsum(step)],v=velocity,a=acceleration)
    return path


def legClock(path, age, dt, position):
    # 刹车后起步可能落后样条数十厘米。只减慢沿轨进度，横向误差由位置环处理。
    if dt<=0. or not len(path['t']):
        return age
    p = samplePath(path,age,'p')
    v = samplePath(path,age,'v')
    speed = np.linalg.norm(v)
    if speed<.30:
        return age
    lag = (p-position)@v/speed
    delay = min(.9*dt,max(0.,lag-.07)/speed)
    return age-delay


def lateralClearance(cloud, start, goal):
    """给手动航段中部的前向回波补三格侧向余量，保留原始点和端点附近占据。"""
    delta = goal-start
    length = np.linalg.norm(delta)
    if length<1.4 or not len(cloud):
        return cloud
    unit = delta/length
    normal = np.array([unit[1],-unit[0]])
    along = (cloud-start)@unit
    side = (cloud-start)@normal
    mid = cloud[(along>.60)&(along<length-.65)&(np.abs(side)<.60)]
    if not len(mid):
        return cloud
    return np.vstack([cloud]+[mid+normal*offset for offset in (-.21,-.14,-.07,.07,.14,.21)])


def shadowVolume(cloud, origin, unit, length, previous, sweep=None):
    """沿航段补齐近障背后的盲区，保留原始占据。只使用当前估计和上次采纳的样条。"""
    normal = np.array([unit[1],-unit[0]])
    local = (cloud-origin)@np.stack([unit,normal]).T
    band = local[(np.abs(local[:,1])<.32)&(local[:,0]>.30)&(local[:,0]<length-.52)]
    if not len(band):
        return cloud
    start = band[:,0].min()
    lateral = np.median(band[:,1])
    # 飞行中切到另一侧会产生过大的瞬时转率。旧侧仍可用时，在另一侧多预留一格。
    if previous is not None:
        offset = (previous['p'][:,:2]-origin)@normal
        lateral = -offset[np.argmax(np.abs(offset))]
    bias = np.clip(lateral,-.075,.075)
    end = min(length-.83,max(band[:,0].max(),start+1.75))
    if end<=start:
        return cloud
    left,right = bias-.56,bias+.56
    if sweep is not None and len(sweep) and previous is None:
        # 盲区的一侧紧邻灯靶扫掠面时，将两者间的窄缝合并。实测占据保持不变。
        uv = np.mgrid[.4:1.31:.1,.5:.86:.05].reshape(2,-1).T
        tree = cKDTree(sweep)
        blocked = [tree.query(origin+uv@np.stack([unit,sign*normal]))[0].min()<.275
                   for sign in (-1,1)]
        if blocked==[True,False]:
            left,right = -.94,.52
        elif blocked==[False,True]:
            left,right = -.52,.94
    grid = np.mgrid[start:end+.03:.07,left:right+.03:.07]
    shadow = grid.reshape(2,-1).T
    if previous is not None and sweep is not None and abs(lateral)>.32:
        # 换轨时末箱可能仍被前箱挡住。在已选择的绕行侧多留两格，
        # 保持近端 8 格不变，避免把当前位置并入膨胀区。
        side = -1 if lateral > 0. else 1
        edge = grid[:,8:,0 if side<0 else -1].T
        shadow = np.vstack([shadow,edge+[0.,side*.07],edge+[0.,side*.14]])
    return np.vstack([cloud,origin+shadow@np.stack([unit,normal])])


def abruptTurn(path, previous, age, elapsed):
    for horizon in (.28,.55):
        v = samplePath(path,age+horizon,'v')
        old = samplePath(previous,elapsed+horizon,'v')
        scale = np.linalg.norm(v)*np.linalg.norm(old)
        if scale>.08 and old@v < .76*scale:
            return True
    return False
