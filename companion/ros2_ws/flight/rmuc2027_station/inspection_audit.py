"""27UC 已结束仿真的观测期间可见面距离复核。仅输出整段统计。"""
from hashlib import sha256
from itertools import product
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

_CORNERS = np.array(list(product([-1., 1.], repeat=3)))


def _read(path):
    return json.loads(path.read_text())


def _check(ok, code):
    if not ok:
        raise ValueError(code)


def _ticks(times, stop, duration=5.):
    start = stop - duration
    _check(np.isfinite(stop) and np.isfinite(times).all() and (np.diff(times)>0).all(), 'invalid_clock')
    _check(len(times)>1 and times[0]<=start and times[-1]>=stop, 'short_history')
    lo,hi = times.searchsorted(start, side='right')-1,times.searchsorted(stop)
    _check(np.diff(times[lo:hi+1]).max()<=.050001, 'pose_gap')
    return np.r_[start, times[(times>start)&(times<stop)], stop]


def _poses(times, raw, ticks):
    _check(raw.shape==(len(times),7) and np.isfinite(raw).all(), 'invalid_pose')
    _check(np.allclose(np.linalg.norm(raw[:,3:],axis=1),1.,atol=.001), 'invalid_orientation')
    xy = np.array([np.interp(ticks,times,v) for v in raw[:,:3].T]).T
    rot = Slerp(times,Rotation.from_quat(raw[:,3:]))(ticks).as_matrix()
    return xy,rot


def _faces(world, kind, side='red'):
    _check(side in ('red','blue'), 'wrong_side')
    # 基地用 visual_018 的中央斜板包围盒，与 public/armor_geometry.js 同源。
    if kind=='base':
        a = np.deg2rad(27.5)
        sign = 1. if side=='blue' else -1.
        normal = np.array([-sign*np.sin(a),0.,np.cos(a)])
        across = np.array([0.,sign,0.])
        axes = np.column_stack([normal, across, np.cross(normal,across)])
        p = [11.45864,0.,1.07081] if side=='blue' else [-11.46024,.00005,1.07081]
        yield None,np.array(p),axes,np.array([.00735,.0705,.0625])
    else:
        part = 'rmuc_outpost_'+side
        for j in range(3):
            node = world.find(f"model[@name='{part}']/link/collision[@name='armor_{j}']")
            pose = np.fromstring(node.findtext('pose'),sep=' ')
            half = .5*np.fromstring(node.findtext('geometry/box/size'),sep=' ')
            yield part,pose[:3],Rotation.from_euler('xyz',pose[3:]).as_matrix(),half


def _overlap(truth, observed):
    x,y,w,h = observed
    a,b,c,d = truth
    area = max(0,min(a+c,x+w)-max(x,a))*max(0,min(b+d,y+h)-max(y,b))
    return area / (w*h+c*d-area)


def _occluders(wp, world, mission, times, ticks):
    """飞后按 physics.sdf 里的轴对齐箱体和 Gazebo 同步位置重建遮挡。"""
    def geometry(name):
        model = world.find(f"model[@name='{name}']")
        _check(model is not None, 'missing_box')
        pose = np.fromstring(model.findtext('pose',''),sep=' ')
        half = .5*np.fromstring(model.findtext('link/visual/geometry/box/size',''),sep=' ')
        _check(pose.shape==(6,) and np.isfinite(pose).all() and (pose[3:]==0.).all()
               and half.shape==(3,) and np.isfinite(half).all() and (half>0.).all(), 'box_geometry')
        return pose[:3],half

    if mission.get('obstacle'):
        center,half = geometry('tof_test_0')
        yield np.broadcast_to(center,(len(ticks),3)),half
    if mission.get('moving'):
        from simulation.rmuc2027_movers import NAMES
        count = len(mission.get('crossing',NAMES))
        raw = np.loadtxt(wp/'movers.csv',delimiter=',',skiprows=1,ndmin=2)
        _check(0<count<=len(NAMES) and raw.shape==(len(times),1+count*3)
               and np.isfinite(raw).all() and np.array_equal(times,raw[:,0]), 'mover_clock')
        for i,name in enumerate(NAMES[:count]):
            _,half = geometry(name)
            xyz = np.column_stack([np.interp(ticks,times,c) for c in raw[:,1+i*3:4+i*3].T])
            yield xyz,half


def _range(mesh, eye, rot, camera, poses, faces, boxes=None, *, occluders=()):
    f,c,size,clip = camera
    best = strict = np.inf
    count = 0
    for part,p,r,half in faces:
        if part:
            move,tilt = poses[part]
            p,r = move+tilt@p,tilt@r
        origin = (eye-p)@r
        if origin[0] <= 0.:
            continue
        xyz = ((_CORNERS*half)@r.T+p-eye)@rot
        if xyz[:,0].min()<=clip:
            continue
        uv = c-f*xyz[:,1:]/xyz[:,0,None]
        bounds = np.floor(uv.min(0)).astype(int),np.ceil(uv.max(0)).astype(int)
        complete = (bounds[0]>=0).all() and (bounds[1]<size).all()
        lo,hi = np.maximum(0,bounds[0]),np.minimum(size,bounds[1])
        if (hi<=lo).any():
            continue
        u,v = np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]))
        local = np.column_stack([np.ones(u.size),(c[0]-u.ravel()-.5)/f[0],(c[1]-v.ravel()-.5)/f[1]])
        rays = local@rot.T
        rays /= np.linalg.norm(rays,axis=1)[:,None]
        dist,_ = mesh.trace(np.broadcast_to(eye,rays.shape),rays)
        valid = np.isfinite(dist)&(dist>clip)
        if occluders:
            from perception.rmuc2027_tmf8829 import boxHits
            # 比板面最远角还远的箱体无需逐像素检查。箱体首交不能当成板面回波。
            far = np.linalg.norm(xyz,axis=1).max()+.006
            for center,extent in occluders:
                if np.linalg.norm(np.maximum(np.abs(eye-center)-extent,0.))<=far:
                    valid &= boxHits(eye-center,rays,extent)>dist
        if not valid.any():
            continue
        hit = origin+dist[valid,None]*(rays[valid]@r)
        # 只认场地和活动机构的首交点。3 mm 为网格与板体包围盒间的拟合容差。
        inside = (np.abs(hit)<=half+.003).all(1)
        skin = (hit[:,0]>=-.003)&inside
        if complete and origin[0]>=.32*np.linalg.norm(origin) and inside.sum()>=4:
            bx,by = u.ravel()[valid][inside],v.ravel()[valid][inside]
            if np.ptp(bx)>=1 and np.ptp(by)>=1:
                if boxes is not None:
                    boxes.append((int(bx.min()),int(by.min()),int(np.ptp(bx))+1,int(np.ptp(by))+1))
                if skin.any():
                    strict = min(strict, float(dist[valid][skin].min()))
        # 物理可见性不套识别倾角门槛。排除背面及板边 5 mm，保留至少 4 个跨行列的首交像素。
        inset = (skin & (hit[:,0]>=0.) & (np.abs(hit[:,1:])<=half[1:]-.005).all(1))
        if origin[0]<=half[0] or inset.sum()<4:
            continue
        if np.ptp(u.ravel()[valid][inset])<1 or np.ptp(v.ravel()[valid][inset])<1:
            continue
        distance = float(dist[valid][inset].min())
        if distance<best:
            best,count = distance,int(inset.sum())
    return best,strict,count


def _audit(wp, kind, out, photos):
    from perception.rmuc2027_scene_vision import FIELD_MODELS,loadScene
    _check(kind in ('base','outpost'), 'unknown_kind')
    _check(all((wp/(k+'.exit')).read_text().strip()=='0' for k in ('gazebo','px4')), 'not_closed')
    mission = _read(wp/'mission.json')
    side = mission.get('observe_side')
    _check((mission.get('team','blue'),side) in (('red','blue'),('blue','red')), 'wrong_side')
    points = mission['points']
    _check(mission['observe']==kind and points and float(points[-1]['hold'])>=5., 'short_hold')
    events = _read(wp/'events.json')
    stop = [t for t,e,n in events if e=='wp_reached' and int(n)==len(points)]
    _check(len(stop)==1, 'incomplete_stop')
    scene = _read(wp/'scene.json')
    folder = Path(scene['scene_dir'])
    base = Path(__file__).resolve().parents[5]/'Boom_Birds-local/bb_build'
    lib = Path(os.environ.get('BB_RAY_LIBRARY',base/'rmuc2027-overlap-20261220-01/ray.so'))
    hashes = dict(line.split('  ',1)[::-1] for line in (wp.parent/'flight.sha256').read_text().splitlines() if '  ' in line)
    for path in (lib,folder/'world.sdf',folder/'terrain-visuals/field.json'):
        _check(hashes.get(str(path))==sha256(path.read_bytes()).hexdigest(), 'geometry_changed')
    _check(sha256((wp/'field.json').read_bytes()).hexdigest()==scene['field_sha256']==hashes[str(folder/'terrain-visuals/field.json')], 'field_changed')
    sdf = ET.parse(wp/'physics.sdf').find('world')
    sensor = sdf.find(".//sensor[@name='left']")
    offset = np.fromstring(sensor.findtext('pose'),sep=' ')
    _check(np.all(offset[3:]==0.) and np.allclose(offset[:3],_read(wp/'airframe.json')['front_flu_m']), 'camera_geometry')
    lens = sensor.find('camera/lens/intrinsics')
    f,c = np.array([float(lens.findtext(k)) for k in ('fx','fy','cx','cy')]).reshape(2,2)
    size = np.array([int(sensor.findtext('camera/image/'+k)) for k in ('width','height')])
    _check(tuple(size)==(640,480) and _read(wp/'rgb.json')['source']=='gazebo/left', 'not_left')
    _check(np.isfinite(f).all() and (f>0).all() and np.isfinite(c).all(), 'camera_geometry')
    camera = f,c,size,float(sensor.findtext('camera/clip/near'))
    poses = np.loadtxt(wp/'pose.csv',delimiter=',',skiprows=1,ndmin=2)
    times = poses[:,0]
    ticks = _ticks(times,stop[0],float(points[-1]['hold']))
    count = len(ticks)
    # 逐个原始曝光复核框，不能用最近的姿态替代旋转机构的曝光时刻。
    ticks = np.r_[ticks, [p['stamp'] for p in photos]]
    xyz,rot = _poses(times,poses[:,1:],ticks)
    moving = [json.loads(s) for s in (wp/'mechanisms.jsonl').read_text().splitlines()]
    _check(np.array_equal(times,[t for t,_ in moving]), 'mechanism_clock')
    parts = {}
    for name in FIELD_MODELS:
        raw = np.array([q[name][0]+q[name][1] for _,q in moving])
        parts[name] = _poses(times,raw,ticks)
    mesh,_ = loadScene(lib,None,folder)
    faces = list(_faces(sdf,kind,side))
    blocks = list(_occluders(wp,sdf,mission,times,ticks))
    published = {}
    if photos:
        published = {q['frame']:q['detections'] for q in
                     map(json.loads,(wp/'plates.jsonl').read_text().splitlines())}
    matches = []
    distances = []
    for i,(p,r) in enumerate(zip(xyz,rot)):
        state = {k:(x[i],u[i]) for k,(x,u) in parts.items()}
        mesh.setPoses(state)
        boxes = [] if i>=count else None
        blockers = [(xyzBox[i],half) for xyzBox,half in blocks]
        result = _range(mesh,p+r@offset[:3],r,camera,state,faces,boxes,occluders=blockers)
        if i<count:
            distances.append(result)
        else:
            photo = photos[i-count]
            if (result[0]<=1. and photo['scene']==kind and 'delay_ms' in photo
                    and any(_overlap(truth,d['box'])>=.50 for d in published.get(photo['frame'],())
                            if d['kind']==kind and d.get('side')==side for truth in boxes)):
                matches.append(photo)
    if photos:
        out['box50_frames'] = len(matches)
        out['box50_ok'] = int(len(matches)>=3 and len(matches)*5>=len(photos)*3
                              and matches[-1]['stamp']-matches[0]['stamp']>=.30)
        if matches:
            best = max(matches,key=lambda p:p['similarity'])
            out.update(observation_frame=best['frame'],observation_stamp=best['stamp'])
    distances,strict,pixels = np.array(distances).T
    observed = distances[np.isfinite(distances)]
    valid = int((distances<=1.).sum())
    ok = valid==count
    reason = 'ok' if ok else 'not_visible' if len(observed)!=count else 'over_range'
    out.update(range_samples=count, range_valid=valid, range_visible=len(observed),
               range_strict_ok=int(np.all(strict<=1.)), range_strict_valid=int((strict<=1.).sum()),
               range_min_pixels=int(pixels.min()),
               range_min_m=float(observed.min()) if len(observed) else None,
               range_max_m=float(observed.max()) if len(observed) else None,
               range_ok=int(ok), range_reason=reason)


def auditRange(wp, kind, photos=()):
    """飞后复核板面可见性、距离以及已核过时序和散列的同帧检测。"""
    out = dict(range_ok=0,range_reason='no_evidence',range_samples=0,range_valid=0,
               range_strict_ok=0,range_strict_valid=0,range_min_pixels=0,range_visible=0,range_min_m=None,range_max_m=None)
    try:
        _audit(Path(wp),kind,out,photos)
    except (OSError, ImportError, ValueError, KeyError, TypeError, IndexError, AttributeError,
            OverflowError, RuntimeError, ET.ParseError) as exc:
        out['range_reason'] = str(exc) if isinstance(exc,ValueError) and str(exc).isidentifier() else type(exc).__name__
    return out
