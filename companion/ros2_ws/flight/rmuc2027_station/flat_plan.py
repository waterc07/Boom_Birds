"""空地任务。位置单位 m，角度从东向北为正，地面 z=0。"""
import math
from math import cos, sin, radians, degrees, atan2, hypot
import json
import secrets


def number(v,lo,hi):
    if type(v) not in (int,float) or not lo<=v<=hi:
        raise ValueError(f'数值须在 {lo} 至 {hi} 之间')
    return float(v)


def fields(d,keys,optional=()):
    if type(d)!=dict or not set(keys)<=d.keys() or d.keys()-set(keys)-set(optional):
        raise ValueError('请核对空地任务字段')


def point(d,kind):
    keys=['x','y']
    if kind=='wp':
        keys+=['h','speed','hold']
    else:
        keys+=['yaw']
        if kind!='start':
            keys+=['z']
    if kind=='target':
        keys+=['kind']
    fields(d,keys,['yaw'])
    limits=dict(x=(-13.8,13.8),y=(-7.3,7.3),yaw=(-360,360),h=(.2,4),z=(.2,4),
                speed=(.5,3),hold=(0,10))
    out={k:number(v,*limits[k]) for k,v in d.items() if k!='kind'}
    if kind=='target':
        if d['kind'] not in ('base','outpost'):
            raise ValueError('请选择基地或前哨站')
        out['kind']=d['kind']
    return out


def validate(d):
    fields(d,'terrain name team start target radar points'.split())
    if d['terrain']!='flat' or d['team'] not in ('blue','red'):
        raise ValueError('场地或阵营无效')
    if not isinstance(d['name'],str) or not 1<=len(d['name'].strip())<=80:
        raise ValueError('请输入 1 至 80 字的任务名')
    if type(d['points'])!=list or len(d['points'])>12 or (not d['points'] and d['target'] is None):
        raise ValueError('请添加航点或观测目标，最多 12 个航点')
    return dict(d,start=point(d['start'],'start'),points=[point(p,'wp') for p in d['points']],
                **{k:None if d[k] is None else point(d[k],k) for k in ('target','radar')})


def world(p,normal=0.,right=0.,up=0.):
    a=radians(p['yaw'])
    return (p['x']+normal*cos(a)-right*sin(a),p['y']+normal*sin(a)+right*cos(a),p.get('z',0.)+up)


def local(p,x,y):
    a=radians(p['yaw'])
    dx,dy=x-p['x'],y-p['y']
    return dx*cos(a)+dy*sin(a),dy*cos(a)-dx*sin(a)


def preview(d,returnAt=None,returnPose=None):
    plan=validate(d)
    start,target,radar=plan['start'],plan['target'],plan['radar']
    if returnAt is not None:
        returnAt=number(returnAt,0,3000)
    panels=[(p,w) for p,w in ((target,.071),(radar,1.56)) if p]
    for p,w in panels:
        for r in (-w,w):
            x,y,_=world(p,right=r)
            if abs(x)>14 or abs(y)>7.5:
                raise ValueError('板面超出空地范围，请移动或旋转')
    if radar and target:
        a,b=local(radar,target['x'],target['y'])
        if abs(a)<.2 and abs(b)<1.76:
            raise ValueError('目标与双板重叠')
    frames=[]
    path=[]
    seen=0
    def add(x,y,z,yaw,stage):
        nonlocal seen
        if abs(x)>13.801 or abs(y)>7.301:
            raise ValueError('观测位置越界，请调整目标朝向或位置')
        for p,w in panels:
            a,b=local(p,x,y)
            if abs(a)<.31 and abs(b)<w+.22:
                raise ValueError('航路过近或穿过板架，请加航点绕至正面')
        angle=radians(yaw)
        cx=x+.056*cos(angle)-.033*sin(angle)
        cy=y+.056*sin(angle)+.033*cos(angle)
        cz=z+.019
        def visible(p,width,height):
            if not p or local(p,cx,cy)[0]<=0:
                return False
            for r in (-width,width):
                u,v,h=world(p,right=r)
                f,l=local(dict(x=cx,y=cy,yaw=yaw),u,v)
                if not .05<f<15 or not 0<325.5-365.32*l/f<640 or abs(h-cz)+height>.645*f:
                    return False
                for other,w in panels:
                    if other is p:
                        continue
                    n,b=local(other,cx,cy)
                    m,e=local(other,u,v)
                    if n*m<0:
                        t=n/(n-m)
                        if abs(b+t*(e-b))<=w and abs(cz+t*(h-cz)-other['z'])<.16:
                            return False
            return True
        vis=visible(target,.071,.063)
        if stage=='observe' and vis and math.dist((cx,cy,cz),world(target))<=1:
            seen+=1
        frames.append(dict(t=len(frames)/10,x=round(x,5),y=round(y,5),z=round(z,5),
                           yaw=round(yaw,4),stage=stage,radar=visible(radar,1.56,.16),visible=vis))
    add(*world(start),start['yaw'],'takeoff')
    def leg(goal,speed,stage,yaw=None,hold=0):
        p=frames[-1]
        src=world(p)
        dx,dy=goal[0]-src[0],goal[1]-src[1]
        def turn(to):
            h=frames[-1]
            diff=(to-h['yaw']+180)%360-180
            n=math.ceil(abs(diff)/10)
            for i in range(1,n+1):
                add(*world(h),h['yaw']+diff*i/n,stage)
        if hypot(dx,dy)>.001:
            turn(degrees(atan2(dy,dx)))
        n=math.ceil(10*max(math.dist(src,goal)/speed,abs(goal[2]-src[2]))-1.e-8)
        for i in range(1,n+1):
            add(*(a+(b-a)*i/n for a,b in zip(src,goal)),frames[-1]['yaw'],stage)
        if yaw is not None:
            turn(yaw)
        for _ in range(round(hold*10)):
            add(*goal,frames[-1]['yaw'],stage)
    points=plan['points']
    h=points[0]['h'] if points else target['z']
    path.append((start['x'],start['y'],h))
    leg(path[0],1,'takeoff')
    for p in points:
        if returnAt is not None and frames[-1]['t']>=returnAt:
            break
        leg((p['x'],p['y'],p['h']),p['speed'],'out',p.get('yaw'),p['hold'])
        path.append(world(frames[-1]))
    if target and (returnAt is None or frames[-1]['t']<returnAt):
        leg(world(target,.85),1.2,'out',target['yaw']+180)
        leg(world(target,.85),1,'observe',hold=5.2)
        path.append(world(frames[-1]))
    if returnAt is not None and returnAt<frames[-1]['t']:
        del frames[int(returnAt*10)+1:]
        seen=sum(f['stage']=='observe' and f['visible'] for f in frames)
        path.pop()
        if not path:
            path.append(world(frames[-1]))
    else:
        path.pop()
    if returnPose is not None:
        add(*returnPose,"home")

    def clear(a,b):
        # 在板面坐标系裁剪整条线段，避免采样点恰好跨过支架角点。
        for panel,w in panels:
            u,v=local(panel,*a[:2])
            x,y=local(panel,*b[:2])
            lo,hi=0.,1.
            for startCoord,endCoord,bound in ((u,x,.31),(v,y,w+.22)):
                delta=endCoord-startCoord
                if abs(delta)<1.e-10:
                    if abs(startCoord)>=bound:
                        lo,hi=1.,0.
                        break
                else:
                    left,right=sorted(((-bound-startCoord)/delta,(bound-startCoord)/delta))
                    lo,hi=max(lo,left),min(hi,right)
            if lo<=hi:
                return False
        return True

    # path 由起飞点向外排列。每次选能直达且最靠近起点的已飞航点。
    while path:
        here=world(frames[-1])
        i=next((i for i,p in enumerate(path) if clear(here,p)),None)
        if i is None:
            raise ValueError('返航通道受阻，请调整板架或航点')
        leg(path[i],1.5,'home')
        path=path[:i]
    leg(world(start),.65,'land')
    add(*world(start),frames[-1]['yaw'],'complete')
    return dict(mission=plan,frames=frames,duration=frames[-1]['t'],observed_s=seen/10)


def generate(batch,request):
    fields(request,['mission'],['returnAt'])
    result=preview(request['mission'],request.get('returnAt'))
    if __package__:
        from .flat_world import buildWorld
    else:
        from flat_world import buildWorld
    key=secrets.token_hex(12)
    out=batch/'flat-runs'/key
    out.mkdir(parents=True)
    buildWorld(result['mission'],out)
    (out/'plan.json').write_text(json.dumps(request,ensure_ascii=False,indent=2))
    return dict(result,id=key)
