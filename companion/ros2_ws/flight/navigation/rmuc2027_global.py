"""无世界位姿输入的 27UC 单帧几何检索。输出是候选，接管前须独立复核。"""
import ctypes as ct
import hashlib
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from perception import rmuc2027_edge_fit as ef

W,H = 640,480
N = 8


def distanceMap(mask):
    return cv2.distanceTransform((~mask).astype('u1'),cv2.DIST_L2,3)


def geometryImage(rgb):
    gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    img=cv2.GaussianBlur(gray,(3,3),.65)
    canny=cv2.Canny(img,14,34,L2gradient=True)
    y,x=np.nonzero(canny)
    if len(x)<180:
        return None
    gx,gy=[cv2.Sobel(img,cv2.CV_32F,i,1-i)[y,x] for i in (1,0)]
    angle=np.arctan2(-gx,gy)
    ds=np.empty((N+3,H,W),np.float32)
    mask=np.zeros_like(gray,bool)
    for k in range(N):
        mask[y,x]=np.abs(np.cos(angle-k*np.pi/N))>.92
        ds[k]=distanceMap(mask)
    r,g,b=cv2.split(rgb.astype('i2'))
    ds[N]=distanceMap((b-r>28)&(b-g>12))
    ds[N+1]=distanceMap((r-b>28)&(r-g>12))
    ds[N+2]=distanceMap((r>158)&(g>158)&(b>158)&(abs(r-b)<18))
    return gray,ds


def cylinder(tilt,ds):
    # 圆柱图的横轴为以机头为零的水平角，纵轴为高度差/水平距离。
    # 每个 3° 航向桶保存 6 种余角，数组最内层遍历所有有效航向。
    angles=np.deg2rad((np.arange(6)[:,None]*.5-3*(np.arange(40)-20)).reshape(-1))
    c,s=np.cos(angles),np.sin(angles)
    h=(np.arange(400)[:,None]-200)/144.
    forward,left,up=[a*c+b*s+d*h for a,b,d in tilt.T]
    forward=np.where(abs(forward)<1.e-6,1.e-6,forward)
    u=ef.CENTER[0]-ef.FOCAL*left/forward
    v=ef.CENTER[1]-ef.FOCAL*up/forward
    valid=(h<.05)&(u>4)&(u<W-4)&(v>4)&(v<H-4)&(forward>.1)
    yy,xx=np.nonzero(valid)
    px,py=u[valid].astype(int),v[valid].astype(int)
    f=forward[valid]
    def tangent(row):
        df,dl,du=row
        return f*dl-left[valid]*df,f*du-up[valid]*df
    a,b=tangent([-s[xx]*r[0]+c[xx]*r[1] for r in tilt.T])
    d,e=tangent(tilt[2])
    table=np.zeros((11,400,240),'f4')
    table[6]=valid
    # 对整块都充满杂乱边缘的区域降权。
    clutter=np.mean(np.exp(-.5*(ds[:N,py,px]/7.5)**2),axis=0)
    for k in range(6):
        l,t=np.cos(k*np.pi/6),np.sin(k*np.pi/6)
        j=np.rint(np.arctan2(l*b+t*e,l*a+t*d)*(N/np.pi)).astype(int)%N
        z=ds[j,py,px]
        table[k,yy,xx]=np.exp(-.5*(z/7.5)**2)-.47*np.exp(-.5*(z/24.)**2)-.43*clutter-.02
    blue,red,white=[np.exp(-.5*(a[py,px]/10.)**2) for a in ds[N:]]
    table[8,yy,xx]=blue-red
    table[9,yy,xx]=red-blue
    table[10,yy,xx]=white
    table[8:11,yy,xx]-=.18
    return table


def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi


def mirror(pose):
    alt=pose.copy()
    alt[:2]*=-1
    alt[3]=wrap(alt[3]+np.pi)
    return alt


def poseDistance(a,b):
    return np.linalg.norm(a[:3]-b[:3]),abs(wrap(a[3]-b[3]))


class GlobalRetriever:
    def __init__(self,indexPath,edges,rangeOffset,*,color=True,threads=2,radar=None,refineTilt=False):
        self.refineTilt = refineTilt
        path=Path(indexPath)
        self.edges=edges
        self.radar=radar
        self.color=color
        self.threads=max(1,min(int(threads),6))
        self.lever=np.array(ef.LEVER,dtype=float)
        self.offset=np.asarray(rangeOffset,float).copy()
        if self.offset.shape!=(3,) or not np.isfinite(self.offset).all():
            raise ValueError('bad range offset')
        with np.load(path,allow_pickle=False) as z:
            if z['version']!=1 or z['sampleHash']!=hashlib.sha256(edges.world.tobytes()).hexdigest():
                raise ValueError('index does not match line map')
            self.grid=np.ascontiguousarray(z['grid'],dtype='f4')
            self.bearings=np.ascontiguousarray(z['bearings'],dtype='f4')
            self.offsets=np.ascontiguousarray(z['offsets'],dtype='i4')
            self.colors=z['colors'][edges.ids]
            self.spacing=float(z['spacing'])
        if (self.grid.shape[1:]!=(3,) or self.bearings.shape[1:]!=(7,) or self.offsets.shape!=(len(self.grid)+1,)
            or self.offsets[0]!=0 or self.offsets[-1]!=len(self.bearings) or np.any(np.diff(self.offsets)<0)
            or not np.isfinite(self.bearings).all() or not np.isfinite(self.grid).all()
            or np.min(self.bearings[:,0])<0 or np.max(self.bearings[:,0])>=720
            or not np.isin(self.bearings[:,6],[0.,1.,2.,3.]).all() or not np.isin(self.colors,[0,1,2,3]).all()):
            raise ValueError('invalid projection table')
        self.lib=ct.CDLL(str(path.with_name('global.so').resolve()))
        ptr=ct.c_void_p
        self.lib.searchField.argtypes=(ct.c_int,ptr,ptr,ct.c_float,ptr,ptr,ct.c_int)
        self.lib.alignField.argtypes=(ct.c_int,ptr,ct.c_int,ptr,ptr,ptr)
        self.lib.searchField.restype=self.lib.alignField.restype=None

    def coarse(self,tilt,ds,distance):
        table=cylinder(tilt,ds)
        height=float(tilt[2]@(ef.LEVER-self.offset+[0.,0.,distance]))
        raw=np.empty((len(self.grid),120,2),'f4')
        self.lib.searchField(len(self.grid),self.offsets.ctypes.data,self.bearings.ctypes.data,
                             height,table.ctypes.data,raw.ctypes.data,self.threads)
        return raw,height

    def seeds(self,raw,height,pitch,roll,limit=24):
        score=raw[:,:,0]+(1.25*raw[:,:,1] if self.color else 0.)
        flat=score.ravel()
        indices=np.argpartition(-flat,min(2500,len(flat)-1))[:2500]
        indices=indices[np.argsort(-flat[indices])]
        grid,k=np.divmod(indices,120)
        yaw=wrap(np.deg2rad((k-20)*3.))
        xyz=self.grid[grid].astype(float)
        xyz[:,2]+=height
        angles=np.c_[yaw,np.full((len(grid),2),[pitch,roll])]
        xyz-=Rotation.from_euler('ZYX',angles).apply(ef.LEVER)
        skip=xyz[:,2]>3.7
        selected=[]
        for i in range(len(indices)):
            if skip[i]:
                continue
            selected.append(np.r_[xyz[i],angles[i]])
            if len(selected)==limit:break
            skip|=((np.sum((xyz-xyz[i])**2,axis=1)+np.square(5*wrap(yaw-yaw[i])))<.56**2)
        return selected

    def features(self,pose,cap):
        edges=self.edges
        ix=edges.visible(pose)
        if len(ix)<65:return
        uv,n,_,_,_=ef.project(edges.world[ix],edges.direction[ix],pose)
        cells=(uv[:,0]//7+92*(uv[:,1]//7)).astype(int)
        pick=np.unique(cells,return_index=True)[1]
        if len(pick)>cap:
            pick=pick[np.linspace(0,len(pick)-1,cap).astype(int)]
        if len(pick)<50:return
        ix,n=ix[pick],n[pick]
        ori=np.rint(np.arctan2(n[:,0],-n[:,1])*(N/np.pi)).astype(int)%N
        ch=self.colors[ix] if self.color else np.zeros(len(ix),int)
        rgb=np.where(ch>0,N-1+ch,0)
        return np.ascontiguousarray(np.c_[edges.world[ix],ori*(H*W),rgb*(H*W)],'f4')

    def evaluate(self,features,poses,field):
        mats=Rotation.from_euler('ZYX',poses[:,3:]).as_matrix()
        batch=np.ascontiguousarray(np.c_[mats.transpose(0,2,1).reshape(-1,9),
                                        poses[:,:3]+mats@ef.LEVER],'f4')
        out=np.empty((len(batch),2),'f4')
        self.lib.alignField(len(batch),features.ctypes.data,len(features),
                            field.ctypes.data,batch.ctypes.data,out.ctypes.data)
        return out[:,0]+out[:,1]

    def quality(self,pose,maps):
        features=self.features(pose,1600)
        if features is None:return (0.,0.,0.,0)
        score=float(self.evaluate(features,pose[None,:],maps)[0])
        uv=ef.project(features[:,:3],np.zeros((len(features),3)),pose)[0]
        x,y=uv.astype(int).T
        ch=features[:,4].astype(int)//(H*W)
        use=(ch==N)|(ch==N+1)
        a=maps[ch[use],y[use],x[use]]
        b=maps[(2*N+1)-ch[use],y[use],x[use]]
        return score,float(a.sum()-b.sum())/max(24,len(a)),float((a>.2).sum()),len(a)

    def refine(self,seeds,ds):
        prepared=[(seed,self.features(seed,450)) for seed in seeds]
        pool=[(seed,points) for seed,points in prepared if points is not None]
        if not pool:return []
        # 水平位置、世界高程、航向逐层细化，横滚与俯仰取 IMU。
        offsets=np.indices((3,3,3,3)).reshape(4,-1).T-1
        for i,(scale,keep) in enumerate(((6.,9),(3.5,6),(2.,4),(1.3,4))):
            field=np.exp(-.5*(ds/scale)**2)
            field[N:]*=.50 if self.color else 0.
            ranking=[]
            for seed,points in pool:
                poses=np.tile(seed,(len(offsets),1))
                poses[:,:4]+=offsets*np.array([self.spacing*.35,self.spacing*.35,.045,.018])/(2**i)
                s=self.evaluate(points,poses,field)
                j=s.argmax()
                ranking.append((float(s[j]),poses[j],points))
            ranking.sort(key=lambda r:-r[0])
            pool=[(v,p) for _,v,p in ranking[:keep]]
        # 对同一峰只做一次最近邻精配准。不同地点及镜像仍独立比较。
        unique=[]
        for candidate,_ in pool:
            if not any(dx<.07 and dyaw<.012 for dx,dyaw in
                       (poseDistance(candidate,q) for q in unique)):
                unique.append(candidate)
        return unique

    def rangeDelta(self,pose,distance):
        rot=Rotation.from_euler('ZYX',pose[3:]).as_matrix()
        origin=pose[:3]+rot@self.offset
        measured,_=self.edges.mesh.trace(origin[None,:],-rot[None,:,2])
        return float((distance-measured[0])*rot[2,2])

    def locate(self,rgb,pitch,roll,distance):
        """单帧调用。不返回未通过门限的候选坐标。"""
        result=self.inspectFrame(rgb,pitch,roll,distance)
        if not result['ok']:
            result['pose']=None
        return result

    def inspectFrame(self,rgb,pitch,roll,distance):
        """离线审计可保留拒绝前的第一名，用于统计镜像误认。"""
        if not np.array_equal(ef.LEVER,self.lever):
            raise RuntimeError('front camera extrinsics changed after loading global index')
        start=time.perf_counter()
        radarInfo={}
        def reply(reason,pose=None,**info):
            return dict(ok=reason=='ok',reason=reason,pose=None if pose is None else pose.tolist(),
                        elapsedMs=1000*(time.perf_counter()-start),**radarInfo,**info)
        if (not isinstance(rgb,np.ndarray) or rgb.shape!=(H,W,3) or rgb.dtype!=np.uint8 or
                not np.isfinite([pitch,roll,distance]).all() or not .04<distance<5.98 or
                abs(roll)>.50 or abs(pitch)>.50):
            return reply('input')
        prepared=geometryImage(rgb)
        if prepared is None:return reply('contrast')
        gray,ds=prepared
        obs=None
        if getattr(self,'radar',None) is not None:
            from perception.rmuc2027_radar import detect,residual
            obs=detect(gray,pitch,roll)
            if obs is not None and obs.span<55.:
                obs=None
            radarInfo['radarDetected']=obs is not None
        raw,height=self.coarse(Rotation.from_euler('ZYX',[0.,pitch,roll]).as_matrix(),ds,distance)
        seeds=self.seeds(raw,height,pitch,roll,12)
        shortlist=self.refine(seeds,ds)
        maps=np.exp(-.5*(ds/1.9)**2)
        maps[N:]*=.50 if self.color else 0.
        candidates=[]
        frame=self.edges.forImage(gray)
        for seed in shortlist:
            fix=frame.register(gray,seed,wide=True)
            if fix.update is None:continue
            pose=seed.copy()
            pose[:4]+=fix.update
            # 粗网格中心不是可信先验。大修正要在新中心重投影后通过常规配准。
            if fix.reason=='innovation':
                fix=frame.register(gray,pose)
                if not fix.ok:continue
                pose[:4]+=fix.update
            score,chroma,hits,colored=self.quality(pose,maps)
            candidates.append((score,pose,fix,chroma,hits,colored))
        if not candidates:return reply('no_alignment')
        if obs is not None:
            limit=max(3.,min(6.,obs.span*.024))
            count=len(candidates)
            candidates=[row for row in candidates if residual(self.radar,obs,row[1],self.lever)<=limit]
            radarInfo['radarDiscarded']=count-len(candidates)
            if not candidates:return reply('radar_conflict')
        candidates.sort(key=lambda r:-r[0])
        score,pose,fix,chroma,hits,colored=candidates[0]
        # 仅对已相符的高度用同一束实测斜距作末次校正。跨台阶的回波不强行贴地。
        dz=self.rangeDelta(pose,distance)
        if .008<abs(dz)<.11 and score>.62:
            trial=pose.copy()
            trial[2]+=dz
            aligned=frame.register(gray,trial,wide=True,rangeAided=True)
            if aligned.ok:
                trial[:4]+=aligned.update
                # 测距约束的配准同时拟合倾角。复投影与量程复核必须使用同一个相机姿态。
                if self.refineTilt:
                    trial[4:] = aligned.tilt
                quality=self.quality(trial,maps)
                if quality[0]>score-.012 and abs(self.rangeDelta(trial,distance))<abs(dz):
                    pose,fix=trial,aligned
                    score,chroma,hits,colored=quality
        rival=self.quality(mirror(pose),maps)[0]
        if obs is not None:
            error=residual(self.radar,obs,pose,self.lever)
            if not error<=limit:return reply('radar_conflict')
            radarInfo['radarRms']=error
            # 只排除与实测七点明显矛盾的对称解。保留颜色、量程和场地配准门限。
            if residual(self.radar,obs,mirror(pose),self.lever)>2*limit:
                rival=0.
        for s,other,*_ in candidates[1:]:
            dist,angle=poseDistance(other,pose)
            if dist>.22 or angle>.08:rival=max(rival,s)
        err=abs(self.rangeDelta(pose,distance))
        info=dict(score=score,rival=rival,chroma=chroma,colorHits=int(hits),colors=colored,
                  support=fix.count,lines=fix.lines,markings=fix.markings,structure=fix.structure,
                  residual=float(fix.residual),sigma=float(fix.sigma),heightError=float(err) if np.isfinite(err) else None)
        reason='ok'
        if (not fix.ok or score<(.79 if self.color else .66) or fix.count<85 or fix.lines<10
                or fix.residual>.95 or fix.sigma>.06):
            reason='weak'
        elif not err<.060:reason='range'
        elif score-rival<(.026 if self.color and hits>=30 and chroma>.35 else .04):reason='ambiguous'
        elif self.color and (hits<16 or chroma<.24):reason='color'
        return reply(reason,pose,**info)
