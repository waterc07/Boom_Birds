"""按静态 CAD 生成全场圆柱投影检索表。只有建库工具依赖场地射线库。"""
import argparse
import hashlib
from pathlib import Path
import numpy as np


def staticMap(path):
    with np.load(path, allow_pickle=False) as data:
        a,b = data['a'],data['b']
        labels = data['visual']
        # 从工程图层读取固定标线的颜色，不用机位、阵营或相机拍摄位置。
        color = np.select([np.isin(labels,[1,5]),np.isin(labels,[28,42,43]),labels==45],[1,2,3],default=0)
        return a,b,color


def buildTable(path, output, mesh, spacing=.34):
    from perception.rmuc2027_edge_fit import EdgeMap
    edges = EdgeMap(path,mesh)
    a,b,color = staticMap(path)
    if not .10 <= spacing <= .8:
        raise ValueError('grid spacing outside [0.1,0.8]')
    # 以光心的 XY 建格。测距只提供当前光心与落点的高差。
    x,y=np.mgrid[-int(14/spacing):int(14/spacing)+1,-int(7.5/spacing):int(7.5/spacing)+1]*spacing
    eye=np.c_[x.ravel(),y.ravel(),np.full(x.size,4.)]
    ray=np.broadcast_to([0.,0.,-1.],eye.shape)
    distance,_=mesh.trace(eye,ray)
    valid=(distance<5)&(distance>1.)
    grid=eye[valid].copy()
    grid[:,2]-=distance[valid]
    sub=np.arange(1,len(edges.world),6)
    p=edges.world[sub]
    d=edges.direction[sub]
    rows=[]
    offsets=[0]
    for first in range(0,len(grid),48):
        group=grid[first:first+48]
        centers=group.copy()
        centers[:,2]=np.maximum(1.85,centers[:,2]+.45)
        delta=p[None,:,:]-centers[:,None,:]
        size=np.linalg.norm(delta,axis=2)
        xy=np.linalg.norm(delta[:,:,:2],axis=2)
        i,j=np.nonzero((xy>.58)&(xy<17.))
        ray=delta[i,j]/size[i,j,None]
        dist,_=mesh.trace(centers[i],ray)
        ok=dist>=size[i,j]-.026
        i,j=i[ok],j[ok]
        length=xy[i,j]
        dx,dy=(delta[i,j,:2]/length[:,None]).T
        # 方位以 0.5° 计，正向朝左。保留斜率、切向和相对标高供在线投影。
        angle=np.rint(np.rad2deg(np.arctan2(dy,dx))*2).astype(int)%720
        rows.append(np.c_[angle,1/length,p[j,2]-group[i,2],dx*d[j,1]-dy*d[j,0],
                          dx*d[j,0]+dy*d[j,1],d[j,2],color[edges.ids[sub[j]]]].astype('f4'))
        offsets.extend((offsets[-1]+np.bincount(i,minlength=len(group)).cumsum()).tolist())
    with output.open('xb') as stream:
        np.savez(stream,grid=grid.astype('f4'), bearings=np.vstack(rows),offsets=np.int32(offsets),
                 colors=color.astype('i4'),version=1,spacing=spacing,
                 lineHash=hashlib.sha256(np.c_[a,b].tobytes()).hexdigest(),
                 sampleHash=hashlib.sha256(edges.world.tobytes()).hexdigest())
    print(f'{len(grid)} origins, {offsets[-1]} samples, {output.stat().st_size/1048576:.2f} MiB')


if __name__=='__main__':
    from simulation.worlds.rmuc2027_scene_vision import loadScene
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ['segments','scene','ray','out']:
        parser.add_argument('--'+name,required=True,type=Path)
    parser.add_argument('--spacing',type=float,default=.34)
    args=parser.parse_args()
    mesh=loadScene(args.ray,None,args.scene)[0].static
    buildTable(args.segments,args.out,mesh,args.spacing)
