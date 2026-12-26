"""27UC 单帧定位盲测。infer 进程不能打开真值，score 在输出封存后单独运行。"""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
from time import perf_counter
import cv2
import numpy as np
from navigation.rmuc2027_global import mirror, poseDistance


def classify(target,estimate):
    if estimate is None:
        return 'none',None,None,None
    observed=np.asarray(estimate,float)
    if observed.shape!=(6,) or not np.isfinite(observed).all():
        raise ValueError('invalid output')
    norm,angle=poseDistance(observed,target)
    xy=np.linalg.norm(observed[:2]-target[:2])
    alt,rot=poseDistance(observed,mirror(target))
    label='correct' if norm<=.20 and np.degrees(angle)<=5. else (
        'mirror' if alt<=.20 and np.degrees(rot)<=5. else 'other')
    return label,float(norm),float(xy),float(np.degrees(angle))


def infer(args):
    from simulation.worlds.rmuc2027_scene_vision import loadScene
    from simulation.airframes.rmuc2027_airframe175 import select
    from perception import rmuc2027_edge_fit as ef
    from navigation.rmuc2027_global import GlobalRetriever
    start=perf_counter()
    cv2.setNumThreads(1)
    frame=select('175g')
    ef.LEVER=frame.front
    mesh=loadScene(args.ray,None,args.scene)[0].static
    edges=ef.EdgeMap(args.segments,mesh)
    retriever=GlobalRetriever(args.index,edges,frame.sensors['range'],threads=2)
    print('init seconds',perf_counter()-start,flush=True)
    with args.observations.open() as source,args.out.open('x') as result:
        for j,r in enumerate(csv.DictReader(source)):
            if j%args.parts!=args.part:continue
            if set(r)!=set(('id','pitch','roll','distance')) or not r['id'].isdecimal():
                raise ValueError('unexpected observation')
            image=args.observations.parent/'rgb'/(r['id']+'.png')
            rgb=cv2.cvtColor(cv2.imread(str(image)),cv2.COLOR_BGR2RGB)
            obs=[float(r[k]) for k in ('pitch','roll','distance')]
            # 两次检索唯一差别在于是否使用固定线段材质的颜色。交错顺序减小缓存偏差。
            for color in [bool((j//args.parts)%2),not bool((j//args.parts)%2)]:
                retriever.color=color
                response=retriever.inspectFrame(rgb,*obs)
                record={'id':r['id'],'color':color,**response}
                print(json.dumps(record,allow_nan=False),file=result,flush=True)
    print('total seconds',perf_counter()-start)


def summarize(block):
    valid=[r for r in block if r['result']=='correct']
    chosen=[r for r in block if r['ok']]
    def stats(rows,key):
        a=[r[key] for r in rows]
        if not a:return None
        return dict(zip(['mean','median','p95','max'],np.r_[np.mean(a),np.percentile(a,[50,95,100])].round(6).tolist()))
    pools={}
    for row in block:pools.setdefault(row['pair'],[]).append(row['result'])
    counts=Counter(sum(v=='correct' for v in pair) for pair in pools.values())
    return dict(n=len(block),raw=Counter(r['raw'] for r in block),result=Counter(r['result'] for r in block),
                reasons=Counter(r['reason'] for r in block),correctPerPair=counts,ms=stats(block,'elapsedMs'),
                xyz=stats(valid,'xyz_m'),xy=stats(valid,'xy_m'),yawDeg=stats(valid,'yaw_deg'),
                acceptedXYZ=stats(chosen,'xyz_m'),acceptedYaw=stats(chosen,'yaw_deg'),
                strict10cm=sum(r['xy_m']<=.1 and r['yaw_deg']<=3 for r in chosen),
                wrongSide=sum(r['opposite'] for r in chosen))


def score(args):
    records=[]
    for path in args.inputs:
        print(path.name,hashlib.sha256(path.read_bytes()).hexdigest())
        records.extend(json.loads(s) for s in path.read_text().splitlines())
    with args.truth.open() as source:
        labels=list(csv.DictReader(source))
    truth={r['id']:r for r in labels}
    expected={(key,c) for key in truth for c in (True,False)}
    if (len(truth)!=len(labels) or len(records)!=len(expected) or
            {(r['id'],r['color']) for r in records}!=expected):
        raise ValueError('incomplete, duplicate or unmatched records')
    for row in records:
        label=truth[row['id']]
        target=np.array([float(label[k]) for k in ['x','y','z','yaw','pitch','roll']])
        status,d,xy,angle=classify(target,row['pose'])
        if row['ok'] and status=='none':raise ValueError('missing accepted pose')
        row.update(pair=label['pair'],band=label['band'],raw=status,result=status if row['ok'] else 'reject',
                   xyz_m=d,xy_m=xy,yaw_deg=angle,
                   opposite=bool(row['ok'] and row['pose'][0]*target[0]<0))
    allKeys=dict.fromkeys(k for row in records for k in row)
    with args.out.with_suffix('.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=allKeys)
        w.writeheader()
        w.writerows(sorted(records,key=lambda row:(row['color'],row['id'])))
    report={}
    for c,name in ((False,'geometry'),(True,'paint')):
        subset=[r for r in records if r['color']==c]
        report[name]=summarize(subset)
        print(name,report[name])
        report[name]['bands']={k:summarize([r for r in subset if r['band']==k])
                               for k in sorted({r['band'] for r in subset})}
    with args.out.with_suffix('.json').open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)


if __name__=='__main__':
    opts=argparse.ArgumentParser(description=__doc__)
    sub=opts.add_subparsers(dest='action',required=True)
    run=sub.add_parser('infer')
    for key in ['index','scene','segments','ray','out','observations']:
        run.add_argument('--'+key,type=Path,required=True)
    run.add_argument('--part',type=int,default=0)
    run.add_argument('--parts',type=int,default=1)
    grade=sub.add_parser('score')
    grade.add_argument('--out',type=Path,required=True)
    grade.add_argument('--truth',type=Path,required=True)
    grade.add_argument('inputs',type=Path,nargs='+')
    args=opts.parse_args()
    if args.action=='score':score(args)
    elif 0<=args.part<args.parts:infer(args)
    else:opts.error('invalid partition')
