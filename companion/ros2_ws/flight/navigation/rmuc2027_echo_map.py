"""CAD 截面与动态回波栅格。"""
import math
import cv2
import numpy as np
from scipy.spatial import cKDTree
from navigation.rmuc2027_recovery import limit


def crossSection(arena, height):
    """仅投影穿过机身高度带的场地三角面，栅格间距 4 cm。"""
    sections = []
    for triangles in (arena.small, arena.large):
        z = triangles[:,:,2]
        section = triangles[(z.min(1) <= height+.14) & (z.max(1) >= height-.14)]
        if len(section):
            sections.append(np.rint(section[:,:,:2]/.04).astype(np.int32))
    if not sections:
        return np.empty((0,2))
    grid = np.concatenate(sections)
    origin = grid.min(axis=(0,1))
    grid -= origin
    image = np.zeros(tuple(grid.max(axis=(0,1))[::-1]+1), np.uint8)
    for tri in grid:
        cv2.fillConvexPoly(image,tri,1)
    pixels = np.column_stack(np.nonzero(image))[:,::-1]
    return (pixels+origin)*.04


def energySweep(height):
    """两侧灯靶扫掠区。用场地安装尺寸，不读取关节相位或实际转速。"""
    # rmuc2027_field.addContacts 的双盘半径 0.70 + 0.20 m，厚 66 mm。
    dz = max(0.,abs(height-2.599)-.14)
    if dz > .90:
        return np.empty((0,2))
    width = math.sqrt(.90**2-dz**2)
    xy = np.array([(r,z) for r in np.linspace(-width,width,math.ceil(2*width/.04)+1)
                   for z in (-.332,-.299,-.266,.266,.299,.332)])
    return xy@np.array([[1.,1.],[1.,-1.]])/math.sqrt(2.)


def nearestPoint(points, a, b):
    d = b-a
    scale = np.clip((points-a)@d/max(1.e-8,d@d), 0., 1.)
    return np.linalg.norm(points-(a+scale[:,None]*d), axis=1)


class EchoMap:
    """回波聚类，有限时长的轨迹外推。遮挡时保留最后一次观测，不把空读数当净空。"""

    def __init__(self, surface, *, resolution=32):
        self.cad = cKDTree(surface)
        self.tracks = []
        self.nextId = 0
        self.sparse = resolution == 16

    def update(self, t, pos, cloud, boundary=None):
        self.tracks = [x for x in self.tracks if t-x['t'] < (1.6 if x['confirmed'] else .13)]
        if not len(cloud):
            return
        keep = self.cad.query(cloud)[0] > .075
        hits = cloud[keep]
        if not len(hits):
            return
        # 同一 7 cm 栅格的多行回波只投一票。
        hits,ids = np.unique(np.rint(hits/.07).astype(int), axis=0,return_inverse=True)
        hits = hits*.07
        clipped = np.zeros(len(hits),bool)
        if boundary is not None:
            clipped[ids.reshape(-1)[boundary[keep]]] = True
        # 只平移栅格原点，不截断长量程回波。预留一圈给形态膨胀。
        pixels = np.rint((hits-pos)/.07).astype(int)
        pixels -= pixels.min(axis=0)-1
        mask = np.zeros(tuple(pixels.max(axis=0)[::-1]+2), np.uint8)
        mask[pixels[:,1],pixels[:,0]]=1
        count, labels = cv2.connectedComponents(cv2.dilate(mask, np.ones((3,3),np.uint8)))
        groups = labels[pixels[:,1],pixels[:,0]]
        used = set()
        for group in range(1,count):
            sample = hits[groups == group]
            if len(sample) < 2 and not self.sparse:
                continue
            hit = .5*(sample.min(0)+sample.max(0))
            center = hit.copy()
            direction = center-pos
            center += .12*direction/max(.01,np.linalg.norm(direction))
            candidates = [(np.linalg.norm(c['center']-center),i) for i,c in enumerate(self.tracks)
                          if i not in used and (c['confirmed'] or np.linalg.norm(c['center']-center)<=.21)]
            distance, k = min(candidates, default=(math.inf,0))
            if distance > .40:
                k = len(self.tracks)
                self.nextId += 1
                self.tracks.append(dict(center=center, vel=np.zeros(2), t=t, samples=[], history=[],
                                        n=0, id=self.nextId, confirmed=not self.sparse))
            c = self.tracks[k]
            used.add(k)
            dt = t-c['t']
            # 16×16 远处箱面常只有一列。130 ms 内至少两次独立采样才送入 EGO。
            # 近障制动仍直接使用单帧原始航道回波。
            c.update(hit=hit, clipped=bool(clipped[groups==group].any()), cells=len(sample))
            if dt > 0:
                c['confirmed'] = True
            if c['clipped'] and c['n']>0:
                # 目标横向出画，保留实际回波，截断的箱面不再参与中心估速。
                c['center'] = c['center']+dt*c['vel']
                c.update(t=t, samples=[(stamp,p) for stamp,p in c['samples'] if t-stamp<.35]+[(t,sample)])
                continue
            history = [(stamp,xy) for stamp,xy in c['history'] if t-stamp<.70]
            # 限制 30 Hz 两两差分的计算量。关联与占据仍逐帧更新。
            if not self.sparse or not history or t-history[-1][0]>=.05:
                history.append((t,center))
            c['history'] = history
            if dt > 0:
                # 视野边缘只剩部分箱面。短基线帧间差分会把可见面缩小当作横向加速。
                slopes = ([(q-p)/(b-a) for a,p in history for b,q in history if b-a>=.25]
                          if history[-1][0]==t else [])
                if slopes:
                    measured = np.median(np.stack(slopes),axis=0)
                    c['vel'] = limit(.65*c['vel']+.35*measured,.60)
                residual = center-c['center']-dt*c['vel']
                c['center'] = c['center']+dt*c['vel']+.35*limit(residual,.09)
            c.update(t=t, n=c['n']+1)
            c['samples'] = [(stamp,p) for stamp,p in c['samples'] if t-stamp<.35]+[(t,sample)]

    def predict(self, t, *, observedAfter=-math.inf):
        groups = []
        for c in self.tracks:
            if c['t'] <= observedAfter:
                continue
            if not c['confirmed'] or (c['n'] < 2 and t-c['t']>.15):
                continue
            # 补足单面回波背后的未观测区，保留所有最近回波和外推范围。
            p = np.vstack([p for _,p in c['samples']])
            lo = np.minimum(p.min(0), c['center']-.18)
            hi = np.maximum(p.max(0), c['center']+.18)
            v = c['vel'] if c['n'] >= 3 else np.zeros(2)
            motion = v*min(.9,t-c['t']+.8)
            lo += np.minimum(0., motion)-.045
            hi += np.maximum(0., motion)+.045
            grid = np.mgrid[lo[0]:hi[0]+.045:.065,lo[1]:hi[1]+.045:.065]
            groups.append(grid.reshape(2,-1).T)
        return np.vstack(groups) if groups else np.empty((0,2))
