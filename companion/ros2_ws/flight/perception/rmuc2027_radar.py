"""前视单目七点检测。检出双板后输出原图像素，场地位姿只在后续校验中使用。"""
from dataclasses import dataclass
import json
import math

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception.rmuc2027_radar_board import DOTS, PANELS, SIZE
from perception import rmuc2027_edge_fit as camera


@dataclass(frozen=True)
class Observation:
    pixels: np.ndarray
    contrast: float
    span: float


# 两块牌各自的公制采样网格。圆心外留一圈过渡带，避免用边缘插值像素估计黑白电平。
_V,_U = np.mgrid[-.14:.141:.01,-.52:.521:.01]
_POINTS = np.column_stack([_U.ravel(),_V.ravel()])
_LOCAL = DOTS.copy()
_LOCAL[:,0] -= np.where(DOTS[:,0]<0.,PANELS[0],PANELS[1])
_D = np.linalg.norm(_POINTS[None,:,:]-_LOCAL[:,None,:],axis=2)
_CORE = _D<.045
_INK = _D<.118
_WHITE = np.stack([_D[:4].min(axis=0)>.122,_D[4:].min(axis=0)>.122])
_SECTIONS = (slice(0,4),slice(4,7))


def _patch(gray,left,right,up):
    centres = np.array([left[:2],right[:2]])
    delta = centres[1]-centres[0]
    widths = np.array([left[2],right[2]])
    heights = np.array([left[3],right[3]])
    offsets = (camera.CENTER-centres)/camera.FOCAL
    # 外接矩形给出板边法向上的高度。斜视时不能直接用作竖直方向的像素比例。
    vertical = offsets*up[0]-up[1:]
    perp = np.array([-delta[1],delta[0]])/np.linalg.norm(delta)
    scale = np.abs(vertical@perp)
    if scale.min()<.55:
        return None
    vertical *= (heights/(scale*SIZE[1]))[:,None]
    horizontal = .5*delta* np.sqrt(widths/widths[::-1])[:,None]
    maps = (centres[:,None,:]+_POINTS[:,0:1]*horizontal[:,None,:]+
            _POINTS[:,1:2]*vertical[:,None,:])
    sample = cv2.remap(gray,np.float32(maps),None,cv2.INTER_LINEAR)
    values = []
    contrast = 255.
    for i,section in enumerate(_SECTIONS):
        white = np.median(sample[i,_WHITE[i]])
        core = np.array([sample[i,mask].mean() for mask in _CORE[section]])
        diff = white-core
        if diff.min()<max(27.,.35*white) or diff.min()<.43*diff.max():
            return None
        contrast = min(contrast,float(diff.min()))
        mid = np.median(core)
        if np.mean(sample[i,_WHITE[i]]<(mid+white)*.5)>.09:
            return None
        black = np.clip((white-sample[i].astype(float))/max(1.,white-mid)-.18,0.,.82)
        weights = _INK[section]*black
        total = weights.sum(axis=1)
        if total.min()<75 or total.max()>295:
            return None
        coords = (weights@_POINTS)/total[:,None]
        if np.max(np.linalg.norm(coords-_LOCAL[section],axis=1))>.047:
            return None
        values.append(weights@maps[i]/total[:,None])
    points = np.vstack(values)
    return Observation(points,contrast,float(np.linalg.norm(points[-1]-points[0])))


def detect(gray,pitch,roll):
    """输入为去畸变的 640×480 灰度图。七个圆点和中间间隔都参与识别。"""
    if (gray.shape!=(480,640) or gray.dtype!=np.uint8 or not np.isfinite([pitch,roll]).all()
            or abs(roll)>.55 or abs(pitch)>.55):
        return None
    up = Rotation.from_euler('ZYX',[0.,pitch,roll]).as_matrix()[2]
    found = None
    for level in (112,70,175):
        contours = cv2.findContours(cv2.threshold(gray,level,255,cv2.THRESH_BINARY)[1],
                                    cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)[0]
        panels=[]
        for c in contours:
            x,y,w,h = cv2.boundingRect(c)
            if not (15<=w<=220 and 4<=h<=150 and x>0 and y>0 and x+w<640 and y+h<480):
                continue
            center,axes,_ = cv2.minAreaRect(c)
            width,height=max(axes)+1.,min(axes)+1.
            if 1.72<width/height<4.5 and height>=4.8:
                panels.append((*center,width,height))
        if not 2<=len(panels)<=75:
            continue
        panels.sort()
        for k,a in enumerate(panels):
            for b in panels[k+1:]:
                dx,dy=b[0]-a[0],b[1]-a[1]
                if dx>2.8*a[2]:
                    break
                if (dx<1.18*a[2] or abs(dy)>.8*dx
                        or not .57<a[2]/b[2]<1.75 or not .60<a[3]/b[3]<1.67
                        or not 1.5<math.hypot(dx,dy)/math.sqrt(a[2]*b[2])<2.12):
                    continue
                obs = _patch(gray,a,b,up)
                if obs is None:
                    continue
                if found is not None and np.max(np.abs(found.pixels-obs.pixels))>2.5:
                    return None
                if found is None or obs.contrast>found.contrast:
                    found=obs
    return found


def project(board,pose,lever):
    rot = Rotation.from_euler('ZYX',pose[3:]).as_matrix()
    eye = pose[:3]+rot@lever
    if (eye-board.center)@board.normal<=0.:
        return None
    body = (board.world()-eye)@rot
    if body[:,0].min()<.3:
        return None
    return camera.CENTER-.5-camera.FOCAL*body[:,1:]/body[:,:1]


def residual(board,obs,pose,lever):
    uv = project(board,pose,lever)
    if uv is None:
        return math.inf
    return float(np.sqrt(np.mean(np.sum((uv-obs.pixels)**2,axis=1))))


def position3d(board, obs, attitude, lever):
    """曝光姿态为场地系 yaw、pitch、roll。七条视线最小二乘求机体 XYZ，不输入位置。"""
    if (obs.span < 55. or obs.pixels.shape != (7,2) or not np.isfinite(obs.pixels).all()
            or not np.isfinite(attitude).all() or not np.isfinite(lever).all()):
        return None
    rot = Rotation.from_euler('ZYX', attitude).as_matrix()
    rays = np.column_stack([np.full(7,camera.FOCAL),camera.CENTER-.5-obs.pixels]) @ rot.T
    rays /= np.linalg.norm(rays, axis=1)[:,None]
    # 每个圆心到相机的向量在视线法平面上的投影应为零。
    planes = np.eye(3)-rays[:,:,None]*rays[:,None,:]
    normal = planes.sum(0)
    if np.linalg.eigvalsh(normal)[0] < .012:
        return None
    eye = np.linalg.solve(normal, np.einsum('ijk,ik->j', planes, board.world()))
    view = eye-board.center
    if view@board.normal < .58*np.linalg.norm(view):
        return None
    xyz = eye-rot@lever
    rms = residual(board,obs,np.r_[xyz,attitude],lever)
    return (xyz,rms) if rms < .95 else None


def position(board,obs,pose,lever):
    """保留水平定位接口。独立高度参考必须通过原重投影检查。"""
    solution = position3d(board,obs,pose[3:],lever)
    if solution is None:
        return None
    xyz,_ = solution
    rms = residual(board,obs,np.r_[xyz[:2],pose[2:]],lever)
    return (xyz[:2],rms) if rms < .95 else None


class RadarAid:
    def __init__(self,board,lever,log=None,*,simulation=False):
        if board.source!='surveyed' and not simulation:
            raise ValueError('installed board survey required')
        self.board = board
        self.lever = np.asarray(lever,float)
        self.log = log
        self.reset()

    def reset(self):
        self.previous = None
        self.last = -math.inf

    def fuse(self,t,capture,obs,nav,stage):
        stamp,pose,_,shift,_ = capture
        row = dict(t=t,stamp=stamp,stage=stage,detected=obs is not None)

        def finish(reason):
            if reason not in ('confirm','consistent','applied'):
                self.previous = None
            row['reason'] = reason
            if self.log is not None:
                self.log.write(json.dumps(row,allow_nan=False)+'\n')
            return reason

        if not 0.<=t-stamp<.14 or stamp<=self.last:
            return finish('stale')
        self.last = stamp
        if obs is None:
            return finish('absent')
        row['span'] = obs.span
        if (stage not in ('out','home','back_entry','attack') or not nav.locked
                or min(nav.lastFlow,nav.lastAlt)<t-.12 or t-nav.lastTag<.25):
            return finish('guard')
        prior = pose.copy()
        prior[:4] += nav.shift-shift
        solution = position3d(self.board,obs,prior[3:],self.lever)
        if solution is None:
            return finish('geometry')
        xyz,rms3d = solution
        row.update(xyz_m=xyz.tolist(),rms3d_px=rms3d,z_error_m=float(xyz[2]-prior[2]))
        xy = xyz[:2]
        rms = residual(self.board,obs,np.r_[xy,prior[2:]],self.lever)
        if not rms < .95:
            return finish('height')
        delta = xy-prior[:2]
        row.update(xy=xy.tolist(),prior=prior[:4].tolist(),rms=rms)
        if np.linalg.norm(delta)>.35:
            return finish('innovation')
        # 相邻帧比较地图修正量，扣除两次曝光之间已经应用的更新。
        previous = self.previous
        estimate = nav.shift[:2]+delta
        self.previous = stamp,estimate
        if (previous is None or stamp-previous[0]>.16
                or np.linalg.norm(estimate-previous[1])>.085):
            return finish('confirm')
        delta = .5*(estimate+previous[1])-nav.shift[:2]
        # 角宽推得的纵向距离对单像素误差更敏感。
        axis = xy-self.board.center[:2]
        axis /= np.linalg.norm(axis)
        # 远距时 0.15° 航向偏差就能产生数厘米侧向残差。小于分辨能力时不追逐噪声。
        # 地图刚完成配准时留两倍余量，避免用远距离单帧方位波动拉动近场解。
        margin = max(.015,.0026*np.linalg.norm(xy-self.board.center[:2]))
        if t-nav.lastFix<.2:
            margin *= 2.
        norm = np.linalg.norm(delta)
        if norm<=margin:
            return finish('consistent')
        correction = (.24*delta-.14*axis*(axis@delta))*(1.-margin/norm)
        if t-nav.lastFix<.2:
            correction *= .5
        correction *= min(1.,.020/max(1.e-9,np.linalg.norm(correction)))
        nav.applyDelta(np.r_[correction,0.,0.])
        row['delta'] = correction.tolist()
        return finish('applied')
