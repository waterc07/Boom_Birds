"""27UC 仿真巡检，固定观察位下的局部外观比对。仅接收左目像素。"""
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np


def rotorContrast(image, side='red'):
    # 仿真前哨的灯条和立柱同色。保留板边灰阶，限制地面亮度的影响。
    gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    lit = cv2.subtract(image[:,:,2 if side=='red' else 0],gray)
    value = np.maximum(np.clip(gray,19,58),np.minimum(lit,150))
    return cv2.GaussianBlur(value,(5,5),1.2)


@lru_cache(maxsize=2)
def inspectionCards(side='red'):
    # 只在 27UC 近景视图启用这组参考图。整景样本与板周边的像素同时匹配。
    from .scene_review import _descriptor
    # inspection_cards 是蓝方近景，两个目录均来自对应阵营的仿真左目。
    name = {'red': 'red_cards', 'blue': 'inspection_cards'}[side]
    folder = Path(__file__).resolve().parents[1] / 'assets' / name
    cards = {}
    for kind in ('base','outpost'):
        scenes = [_descriptor(cv2.imread(str(p),0)) for p in sorted(folder.glob('scene_'+kind+'_*.png'))]
        patches = []
        for path in sorted(folder.glob(kind+'_*.png')):
            ref = cv2.imread(str(path))
            h,w = ref.shape[:2]
            small = cv2.resize(cv2.cvtColor(ref,cv2.COLOR_BGR2GRAY),(w//4,h//4),interpolation=cv2.INTER_AREA)
            if kind=='outpost':
                ref = rotorContrast(ref,side)
                small = cv2.resize(ref[21:-21,21:-21],None,fx=.375,fy=.375,interpolation=cv2.INTER_AREA)
            patches.append((ref,small))
        if scenes and patches:
            cards[kind] = np.stack(scenes),patches
    return cards


def inspectionView(bgr,gray,side='red'):
    from .scene_review import _descriptor
    query = _descriptor(cv2.resize(gray,(64,48),interpolation=cv2.INTER_AREA))
    best = None
    for kind,(scenes,patches) in inspectionCards(side).items():
        if np.max(scenes@query)<.75:
            continue
        if kind=='outpost':
            contrast = rotorContrast(bgr,side)
            thumb = cv2.resize(contrast,(240,180),interpolation=cv2.INTER_AREA)
            for ref,small in patches:
                _,corr,_,(u,v) = cv2.minMaxLoc(cv2.matchTemplate(thumb,small,cv2.TM_CCOEFF_NORMED))
                if corr<.60:
                    continue
                x,y = round(u/.375)+3,round(v/.375)+3
                face = ref[24:-24,24:-24]
                h,w = face.shape
                patch = contrast[y:y+h,x:x+w]
                if patch.shape!=face.shape or np.count_nonzero(patch>68)<30:
                    continue
                score = corr-.007*cv2.norm(patch,face,cv2.NORM_L1)/face.size
                if score>=.60 and (not best or score>best['score']):
                    best = dict(kind=kind,side=side,box=[x,y,w,h],score=round(score,5))
            continue
        thumb = cv2.resize(gray,(160,120),interpolation=cv2.INTER_AREA)
        for ref,small in patches:
            _,similarity,_,(u,v) = cv2.minMaxLoc(cv2.matchTemplate(thumb,small,cv2.TM_CCOEFF_NORMED))
            if similarity<.48:
                continue
            h,w = ref.shape[:2]
            x,y = max(0,4*u-7),max(0,4*v-7)
            window = bgr[y:4*v+h+7,x:4*u+w+7]
            if window.shape[0]<h or window.shape[1]<w:
                continue
            _,corr,_,(dx,dy) = cv2.minMaxLoc(cv2.matchTemplate(window,ref,cv2.TM_CCOEFF_NORMED))
            if corr<.48:
                continue
            patch = window[dy:dy+h,dx:dx+w]
            face = patch[24:-24,24:-24]
            delta = cv2.norm(face,ref[24:-24,24:-24],cv2.NORM_L1)/face.size
            score = .65*corr+.35*similarity-.005*delta
            if delta<22 and score>.53 and (not best or score>best['score']):
                best = dict(kind=kind,side=side,box=[x+dx+24,y+dy+24,w-48,h-48],score=round(score,5))
    if not best:
        return []
    # 同形的异色板不能只靠整景相似度放行。复核原分辨率板框周边的发光条。
    x,y,w,h = best['box']
    patch = bgr[max(0,y-4):y+h+4,max(0,x-4):x+w+4]
    blue,green,red = cv2.split(patch)
    lit = cv2.subtract(red,cv2.max(blue,green))
    other = cv2.subtract(blue,cv2.max(red,green))
    if side=='blue':
        lit,other = other,lit
    count = cv2.countNonZero(cv2.threshold(lit,55,255,cv2.THRESH_BINARY)[1])
    return [best] if count>=20 and count>np.count_nonzero(other>55) else []


def detect(bgr,side='red'):
    if side not in ('blue','red') or bgr.shape!=(480,640,3) or bgr.dtype!=np.uint8:
        return []
    gray = cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
    return inspectionView(bgr,gray,side)
