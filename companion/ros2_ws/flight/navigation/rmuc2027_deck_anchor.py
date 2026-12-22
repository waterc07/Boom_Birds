"""前视四机位平面定位。只看四个白色板面及板边，地胶不参与匹配。"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from perception import rmuc2027_edge_fit as camera
from perception import rmuc2027_plates as plates


_STEP = .005
_RADIUS = 84
_HALF = 50
_SIZE = 2*(_RADIUS+_HALF)+1
_BASIS = plates.BASIS[:2,:2]


def _template():
    y,x = np.mgrid[-_HALF:_HALF+1,-_HALF:_HALF+1]*_STEP
    masks = []
    for px,py in plates.OFFSETS:
        masks.append((np.abs(x-px)<plates.SIZE[0]/2-.008)&(np.abs(y-py)<plates.SIZE[1]/2-.008))
    rim = ((np.abs(x)>plates.HALF[0]+.012)|(np.abs(y)>plates.HALF[1]+.012))
    rim &= (np.abs(x)<plates.HALF[0]+.045)&(np.abs(y)<plates.HALF[1]+.045)
    gaps = ((np.abs(x)<.005)|(np.abs(y)<.005))&(np.abs(x)<.18)&(np.abs(y)<.16)
    # 四个面都应有支持，面间空隙和板外窄条提供负证据。
    body = np.any(masks,axis=0)
    kernel = body/body.sum()-rim/rim.sum()-.14*gaps/gaps.sum()
    return np.float32(kernel),masks,rim,gaps


_KERNEL,_MASKS,_RIM,_GAPS = _template()


def estimateDeck(gray, prior):
    """返回机体 ENU 水平修正量和图像匹配质量，未确认时返回 None。"""
    prior = np.asarray(prior,dtype=float)
    if (not isinstance(gray,np.ndarray) or gray.shape!=(480,640) or gray.dtype!=np.uint8
            or prior.shape!=(6,) or not np.isfinite(prior).all()):
        return None
    rot = Rotation.from_euler('ZYX',prior[3:]).as_matrix()
    body = (plates.ORIGIN-prior[:3])@rot-camera.LEVER
    h = prior[2]+rot[2]@camera.LEVER-plates.ORIGIN[2]
    if body[0]<.48 or body[0]>2.85 or not .20<h<1.4:
        return None
    uv = camera.CENTER-camera.FOCAL*body[1:]/body[0]
    if np.any(uv< -40.) or np.any(uv>[680.,520.]):
        return None
    # 以先验将左目反投影到已知板面，板心偏差与位置误差等大反向。
    step = rot.T@plates.BASIS[:,:2]*_STEP
    origin = body-(_RADIUS+_HALF)*step.sum(axis=1)
    projection = np.column_stack((step,origin))
    mapping = np.vstack(((camera.CENTER[:,None]-.5)*projection[0]-camera.FOCAL*projection[1:], projection[0]))
    binary = cv2.threshold(gray,205,255,cv2.THRESH_BINARY)[1]
    patch = cv2.warpPerspective(binary,mapping,(_SIZE,_SIZE),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP)
    patch = np.float32(patch)/255.
    scores = cv2.matchTemplate(patch,_KERNEL,cv2.TM_CCORR)
    _,score,_,(x,y) = cv2.minMaxLoc(scores)
    if score<.53:
        return None
    crop = patch[y:y+2*_HALF+1,x:x+2*_HALF+1]
    fill = np.array([np.mean(crop[mask]) for mask in _MASKS])
    surround = np.mean(crop[_RIM])
    delta = _BASIS@np.array([_RADIUS-x,_RADIUS-y])*_STEP
    if fill.min()<.50 or surround>.15 or np.linalg.norm(delta)>.385:
        return None
    if np.mean(crop[_GAPS])>min(.50,fill.mean()-.24):
        return None
    # 已知两边的长度可独立校验板面尺度，减小升降和倾角偏差造成的纵深误差。
    sizes = []
    for plane,half in zip((crop,crop.T),plates.HALF):
        profile = plane[27:74].mean(axis=0)
        occupied = np.flatnonzero(profile>.45)
        if not occupied.size:
            return None
        sizes.append((occupied[-1]-occupied[0]+1)*_STEP/(2*half))
    scale = float(np.mean(sizes))
    if not .89<scale<1.09 or abs(sizes[0]-sizes[1])>.060:
        return None
    eye = prior[:3]+rot@camera.LEVER
    axis = plates.ORIGIN[:2]-eye[:2]-delta
    if scale<.99 or scale>1.015:
        bias = axis*(1.-1./scale)
        delta += bias*min(.75,.080/max(.001,np.linalg.norm(bias)))
    if np.linalg.norm(delta)>.38:
        return None
    return delta, float(np.clip(score,0.,1.))
