"""27UC 仿真用 A12 四机位。板内 X 向右、Y 向机头，世界系 ENU，长度单位 m。"""
from functools import lru_cache
import json
from pathlib import Path

import numpy as np


BLUE_ORIGIN = np.array([1.03237595, 1.03237595, 1.812])
# 右、前、上三个单位轴。以原跨格板中心为阵列中心。
BLUE_BASIS = np.array([[1., -1., 0.], [1., 1., 0.], [0., 0., np.sqrt(2.)]]) / np.sqrt(2.)
BLUE_ORIGIN.flags.writeable = BLUE_BASIS.flags.writeable = False
ORIGIN = BLUE_ORIGIN.copy()
BASIS = BLUE_BASIS.copy()
TEAM = 'blue'
OFFSETS = np.array([[-.1, .09], [-.1, -.09], [.1, .09], [.1, -.09]])
SIZE = np.array([.188, .166])
DEPTH = .012
CORNER = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
TAGS = {tag["id"]: tag for tag in json.loads((Path(__file__).resolve().parents[1]/"assets/rmuc2027_plates.json").read_text())}


def _sign(team):
    if team not in ('blue','red'):
        raise ValueError('expected blue or red team')
    return -1 if team == 'red' else 1


def layout(team=None):
    """依次返回 P01 至 P04 的编号、板顶中心 ENU 和机头偏航角 (rad)。"""
    sign = _sign(TEAM if team is None else team)
    scale = np.array([sign,sign,1.])
    return [(i, scale*(BLUE_ORIGIN + BLUE_BASIS[:, :2] @ xy),
             np.deg2rad(135. if (i%2==1)==(sign==1) else -45.))
            for i, xy in enumerate(OFFSETS, 1)]


def _worldPoses(team):
    decks = layout(team)
    for station, xyz, yaw in decks:
        name = 'aircraft_landing_deck'+(f'_P{station:02}' if station != 1 else '')
        yield name, np.r_[xyz-[0.,0.,DEPTH*.5],0.,0.,yaw-np.pi/2]
    _, xyz, yaw = decks[0]
    yield 'aircraft_175g', np.r_[xyz,0.,0.,yaw]


def checkTeam(world, team):
    """复核最终场景的机位朝向及出生位置。飞机离板高度由机体脚形单独校验。"""
    for name, target in _worldPoses(team):
        nodes = world.findall(f"model[@name='{name}']/pose")
        if len(nodes)!=1 or nodes[0].get('relative_to') or nodes[0].get('degrees') in ('true','1'):
            raise ValueError(f'invalid pose for {name}')
        pose = np.array((nodes[0].text or '').split(),float)
        if pose.shape!=(6,) or not np.isfinite(pose).all():
            raise ValueError(f'invalid pose for {name}')
        if name=='aircraft_175g':
            target[2] = pose[2]
        if not np.allclose(pose,target,rtol=0.,atol=1.e-6):
            raise ValueError(f'{team} pose mismatch for {name}')


def orientWorld(world):
    """在场地升级后旋转蓝方模板中的四块板和机体，保留两队机关、地面与相机外参。"""
    if TEAM=='blue':
        return
    checkTeam(world,'blue')
    for name, target in _worldPoses(TEAM):
        node = world.find(f"model[@name='{name}']/pose")
        if name=='aircraft_175g':
            target[2] = float(node.text.split()[2])
        node.text = ' '.join(map(str,target))


def boardIds(station):
    if station not in (1, 2, 3, 4):
        raise ValueError("station must be 1..4")
    start = 100 + 10*(station-1)
    return range(start, start+8)


def tagCorners(tag):
    return (np.array([tag["x"], tag["y"], 0.]) + CORNER*tag["size"]*.5)*.001


@lru_cache(maxsize=4)
def texture(station):
    """来自 Boom_Birds_Vision_V1.zip 的 8×8 黑边码，10 像素/mm，图顶朝机头。"""
    result = np.full((1660, 1880), 255, np.uint8)
    for code in boardIds(station):
        tag = TAGS[code]
        side = tag["size"]*10
        x, y = 940+10*tag["x"]-side//2, 830-10*tag["y"]-side//2
        module = np.arange(side)*8//side
        bits = np.array([list(row) for row in tag["rows"]]) == "1"
        result[y:y+side, x:x+side] = np.where(bits[module[:, None], module], 0, 255)
    result.flags.writeable = False
    return result


# 整体纹理和相机、测距的投影共用板边界。四个间隙无碰撞面。
HALF = np.max(OFFSETS, axis=0) + SIZE*.5
PIXELS_PER_M = 10000
SURFACE = ORIGIN + (CORNER * [*HALF, 0.]) @ BASIS.T
BLACK_CORNERS = np.stack([center + (tagCorners(TAGS[code])*(1 if i % 2 else -1)) @ BASIS.T
                          for i, center, _ in layout() for code in boardIds(i)])


def setTeam(team):
    """仅在独立 SITL 进程构造相机、ToF 和导航之前切换阵营，返回 P01 机头偏航角。"""
    global TEAM
    sign = _sign(team)
    TEAM = team
    scale = np.array([sign,sign,1.])
    ORIGIN[:] = BLUE_ORIGIN*scale
    BASIS[:] = BLUE_BASIS*scale[:,None]
    SURFACE[:] = ORIGIN + (CORNER * [*HALF, 0.]) @ BASIS.T
    BLACK_CORNERS[:] = [center + (tagCorners(TAGS[code])*(1 if i % 2 else -1)) @ BASIS.T
                        for i, center, _ in layout() for code in boardIds(i)]
    return layout()[0][2]


def covers(points):
    xy = np.abs(points[:, :2])
    return ((np.abs(xy[:, 0]-.100) <= SIZE[0]/2)
            & (np.abs(xy[:, 1]-.090) <= SIZE[1]/2))


@lru_cache(maxsize=1)
def atlas():
    width, height = np.rint(2*HALF*PIXELS_PER_M).astype(int)
    image = np.full((height, width), 79, np.uint8)
    for station, xy in enumerate(OFFSETS, 1):
        x, y = np.rint((HALF + [xy[0], -xy[1]] - SIZE*.5)*PIXELS_PER_M).astype(int)
        plate = texture(station)
        if station % 2 == 0:
            plate = plate[::-1, ::-1]
        h, w = plate.shape
        image[y:y+h, x:x+w] = np.where(plate, 225, 22)
    image.flags.writeable = False
    return image


def surfaceGray(points):
    x, y = np.floor((HALF + points[:, :2]*[1., -1.])*PIXELS_PER_M).astype(int).T
    image = atlas()
    h, w = image.shape
    return image[y.clip(0, h-1), x.clip(0, w-1)]


def render(origin, worldToCamera, intrinsic, cast):
    """下视灰度图。仅渲染时读取仿真位姿，四角被挡的码整枚遮掉。"""
    import cv2

    if not .05 <= origin[2]-ORIGIN[2] <= 15.:
        return None
    projection = intrinsic @ worldToCamera
    plane = (SURFACE-origin) @ projection.T
    if ((plane[:, 2] <= 0.).all() or (plane[:, 0] < 0.).all() or (plane[:, 1] < 0.).all()
            or (plane[:, 0] >= 640*plane[:, 2]).all() or (plane[:, 1] >= 480*plane[:, 2]).all()):
        return None
    rays = BLACK_CORNERS.reshape(-1, 3) - origin
    length = np.linalg.norm(rays, axis=1)
    depth = cast(np.broadcast_to(origin, rays.shape), rays/length[:, None])
    blocked = (depth < length-.003).reshape(-1, 4).any(axis=1)
    if blocked.all():
        return None
    # 纹理像素中心 (0,0) 对应左上边缘往内各半像素。
    step = BASIS[:, :2]*[1./PIXELS_PER_M, -1./PIXELS_PER_M]
    first = SURFACE[0] + .5*step.sum(axis=1)
    transform = projection @ np.column_stack((step, first-origin))
    frame = cv2.warpPerspective(atlas(), transform, (640, 480), borderValue=79)
    for tag in BLACK_CORNERS[blocked]:
        corners = (tag-origin) @ projection.T
        if (corners[:, 2] > .001).all():
            pixels = np.rint(corners[:, :2]/corners[:, 2:]).astype(np.int32)
            cv2.fillConvexPoly(frame, pixels, 79)
    return cv2.GaussianBlur(frame, (3, 3), .75)


def solve(station, corners, ids, intrinsic, *, withRotation=False):
    """按目标板 ID 求解相机系平移。withRotation 同时返回板坐标到相机坐标的旋转。"""
    import cv2

    failed = (None, (), None) if withRotation else (None, ())
    objects, images, used = [], [], []
    for code in boardIds(station):
        if ids.count(code) != 1:
            continue
        points = corners[ids.index(code)].reshape(4, 2).astype(float)
        if np.min(np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1)) < 14.:
            continue
        objects.append(tagCorners(TAGS[code]))
        images.append(points)
        used.append(code)
    if not used:
        return failed
    obj, img = np.vstack(objects), np.vstack(images)
    ok, rv, tv = cv2.solvePnP(obj, img, intrinsic, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(tv).all() or not .05 <= tv[2, 0] <= 15.:
        return failed
    rotation = cv2.Rodrigues(rv)[0]
    if rotation[2, 2] >= 0 or np.min(obj @ rotation[2]+tv[2, 0]) <= 0:
        return failed
    reprojected = cv2.projectPoints(obj, rv, tv, intrinsic, None)[0].reshape(-1, 2)
    if not (np.max(np.linalg.norm(reprojected-img, axis=1)) <= 1.5):
        return failed
    if withRotation:
        return tv[:, 0], tuple(used), rotation
    return tv[:, 0], tuple(used)
