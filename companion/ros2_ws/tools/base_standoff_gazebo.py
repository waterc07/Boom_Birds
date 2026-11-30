"""RMUC2027 原停机板到 +X 侧基地中央装甲板的撞击配置。"""
import json
import math
from pathlib import Path

import numpy as np
import yaml

from rmuc2027_visuals import ARMOR, FACET


WS = Path(__file__).resolve().parents[1]
SRC = WS / "src"
ROUTE_NAME = "base-standoff-route.json"
TASK_FILE = "task4-gazebo.yaml"
TAKEOFF_HEIGHT_M = .30
RAM_SPEED_M_S = 3.0
IMPACT_RADIUS_M = .15
RAM_TIMEOUT_S = 6.0
MAX_RAM_ACCEL_M_S2 = 2.0
# 末段 1.0 m 是目标区域本身（装甲板贴在基地正面），不参与走廊净空判定。
CORRIDOR_STOP_M = 1.0


def configureStereo(stereo):
    width, height = stereo["resolution"]
    fx, fy, cx, cy = stereo["intrinsics"]
    scaleX, scaleY = 320/width, 240/height
    stereo.update(resolution=[320, 240], image_format="R8G8B8",
                  intrinsics=[fx*scaleX, fy*scaleY, cx*scaleX, cy*scaleY])


def baseRoute(config):
    """起飞点、板心和三维撞击航线。

    航线是"起飞悬停点→板心"的直线：既有水平位移，也有从悬停高度降到板心的
    下沉量。撞击速度与命中半径随航线一起冻结，供任务侧和运行脚本共用。
    """
    spawn = config["scenes"]["rmuc2027"]["spawn_pose"]
    x0, y0, z0, _, _, yaw = spawn
    # 原显示网格保留区域中，+X 基地朝场内的中央装甲板。
    box = ARMOR[1]
    plate = tuple((a+b)*.5 for a, b in zip(box[:3], box[3:]))
    dx, dy = plate[0]-x0, plate[1]-y0
    length = math.hypot(dx, dy)
    heading = math.atan2(dy, dx)
    hoverZ = z0+TAKEOFF_HEIGHT_M
    plateDown = hoverZ-plate[2]
    forward = math.cos(yaw)*dx+math.sin(yaw)*dy
    left = -math.sin(yaw)*dx+math.cos(yaw)*dy
    turn = math.degrees(math.remainder(heading-yaw, 2*math.pi))

    fx, fy, cx, cy = config["stereo"]["intrinsics"]
    width, height = config["stereo"]["resolution"]
    if min(fx, fy, cx, cy, width-cx, height-cy) <= 0:
        raise ValueError("invalid stereo camera intrinsics")
    camera = config["stereo"]["center_m"]
    # 撞击起点必须能看见板面：板面下沿落在标定前视相机图像内。
    axisDistance = length-camera[0]
    lowerEdgePx = cy + fy*(hoverZ+camera[2]-box[2])/axisDistance
    if not 0. <= lowerEdgePx <= .98*height:
        raise ValueError("central plate outside calibrated forward camera image at transit start")
    return dict(spawn_world=spawn, plate_world_m=plate, plate_xy_m=[forward, left],
                plate_down_m=plateDown, ram_speed_m_s=RAM_SPEED_M_S,
                impact_radius_m=IMPACT_RADIUS_M, ram_timeout_s=RAM_TIMEOUT_S,
                hover_world_m=[x0, y0, hoverZ], transit_m=length,
                transit_3d_m=math.hypot(length, plateDown), turn_deg=turn,
                lower_edge_px=lowerEdgePx)


def checkCorridor(route, terrain):
    """沿"起飞悬停点→板心"的三维直线检查净空。"""
    files = sorted((terrain/"meshes").glob("collision_*.stl"))
    if not files:
        raise ValueError("RMUC2027 collision meshes missing")
    # 航线从起飞悬停高度出发（不是出生高度），终点是板心。
    start = np.array([*route["spawn_world"][:2], route["hover_world_m"][2]], dtype=float)
    end = np.array(route["plate_world_m"], dtype=float)
    span = float(np.linalg.norm(end-start))
    axis3 = (end-start)/span
    axis = axis3[:2]/np.linalg.norm(axis3[:2])
    side = np.array([-axis[1], axis[0]])
    for path in files:
        mesh = np.memmap(path, dtype=FACET, offset=84, mode="r")["position"]
        for block in np.array_split(mesh, max(1, math.ceil(len(mesh)/100000))):
            dxy = block[:, :, :2]-start[:2]
            u, v = dxy@axis, dxy@side
            h = block[:, :, 2]
            umin, umax = u.min(1), u.max(1)
            vmin, vmax = v.min(1), v.max(1)
            hmin, hmax = h.min(1), h.max(1)
            # 转向区域 XY 各留 0.14 m，撞击走廊横向留 0.20 m，垂直留 0.13 m。
            turn = ((umax >= -.14) & (umin <= .14) & (vmax >= -.14) & (vmin <= .14)
                    & (hmax >= start[2]-.13) & (hmin <= start[2]+.13))
            lo = np.clip(umin, 0., span-CORRIDOR_STOP_M)
            hi = np.clip(umax, 0., span)
            zLo = start[2]+(end[2]-start[2])*(lo/span)
            zHi = start[2]+(end[2]-start[2])*(hi/span)
            lineLo, lineHi = np.minimum(zLo, zHi), np.maximum(zLo, zHi)
            transit = ((umax >= 0.) & (umin <= span)
                       & (vmax >= -.20) & (vmin <= .20)
                       & (hmax >= lineLo-.13) & (hmin <= lineHi+.13))
            hit = turn | transit
            if hit.any():
                raise ValueError(f"base ram corridor intersects {path.name}")


def writeRoute(out, config, terrain):
    route = baseRoute(config)
    checkCorridor(route, terrain)
    taskPath = SRC/"boom_birds_bringup/config/flight_tasks/front_standoff_hold.yaml"
    task = yaml.safe_load(taskPath.read_text())
    task.update(plate_xy_m=route["plate_xy_m"], plate_down_m=route["plate_down_m"],
                ram_speed_m_s=route["ram_speed_m_s"], impact_radius_m=route["impact_radius_m"],
                ram_timeout_s=route["ram_timeout_s"], height_m=TAKEOFF_HEIGHT_M,
                max_speed_m_s=route["ram_speed_m_s"], max_accel_m_s2=MAX_RAM_ACCEL_M_S2,
                max_radius_m=route["transit_m"]+.8,
                steps=[{"action": "turn", "yaw_deg": route["turn_deg"]}, {"action": "land"}])
    (out/TASK_FILE).write_text(yaml.safe_dump(task, sort_keys=False))
    (out/ROUTE_NAME).write_text(json.dumps(route, indent=2)+"\n")
    return route


def forwardCameraPose(body, cameraOffset):
    from geometry_msgs.msg import PoseStamped
    from boom_birds_control.attitude_control import rotation

    pose = PoseStamped()
    pose.header = body.header
    xyz = body.pose.pose.position
    q = body.pose.pose.orientation
    offset = rotation((q.x, q.y, q.z, q.w)) @ cameraOffset
    pose.pose.position.x = xyz.x+float(offset[0])
    pose.pose.position.y = xyz.y+float(offset[1])
    pose.pose.position.z = xyz.z+float(offset[2])
    # 固定左目光学轴（右、下、前）到机体系（前、左、上）的旋转。
    p = pose.pose.orientation
    p.x = .5*(q.x-q.w-q.y-q.z)
    p.y = .5*(q.y+q.w-q.z+q.x)
    p.z = .5*(q.z-q.w+q.x+q.y)
    p.w = .5*(q.w+q.x-q.y+q.z)
    return pose
