"""RMUC2027 原停机板到 +X 侧基地的定距悬停配置。"""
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
STANDOFF_M = 2.0


def configureStereo(stereo):
    width, height = stereo["resolution"]
    fx, fy, cx, cy = stereo["intrinsics"]
    scaleX, scaleY = 320/width, 240/height
    stereo.update(resolution=[320, 240], image_format="R8G8B8",
                  intrinsics=[fx*scaleX, fy*scaleY, cx*scaleX, cy*scaleY])


def baseRoute(config):
    spawn = config["scenes"]["rmuc2027"]["spawn_pose"]
    x0, y0, z0, _, _, yaw = spawn
    # 原显示网格保留区域中，+X 基地朝场内的中央装甲板。
    box = ARMOR[1]
    plate = tuple((a+b)*.5 for a, b in zip(box[:3], box[3:]))
    dx, dy = plate[0]-x0, plate[1]-y0
    length = math.hypot(dx, dy)
    heading = math.atan2(dy, dx)
    stand = (plate[0]-STANDOFF_M*dx/length, plate[1]-STANDOFF_M*dy/length,
             z0+TAKEOFF_HEIGHT_M)
    forward = math.cos(yaw)*dx+math.sin(yaw)*dy
    left = -math.sin(yaw)*dx+math.cos(yaw)*dy
    turn = math.degrees(math.remainder(heading-yaw, 2*math.pi))

    fx, fy, cx, cy = config["stereo"]["intrinsics"]
    width, height = config["stereo"]["resolution"]
    if min(fx, fy, cx, cy, width-cx, height-cy) <= 0:
        raise ValueError("invalid stereo camera intrinsics")
    camera = config["stereo"]["center_m"]
    lowerEdgePx = cy + fy*(stand[2]+camera[2]-box[2])/(STANDOFF_M-camera[0])
    if lowerEdgePx >= .98*height:
        raise ValueError("central plate below calibrated forward camera image at standoff")
    return dict(spawn_world=spawn, plate_world_m=plate, plate_xy_m=[forward, left],
                hover_world_m=stand, standoff_m=STANDOFF_M, turn_deg=turn,
                transit_m=length-STANDOFF_M, lower_edge_px=lowerEdgePx)


def checkCorridor(route, terrain):
    files = sorted((terrain/"meshes").glob("collision_*.stl"))
    if not files:
        raise ValueError("RMUC2027 collision meshes missing")
    start = np.array(route["spawn_world"][:2])
    end = np.array(route["hover_world_m"][:2])
    axis = (end-start)/route["transit_m"]
    side = np.array([-axis[1], axis[0]])
    z = route["hover_world_m"][2]
    # 转向区域 XY 各留 0.14 m，直线走廊横向留 0.20 m，垂直留 0.13 m。
    for path in files:
        mesh = np.memmap(path, dtype=FACET, offset=84, mode="r")["position"]
        for block in np.array_split(mesh, max(1, math.ceil(len(mesh)/100000))):
            dxy = block[:, :, :2]-start
            u, v = dxy@axis, dxy@side
            h = block[:, :, 2]
            atHeight = (h.max(1) >= z-.13) & (h.min(1) <= z+.13)
            turn = (u.max(1) >= -.14) & (u.min(1) <= .14) & (v.max(1) >= -.14) & (v.min(1) <= .14)
            transit = ((u.max(1) >= 0.) & (u.min(1) <= route["transit_m"]+.20)
                       & (v.max(1) >= -.20) & (v.min(1) <= .20))
            hit = atHeight & (turn | transit)
            if hit.any():
                raise ValueError(f"base standoff corridor intersects {path.name}")


def writeRoute(out, config, terrain):
    route = baseRoute(config)
    checkCorridor(route, terrain)
    taskPath = SRC/"boom_birds_bringup/config/flight_tasks/front_standoff_hold.yaml"
    task = yaml.safe_load(taskPath.read_text())
    task.update(plate_xy_m=route["plate_xy_m"], standoff_m=route["standoff_m"],
                height_m=TAKEOFF_HEIGHT_M, flare_height_m=.24,
                final_land_height_m=.20, max_radius_m=route["transit_m"]+.8,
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
