"""航线来自地面站。机体标定、测绘文件和本机程序路径只从本机配置读取。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, ExitStack
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np

from mission.rmuc2027_route import readRoute, waypointOptions
from onboard.rmuc2027_onboard import flightSession, checkedRoute
from perception.rmuc2027_downward import leverArm
from perception.rmuc2027_flat_vision import FlatVision
from perception.rmuc2027_radar_board import Board


@dataclass
class Airframe:
    hover: float
    front: np.ndarray
    sensors: dict
    foot_z: float
    name: str = 'measured'
    clearance: float = 0.

    def dock(self, center):
        return np.asarray(center) - [0., 0., self.foot_z]


def localFile(profile, key):
    path = Path(profile[key])
    if not path.is_absolute() or not path.is_file():
        raise ValueError(f'expected absolute file for {key}')
    return path


def flatInputs(stack, plan, profile, log):
    row = profile['radar']
    yaw = math.radians(row['inward_deg'])
    normal = np.array([math.cos(yaw), math.sin(yaw), 0.])
    board = Board(row['team'], np.array(row['face_center_m']), np.cross([0,0,1], normal),
                  normal, 0., row['source'])
    pool = stack.enter_context(ThreadPoolExecutor(max_workers=1))
    vision = FlatVision(plan, profile['front_flu_m'], pool, surveyedBoard=board, log=log)
    return dict(hover=profile['hover'], ground=profile['ground_m'], vision=vision)


def arenaInputs(stack, plan, profile, log, root):
    from maps.rmuc2027_survey import Survey
    from navigation.rmuc2027_dynamic import OnlinePlanner
    from navigation.rmuc2027_recovery import DockAnchor
    from perception import rmuc2027_edge_fit as camera
    from perception.rmuc2027_seed_vio import SeedVio

    waypointOptions(plan)
    sensors = {key: leverArm(profile['sensors_flu_m'][key]) for key in ('range','flow','down')}
    aircraft = Airframe(profile['hover'], leverArm(profile['front_flu_m']), sensors, -profile['ground_m'])
    anchor = DockAnchor(profile['center_m'], math.radians(profile['yaw_deg']),
                        profile['dock_m'], sensors['range'])
    if not np.allclose(anchor.dock, aircraft.dock(anchor.center), atol=.001, rtol=0.):
        raise ValueError('inconsistent ground and dock height')
    with np.load(localFile(profile, 'survey_npz'), allow_pickle=False) as data:
        if not np.allclose(data['front_k'], [[camera.FOCAL,0,camera.CENTER[0]],
                                             [0,camera.FOCAL,camera.CENTER[1]], [0,0,1]]):
            raise ValueError('front images must be rectified to the line map camera')
        rays, intrinsic, rotation = data['rays'], data['down_k'], data['body_to_camera']
        if rays.shape != (plan['tmf_size'], plan['tmf_size'], 3):
            raise ValueError('TMF resolution differs from mission')
        mesh = Survey(data['triangles'], Path(__file__).parent/'ray.so')
        stack.callback(mesh.close)
    route = checkedRoute(plan, anchor, mesh)
    height = anchor.dock[2] + route['points'][0]['h']
    build = Path(profile['ego_build'])
    if not build.is_absolute() or not (build/'ego_full').is_dir():
        raise ValueError('expected absolute EGO build root containing ego_full')
    planner = OnlinePlanner(root, build, stack, height, resolution=plan['tmf_size'], arena=mesh)
    vio = stack.enter_context(SeedVio(localFile(profile,'vio_exe'), localFile(profile,'vio_config'), root/'vio'))
    return dict(anchor=anchor, station=profile['station'], airframe=aircraft, intrinsic=intrinsic,
                bodyToCamera=rotation, staticMesh=mesh, segments=localFile(profile,'segments_npz'),
                planner=planner, vio=vio, rays=rays, tofOffset=profile['tof_flu_m'],
                radarSurvey=localFile(profile,'radar_survey'),
                radarLog=log, logDir=root, returnFile=root/'return.request',
                shockIndex=localFile(profile,'shock_index') if 'shock_index' in profile else None)


@contextmanager
def configuredFlight(package, profile, root, *, replay=False):
    terrain, plan = readRoute(package)
    if profile.get('terrain') != terrain or profile.get('source') != ('replay' if replay else 'surveyed'):
        raise ValueError('wrong terrain or calibration source')
    if not 0. < profile['ground_m'] < .2 or not 0. < profile['hover'] < .78:
        raise ValueError('invalid resting height or hover thrust')
    with ExitStack() as stack:
        log = stack.enter_context((root/'radar.jsonl').open('x', buffering=1))
        inputs = (flatInputs(stack, plan, profile, log) if terrain == 'flat'
                  else arenaInputs(stack, plan, profile, log, root))
        with flightSession(package, **inputs) as flight:
            yield flight
