"""27UC 单帧全场盲测。生成器独立于定位器，姿态为 FLU→ENU ZYX 弧度。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shlex
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.sensors import rmuc2027_front_render as render
from simulation.airframes.rmuc2027_airframe175 import load
from perception.rmuc2027_downward import GroundMap
from simulation.sensors.rmuc2027_fast_front import FastFront, COLOR_LIBRARY
from simulation.worlds.rmuc2027_scene_vision import FIELD_MODELS, _sdf, loadScene
from maps.rmuc2027_terrain import terrain


BANDS = np.linspace(.45, 2.95, 5)
LIMIT = np.deg2rad(6.)
TILT_SIGMA = np.deg2rad(.20)
RANGE_SIGMA = .003
RING = np.arange(16)*np.pi/8
PROBES = np.vstack([np.zeros(3), .12*np.c_[np.cos(RING), np.sin(RING), np.zeros_like(RING)]])
OBS = ['id', 'pitch', 'roll', 'distance']
TRUTH = ['id', 'pair', 'x', 'y', 'z', 'yaw', 'pitch', 'roll', 'distance', 'agl', 'gap', 'band']


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def mirrorPose(pose):
    other = np.array(pose, float)
    other[:2] *= -1
    other[3] = other[3] % (2*np.pi) - np.pi
    return other


def validPose(ground, cad, pose):
    pos = pose[:3]
    if cad.margin(pos, .05, False) <= 0:
        return
    # 从上方向下看，拒绝位于实体内、平台下和净空不足的位置。保留朝墙、遮挡和俯视角小的图像。
    above = PROBES + [*pos[:2], 4.]
    depth = ground.cast(above, np.broadcast_to([0., 0., -1.], above.shape))
    heights = pos[2] - (4. - depth)
    if not np.isfinite(heights).all() or heights.min() < .25:
        return
    rot = Rotation.from_euler('ZYX', pose[3:]).as_matrix()
    origin = pos + rot @ ground.rangeOffset
    distance = ground.cast(origin[None, :], -rot[None, :, 2])[0]
    if .04 < distance < 5.98:
        return distance, heights[0], heights.min()


def samplePairs(count, seed, check):
    if count < 1:
        raise ValueError('positive pair count required')
    draws, shuffle, sensors = (np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3))
    rows = []
    attempts = 0
    for pair in range(count):
        band = pair % (len(BANDS)-1)
        for _ in range(1000):
            attempts += 1
            a = draws.uniform([0., -7.4, BANDS[band], -np.pi, -LIMIT, -LIMIT],
                              [13.5, 7.4, BANDS[band+1], np.pi, LIMIT, LIMIT])
            poses = (a, mirrorPose(a))
            values = [check(p) for p in poses]
            if all(v is not None for v in values):
                rows.extend((pair, p, *v, band) for p, v in zip(poses, values))
                break
        else:
            raise RuntimeError('no valid pose pair')
    observations, truth = [], []
    for i, j in enumerate(shuffle.permutation(len(rows))):
        pair, pose, distance, agl, gap, band = rows[j]
        key = f'{i:04d}'
        truth.append([key, pair, *pose, distance, agl, gap, band])
        tilt = pose[4:] + sensors.normal(0., TILT_SIGMA, 2)
        observations.append([key, *tilt, distance+sensors.normal(0., RANGE_SIGMA)])
    return observations, truth, attempts


def sceneRenderer(scene, ray, fast):
    world = ET.parse(scene/'world.sdf').find('world')
    mesh, _ = loadScene(ray, None, scene)
    field = world.find("model[@name='rmuc2027_terrain']")
    hall = ET.parse(render.SDF).find("world/model[@name='rmuc2027_venue']")
    poses, sources = {}, [scene/'world.sdf', ray, fast, render.SDF]
    for m in (field, hall):
        for uri in m.findall('link/visual/geometry/mesh/uri'):
            sources.append(Path(uri.text.removeprefix('file://')))
    # 盲测不启动 Gazebo。以 server 场地文件中的初始位姿冻结五个机构，前视与测距共用。
    with tempfile.TemporaryDirectory(prefix='bb-global-stl-') as tmp:
        for name in FIELD_MODELS:
            model = world.find(f"model[@name='{name}']")
            pose = np.fromstring(model.findtext('pose'), sep=' ')
            if len(pose) != 6 or np.any(pose[3:]):
                raise ValueError(f'expected translated assembly {name}')
            poses[name] = pose[:3], np.eye(3)
            for vis in model.findall('link/visual'):
                path = vis.find('geometry/mesh/uri')
                src = Path(path.text.removeprefix('file://'))
                sources.append(src)
                data = np.fromfile(src, dtype=render.STL, offset=84)
                data['tri'] += pose[:3]
                dst = Path(tmp)/(name+'_'+src.name)
                with dst.open('xb') as out:
                    out.write(bytes(80))
                    out.write(len(data).to_bytes(4, 'little'))
                    data.tofile(out)
                path.text = str(dst)
                field.find('link').append(vis)
        mesh.setPoses(poses)
        camera = FastFront(fast, _sdf(field, hall), color=True)
    return mesh, camera, sources


class TexturedCamera:
    """FastFront 默认按面着灰。只为射线首次命中地胶的灰色内点补上原场地 UV 纹理。"""
    def __init__(self, mesh, camera, body, maps):
        self.mesh, self.camera, self.front = mesh, camera, body.front
        self.texture = [cv2.imread(str(f), cv2.IMREAD_GRAYSCALE) for f in maps]
        if any(a is None or a.shape != (2048, 4096) for a in self.texture):
            raise ValueError('expected two 4096 × 2048 PVC albedos')

    def render(self, pose):
        r = Rotation.from_euler('ZYX', pose[3:]).as_matrix()
        eye = pose[:3]+r@self.front
        rgb = self.camera.render(eye-r@render.LEVER, r)
        # 保留遮挡边界上的 2×2 超采样。两种地胶的基色为 79、125，坡度及光照导致少量衰减。
        c = rgb[:, :, 0]
        y, x = np.nonzero((rgb[:, :, 1]==c) & (rgb[:, :, 2]==c) &
                          (((c>=73)&(c<=79))|((c>=117)&(c<=125))))
        if len(x):
            rays = np.column_stack((np.ones(len(x)), (325.498234-x-.5)/365.323744,
                                    (243.068563-y-.5)/365.323744)) @ r.T
            rays /= np.linalg.norm(rays, axis=1)[:, None]
            depths, pvc = self.mesh.trace(np.broadcast_to(eye, rays.shape), rays)
            for image, mask in zip(self.texture, (c[y,x]<100, c[y,x]>=100)):
                ok = pvc & mask & np.isfinite(depths)
                if not ok.any():
                    continue
                xy = eye[:2]+rays[ok,:2]*depths[ok,None]
                uv = np.rint(xy*[128., -128.]+[2047.5, 1023.5]).astype(int)
                rgb[y[ok], x[ok]] = image[uv[:,1]%2048, uv[:,0]%4096, None]
        return rgb


def writeSplit(out, count, seed, scene, ray, fast):
    start = time.perf_counter()
    out.mkdir()
    (out/'rgb').mkdir()
    cv2.setNumThreads(1)
    body = load()
    mesh, camera, sources = sceneRenderer(scene, ray, fast)
    maps = [scene/'terrain-visuals'/(k+'-albedo.png') for k in ['dark', 'pale']]
    sensor = TexturedCamera(mesh, camera, body, maps)
    ground = GroundMap(mesh, station=1, rangeOffset=body.sensors['range'])
    cad = terrain()
    obs, labels, attempts = samplePairs(count, seed, lambda p: validPose(ground, cad, p))
    for row in labels:
        array = sensor.render(np.array(row[2:8]))
        dest = out/'rgb'/(row[0]+'.png')
        if not cv2.imwrite(str(dest), cv2.cvtColor(array, cv2.COLOR_RGB2BGR),
                           [cv2.IMWRITE_PNG_COMPRESSION, 2]):
            raise OSError(dest)
    for name, fields, rows in [('observations', OBS, obs), ('truth', TRUTH, labels)]:
        with (out/(name+'.csv')).open('x', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            writer.writerows(rows)
    inputs = [*sources, *maps, Path(__file__)]
    metadata = dict(seed=seed, pairs=count, attempts=attempts, seconds=time.perf_counter()-start,
                    renderer='FastFront RGB 2x, venue+net, frozen SDF drive poses, PVC UV',
                    front_flu_m=body.front.tolist(), range_flu_m=body.sensors['range'].tolist(),
                    tilt_sigma_rad=TILT_SIGMA, range_sigma_m=RANGE_SIGMA, z_bands_m=BANDS.tolist(),
                    inputs={**body.sources, **{str(f):digest(f) for f in inputs}},
                    command=shlex.join([sys.executable, '-B', *sys.argv]))
    (out/'manifest.json').write_text(json.dumps(metadata, indent=2))
    files = sorted(x for x in out.rglob('*') if x.is_file())
    (out/'SHA256SUMS').write_text(''.join(f'{digest(f)}  {f.relative_to(out)}\n' for f in files))
    print(f'{out.name} {len(labels)} frames in {metadata["seconds"]:.1f} s')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--ray', type=Path, required=True)
    parser.add_argument('--fast', type=Path, default=COLOR_LIBRARY)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--pairs', type=int, required=True)
    parser.add_argument('--seed', type=int, required=True)
    args = parser.parse_args()
    writeSplit(args.out, args.pairs, args.seed, args.scene, args.ray, args.fast)
