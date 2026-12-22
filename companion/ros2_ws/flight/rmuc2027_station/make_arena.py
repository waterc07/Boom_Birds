"""从本批次的 Gazebo 场景导出上位机显示网格，不用于碰撞、测距或图像合成。"""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import tarfile
from urllib.parse import unquote
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image


THREE = "0.164.1"
INTEGRITY = "iC/hUBbl1vzFny7f5GtqzVXYjMJKaTPxiCxXfrvVdBi1Sf+jhd1CAkitiFwC7mIBFCo3MrDLJG97yisoaWig0w=="
MODELS = Path(__file__).resolve().parents[2]/"src/boom_birds_sim/assets/rmuc2027/models"


def installThree(archive, out):
    """使用 npm 的 three-0.164.1.tgz，只读取渲染器、交互和许可证。"""
    if base64.b64encode(hashlib.sha512(archive.read_bytes()).digest()).decode() != INTEGRITY:
        raise ValueError(f"expected npm three@{THREE}")
    with tarfile.open(archive) as src:
        read = lambda name: src.extractfile("package/"+name).read()
        license = read("LICENSE")
        (out/"THREE-LICENSE.txt").write_bytes(license)
        banner = b"/*\n" + license + b"*/\n"
        (out/"three.module.js").write_bytes(banner + read("build/three.module.min.js"))
        orbit = read("examples/jsm/controls/OrbitControls.js")
        (out/"OrbitControls.js").write_bytes(banner + orbit.replace(b"from 'three'",b"from './three.module.js'"))


def meshPath(uri, aircraft):
    if uri.startswith('model://'):
        rel = uri.removeprefix('model://')
        root = aircraft if rel.startswith('aircraft_175g_collision/') else MODELS
        return root/rel
    return Path(unquote(uri.removeprefix('file://')))


def obj(path):
    points, groups = [], {}
    with path.open() as stream:
        for line in stream:
            if line.startswith("v "):
                points.append(line[2:])
            elif line.startswith("usemtl "):
                faces = groups.setdefault(line.split()[1], [])
            elif line.startswith("f "):
                faces.append([int(v.split('/')[0])-1 for v in line[2:].split()])
    xyz = np.fromstring(" ".join(points), sep=" ", dtype='f4').reshape(-1,3)
    for material, faces in groups.items():
        yield material, xyz[np.asarray(faces)]


def quantize(xyz, scale, grid):
    # 每个格保留原网格中首个顶点，避免整片台面或标线沿 Z 平移。
    coords = np.rint(xyz.reshape(-1,3)*scale)
    if np.max(np.abs(coords))>32767:
        raise ValueError("mesh out of bounds")
    coords = coords.astype("<i2")
    if grid:
        cell = np.rint(coords.astype("f4")/(scale*grid)).astype("<i2")
        key = cell.view("V6").reshape(-1)
        _, first, back = np.unique(key, return_index=True, return_inverse=True)
        coords = coords[first][back]
    m = coords.reshape(-1,3,3)
    good = np.ones(len(m),dtype=bool)
    for a,b in ((0,1),(1,2),(2,0)):
        good &= (m[:,a] != m[:,b]).any(1)
    return m[good]


def fieldDrives(world):
    groups = {}
    for name in ('outpost_blue', 'outpost_red', 'dart_blue', 'dart_red', 'energy'):
        model = world.find(f"model[@name='rmuc_{name}']")
        if model is None:
            continue
        origin = list(map(float, model.findtext('pose').split()))
        axis = list(map(float, model.findtext("joint[@name='drive']/axis/xyz").split()))
        if any(origin[3:]) or not np.isclose(np.linalg.norm(axis), 1.):
            raise ValueError(f"unexpected joint pose for {name}")
        groups[name] = dict(origin=origin[:3], axis=axis)
    if groups and len(groups) != 5:
        raise ValueError("partial 27UC drive assembly")
    return groups


def generate(scene, aircraft, out):
    model = ET.parse(scene/"world.sdf").find("world")
    chunks = []
    drives = fieldDrives(model)
    prefix = 'field-v2' if drives else 'arena'
    with (out/f"{prefix}.bin").open("xb") as data:
        def add(name, triangles, grid=0, body=False, drive=None):
            factor = 200000 if body else 2000
            mesh = quantize(triangles, factor, grid)
            if mesh.size:
                chunks.append(dict(name=name, start=data.tell(), count=int(mesh.size),
                                   scale=1/factor, body=body))
                if drive:
                    chunks[-1]['drive'] = drive
                if drives:
                    # 同一材质内去重。WebGL 使用平面法线，焊接顶点不影响棱边。
                    vertices, indices = np.unique(mesh.reshape(-1,3), axis=0, return_inverse=True)
                    if len(vertices)<=65536 and vertices.size + indices.size < mesh.size:
                        chunks[-1].update(count=int(vertices.size), indices=int(indices.size))
                        vertices.tofile(data)
                        indices.astype('<u2').tofile(data)
                        return
                mesh.tofile(data)
        for key in drives:
            for item in model.findall(f"model[@name='rmuc_{key}']/link/visual"):
                src = meshPath(item.findtext('geometry/mesh/uri'), aircraft)
                facets = np.memmap(src, dtype="3f4,(3,3)f4,u2", mode="r", offset=84)["f1"]
                add(src.stem, facets, .009, drive=key)
        for item in model.findall("model[@name='rmuc2027_terrain']/link/visual"):
            src = meshPath(item.findtext('geometry/mesh/uri'),aircraft)
            if src.suffix=='.obj':
                kind = src.stem.removeprefix("pvc_")
                for name, triangles in obj(src):
                    add(name,triangles,.015)
                with Image.open(src.parent/f"{kind}-albedo.png") as image:
                    image.convert("RGB").save(out/f"{kind}.jpg", quality=89, optimize=True)
            else:
                facets = np.memmap(src,dtype="3f4,(3,3)f4,u2",mode="r",offset=84)["f1"]
                number=int(src.stem[-3:])
                step = .035 if number in [12,16,18,24] else .012 if len(facets)>2000 else 0
                add(src.stem,facets,step)
        src = model.findtext("model[@name='aircraft_175g']/link/visual/geometry/mesh/uri")
        for name, triangles in obj(meshPath(src,aircraft)):
            add(name,triangles,.0014 if name=="pcb" else .0007,True)
    plates=[]
    for i in range(1,5):
        name = "aircraft_landing_deck" + (f"_P{i:02}" if i>1 else "")
        deck = model.find(f"model[@name='{name}']")
        pose = list(map(float, deck.findtext("pose").split()))
        size = list(map(float, deck.findtext("link/collision/geometry/box/size").split()))
        image = meshPath(deck.findtext("link/visual/material/pbr/metal/albedo_map"),aircraft)
        (out/image.name).write_bytes(image.read_bytes())
        plates.append(dict(pose=pose,size=size,image=image.name))
    info=dict(chunks=chunks,plates=plates,three=THREE)
    if drives:
        info["drives"] = drives
    (out/f"{prefix}.json").write_text(json.dumps(info,indent=2)+"\n")
    print(out, sum(c.get("indices", c["count"]//3)//3 for c in chunks), "triangles")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene",type=Path,required=True,help="Gazebo 175g + V1 scene before sensor pruning")
    p.add_argument("--aircraft",type=Path,required=True,help="directory containing aircraft_175g_collision")
    p.add_argument("--three",type=Path,required=True,help=f"npm three-{THREE}.tgz")
    p.add_argument("--out",type=Path,required=True)
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if any(args.out.iterdir()):
        p.error("--out must be new or empty")
    installThree(args.three,args.out)
    generate(args.scene,args.aircraft,args.out)
