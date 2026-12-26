"""生成 27UC 动态场地。每次使用独立目录。"""

import argparse
import json
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

FACET = np.dtype([
    ("normal", "<f4", (3,)),
    ("position", "<f4", (3, 3)),
    ("attribute", "<u2"),
])
# Bounds in the northeast tower frame. Mirror XY and offset for the southwest.
SHAFT_STRIPS = [
    ((2.956, 3.860, .785, 2.994, 3.907, 1.378), 0, -1),
    ((3.077, 3.694, .785, 3.124, 3.747, 1.382), 1, -1),
    ((3.077, 4.035, .785, 3.124, 4.059, 1.375), 1, 1),
]
STRIP_GROUPS = {"visual_005.stl": 1, "visual_043.stl": -1}
SHAFT_OFFSET_M = .012
LIGHTS = {
    "visual_001.stl": ".015 .085 .68 1",
    "visual_005.stl": ".025 .16 .95 1",
    "visual_006.stl": ".04 .8 .04 1",
    "visual_042.stl": ".68 .012 .012 1",
    "visual_043.stl": ".95 .025 .025 1",
}


def mirrorBox(box):
    x0, y0, z0, x1, y1, z1 = box
    return -x1, -y1, z0, -x0, -y0, z1


def intersectsBoxes(lower, upper, boxes):
    mask = np.zeros(len(lower), dtype=bool)
    for *start, x1, y1, z1 in boxes:
        mask |= np.all((lower <= (x1, y1, z1)) & (upper >= start), axis=1)
    return mask


# V1.0.0 的 STL 按色分组。018 同时含主地面、支架、停机板和机关。
FLOOR_GROUPS = {"visual_017.stl", "visual_018.stl", "visual_035.stl", "visual_037.stl"}


def floorMasks(name, vertices):
    a, b, c = vertices.transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    up = normal[:, 2] > .88 * np.linalg.norm(normal, axis=1)
    z = vertices[:, :, 2]
    if name == "visual_018.stl":
        # 两侧地面各向外倾 1.5°，中心线 z = -1 mm。逐顶点排除同色零件。
        plane = -.001 - np.abs(vertices[:, :, 1]) * np.tan(np.deg2rad(1.5))
        road = up & (np.abs(z - plane).max(1) < .0005)
        # 两侧六角平台的坡脚落在主地面上，平台顶面 z = 149 mm。
        x = np.abs(vertices[:, :, 0])
        hexPad = (up & (x.min(1) > 6.29) & (x.max(1) < 8.57)
                  & (np.abs(vertices[:, :, 1]).max(1) < 1.06)
                  & (np.abs(z.max(1) - .149) < .0005))
        return {"dark": road, "pale": hexPad}
    if name == "visual_035.stl":
        # 只取中央台面，避开两端基地和台上的零件。
        center = (np.abs(z - .399).max(1) < .0005) & (np.abs(vertices[:, :, 0]).max(1) < 2)
        return {"pale": up & center}
    if name == "visual_037.stl":
        return {"pale": up & (z.max(1) < .60)}  # 排除隧道上沿
    if name == "visual_017.stl":
        return {"dark": up}
    raise ValueError(f"Unknown floor group: {name}")


def writeFloorMesh(path, triangles):
    points, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    uv = points[:, :2] / (32., 16.) + .5
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    with path.open("x") as stream:
        stream.write(f"mtllib {path.stem}.mtl\no {path.stem}\nusemtl {path.stem}\n")
        # 9 位有效数字可往返 float32，坡面共用世界 XY 投影，保留每个面的法向。
        np.savetxt(stream, points, fmt="v %.9g %.9g %.9g")
        np.savetxt(stream, uv, fmt="vt %.9g %.9g")
        np.savetxt(stream, normals, fmt="vn %.9g %.9g %.9g")
        for face, (a, b, c) in enumerate(indices.reshape(-1, 3) + 1, 1):
            stream.write(f"f {a}/{a}/{face} {b}/{b}/{face} {c}/{c}/{face}\n")


def addFloorVisual(link, directory, kind, triangles):
    name = f"pvc_{kind}"
    path = directory / f"{name}.obj"
    path.with_suffix(".mtl").write_text(f"newmtl {name}\nKd 1 1 1\nmap_Kd {kind}-albedo.png\n")
    writeFloorMesh(path, triangles)
    visual = ET.SubElement(link, "visual", name=name)
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = path.as_uri()
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "1 1 1 1"
    ET.SubElement(material, "diffuse").text = "1 1 1 1"
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    ET.SubElement(metal, "metalness").text = "0"
    ET.SubElement(metal, "roughness").text = "1"
    ET.SubElement(metal, "albedo_map").text = (directory / f"{kind}-albedo.png").as_uri()
    ET.SubElement(metal, "roughness_map").text = (directory / f"{kind}-roughness.png").as_uri()
    ET.SubElement(metal, "normal_map").text = (directory / "pvc-normal.png").as_uri()


def writeStl(path, facets):
    with path.open("xb") as stream:
        stream.write(bytes(80))
        stream.write(struct.pack("<I", len(facets)))
        facets.tofile(stream)


def writeTriangles(path, vertices):
    a, b, c = vertices.transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    lengths = np.linalg.norm(normal, axis=1)
    valid = lengths > 0
    facets = np.zeros(valid.sum(), dtype=FACET)
    facets["position"] = vertices[valid]
    facets["normal"] = normal[valid]/lengths[valid, None]
    if not len(facets):
        raise ValueError(f"Empty mesh: {path}")
    writeStl(path, facets)
    return len(facets)


def compactVisual(vertices, name, moving, padXY):
    from simulation.worlds.rmuc2027_field import simplify

    group = int(name[-3:])
    if group in (1, 2, 3, 5, 6, 28, 39, 42, 43, 45):
        return vertices  # 阵营色、轮廓灯、绿色引导灯、R 和标线
    if moving:
        return simplify(vertices, .007 if moving == 5 else .004)
    if len(vertices) < 2000:
        return vertices
    x, y, z = vertices.mean(1).T
    targets = (((abs(abs(x)-11.6) < .93) & (abs(y) < .95) & (z > .42))
               | ((abs(abs(x)-3.1) < .45) & (abs(abs(y)-3.89) < .5) & (z > .65))
               | ((abs(x) < .55) & (abs(y) < .55) & (z > 2.3)))
    protected = np.zeros(len(x), dtype=bool)
    if padXY is not None:
        px, py = padXY
        protected = ((abs(x-px) < .60) & (abs(y-py) < .60)
                     | (abs(x+px) < .60) & (abs(y+py) < .60))
    return np.concatenate([vertices[protected], simplify(vertices[targets & ~protected], .006),
                           simplify(vertices[~(targets | protected)], .022)])


def prepareTerrainVisuals(terrainDir, world, out, padXY=None, *, motion=None):
    from simulation.worlds.rmuc2027_field import buildDrives, exportParts, motionConfig, PARTS

    for value in world.findall("scene/shadows") + world.findall("light/cast_shadows"):
        value.text = "false"
    model = ET.parse(terrainDir / "model.sdf").getroot().find("model")
    directory = out.resolve() / "terrain-visuals"
    directory.mkdir()
    config = motionConfig() if motion is None else motion
    bodies = buildDrives(world, directory, config)
    baker = Path(__file__).with_name("rmuc2027_pvc.py")
    subprocess.run([sys.executable, "-s", str(baker), str(directory)], check=True)
    floorParts = {"dark": [], "pale": []}
    link = model.find("link")
    stats = {}
    for kind in ("visual", "collision"):
        counts = np.zeros(len(bodies)+1, dtype=int)
        original = 0
        for item in link.findall(kind):
            source = terrainDir / "meshes" / Path(item.findtext("geometry/mesh/uri")).name
            vertices = np.memmap(source, mode="r", dtype=FACET, offset=84)["position"]
            original += len(vertices)
            if source.name in FLOOR_GROUPS:
                keep = np.ones(len(vertices), dtype=bool)
                for floor, mask in floorMasks(source.name, vertices).items():
                    if not mask.any() or not keep[mask].all():
                        raise ValueError(f"Missing or overlapping {floor} floor in {source}")
                    floorParts[floor].append(vertices[mask])
                    counts[0] += mask.sum()
                    keep[mask] = False
                vertices = vertices[keep]
            side = STRIP_GROUPS.get(source.name)
            if side is not None:
                vertices = vertices.copy()
                lower, upper = vertices.min(1), vertices.max(1)
                for box, axis, sign in SHAFT_STRIPS:
                    mask = intersectsBoxes(lower, upper, [box if side == 1 else mirrorBox(box)])
                    if not mask.any():
                        raise ValueError(f"Unexpected shaft strip geometry in {source}")
                    vertices[mask, :, axis] += np.float32(SHAFT_OFFSET_M * sign * side)
            if source.name in LIGHTS:
                ET.SubElement(item.find("material"), "emissive").text = LIGHTS[source.name]
            parts = exportParts(link, bodies, terrainDir.resolve(), directory, item, vertices,
                                writeTriangles, lambda v, n, i: compactVisual(v, n, i, padXY))
            for index, size in parts.items():
                counts[index] += size
        if not counts[0] or (kind == "visual" and not counts.all()):
            raise ValueError(f"Incomplete {kind} split: {counts}")
        stats[kind] = dict(source=original, total=int(counts.sum()),
                           parts=dict(zip(("static", *PARTS), counts.tolist())))

    stats["collision"]["primitives"] = sum(len(b.findall("collision")) for b in bodies.values())
    for kind, parts in floorParts.items():
        addFloorVisual(link, directory, kind, np.concatenate(parts))
    world.remove(world.find("include[uri='model://rmuc2027_terrain']"))
    world.append(model)
    (directory/"field.json").write_text(json.dumps(dict(motion=config, **stats), indent=2)+"\n")
    return stats


if __name__ == "__main__":
    from simulation.worlds.rmuc2027_field import motionConfig

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--dart-speed", type=float, default=.28)
    parser.add_argument("--stop", type=float, nargs=2, default=(180., 180.), metavar=("BLUE", "RED"))
    parser.add_argument("--idle", action="store_true", help="大能量机关不触发激活")
    args = parser.parse_args()
    cfg = motionConfig(args.seed, args.dart_speed, args.stop)
    if args.idle:
        cfg["windows"] = []
    sim = Path(__file__).resolve().parents[3] / "src/boom_birds_sim"
    tree = ET.parse(sim/"worlds/rmuc2027.sdf")
    world = tree.find("world")
    args.out.mkdir(parents=True)
    print(prepareTerrainVisuals(sim/"assets/rmuc2027/models/rmuc2027_terrain", world,
                                args.out, motion=cfg))
    ET.indent(tree)
    tree.write(args.out/"world.sdf", encoding="utf-8", xml_declaration=True)
