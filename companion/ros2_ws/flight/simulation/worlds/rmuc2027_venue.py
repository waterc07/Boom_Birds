#!/usr/bin/env python3
"""Derive a static competition venue from a generated RMUC 2027 world."""

import argparse
import math
import struct
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import numpy as np

if __package__:
    from .rmuc2027_venue_mesh import buildExterior
else:
    from simulation.worlds.rmuc2027_venue_mesh import buildExterior


# Linear display colours. The last six materials also emit light on screen.
COLORS = {
    "net": (.005, .006, .009), "black": (.012, .015, .022),
    "steel": (.045, .055, .075), "dark": (.02, .025, .04),
    "gray": (.13, .14, .16), "skin": (.32, .19, .14), "shirt": (.07, .10, .18),
    "white": (.42, .44, .49), "red": (.94, .035, .018), "blue": (.016, .12, 1.),
    "cyan": (.09, .80, 1.), "amber": (1., .41, .055), "screen": (.23, .38, .65),
    "led": (.97, .98, 1.),
}
EMISSIVE = {"red", "blue", "cyan", "amber", "screen", "led"}
MODEL = "rmuc2027_venue"


def _numbers(items):
    return " ".join(f"{v:.8g}" for v in items)


def _writeBoxes(path, boxes):
    """Batch boxes by material. SDF only needs one visual per colour."""
    vertices = np.array([[-1,-1,-1], [1,-1,-1], [1,1,-1], [-1,1,-1],
                         [-1,-1,1], [1,-1,1], [1,1,1], [-1,1,1]]) * .5
    faces = np.array([[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
                      [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]])
    center, size, yaw = map(np.asarray, zip(*boxes))
    v = vertices * size[:, None, :]
    c, s = np.cos(yaw[:, None]), np.sin(yaw[:, None])
    x, y = v[:, :, 0].copy(), v[:, :, 1].copy()
    v[:, :, 0], v[:, :, 1] = c*x - s*y, s*x + c*y
    tri = (v + center[:, None, :])[:, faces].reshape(-1, 3, 3)
    n = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    records = np.zeros(len(tri), dtype=[("normal", "<3f4"), ("v", "<f4", (3, 3)), ("tag", "<u2")])
    records["v"] = tri
    records["normal"] = n / np.linalg.norm(n, axis=1)[:, None]
    with path.open("xb") as f:
        f.write(struct.pack("<80sI", b"RMUC visual venue", len(records)))
        records.tofile(f)


def addFenceCollisions(model):
    link = model.find("link[@name='hall']")
    if link is None:
        raise ValueError("missing venue hall")
    # 与底梁同厚。旧场馆 SDF 只有视觉网格，装配时补齐四面。
    for side, x, y, width, depth in (
        ("west", -14, 0, .06, 15), ("east", 14, 0, .06, 15),
        ("south", 0, -7.5, 28, .06), ("north", 0, 7.5, 28, .06),
    ):
        name = "fence_" + side
        if link.find(f"collision[@name='{name}']") is not None:
            continue
        collision = ET.SubElement(link, "collision", name=name)
        ET.SubElement(collision, "pose").text = _numbers((x, y, 1.2, 0, 0, 0))
        box = ET.SubElement(ET.SubElement(collision, "geometry"), "box")
        ET.SubElement(box, "size").text = _numbers((width, depth, 2.4))


def _fence(addBox, pitch, wire, overhead):
    for dx, dy, length, angle in [(0, 7.5, 28., 0.), (14., 0, 15., math.pi/2)]:
        for sign in (-1, 1):
            def bar(group, along, z, width, depth, height):
                center = (sign*dx + (0 if dx else along), sign*dy + (along if dx else 0), z)
                addBox(group, center, (width, depth, height), angle)

            bar("black", 0, .06, length, .060, .12)
            bar("black", 0, 2.374, length, .050, .052)
            for pos in np.linspace(-length/2, length/2, math.ceil(length/2)+1):
                bar("black", pos, 1.20, .042, .050, 2.4)
            for pos in np.arange(-length/2 + pitch, length/2, pitch):
                bar("net", pos, 1.24, wire, wire, 2.24)
            for z in np.arange(.12 + pitch, 2.35, pitch):
                bar("net", 0, z, length, wire, wire)
    if overhead:
        for x in np.arange(-14., 14.01, .25):
            addBox("net", (x, 0., 6.80), (.004, 15., .004))
        for y in np.arange(-7.5, 7.51, .25):
            addBox("net", (0., y, 6.80), (28., .004, .004))


def _lights(world, gain):
    scene = world.find("scene")
    if scene is None:
        scene = ET.SubElement(world, "scene")
    for tag, value in [("background", ".009 .011 .020 1"), ("ambient", ".28 .30 .35 1"), ("shadows", "true")]:
        field = scene.find(tag)
        if field is None:
            field = ET.SubElement(scene, tag)
        field.text = value
    for old in world.findall("light"):
        if old.get("name") != "sun":
            raise ValueError("unexpected existing light: " + old.get("name", "?"))
        world.remove(old)

    def lamp(name, kind, xyz, direction, rgb, shadows):
        light = ET.SubElement(world, "light", name=name, type=kind)
        ET.SubElement(light, "pose").text = _numbers([*xyz, 0, 0, 0])
        ET.SubElement(light, "diffuse").text = _numbers([*rgb, 1.])
        ET.SubElement(light, "intensity").text = str(gain)
        ET.SubElement(light, "specular").text = ".28 .30 .36 1"
        ET.SubElement(light, "cast_shadows").text = str(shadows).lower()
        ET.SubElement(light, "direction").text = _numbers(direction)
        if kind == "spot":
            att = ET.SubElement(light, "attenuation")
            for k, v in (("range", "28"), ("constant", "1"), ("linear", ".018"), ("quadratic", ".002")):
                ET.SubElement(att, k).text = v
            spot = ET.SubElement(light, "spot")
            for k, v in [("inner_angle", ".33"), ("outer_angle", "1.18"), ("falloff", "1.35")]:
                ET.SubElement(spot, k).text = v

    lamp("hall_fill", "directional", (0, 0, 12), (.16, -.23, -1), (.59, .64, .74), True)
    for i, (x, y) in enumerate([(-8., -8.45), (8., -8.45), (0., 8.45)]):
        lamp(f"cross_{i}", "spot", (x, y, 9.5), (-x*.18, -y, -9.5),
             (.94, .99, 1.) if i == 2 else (.76, .8, .91), False)

def makeVenue(source, output, *, seed=2027, pitch=.05, wire=.0025, overhead=True, gain=1.):
    if not (.01 <= pitch <= .3 and .0002 <= wire < pitch*.3 and .1 <= gain <= 3.):
        raise ValueError("invalid fence spacing, wire thickness or light gain")
    tree = ET.parse(source)
    world = tree.find("world")
    if world is None or world.find("model[@name='rmuc2027_terrain']") is None:
        raise ValueError("expected the prepared RMUC 2027 terrain")
    if world.find(f"model[@name='{MODEL}']") is not None:
        raise ValueError("venue already installed")
    _lights(world, gain)
    boxes = defaultdict(list)

    def addBox(group, center, size, yaw=0.):
        if group not in COLORS or min(size) <= 0 or not all(map(math.isfinite, (*center, *size, yaw))):
            raise ValueError(f"invalid {group} geometry")
        boxes[group].append((center, size, yaw))

    _fence(addBox, pitch, wire, overhead)
    buildExterior(addBox, seed)
    model = ET.SubElement(world, "model", name=MODEL)
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="hall")
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    for group, members in sorted(boxes.items()):
        path = output / f"{group}.stl"
        _writeBoxes(path, members)
        visual = ET.SubElement(link, "visual", name=group)
        ET.SubElement(visual, "cast_shadows").text = "false"
        mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = str(path)
        mat = ET.SubElement(visual, "material")
        for channel in ("ambient", "diffuse", "emissive"):
            if channel == "emissive" and group not in EMISSIVE:
                continue
            ET.SubElement(mat, channel).text = _numbers([*COLORS[group], 1.])
        ET.SubElement(mat, "specular").text = ".02 .02 .02 1"
    addFenceCollisions(model)
    ET.indent(tree)
    tree.write(output / "world.sdf", encoding="utf-8", xml_declaration=True)
    return output / "world.sdf"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="base.sdf or world.sdf")
    parser.add_argument("--output", type=Path, required=True, help="new directory")
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--pitch", type=float, default=.05, help="side mesh pitch in m")
    parser.add_argument("--wire", type=float, default=.0025, help="wire width in m")
    parser.add_argument("--no-overhead", dest="overhead", action="store_false")
    parser.add_argument("--gain", type=float, default=1., help="relative illumination gain")
    print(makeVenue(**vars(parser.parse_args())))


if __name__ == "__main__":
    main()
