"""从下视相机使用的同一份 A12 板布局生成 Gazebo 位姿和纹理。"""

import math
import xml.etree.ElementTree as ET

from PIL import Image

from perception.rmuc2027_plates import DEPTH, SIZE, boardIds, layout, texture


def configure(scene):
    spawn = scene["spawn_pose"]
    previous = scene["landing_deck"]
    gap = spawn[2] - previous["pose"][2] - previous["size_m"][2]/2
    plates = []
    for station, (x, y, z), yaw in layout():
        # 板 +X 朝右，+Y 朝机头。碰撞盒中心在码面下半个板厚。
        pose = [float(x), float(y), float(z-DEPTH/2), 0., 0., float(yaw-math.pi/2)]
        plates.append(dict(station=station, pose=pose, size_m=[*SIZE.tolist(), DEPTH],
                           tag_ids=list(boardIds(station))))
        if station == 1:
            spawn[:] = [float(x), float(y), float(z+gap), 0., 0., float(yaw)]
    scene.update(landing_deck=plates[0], other_decks=plates[1:])


def addPrint(link, config, directory):
    """一板一面片，顶面与物理盒面重合。底板视觉件在顶面下 0.1 mm，避免深度冲突。"""
    surface = link.find("visual[@name='surface_visual']")
    width, height, depth = config["size_m"]
    surface.find("geometry/box/size").text = f"{width} {height} {depth-.0002}"
    station = config["station"]
    name = f"P{station:02d}"
    png = directory / f"{name}.png"
    Image.fromarray(texture(station)).convert("RGB").save(png)
    obj = directory / f"{name}.obj"
    obj.with_suffix(".mtl").write_text(f"newmtl {name}\nKd 1 1 1\nmap_Kd {png.name}\n")
    with obj.open("x") as stream:
        stream.write(f"mtllib {name}.mtl\no {name}\nusemtl {name}\n")
        for sx, sy in ((-1,-1), (1,-1), (1,1), (-1,1)):
            stream.write(f"v {sx*width/2} {sy*height/2} {depth/2}\n")
        stream.write("vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\n"
                     "f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n")
    visual = ET.SubElement(link, "visual", name=f"print_{name}")
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = obj.as_uri()
    material = ET.SubElement(visual, "material")
    for key in ("ambient", "diffuse"):
        ET.SubElement(material, key).text = "1 1 1 1"
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    ET.SubElement(metal, "metalness").text = "0"
    ET.SubElement(metal, "roughness").text = "1"
    ET.SubElement(metal, "albedo_map").text = png.as_uri()
