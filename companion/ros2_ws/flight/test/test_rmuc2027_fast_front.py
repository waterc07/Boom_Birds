"""在重叠网格和近裁剪面两侧对照串行渲染器。仅依赖临时 STL 和本机 g++。"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_front_render as baseline
from simulation.rmuc2027_fast_front import FastFront


@pytest.fixture(scope="module")
def fixture(tmp_path_factory):
    out = tmp_path_factory.mktemp("fast-front")
    libs = []
    for src in ("rmuc2027_front_render", "rmuc2027_fast_front"):
        lib = out / (src + ".so")
        cpp = Path(__file__).resolve().parents[1]/"native"/(src + ".cpp")
        subprocess.run(["g++", "-O3", "-std=c++17", "-pthread", "-march=native",
                        "-Wall", "-Wextra", "-Werror", "-DRMUC_MIN_AREA=2.f",
                        "-shared", "-fPIC", str(cpp), "-o", str(lib)], check=True)
        libs.append(lib)
    rng = np.random.default_rng(2041)
    sdf = out / "world.sdf"
    items = []
    for i, intensity in enumerate((.07, .45, .95)):
        path = out / f"{i}.stl"
        faces = np.zeros(512, dtype=baseline.STL)
        faces["tri"] = rng.uniform([-1., -5., -4.], [16., 5., 4.], (512, 1, 3))
        faces["tri"] += rng.normal(0., .28, (512, 3, 3))
        # 平面跨所有分块。相同逆深度应按投影顺序保留首个面。
        faces["tri"][0] = [[8.,-10.,-10.], [8.,-10.,10.], [8.,30.,0.]]
        path.write_bytes(bytes(80)+len(faces).to_bytes(4, "little")+faces.tobytes())
        items.append(f"""<visual name="mesh{i}"><geometry><mesh><uri>{path.as_uri()}</uri>
                     </mesh></geometry><material><diffuse>{intensity} .1 .2 1</diffuse>
                     </material></visual>""")
    sdf.write_text('<sdf><world><model name="rmuc2027_terrain"><static>true</static><link>'
                   + "".join(items) + "</link></model></world></sdf>")
    return sdf, *libs


@pytest.mark.parametrize("scale", [1, 2])
def test_equivalent_tiles_and_orientation(fixture, scale):
    sdf, slow, fast = fixture
    reference = baseline.FrontRenderer(slow, sdf, venue=False, scale=scale)
    renderer = FastFront(fast, sdf, venue=False, scale=scale)
    for angle in (0, 13, -90, -23, 5, 45):
        rot = Rotation.from_euler('ZYX', [angle, -8, 4], degrees=True).as_matrix()
        xyz = np.array([angle*.01, 0., .1])
        a = reference.render(xyz, rot)
        b = renderer.render(xyz, rot)
        assert np.array_equal(a,b)
        assert a.shape == (480, 640) and b.dtype == np.uint8


def test_shared_instance_and_lifetime(fixture):
    sdf, slow, fast = fixture
    reference = baseline.FrontRenderer(slow, sdf, venue=False)
    renderer = FastFront(fast, sdf, venue=False)
    angles = Rotation.from_euler("z", np.linspace(-.2, .5, 15)).as_matrix()
    with ThreadPoolExecutor(max_workers=3) as pool:
        frames = list(pool.map(lambda rot: renderer.render([0.,0.,0.], rot), angles))
    for frame, rot in zip(frames, angles):
        assert np.array_equal(frame, reference.render([0.,0.,0.], rot))
    with pytest.raises(ValueError):
        renderer.render([0.,0.,0.], np.diag([-1.,1.,1.]))



def test_rgb_movers_occlusion_and_clear(fixture, tmp_path):
    _, _, fast = fixture
    wall = np.zeros(1, dtype=baseline.STL)
    wall['tri'][0] = [[8.,-10.,-10.], [8.,-10.,10.], [8.,30.,0.]]
    path = tmp_path/'wall.stl'
    path.write_bytes(bytes(80)+(1).to_bytes(4,'little')+wall.tobytes())
    sdf = tmp_path/'world.sdf'
    sdf.write_text(f"""<sdf><world><model name="rmuc2027_terrain"><static>true</static>
        <link><visual name="wall"><geometry><mesh><uri>{path.as_uri()}</uri></mesh></geometry>
        <material><diffuse>.1 .1 .2 1</diffuse></material></visual></link></model></world></sdf>""")
    dynamic = FastFront(fast, sdf, venue=False, color=True)
    xyz, rotation = [0.,0.,0.], np.eye(3)
    base = dynamic.render(xyz, rotation)
    frames = []
    sizes = np.tile([.32,.32,.74],(3,1))
    for x,y in ((1.6,-.2),(1.6,.2),(.23,.20),(9.,0.)):
        centers = np.array([[x,y,0.],[x,-.55,0.],[x,.55,0.]])
        dynamic.setMovers(centers, sizes)
        frames.append(dynamic.render(xyz, rotation))
        static = FastFront(fast, sdf, venue=False, color=True, boxes=zip(centers,sizes))
        assert np.array_equal(frames[-1],static.render(xyz, rotation))
    assert not np.array_equal(frames[0], frames[1])
    assert not np.array_equal(frames[2],base)
    assert np.array_equal(frames[3],base)  # x=8 的墙遮住三个箱体
    dynamic.setMovers(centers[:0], sizes[:0])
    assert np.array_equal(dynamic.render(xyz, rotation),base)
    with pytest.raises(ValueError):
        dynamic.setMovers(np.ones((4,3)),np.ones((4,3)))
