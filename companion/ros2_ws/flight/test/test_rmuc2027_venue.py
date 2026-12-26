"""27UC 场外视效的几何、输出隔离和照明检查，不启动 Gazebo。"""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_venue as venue


@pytest.fixture
def source(tmp_path):
    path = tmp_path / "base.sdf"
    path.write_text("""<sdf version="1.9"><world name="rmuc2027_arena">
      <scene><ambient>1 1 1 1</ambient><grid>false</grid></scene>
      <light name="sun" type="directional"/>
      <plugin name="physics" filename="gz-sim-physics-system"/>
      <model name="rmuc2027_terrain"><static>true</static><link name="terrain">
        <visual name="pvc_dark">
          <geometry><mesh><uri>file:///data/pvc_dark.obj</uri></mesh></geometry>
        </visual>
        <collision name="ground">
          <geometry><mesh><uri>model://rmuc2027_terrain/meshes/collision_000.stl</uri></mesh></geometry>
          <surface><friction><ode><mu>0.93</mu></ode></friction></surface>
        </collision>
      </link></model>
    </world></sdf>""")
    return path


def _canonical(node):
    return ET.canonicalize(ET.tostring(node), strip_text=True)


def _boxes(path):
    # 每个盒子 12 个三角面。直接检查导出后的世界坐标，包含 Z 轴旋转。
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    assert count > 0 and count % 12 == 0 and len(raw) == 84 + count * 50
    dtype = [("normal", "<3f4"), ("v", "<f4", (3, 3)), ("attr", "<u2")]
    data = np.frombuffer(raw, offset=84, dtype=dtype)
    assert np.isfinite(data["v"]).all()
    np.testing.assert_allclose(np.linalg.norm(data["normal"], axis=1), 1, atol=1e-6)
    vertices = data["v"].reshape(-1, 36, 3)
    low, high = vertices.min(axis=1), vertices.max(axis=1)
    assert (high > low).all()
    return (high + low) / 2, high - low


def test_preserve_source_terrain_and_collisions(source, tmp_path):
    original = source.read_bytes()
    result = venue.makeVenue(source, tmp_path / "venue")
    before, after = [ET.parse(p).find("world") for p in (source, result)]
    assert source.read_bytes() == original
    assert after.attrib == before.attrib
    for query in ("plugin", "model[@name='rmuc2027_terrain']"):
        assert list(map(_canonical, after.findall(query))) == list(map(_canonical, before.findall(query)))
    assert after.findtext("scene/grid") == "false"
    hall = after.find("model[@name='rmuc2027_venue']")
    assert hall.findtext("static") == "true"
    venue.addFenceCollisions(hall)
    walls = hall.findall("link/collision")
    assert len(walls) == 4
    assert {(c.findtext("pose"), c.findtext("geometry/box/size")) for c in walls} == {
        ("-14 0 1.2 0 0 0", "0.06 15 2.4"), ("14 0 1.2 0 0 0", "0.06 15 2.4"),
        ("0 -7.5 1.2 0 0 0", "28 0.06 2.4"), ("0 7.5 1.2 0 0 0", "28 0.06 2.4"),
    }
    visuals = hall.findall("link/visual")
    assert sorted(v.get("name") for v in visuals) == sorted(venue.COLORS)
    for visual in visuals:
        group = visual.get("name")
        path = Path(visual.findtext("geometry/mesh/uri"))
        assert path == result.parent / f"{group}.stl"
        assert visual.findtext("cast_shadows") == "false"
        assert (visual.find("material/emissive") is not None) == (group in venue.EMISSIVE)
        _boxes(path)


def test_fence_dimensions_and_overhead_switch(source, tmp_path):
    full = venue.makeVenue(source, tmp_path / "full", pitch=.1, wire=.003)
    side = venue.makeVenue(source, tmp_path / "side", pitch=.1, wire=.003, overhead=False)
    center, size = _boxes(full.parent / "net.stl")
    ceiling = np.isclose(center[:, 2], 6.8)
    assert ceiling.any()
    for actual, expected in zip(_boxes(side.parent / "net.stl"), (center[~ceiling], size[~ceiling])):
        np.testing.assert_array_equal(actual, expected)
    frame, spans = _boxes(full.parent / "black.stl")
    for axis, offset, length in ((1, 7.5, 28.), (0, 14., 15.)):
        for sign in (-1, 1):
            edge = sign * offset
            rail = np.isclose(frame[:, axis], edge) & np.isclose(spans[:, 1-axis], length)
            assert (frame[rail, 2] + spans[rail, 2] / 2).max() == pytest.approx(2.4)
            vertical = np.isclose(center[:, axis], edge) & (size[:, 2] > 2)
            positions = np.sort(center[vertical, 1-axis])
            assert len(positions) == round(length / .1) - 1
            np.testing.assert_allclose(np.diff(positions), .1, atol=1e-5)
            assert positions.mean() == pytest.approx(0, abs=1e-5)
            np.testing.assert_allclose(size[vertical, :2], .003, atol=2e-6)


def test_seed_and_exterior_clearance():
    def collect(seed):
        boxes = []
        venue.buildExterior(lambda group, center, size, yaw=0.: boxes.append((group, center, size, yaw)), seed)
        return boxes

    boxes = collect(2027)
    assert 0 < len(boxes) < 5000
    assert boxes == collect(2027) and boxes != collect(2028)
    for group, (x, y, _), (dx, dy, dz), yaw in boxes:
        assert group in venue.COLORS and min(dx, dy, dz) > 0
        c, s = abs(np.cos(yaw)), abs(np.sin(yaw))
        assert abs(x) - (dx*c + dy*s)/2 >= 14 or abs(y) - (dx*s + dy*c)/2 >= 7.5


@pytest.mark.parametrize("gain", [.5, 2.3])
def test_cli_gain_only_changes_lighting(source, tmp_path, gain):
    first = venue.makeVenue(source, tmp_path / "base", seed=37, overhead=False)
    output = tmp_path / "adjusted"
    proc = subprocess.run(
        [sys.executable, "-B", venue.__file__, "--source", str(source), "--output", str(output),
         "--no-overhead", "--seed", "37", "--gain", str(gain)],
        text=True, capture_output=True, check=True,
    )
    second = output / "world.sdf"
    assert Path(proc.stdout.strip()) == second
    for path in first.parent.glob("*.stl"):
        assert path.read_bytes() == (output / path.name).read_bytes()
    lights = []
    for path, expected in ((first, 1.), (second, gain)):
        world = ET.parse(path).find("world")
        assert world.findtext("scene/shadows") == "true"
        lamps = world.findall("light")
        assert sorted(lamp.get("type") for lamp in lamps) == ["directional", "spot", "spot", "spot"]
        # SDF 颜色分量必须在 [0,1] 内。增益单独写入 intensity。
        for lamp in lamps:
            assert float(lamp.findtext("intensity")) == pytest.approx(expected)
            rgba = np.fromstring(lamp.findtext("diffuse"), sep=" ")
            assert rgba.shape == (4,) and rgba[-1] == 1 and ((0 <= rgba) & (rgba <= 1)).all()
        lights.append({lamp.get("name"): lamp.findtext("diffuse") for lamp in lamps})
    assert lights[0] == lights[1] and len(lights[0]) == 4 and "sun" not in lights[0]


def test_existing_output_and_repeated_install_are_rejected(source, tmp_path):
    output = tmp_path / "venue"
    world = venue.makeVenue(source, output)
    before = {path.name: path.read_bytes() for path in output.iterdir()}
    with pytest.raises(FileExistsError):
        venue.makeVenue(source, output, seed=42)
    with pytest.raises(ValueError, match="already installed"):
        venue.makeVenue(world, tmp_path / "again")
    assert not (tmp_path / "again").exists()
    assert before == {path.name: path.read_bytes() for path in output.iterdir()}


@pytest.mark.parametrize("options", [
    {"pitch": 0}, {"pitch": .31}, {"wire": 0}, {"pitch": .1, "wire": .04},
    {"gain": np.nan}, {"gain": .09}, {"gain": np.inf}, {"gain": 3.1},
])
def test_invalid_parameters_leave_no_output(source, tmp_path, options):
    with pytest.raises(ValueError):
        venue.makeVenue(source, tmp_path / "venue", **options)
    assert not (tmp_path / "venue").exists()


@pytest.mark.parametrize("field", ["rmuc2027_terrain", "sun"])
def test_unexpected_world_rejected_before_writing(source, tmp_path, field):
    source.write_text(source.read_text().replace(field, "unexpected"))
    with pytest.raises(ValueError):
        venue.makeVenue(source, tmp_path / "venue")
    assert not (tmp_path / "venue").exists()
