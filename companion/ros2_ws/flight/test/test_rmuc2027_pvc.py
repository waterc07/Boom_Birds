"""27UC 地胶的周期、世界投影、材质通道和混合网格筛选。"""

from pathlib import Path
import sys

import cv2 as cv
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_pvc as pvc
from simulation.rmuc2027_visuals import floorMasks, writeFloorMesh


def test_tile_size_seed_and_seam():
    assert (pvc.W, pvc.H, pvc.PPM, pvc.PRINT_SEED) == (4096, 2048, 128, 2027)
    tiles = pvc.printTiles()
    again = pvc.printTiles()
    for kind, tile in tiles.items():
        assert tile.shape == (256, 512)
        np.testing.assert_array_equal(tile, again[kind])
        for rows in (tile, tile.T):
            seam = np.abs(rows[-1] - rows[0]).mean()
            assert seam < 2 * np.abs(np.diff(rows, axis=0)).mean()
    assert tiles["dark"].std() > tiles["pale"].std() > 0


def test_linear_color_and_roughness(monkeypatch, tmp_path):
    # 用两块印花检查周期。磨损和接缝在整场坐标下只叠加一次。
    monkeypatch.setattr(pvc, "W", 1024)
    monkeypatch.setattr(pvc, "H", 256)
    tint = np.ones((256, 1024), dtype="f4")
    tint[:, 512:] *= .75
    rough = np.full_like(tint, .675)
    monkeypatch.setattr(pvc, "bakeSheet", lambda seed: (tint, rough, np.zeros_like(tint)))
    pvc.writeFloorMaps(tmp_path)
    for kind, base, finish in [("dark", .078, .50), ("pale", .21, .61)]:
        albedo = cv.imread(str(tmp_path / f"{kind}-albedo.png"), cv.IMREAD_GRAYSCALE)
        linear = ((albedo / 255 + .055) / 1.055) ** 2.4
        pattern = np.tile(pvc.printTiles()[kind], (1, 2))
        np.testing.assert_allclose(linear, base * pattern * tint, atol=.0025)
        data = cv.imread(str(tmp_path / f"{kind}-roughness.png"), cv.IMREAD_UNCHANGED)
        np.testing.assert_allclose(data / 255, finish, atol=.002)
    assert tuple(cv.imread(str(tmp_path / "pvc-normal.png"))[0, 0]) == (255, 128, 128)


def test_road_ramp_and_other_parts_are_disjoint():
    road = np.array([[0, 0, -.001], [1, 0, -.001], [0, 1, -.001-np.tan(np.deg2rad(1.5))]])
    ramp = [[6.30, 0, -.001], [7.1, -.565, .149], [7.1, .565, .149]]
    wall = [[0, 0, 0], [1, 0, 0], [1, 0, 1]]
    faces = np.array([road, road[::-1], road + (0, 0, 1.8), ramp, wall], dtype="f4")
    masks = floorMasks("visual_018.stl", faces)
    assert masks["dark"].tolist() == [True, False, False, False, False]
    assert masks["pale"].tolist() == [False, False, False, True, False]


def test_world_uv_and_preserved_slope(tmp_path):
    path = tmp_path / "floor.obj"
    points = np.array([[0, 0, 0], [4, 0, .2], [0, 2, -.1]], dtype="f4")
    writeFloorMesh(path, points[None])
    lines = path.read_text().splitlines()
    vertices = np.array([line.split()[1:] for line in lines if line.startswith("v ")], dtype="f4")
    uv = np.array([line.split()[1:] for line in lines if line.startswith("vt ")], dtype=float)
    refs = [int(tok.split("/")[0])-1 for tok in lines[-1].split()[1:]]
    np.testing.assert_array_equal(vertices[refs], points)
    np.testing.assert_allclose(uv[refs], [[.5, .5], [.625, .5], [.5, .625]])
