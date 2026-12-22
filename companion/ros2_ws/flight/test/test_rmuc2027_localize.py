"""用临时合成数据验证 27UC 单帧定位，不需要 Gazebo、真值文件或已有特征库。"""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation import rmuc2027_localize as loc


@pytest.fixture
def folder():
    with TemporaryDirectory(prefix="rmuc2027-localize-") as name:
        yield Path(name)


def test_pose_offsets_mask_and_reuse(folder, monkeypatch):
    monkeypatch.setattr(loc, "REF_COUNT", 1)
    image = folder / "sample.png"
    rng = np.random.default_rng(2027)
    assert cv2.imwrite(str(image), rng.integers(0, 256, (480, 640), dtype=np.uint8))
    desc, points = loc._features(image)
    # 合成光轴沿场地 +X，左相机安装在机体左侧 33.91538 mm。
    x = rng.uniform(1., 3., len(desc))
    y = -(points[:, 0] + .5 - 325.498234) * x / 365.323744
    z = -(points[:, 1] + .5 - 243.068563) * x / 365.323744
    xyz = np.column_stack([x, y, z]) + [1.071, 2.03391538, 2.0144]
    structure = np.arange(len(desc)) % 2 == 0
    np.savez(folder / "r000.npz", desc=desc, points=points, xyz=xyz, structure=structure)
    (folder / "q000.npz").write_bytes(b"must not load this file")
    model = loc.Localizer(folder, "structure")
    assert len(model.mapping) == structure.sum()
    assert len(loc.Localizer(folder, "full").mapping) == len(desc)

    def unexpected(*args, **kwargs):
        pytest.fail("reopened map or rebuilt index")

    monkeypatch.setattr(np, "load", unexpected)
    monkeypatch.setattr(cv2, "flann_Index", unexpected)
    for rig, bodyY in [("left", 2.), ("mono", 2.03391538)]:
        result = model.localize(image, rig)
        assert result["verified"] == {"p": None, "reason": "single_reference"}
        for key in ("raw", "fused"):
            assert result[key]["reason"] == "accepted"
            pose = result[key]["p"]
            assert pose[:3] == pytest.approx([1., bodyY, 2.], abs=1e-5)
            assert [loc._wrap(a) for a in pose[3:]] == pytest.approx([0.] * 3, abs=1e-4)
    assert cv2.imwrite(str(image), np.full((480, 640), 46, np.uint8))
    blank = model.localize(image, "left")
    assert blank["nfeatures"] == blank["candidates"] == 0
    assert blank["conservative"] == {"p": None, "reason": "raw_no_consensus"}
    assert blank["verified"] == blank["fused"]
    assert blank["raw"] == blank["fused"] == {"p": None, "reason": "no_consensus"}
    with pytest.raises(ValueError):
        model.localize(image, "unknown")


@pytest.mark.parametrize("shape,dtype", [((640, 480), np.uint8), ((480, 640), np.uint16)])
def test_invalid_frame(folder, shape, dtype):
    image = folder / "frame.png"
    assert cv2.imwrite(str(image), np.zeros(shape, dtype))
    with pytest.raises(ValueError):
        loc._features(image)


def test_cli_fails_closed(folder, capsys, monkeypatch):
    image = folder / "bad.png"
    image.write_bytes(b"not png")
    args = ["--map", str(folder), "--image", str(image), "--mode", "full", "--rig", "mono"]

    def rejects(argv):
        assert loc.main(argv) == 2
        result = json.loads(capsys.readouterr().out)
        assert result["error"]
        assert result["conservative"] == result["verified"]
        assert result["verified"] == {"p": None, "reason": "error"}
        assert result["raw"]["p"] is result["fused"]["p"] is None

    rejects(args[:-2])
    rejects(args)
    monkeypatch.setattr(loc, "REF_COUNT", 1)
    path = folder / "r000.npz"
    path.write_bytes(b"bad archive")
    rejects(args)
    arrays = dict(desc=np.eye(12, 128, dtype=np.float32), points=np.zeros((12, 2)),
                  xyz=np.zeros((12, 3)), structure=np.ones(12, bool))
    arrays["xyz"][0, 0] = np.nan
    np.savez(path, **arrays)
    rejects(args)
    arrays["xyz"][0, 0] = 0
    np.savez(path, **arrays)
    rejects(args)


def test_fusion_wrap_support_and_refusal():
    def candidate(name, yaw, count, median=1.):
        return dict(ref=name, p=[0., 0., 2., yaw, 0., 0.], q=list(range(count)),
                    mask=list(range(count)), inliers=count, median=median, sigma=.1)

    left, right = candidate("r000", 359., 12), candidate("r001", 1., 12)
    fused = loc._fuse([left, right])
    assert fused["support"] == 12
    assert fused["p"][3] == pytest.approx(0.)
    rival = candidate("r002", 90., 9)
    assert loc._raw([left, rival]) == {"p": None, "reason": "ambiguous"}
    assert loc._fuse([left, right, rival])["reason"] == "conflict"
    assert loc._fuse([candidate("r003", 0., 7, 1.5)])["reason"] == "accepted"
    assert loc._fuse([candidate("r003", 0., 7, 1.501)])["reason"] == "weak_singleton"


def test_verified_requires_distinct_references_and_accepted_fusion():
    fused = dict(p=[1., 2., 3., 4., 5., 6.], reason="accepted", refs=["r005", "r005"])
    assert loc._verified(fused) == {"p": None, "reason": "single_reference"}
    assert fused["p"][0] == 1. and fused["reason"] == "accepted"
    fused["refs"].append("r009")
    verified = loc._verified(fused)
    assert verified == {"p": fused["p"], "reason": "accepted"}
    assert verified["p"] is not fused["p"]
    fused["reason"] = "conflict"
    assert loc._verified(fused) == {"p": None, "reason": "conflict"}


def test_conservative_preserves_refusals():
    accepted = dict(p=[0.] * 6, reason="accepted")
    ambiguous = dict(p=None, reason="ambiguous")
    single = dict(p=None, reason="single_reference")
    assert loc._conservative(ambiguous, accepted) == {"p": None, "reason": "raw_ambiguous"}
    assert loc._conservative(accepted, single) == {"p": None, "reason": "verified_single_reference"}
    assert accepted == dict(p=[0.] * 6, reason="accepted")


def test_conservative_horizontal_distance_and_wrapped_yaw():
    raw = dict(p=[0., 0., 1., 359., 2., 3.], reason="accepted")
    verified = dict(p=[.15, .2, 2., 2., 4., 5.], reason="accepted")
    result = loc._conservative(raw, verified)
    assert result == verified and result["p"] is not verified["p"]
    for x, yaw in ((.151, 2.), (.15, 2.001)):
        other = dict(p=[x, .2, 2., yaw, 4., 5.], reason="accepted")
        assert loc._conservative(raw, other) == {"p": None, "reason": "fusion_disagreement"}


def _view(yaw=None, z=0.):
    pose = None if yaw is None else [0., 0., z, yaw, 15., -3.]
    return dict(raw={"p": [0.] * 6}, fused={"p": pose}, verified={"p": None})


def test_heading_first_pair_and_thresholds():
    # 归一化后航向为 358°、2°、358°，首对恰好落在两个闭区间端点上。
    center, plus, minus = _view(358), _view(47, .45), _view(313)
    plus["fused"]["p"][4:] = [-16., 21.]
    checked = loc.headingCheck(center, plus, minus)
    assert checked["pair_deg"] == [0, 45]
    assert checked["p"] == pytest.approx([0., 0., .225, 0.])
    assert checked["pose_order"] == ["x_m", "y_m", "z_m", "yaw_deg"]
    assert loc.headingCheck(center, _view(47.001), minus)["pair_deg"] == [0, -45]
    assert loc.headingCheck(center, _view(47, .451), _view())["reason"] == "inconsistent_views"
    with pytest.raises(ValueError):
        loc.headingCheck(center, plus, _view(np.nan))


def test_heading_missing_center_and_rejection():
    result = loc.headingCheck(_view(), _view(135), _view(45))
    assert result["pair_deg"] == [45, -45]
    assert result["p"] == pytest.approx([0., 0., 0., 90.])
    center = _view(30)
    for plus, minus, reason in [(_view(), _view(), "insufficient_views"),
                                (_view(80), _view(45), "inconsistent_views")]:
        result = loc.headingCheck(center, plus, minus)
        assert result["p"] is None and result["reason"] == reason
        assert center == _view(30)


def test_optional_heading_cli(monkeypatch, capsys):
    calls = []

    class FakeLocalizer:
        def __init__(self, mapDir, mode):
            calls.append(mode)

        def localize(self, image, rig):
            calls.append((image.name, rig))
            return _view({"c.png": 60, "p.png": 110, "m.png": 90}[image.name])

    monkeypatch.setattr(loc, "Localizer", FakeLocalizer)
    args = ["--map", "kp", "--mode", "full", "--rig", "mono", "--image", "c.png"]
    for flag in ("--plus45", "--minus45"):
        assert loc.main([*args, flag, "p.png"]) == 2
        assert json.loads(capsys.readouterr().out)["error"]
    assert not calls
    assert loc.main(args) == 0
    single = json.loads(capsys.readouterr().out)
    assert single == _view(60)
    calls.clear()
    assert loc.main([*args, "--minus45", "m.png", "--plus45", "p.png"]) == 0
    triple = json.loads(capsys.readouterr().out)
    assert calls == ["full", ("c.png", "mono"), ("p.png", "mono"), ("m.png", "mono")]
    assert triple.pop("heading_check")["p"] is None
    assert triple == single
