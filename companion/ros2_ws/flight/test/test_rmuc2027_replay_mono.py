"""离线单目输入契约和断流分段。实际 OpenVINS 回放另存逐帧状态。"""
import csv
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import rmuc2027_replay_mono as replay


@pytest.fixture
def sequence(tmp_path):
    (tmp_path / "a.png").touch()
    (tmp_path / "frames.csv").write_text("t,file,x,y,z\n0,a.png,44,11,2\n0.066666667,a.png,45,12,3\n")
    (tmp_path / "imu.csv").write_text(
        "t,wx,wy,wz,ax,ay,az\n0,0,0,0,0,0,9.8\n0.0033333333,0,0,0,0,0,9.8\n"
        "0.0666666667,0,0,0,0,0,9.8\n"
    )
    return tmp_path


def test_sync_uses_only_sensor_data(sequence):
    events = replay.prepareEvents(sequence)
    assert [kind for _, kind, _ in events] == ["I", "C", "I", "I", "C"]
    assert events[-1][0] == events[-2][0] == 0.066666667
    assert events[1][-1] == events[-1][-1] == str(sequence / "a.png")
    assert events[0][-1] == "0.0 0.0 0.0 0.0 0.0 9.8"


@pytest.mark.parametrize("replacement", ["0.066", "0", "nan"])
def test_async_or_invalid_imu_rejected(sequence, replacement):
    path = sequence / "imu.csv"
    path.write_text(path.read_text().replace("0.0666666667", replacement))
    with pytest.raises(ValueError):
        replay.prepareEvents(sequence)


def test_nonfinite_imu_rejected(sequence):
    path = sequence / "imu.csv"
    path.write_text(path.read_text().replace("9.8", "nan"))
    with pytest.raises(ValueError):
        replay.prepareEvents(sequence)


def test_reset_uses_actual_timestamp_gap():
    events = [(i / 10, kind, "") for i in range(21) for kind in ("I", "C")]
    before, after = replay.splitEvents(events, (0.5, 1.5))
    assert before == events[:10]
    assert after == events[30:]
    assert replay.splitEvents(before + after) == [before, after]
    assert len(replay.splitEvents(events, (0.5, 0.7))) == 1
    with pytest.raises(ValueError):
        replay.splitEvents(events, (1.5, 1.5))


def test_only_fresh_poses_published(sequence, monkeypatch):
    def fakeRunner(command, **kwargs):
        assert "44,11" not in kwargs["input"]
        Path(command[2]).write_text(
            "t,initialized,updates,fresh,x,y,z,qx,qy,qz,qw,yaw\n"
            "0,1,0,0,0,0,0,0,0,0,1,0\n"
            "0.066666667,1,1,1,1,0,0,0,0,0,1,0\n"
        )
    monkeypatch.setattr(replay.subprocess, "run", fakeRunner)
    output = sequence / "replay"
    replay.replay(sequence / "a.png", sequence / "config", sequence, output)
    with (output / "poses.csv").open() as file:
        poses = list(csv.DictReader(file))
    assert len(poses) == 1
    assert poses[0]["t"] == "0.066666667" and poses[0]["epoch"] == "0"


def test_stale_reset_processes_each_sample_once(sequence, monkeypatch):
    (sequence / "frames.csv").write_text("t,file\n0,a.png\n0.4,a.png\n0.6,a.png\n0.8,a.png\n")
    (sequence / "imu.csv").write_text("t,wx,wy,wz,ax,ay,az\n" + "".join(
        f"{t},0,0,0,0,0,9.8\n" for t in (0, 0.4, 0.6, 0.75, 0.8)))
    calls = []

    def fakeRunner(command, **kwargs):
        assert command[-1] == "--reset-on-stale"
        calls.append(kwargs["input"])
        header = "t,initialized,updates,age,fresh,x,y,z,qx,qy,qz,qw,yaw\n"
        lines = ("0,1,1,0,1,0,0,0,0,0,0,1,0\n"
                 "0.4,1,1,0.4,1,1,0,0,0,0,0,1,0\n"
                 "0.6,1,1,0.6,0,2,0,0,0,0,0,1,0\n")
        if len(calls) == 2:
            lines = "0.8,1,1,0,1,0,0,0,0,0,0,1,0\n"
        Path(command[2]).write_text(header + lines)

    monkeypatch.setattr(replay.subprocess, "run", fakeRunner)
    output = sequence / "replay"
    replay.replay(sequence / "a.png", sequence / "config", sequence, output, resetOnStale=True)
    assert len(calls) == 2 and calls[1].startswith("I 0.75 ")
    with (output / "poses.csv").open() as file:
        poses = list(csv.DictReader(file))
    assert [(row["t"], row["epoch"]) for row in poses] == [("0", "0"), ("0.4", "0"), ("0.8", "1")]


def test_incomplete_epoch_is_not_silent_reset(sequence, monkeypatch):
    def fakeRunner(command, **kwargs):
        Path(command[2]).write_text("t,initialized,updates,age,fresh\n0,1,0,-1,0\n")

    monkeypatch.setattr(replay.subprocess, "run", fakeRunner)
    output = sequence / "replay"
    with pytest.raises(RuntimeError):
        replay.replay(sequence / "a.png", sequence / "config", sequence, output, resetOnStale=True)
    assert not (output / "poses.csv").exists()
