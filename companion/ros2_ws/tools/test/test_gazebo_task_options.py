"""只验证任务选择、场景隔离和原地悬停配置。"""
import argparse
from pathlib import Path
import sys

import pytest
import yaml

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from gazebo_task_options import TASK_DIRECTORY, TASK_PROFILES, addTaskOption, checkHoverConfig, checkScene


def test_hover_has_no_route():
    assert TASK_PROFILES["hover"] == "1"
    config = TASK_DIRECTORY / "tag_takeoff_land.yaml"
    task = yaml.safe_load(config.read_text())
    assert [step["action"] for step in task["steps"]] == ["hold", "land"]
    assert task["steps"][0]["duration_s"] > 0


def test_retired_id_is_not_an_alias():
    parser = argparse.ArgumentParser()
    addTaskOption(parser)
    assert parser.parse_args([]).task == "1"
    assert parser.parse_args(["--task", "hover"]).task == "hover"
    with pytest.raises(SystemExit) as exc:
        parser.parse_args(["--task", "4"])
    assert exc.value.code == 2


@pytest.mark.parametrize("marker", ["4", "1", "2", "3", "", None])
def test_hover_rejects_unrelated_sessions(tmp_path, marker):
    if marker is not None:
        (tmp_path / "task-number").write_text(marker)
    with pytest.raises(ValueError):
        checkScene(tmp_path, "hover")


def test_scene_identity(tmp_path):
    checkScene(tmp_path, "1")
    for task in TASK_PROFILES:
        (tmp_path / "task-number").write_text(task)
        checkScene(tmp_path, task)


@pytest.mark.parametrize("change", ["extra_step", "missing_land", "empty", "other_task"])
def test_hover_rejects_changed_profile(tmp_path, change):
    task = yaml.safe_load((TASK_DIRECTORY / "tag_takeoff_land.yaml").read_text())
    if change == "extra_step":
        task["steps"].insert(1, {"action": "move"})
    elif change == "missing_land":
        task["steps"].pop()
    elif change == "empty":
        task = None
    else:
        task["name"] = "other"
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(task))
    with pytest.raises(ValueError):
        checkHoverConfig(path)
