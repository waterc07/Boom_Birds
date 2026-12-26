"""本机 Gazebo 场景标识与已有任务配置的对应关系。"""
from pathlib import Path

import yaml


TASK_DIRECTORY = Path(__file__).resolve().parents[2] / "src/boom_birds_bringup/config/flight_tasks"
TASK_PROFILES = {"1": "1", "2": "2", "3": "3", "hover": "1"}


def addTaskOption(parser):
    parser.add_argument("--task", choices=tuple(TASK_PROFILES), default="1",
                        help="hover uses the stationary Task 1 hold and landing sequence")


def checkScene(directory: Path, task: str):
    marker = directory / "task-number"
    prepared = marker.read_text().strip() if marker.exists() else "1"
    if prepared not in TASK_PROFILES or task != prepared:
        raise ValueError(f"Gazebo scene was prepared for Task {prepared}")
    if task == "hover":
        checkHoverConfig(TASK_DIRECTORY / "tag_takeoff_land.yaml")


def checkHoverConfig(path: Path):
    """任务 1 配置改动后，禁止 hover 静默继承额外航段。"""
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    expected = [
        {"action": "hold", "duration_s": 1, "require_tag": True},
        {"action": "land"},
    ]
    if not isinstance(config, dict) or config.get("name") != "tag_takeoff_land":
        raise ValueError("hover requires the stationary Task 1 profile")
    if config.get("steps") != expected:
        raise ValueError("hover requires a one-second hold followed by landing")
