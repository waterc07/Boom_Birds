"""Gazebo 模型路径、FLU 安装位置与当前运行目录的机型识别。"""

import json
import sys
import math
from pathlib import Path

import yaml


SIM = Path(__file__).resolve().parents[2] / "src/boom_birds_sim"
TEMPLATE = SIM / "config/aircraft_340g.yaml"
sys.path.insert(0, str(SIM.parents[1] / "flight"))
from config.runtime import resource

ASSETS = {name: resource(name) for name in ("175g", "340g")}
MODEL_NAMES = tuple("aircraft_" + label for label in ASSETS)


def addAirframeOptions(parser):
    parser.add_argument("--airframe", choices=tuple(ASSETS), default="175g")
    parser.add_argument("--assets", type=Path, help="model export root containing models/")
    parser.add_argument("--config", type=Path, default=TEMPLATE,
                        help="camera intrinsics and scene template")


def xyz(values):
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError("expected a finite FLU position in metres")
    return list(values)


def loadAirframe(args):
    assets = (args.assets or ASSETS[args.airframe]).resolve(strict=True)
    aircraft = "aircraft_" + args.airframe
    path = assets / "models" / (aircraft + "_collision")
    if not (path / "model.sdf").is_file():
        raise FileNotFoundError(f"Missing {path}/model.sdf for --airframe {args.airframe}")
    config = yaml.safe_load(args.config.read_text())
    config["aircraft_name"] = aircraft
    if args.airframe == "175g":
        dynamics = json.loads((assets / "dynamics.json").read_text())
        sensors = dynamics["sensors_flu_m"]
        left, right = xyz(sensors["front_left"]), xyz(sensors["front_right"])
        if any(abs(left[i] - right[i]) > 1.e-8 for i in (0, 2)) or left[1] <= right[1]:
            raise ValueError("expected rectified front cameras on the FLU y axis")
        config["stereo"].update(center_m=[(a+b)/2 for a,b in zip(left, right)],
                                baseline_m=left[1]-right[1])
        module = config["flow_ranging_module"]
        for device, key in ((config["downward"], "down"), (module["optical_flow"], "flow"),
                            (module["rangefinder"], "range")):
            device["pose"][:3] = xyz(sensors[key])
        module.pop("housing_center_m", None)
        module.pop("housing_size_m", None)
        config["dynamics"] = dynamics
    return assets, path, config


def runConfig(runDirectory):
    """旧 Task 运行目录未导出配置时使用 340 g 的原始模板。"""
    path = Path(runDirectory) / "aircraft-config.yaml"
    config = yaml.safe_load((path if path.is_file() else TEMPLATE).read_text())
    name = config.setdefault("aircraft_name", "aircraft_340g")
    if name not in MODEL_NAMES:
        raise ValueError(f"Unknown Gazebo airframe: {name}")
    return config
