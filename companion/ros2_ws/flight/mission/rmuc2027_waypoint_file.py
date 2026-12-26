"""读取本机仿真航点文件。机载 JSON 包使用 readRoute。"""
import json
import math
from pathlib import Path
from mission.rmuc2027_plan import MAX_SPEED as MAX_WP_SPEED, MIN_AGL, MIN_HEIGHT


def number(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"expected a finite number in [{low}, {high}]")
    return float(value)


def loadPlan(path):
    path = Path(path)
    if not path.is_absolute() or not path.is_file() or path.stat().st_size > 65536:
        raise ValueError("expected an absolute path to a waypoint JSON file")
    plan = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(plan, dict) or not isinstance(plan.get("name"), str):
        raise ValueError("missing mission name")
    points, fault = plan.get("points"), plan.get("fault")
    if not isinstance(points, list) or not 1 <= len(points) <= 12:
        raise ValueError("expected 1 to 12 points")
    if type(fault) is not int or not 0 <= fault <= len(points):
        raise ValueError("fault must be 0 or a 1-based waypoint index")
    if "observe" in plan or "tmf_size" in plan or "team" in plan or "radar_board" in plan:
        from mission.rmuc2027_plan import validate_plan
        return validate_plan(plan)
    clean = []
    for p in points:
        if not isinstance(p, dict):
            raise ValueError("expected waypoint object")
        clean.append(dict(x=number(p.get("x"), -math.inf, math.inf),
                          y=number(p.get("y"), -math.inf, math.inf),
                          h=number(p.get("h"), MIN_HEIGHT if clean else MIN_AGL, .85),
                          speed=number(p.get("speed"), .5, MAX_WP_SPEED),
                          hold=number(p.get("hold"), 0., 5.)))
        if p.get("yaw") is not None:
            clean[-1]["yaw"] = number(p["yaw"], -360., 360.)
    result = dict(name=plan["name"], points=clean, fault=fault, gap=number(plan.get("gap"), .25, 6.))
    if "moving" in plan or any(p["h"]<MIN_AGL for p in clean):
        from mission.rmuc2027_plan import validate_plan
        return validate_plan(plan)
    if plan.get("obstacle") is True:
        result["obstacle"] = True
    return result
