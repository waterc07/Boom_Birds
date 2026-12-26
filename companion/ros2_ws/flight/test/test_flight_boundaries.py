"""脱机路径、旧入口和模块依赖。"""
import ast
import json
from pathlib import Path
import subprocess
import sys

import pytest


FLIGHT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FLIGHT))


@pytest.mark.parametrize('package', ['control', 'mission', 'navigation', 'onboard', 'perception', 'maps', 'planning'])
def test_no_station_import(package):
    for file in (FLIGHT / package).rglob('*.py'):
        if file.name.startswith('test_'):
            continue
        for node in ast.walk(ast.parse(file.read_text())):
            if isinstance(node, ast.ImportFrom):
                modules = [node.module or '']
            elif isinstance(node, ast.Import):
                modules = [x.name for x in node.names]
            else:
                continue
            for name in modules:
                assert name.split('.')[0] not in {'rmuc2027_station', 'mission_plan', 'flat_plan'}, (file, node.lineno)


def test_station_forwards_existing_objects():
    from evaluation import score_plan
    from mission import rmuc2027_flat_plan, rmuc2027_plan
    from rmuc2027_station import mission_plan, flat_plan
    from rmuc2027_station import score_plan as oldScore
    from simulation.airframes import rmuc2027_airframe175
    from simulation import rmuc2027_airframe175 as oldAirframe
    assert mission_plan is rmuc2027_plan
    assert flat_plan.preview is rmuc2027_flat_plan.preview
    assert oldScore is score_plan
    assert oldAirframe is rmuc2027_airframe175
    for name in ('ego', 'ego_full'):
        assert (FLIGHT / 'planning' / name).samefile(FLIGHT / 'rmuc2027_station' / name)


def test_runtime_overrides(tmp_path, monkeypatch):
    from config import runtime
    path = tmp_path / 'paths.json'
    local = str(tmp_path / 'test space')
    monkeypatch.setenv('BB_FLIGHT_PATHS', str(path))
    monkeypatch.setenv('BB_BUILD_ROOT', str(tmp_path))
    path.write_text(json.dumps({'ego': local}))
    args = [sys.executable, '-Bs', str(FLIGHT / 'config/runtime.py'), 'ego', 'runtime']
    assert subprocess.check_output(args, text=True).splitlines() == [local, str(tmp_path / 'runtime')]
    for invalid in ({'unknown': local}, {'ego': 'relative'}, {'ego': local + '\nextra'}):
        path.write_text(json.dumps(invalid))
        with pytest.raises(ValueError):
            runtime.loadPaths()


def test_tools_compatibility():
    tools = FLIGHT.parent / 'tools'
    for file in tools.iterdir():
        if file.is_symlink():
            assert file.exists(), file
    for name in ('build_all.sh', 'activate_python_env.sh', 'build_runtime.sh'):
        assert (tools / name).samefile(tools / 'build' / name)
    for name in ('test1_takeoff_land.sh', 'test2_return_turn.sh', 'test3_forward_land.sh'):
        assert (tools / name).samefile(tools / 'hardware' / name)
