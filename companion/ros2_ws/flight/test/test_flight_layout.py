"""迁移后的依赖路径与机载导入边界。"""
from hashlib import sha256
from pathlib import Path
import sys

import pytest

FLIGHT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(FLIGHT))
from scripts.relocate_checksums import relocate


def test_checksum_migration(tmp_path):
    old,new = tmp_path/'old',tmp_path/'new'
    new.write_bytes(b'original')
    manifest = tmp_path/'deps'
    digest = sha256(new.read_bytes()).hexdigest()
    original = f'{digest}  {old}\n'
    manifest.write_text(original)
    relocate(manifest,{old:new})
    assert manifest.read_text()==original
    new.write_bytes(b'changed')
    with pytest.raises(ValueError):
        relocate(manifest,{old:new},True)
    assert manifest.read_text()==original
    new.write_bytes(b'original')
    for _ in range(2):
        relocate(manifest,{old:new},True)
    assert manifest.read_text()==f'{digest}  {new}\n'
    backup, = tmp_path.glob('deps.pre-flight-*')
    assert backup.read_text()==original


def test_legacy_station_and_simulation_paths():
    tools = FLIGHT.parent/'tools'
    assert (tools/'rmuc2027_station').samefile(FLIGHT/'rmuc2027_station')
    for name in ('gazebo_render','gazebo_airframe','run_aircraft_motor_sitl','sih_env'):
        assert (FLIGHT/'simulation'/f'{name}.py').samefile(tools/f'{name}.py')
    for name in ('rmuc2027_plates.json','rmuc2027_radar_sim.json'):
        assert (FLIGHT/'assets'/name).is_file()
