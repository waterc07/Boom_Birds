"""飞行台中止诊断。仅用中止帧的导航观测年龄归因。"""
import json
from pathlib import Path
import shutil
import subprocess

import pytest


@pytest.fixture(scope='module')
def diagnostics():
    if not shutil.which('node'):
        pytest.skip('web diagnosis checks require Node.js')
    path=Path(__file__).resolve().parents[1]/'rmuc2027_station/public/abort.js'
    code=path.read_text()+"""
function stop(code,row={},mission={fault:0},extra=[]){
  const events=[[12,'out','3'],...extra,[15,'abort',code]];
  return abortInfo({events,mission},[{stage:'abort',t:15,...row}]);
}
const waypoint='waypoint_aiding_lost';
const lost='flow_or_range_lost';
console.log(JSON.stringify({
  alt:stop(waypoint,{last_alt:.674,last_flow:0,last_coupled:.048,last_fix:1.004,vio_ok:1}),
  fault:stop(lost,{last_alt:.676,last_flow:0,last_coupled:.36,vio_ok:0},{fault:3},[[13,'vio_off','']]),
  flow:stop(lost,{last_flow:.43,last_alt:.65}),
  both:stop(lost,{last_flow:.43,last_alt:.66}),
  none:stop(waypoint,{last_flow:.44,last_coupled:.26,last_fix:.26}),
  aided:stop(waypoint,{last_flow:.44,last_coupled:.1,last_fix:.26}),
  stale:stop(lost,{t:14,last_alt:1.2}),
  missing:abortInfo({summary:{abort_reason:'return_aiding_lost'}},[]),
  imu:stop('imu_age',{last_alt:.66}),
  vio:stop('initial_vio_missing',{last_flow:.43,last_alt:.66}),
  complete:abortInfo({events:[[15,'complete','']]},[])
}));
"""
    return json.loads(subprocess.check_output(['node','--input-type=module','-e',code],text=True))


def test_height_expired_with_healthy_vio(diagnostics):
    stop=diagnostics['alt']
    assert stop['reason']=='高度更新超时'
    assert all(s in stop['detail'] for s in ('航点 3','高度 674 ms','VIO 融合 48 ms','中止时 VIO 可用','未启用故障注入'))


def test_planned_outage_does_not_mask_height_timeout(diagnostics):
    stop=diagnostics['fault']
    assert stop['reason']=='高度更新超时'
    assert '已注入 VIO 断流' in stop['detail'] and '未通过融合判定' in stop['detail']


def test_distinguish_flow_and_horizontal_aids(diagnostics):
    assert diagnostics['flow']['reason']=='光流更新超时'
    assert diagnostics['both']['reason']=='高度和光流更新超时'
    assert diagnostics['none']['reason']=='光流超时且水平辅助不足'
    assert diagnostics['aided']['reason']=='航点辅助定位中断'


def test_only_use_abort_frame_or_explicit_cause(diagnostics):
    assert diagnostics['stale']['reason']=='光流或高度更新超时'
    assert diagnostics['missing']['reason']=='返航辅助定位中断'
    assert diagnostics['imu']['reason']=='IMU 数据过期'
    assert diagnostics['vio']['reason']=='起飞时 VIO 未就绪'
    assert diagnostics['complete'] is None
