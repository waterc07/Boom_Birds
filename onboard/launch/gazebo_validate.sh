#!/usr/bin/env bash
# Gazebo 场景/传感器/评价/启动资产离线校验。只读检查，不启动 Gazebo、PX4、MAVROS 或 bb_onboard，
# 不连接设备、不修改 PX4 参数。若设置 BB_GAZEBO_WORLD / BB_GAZEBO_SENSOR_WORLD，则额外执行 launch preflight。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")" && pwd)"
ONBOARD_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${ONBOARD_DIR}/.." && pwd)"
CONFIG_DIR="${ONBOARD_DIR}/config/scenarios"
GAZEBO_DIR="${ONBOARD_DIR}/simulation/gazebo"
export ONBOARD_DIR REPO_ROOT CONFIG_DIR GAZEBO_DIR

cd "${REPO_ROOT}"

echo "== [1/5] 文件清单与 launch Python 语法 =="
required=(
  "${CONFIG_DIR}/gazebo_sensor_rig.yaml"
  "${CONFIG_DIR}/gazebo_scenes.yaml"
  "${CONFIG_DIR}/gazebo_arena.yaml"
  "${CONFIG_DIR}/gazebo_arena_scenarios.yaml"
  "${CONFIG_DIR}/gazebo_airframes.yaml"
  "${GAZEBO_DIR}/worlds/rmuc2027.sdf"
  "${GAZEBO_DIR}/worlds/rmuc2027_targets.sdf"
  "${GAZEBO_DIR}/config/aircraft_340g.yaml"
  "${SCRIPT_DIR}/gazebo_bridge.yaml"
  "${SCRIPT_DIR}/gazebo_airframe_bridge.yaml.in"
  "${SCRIPT_DIR}/gazebo_foreground_gui.config"
  "${SCRIPT_DIR}/gazebo_server.py"
  "${SCRIPT_DIR}/gazebo_sensor_bench.launch.py"
  "${SCRIPT_DIR}/gazebo_sitl_mission.launch.py"
)
for path in "${required[@]}"; do
  if [[ ! -f "${path}" ]]; then
    echo "MISSING: ${path}" >&2
    exit 1
  fi
done
python3 - <<'PY'
import ast
import os
from pathlib import Path
launch = Path(os.environ['ONBOARD_DIR']) / 'launch'
for name in ('gazebo_server.py', 'gazebo_sensor_bench.launch.py', 'gazebo_sitl_mission.launch.py'):
    ast.parse((launch / name).read_text(encoding='utf-8'), filename=name)
print('launch AST: OK')
PY

echo "== [2/5] YAML / bridge / 真值隔离静态校验 =="
python3 - <<'PY'
import os
from pathlib import Path
try:
    import yaml
except Exception as error:
    raise SystemExit(f'PyYAML unavailable: {error}')
config_dir = Path(os.environ['CONFIG_DIR'])
launch_dir = Path(os.environ['ONBOARD_DIR']) / 'launch'
names = ('gazebo_sensor_rig.yaml', 'gazebo_scenes.yaml', 'gazebo_arena.yaml',
         'gazebo_arena_scenarios.yaml', 'gazebo_airframes.yaml')
loaded = {}
for name in names:
    loaded[name] = yaml.safe_load((config_dir / name).read_text(encoding='utf-8'))
rig = loaded['gazebo_sensor_rig.yaml']
truth_topics = set(rig['isolation']['truth_topics'])
playback_topics = list(rig['isolation']['playback_input_topics'])
assert truth_topics == {'/gazebo/evaluation/odometry', '/gazebo/evaluation/depth'}, truth_topics
assert playback_topics, 'empty playback whitelist'
assert not (truth_topics & set(playback_topics)), 'truth topics leaked into playback whitelist'
scenarios = loaded['gazebo_arena_scenarios.yaml']
assert scenarios['execution_enabled'] is False
assert len(scenarios['cases']) == 10 and scenarios['cases'][0]['id'] == 'S00_static'
arena = loaded['gazebo_arena.yaml']
assert arena['execution_enabled'] is False and arena['world_name'] == 'rmuc2027_arena'
assert loaded['gazebo_scenes.yaml']['scenes']['range_3m']['front_wall_pose_x_m'] == 3.2
assert loaded['gazebo_scenes.yaml']['scenes']['range_5m']['front_wall_pose_x_m'] == 5.0

def check_bridge(path, template=False):
    entries = yaml.safe_load(path.read_text(encoding='utf-8'))
    assert isinstance(entries, list) and entries
    for entry in entries:
        for key in ('gz_topic_name', 'ros_topic_name', 'ros_type_name', 'gz_type_name', 'direction'):
            assert key in entry and entry[key], (path, key)
        assert entry['direction'] == 'GZ_TO_ROS', (path, entry)
    if template:
        text = path.read_text(encoding='utf-8')
        for placeholder in ('@WORLD@', '@AIRCRAFT@'):
            assert placeholder in text, (path, placeholder)
    return entries

bridge = check_bridge(launch_dir / 'gazebo_bridge.yaml')
template = check_bridge(launch_dir / 'gazebo_airframe_bridge.yaml.in', template=True)
main_truth = {e['ros_topic_name'] for e in bridge if e['ros_topic_name'] in truth_topics}
assert main_truth == truth_topics, main_truth
for entry in bridge:
    if entry['ros_topic_name'] in truth_topics:
        assert entry['gz_topic_name'] in ('/gz/bb/truth', '/gz/bb/depth/image'), entry
assert not ({e['ros_topic_name'] for e in template} & truth_topics), 'airframe bridge must not publish truth'
# 真值/输入话题枚举与 C++ 隔离常量保持一致（矩阵测试常量）。
assert '/gazebo/evaluation/odometry' in truth_topics and '/gazebo/evaluation/depth' in truth_topics
print('YAML + bridge + truth isolation: OK')
PY

echo "== [3/5] SDF 离线校验（gz sdf -k，仅解析，不启动仿真） =="
ROS_SETUP=/opt/ros/jazzy/setup.bash
if [[ -f "${ROS_SETUP}" ]]; then
  # ROS setup.bash 引用未定义变量；在 set -u 下需临时关闭 nounset。
  # shellcheck disable=SC1090
  set +u
  source "${ROS_SETUP}"
  set -u
fi
GZ_BIN=""
if [[ -x /usr/bin/gz ]]; then GZ_BIN=/usr/bin/gz; elif command -v gz >/dev/null 2>&1; then GZ_BIN="$(command -v gz)"; fi
if [[ -z "${GZ_BIN}" ]]; then
  echo "SKIPPED: 未找到 gz；无法执行 SDF 离线校验"
else
  # ROS Jazzy setup.bash 会把 GZ_CONFIG_PATH 指向 vendor 目录，导致系统 gz 无可用命令；
  # 本机系统 Gazebo 配置位于 /usr/share/gz，校验时显式覆盖（与旧 run_gazebo/session 一致）。
  if [[ -d /usr/share/gz ]]; then
    export GZ_CONFIG_PATH=/usr/share/gz
  fi
  OLD_MODELS="${REPO_ROOT}/companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models"
  PX4_DIR="${BOOM_BIRDS_PX4_DIR:-/home/waterc/workspace/PX4-Autopilot}"
  PX4_MODELS="${PX4_DIR}/Tools/simulation/gz/models"
  export SDF_PATH="${OLD_MODELS}:${PX4_MODELS}"
  export GZ_SIM_RESOURCE_PATH="${SDF_PATH}"
  for world in "${GAZEBO_DIR}/worlds/rmuc2027.sdf" "${GAZEBO_DIR}/worlds/rmuc2027_targets.sdf"; do
    log="$(mktemp /tmp/bb-gazebo-sdf-XXXXXX.log)"
    if "${GZ_BIN}" sdf -k "${world}" >"${log}" 2>&1 && grep -q "Valid" "${log}"; then
      echo "SDF Valid: ${world}"
    else
      echo "SDF INVALID: ${world}" >&2
      cat "${log}" >&2
      rm -f "${log}"
      exit 1
    fi
    rm -f "${log}"
  done
fi

echo "== [4/5] ROS 2 launch 参数声明校验（--show-args，不执行进程） =="
if command -v ros2 >/dev/null 2>&1; then
  for launch_file in "${SCRIPT_DIR}/gazebo_sensor_bench.launch.py" "${SCRIPT_DIR}/gazebo_sitl_mission.launch.py"; do
    log="$(mktemp /tmp/bb-gazebo-launch-XXXXXX.log)"
    if ! timeout 30 ros2 launch "${launch_file}" --show-args >"${log}" 2>&1; then
      echo "launch --show-args FAILED: ${launch_file}" >&2
      cat "${log}" >&2
      rm -f "${log}"
      exit 1
    fi
    grep -q "Arguments (pass arguments" "${log}" || { echo "launch --show-args output malformed" >&2; exit 1; }
    echo "launch args: OK ${launch_file}"
    rm -f "${log}"
  done
else
  echo "SKIPPED: ros2 未安装；只完成 Python AST/YAML/SDF 校验"
fi

echo "== [5/5] 环境事实（只读探测，不启动进程） =="
if [[ -n "${GZ_BIN}" ]]; then
  echo "gz: ${GZ_BIN} ($("${GZ_BIN}" sim --versions 2>/dev/null | head -1))"
else
  echo "gz: MISSING"
fi
PX4_DIR="${BOOM_BIRDS_PX4_DIR:-/home/waterc/workspace/PX4-Autopilot}"
if [[ -x "${PX4_DIR}/build/px4_sitl_default/bin/px4" ]]; then
  echo "PX4 SITL binary: ${PX4_DIR}/build/px4_sitl_default/bin/px4 (git $(git -C "${PX4_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown))"
else
  echo "PX4 SITL binary: MISSING (${PX4_DIR})"
fi
if command -v ros2 >/dev/null 2>&1; then
  echo "ROS 2 packages: $(ros2 pkg list 2>/dev/null | grep -E '^(ros_gz_bridge|ros_gz_image|ros_gz_interfaces|mavros|mavros_msgs)$' | tr '\n' ' ')"
  if ros2 pkg prefix ros_gz_sim >/dev/null 2>&1; then echo "ros_gz_sim: present"; else echo "ros_gz_sim: MISSING（直接使用 gz sim + ros_gz_bridge）"; fi
fi

if [[ -n "${BB_GAZEBO_SENSOR_WORLD:-}" ]]; then
  echo "== 额外 preflight: gazebo_sensor_bench（world=${BB_GAZEBO_SENSOR_WORLD}） =="
  if command -v ros2 >/dev/null 2>&1; then
    timeout 40 ros2 launch "${SCRIPT_DIR}/gazebo_sensor_bench.launch.py" world:="${BB_GAZEBO_SENSOR_WORLD}" preflight_only:=true 2>&1 | tail -4
  fi
fi
if [[ -n "${BB_GAZEBO_WORLD:-}" ]]; then
  echo "== 额外 preflight: gazebo_sitl_mission（world=${BB_GAZEBO_WORLD}） =="
  if command -v ros2 >/dev/null 2>&1; then
    timeout 60 ros2 launch "${SCRIPT_DIR}/gazebo_sitl_mission.launch.py" world:="${BB_GAZEBO_WORLD}" output_dir:="/tmp/bb-gazebo-preflight-$$" preflight_only:=true 2>&1 | tail -4
  fi
fi

echo "gazebo assets validation: PASS（未启动 Gazebo/PX4/MAVROS/bb_onboard；完整实跑见 README 未验证项）"
