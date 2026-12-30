# 27UC、空地与机载航点入口

> **迁移期说明（2026-12-29，D-108）**：本目录是旧 Python 机载入口（迁移基线，保留）。C++20 重写目标在 [onboard/](../../../onboard/README.md)，当前只完成速度控制主线/TMF/会话/自研仿真回放/下视 Tag 子集，**未切换部署、未删除本目录**；进度与开放项见 [交付说明](../../../docs/REFACTOR_DELIVERY.md) 与 [迁移映射](../../../onboard/docs/MIGRATION.md)。

从仓库根目录执行 `bash companion/ros2_ws/flight/rmuc2027_station/station.sh check` 检查网页服务。启动和复飞命令见[上位机说明](rmuc2027_station/README.md)。

## 机载航点计算

Gazebo 和机载端按场地调用同一份 [FlatFlight.cycle 或 WaypointFlight.cycle](navigation/rmuc2027_flight.py)。网页导出 route.v1，安装标定单独保存。两场地必须配置己方[共面双板](rmuc2027_station/README.md#己方雷达双板)。空地训练目标仍可为空。

加载 ROS 2 Jazzy 和 bringup 安装环境后运行。输出目录必须不存在。

```bash
ros2 run boom_birds_bringup waypoint_flight --route route.json --profile replay.json --replay frames.jsonl --out replay-out
ros2 run boom_birds_bringup waypoint_flight --route route.json --profile measured.json --ros --frames 100 --out ros-out
```

- [标定 JSON](onboard/rmuc2027_profile.py) 的 terrain 为 flat 或 27uc，source 回放用 replay，ROS 用 surveyed。填写 hover、ground_m、front_flu_m、sensors_flu_m。空地 radar 含 team、source、face_center_m、inward_deg，须与航线一致。27UC 另需机位、雷达测绘文件 radar_survey、地图 survey_npz、边线 segments_npz、ToF 外参、EGO 构建目录及 OpenVINS 程序和配置。外部文件用绝对路径。仿真板位不能代替实测。
- [ROS 输入](onboard/rmuc2027_ros.py) 使用 /mavros/state、/mavros/extended_state、/mavros/imu/data 和 /boom_birds 下的 imu、platform/range、flow_frd、front_rect。按 flow_frd 的 OpticalFlowRad 时间戳推进，FRD 积分角流与陀螺同窗。前视为校正后的 640×480 RGB8。27UC 另订阅 down_rect 与 tmf_slant_mm。回放字段见 [replayFrames](onboard/rmuc2027_stream.py)。
- 检查 candidates.jsonl 和 radar.jsonl。未解锁或未进入 Offboard 时不生成控制候选。上述两条命令均不发布控制指令。传感器驱动、时间同步、机载 EGO 和 VIO 依赖尚未在 Pi 验证。故障注入和撞击任务限仿真。

### 航点会话

空地和 27UC 的 [FlightSession](navigation/rmuc2027_session.py) 每架次创建一次。查看输出目录的 `session.jsonl`，27UC 仿真在 `WP/` 下。各行记录变化时的 `state`、`phase`、`reason` 和最近接收的时间戳 `stamp`。`candidates.jsonl` 另保留原任务 `stage`。

- `WAITING` 收到已解锁且处于 Offboard 的回读后进入 `EXECUTING`。27UC 制动、稳机和重定位期间为 `RECOVERING`，恢复条件由导航模块判断。
- `LANDING` 后，空地检测到近地接触、27UC 进入 `cut` 时转 `WAIT_DISARM`。只有此时收到已接地且解除武装才进入 `COMPLETE`。ROS 和仿真使用 1.5 s 内的接地回读。离线帧加布尔字段 `landed`，旧录包缺此字段时仍可回放，在等待上锁阶段解除武装会报 `landing_unconfirmed`。
- 遥测间隔超过 150 ms、时间戳不递增、执行中退出 Offboard、提前上锁或任务中止均进入 `FAULT_LATCHED`。两个终态都停止生成候选，后续数据恢复也不能重开本次会话。

基础 Tag 通过 [flight_session.py](../src/boom_birds_bringup/boom_birds_bringup/flight_session.py) 引用同一实现。预流、任务阶段和平台交接由 Tag 节点管理，状态见 [Tag 任务诊断](../src/boom_birds_bringup/README.md)。Tag 使用自身的飞控状态时效和启动周期检查。

### MAVROS 姿态输出

- 仅 `--ros` 可加 `--publish-to FCU_URL`。地址须与本机 MAVROS 的 fcu_url 一致，目标系统和组件均为 1。非回环地址另需 `--allow-hardware`。发送模式禁止帧数上限、ROS 参数重映射和模拟时钟。程序不切模式、不解锁、不修改飞控或 MAVROS 参数。
- [输出检查](onboard/rmuc2027_output.py)要求 PX4 心跳、地面状态、实时传感器和独占控制出口。核验 /mavros/setpoint_raw 的 thrust_scaling 为 1，姿态话题恰有一个发布者和一个订阅者，原始局部位置话题无发布者。不可与基础任务控制节点同时运行。
- 未解锁时沿用当前局部航向发零推力。预发送至少 2 s 后，原始心跳与 /mavros/state 均确认解锁及 Offboard 才发布飞行目标。PX4 的 NED/FRD 四元数转为 ENU/FLU 后送给 [MAVROS 后端](../src/boom_birds_control/boom_birds_control/mavros_backend.py)。偏航前馈有效时 mask 为 3，否则为 7。
- 光流中断超过 150 ms、必需图像或分区帧超过 350 ms、参考系重置、丢失控制权或后端拒发后不自动恢复。停止发布不保证自动降落，失联动作由 [PX4 Offboard 配置](https://docs.px4.io/main/en/flight_modes/offboard)决定。candidates.jsonl 只证明计算结果，发布和接收需另查。
- 图像默认使用 sensor_data QoS。前视、下视发布端均支持 reliable 时可加 `--reliable-images`，接收队列深度为 1。WSL 彩色图像测试曾因丢帧停发，详见[隔离验证](../../../docs/history/STATUS_2026-12.md#2026-12-26-航点姿态出口)。

## 代码入口

| 环节 | 实现 |
| --- | --- |
| 网页端 | [HTTP](rmuc2027_station/server.py) · [任务进程与文件锁](rmuc2027_station/jobs.py) · [记录读取](rmuc2027_station/records.py) · [前端](rmuc2027_station/public/) |
| 任务输入 | [route.v1](mission/rmuc2027_route.py) · [27UC 校验](mission/rmuc2027_plan.py) · [空地校验与预演](mission/rmuc2027_flat_plan.py) · [仿真任务文件](mission/rmuc2027_waypoint_file.py) |
| 航点 | [状态机](mission/rmuc2027_waypoints.py) · [航段与航向](mission/rmuc2027_leg.py) · [进近与返航](mission/rmuc2027_return_path.py) |
| 地图与规划 | [CAD 净空](maps/rmuc2027_clearance.py) · [回波地图](navigation/rmuc2027_echo_map.py) · [轨迹时序](navigation/rmuc2027_path_timing.py) · [EGO 调度](navigation/rmuc2027_dynamic.py) · [规划器桥接](planning/ego_full/README.md) |
| 感知与导航 | [感知](perception/) · [图像与地图融合](navigation/rmuc2027_fusion.py) · [27UC 导航周期](navigation/rmuc2027_navigation.py) · [空地导航](navigation/rmuc2027_flat_navigation.py) |
| 控制与机载航点 | [FlightCore 和 px4Target](control/rmuc2027_flight_core.py) · [机载输入与候选指令](onboard/rmuc2027_onboard.py) · [ROS 订阅](onboard/rmuc2027_ros.py) · [姿态输出](onboard/rmuc2027_output.py) · [ToF 帧](perception/rmuc2027_tof_input.py) |
| 仿真 | [27UC 入口](scripts/rmuc2027_braking.py) · [空地入口](simulation/gazebo/flat_flight.py) · [Gazebo](simulation/gazebo/) · [SIH](simulation/sih/) · [机体](simulation/airframes/) · [传感器](simulation/sensors/) · [场地](simulation/worlds/) |
| 评估 | [评分入口](evaluation/score_plan.py) · [航迹统计](evaluation/rmuc2027_visits.py) · [移动障碍](evaluation/rmuc2027_moving.py) · [判定](evaluation/rmuc2027_verdict.py) |

网页与机载共用 `boom-birds.route.v1`。机载调用 `offlineNavigation` 时由调用方传入测绘、标定和传感器数据。驱动、控制权交接和指令发送留在调用方。仿真负责故障注入和真值记录，评分只读取已完成的航次。关闭图像记录时，前视处理不加载叠图模块。

以 `flight/` 为 Python 导入根。部署与验收见[状态表](../../../docs/STATUS.md#实现默认入口部署与验收)。ROS 2 双目与基础任务入口见 [bringup](../src/boom_birds_bringup/README.md)。

## 运行配置

- [机型](config/airframes/)记录仿真模型路径与机型常量。[场地](config/environments/)记录 27UC 高度参考和空地输入范围。[传感器](config/sensors/simulation.json)只用于仿真误差。
- [runtime.json](config/runtime.json) 的相对路径以 `~/workspace/Boom_Birds-local/` 为根。`BB_BUILD_ROOT` 替换其中的 `bb_build` 目录。`BB_FLIGHT_PATHS` 可指向仓库外的 JSON 绝对路径，按键覆盖为本机绝对路径，例如 `{"gpu":"/mnt/sim/gpu","175g":"/mnt/sim/aircraft"}`。已锁定的历史批次仍按原清单复飞。
- 在仓库根运行 `python3 -Bs companion/ros2_ws/flight/config/runtime.py vision gpu ego 175g` 查看解析结果。该命令不检查文件内容。仿真启动时仍校验 `dependencies.sha256` 和对应的 `ready` 文件。

## 兼容与测试

[scripts](scripts/) 放运行和构建入口，[evaluation](evaluation/) 放评估、回放和评分，[native](native/) 放 C++ 源码，[assets](assets/) 放停机板、雷达配置和评分模板。使用 WSL 原生 Git 检出，保留符号链接。仿真复用 [tools](../tools/) 的通用脚本。旧的 `tools/rmuc2027_station` 链接兼容 Windows 快捷方式，`tools/rmuc2027_return.py` 为旧的净空审计提供 Terrain。

从仓库根目录检查入口，以下命令不启动飞行。

```bash
F=companion/ros2_ws/flight
export PYTHONPATH="$PWD/$F:$PWD/companion/ros2_ws/.venv/lib/python3.12/site-packages"
python3 -Bs -m scripts.rmuc2027_braking --help
python3 -Bs -c 'from onboard.rmuc2027_onboard import offlineNavigation'
```

旧版 `Boom_Birds-local` 批次升级时，先运行 `python3 "$F/scripts/relocate_checksums.py"` 检查旧路径。加 `--apply` 备份并更新清单。两份历史 Python 依赖指向同哈希的 fast_source 快照，ray.so 的源码指向 native。校验值不匹配时停止。新检出仍需本机的场地、VIO、PX4 和 Gazebo 构建产物。

轻量检查运行 `bash companion/ros2_ws/flight/scripts/test_portable.sh`，需要 Python 依赖和 Node.js，无需历史航次、PX4 进程或 OpenVINS 构建。

完整回归需本地 ROS 2 Jazzy、OpenVINS 构建和一架 175 g 航次的配置。用实际航次的绝对路径替换 `$run`。

```bash
BB_SEED_CONFIG="$run/WP/config/estimator_config.yaml" bash companion/ros2_ws/flight/scripts/test.sh
```

脚本同时运行 flight/test 和 tools/test，缺少 VIO 输入时直接报错。可用 BB_LIVE_VIO_EXE、BB_SEED_EXE 和 BB_LIVE_VIO_CONFIG 指定其他构建或配置。
