# onboard/launch：启动入口与旧 → 新入口映射

CMake 将启动文件安装到 `share/boom_birds_onboard/launch/`。PX4 测试入口见 [SITL / SIH](README_sitl.md)。

## onboard_ros.launch.py

薄封装：按参数组装并执行 `bb_onboard`（`ExecuteProcess`，不经过 shell）。`bb_onboard` 自己再监督
`bb_core --mode onboard` 与 `bb_vision`（fork/execv、SIGINT/SIGTERM 转发、任一异常退出停另一子进程）。
本 launch 不启动 MAVROS/PX4、不启动 EGO/VIO/相机节点、不解锁、不切换 PX4 模式。

```bash
source /opt/ros/jazzy/setup.bash
# 默认：onboard/config/runtime/onboard.yaml（dry_run、hardware_verified=false、allow_real_output=false）
ros2 launch onboard/launch/onboard_ros.launch.py \
  executable:=$BE/build/bb_onboard \
  mission:=/home/waterc/workspace/Boom_Birds/onboard/config/missions/tag_takeoff_land.yaml \
  output_dir:=/tmp/bb-onboard-run
# 真实输出（必须同时满足）：配置 output.authorization=real_hardware + output.hardware_verified=true
#   + 标定 provenance=measured + BB_BUILD_ROS2=ON 构建 + 显式参数 allow_real_output:=true
ros2 launch onboard/launch/onboard_ros.launch.py allow_real_output:=true
```

| 参数 | 默认 | 语义 / 安全边界 |
| --- | --- | --- |
| `config` | `<onboard>/config/runtime/onboard.yaml`（相对 launch 文件上级 `onboard/` 解析；源码树与 share 安装同构） | 应用配置 YAML；`mode` 必须为 `onboard`，由 `ConfigLoader` 严格校验 |
| `mission` | `""` | 非空时追加 `--mission <path>`（CWD 相对或绝对），覆盖 `config.mission_file`；`mission_source=dock` 时显式报错 |
| `output_dir` | `""` | 非空时追加 `--output-dir <dir>`：日志写 `<dir>/logs`，并透传给 `bb_vision`；`bb_onboard` 将同一 `--output-dir` 传给 vision |
| `executable` | 环境变量 `BB_ONBOARD_EXE` 或 `bb_onboard`（PATH/安装 bin） | `bb_onboard` 可执行文件；源码树构建需显式传 `$BE/build/bb_onboard`（示例） |
| `allow_real_output` | `false` | 仅 `true` 时追加 `--allow-real-output`；仍受配置 `real_hardware` + `hardware_verified` + measured 标定 + ROS 构建四重门控，不降级；默认 dry_run |
| `exit_after_session` | `false` | 仅 `true` 时追加 `--exit-after-session`：会话终态后退出（COMPLETE→0，fault→1） |

- 布尔参数只接受 `true`/`false`（大小写不敏感）；其它值在 launch 参数求值阶段抛 `ValueError`（明确错误）。
  `config`/`executable` 为空同样报错。`--mission`/`--output-dir` 仅在非空时追加。
- `bb_onboard` 退出时通过 `OnProcessExit` + `Shutdown` 结束 launch；不自动重启。错误/异常退出码由 bb_onboard 返回
  （bash 中 `ros2 launch` 的退出码取决于 launch 前端，本文件未做端到端实跑验证）。
- 默认安全值：`onboard.yaml` 为 `dry_run`、`hardware_verified: false`、`calibration provenance=cad_derived_unverified`；
  `bb_onboard` 不启用真实 sink、不 arm/切模式。`onboard.yaml` 当前 `cameras.enabled: true`，无相机时
  `bb_vision` 以 0 帧运行直到收到信号（clean exit 0 时 supervisor 继续等待 `bb_core`）。

### 离线校验（本轮实际执行）

```bash
cd /home/waterc/workspace/Boom_Birds
python3 -W error -m py_compile onboard/launch/onboard_ros.launch.py   # exit 0
source /opt/ros/jazzy/setup.bash
ros2 launch onboard/launch/onboard_ros.launch.py --show-args            # exit 0；列出 6 个参数
```

`onboard_ros.launch.py` 未连接实机。PX4 仿真运行条件见[验证记录](../docs/VERIFICATION.md)。

上述仅离线语法/参数声明校验。此前 application 轮次在 `app-build-ros2` 手工验证过 `bb_onboard` 启 `bb_core`+`bb_vision` 与
SIGINT 转发（见 `src/application/README.md`），不等价于本 launch 的端到端验证。

## 旧 → 新入口映射

### 1. 任务/控制器启动入口

| 旧入口 | 旧行为/关键参数 | 新入口（E1 对应） | 差异 / 未迁移 |
| --- | --- | --- | --- |
| `launch/tag_{takeoff_land,forward_land,return_turn}.launch.py` | 任务包、传感器和操作员启动 | `onboard_ros.launch.py mission:=<yaml>` | 机载入口仍按航点执行。`--tag-camera` 下视任务只接[仿真和回放](../src/mission/tasks/README.md)。旧启动服务和传感器编排未迁。 |
| `tag_task_launch.py` 参数 `flight_task_file` | 指定旧任务 YAML | `--mission <yaml>`（或 config `mission_file`） | 新 mission YAML 结构含 `task` 段；旧 YAML 不能直接喂给新 loader（需经迁移文件） |
| `tag_task_launch.py` `dry_run` | true=干跑，false=真实链路（还需 allow_arming 等） | config `output.authorization` + `--allow-real-output` | 不降级、不默认真实；onboard real_hardware 还需 `hardware_verified=true` + measured 标定 + ROS 构建 |
| `tag_task_launch.py` `allow_arming`, `allow_hardware_actions` | 允许旧节点解锁/硬件动作 | 无等价 CLI | 新栈不 arm/切模式/解锁，由外部 PX4/MAVROS 负责；不会伪装支持 |
| `tag_task_launch.py` `start` | true 立即开始；false 等待服务/请求 | 无等价 CLI（自动 Start） | 操作员启动闸门未迁移（见上） |
| `attitude_hardware.launch.py` | 相机/IMU/OpenVINS/深度/EGO/px4_interface/lifecycle 整栈（`flight_mode`, `dry_run`, `allow_arming`, `compute_profile`, map bounds 等） | `onboard_ros.launch.py`（仅 bb_onboard） + C1 `px4_*` / C2 `gazebo_*` launch（外部组件） | 相机/VIO/EGO/lifecycle 属 B2/A1/C1/C2；本 launch 不包含它们，也不替代旧姿态控制栈 |
| `px4_interface.launch.py` | `backend:=fake|mavros`、`dry_run:=true`、`allow_arming:=false`、`fcu_url` 回环默认；旧 PX4 接口节点 | C1 的 `px4_sitl.launch.py`/`px4_sih.launch.py`（PX4/SITL 启动） + 新 `Ros2MavrosBridge`（在 bb_core onboard 中） | 旧 fake 后端/解锁/模式切换/失效策略未迁移；`bb_core` 只经 MAVROS setpoint/回读 |
| `mavros.launch.py` | 启动 MAVROS 节点 + `mavros_config_node` | 外部 MAVROS（C1 `px4_*`/SITL launch 或系统启动） | 新栈不启动 MAVROS；`bb_core` 通过 `mavros_namespace` 订阅/发布，需外部提供 |
| `platform_observation.launch.py` / `stereo_camera.launch.py` | 平台观测/双目相机 | 无直接新 launch；`bb_vision` 提供下视 AprilTag 子集 | B2/B3/C2 范围；本任务未迁移 |
| `lifecycle.py` + `tag_flight_node.py` | 任务 FSM/会话/服务/`_mission` 启动请求/Lifecycle 节点 | `bb_core` 内 `FlightRuntime`（FlightSession/MissionManager/OutputGate/Guard/Logger/Scheduler） | 旧 ROS 服务/参数接口、任务阶段细节（Tag 锁定、handover）未迁移；新栈无 `/boom_birds/.../_mission` 服务 |
| `platform_mission.py`（`PlatformMissionGate`） | 通过 `/boom_birds/platform/request|status` 在平台降落接管时暂停导航、保 VIO、超时 fail-closed | **无新等价实现** | 平台降落交接/机库协议未迁移（DockMissionSource 仍显式 Unavailable）；属后续任务，不在 E1 伪造 |
| `flight/config/runtime.py` + `runtime.json` + `airframes/` + `sensors/` + `environments/` | 资产路径解析/机体/仿真噪声/场地包络 | 见 `onboard/config/missions/README.md` 的逐项评估 | 仅可映射部分进入 mission YAML；路径/机体/场地配置未伪造为任务 |

### 2. 无 ROS 单机 CLI 入口（`flight/scripts/waypoint_flight`）与 Python 适配层

| 旧入口/参数 | 旧行为 | 新入口（E1 对应） | 差异 / 未迁移 |
| --- | --- | --- | --- |
| `rmuc2027_onboard.py`（无 CLI；模块 API） | `flightSession(package, **inputs)`、`onboardNavigation(plan, anchor, station, ...)`、`OnboardInput`、`checkedRoute` 等上下文管理器/适配器；驱动/链路由调用方提供 | `bb_core --mode onboard` / `bb_core --mode replay` / `bb_simulation`；`FlightRuntime` + `MissionManager` + `Ros2MavrosBridge` + `Recording/Simulation/Mavros` sinks | 不是 CLI；EGO/OpenVINS/雷达/视觉/回合规划未迁移；新栈以 `--config`/`--mission`/`--replay-file`/`--output-dir` 为入口 |
| `rmuc2027_profile.py`（`configuredFlight`/`flatInputs`/`arenaInputs`） | 从本机 profile 加载机体/测绘/EGO/VIO/shockIndex 等资产并装配 | 无直接实现；平台配置 F 组、仿真场景 C2、任务配置 E1 | 资产路径/profile 未迁移；不伪造 `BB_FLIGHT_PATHS` |
| `waypoint_flight --route <route.v1.json> --profile <json> --out <dir>` | 读取旧路线与本机配置 | `--config <runtime.yaml> --mission <file> --output-dir <dir>` | 可读取受支持的旧航点路线，旧平台参数需单独映射。 |
| `waypoint_flight --replay <frames>` | 旧回放帧驱动 | `bb_core --mode replay --config replay.yaml --replay-file <bb.replay.v1.jsonl>`（`bb_replay` 薄入口） | 仅新 `bb.replay.v1`；旧回放格式/帧格式未迁移（D） |
| `waypoint_flight --ros` | 连接 ROS 输入运行 | `bb_core --mode onboard --config onboard.yaml`（ROS 构建；`bb_onboard` 加 vision） | 需要 `BB_BUILD_ROS2=ON` 构建与 ROS 环境；非 ROS 构建 exit 2 |
| `waypoint_flight --out <dir>` | 输出目录（candidates.jsonl/录制） | `--output-dir <dir>` | 新产物：replay.jsonl/simulation-summary.json 或 commands.jsonl/session.jsonl/replay-summary.json；logs 在 `<dir>/logs`；旧 `candidates.jsonl` 未迁移 |
| `waypoint_flight --publish-to FCU_URL --allow-hardware` | 校验 MAVROS 端点并流式发送姿态设定值 | 配置 `output.authorization=real_hardware` + `hardware_verified=true` + measured 标定 + `--allow-real-output`（ROS 构建） | 新栈不发姿态/推力，只经 MAVROS `PositionTarget` 速度 setpoint；端点点位由外部 MAVROS 配置；默认拒绝真实输出 |
| `waypoint_flight --frames N` | 限制 ROS 帧数后退出 | 无直接等价；onboard 用 `--exit-after-session`（终态退出）或 SIGINT/SIGTERM；simulation 用 `--duration-s` | 旧帧计数未迁移；onboard 无“跑 N 帧”参数 |
| `waypoint_flight --reliable-images` / `--ros-args ...` | 要求可靠图像发布 / ROS 参数透传 | 无等价 CLI | bb_core 拒绝未知参数（exit 2）；ROS 参数/图像链路属 B2/C1 启动与桥接层 |
| `tag_*.launch.py` 的任务配置 | 旧任务文件 | `config/missions/tag_*.yaml` | [任务包和航点的执行区别](../config/missions/README.md#执行方式) |

### 3. `--config` / `--mission` 行为与安全默认

- `--config <yaml>`：必填；`mode` 必须与入口模式一致；相对路径按 CWD 解析为绝对路径；`calibration_file/mission_file/replay_file`
  在配置内按配置文件目录解析。缺失/未知键/非法值退出 2。
- `--mission <yaml>`：全部模式可用；非空路径（相对 CWD 解析为绝对路径）优先于 `config.mission_file`；
  各驱动将路径作为 `loadApplicationConfig` 的第三个参数传入，只作用于该次调用
  （不改 YAML 文件，后续驱动/任务来源装配逻辑不变）。`mission_source=config` 时 YAML 的 `mission_file` 可省略；
  `mission_source=dock` 与 `--mission` 组合显式报错（不静默忽略）；缺失/非法任务文件由 `MissionLoader` 报错退出 2。
- 安全默认不变：`onboard.yaml` dry_run + hardware_verified=false + allow_real_output=false；`--mission` 只替换任务，
  不放宽任何输出授权/标定/硬件准入门槛；launch 的 `allow_real_output` 默认 false。
- `bb_onboard` 将同一任务路径传给 `bb_core` 和 `bb_vision`。后者只用它校验应用配置。

补充（纠偏后集成）：SITL/SIH 的 `--environment`/`--sih-pid*`、test-only 授权、PID wrapper 与限制见 `README_sitl.md` 与 `src/hal/sitl/README.md`；Gazebo 入口/校验见 `onboard/simulation/gazebo/README.md`、`gazebo_validate.sh`。
