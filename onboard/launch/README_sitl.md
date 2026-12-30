# PX4 SITL / SIH 启动

源码和安装目录 `share/boom_birds_onboard/launch/` 都提供以下入口。完整本机回环见[离线回归](../../tools/README.md#本机-px4-回环)。

## 文件

| 文件 | 作用 |
| --- | --- |
| `px4_sitl.launch.py` | PX4 SITL（`gz_x500` + Gazebo Harmonic `gz sim`）+ MAVROS + `bb_onboard --environment sitl` |
| `px4_sih.launch.py` | PX4 SIH（`sihsim_quadx` / `10040`，经 wrapper 传真实 PID）+ MAVROS + `bb_onboard --environment sih` |
| `px4_sitl_common.py` | 参数规格、纯校验/解析 `buildPlan`、launch actions 组装、`--check` 环境事实 |
| `px4_sih_wrapper.sh` | SIH 启动 wrapper：exec PX4 前原子写入真实 `$$` 到 PID 文件 |

## 授权边界（重要）

- 本 launch **只**通过显式 `--environment sitl/sih` 让 `bb_onboard` 进入 test-only 本地 MAVROS 输出路径；
  绝不传 `--allow-real-output`，也不设置任何用于开启授权的环境变量（不设 `BB_RUNTIME_ENVIRONMENT`、`BB_TEST_ONLY_TRUTH_SOURCE`、`BB_SIH_PID`）。
- `bb_onboard` 启动预检会强制 `hardware_verified=false`、`allow_real_output=false`，拒绝 `real_hardware` 配置、`measured` 标定、`--allow-real-output`；
  并复用 real_hardware 的预流/回读/Guard/时间窗口/速度/倾角安全门，经 `OutputGate` 的 `TestOnlySitl|TestOnlySih` 分支只放行 `TestOnlyMavrosSink`。
- `real_hardware` 授权与默认 `dry_run` 行为不受本 launch 影响；真实硬件仍要求 `hardware_verified=true` + measured 标定 + `--allow-real-output` + 无本地 SITL/SIH 进程。
- launch 本身不切模式或解锁。`bb_core` 仅在 test-only 准入与输出门通过后向本机 MAVROS 发速度。仿真启动时最多等 `algorithm.timing.startup_timeout_ms` 发现 setpoint 订阅者。
- launch 参数白名单拒绝 `truth_source`、`allow_real_output`；`sih_pid`/`sih_pid_file` 仅 SIH 允许。

## 参数（`--show-args` 为准）

公共：
- `config`：默认 `onboard/config/runtime/onboard.yaml`（`dry_run`；test-only 由 `--environment` 在预检通过后提升，YAML 不可声明）。
- `output_dir` 指定日志目录。启动 PX4 时在其下创建独立的 `px4-*/`，未配置时在临时目录下创建。
- `mission` 默认空，非空时替换本次任务。`exit_after_session` 默认 `false`，设为 `true` 后会话终态退出上位机。
- `px4_source`：默认 `~/workspace/PX4-Autopilot`；`px4_build`：空则 `<px4_source>/build/px4_sitl_default`。
- `px4_instance`：SIH 允许 `0` 或 `3..8`；SITL 仅 `0`。
- `px4_speed_factor`：`[0.2, 4.0]`；`fcu_url`：空则按实例推导回环 UDP（`udp://127.0.0.1:<14540+i>@127.0.0.1:<14580+i>`），显式给出时必须回环且端口匹配。
- `ros_domain_id`：`0..232`，默认 `194`；设置 `ROS_DOMAIN_ID` 与 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。
- `bb_onboard_bin`：空则 `BB_ONBOARD_BIN`/PATH/批次 `build-ros/bb_onboard`（只接受 ROS 构建）。
- `start_px4` / `start_mavros` / `start_onboard`：默认均 `true`，可分别关闭做分层调试。

SITL 额外：`gazebo_world`（空→PX4 `Tools/simulation/gz/worlds/default.sdf`；C2 场地可传 `onboard/simulation/gazebo/worlds/rmuc2027.sdf`，但当前 `model://rmuc2027_terrain` 资源未就绪）、`headless`（true）、`start_gazebo`（true）。

SIH 额外：
- `sih_pid`：外部已运行 SIH 的 PID（仅 `start_px4=false` 时可用；正整数）。
- `sih_pid_file`：PID 文件路径；与 `sih_pid` 互斥。
  - `start_px4=true` 时默认使用本次实例的 `px4-*/sih.pid`。
  - `start_px4=false` 且 `start_onboard=true`：必须显式给 `sih_pid` 或 `sih_pid_file`，否则 launch 以 `sih_pid_required_when_not_starting_px4` 拒绝（不猜测、不读陈旧文件）；
  - `start_px4=true` 时给 `sih_pid` 会被拒（避免新起 SIH 却校验旧 PID）。

## 启动顺序与 PID 传递

- 先设置子进程环境（`ROS_DOMAIN_ID`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`、`MAVLINK20=1`、`BB_MAVROS_FCU_URL`、`BB_PX4_INSTANCE`）。
- SITL 启动 `gz sim -r`，2 s 后启动独立模式的 `px4 -d -i 0 <build>/etc`。MAVROS 使用 `px4_config.yaml` 和 `mavros_sim_plugins.yaml`，保留默认命名空间。
- SIH：PX4（wrapper：写 PID 文件 → `exec env PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim PX4_SYS_AUTOSTART=10040 PX4_SIM_SPEED_FACTOR=... <px4> -d -i <i> <build>/etc`）→ MAVROS → 2 s 后 `bb_onboard --config ... --environment sih --sih-pid-file <pidFile>`（或 `--sih-pid <pid>`）。
- `bb_onboard` 调 `sitl::evaluateStartupEnvironment`：SIH 校验 PID 存在、`/proc/<pid>/exe` 以 `/build/px4_sitl_default/bin/px4` 结尾、`/proc/<pid>/environ` 三项 `PX4_SIM_*` 匹配；失败退出 2 且不创建 bridge/sink/输出日志。
- wrapper 先写同目录的临时文件，再原子替换 PID 文件。显式指定路径时需确保它归本次实例独占。

## 离线校验（不启动进程）

```bash
source /opt/ros/jazzy/setup.bash
python3 -m py_compile onboard/launch/px4_sitl_common.py onboard/launch/px4_sitl.launch.py onboard/launch/px4_sih.launch.py
bash -n onboard/launch/px4_sih_wrapper.sh
python3 onboard/launch/px4_sitl_common.py --check
ros2 launch onboard/launch/px4_sitl.launch.py --show-args
ros2 launch onboard/launch/px4_sih.launch.py --show-args
```

## 本机仿真启动示例

```bash
source /opt/ros/jazzy/setup.bash
# 需已构建 BB_BUILD_ROS2=ON 的 bb_onboard；本机 PX4 二进制与 gz 就绪
ros2 launch onboard/launch/px4_sih.launch.py
ros2 launch onboard/launch/px4_sitl.launch.py
# 外部已运行 SIH（不启动本地 PX4）：
ros2 launch onboard/launch/px4_sih.launch.py start_px4:=false sih_pid:=<pid>
```

实跑前请确认：没有真实设备/真实 MAVROS 连接；ROS_DOMAIN_ID 独立；不与 C2 的 Gazebo/端口冲突；有人看护并可随时终止。

## 验证状态（2026-12-29）

- 已通过（离线/L1）：`py_compile`、`bash -n`、`--check`、两个 launch 的 `--show-args`、扩展负例脚本（默认计划、PID 文件/外部 PID/互斥/缺失 PID、实例/回环/速度/domain/白名单等）；
- 已通过（不启动真实 PX4/Gazebo/MAVROS）：wrapper 用假 px4 ELF 验证真实 PID 写入/`/proc` 环境；`bb_core`（ROS 构建）在 `--environment sitl/sih` 下创建 test-only bridge/sink 的哨兵（`sentCommands=0`，`sink=mavros_test_only`）；SIH 缺失 PID、PID 文件缺失、PID 与进程不符、real_hardware 遇到本地 SIH 进程等拒绝路径；
- PX4 SIH 和 Gazebo 默认世界 SITL 分别用独立脚本、回环 MAVROS、模拟导航与 TMF 完成一次辅助起降。默认降落配置在 SIH 超时。见[仿真条件与失败记录](../docs/VERIFICATION.md)。
- 安装树 launch 的后续结果见[验证记录](../docs/VERIFICATION.md)。比赛场地、传感器世界与实机未验证。
