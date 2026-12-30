# hal/sitl — PX4 SITL/SIH 环境策略、真值/证据守卫与启动入口（C1）

更新：2026-12-29（批次 `refactor-20261229-01`）。对应功能矩阵行：
`PX4 SITL / SIH 接入与启动入口`（旧 `flight/simulation/{sih*,sitl*}`, `flight/simulation/sih/`, `tools/sih`, `*_sih_mission.launch.py`）。

本目录提供**可离线构建/测试的纯逻辑**、**C++ 启动入口集成**与**launch 启动入口**。C1 后续已把环境策略接入
`OnboardDriver`/`bb_onboard_main`，并以显式 `--environment sitl/sih` 打通 test-only MAVROS sink；真实硬件授权门槛保持原样。
本模块早期验证只覆盖预检。隔离 SIH 和 Gazebo SITL 辅助起降及默认任务超时见[验证记录](../../../docs/VERIFICATION.md)。标准 launch 仍未整体验证。

## 1. 文件与职责

| 文件 | 职责 |
| --- | --- |
| `SitlEnvironment.hpp/.cpp` | 环境枚举 `real_hardware/replay/simulation/sitl/sih`、profile 绑定、真值源角色、启动参数白名单、启动期环境策略（fail-closed） |
| `SihGuard.hpp/.cpp` | 旧 `sih_guard.verifySihProcess` 语义；`LocalFrameAlignment`/`recordedAlignment`（旧 `px4_frames`/`sih_matrix_row`）；`SihTruthGuard`（旧 `sitl_truth_source` 门控）；证据 stage/source 来源策略 |
| `SitlHoldRelay.hpp/.cpp` | 旧 `sitl_hold_relay` 纯逻辑：悬停锁存、接管距离/条件、位姿超时 |
| `MavlinkClockMapper.hpp/.cpp` | 旧 `boom_birds_sensing/mavlink_clock.py` 的 TIMESYNC 偏移估计/失效处理移植 |
| `SihParams.hpp/.cpp` | 旧 `sih_params` 参数列表/回读约束、SIH/SITL 实例/端口/速度/回环约束 |
| `TestOnlyMavrosSink.hpp/.cpp` | 仅 test-only SITL/SIH 使用的 MAVROS sink 包装：对外 `SinkKind::TestOnlyMavros`、`isRealHardware=false`，底层仍为 bridge 的 MAVROS sink（§5.1） |
| `onboard/launch/px4_sitl_common.py` | launch 参数规格、纯校验/解析、默认计划与环境事实 `--check`（含 test-only `--environment` 与 SIH PID 传递） |
| `onboard/launch/px4_sitl.launch.py` | PX4 SITL（`gz_x500` + Gazebo Harmonic）+ MAVROS + `bb_onboard --environment sitl`（test-only MAVROS sink） |
| `onboard/launch/px4_sih.launch.py` | PX4 SIH（`sihsim_quadx`/`10040`，经 wrapper 传真实 PID）+ MAVROS + `bb_onboard --environment sih --sih-pid-file ...`（test-only MAVROS sink） |
| `onboard/launch/px4_sih_wrapper.sh` | SIH 启动 wrapper：exec PX4 前原子写入真实 `$$` 到 PID 文件 |
| `onboard/src/tests/unit/SitlGuardTest.cpp` | 31 个 GTest 用例（环境策略/守卫/中继/时钟/参数；非 ROS target `unit_SitlGuardTest`） |
| `onboard/src/tests/unit/SitlEntryTest.cpp` | 14 个 GTest 用例（test-only sink/OutputGate 授权矩阵/ConfigLoader 安全门/CLI/入口预检与拒绝矩阵/SIH PID 工具；非 ROS target `unit_SitlEntryTest`） |

未修改 `onboard/CMakeLists.txt` / `onboard/tests/CMakeLists.txt`：`hal/sitl/*.cpp` 已由 `bb_hal` 自动 glob，`tests/unit/*.cpp` 由测试自动 glob 为独立目标。
未新增 `config/runtime/{sitl,sih}.yaml`：现有 `onboard.yaml` 保持 `dry_run`，仅由显式 `--environment sitl/sih` 在启动预检通过后提升为 test-only 授权；YAML 本身不能声明 test-only。
未修改 `onboard/launch/README.md`（E1 维护）；launch 参数/使用说明另见 `onboard/launch/README_sitl.md` 与各文件顶部 docstring。
C1 后续实际修改的入口/配置/授权文件见 §5；其中 `inc/hal/interface/ICommandSink.hpp`、`inc/config/OutputConfig.hpp` 是计划外最小枚举扩展（见 §5.1 说明）。

## 2. 环境策略（`SitlEnvironment`）

环境**必须由入口显式选择**，缺失或不可解析一律拒绝；`simulation` 额外要求 `explicitlySelected=true`（缺失报 `simulation_requires_explicit_environment`，其他环境报 `environment_not_explicitly_selected`）。

| Environment | 默认 profile | 真值源（test-only） | real 授权标志 |
| --- | --- | --- | --- |
| `real_hardware` | `real_hardware` | **拒绝** | 允许；`allowRealOutput=true` 要求 `hardwareVerified=true` |
| `replay` | `replay` | 拒绝 | 拒绝 |
| `simulation` | `simulation` | 拒绝 | 拒绝 |
| `sitl` | `px4_sitl` | 允许（仅 `TruthSourceRole::TestOnly`） | 拒绝 |
| `sih` | `px4_sih` | 允许（仅 `TruthSourceRole::TestOnly`） | 拒绝 |

关键拒绝原因码（`evaluateEnvironmentPolicy`/`EnvironmentPolicyResult::reason`）：
- `environment_missing` / `environment_not_explicitly_selected` / `simulation_requires_explicit_environment`
- `profile_environment_mismatch:environment=...:profile=...`（例如 `real_hardware` 传 `px4_sitl`/`px4_sih`）
- `truth_source_forbidden_in_real_hardware` / `truth_source_forbidden_in_replay` / `truth_source_forbidden_in_simulation`
- `truth_source_must_be_test_only` / `truth_source_role_without_request`
- `sih_or_sitl_process_detected_in_real_hardware`（真实硬件下发现本地 SITL/SIH 进程即拒绝）
- `real_output_requires_hardware_verified` / `hardware_verified_forbidden_in_<env>` / `real_output_authorization_forbidden_in_<env>`

启动参数白名单（`validateLaunchArguments`，支持 `name` / `name=value` / `name:=value` / `--name` 形式；未列出的一律拒绝）：
- `real_hardware`：`config, output_dir`；`replay`：`config, output_dir, replay_file`；`simulation`：`config, output_dir, scenario, duration_s`
- `px4_sitl`：`config, output_dir, px4_source, px4_build, px4_instance, px4_speed_factor, start_px4, start_mavros, start_onboard, fcu_url, ros_domain_id, bb_onboard_bin, gazebo_world, headless, start_gazebo`
- `px4_sih`：公共参数 + `sih_pid, sih_pid_file`（无 `gazebo_world, headless, start_gazebo`）
- 未知/越权参数（如 `truth_source`、`allow_real_output`）在 SITL/SIH/真实硬件 launch 中均被拒绝；`sih_pid`/`sih_pid_file` 仅在 SIH profile 允许，SITL 拒绝。真实硬件的 `--allow-real-output` 是 `bb_core` CLI 授权，不由这些 launch 文件传递。

`evaluateStartupEnvironment` 在静态策略之后对 `sih` **额外要求** `sihPid` 并提供 `/proc` 校验（失败 `sih_pid_required` / `sih_process_not_verified:<reason>`）；`sitl` 不要求 SIH PID（PX4/Gazebo 二进制存在性由 launch 入口离线校验）。
`SihGuard` 另提供 `readSihPidFile(path, pid)`（最多 64 字节、trim、纯数字、`1..INT_MAX`；错误 `sih_pid_file_unreadable|empty|invalid:<path>`）与 `detectRunningSimulationProcesses(procRoot)`（扫描数字 PID 目录，`exe` 文件名 `px4` 且 environ 含 `PX4_SIMULATOR=sihsim|gz` 或模型前缀 `sihsim_|gz_`；只读、不连接设备），供入口预检使用（§5、§6）。

## 3. 旧 `sih_guard` 与真值/证据语义（逐项移植）

### 3.1 进程守卫（旧 `boom_birds_control/sih_guard.py`）
`checkSihProcess(pid, procRoot="/proc")` / `verifySihProcess`：
- `pid <= 0` → `pid_invalid`；`/proc/<pid>` 不存在 → `process_missing`；
- `/proc/<pid>/exe` 解析后必须以 `/build/px4_sitl_default/bin/px4` 结尾（`exe_unreadable`/`exe_not_px4_sitl`）；
- `/proc/<pid>/environ` 必须同时满足 `PX4_SIM_MODEL=sihsim_quadx`、`PX4_SIMULATOR=sihsim`、`PX4_SYS_AUTOSTART=10040`（分别报 `env_*_mismatch`）。
只读 `/proc`，不枚举设备/其它进程；`procRoot` 仅用于离线测试注入假 `/proc`。

### 3.2 真值源门控（旧 `boom_birds_sim/sitl_truth_source.py`）
`SihTruthGuard` 逐项移植 `tick()` 的接受条件与失效语义：
- 首次 `connected` 记录 `restartEpoch`；之后 epoch 改变 → **永久闭锁** `px4_restart_epoch_changed`（即使后续回到旧 epoch 也不恢复；新建实例才恢复）；
- `connected=false` / 位置、速度、yaw/roll/pitch 缺失或非有限 → `sih_truth_unavailable`；
- 位置/姿态年龄缺失 → `sih_truth_unavailable`；年龄非有限/负 → `sih_truth_stale`；任一 > `maxStateAgeS`（默认 0.25 s）→ `sih_truth_stale`；
- 位置/姿态来源单调时间未观测/非有限 → `source_time_unobserved`；来源时间任一不严格递增 → `source_time_not_increasing`（不更新基准，不发布）；
- 接受样本固定标记 `sourceLabel="TEST_ONLY_SIH_truth"`，`kSihTruthStageLabel="sih_truth_observation"`；不得冒充 OpenVINS/真实相机/真实 IMU；
- `SihTruthConfig` 构造校验 `maxStateAgeS>0` 与 `worldOriginRosM` 三轴有限（非有限抛 `std::invalid_argument`）。
旧 Python 节点中 `world_origin_ros_m` 参数解析与 ROS 发布（odom/body/path/camera/imu）属于真实进程/ROS 部分，未在 C++ 迁移；本类只做纯门控。

### 3.3 证据对齐（旧 `sih_matrix_row.recordedAlignment`）与 `LocalFrameAlignment`
- `recordedAlignment(rows)`：遇到 `invalidatedAfterPx4Restart` 立即拒绝（`recorded alignment reset after PX4 restart`）；跳过 `positionAllowed=false` 行；要求平移三轴/yaw 有限（`recorded alignment is invalid`）；所有有效行必须**唯一相同**（缺失/变化报 `recorded alignment missing or changed`）；成功时 `source="recorded control status"`，绝不用默认原点。
- `LocalFrameAlignment`：`R = Rz(-yawOffset) * diag(1,-1,-1)`；`positionRosToNed = R*(p-t)`、`positionNedToRos = R^T*n + t`；非有限输入抛 `std::invalid_argument`。与旧 `px4_frames.LocalFrameAlignment` 的数学一致（验证：origin=(-15,2,0.1), yaw=π/2 时 `positionNedToRos((2,1,-1)) == (-16,0,1.1)`）。

### 3.4 证据 stage/source 来源策略（`validateEvidenceProvenance`）
为落实“禁止虚假 SIH 证据/真值不得冒充估计器或真实硬件”，对证据行的环境/阶段/来源做 fail-closed 校验：
- `real_hardware`：拒绝 `truthDerived`、`testOnly`，以及来源含 `sih/sitl/truth/test_only` 的证据；
- 真值证据（`truthDerived=true`）：仅 `sitl`/`sih`，必须 `testOnly=true`；SIH 来源须含 `sih_truth`、SITL 来源须含 `sitl_truth`；来源同时含 `openvins/open_vins/vio/mavros/real_hardware` 判为 mislabel 拒绝；
- 非真值来源但标签含 `truth` 拒绝；非 SITL/SIH 环境出现 `sih/sitl` 来源拒绝；来源为空拒绝。
`EvidenceStage` 提供 `preflight/startup/sensor/control/mission/shutdown` 阶段枚举用于证据记录；本策略不替代业务层日志 schema，只约束来源声明。

## 4. 可移植纯逻辑

### 4.1 `SitlHoldRelay`（旧 `boom_birds_sim/sitl_hold_relay.py`）
- 旧阈值：`holdLockMinAltitudeAglM=1.3`、`handoffMaxDistanceM=0.5`、`poseTimeoutS=0.2`（对应旧 RuntimeConfig `hold_lock_min_altitude_agl_m`/`handoff_max_distance_m`/`pose_timeout_s`）。
- `observePose`：忽略非有限/时间回退位姿；首次 `z >= holdLockMinAltitudeAglM` 锁存悬停点（之后不变）。
- `holdSetpoint`：未锁定 → `suppress/hold_not_locked`；已接管 → `suppress/forwarding`；位姿 age > `poseTimeoutS`（或负）→ `suppress/pose_stale`；否则 `publish_hold/hold_ready`（旧 Python 无位姿超时，本轮按“悬停/保持中继条件与超时”要求新增 fail-closed，避免用过期位姿悬停）。
- `onEgoTarget`：未锁定 → `suppress/hold_not_locked`；非 READY → 未接管 `suppress/trajectory_not_ready`，已接管 `forward/forwarding_non_ready_passthrough`（保持旧语义）；首次 READY 且位姿过期 → `reject_handoff/pose_stale`；目标非有限 → `reject_handoff/target_nonfinite`；距离 > 门限 → `reject_handoff/handoff_distance_exceeded`；边界 `<=` 允许并锁定 `forwarding=true`（之后远点/非 READY 仍透传，不重放历史）；`reset()` 清除全部状态。
- 本类不发布 ROS 消息、不持有发送权；旧 ROS 节点/`/boom_birds/ego/position_cmd` 发布属于旧姿态路线，新栈速度主线不使用该中继作为控制出口。

### 4.2 `MavlinkClockMapper`（旧 `boom_birds_sensing/mavlink_clock.py`）
- 完整移植 TIMESYNC 偏移估计：`offset = t2 - (t1+t3)/2`（PX4 启动时钟 − Companion 单调时钟）、EWMA 平滑、RTT 窗口（有界，默认 50，最大 10000）、`maxRttS=0.05`、`syncTimeoutS=1.5`、`maxDeviationS=0.05`、`restartDeviationS=1.0`、`jumpConfirmSamples=3`、`convergeSamples=5`、`ewmaAlpha=0.2`。
- `tc1==0`（PX4 主动 TIMESYNC）只记录粗基线，返回 `no_timesync_sample`，`mappingValid` 报 `timesync_unpaired`，不得给 IMU 打时间戳；
- 拒绝原因码与旧字符串一致（`rtt_too_high`、`echo_mismatch`、`companion_time_backwards`、`nonpositive_timestamp`、`offset_deviation`、`offset_jump_reset`、`px4_restart` 等）；大偏离（≥`restartDeviationS`）立即 reset（`offset_jump_immediate`），小偏离需连续确认（`offset_jump_reset`），boot 时间明显倒退按重启（`px4_restart`）并计数；
- 失效期间 `mapBootToMono` 返回 `(nullopt, reason)`，绝不回退到收包时刻或返回近似值；`errorBoundS = RTT/2 (+ maxDeviationS 未收敛)`；`stats()` 提供 locked/state/offset/rtt/样本计数/重置计数；非法配置抛 `std::invalid_argument`。
- 未移植：旧 ROS 节点中订阅 `/mavros/timesync_status` 与发布诊断的胶水（新栈当前没有消费该映射的遥测时间戳输入；`Ros2MavrosBridge` 使用 node clock 映射并保留 ROS 时间回跳供业务层检测）。

### 4.3 `SihParams` 与场景约束（旧 `sih_params.py` + `rmuc2027_sih.Vehicle`/`run_sih_mission.sh`）
- `buildSihParamAssignments` 生成：`(MIS_TAKEOFF_ALT, 起飞高度)`、`(COM_OBL_RC_ACT, 4|3)`（Land/Rtl）、`(COM_OF_LOSS_T, 1.0)`；失联超时固定 1.0 s（PX4 版本缺省），不提供放大入口；参数名必须匹配 `[A-Z][A-Z0-9_]*`，高度有限 > 0；仅生成列表，**不下发**（真实 `px4-param` 写入不属于离线 guard；launch 也不写参数）。
- 实例：SIH 允许 `0` 或 `3..8`（旧 `Vehicle` 隔离实例 3..8 + `run_sih_mission.sh` 的 `-i 0`）；SITL 本轮仅允许 `0`（多实例 Gazebo 未验证，不静默假设）；
- `PX4_SIM_SPEED_FACTOR ∈ [0.2, 4.0]`；`ROS_DOMAIN_ID ∈ [0, 232]`；
- 端口：`local=14540+instance`、`remote=14580+instance`；`fcu_url` 仅接受 `udp://<loopback>:<local>@<loopback>:<remote>`，host ∈ `{127.0.0.1, localhost, ::1}` 且端口必须与实例匹配；拒绝非回环/`serial://`/端口 0/缺 `@`（防止 SITL/SIH 误连真实设备）；
- `validateSitlLaunchConstraints` 汇总检查 environment ∈ {sitl,sih}、实例、速度、DDS domain、回环与端口匹配。

## 5. 实际入口集成：授权/环境状态机（C1 后续，已接入）

### 5.1 授权枚举与 test-only sink

- `inc/hal/interface/ICommandSink.hpp`：`SinkKind` 新增 `TestOnlyMavros = 3`。
- `inc/config/OutputConfig.hpp`：`OutputAuthorization` 新增 `TestOnlySitl = 3`、`TestOnlySih = 4` 与 `isTestOnlyAuthorization()`；
  `toString` 返回 `test_only_sitl` / `test_only_sih`。
  **这两个头文件是计划外的最小改动**，目的是不修改 `FlightRuntime` 与 `Ros2MavrosBridge`：
  `SinkKind::TestOnlyMavros` 既不等于 `Mavros` 又 `isRealHardware=false`，因此 `OutputGate` 只有显式 test-only 分支接受它；
  `FlightRuntime::initialize` 的 onboard `else if (kind == Mavros || isRealHardware)` 不会触发，
  `RealHardware` 分支仍要求裸 `Mavros + isRealHardware + hardware_verified + allowRealOutput`。
- `TestOnlyMavrosSink`：构造时要求 delegate 非空且 `kind == Mavros && isRealHardware == true`（否则 `std::invalid_argument`）；
  对外 `name() = "mavros_test_only"`、`capabilities().kind = SinkKind::TestOnlyMavros`、`isRealHardware = false`（`supportsYaw`/`supportsPrestream` 沿用 delegate）。
  `send()` 委托 delegate；`close()` 幂等；close 后 `send()` 返回错误且不再委托。
- `OutputGate::sinkAuthorized`：`RealHardware` 分支保持原样（裸 `Mavros + real + hardwareVerified`）；新增 `TestOnlySitl`/`TestOnlySih` 分支，
  仅接受 `kind == TestOnlyMavros && !isRealHardware && !hardwareVerified`。所有 prestream/回读/取消屏障/Guard/速度/会话门未改动。
- **未修改** `runtime/FlightRuntime/*`、`hal/ros2/Ros2MavrosBridge.*`。

### 5.2 配置与 CLI

- YAML 仍只接受 `output.authorization ∈ {dry_run, simulation_only, real_hardware}`（`onboard` 仍仅 `dry_run`/`real_hardware`）；
  test-only 授权**不能**写入 YAML，也不能通过环境变量开启。
- `ConfigLoader`：把 real_hardware 的预流/回读/min_prestream/Guard/时间窗口/速度/倾角安全门提取为 `validateOutputSafetyGates`，
  行为与报错消息不变；新增 `validateTestOnlyMavrosConfig(config)`：要求 `mode=onboard`、`authorization` 为 `test_only_sitl|test_only_sih`、
  `hardware_verified=false`、`allowRealOutput=false`、`tof_mount.provenance != "measured"`，并复用同一套安全门。
- CLI（仅 `--mode onboard`）：
  - `--environment sitl/sih`：显式选择 test-only 本地仿真环境；与 `--allow-real-output` 互斥；非 onboard 拒绝；
  - `--sih-pid <pid>` / `--sih-pid-file <path>`：仅 `--environment sih` 允许、二者互斥；PID 必须为正整数；
  - 解析后由 `CommandLine` 与 `OnboardDriver` 双重校验；**环境变量不参与开启/授权**（不读 `BB_RUNTIME_ENVIRONMENT`/`BB_SIH_PID`/`BB_TEST_ONLY_TRUTH_SOURCE`）。
- `OnboardDriver` 新增 `prepareOnboardEntry(options, procRoot, context)` / `preflightOnboardEntry(options, procRoot="/proc")`；
  `runOnboard` 复用同一预检结果。`bb_onboard_main` 在启动 `bb_vision`/`bb_core` 之前解析并预检，失败直接退出 2（不 spawn、不创建输出）。

### 5.3 启动状态机与拒绝矩阵

未显式 `--environment`（旧路径，默认行为不变）：

| 配置/参数 | 结果 |
| --- | --- |
| `onboard.yaml`（dry_run, hardware_verified=false, CAD 标定） | 通过 → Recording sink（不输出）；`--allow-real-output` 只警告、不升级 |
| dry_run + `--allow-real-output` | 通过 + 警告 "real output is NOT enabled"；仍 Recording |
| real_hardware（+ hardware_verified=true + measured）但无 `--allow-real-output` | 退出 2，不降级 |
| real_hardware + `--allow-real-output` + 无运行中 SITL/SIH 进程 | 通过 → 原样裸 bridge MAVROS sink（真实硬件门槛不变） |
| real_hardware + `--allow-real-output` + `/proc` 发现运行中的 PX4 SITL/SIH | 退出 2 `sih_or_sitl_process_detected_in_real_hardware`，不创建输出 |
| real_hardware + `--environment sitl/sih` | 退出 2（test-only 要求 `output.authorization=dry_run`） |
| `--sih-pid`/`--sih-pid-file` 未配 `--environment sih` | 退出 2（CLI 与预检双重） |
| real_hardware 但 hardware_verified=false 或标定非 measured | 退出 2（ConfigLoader 既有门，未放宽） |

显式 `--environment sitl/sih`：

| 条件 | 结果 |
| --- | --- |
| 默认 `onboard.yaml`（dry_run, hw=false, CAD 标定） | 通过 → `TestOnlySitl/TestOnlySih` + `TestOnlyMavrosSink`；日志 `TEST-ONLY:`、`test_only=true`、`hardware_verified=false`、`allow_real_output=false`、`sink=mavros_test_only` |
| `hardware_verified=true` | 退出 2（`requires output.hardware_verified=false`） |
| 标定 `provenance=measured` | 退出 2（`forbids measured calibration provenance`） |
| `--allow-real-output` | 退出 2（CLI 互斥 / 程序化预检） |
| 配置 `authorization=real_hardware` | 退出 2（要求 dry_run） |
| `sih` 且无 PID | 退出 2 `sih_pid_required` |
| `sih` PID 文件缺失/空/非数字/≤0 | 退出 2 `sih_pid_file_unreadable|empty|invalid` |
| `sih` PID 进程不存在/非 px4 SIH（exe 后缀或三项 env 不符） | 退出 2 `sih_process_not_verified:<reason>` |
| `sitl` 且提供 `--sih-pid*` | 退出 2 |
| test-only 配置但安全门被放宽（prestream/readback/min_prestream/Guard/时间窗口/速度/倾角） | 退出 2（`validateTestOnlyMavrosConfig`，消息带 `test_only_sitl/sih authorization requires ...`） |

退出码：预检/配置/环境/授权失败均为 2，发生在创建 ROS bridge/sink 与写运行日志之前；`runOnboard` 内 bridge 构造/启动失败为 1（此时不会创建 sink、不会发送）。

### 5.4 日志字段

`startup:` 行新增 `environment=`、`test_only=`、`sih_pid=`；保留 `output.authorization=`、`hardware_verified=`、`allow_real_output=`、`sink=`、`calibration_provenance=` 等。test-only 启动额外输出：

```text
TEST-ONLY: environment=<sitl/sih> output.authorization=test_only_<env> hardware_verified=false allow_real_output=false sih_pid=<pid|none> — local SITL/SIH simulation output only; NOT real hardware authorization
```

## 6. SIH PID 传递与 launch 入口

- SIH wrapper：`onboard/launch/px4_sih_wrapper.sh <pid_file> <px4_bin> <px4_source> <instance> <speed>`：
  先写 `${pid_file}.tmp.$$` 再 `mv` 原子替换为 `$$`，然后 `cd <px4_source>` 并 `exec env PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim PX4_SYS_AUTOSTART=10040 PX4_SIM_SPEED_FACTOR=<speed> <px4_bin> -d -i <instance>`。
  `exec` 不换 PID，故文件中的 PID 即 PX4 进程 PID（已用假 px4 ELF 离线验证：PID 与 wrapper 子进程一致、`/proc/<pid>/exe` 后缀与三项环境正确；未启动真实 PX4）。
- launch：`px4_sih.launch.py` 默认 `start_px4=true` 时用 wrapper 启动 PX4，默认 PID 文件 `/tmp/bb_sih_pid_<ros_domain_id>.pid`（可用 `sih_pid_file:=...` 覆盖）；
  启动前仅清理默认 PID 文件（避免陈旧 PID；显式文件不删，由 wrapper 原子覆盖）；`bb_onboard` 延迟 2 s 启动并接收 `--environment sih --sih-pid-file <pidFile>`。
- `start_px4=false`（外部 SIH）且 `start_onboard=true` 时必须显式 `sih_pid:=<pid>` 或 `sih_pid_file:=<path>`，否则 launch 直接拒绝 `sih_pid_required_when_not_starting_px4`；
  `sih_pid` 只能与 `start_px4=false` 同用；`sih_pid`/`sih_pid_file` 互斥。
- `px4_sitl.launch.py`：`bb_onboard` 接收 `--environment sitl`，无 SIH PID；PX4 仍为原 `px4 -d -i <instance>`。
- 两者：子进程环境仅设置 `ROS_DOMAIN_ID`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`、`MAVLINK20=1`、`BB_MAVROS_FCU_URL`、`BB_PX4_INSTANCE`；
  **不再设置** `BB_RUNTIME_ENVIRONMENT`/`BB_TEST_ONLY_TRUTH_SOURCE`，也不设置 `BB_SIH_PID` 或 `--allow-real-output`。授权只来自显式 `--environment`。
- 参数与用法完整见 `onboard/launch/README_sitl.md`、`--show-args` 与 launch 顶部 docstring；`--show-args` 只声明参数，`--check` 只做离线环境/计划核对；本轮未执行真实 `ros2 launch`。

## 7. 环境事实（2026-12-29 核对）

- `which px4`：未在 PATH；已构建二进制 `/home/waterc/workspace/PX4-Autopilot/build/px4_sitl_default/bin/px4`（可执行，61 MB）；`ROMFS/.../airframes/10040_sihsim_quadx` 存在；
- `which gz`：`/usr/bin/gz`（source ROS 后 `gz_tools_vendor` 包装也在 PATH）；`gz sim --versions` = 8.15.0（gz-harmonic）；`which gz-sim` 不存在；
- `source /opt/ros/jazzy/setup.bash && ros2 pkg list | grep -E "mavros|px4|ros_gz"`：`mavros`、`mavros_msgs`、`ros_gz_bridge`、`ros_gz_image`、`ros_gz_interfaces`；**无 px4 ROS 包、无 `ros_gz_sim`**；
- MAVROS 配置：`/opt/ros/jazzy/share/mavros/launch/px4_config.yaml`；可执行 `/opt/ros/jazzy/lib/mavros/mavros_node`；
- `bb_onboard`（ROS 构建）：`Boom_Birds-local/refactor-20261229-01/build-ros/bb_onboard` 存在（非 ROS `build/bb_onboard` 存在但不可用于 onboard）；
- 新 `onboard/launch/`：C1 新增 `px4_sitl*`/`px4_sih*`/`px4_sih_wrapper.sh` 与 `README_sitl.md`；E1 维护 `README.md`、`onboard_ros.launch.py`；C2 维护 `gazebo_foreground_gui.config`（本轮未改）；
- 旧 SIH/SITL 启动在 `companion/ros2_ws/src/boom_birds_sim/launch/{px4_sih_mission,px4_sitl_motion}.launch.py`；
- 未发现可用 `px4` ROS 包或 `ros_gz_sim`，因此 SITL launch 直接执行 `gz sim` 与 PX4 二进制，不依赖不存在的 ROS 包。

## 8. 验证记录（2026-12-29，WSL Ubuntu-24.04，g++ 13.3.0）

### 8.1 非 ROS 构建（共享 Debug 构建，`flock /tmp/bb-build.lock`，未另建构建树）

- 构建：`flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build --target unit_SitlEntryTest unit_SitlGuardTest unit_OutputGateTest unit_ConfigLoaderTest unit_CommandLineTest integration_ApplicationSmokeTest bb_onboard bb_core -j2` → `build_rc=0`；
- 测试（真实退出码均 0）：
  - `build/tests/unit_SitlEntryTest --gtest_brief=1` → **14 tests from 6 test suites，[ PASSED ] 14 tests**（TestOnlyMavrosSink 包装/拒绝；OutputGate test-only 授权矩阵与 prestream/readback/取消/授权回归；ConfigLoader test-only 安全门；CLI 环境/PID 参数；入口预检默认 dry_run / 显式 SITL / SIH PID / 拒绝矩阵 / real_hardware 回归；`readSihPidFile`/仿真进程检测）；
  - `build/tests/unit_SitlGuardTest --gtest_brief=1` → **31 tests from 7 test suites，[ PASSED ] 31 tests**；
  - `build/tests/unit_OutputGateTest` → `OutputGateTest PASS`；
  - `build/tests/unit_ConfigLoaderTest --gtest_brief=1` → **20 tests，[ PASSED ] 20**；
  - `build/tests/unit_CommandLineTest --gtest_brief=1` → **17 tests，[ PASSED ] 17**；
  - `build/tests/integration_ApplicationSmokeTest --gtest_brief=1` → **13 tests，[ PASSED ] 13**。
- `bb_onboard` 入口拒绝哨兵（非 ROS 构建，未 spawn 任何子进程，stdout 为空）：
  - `--environment sih`（无 PID）→ rc=2，stderr `environment error / 环境错误: sih_pid_required; refusing to start sih test-only output`；
  - `--environment sitl --allow-real-output` → rc=2，CLI 互斥错误；
  - `--environment sitl --sih-pid 123` → rc=2，`仅 --environment sih 支持 --sih-pid`；
  - `--environment bogus` → rc=2，`invalid value for --environment`；
  - 缺 `--config` → rc=2，缺少必填参数。
- wrapper 真实 PID/环境离线验证（用假 `px4` ELF，仅 `sleep(30)`，未启动真实 PX4）：
  - wrapper 子进程 PID = PID 文件内容（`pid_matches_wrapper=yes`）、进程存活；`/proc/<pid>/exe` 以 `/build/px4_sitl_default/bin/px4` 结尾；
  - environ 含 `PX4_SIM_MODEL=sihsim_quadx`、`PX4_SIMULATOR=sihsim`、`PX4_SYS_AUTOSTART=10040`、`PX4_SIM_SPEED_FACTOR=1.0`；cmdline 为 `<px4> -d -i 0`；测试后已终止。
- launch 离线校验（**未启动 PX4/Gazebo/MAVROS/bb_onboard**）：
  - `python3 -m py_compile onboard/launch/px4_sitl_common.py onboard/launch/px4_sitl.launch.py onboard/launch/px4_sih.launch.py` → rc=0；`bash -n onboard/launch/px4_sih_wrapper.sh` → rc=0；
  - `source /opt/ros/jazzy/setup.bash && python3 onboard/launch/px4_sitl_common.py --check` → rc=0；`sih_wrapper_exists=true`、`px4_binary_exists=true`、`sitl_default_plan_ok=true`、`sih_default_plan_ok=true`；默认 SIH 计划含 `--environment sih --sih-pid-file /tmp/bb_sih_pid_194.pid` 与 wrapper 启动命令，默认 SITL 计划含 `--environment sitl`；
  - `ros2 launch onboard/launch/px4_sitl.launch.py --show-args` → rc=0；`ros2 launch onboard/launch/px4_sih.launch.py --show-args` → rc=0（SIH 新增 `sih_pid`/`sih_pid_file`）；
  - `launch_policy_check_v2.py`：默认计划/域隔离 PID 文件/外部 `sih_pid`/`sih_pid_file`/缺 PID/互斥/`sih_pid` 与 `start_px4` 冲突/非法 PID 值、实例范围、非回环 fcu_url、端口不匹配、`truth_source`/`allow_real_output` 参数、速度/domain 越界、缺失 PX4/world/config/bb_onboard 全部按预期拒绝（`ALL_LAUNCH_POLICY_CHECKS_V2_PASS`）。

### 8.2 ROS 构建（`source /opt/ros/jazzy/setup.bash`，`flock /tmp/bb-build-ros.lock`）

- 构建：`source /opt/ros/jazzy/setup.bash && flock /tmp/bb-build-ros.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build-ros --target bb_onboard bb_core unit_SitlEntryTest unit_SitlGuardTest unit_OutputGateTest unit_ConfigLoaderTest unit_CommandLineTest integration_ApplicationSmokeTest -j2` → `ros_build_rc=0`（79 步，含新 `TestOnlyMavrosSink.cpp` 与 `SitlEntryTest.cpp` 自动纳入）。
- 测试（真实退出码均 0）：`unit_SitlEntryTest` → 14 PASS；`unit_SitlGuardTest` → 31 PASS；`unit_OutputGateTest` → `OutputGateTest PASS`；`unit_ConfigLoaderTest` → 20 PASS；`unit_CommandLineTest` → 17 PASS；`integration_ApplicationSmokeTest` → 12 PASS + 1 SKIP（onboard 用例在无 ROS/按既有条件跳过）。
- ROS 入口拒绝哨兵（`build-ros/bb_core`，独立 `/tmp` cwd；**未启动 PX4/Gazebo/MAVROS**，拒绝时 stdout 为空、未创建 `logs/` 与 bridge）：
  - `--environment sih`（无 PID）→ rc=2 `sih_pid_required`；`--environment sih --sih-pid-file <missing>` → rc=2 `sih_pid_file_unreadable`；
  - `--environment sitl --allow-real-output` → rc=2 CLI 互斥；`real_hardware` 配置 + `--environment sitl` → rc=2（要求 `output.authorization=dry_run`）；`dry_run` + measured 标定 + `--environment sitl` → rc=2（禁止 measured）。
- ROS test-only bridge 哨兵（`ROS_DOMAIN_ID=196`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`、`timeout -s INT --preserve-status 5`；**未启动 PX4/Gazebo/MAVROS，未连接/驱动设备，`sentCommands=0`**）：
  - `--environment sitl`（默认 `onboard.yaml`）：rc=0 优雅退出；stdout 含 `TEST-ONLY: environment=sitl output.authorization=test_only_sitl hardware_verified=false allow_real_output=false sih_pid=none`；startup 行 `environment=sitl test_only=true output.authorization=test_only_sitl hardware_verified=false allow_real_output=false sink=mavros_test_only sih_pid=none`；`onboard result ... acceptedCommands=0 sentCommands=0 signal=2 exitReason=signal`；`logs/onboard.jsonl` 记录 `test_only=true`；
  - `--environment sih --sih-pid-file <wrapper 写入的 PID 文件>`（wrapper 启动假 px4 ELF，非真实 PX4）：rc=0 优雅退出；`TEST-ONLY: environment=sih ... sih_pid=135106`；startup 行 `environment=sih test_only=true output.authorization=test_only_sih ... sink=mavros_test_only sih_pid=135106`（PID 为本次临时进程，已终止）；
  - `real_hardware` + `--allow-real-output` + 本地假 SIH 进程运行（真实 `/proc` 扫描）：rc=2 `sih_or_sitl_process_detected_in_real_hardware`；独立空目录复核 stdout 为 0 字节、未创建 `logs/`，无 bridge/输出；
  - `--environment sih --sih-pid <无 SIH 环境的 px4 路径进程>`（真实 `/proc` 校验）：rc=2 `sih_process_not_verified:env_px4_sim_model_mismatch`，stdout 为空。
- `bb_onboard`（ROS 构建）早期预检：`--environment sih`（无 PID）→ rc=2 `sih_pid_required`；`--environment sitl --allow-real-output` → rc=2 CLI 互斥；`--environment sitl --sih-pid 123` → rc=2；均未 spawn `bb_core`/`bb_vision`、未创建文件。
- 默认 dry_run 哨兵（无 `--environment`）：rc=0 优雅退出；startup 行 `environment=unset test_only=false output.authorization=dry_run hardware_verified=false allow_real_output=false sink=recording sih_pid=none`；`TEST-ONLY:` 横幅 0 条；`sink=recording acceptedCommands=0 sentCommands=0`。
- 说明：test-only 哨兵只验证入口/授权/ROS bridge/test-only sink 创建与日志字段；`Ros2MavrosBridge stopped: telemetry=0 ... setpoints=0` 与 `sentCommands=0` 表明未下发任何 setpoint，不证明 PX4/MAVROS 数据链路或闭环控制。

### 8.3 未执行 / 不能声称通过

- 真实 `ros2 launch` 启动 PX4 SITL/SIH、Gazebo、MAVROS 与 `bb_onboard` 的完整链路；
- 真实 PX4 SIH 进程 PID 校验（仅用假 `/proc` 与假 px4 ELF 验证逻辑与 wrapper）；
- SITL/SIH 闭环速度控制、arming/offboard 与 setpoint 实际到达 PX4；
- Gazebo 场景/传感器（C2 `rmuc2027.sdf` 的 `model://rmuc2027_terrain` 资源未就绪）；
- 真实 MAVROS/PX4 端到端与真实设备。

## 9. 未完成/阻塞与下一步

- 已落地：环境策略接入 `OnboardDriver`/`bb_onboard_main`；显式 test-only MAVROS sink；SIH PID 由 wrapper → PID 文件 → `--sih-pid-file` → `/proc` 校验；完整拒绝矩阵单测与入口哨兵。
- 未验证标准 `ros2 launch` 和比赛场景。
- 入口参数见[启动说明](../../../launch/README_sitl.md)。
- 下一步：在授权的本机仿真窗口实跑 `px4_sih.launch.py` / `px4_sitl.launch.py`，核对 PID 文件、`/proc` 校验、`/mavros/state`、`/mavros/imu/data`、`/mavros/setpoint_raw/local`、`bb_onboard` 启动/退出日志与清理；C2 场地就绪后传入 `gazebo_world:=...`。
