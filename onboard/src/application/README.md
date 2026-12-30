# onboard/application：应用入口、仿真/回放驱动与进程监督

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程。
入口与进程关系见[上位机 README](../../README.md#入口)。`bb_core_sim` 单独链接仿真和评价代码，`bb_core` 使用 `bb_app_core`。

- `bb_simulation` 和 `bb_replay` 使用 `--ego-library` 加载本地 A* 库。机载入口拒绝该选项。
- `bb_replay --recovery-file` 默认只观察。`--apply-recovery` 在仿真与回放接管恢复阶段。见[导航](../navigation/planning/README.md)。
- `--tag-camera` 启用 [Tag 任务](../mission/tasks/README.md)。`bb_core --mode replay` 可消费 `bb_vision --replay-down` 的 JSONL，`bb_replay` 也可同时读 `--replay-file` 与 `--tag-frames`。

## 文件清单

| 文件 | 作用 |
| --- | --- |
| `CommandLine.hpp/.cpp` | 全部入口共享的 CLI 解析、用法文本、输出/日志布局、JSON 转义/格式化、启动审计日志行、任务来源装配（`ConfigMissionSource` / `SimulationMissionSource` / `DockMissionSource`） |
| `OnboardDriver.hpp/.cpp` | `--mode onboard` 驱动：ROS 2/MAVROS 输入桥、授权门控、唯一真实 sink、信号等待 |
| `SimulationDriver.hpp/.cpp` | `--mode simulation` 驱动：确定性仿真闭环、传感器事件队列、录制与评价。**仅编入 `bb_sim_app` → `bb_core_sim`**（目标级真值隔离），不进入 `bb_app_core` |
| `ReplayDriver.hpp/.cpp` | `--mode replay` 驱动：按 `availableTime` 回放输入、只读回放录制、输出 commands/session/summary |
| `ProcessSupervisor.hpp/.cpp` | 无 shell 的 fork/execv 进程监督、可配置优雅宽限/SIGKILL 兜底（`SupervisorConfig::graceTimeout/killTimeout`，从配置 `shutdown_timeout_ms` 读取）、SIGINT/SIGTERM 转发、子进程退出联动、无僵尸回收 |
| `bb_core_main.cpp` | 正式核心入口：解析参数并按 `--mode` 分派 onboard/replay；`--mode simulation` 明确拒绝（提示改用 `bb_simulation` / `bb_core_sim`） |
| `bb_core_sim_main.cpp` | 内部仿真核心 helper 入口：只接受 `--mode simulation`，调用 `SimulationDriver`；由 `bb_simulation` 监督器启动（不直接作为对外入口） |
| `bb_simulation_main.cpp` / `bb_replay_main.cpp` | 薄 supervisor：`bb_simulation` 定位同目录 `bb_core_sim` 并追加 `--mode simulation`；`bb_replay` 定位 `bb_core` 并追加 `--mode replay` |
| `bb_onboard_main.cpp` | 薄 supervisor：启动同目录 `bb_core --mode onboard` 与 `bb_vision --config <yaml> [--output-dir <dir>]` |
| `onboard/src/tests/unit/CommandLineTest.cpp` | CLI/布局/JSON/任务来源/选项提取单元测试（17 项） |
| `onboard/src/tests/integration/ApplicationSmokeTest.cpp` | 仿真→回放端到端、PARTIAL/退出码、监督器脚本子进程测试（13 项；ROS 构建跳过 onboard 断言） |
| `onboard/src/tests/integration/SupervisorShutdownTest.cpp` | 有界关停集成测试：配置宽限/SIGKILL 升级与回收、信号转发/异常退出联动、非法/缺省配置回退（7 项） |

## 构建

依赖：C++20、Eigen3、yaml-cpp、Threads；测试需 GTest；视觉入口需 OpenCV（aruco 等）；
onboard 入口需 ROS 2 Jazzy（`ament_cmake`、`rclcpp`、`sensor_msgs`、`nav_msgs`、
`geometry_msgs`、`mavros_msgs`；本机实测 `mavros_msgs 2.15.1`）。

```bash
# 1) 非 ROS 构建（仿真/回放/单元与集成测试）
cd /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01
cmake -S /home/waterc/workspace/Boom_Birds/onboard -B app-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON
ninja -C app-build -j2
ctest --test-dir app-build --output-on-failure -j1

# 2) ROS 2 构建（验证 onboard / bb_vision；独立构建目录，避免与多人共用构建树）
source /opt/ros/jazzy/setup.bash
cmake -S /home/waterc/workspace/Boom_Birds/onboard -B app-build-ros2 -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=ON -DBB_BUILD_VISION=ON
ninja -C app-build-ros2 -j2 bb_core bb_core_sim bb_vision bb_onboard bb_simulation bb_replay
```

- `BB_BUILD_ROS2=ON` 的 `bb_core`/`bb_vision` 动态链接 ROS 2 库，运行前必须
  `source /opt/ros/jazzy/setup.bash`（否则动态加载器报缺 `librcl_*.so`）；`--help` 也需在同一环境执行。
- `BB_BUILD_ROS2=OFF` 时 `bb_core --mode onboard` 不启动任何东西，直接打印明确错误并退出 2。
- 并发构建建议 `-j2`：本机 7.6 GB 内存下多人高并发曾导致 WSL 重启（`Wsl/Service/E_UNEXPECTED`）。

## 进程结构与数据流

```
bb_simulation ──fork/execv──> bb_core_sim <args> --mode simulation   (bb_sim_app -> bb_sim_core)
bb_replay     ──fork/execv──> bb_core <args> --mode replay           (bb_app_core, 不含仿真)
bb_onboard    ──fork/execv──> bb_core <args> --mode onboard          (bb_app_core, 不含仿真)
              └─fork/execv──> bb_vision --config <yaml> [--output-dir <dir>]
```

- supervisor 自身不经过 shell；参数原样透传后追加 `--mode <对应模式>`。若用户在薄入口重复传
  `--mode`，`bb_core` 会以“参数重复”退出 2。
- `bb_core` 支持 onboard/replay 两种模式；`bb_core_sim` 只支持 simulation（由 `bb_simulation` 启动）；`bb_core --mode simulation` 返回 2 并提示。
  - **onboard**：`FlightRuntime` 线程模式（`TaskScheduler` 每任务一线程）+ ROS executor 线程；
    `RealClock`；bridge 回调在工作线程把 telemetry/navigation/TMF 投递到线程安全 `submit*`。
  - **simulation**：单线程确定性闭环；`manualMode=true`，由驱动逐周期 `poll()`；
    `SimulationClock` 只由 `advance(controlPeriod)` 推进，业务路径不读墙钟。
  - **replay**：单线程确定性闭环；`ReplayClock` 只由 `advanceTo(t)` 推进；绝不构造 ROS/MAVROS。
- 子进程树由 supervisor 的 `waitpid` 回收；任一子进程退出会停掉另一个；收到 SIGINT/SIGTERM 转发给
  所有子进程并等待。详见“ProcessSupervisor 行为”。

## 命令行

所有入口支持 `--help` / `-h`（优先于其它参数）并退出 0。

### bb_core / bb_core_sim

```
bb_core     --mode <onboard|replay> --config <yaml> [options]
bb_core_sim --mode simulation --config <yaml> [simulation options]   # 内部 helper；由 bb_simulation 启动
```

`bb_core` 拒绝 `--mode simulation`（退出 2 并提示用 `bb_simulation` / `bb_core_sim`）；`bb_core_sim` 只接受
`--mode simulation`（其它模式退出 2）。下表的 simulation 专属选项由 `bb_core_sim` / `bb_simulation` 使用。

| 选项 | 适用模式 | 说明 |
| --- | --- | --- |
| `--mode <mode>` | 必填 | `bb_core`: `onboard` / `replay`；`bb_core_sim`: `simulation`；必须与配置 `mode` 一致 |
| `--config <yaml>` | 必填 | 应用配置 YAML（`onboard/config/runtime/*.yaml`）；路径解析为绝对路径 |
| `--mission <yaml>` | 全部 | 覆盖 `config.mission_file`（相对 CWD 解析为绝对路径）；任务/任务包 YAML 见 `config/missions/`；`mission_source=dock` 时拒绝；缺失/非法任务文件退出 2；不放宽输出授权 |
| `--allow-real-output` | 仅 onboard | 显式真实输出授权；仍须 `real_hardware` + `hardware_verified=true` + measured 标定 + ROS 构建；不降级 |
| `--replay-file <path>` | 仅 replay | 覆盖 `config.replay_file` |
| `--scenario <yaml>` | 仅 simulation | 覆盖场景路径；默认 `<config 所在目录>/../scenarios/hover.yaml` |
| `--output-dir <dir>` | 全部 | 输出目录；日志改写 `<dir>/logs`；见“输出与日志布局” |
| `--duration-s <double>` | 仅 simulation | 覆盖场景 `duration_s`，要求有限且 > 0 |
| `--speed <double>` | 仅 replay | 墙钟节拍倍率，有限且 >= 0；0（默认）= 尽快回放；>0 时按 `(t-initial)/speed` sleep_until |
| `--max-events <n>` | 仅 replay | 最多交付 n 个输入事件（整数 >= 1） |
| `--exit-after-session` | 仅 onboard | 会话进入终态（Complete 或 FaultLatched）后退出 |

- 同时支持 `--opt value` 与 `--opt=value`；值选项重复、缺失取值、未知参数、裸位置参数、标志带值、
  模式不匹配的专属选项一律拒绝。参数错误打印中文/英文双语说明与用法，**退出码 2**。
- `--duration-s`、`--speed`、`--max-events` 严格校验：拒绝 `nan/inf`、溢出、负值、`max-events` 非正整数等。
- `bb_onboard` 将 `--config`、`--output-dir` 和 `--mission` 同步给 `bb_vision`，核心进程独立解析完整参数。
- 各驱动直接将 `options.missionPath` 传给 `loadApplicationConfig`。只覆盖本次加载，不修改 YAML，也不会影响下一次调用。`mission_source=config` 可由 `--mission` 补足缺失的任务文件，`dock` 拒绝该参数。见[任务配置](../../config/missions/README.md)。

### 薄入口

```bash
bb_simulation [--config <yaml> ...bb_core_sim options]   # -> bb_core_sim ... --mode simulation
bb_replay     [--config <yaml> ...bb_core options]       # -> bb_core ... --mode replay
bb_onboard    [--config <yaml> ...bb_core options]       # -> bb_core ... --mode onboard + bb_vision
```

- `bb_onboard`：`--config` 缺失时直接参数错误退出 2；总是 fork/exec 同目录 `bb_vision`，
  参数为 `--config <原值> [--output-dir <原值>]`（相对路径保持原样，子进程共享 CWD）。
- 同目录找不到核心（simulation 找 `bb_core_sim`，onboard/replay 找 `bb_core`；或 `bb_onboard` 找不到 `bb_vision`）→ 打印明确错误，退出 2。
  找不到 `bb_vision` 时提示用 `-DBB_BUILD_VISION=ON` 重建。

## 退出码

| 入口/模式 | 0 | 1 | 2 | 3 |
| --- | --- | --- | --- | --- |
| `bb_simulation` / `bb_core_sim --mode simulation` | 全部判据满足（见下） | 判据不满足 / 运行异常 / 输出写入失败 | CLI/配置/授权/场景错误 | — |
| `bb_core --mode replay` | 完整回放完成且无 fault：session COMPLETE + mission completed | 输入尚未耗尽时发生故障或输出写入失败或回放循环异常 | CLI/配置/回放文件缺失或格式错误 | **PARTIAL**：输入事件耗尽或 `--max-events` 截断，未达 COMPLETE（summary 明确 `status=partial`） |
| `bb_core --mode onboard` | 收到 SIGINT/SIGTERM 优雅停止；或 `--exit-after-session` 且 session COMPLETE | 启动/初始化/停止失败；或 `--exit-after-session` 且会话以 fault 结束 | CLI/配置/授权/非 ROS 构建错误 | — |
| `bb_simulation` | `bb_core_sim` 退出 0 | `bb_core_sim` 的非零退出码 | supervisor 启动错误或 `bb_core_sim` 返回 2 | 同 `bb_core_sim` 3 |
| `bb_replay` | `bb_core` 退出 0 | `bb_core` 的非零退出码 | supervisor 启动错误或 `bb_core` 返回 2 | 同 `bb_core` 3 |
| `bb_onboard` | `bb_core` 退出 0（vision 可先以 0 退出） | vision 非零退出/异常信号且 `bb_core` 未先退出时返回 vision 的非零码；否则返回 `bb_core` 退出码 | supervisor 启动错误或 `bb_core` 返回 2 | — |

- **simulation 退出 0 判据**（全部满足）：`flightState==COMPLETE`、`mission.state==completed`、
  `evaluator.landedAfterFlight && evaluator.disarmedAtEnd && evaluator.collisionSamples==0`。
  否则退出 1（`simulation-summary.json` 的 `criteria` 给出逐项 ok/FAILED）。
- 回放完整完成退出 0。输入尚未耗尽时发生运行故障或写文件失败退出 1。输入耗尽、`--max-events` 截断且未完成时退出 3。
  若故障就发生在最后一批输入，`exitReason=runtime_fault_on_final_batch`。输入耗尽后的等待期才出现故障时，
  `fault.observedDuringTail=true`，保留 `input_exhausted_before_complete_runtime_fault_observed`。
- supervisor 返回子进程退出码；子进程被信号杀死时为 `128+signal`。收到终止信号并转发后，
  优先返回 `bb_core` 自身退出码（优雅退出 0 → 0；被信号杀死 → 128+signal）。

## 输出与日志布局

`resolveOutputLayout` 规则（`CommandLine.cpp`）：

| 场景 | 产物目录 | 日志目录 |
| --- | --- | --- |
| 指定 `--output-dir <dir>`（全部模式） | `<abs dir>` | `<abs dir>/logs` |
| simulation，未指定 | `<cwd>/simulation-output` | `config.logging.directory`（相对 cwd） |
| replay，未指定 | `config.replay_output_directory`（非空，ConfigLoader 解析为绝对路径）否则 `<cwd>/replay-output` | `config.logging.directory` |
| onboard，未指定 | 无产物 | `config.logging.directory` |

日志文件名：onboard → `onboard.jsonl`；simulation → `simulation.jsonl`；replay → `replay-runtime.jsonl`。
应用在 `FlightRuntime` 启动前向同一日志文件追加一条 `module=application, task=startup` 的 JSONL 记录
（字段与 Logger 一致），并同时打印到 stdout，记录审计字段：
`mode, output.authorization, hardware_verified, allow_real_output, sink, calibration_version,
calibration_provenance, calibration_file, mission_source, mission_file, config_path, log_dir, log_file`
（replay 另含 `replay_file`；simulation 另含 `scenario_path, scenario, duration_s, output_dir`；
onboard 另含 `mavros_namespace`）。

所有测试/验证均显式传 `--output-dir` 到批次目录，不写仓库跟踪文件；无 `--output-dir` 时默认输出
落在 CWD，不会写到配置文件所在目录。

## 通用装配

`loadApplicationConfig(configPath, expectedMode)` 严格解析并校验配置（含标定与输出授权门槛），
并绑定期望模式。随后按模式装配：

| 元素 | onboard | simulation | replay |
| --- | --- | --- | --- |
| 时钟 | `RealClock` | `SimulationClock(0)`，仅 `advance(controlPeriod)` | `ReplayClock(initial)`，仅 `advanceTo(t)` |
| 任务来源 | 按 `mission_source`：`config` → `loadMissionDefinition(mission_file)` + `ConfigMissionSource`；`simulation` → `SimulationMissionSource` 在 t=0 发 Start；`dock` → `DockMissionSource`（Unavailable，警告且不伪造任务） | 同左 | **强制** `mission_file` + `ConfigMissionSource`；`mission_file` 为空报错退出 2 |
| sink | dry_run：`RecordingCommandSink(65536)`；real_hardware：bridge 的 `Mavros` sink | `shared_ptr<SimulationCommandSink>(plant)` | `RecordingCommandSink(1000000)`；共享给 `FlightRuntime` |
| FlightRuntimeOptions | `manualMode=false` | `manualMode=true` | `manualMode=true` |

- `mission_source=simulation` 且 `mission_file` 为空时，使用内置 `defaultHoverMission()`
  （与 `config/missions/hover.yaml` 数值一致：原点起飞到 0.8 m、hold 2 s、容差 0.08 m / 0.12 m/s、
  速度 0.30/0.30/0.25 m/s、`land_at_end=true`），并在 README/启动信息中说明来源；它只在配置显式
  声明 simulation 来源且未给任务文件时使用。
- 任务文件解析或校验失败退出 2。驱动用本次加载的 `config.missionFile` 装配任务。
- 输出授权：
  - simulation 仅接受 `simulation_only`（`dry_run` 会被驱动直接拒绝，退出 2），sink 永远是仿真 sink。
  - replay 仅接受 `dry_run`（ConfigLoader 已拒绝其它值）；驱动再次校验 `mode=replay`、
    `authorization=dry_run`、sink 为 `Recording` 且 `isRealHardware=false`；`--allow-real-output` 被 CLI 拒绝。
    回放进程不包含 ROS 头文件、不构造 bridge、不创建任何真实输出路径；`hardware_verified` 标志不能改变 sink。
  - onboard 见“onboard 驱动与授权”。

## simulation 驱动

每控制周期 `dt = config.algorithm.timing.control_period_ms`（默认 20 ms）严格按以下顺序执行：

1. `plant.stepTo(t)`：先推进机体到当前业务时刻（消费上一周期 sink 收到的命令），保证本周期
   `OutputGate` 发出的命令 `sampleTime == t`，不会被 `QuadrotorPlant` 判为“未来命令”。
2. 采样遥测 + 导航：`sampleTime = t`，`availableTime = t + telemetry_latency`；每控制周期一批。
3. TMF 采样：按标称频率在控制网格上由定时器触发——`32×32 → 15 Hz`、`16×16 → 30 Hz`；
   实际采样时刻取当前控制 tick（可能整周期化，30 Hz/15 Hz 在 20 ms 网格上呈 60/80 ms 交替等），
   全部采样时刻记录到 summary（`nominalHz, samples, mean/min/maxIntervalMs, actualHz, samplingGrid="control_period"`）。
   `availableTime = sampleTime + tmf_latency + jitter`（抖动可负，但不会早于 `sampleTime`）。
4. 事件带 `availableTime` 进入 pending 队列，按 `availableTime` **稳定排序**；仅交付
   `availableTime <= t` 的事件：调用 `runtime.submitTelemetry/submitNavigation/submitTmf`，
   同时 `recorder.recordTelemetry/recordNavigation/recordTmf(availableTime, ...)`。
5. `runtime.poll()`：manual scheduler 执行到期任务；同一 poll 内可完成
   `input → navigation → control → output → background` 链（OutputGate 发送的命令由
   `SimulationCommandSink` 在本 poll 中交给 plant，影响下一周期 `stepTo`）。
6. `evaluator.record(plant.truth(), snapshot.missionReference.targetPositionEnuM,
   snapshot.missionReference.header.valid)`：每控制周期记录一次真值。
7. 终止：`session==COMPLETE && mission==completed` 或 `sessionTerminal && missionTerminal`
   （fault/cancel）→ 立即结束；否则若 `t - startTime >= duration_s` → `duration_reached` 结束；
   否则 `clock.advance(controlPeriod)`。`--duration-s` 覆盖场景 `duration_s`（上限 30 天保护）。

装配细节：`QuadrotorPlant` 初始真值 = `mission.home_position_enu_m`（z 取 `world.ground_height_m`）、
`home_yaw_enu_rad`、速度 0、未解锁/未 Offboard/landed、`restartEpoch=1`、`frameResetEpoch=0`；
`SimulationWorld(ground_height_m, boxes)`；`SimulationSensorSuite(config, simulation, world)`；
`SimulationEvaluator(world, groundHeightM)`；`SimulationClock(0)`；`manualMode=true`。

运行结束（先抓取终态，再 `runtime.stop()` 以便未终态会话不被 teardown 改写为 fault）：

- `<output-dir>/replay.jsonl`：`ReplayRecorder` 元数据 + 按 `availableTime` 顺序记录**已交付**的输入事件
  （telemetry/navigation/TMF）；**不含真值**，不记录未交付的 pending 事件（summary 的
  `events.pendingAtEnd` 记录其数量，通常为最后 tick 的 2~3 条）。metadata：
  - `schema="bb.replay.v1"`、`recordedAtWall`（真实 UTC 墙钟，毫秒精度）、
    `vehicleId=config::kVehicleId`、`platform=config::platformName()`、`applicationMode="simulation"`；
  - `gitBaseline/gitDirty/submoduleStatus/buildType`：仅当编译期定义 `BB_GIT_BASELINE` /
    `BB_GIT_DIRTY` / `BB_SUBMODULE_STATUS` / `BB_BUILD_TYPE`（字符串宏）时使用，否则 `"unknown"`，不伪造；
  - `calibrationVersion`（取自配置标定）、`missionName`、`scenario`、
    `timeSource="simulation"`、`inputSource="simulated_sensor_suite"`。
- `<output-dir>/simulation-summary.json`：`schema=bb.simulation-summary.v1`，包含：
  - `scenarioPath/scenario/simulation` 参数、`authorization`、`missionDefinition`；
  - `state` / `session`（id、state、terminal、transitions 与 `transitionList`）/ `mission`；
  - `guard`（status、inputState、blocked、nearestLaneDistanceM、requiredStopDistanceM、lanePointCount、reason）；
  - `evaluator`（samples、collisionSamples、landedAfterFlight、disarmedAtEnd、maxSpeedMps、maxAltitudeM、
    maxPositionDeviationFromTargetM、summary）；
  - `timing`（controlPeriodMs、controlTicks、simulatedDurationS、**actualControlHz**、wallElapsedS、termination、
    telemetryNavigationSampleBatches、clock 统计、**tmf 采样计数/标称/实际频率/间隔**）；
  - `events`（generated/delivered/pendingAtEnd/recorded/submitRejected/byType）、`counters`（RuntimeCounters）；
  - `commands`（gateAccepted/gateSent/sinkSent/sinkClosed/plantAccepted/plantStale/plantHistorySize/plantLastRejectReason）；
  - `plant.truth`（终态真值，仅本 summary 用于评价；不进 replay.jsonl / 业务输入）；
  - `runtimeLastError`、`criteria`（逐项）、`complete`、`exitCode`、`exitReason`、`loopError`、`writeFailure`；
  - `outputs`（replay/commands/summary/log 绝对路径、replayEvents）与 `replayMetadata`。
- 仿真和回放都输出 `commands.jsonl`，同任务、相同参数时可逐行比较，跳过 `sink` 字段。
  两份摘要均含 `avoidanceEnabled` 及回波入图、投影失败、停止、闭锁计数。仿真单独输出 `navigationTrack`，见[评价器](../simulation/README.md#simulationevaluator)。

## replay 驱动

1. 读取配置并校验：`mode=replay`、`output.authorization=dry_run`；`replay_file` = `--replay-file` 覆盖
   `config.replay_file`；`loadReplayFile` 校验 schema/字段/时间整数/事件 `availableTime` 非递减；
   文件缺失或格式错误退出 2；无事件 → 错误退出 2（无法确定初始时刻）。
2. 强制 `mission_file` + `ConfigMissionSource`（为空/无效退出 2）。
3. 仅创建 `RecordingCommandSink`（`isRealHardware=false`，容量 1,000,000）与 `ReplayClock`；不 include/构造
   ROS 或 MAVROS 对象。
4. 本工程仿真录制（`timeSource=simulation`、`inputSource=simulated_sensor_suite`）从 0 起按控制周期推进。
   20 ms 周期下，25 ms 才可用的首包会在 40 ms 交付。其他来源用 `max(0, earliestEventAvailable - controlPeriod)` 起播。
5. 循环（每 tick 增加 `controlPeriod`）：
   - 交付所有 `availableTime <= t` 的事件（受 `--max-events` 限制），按类型调用
     `submitTelemetry / submitNavigation / submitTmf / submitMissionCommand`（录制中的 mission_command 也按到期
     提交；ConfigMissionSource 仍会在首个控制周期发 Start，活动任务期间重复 Start 被 MissionManager 忽略）；
   - `runtime.poll()`；
   - 终止判定：`session==COMPLETE && mission==completed` → 完成；`sessionTerminal && missionTerminal`
     → fault/cancel 结束；输入耗尽（或达到 `--max-events`）后进入 **1 s tail**（每 tick 继续 poll，无新输入），
     直到终态或 tail 结束；事件耗尽后若仍未终态即退出循环。
   - `--speed > 0` 时在推进到下一 tick 前 `sleep_until(wallStart + (t-initial)/speed)`；默认 0 不做任何墙钟等待。
6. 抓取终态后再 `runtime.stop()`；输出（写入失败 → 退出 1）：
   - `<output-dir>/commands.jsonl`：按发送顺序每行一条记录，键顺序：
     `sequence, time(秒), purpose("prestream"|"flight"), velocity[m/s ENU], yaw(rad), sessionId, sink("recording")`，
     后附 `timeNs`（精确整数纳秒）与 `yawRate`。
   - `<output-dir>/session.jsonl`：`stamp(秒), stampNs, state, phase, reason`（`FlightSession::Transition` 顺序）。
   - `<output-dir>/replay-summary.json`（`schema=bb.replay-summary.v1`）：配置/回放文件/输出目录/日志路径、
     `controlPeriodMs`、`initialTimeNs`、`earliestEventAvailableTimeNs`、`initialPhaseOffsetNs`、
     `firstControlTickNs`、`endTimeNs`、`simulatedDurationS`、`pacing`、`ticks`、`events`
     （total/delivered/remaining/maxEvents/submitRejected/byType）、`session`、`mission`、`complete`、
     `partial`、`status("complete"|"partial"|"fault"|"output_failure")`、`exitReason`、`exitCode`、
     `fault`（present/observedDuringTail/sessionState/missionState/runtimeLastError）、`sink`（recording/isRealHardware=false/
     sentCount/droppedCount）、`commands`、`counters`、`runtimeLastError`、`writeFailure`、`metadata`
     （回放文件元数据原样回显）、`outputs`。
7. 退出码见“退出码”表。截断/不完整录制：若输入耗尽后 tail 内因遥测/导航超时闭锁，summary 记
   `fault.present=true`、`status="partial"`、`exitCode=3`，stderr 给出 `status=partial exitCode=3 reason=...`。

## onboard 驱动与授权

- 非 ROS 构建（`BB_BUILD_ROS2=0`）：`runOnboard` 立即打印错误（提示需要 `BB_BUILD_ROS2=ON`），退出 2；
  不加载配置、不启动 bridge、不等待。
- ROS 构建：加载 onboard 配置 → 构造 `RealClock` → 构造 `Ros2MavrosBridge`
  （`nodeName="bb_core"`、`mavrosNamespace=config.mavros_namespace`、`clock`；回调通过原子指针把
  telemetry/navigation/TMF 投递到 `runtime.submit*`）→ `bridge.start()`（失败退出 1）→ 决定 sink：
  - `config.output.authorization == dry_run`：`RecordingCommandSink(65536)`；即使命令行给了
    `--allow-real-output` 也只警告、不启用真实输出。
  - `config.output.authorization == real_hardware`：
    - 必须先满足 ConfigLoader：`hardware_verified=true` + 标定 `provenance=measured`；
    - 必须显式传 `--allow-real-output`，否则打印明确错误并退出 2，**绝不降级为 dry_run 继续运行**；
    - 通过后调用 `bridge.createCommandSink()`（名称 `mavros`、`SinkKind::Mavros`、`isRealHardware=true`），
      校验失败退出 1；
  - `simulation_only` 在 onboard 由 ConfigLoader/驱动拒绝。
- 随后 `runtime.initialize()/start()`（失败 → stop bridge + runtime，退出 1）→ 把 runtime 指针交给 bridge 回调 →
  安装 SIGINT/SIGTERM handler → 等待：信号到达、或 `--exit-after-session` 且 `sessionTerminal()`、
  或 runtime 意外停止（退出 1）。
- 结束顺序：先断开回调指针 → `bridge.stop()` → `runtime.stop()`（排空日志、关闭 sink）。
  退出码：信号优雅停止 0；`--exit-after-session` 且 COMPLETE 0，否则 1；启动/初始化错误 1。
- 不连接/不武装/不切换 PX4 模式、不主动发命令：只有 `OutputGate` 会在收到飞控遥测并进入会话后
  才通过 sink 发送。`--exit-after-session` 在无任何 MAVROS 输入时会一直等待（会话未建立），
  需用 SIGINT/SIGTERM 结束。

## ProcessSupervisor 行为

- 子进程用 `fork()` + `execv()` 启动（无 shell）；子进程重置 SIGINT/SIGTERM 为默认并解除阻塞。
- 主循环每 ~20 ms 以 `waitpid(WNOHANG)` 回收子进程；打印简洁生命周期日志到 stderr（`[bb_onboard] ...`）。
- 规则：
  - `bb_core` 先退出：向仍在运行的 `bb_vision` 发 SIGTERM；返回 `bb_core` 退出码（0/非零/128+signal）。
  - `bb_vision` 先退出：
    - 退出码 0（如 cameras disabled、或自身正常结束）→ 只记录一次日志，继续等待 `bb_core`；
    - 非零退出或被信号终止 → 标记失败、向 `bb_core` 发 SIGTERM、等待回收，返回非零
      （优先 `bb_core` 已正常退出时的非零码，否则 vision 的退出码；core 被我们 SIGTERM 杀死时返回 vision 非零码）。
  - 收到 SIGINT/SIGTERM：转发同一信号给所有仍在运行的子进程并等待；优雅退出返回 `bb_core` 的退出码；
    若宽限 `graceTimeout` 内未退出则发送 SIGKILL，并持续 `waitpid` 回收（`killTimeout` 只是 SIGKILL 后的
    兜底轮询等待，不放弃回收），始终不留僵尸/孤儿；被信号杀死返回 `128+signal`。
  - 启动错误（找不到/不可执行 `bb_vision`、`bb_core`，或 fork 失败）：打印明确错误，退出 2。
- 有界关停配置（F-06 / F-12）：
  - `SupervisorConfig` 提供显式 `graceTimeout`（默认 `kDefaultGraceTimeout = 5 s`）与 `killTimeout`
    （默认 `kDefaultKillTimeout = 2 s`）；非正值由 `runSupervisor` 归一化回安全默认并记录日志。
  - 三个薄入口在启动子进程前调用 `applyConfiguredShutdownTimeout`：从 `--config` 读取
    `algorithm.timing.shutdown_timeout_ms`（ConfigLoader 已校验 `[1, 3600000] ms` 且 mode 匹配）作为
    `graceTimeout`；成功时典型值 3000 ms（仓库 `config/runtime/*.yaml` 默认）。父进程只读取该超时字段，
    **不改写子进程参数、不改变输出授权/安全门槛、不改变退出码逻辑**；子进程仍独立加载配置并执行全部校验。
  - 父进程读取失败（缺 `--config`、缺省/非法 `shutdown_timeout_ms`、配置缺失/损坏、mode 不匹配）时：
    打印 `shutdown timeout fallback (...)` 并回退安全默认 **5 s**（保持 F-06 修复前语义），仍继续启动/监督
    子进程；绝不因父进程读配置失败而提前退出、放宽授权或改变子进程行为。`--help` 与 `bb_onboard` 缺
    `--config` 的既有语义在读取配置之前处理，保持不变。父进程与子进程均向 `loadApplicationConfig` 传入 `--mission`，各自独立校验。
  - 实际生效值在启动时记录：`shutdown policy: grace=<ms> ms, kill=<ms> ms`；SIGKILL 升级日志同时标注
    实际宽限值（`graceful stop timed out; sending SIGKILL to remaining children (grace=<ms> ms)`）。
  - `algorithm.timing.startup_timeout_ms` 只约束 SIH/SITL 进入会话前等待 setpoint 订阅者的时间。supervisor 不实施全局启动截止。
  - F-06 边界：本修复保证**进程层**有界退出（配置宽限 + SIGKILL + 回收）。若 `FlightRuntime::stop()` 在
    子进程内被永不返回的 sink 阻塞，子进程无法在宽限内优雅退出，只能由 supervisor SIGKILL；进程内
    `stop()` 仍无界，属于已知残余（未修改 `FlightRuntime`/`OutputGate`）。
- `bb_onboard` 的 vision 参数只从原始参数中取 `--config` 与 `--output-dir`（`--opt value` 或 `--opt=value`）；
  不把 `--mode` 或其它选项传给 vision。`--config` 缺失时 supervisor 直接退出 2 并打印用法。

### 有界关停补充验证（F-06/F-12，2026-12-29）

- 构建（目标级，`flock /tmp/bb-build.lock`）：
  `cmake --build <批次>/build --target integration_SupervisorShutdownTest integration_ApplicationSmokeTest bb_onboard bb_simulation bb_replay -j2` 成功。
- `integration_SupervisorShutdownTest`：**7/7 通过**（0.93 s）。覆盖：`shutdown_timeout_ms` 读取与 `--config=value`；
  缺配置/缺键/非法值（0、负数、非整数）/损坏 YAML/mode 不匹配回退 5000 ms；非正 `SupervisorConfig` 超时
  回退 5000/2000 ms 并记录日志；子进程忽略 SIGTERM 时配置 300 ms 宽限后 SIGKILL、返回 137、耗时有界
  （346 ms，断言 ≥300 ms 且 <5 s）且无残留/僵尸；正常子进程在 3000 ms 宽限下 50 ms 内退出 0；vision 先
  异常退出 exit 7 停 core；core 先异常退出 exit 5 停 vision。
- `integration_ApplicationSmokeTest`：**13/13 通过**（22.85 s），既有监督器/仿真/回放语义回归通过。
- 入口端到端（临时目录复制 `bb_onboard`/`bb_simulation`/`bb_replay` + 假 `bb_core`/`bb_core_sim`/`bb_vision`
  脚本，日志见 `evidence/shutdown-h/entry-*.log`）：三个入口均按 300 ms 宽限转发 SIGTERM 并在 ~21–41 ms 内
  正常退出；`bb_simulation` 子进程忽略 SIGTERM 时 0.323 s 后 SIGKILL、exit 137、无残留；`shutdown_timeout_ms`
  缺键/值 0/缺配置文件时回退 5000 ms 并继续启动子进程（假子进程 exit 0 → supervisor exit 0）；三个入口
  `--help` exit 0 且不读配置，`bb_onboard` 缺 `--config` 仍 exit 2。

## 已执行验证（2026-12-29，WSL Ubuntu-24.04，g++ 13.3.0）

构建与测试（独立构建目录 `<批次>/app-build`，`-DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON -DBB_BUILD_TESTS=ON`）：

- `ninja -C app-build -j2`：成功（全部库/4 入口 + `bb_vision` + 24 个测试可执行文件）。
- `ctest --test-dir app-build --output-on-failure -j1`：**24/24 通过**（9.49 s），含
  `unit_CommandLineTest` **17/17**、`integration_ApplicationSmokeTest` **13/13**。
- ROS 2 构建 `<批次>/app-build-ros2`（`-DBB_BUILD_ROS2=ON`，先 `source /opt/ros/jazzy/setup.bash`）：
  configure 成功（找到 `mavros_msgs 2.15.1`、`rclcpp` 等），`ninja -C app-build-ros2 -j2 bb_core bb_vision
  bb_onboard bb_simulation bb_replay` 成功（63 步）。该目录另构建并运行了本模块两项测试：`unit_CommandLineTest` 17/17 通过、`integration_ApplicationSmokeTest` 12 通过 + 1 跳过（`OnboardNonRosBuildIsRejectedClearly` 在 ROS 构建下按设计跳过）；其余测试未在 ROS 构建目录构建/运行（日志：`evidence/application/ros2-*.log`）。
  注意：ROS 构建的 `bb_core`/`bb_vision` 运行前必须 source ROS 环境，否则动态加载器失败（exit 127）；
  `bb_onboard --help`/`bb_simulation --help` 在未 source 时也输出 0，但 onboard 实际运行需要 ROS 环境。

实际运行结果（输出保存在批次 `evidence/application/`，汇总见 `run-matrix.txt` 与 `cli/` 日志）：

| 用例 | 命令（核心） | 结果 |
| --- | --- | --- |
| 仿真（核心） | `bb_core_sim --mode simulation --config config/runtime/simulation.yaml --output-dir evidence/application/sim-hover`（或对外 `bb_simulation`） | exit 0；COMPLETE；landedAfterFlight=true、disarmedAtEnd=true、collisionSamples=0；13.08 s；655 ticks；1504/1507 事件交付；TMF 197 采样（标称 15 Hz，实际 14.98 Hz，60/80 ms）；603 命令；`replay.jsonl` 可被 `loadReplayFile` 读取 |
| 仿真（supervisor） | `bb_simulation --config .../simulation.yaml --output-dir .../sim-hover-supervisor` | exit 0；与上一致 |
| 回放（核心） | `bb_core --mode replay --config .../replay.yaml --replay-file .../sim-hover/replay.jsonl --output-dir .../replay-hover` | exit 0；COMPLETE；events 1504/1504；655 ticks；603 命令；session transitions 与仿真逐项一致（2.02/5.4/7.4/12.06/13.06 s）；`initialTimeNs=0, earliestEventAvailableTimeNs=20000000, initialPhaseOffsetNs=20000000, firstControlTickNs=20000000`；`commands.jsonl` 全为 `"sink":"recording"` |
| 回放（supervisor） | `bb_replay --config .../replay.yaml --replay-file ... --output-dir .../replay-hover-supervisor` | exit 0 |
| 回放速度 | 上行加 `--speed 100` | exit 0；wallElapsedS=0.131 s（13.06 s 业务时长，约 100×） |
| 回放截断（600 行） | `--replay-file inputs/truncated-600.jsonl` | exit 3；`status=partial`、`partial=true`、`exitReason=input_exhausted_before_complete_runtime_fault_observed`、`fault.present=true`（FAULT_LATCHED/navigation_timeout），delivered 599/599、remaining 0 |
| 回放 max-events | 上行加 `--max-events 100` | exit 3；`status=partial`、`exitReason=max_events_reached_before_complete`、delivered 100、remaining 1404 |
| 仿真时长覆盖 | `--duration-s 5` | exit 1；`termination=duration_reached`、`exitReason=criteria_failed`（4 项 FAILED、collisionSamplesZero=ok）；仍写出 replay.jsonl/summary |
| CLI 错误 | 无参数 / 未知参数 / 模式不匹配 / 非 ROS onboard / 错误数值 | exit 2；中文/英文说明 + 用法（见 `cli/*.stderr`） |
| 监督器帮助 | `bb_onboard/bb_simulation/bb_replay --help`；ROS 构建 `bb_core --mode onboard --help`、`bb_vision --help` | exit 0 |
| 非 ROS 下 `bb_onboard` | `bb_onboard --config .../onboard.yaml --output-dir .../onboard-nonros-supervisor` | exit 2：vision 报需要 ROS 2、core 报需要 `BB_BUILD_ROS2=ON`；supervisor 停掉另一子进程并返回 core 的 2；无残留进程 |
| ROS onboard dry-run | source ROS 后 `bb_core --mode onboard --config .../onboard.yaml --allow-real-output --exit-after-session --output-dir .../ros-onboard-dryrun` + 4 s SIGINT | exit 0；`sink=recording`（`allow_real_output=true` 但配置 dry_run 仅警告）；SIGINT 优雅停止；debug 日志 `setpoints=0` |
| ROS 真实授权（拒绝） | 临时 `real_hardware` + measured 标定配置，**不加** `--allow-real-output` | exit 2；输出 “refusing to start and refusing to downgrade to dry_run”；未创建 bridge（不启动即拒绝） |
| ROS 真实授权（允许） | 同上 + `--allow-real-output` + 4 s SIGINT（无 MAVROS 输入） | exit 0；`sink=mavros`、`allow_real_output=true`；**0 条命令发送**（bridge 统计 `setpoints=0`），仅创建 ROS 节点；无真实设备连接/解锁/输出 |
| ROS `bb_onboard` + vision | source ROS 后 `bb_onboard --config .../onboard.yaml --output-dir .../ros-onboard-supervisor` + 4 s SIGINT（onboard.yaml 当前 cameras.enabled=true，无相机设备 → vision 以 0 帧运行） | exit 0；supervisor 转发 SIGINT；`bb_core exit code 0, bb_vision exit code 0`；vision 写出 `vision_summary.json`；无残留进程 |
| 监督器语义（脚本子进程） | `integration_ApplicationSmokeTest` 内用临时 `bb_core`/`bb_vision` shell 脚本调用 `runSupervisor` | core exit 5 → 停 vision 并返回 5；vision exit 7 → 停 core 返回 7；vision exit 0 → 继续等 core 并返回 0；core exit 0 → 停 vision 返回 0；SIGTERM → 转发两者、均 0 退出、返回 0；子进程 PID 经 `kill(pid,0)==ESRCH` 校验已回收；缺同级可执行返回 2 |
| 非 ROS 缺失 `bb_vision` | probe 副本中 `bb_onboard --config ...` | exit 2；明确报缺 `bb_vision` |

说明：`onboard/config/runtime/onboard.yaml` 在验证期间由 lead 切换为 `cameras.enabled=true`；
在无相机硬件的环境下 `bb_vision` 启动后持续运行直到收到 SIGTERM（0 帧、0 检测），符合
“vision 正常常驻、supervisor 转发信号并等待”的契约。

## 早期 app-build 验证的范围与限制

- **未连接真实设备/飞控**：未启动 MAVROS/PX4、未连接相机、未解锁、未发送任何真实 setpoint；
  `sink=mavros` 仅验证了对象创建和 0 输入下 0 发送，**不是**实机或台架验证。
- **ROS 输入链路未做在线验证**：onboard dry-run 只验证 bridge 启动/停止与 0 消息统计；
  未用真实 MAVROS/VIO/TMF 话题回放数据验证回调到 `submit*` 的全链路，也未验证
  `--exit-after-session` 在真实会话 COMPLETE 时的退出路径（仅验证信号停止与授权分支）。
- **ROS 构建目录只运行了应用相关两项测试**：`app-build-ros2` 构建 5 个可执行目标并运行
  `unit_CommandLineTest`（17/17）与 `integration_ApplicationSmokeTest`（12 通过 + 1 跳过）；
  其余 22 项 ctest 结果来自非 ROS 构建 `app-build`。ROS 构建下 `ApplicationSmokeTest` 的
  onboard 非 ROS 断言为 `GTEST_SKIP`，onboard 实际行为由上面的手工用例覆盖。
- **`bb_vision` 由视觉模块负责**：本模块只按约定启动/监督；相机采集、检测与 `vision_summary.json`
  的正确性未由本模块验证（本次仅观察到 0 帧正常退出/信号停止）。
- **`gitBaseline/gitDirty/submoduleStatus/buildType`** 默认 `"unknown"`：CMake 目前未注入这四个编译期宏；
  需要时可在独立构建中以 `-DBB_GIT_BASELINE=\"...\"` 等传入（本模块不伪造 git 状态）。
- **仿真 TMF 采样**在控制网格上触发，并非硬件 TMF 的精确 15/30 Hz：20 ms 控制周期下实测 32×32 为
  60/80 ms 交替（14.98 Hz）；实际频率/间隔记录在 summary 中，不能当作器件时序验证。
- **obstacle 场景**仅做过 8 s 短跑（`--duration-s 8`），以 exit 1 结束（未完成全部判据），
  未作为通过的完整场景；默认 hover 场景是本次验证通过的场景。
- **回放 tail 固定 1 s**：不完整录制在输入耗尽后最多再推进 1 s；需要更长时间才能完成终态的截断录制
  仍为 PARTIAL（3），summary 会带 `fault` 标记。
- **SIGKILL 升级路径**已由 `integration_SupervisorShutdownTest` 与入口端到端脚本验证（配置 300 ms 宽限，
  子进程忽略 SIGTERM → 宽限后 SIGKILL、exit 137、waitpid 回收、无残留）；默认 5 s 回退与 2 s `killTimeout`
  路径未逐一做长时实测。
- **F-06 进程内残余**：进程层有界退出不代表 `FlightRuntime::stop()` 有界；若 sink 永不返回，子进程仍只能被
  supervisor SIGKILL，进程内 `stop()` 无界。未修改 `FlightRuntime`/`OutputGate`。
- **`--speed` 实时节拍**只验证了 100×（0.131 s wall）；未做 1× 长时回放或调度抖动精度测量。
- 补充说明：仿真中的 arm/disarm、落地判定、评价指标均为仿真模型假设，不能证明实机行为；
  `onboard.yaml` 的 CAD 标定 `provenance=cad_derived_unverified` 仅用于 dry-run，真实输出所需的
  `measured` 标定在本次验证中使用的是测试副本（`evidence/application/configs/tof_measured_test_only.yaml`），
  **不是**实测标定数据，也不代表真实输出已获准。


## SITL / SIH test-only 入口与 TMF 配置接线（纠偏后集成）

- `bb_onboard`/`bb_core` 仅在显式 `--environment sitl/sih` 时启用 test-only MAVROS sink（`mavros_test_only`；强制 `hardware_verified=false`、`allow_real_output=false`、拒绝 measured/real_hardware 组合；复用既有预流/回读/Guard/时间/速度/倾角门）。`--environment` 与 `--allow-real-output` 互斥，非 onboard 模式或 `--sih-pid*` 未配 sih 均拒绝。默认 `dry_run` 与 `real_hardware` 授权不放宽。
- SIH：`--sih-pid <pid>` 或 `--sih-pid-file <path>`（仅 sih，互斥，正整数）；`bb_onboard` 启动前读 PID 文件并做 `/proc` 校验（exe 后缀 + `PX4_SIM_*` 环境），失败退出码 2、不创建输出/日志。`px4_sih_wrapper.sh` 写真实 PID 文件；launch 默认 `/tmp/bb_sih_pid_<domain>.pid`。
- TMF 输入接线：`OnboardDriver` 现从 YAML `sensor.cameras.tmf_topic` 与 `sensor.tmf` 设置 `Ros2MavrosOptions::tmfTopic/tmfConfig`；旧 16UC1 话题与增强 `tmf8829_v1` 话题 `/boom_birds/tmf_raw`（默认）均经 `Ros2MavrosBridge` 分派；见 `src/hal/ros2/TMF_INPUT_CONTRACT.md`。
- `--environment` 只能通过命令行选择。隔离 PX4 仿真与默认降落失败记录见[验证记录](../../docs/VERIFICATION.md)。
