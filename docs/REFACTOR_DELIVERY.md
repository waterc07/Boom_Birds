# Boom_Birds 上位机 C/C++ 重构交付说明

批次：`refactor-20261229-01`（2026-12-29，Asia/Shanghai）
正式源码根：WSL Ubuntu-24.04 `/home/waterc/workspace/Boom_Birds`
批次材料根：`/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/`
原交付快照为 **PARTIAL**。下文保留原批次数据。后续 Tag 闭环、恢复控制、里程计、PX4 回环与交叉构建见[验证记录](../onboard/docs/VERIFICATION.md)。

> **最新功能进度以 [docs/FUNCTIONAL_MIGRATION_MATRIX.md](FUNCTIONAL_MIGRATION_MATRIX.md) 为准**；本文件 §4/§5/§6.2/§7 已按纠偏后集成更新，历史轮次记录保留于 §6.3 供追溯，不再新增轮次流水账。

> 本文严格区分：已设计 / 已实现 / 已构建 / 离线测试 / 回放 / 仿真 / 目标平台 / 部署 / 台架 / 实飞。
> 本轮**没有**提交或推送 Git，**没有**连接、修改、部署真实设备，没有烧写、解锁、实飞或降低安全限制。
> 所有验证证据在批次 `evidence/`、`review/` 与 `onboard/docs/VERIFICATION.md`；未验证项不标通过。

## 0. 一页结论

| 用户要求 | 状态 | 摘要与证据 |
| --- | --- | --- |
| 全工程审计 | COMPLETE（只读） | Python 676 行清单（136 正式运行文件/33,110 LOC）、架构/深度/TMF/飞控/感知导航/构建/基线测试审计，位于 `audit/` |
| C++20 基础框架与模块落地 | COMPLETE（范围见下） | `onboard/` 176 文件、150 个 .cpp/.hpp（36,146 行）、30 个测试源；目标 `bb_core/bb_vision/bb_onboard/bb_simulation/bb_replay` + 内部 helper `bb_core_sim`；`bb_app_core` 不链接 `bb_sim_core`（第十二轮目标级隔离）；模块 application/runtime/clock/databus/scheduler/logger/health/hal/perception/mission/flight/simulation/config/common |
| Python 自研运行逻辑迁移 | **PARTIAL（纠偏后显著推进）** | 速度主线/TMF/任务/会话/仿真/回放/下视 AprilTag/基础框架；纠偏后新增导航轨迹与旧路线任务执行（仿真端到端）、回波图/障碍跟踪/避障恢复（最小运行时接入）、TMF 真实契约、相机/前视离线、Tag 任务、旧回放转换+epoch>1、SITL/SIH 环境策略与 test-only 入口、Gazebo 软件资产、台站只读核心、旧行为金样对照。未迁：完整 EGO 在线轨迹/失锁重定位/全局检索、CAD 净空与自动绕行、观测攻击/移动布障、前视运行时/实测标定与模型、完整 PX4 协议/解锁模式/Land/失效、旧评估评分、旧自动测试全量、网页复飞/空地/地形净空。逐功能见 [FUNCTIONAL_MIGRATION_MATRIX.md](FUNCTIONAL_MIGRATION_MATRIX.md) 与 [MIGRATION.md](../onboard/docs/MIGRATION.md) |
| 速度控制主线统一 | COMPLETE（软件闭环） | VelocityController + OutputGate + FlightSession + Ros2MavrosBridge；仿真/回放/正式入口共用；VIO↔PX4 速度一致性门已在仿真/回放启用（第四轮），真实 ROS 桥经 MAVROS local_position/velocity_local 提供速度估计（第八轮，环回验证）；真实 MAVROS/PX4 未验证 |
| TMF8829 统一 | PARTIAL | 采样位姿用于 Guard 和回波地图；`tmf8829_v1` 支持 mask 与显式无回波。旧 16UC1 路径保守处理未知分区。真实发布端、时间同步和标定待验证。 |
| 进程/线程/调度 | COMPLETE（主线）；F-16 残余 | 两主要进程 bb_core/bb_vision；五任务 Input/Navigation/Control/Output/Background；Event/Periodic/Background 调度；manual 模式确定性回放/仿真；TaskMetrics 新增实测频率 measuredFrequencyHz 与 epoch 重锚（第六轮）；**仍一任务一线程**（F-16 残余） |
| 仿真/回放统一 | COMPLETE（自研仿真 + 旧回放转换）+ PARTIAL（SITL/SIH/Gazebo 软件）/ NOT RUN（实跑） | 仿真与回放共用正式 `FlightRuntime`；路线任务仿真端到端；旧回放转换器/epoch>1；真值只进独立评价器；SITL/SIH 环境策略/test-only 入口/launch 与 Gazebo 资产/preflight 已实现，真实 Gazebo/PX4/MAVROS 实跑未验证（headless 生成传感器世界 SIGSEGV） |
| RPi5/RK3576 适配 | PARTIAL | 平台抽象/只读能力探针/条件构建（`BB_PLATFORM`）；**未交叉编译、未上板、RKNN/RGA 未接入** |
| 配置/构建/入口/依赖 | COMPLETE（x86_64 Debug/Release/ASan/ROS/install） | CMake 目标化、plain cmake/colcon 兼容、配置 schema/校验、`BB_VEHICLE_ID=1` 编译期拒绝 0/2、安装后入口、构建元数据 |
| 自动化测试回归 | 新栈 L3 通过；L4 sanitizer 待最终阶段重跑 | 最新 L3：Debug 49/49（39 单测 + 10 集成，16.06 s）；ROS 50/50（17.57 s）；ASan/UBSan、TSan、Release 历史结果仅覆盖纠偏前 29 项旧集，纠偏后新增 20 项尚未在 sanitizer/Release 下重跑；旧 Python 关键子集只读通过（见 §5）；旧 225 文件未全量迁移 |
| 独立审查与修复复验 | 八轮独立审查/复验 | 第一轮 foundation + architecture gap；第二轮 round2-*；第三轮 round3-*（R3-01/R3-02）；第四轮 round4-*（R4-01..06）；第五轮 round5-*（R5-01..06）；第六轮 round6-*（R6-01..04）；第七轮 round7-*（P2-1 目标级真值隔离 FIXED，R7-01..04 已处理）；第八轮 round8-*（G-04 断档注入/FIFO 注入独立复核 FIXED、稳定性 repeat；R8-01..03 已处理；无 P0/P1/P2）；开放项见 §7 |
| 文档 | COMPLETE（范围见 §9） | onboard/README、ARCHITECTURE、VERIFICATION、MIGRATION、模块 README、根 README/STATUS/REQUIREMENTS/DECISIONS D-108、本交付说明；旧的未验证声明保持 |
| 真实硬件/台架/部署/实飞 | **NOT RUN / BLOCKED** | 无飞控/相机/TMF/实板连接；无实机标定；无部署/烧写/解锁/实飞；真实输出默认关闭 |

**最需要读者注意的未完成项**：全量 Python 迁移未完成；真实硬件与 Gazebo/PX4 端到端未验证；F-04 一致性门真实 ROS 软件链路已接通（仿真/回放 + MAVROS velocity_local 环回，真实 MAVROS/PX4 未验证）；F-06/F-07 残余/F-12 保留键/F-16 残余（一任务一线程）/F-17 实机未验证等安全/行为项仍开放或部分修复（§6、§7）；真实 TMF 发布端与台架证据缺失（真实路径 BLOCKED）；目标级真值隔离已完成（第十二轮：bb_app_core 不链接 bb_sim_core；仿真/评价仅在 bb_sim_app → bb_core_sim）。

## 1. 工程基线

| 项目 | 值 |
| --- | --- |
| 仓库 | WSL `/home/waterc/workspace/Boom_Birds`，分支 `main` |
| 开工 HEAD | `7c8caf6f530adee27be643fa080ab6ce27f690de`（相对 `origin/main` ahead 1） |
| 开工工作树 | 干净（批次 `BASELINE.md`；无暂存/未暂存/未跟踪） |
| 子模块 | `ego-planner-swarm @ 937b3e39e9971ed8405c73d002ab458a25157978`；`open_vins @ 34950f62c2fd92d698950386ec7eda56047ad8f0` |
| 本轮变更 | **全部未提交**：新增未跟踪 `onboard/`（176 文件）与 `docs/REFACTOR_DELIVERY.md`；修改根 `README.md`、`docs/STATUS.md`、`docs/REQUIREMENTS.md`、`docs/DECISIONS.md`（D-108）、`companion/ros2_ws/README.md`、`companion/ros2_ws/flight/README.md` 及 5 个旧模块 README 的迁移期说明；旧运行代码/旧 Python 未删除。开工后出现未跟踪 `.vscode/`（非本轮交付内容，未修改/未删除） |
| 禁止项执行 | 未 commit/push；未 reset/clean/checkout/stash；未连接/修改设备；未烧写/解锁/实飞；未降低安全限制；未改 `.codegraph` |
| 工具链 | g++ 13.3.0、CMake 3.28.3、Ninja、Eigen 3.4、yaml-cpp 0.8、OpenCV 4.6、GTest 1.14、ROS 2 Jazzy |

## 2. 交付物与目录

- 新 C++ 栈：`onboard/`（说明入口 [onboard/README.md](../onboard/README.md)，架构 [onboard/docs/ARCHITECTURE.md](../onboard/docs/ARCHITECTURE.md)，验证 [onboard/docs/VERIFICATION.md](../onboard/docs/VERIFICATION.md)，迁移 [onboard/docs/MIGRATION.md](../onboard/docs/MIGRATION.md)）。
  - 150 个 .cpp/.hpp（36,146 行）；30 个测试源；6 个可执行目标（5 对外入口 + 内部 `bb_core_sim`）+ 13 个库目标（含 `bb_sim_app`；另 2 个 INTERFACE 目标）。
- 审计：`audit/{python_inventory.csv,architecture_audit.md,tmf_depth_audit.md,depth_dependencies.txt,flight_control_audit.md,perception_navigation_audit.md,build_env_audit.md,ros_interfaces.txt,test_baseline_audit.md}`。
- 第一轮审查：`review/foundation-review.md`、`review/architecture-gap-review.md` + 快照/复现（`review/foundation/`、`review/architecture-gap/`）。
- 第二轮审查：`review/round2-foundation-review.md`、`review/round2-architecture-review.md` + 快照/复现（`review/round2-foundation/`、`review/round2-architecture/`；快照 02:02:57 / 02:03:04）。
- 验证证据：`evidence/`（`asan-*`、`ros-*`、`install-sim-02/`、`sim-run-03/`、`sim-waypoint/`、`replay-default-02/`、`vehicle-id/`、`application/`、旧 `sim-obstacle-01/` 等）。
- 审查清单：`review/USER_TASK_SPEC.md`（压缩版用户要求，逐条对照用）。

## 3. 实际架构与实现

### 3.1 进程与线程

- `bb_core`：五任务 Input(Event) / Navigation(Event) / Control(Periodic 20 ms 初始目标) / Output(Event) / Background(Periodic 1 s)；线程模式一任务一线程 + logger worker +（ROS ON 时）executor；仿真/回放 `manualMode`，驱动线程在同一 poll 链按业务时域确定性执行 Input→Navigation→Control→Output→Background。
- `bb_vision`：ROS 订阅前/下视图像；下视 TagThread 做 OpenCV aruco tag36h11；前视 DetectionThread 仅统计/健康（明确记录 `front detector not configured`，不伪造检测）；输出 `detections.jsonl`/`vision_summary.json`，可选发布观测话题；`--self-test` 合成 ID7 可检出。
- `bb_core`：正式核心（onboard/replay）；不含 `SimulationDriver`/真值评价，`--mode simulation` 被拒绝并提示用 `bb_simulation`。
- `bb_core_sim`：内部仿真核心 helper（由 `bb_simulation` 启动，`--mode simulation`）；链接 `bb_sim_app` → `bb_sim_core`，是唯一包含 `SimulationWorld`/`SimulationEvaluator` 的可执行文件。
- **兼容性说明（R7-04）**：`bb_core --mode simulation` 为第十二轮**有意破坏性变更**（目标级真值隔离）；仓内调用/测试/脚本/文档已全部迁移为 `bb_simulation` 或 `bb_core_sim`，仓外脚本若直接调用 `bb_core --mode simulation` 需同步修改。
- `bb_onboard`：supervisor，定位同目录 `bb_core`/`bb_vision`，转发 SIGINT/SIGTERM；`bb_replay` 监督 `bb_core --mode replay`；`bb_simulation` 监督 `bb_core_sim --mode simulation`。
- 详细数据流/模块职责/依赖见 [onboard/docs/ARCHITECTURE.md](../onboard/docs/ARCHITECTURE.md)。

### 3.2 安全与控制出口

- `FlightSession` 7 态（Waiting/Executing/Landing/WaitDisarm/Complete/FaultLatched/Cancelled 等）；唯一发送权在 `OutputGate`；
  预发送 2 s + Offboard 回读 + 会话/生产者/序号/时间戳/有效期/epoch/cancel 屏障/授权/sink 能力；不积压、不重放。
- `FlightRuntime`：输入 epoch/单调/去重；TMF 入口校验 epoch 与 sampleTime 单调，总线旧 epoch 帧按 Stale；控制快照一致；
  任何 `VelocityController::compute` 失败不再静默：安全门类失败计数 `invalidVelocityCommands` 并 fail-closed；
  输出线程使用最近控制周期快照（遥测/导航/session 同源）且不持 `sessionMutex_` 调 sink；`stop()` 等在途回调结束（安全优先，见 F-06）。
- `real_hardware` 配置硬门：`hardware_verified=true`、实测标定 `provenance: measured`、`require_prestream=true`、
  `require_offboard_readback=true`、`min_prestream_ms>=2000`、`stop_on_invalid/stale_tmf=true`；`allowRealOutput` 只能 CLI 显式给出。
- 仿真/回放/真机隔离：replay 只允许 dry_run + Recording sink；simulation 只允许 dry_run/simulation_only；真值只进独立评价器。
  **目标级隔离（第十二轮完成）**：`bb_app_core` 不再链接 `bb_sim_core`；`SimulationDriver` 移入 `bb_sim_app` → `bb_core_sim`；`bb_core`/`bb_vision`/`bb_replay`/`bb_onboard`/`bb_simulation` 均不含 `SimulationWorld`/`SimulationEvaluator`/`runSimulation` 符号（`evidence/sim-isolation.txt`）；真值仍只进独立评价器。

### 3.3 本轮（含第一轮审查后）关键修复位置

| 项 | 位置 | 说明 |
| --- | --- | --- |
| F-01 | `config/missions/waypoint.yaml`；`src/runtime/FlightRuntime/FlightRuntime.cpp:818` | 航点每段 <1.0 m；非 latch 失败计数并 fail-closed（`velocity_output_gap_or_reset` 仅记录） |
| F-02 | `src/perception/tof/ForwardGuard.cpp:90,211,308`；`inc/config/AlgorithmConfig.hpp` | `minimum_valid_zone_ratio`（0.25）+ 走廊未知分区阻塞 |
| F-03 | `src/runtime/FlightRuntime/FlightRuntime.cpp:403,527` | TMF sampleTime 严格递增；旧 epoch 存储帧按 Stale；计数 `rejectedOutOfOrderTmf` |
| F-05 | `src/config/ConfigLoader.cpp:640-648` | real_hardware 强制预流/回读/≥2000 ms |
| F-09 | `src/mission/MissionManager.cpp:424`；`src/perception/tof/ForwardGuard.cpp:224` | `MissionReference.docking` 仅 Landing/WaitDisarm 且目标≈home |
| F-10 | `src/runtime/FlightRuntime/FlightRuntime.cpp:883`（outputStep） | 预流不再要求导航样本 |
| F-11 | `src/config/ConfigLoader.cpp:531` | 拒绝 `stop_on_invalid/stale_tmf=false` |
| F-14 | `src/runtime/FlightRuntime/FlightRuntime.cpp:159` | stop 后 start 明确失败 |
| F-13(部分) | `src/flight/OutputGate.cpp`、`inc/flight/OutputGate.hpp` | sendMutex 成员化；command epoch 已校验；当前时钟 epoch 已校验（第三轮）；取消提交点/在途语义见 §6.2/§7（第六/七轮） |
| TMF header.valid | `src/perception/tof/Tmf8829Processor.cpp`、`ForwardGuard.cpp` | 无效包头在 Processor/Guard 双重拒绝（第一轮 P0-2） |
| 关停 UAF / 输出锁 / missionStatus | `src/runtime/FlightRuntime/FlightRuntime.cpp`、`src/flight/OutputGate.cpp` | callbackMutex 生命周期、锁外 transmit、状态快照（第一轮 P0-3/4/5） |
| 默认回放 | `onboard/tests/fixtures/replay/basic_replay.jsonl`、`src/application/ReplayDriver.cpp` | 真实 hover 录制替换；初始相位对齐；`DefaultReplayEntryTest` |
| 构建元数据/加速 mask | `CMakeLists.txt`、`hal/common/mavros/MavrosSetpointMapper.*` | Git/构建宏注入；非零加速度 type_mask=2055、零=2503 |
| ROS 桥 mask 一致性 | `src/hal/ros2/Ros2MavrosBridge.cpp`、`src/tests/integration/ros2/Ros2BridgeSmoke.cpp` | 复核发现桥仅接受 2503 会拒绝带前馈的 2055；已改为 2503/2055 均接受并原样发布，smoke 期望 2055；ROS ctest 30/30 |
| G-01 仿真 TMF 零区语义 | `src/simulation/Tmf8829SensorModel.cpp`、`src/tests/unit/SimulationSensorTest.cpp` | `noReturnConfirmed = !anyDropout`：无丢区混合命中帧的未命中 0 区为确认无回波（coverage 完整）；有丢区仍保守 Invalid；新增 MixedEchoWithoutDropoutConfirmsZeroZonesForCoverage；obstacle 场景 exit 0 |
| G-02 走廊未知区漏检 | `src/perception/tof/ForwardGuard.cpp` | 未知分区射线由 near/far 两点改为 0.05 m 步长扫描至近场/目标段；新增 AngledUnknownZoneCrossingNearCorridorIsBlocked |
| G-03 real_hardware 保护绕过 | `src/config/ConfigLoader.cpp`、`src/tests/unit/ConfigLoaderTest.cpp` | real_hardware 强制 `guard.enabled=true`、`minimum_valid_zone_ratio>=0.25`、遥测/导航/TMF/命令时效窗口 <=1000 ms；负向测试 |
| G-04 控制断档 fail-open | `src/runtime/FlightRuntime/FlightRuntime.cpp` | 所有 compute 失败（含 `velocity_output_gap_or_reset`）计数并 fail-closed；不再有豁免分支；第十四轮新增直接注入测试（见 §3.3） |
| G-05 notify/快照顺序 | `src/runtime/FlightRuntime/FlightRuntime.cpp` | 先写 `latestSnapshot_` 再 `notifyOutput()`；两锁分别读取 snapshot/session 的窄窗与快照再验新鲜度边界仍开放（§7） |
| G-06 分区计数信任 | `src/perception/tof/ForwardGuard.cpp` | 校验 `zoneStates` 长度/各状态计数与聚合计数一致；仅 `Target` 分区按深度投影；新增 InconsistentZoneCountsAreRejected |
| G-08 诊断/跨 epoch 序列 | `src/config/ConfigLoader.cpp`、`src/runtime/FlightRuntime/FlightRuntime.cpp` | `stop_on_stale_tmf:false` 报实际键；新 epoch 首帧重置 TMF bus sequence 判新 |
| P1-B 输出故障跨会话 | `src/runtime/FlightRuntime/FlightRuntime.cpp`、`.hpp` | `pendingOutputFault_` 携带 sessionId；取消/轮换/关停竞态导致的 latched 计为取消完成、不计故障；旧会话故障不施加到新会话 |
| F-12 配置不变量（第三轮） | `src/config/ConfigLoader.cpp`、`flight/FlightSession.*`、`src/runtime/FlightRuntime/FlightRuntime.cpp` | 启动期校验 kp>0、alignment_samples>=2、timing.min_prestream==output.min_prestream、telemetry/nav timeout<=gate age；`telemetry_stall_ms` 接入 FlightSession（可配置，单测 320ms 允许/720ms 闭锁） |
| P1-8 `allowRealOutput` 仅入口检查 | **PARTIAL（双层）** | OnboardDriver 入口 + FlightRuntime::initialize 均强制 real_hardware 需要 `allowRealOutput`（第三轮，测试覆盖）；OutputGate 本身仍不持有授权位（绕过 FlightRuntime 的新入口仍无） |
| F-13 当前时钟 epoch（第三轮） | `src/runtime/FlightRuntime/FlightRuntime.cpp` | outputStep 在 transmit 前检查 snapshot 的 telemetry/nav epoch == 当前 clock epoch，旧 epoch 快照不发送；取消 check→send 窗口仍开放 |
| F-08 Logger 写失败（第三轮） | `src/runtime/logger/Logger.cpp`、`src/tests/unit/LoggerTest.cpp` | 修复 flush 失败却计 written 的缺陷：整批写入+flush 成功才计 written，否则全部计 writeErrors；新增 `/dev/full` 故障注入测试（flush false/healthStatus 报错/stop 可退出） |
| F-04 速度一致性门（第四/八轮：仿真/回放 + 真实 ROS 路径） | `inc/common/types/DomainTypes.hpp`、`src/simulation/SimulationSensorSuite.cpp`、`src/hal/replay/ReplayFormat.cpp`、`hal/ros2/Ros2MavrosBridge.*`、`src/runtime/FlightRuntime/FlightRuntime.cpp` | 仿真写真值速度 NED；回放可选键（旧录制缺键 → estimateValid=false）；runtime 与 `velocityCommandToMavrosSetpoint(vioVel, offset)` 预测 NED 比较，>0.3 m/s 计数 `velocityFeedbackMismatches` 并暂停（不闭锁，恢复后继续；R3-01 长时 hold 恢复、R3-02 非有限闭锁）。**第八轮真实 ROS 路径**：Ros2MavrosBridge 订阅 `<mavrosNamespace>/local_position/velocity_local`（`TwistStamped`；MAVROS 2.15.1 线速度为 local ENU），转 NED `(E.y, E.x, -E.z)`，按 `mavrosVelocityTimeout`（默认 150 ms）判时效，非有限/过期/无数据 → estimateValid=false＋零向量（不伪造）；`real_hardware` 下缺失有效估计时 runtime 按未就绪短时保持（`resetOutput`、计数 `velocityFeedbackUnavailable`、不闭锁），估计恢复后继续；连续缺失达到 `velocity_feedback_timeout_ms`（默认 3000 ms）→ `fail("px4_velocity_estimate_unavailable_timeout")` 闭锁（第十轮 R5-01）。测试：环回 smoke 覆盖 ENU→NED/NaN/超时；`RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable`、`RealHardwareVelocityEstimateUnavailableTimesOut`。**真实 MAVROS/PX4 端到端未验证** |
| G-05 快照/session 同源（第四轮） | `inc/runtime/FlightRuntime/StateSnapshot.hpp`、`src/runtime/FlightRuntime/FlightRuntime.cpp` | `StateSnapshot.sessionId`；control 写快照前在 sessionMutex 下记录当前 session；output 先取 session/gate 再取快照并核对 sessionId，不匹配直接丢弃等待下一次 notify |
| G-09 real_hardware 运动门无上限 | `src/config/ConfigLoader.cpp`、`src/tests/unit/ConfigLoaderTest.cpp` | real_hardware 限制 max_velocity<=5、max_command_velocity<=2、max_acceleration<=5、max_position_error<=2、max_tilt<=45°；负向测试 |
| 关停信号转发竞争（第十轮，TSan） | src/application/ProcessSupervisor.cpp、tests/integration/ApplicationSmokeTest.cpp | TSan 全量发现：gForwardedSignal 由 volatile sig_atomic_t 改为 std::atomic<int>（compare_exchange）；信号在任意线程投递时与主线程 store/load 的 data race 消除；ApplicationSmokeTest.SupervisorForwardsSigtermToBothChildren 在 TSan 下通过 |
| 目标级真值隔离（第十二轮） | CMakeLists.txt、application/{SimulationDriver,bb_core_main,bb_core_sim_main,ProcessSupervisor}.*、tests/CMakeLists.txt | SimulationDriver 移出 bb_app_core 到 bb_sim_app → bb_core_sim；bb_app_core 不再链接 bb_sim_core；bb_core 仅 onboard/replay 并拒绝 --mode simulation；bb_simulation 启动 bb_core_sim；安装 5 对外入口 + 内部 bb_core_sim（6 文件）；nm 检查正式可执行 0 个 SimulationWorld/SimulationEvaluator/runSimulation 符号（bb_core_sim: 16/6/41）；证据 evidence/sim-isolation.txt |
| G-04 控制断档直接注入（第十四轮） | src/tests/integration/FlightRuntimeBehaviorTest.cpp | 新测试 OutputGapFailsClosedAndStopsCommands：将 max_step_gap_s 收紧到 30 ms（正常 20 ms 周期仍通过）；遥测/导航/TMF 仍每 20 ms 提交但控制任务 2 周期（60 ms）未 poll；恢复首帧 dt≈60 ms > 30 ms 且 < telemetry_stall(150 ms)/参考断流(400 ms) → velocity_output_gap_or_reset → invalidVelocityCommands++、FaultLatched、gate cancel、accepted/flight 计数不再增长（覆盖 G-04 断档分支，此前仅远目标/正常流程） |
| Logger FIFO 关闭读端注入（第十四轮） | src/tests/unit/LoggerTest.cpp | 新测试 FifoClosedReaderIsCountedAsWriteFailure：先以读端打开 FIFO 正常写入（written=1）；关闭读端后写端 EPIPE（测试忽略 SIGPIPE）→ flush 失败、writeErrors≥1、written 不增、healthStatus 报错、stop 可退出；补齐 FIFO 故障路径 |
| F-16 调度器实测频率/epoch（第六轮） | runtime/scheduler/TaskScheduler.*、tests/unit/SchedulerTest.cpp | TaskMetrics 新增 measuredFrequencyHz（当前连续运行段窗口；start()/epoch 变化重置，避免停机间隙/跨 epoch 稀释）与 firstExecutionTime；poll/worker/start/add 统一以“先 epoch→now→复核 epoch”采样，epoch 变化重锚定 now+period 不计 miss（含 now/epoch 读取竞态）；epoch 变化后首个控制周期只重锚不执行（FlightRuntimeBehaviorTest 的旧 epoch 用例已相应多 tick 一次）。新测试 4 个（实测 50 Hz、epoch 重锚、epoch 竞态、stop/start 频率窗口），SchedulerTest 24 用例 |
| F-17 Guard 制动一致性（第六轮） | inc/config/AlgorithmConfig.hpp、config/ConfigLoader.cpp、config/runtime/*.yaml、tests/unit/{ConfigLoaderTest,ForwardGuardTest}.cpp | braking_deceleration_mps2 默认 3.6→0.3（与控制器 max_acceleration_mps2=0.3 一致）；3 个 runtime YAML 同步；ConfigLoader 启动期校验 guard.braking <= velocity.max_acceleration（负向测试 guard_braking_exceeds_controller）；Guard 停机距离/走廊速度期望更新；2 m/s 边界用例改用加宽走廊隔离验证 7.0 m→Obstacle / 7.35 m→Clear（lanePointCount=1）。**仅以 ≤0.3 m/s 场景回归；≥1 m/s 高速未验证**（默认 16 分区几何 `4.6 m 外中心射线已超出 0.165 m 垂直走廊、量程 5 m，2 m/s 停机距离 7.22 m 的可见性受几何限制） |
| F-13 取消提交点（第六轮） | flight/OutputGate.{hpp,cpp}、tests/unit/OutputGateTest.cpp | sendInFlight_ 提交标记：最终 stopped 检查与发送提交在同一 mutex_ 临界区；cancel() 返回后不再产生新的发送提交，但已提交（可能尚未进入 sink）的发送不可撤回、仍会执行一次（可能 latched）；新增 sendInFlight() 观测接口与 testCancelDuringBlockingSend 断言（阻塞期间/取消后为 true，返回后 false）；既有在途取消测试，无 commit→send 确定性注入测试；cancel 不等待在途发送以保持 P0-4 |
| F-07 pending prestream（第六轮） | flight/OutputGate.{hpp,cpp}、runtime/FlightRuntime/FlightRuntime.cpp、tests/unit/OutputGateTest.cpp | OutputGate::discardPendingPrestream()（仅丢弃待发 Prestream、计入独立 prestreamDiscardedCount()、不混入 overwrittenCount()、不闭锁）；outputStep 在 session active 时调用；OutputGateTest.testDiscardPendingPrestream 覆盖并新增残余用例：从未成功发送 prestream 即 active 时，丢弃后首个 Flight 仍以 prestream_missing fail-closed（0 发送、latched） |

## 4. Python 迁移状态（摘要）

详见 [onboard/docs/MIGRATION.md](../onboard/docs/MIGRATION.md) 与 `audit/python_inventory.csv`、`audit/architecture_audit.md`。

- 基线：676 条路径（625 物理文件、51 符号链接）/103,908 物理 LOC；正式运行 136 文件/33,110 LOC；测试 225/40,112；工具 76/15,626；历史兼容 131/11,426；仿真 54/9,174；回放 17/2,875；网页 8/1,034。
- 已迁（基础）：运行时核心、速度控制/会话/输出出口、TMF 解码/几何/守卫、任务/来源/能源/比赛接口、自研仿真/评价、新格式回放、下视 AprilTag、配置/构建/平台探针。
- 纠偏后新增（2026-12-29）：导航轨迹/限速/重定时、旧 27UC mission.json/route.v1 解析 + `MissionManager` 路线委托（逆序返航/进近/降落，仿真端到端）、回波栅格/障碍跟踪/投影、避障/恢复/冲击状态机、TMF 真实输入契约与 ROS 桥、相机标定/几何/时间戳/图像帧、前视板面几何/PnP/雷达七点/外观描述子、Tag 任务状态机、旧回放转换器与 epoch>1、SITL/SIH 环境策略与 test-only 入口、Gazebo 场景/评价/launch 软件资产、台站只读核心、旧行为金样对照；详见矩阵与 MIGRATION §5。
- 未迁/未验证：完整 EGO 在线轨迹与失锁重定位/全局检索、CAD 净空/自动绕行/观测攻击/移动布障、前视实测标定与模型、完整 PX4 协议/解锁/模式切换/Land/失效、完整比赛评分与旧记录适配、旧自动测试全量、网页复飞/空地/地形净空、真实硬件/标定/台架/实板、Gazebo/SITL 实跑。
- 旧 Python 运行路径仍存在且为旧入口基线；新栈不隐式启动旧 Python 业务。**不得宣称全部迁移完成。**

## 5. 验证结果（摘要；完整命令/环境/证据见 onboard/docs/VERIFICATION.md）

| 验证 | 结果 | 证据 |
| --- | --- | --- |
| **L3 纠偏后集成（2026-12-29，最新）** | **Debug ctest 49/49 通过（16.06 s，39 单测 + 10 集成）；ROS ctest 50/50 通过（17.57 s，含 bridge smoke）；安装 8 bin + config/docs/launch/worlds/fixtures；隔离安装树 `bb_simulation` exit 0/COMPLETE、`bb_replay` exit 0/1504/1504、`bb_replay_convert`/`bb_station --help` exit 0** | `evidence/l3-navigation/{debug-build,debug-ctest,ros-build,ros-ctest}.log`、`evidence/l3/`、`evidence/l3/installed-*`；`integration_RouteMissionEntryTest`（旧 route JSON 仿真 exit 0/COMPLETE/20.76 s/987 指令/0 碰撞） |
| Debug ctest（无 ROS，纠偏前基线） | 29/29 通过（23 单测 + 6 集成），12.26 s（历史） | `evidence/ctest-debug-final.log`（旧集；最新见 L3 行） |
| ASan+UBSan 全量 ctest | 29/29 通过，53.47 s（**纠偏前 29 项旧集**；纠偏后新增 19 项尚未在 sanitizer 下重跑，待最终 L4） | evidence/asan-*.log |
| TSan 全量 ctest（x86_64，无 ROS） | 29/29 通过、0 warning，83.41 s（**纠偏前 29 项旧集**；外部 OpenCV/TBB 抑制；`setarch x86_64 -R`；新增模块（含线程/HTTP/Gazebo 评价）尚未在 TSan 下重跑，待最终 L4） | evidence/tsan-*.log、tsan-suppressions.txt |
| Release 构建 + ctest（x86_64，无 ROS） | 29/29 通过（6.85 s，**纠偏前 29 项旧集**；待最终 L4 重跑） | evidence/release-*.log |
| 默认 hover 仿真（bb_simulation） | exit 0，COMPLETE，13.08 s、655 ticks、603 指令全接受、TMF 实测 14.98 Hz、collision=0、landed/disarmed=true；velocityFeedbackMismatches=0；监督日志 finished: bb_core_sim exit code 0 | evidence/sim-run-08/ |
| waypoint 仿真 | exit 0，COMPLETE，18.32 s、916/917 ticks、865 指令、mission completed、collision=0 | `evidence/sim-waypoint/`、`integration_WaypointMissionTest`（3/3） |
| obstacle 场景（2 m 盒体，混合回波） | **exit 0/COMPLETE**（G-01 语义修正后）：12.88 s、645 ticks、593 指令；`guard.status=clear`、`nearestLaneDistanceM=1.767`、`lanePointCount=7`（2 m 盒体在 hover 0.8 m 目标航段 0.94 m 之外 → Clear；与修复前 `sim-obstacle-01` 行为一致）。**不演示“障碍→Obstacle→停”**；G-01 修复前 `sim-obstacle-02`（exit 1/FAULT_LATCHED/coverage 不足）保留为证据 | `evidence/sim-obstacle-03/`（当前）、`sim-obstacle-02/`（修复前） |
| 默认回放（bb_replay + 自带 replay.yaml/fixture） | exit 0，1504/1504 events、655 ticks、603 指令、velocityFeedbackMismatches=0；fixture 已由新仿真重生成并含 px4VelocityNedMps | evidence/replay-default-07/、integration_DefaultReplayEntryTest |
| 视觉 `bb_vision --self-test` | PASS（合成 tag36h11 ID7） | `evidence/install-sim-02/vision-selftest.log`、`integration_VisionSelfTest` |
| 线程停机（阻塞 sink） | 控制环继续推进；stop 等回调结束后返回；无 UAF/死锁 | `integration_ThreadedRuntimeShutdownTest` |
| 安装树（最新 L3） | install exit 0；**8 bin**（bb_core、bb_core_sim[内部]、bb_onboard、bb_replay、bb_replay_convert、bb_simulation、bb_station、bb_vision）+ config/docs/launch/simulation gazebo 资产/replay fixtures；隔离安装树仿真 exit 0/COMPLETE、回放 exit 0/1504-1504 | evidence/l3/、`evidence/install-replay-01/`、`evidence/install-sim-06/` |
| ROS 2 构建 + ctest + bridge smoke | **L3：ctest 50/50（17.57 s，含 integration_ros2_bridge_smoke 与 integration_NavigationRuntimeTest）**；SITL/SIH 环境策略/test-only 授权 14+31 项在 ROS 构建亦通过；真实 ROS launch/PX4/MAVROS 未实跑 | evidence/l3/ros-*.log、`evidence/l3`、`evidence/dev-sitl/` |
| 车辆 ID 编译期拒绝 | `BB_VEHICLE_ID=0/2` 均触发 `#error`（exit 2）；ID=1 编译通过（exit 0） | `evidence/vehicle-id/vehicle-id-check.log` |
| 平台条件构建 | `BB_PLATFORM=raspberry_pi5/rk3576` configure/build `bb_hal`+`unit_PlatformTest` 成功；x86 host 上 Linux 后端用例 SKIP；**未上板/未交叉编译** | `evidence/vehicle-id/platform-*` |
| 安全隔离/授权负向 | ConfigLoaderTest：real_hardware 关闭预流/回读/短预流/未验证标定均拒绝；replay 仅 dry_run；simulation 拒绝 real_hardware；forward guard 无效/覆盖/旧 epoch/未知走廊阻塞 | 单元测试 + `evidence/` |
| Gazebo / PX4 SITL / SIH | **PARTIAL / 实跑 BLOCKED**：Gazebo 纯逻辑/配置/评价/launch（26 测试 + preflight）、SITL/SIH 环境策略/守卫/launch/test-only 入口（31+14 测试 + 哨兵）已实现；**未执行完整 Gazebo+PX4+MAVROS+bb_onboard 实跑**（生成传感器世界 headless SIGSEGV；真实 PX4/Gazebo 未启动）；旧 sitl_truth_source/ULog/世界生成未迁 | `unit_GazeboTest`、`unit_SitlGuardTest`、`unit_SitlEntryTest`、`evidence/dev-sitl/` |
| 真实 MAVROS / PX4 / TMF / 相机 / RPi5 / RK3576 实板 | **NOT RUN / BLOCKED**（无硬件、无实测标定、未授权连接） | 无证据，不称通过 |
| 旧 Python 全量测试 | **PARTIAL**：关键子集只读运行（TMF 62、FlightSession+Flat 52、航点/路线 86、dynamic 45、frames 6、velocity 纯子集 28）；`unit_MigrationParityTest` 15 passed/0 skipped；旧 225 文件未全量迁移 | `evidence/test_baseline.txt`、`evidence/dev-parity/`、`companion/ros2_ws/tools/migration_parity/` |

## 6. 独立审查与修复记录

### 6.1 第一轮（快照 01:42–01:51）

- `review/foundation-review.md`：P0 2 / P1 7 / P2 8。独立构建 27/27 通过；复现程序 `review/foundation/repro/`。最严重：F-01 waypoint 位置门、F-02 TMF 1/1024 覆盖；P1：F-03 epoch/单调、F-04 速度一致性门、F-05 real_hardware 绕门、F-06 stop 阻塞、F-07 预流竞态、F-08 FlightRuntime 无测试、F-09 docking 语义。
- `review/architecture-gap-review.md`：P0-1 默认回放失败、P0-2 TMF header.valid、P0-3 关停 detach/UAF、P0-4 output 持锁 sink、P0-5 missionStatus 无锁读；P1 加速 mask 2055、Git metadata、TMF 生命周期/地面、默认回放测试、TMF invalid 测试、线程停机测试、onboard 双进程冒烟。**P0-1..P0-5 与上述 P1 均已修复并复验**（详见 §3.3 与审查报告）。

### 6.2 第一轮/第二轮问题当前状态

| 项 | 状态 | 说明 |
| --- | --- | --- |
| F-01 waypoint/静默失败 | **FIXED** | 航点 <1 m；任何非 latch compute 失败（含控制断档 G-04）计数 `invalidVelocityCommands` 并 fail-closed；WaypointMissionTest、FlightRuntimeBehaviorTest、foundation 复现 H |
| F-02 TMF 覆盖不足 | **FIXED（仿真路径）** | `minimum_valid_zone_ratio=0.25` + 走廊未知阻塞（G-02 改为 0.05 m 步长扫描）+ 分区状态/计数一致性校验（G-06）+ 仿真零区语义修正（G-01）；1/1024 稀疏帧、斜射线绕过、计数矛盾均有回归测试；**真实 ROS 桥路径仍 BLOCKED（§7-0）** |
| F-03 TMF epoch/单调 | **FIXED** | 入口拒绝重复/回退与旧 epoch；buildSnapshot 旧 epoch 按 Stale；新 epoch 重置 bus sequence（G-08）；单测+运行时测试+foundation 复现 D |
| F-04 PX4↔VIO 速度一致性 | **PARTIAL（软件链路完整：仿真/回放 + ROS velocity_local 环回；真实 MAVROS/PX4 未验证）** | 仿真/回放数据链与一致性门（见 §3.3）；第八轮 Ros2MavrosBridge 订阅 MAVROS `local_position/velocity_local`（ENU→NED、150 ms 时效、非有限/过期不伪造）；`real_hardware` 下 estimateValid=false 时短时暂停新指令（计数 `velocityFeedbackUnavailable`、不闭锁）；连续缺失达到 `velocity_feedback_timeout_ms`（默认 3000 ms）→ `fail("px4_velocity_estimate_unavailable_timeout")` 闭锁（第十轮 R5-01）；环回 smoke 与 `RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable` / `RealHardwareVelocityEstimateUnavailableTimesOut` 覆盖；**真实 MAVROS 该话题 QoS/时间戳/频率/坐标与 PX4 实机响应未验证**；`px4RestartEpoch`/`frameResetEpoch` 仍恒 0（P1-5）；R5-04：topic/timeout 为代码选项未接 YAML，0/负 timeout 与空/绝对 leaf 均拒绝；R5-06：非法 stamp 的 NaN 帧先丢弃，旧值最多保留 150 ms |
| F-05 real_hardware 绕门 | **FIXED（含 G-03）** | 强制预流/回读/≥2000 ms、`guard.enabled=true`、`minimum_valid_zone_ratio>=0.25`、安全窗口 <=1000 ms；负向+对照组测试；其他调参键未逐项设上限（§7） |
| F-06 stop 等待阻塞 sink | **进程层 FIXED / 进程内残余** | `ProcessSupervisor`：配置 `shutdown_timeout_ms`（默认 3000 ms；不可读回退 5000 ms）宽限后 SIGKILL 并回收；`integration_SupervisorShutdownTest` 7 项 + 入口端到端 11 项（忽略 SIGTERM 假子进程约 300 ms → 323–346 ms 退出 137、无僵尸）；**`FlightRuntime::stop()` 若 sink 永不返回仍无界**（控制环不阻塞；由 supervisor 兜底强制结束进程） |
| F-07 预流/交接竞态 | **PARTIAL（正常交接已修；残余 prestream_missing）** | outputStep 先取 session/gate 再取快照并核对 sessionId（不匹配丢弃，等待下一次 notify）；notifyOutput() 在快照发布后；第六轮 OutputGate::discardPendingPrestream()：session active 时丢弃遗留 pending Prestream（计入 prestreamDiscardedCount()、不闭锁），OutputGateTest.testDiscardPendingPrestream 覆盖正常路径与残余（从未成功发送 prestream 即 active → 丢弃后首个 Flight 仍以 prestream_missing fail-closed、0 发送）；“上一周期快照再验 freshness”边界仍在（默认 20/150 ms 余量足）；无 FlightRuntime 级/线程 handover 注入测试 |
| F-08 FlightRuntime/Logger 测试缺口 | **PARTIAL（明显缩小）** | FlightRuntimeBehaviorTest **13** 用例（telemetryStall、real auth、PX4/VIO 不一致恢复/非有限闭锁、R5-01 有界未就绪、G-04 断档注入、G-04 默认 0.5s 断档对照 telemetry_stall）、WaypointMissionTest 3、ThreadedRuntimeShutdown、LoggerTest **13**（/dev/full 与 FIFO 关闭读端写失败注入）、ForwardGuardTest 23、SchedulerTest 24、OutputGateTest 新增 testDiscardPendingPrestream、ConfigLoaderTest 20；仍缺：线程 handover 注入、Logger 磁盘满中途恢复等其它故障 |
| F-09 docking 语义 | **FIXED** | MissionReference.docking；仅 Landing/WaitDisarm 且目标≈home；普通近距航点测试 |
| F-10 预流被导航样本阻塞 | **FIXED** | outputStep 不要求导航；PrestreamStartsWithoutNavigationSamples 通过 |
| F-11 stop_on_* 不生效 | **FIXED** | ConfigLoader 拒绝 false（G-08 修正 stale 键名）；Guard 直接 API 保留 not_stopping 分支；运行时始终阻塞 |
| F-12 配置死键/校验时机 | **PARTIAL（仅 startup 保留键）** | 已修：kp>0、alignment_samples>=2、timing/output `min_prestream_ms` 一致、telemetry/nav timeout<=gate age、`telemetry_stall_ms` 接入 FlightSession；**`shutdown_timeout_ms` 已由 ProcessSupervisor 消费**（F-06）；`startup_timeout_ms` 仍为无消费者保留键（config README 注明） |
| F-13 取消窗口/当前时钟 epoch | **PARTIAL（提交点已定义；在途不可撤回）** | sendMutex 成员化、command epoch 校验、outputStep 检查快照 epoch==当前 clock epoch（第三轮）；第六轮 sendInFlight_ 定义提交点（最终 stopped 检查与提交同 mutex_ 临界区）：cancel() 返回后不再产生新的发送提交，但已提交（可能尚未进入 sink）的发送仍会执行一次且不可撤回（可能 latched）；sendInFlight() 可观测；无 commit→send 确定性注入测试；cancel 不等待在途发送（保持 P0-4） |
| F-14 stop→start 永久失效 | **FIXED** | start 返回明确错误；测试覆盖 |
| F-15 TMF 历史姿态插值 `_at` | 软件已接通 | [采样位姿规则](../onboard/src/perception/tof/README.md#姿态选择与投影)。位姿按采样时刻插值，当前目标和速度用于走廊、制动判断。 |
| F-16 调度器指标/线程模型 | **PARTIAL（实测频率/epoch 已修；线程模型保留）** | 第六轮：TaskMetrics.measuredFrequencyHz（当前连续运行段窗口，start()/epoch 变化重置）与 firstExecutionTime；poll/worker/start 以 epoch→now→epoch 一致采样，epoch 变化重锚定不计 miss（含读取竞态）；新增 4 单测（SchedulerTest 24）；epoch 后首个控制周期只重锚不执行。**仍一任务一线程**；线程模式 epoch 重锚/实测频率日志未注入测试；无窗口化频率/抖动分布；健康/回放 seek 未专项复验 |
| F-17 Guard 制动与控制器减速不一致 | **FIXED（配置/校验）；实机物理与高速未验证** | 第六轮：默认 braking_deceleration_mps2 3.6→0.3 与控制器 max_acceleration_mps2 一致；3 个 runtime YAML 同步；ConfigLoader 启动期校验 guard.braking <= velocity.max_acceleration（负向测试）；Guard 停机距离测试更新，2 m/s 边界用例用加宽走廊验证 7.0 m→Obstacle / 7.35 m→Clear（lanePointCount=1）。**仅 ≤0.3 m/s 场景回归；≥1 m/s 高速未验证**（默认 16 分区在 `4.6 m 外超出垂直走廊、量程 5 m）；真实物理减速度/制动距离未实测 |
| G-01 TMF no-return/覆盖语义 | **PARTIAL：仿真 FIXED；真实路径 BLOCKED** | 仿真 `noReturnConfirmed=!anyDropout`，无丢区混合帧 coverage 完整（新单测+obstacle exit 0）；真实 ROS 桥固定清空 mask/noReturn=false → 实机混合帧会覆盖不足（§7-0） |
| G-02 斜射线未知区绕过 | **FIXED** | 0.05 m 步长扫描近场/目标段；AngledUnknownZoneCrossingNearCorridorIsBlocked 通过 |
| G-03 real_hardware 关闭守卫/放大超时 | **FIXED** | guard.enabled / coverage 下限 / 6 项安全窗口上限；ConfigLoaderTest 负向通过 |
| G-04 控制断档豁免 | **FIXED（含直接注入测试）** | `velocity_output_gap_or_reset` 现同样 fail-closed；第十四轮新增 `OutputGapFailsClosedAndStopsCommands`：`max_step_gap_s=30ms`、输入每 20 ms 持续到达但控制 2 周期（60 ms）未执行，恢复首帧 → `invalidVelocityCommands++` / `FaultLatched(velocity_output_gap_or_reset)` / gate cancel / 无新指令。**可达性边界**：默认配置 `max_step_gap_s=0.5s` 下，若输入时间戳持续前进，>150 ms 会先在 FlightSession 触发 `telemetry_stall`、>400 ms 会先在 VelocityController 触发 `vio_gap_reference_invalid`（两者同样 fail-closed）；`velocity_output_gap_or_reset` 的 0.5 s 分支仅在更宽容的 stall/nav 超时、更小 `max_step_gap_s` 或特定时序下可达（纵深防御）；本测试用合法的 `max_step_gap_s=30ms` 隔离验证该分支；新增默认配置对照 `LongControlGapFailsViaTelemetryStallByDefault`（默认 0.5 s/150 ms 下 600 ms 断档 → `FaultLatched(telemetry_stall)`、未进入 compute）证实默认时序同样 fail-closed、无新指令 |
| G-05 快照发布顺序/新鲜度边界 | **FIXED（session 同源）/残余 freshness 边界** | notify 后置 + `StateSnapshot.sessionId` 核对，消除“旧快照+新 session”；快照再验 freshness 的边界风险仍在（§7-3） |
| G-06 聚合计数信任 | **FIXED** | zoneStates 长度/计数一致性校验 + 仅 Target 投影；InconsistentZoneCountsAreRejected 通过 |
| G-07 noReturn 契约歧义 | **PARTIAL（文档明确）** | TmfTypes/README 明确“零值区确认无回波，可混合命中”，并声明不得把丢区/未确认零置 true；仍依赖上游诚实，无真实驱动验证 |
| G-08 TMF 序列/错误键 | **FIXED** | 新 epoch 重置 bus sequence；stop_on_stale 报实际键 |
| P1-A real_hardware 守卫绕过 | **FIXED** | 同 G-03 |
| P1-B pendingOutputFault 跨会话 | **FIXED（代码；无稳定并发复现测试）** | 带 sessionId；取消竞态不计故障；旧故障不施加到新会话 |
| P1-C obstacle 场景 | **FIXED（仿真可运行）/未验证障碍停车** | obstacle 现 exit 0/Clear；2 m 障碍在 hover 目标段外，不演示“障碍→停”；真实 TMF 路径 BLOCKED |
| G-09 real_hardware 运动门无上限 | **FIXED** | 五项运动/位置/倾角上限 + 负向测试（max_position_error 10、max_tilt 1.4 被拒） |
| P2-1 bb_app_core→bb_sim_core | **FIXED（第十二轮）** | bb_app_core 不再链接 bb_sim_core；SimulationDriver 移入 bb_sim_app → 内部 bb_core_sim（bb_simulation 启动）；正式可执行无 SimulationWorld/SimulationEvaluator/runSimulation 符号（evidence/sim-isolation.txt）；bb_core --mode simulation 返回 2 并提示 |
| P2-2 导航/前视视觉/Gazebo/Python 清单 | **OPEN（PARTIAL）** | 见 §4/§7；文档与迁移矩阵已写 |
| 范围外 ReplayClock epoch | **OPEN（P2 兼容）** | ReplayDriver 不随事件 epoch 更新时钟；epoch>1 录制会被丢弃；当前 fixture 均 epoch=1 |

### 6.3 第二轮复验

两轮独立审查均完成（独立子 Agent，只读 `onboard/`，独立构建与复现；报告在批次 `review/`）：

- **`review/round2-foundation-review.md`**（02:02–02:15）：快照 02:02:57；独立构建 29/29；复现程序 `review/round2-foundation/repro/round2_repro.cpp` 覆盖 A/A2/C/D/G/H/I/J/K。结论：F-01/F-03/F-05（列明项）/F-09/F-10/F-11/F-14 **FIXED**；F-02 **PARTIAL→** 新发现 G-01（P0，仿真/ROS 无回波语义与 coverage 冲突）、G-02（P1，斜射线绕过）、G-03（P1，real_hardware 可关 guard/放大超时）、G-04（P2，断档豁免）、G-05（P2，快照/notify 顺序与新鲜度边界）、G-06（P2，计数信任）、G-07（P2，noReturn 契约歧义）、G-08（P3，序列/错误键）；F-04/F-06/F-12/F-13/F-16/F-17 仍 OPEN；F-07/F-08 PARTIAL。对“全非 latch 失败 fail-closed”与 docking 设计总体认可，要求 G-01/G-02/G-03 及 gap 策略处理。
- **`review/round2-architecture-review.md`**（02:03–02:14）：快照 02:03:04（172 文件）；独立构建 29/29；hover/obstacle/默认回放/非 ROS onboard 复跑。结论：**上一轮 P0-1..P0-5 全部关闭**；加速 2055 在 0203 快照存在 sink 残留（smoke 2 项失败），live 02:09–02:10 修复后 ROS 30/30、独立重跑 smoke PASS；新发现 P1-A（同 G-03）、P1-B（pendingOutputFault 跨会话）、P1-C（obstacle exit 1，同 G-01）；F-04/F-06/F-07/F-12/F-13/F-16/F-17、app_core→sim、navigation/视觉/Gazebo、真实硬件等仍开放；文档计数/占位问题已指出。
- **本轮修复后复验**（G 修复后 live）：Debug 29/29（23 单测 + 6 集成）、ASan/UBSan 29/29、ROS 2 30/30、Release 29/29、hover/waypoint/默认回放 exit 0、obstacle 场景 exit 0/Clear；详见 [onboard/docs/VERIFICATION.md](../onboard/docs/VERIFICATION.md) 与 `evidence/` 最终日志。G-01/G-02/G-03/G-04/G-06/G-08、P1-A/P1-B 已修；G-05 主窗口修复；G-07 文档明确；G-01 真实路径、F-04 真实路径/P1-8 Gate 层、F-06/F-12（保留键）/F-13/F-16/F-17、P1-5/P1-6 等仍开放（§7；后续轮次已继续修复，见 §6.3）。
- **第三轮（目标续作，02:26–02:31）**：进一步修复 F-12 主要项（kp/alignment/重复 prestream/超时交叉校验、telemetryStall 接线）、P1-8 运行时授权、F-13 当前时钟 epoch 检查、Logger 写失败计数缺陷 + /dev/full 注入测试；新增/更新测试（FlightRuntimeBehaviorTest 7 用例、ConfigLoaderTest 负向、LoggerTest 1 例）。复验：Debug 29/29（9.97 s）、ASan/UBSan 29/29（42.25 s）、ROS 30/30（10.20 s）、Release 29/29（6.85 s）、hover/replay/install exit 0。详见 VERIFICATION 与 `evidence/*-final` 日志。
- **第四轮（目标续作，02:32–02:42）**：F-04 在仿真/回放数据路径落地（PX4 速度向量、回放可选键、一致性门、计数/限频日志、新测试）；G-05 以 `StateSnapshot.sessionId` 消除旧快照+新 session 窗口。复验：Debug 29/29（9.64 s）、ASan/UBSan 29/29（51.72 s）、ROS 30/30（12.39 s）、Release 29/29（6.32 s）、hover 仿真 0 mismatch/603 指令（sim-run-06）、默认回放 1504/1504、603 指令（replay-default-05）、安装后入口 exit 0（install-sim-04）；`basic_replay.jsonl` 已从新仿真重生成。
- **第五轮（目标续作，02:43–02:47）**：针对 `review/round3-architecture-review.md` 修复 R3-01（F-04 长时 hold 恢复首帧 `velocity_output_gap_or_reset` 误闭锁 → 不一致期间 `resetOutput`，600 ms 测试）与 R3-02（非有限 PX4 速度 fail-open → 计数并 fail-closed + 测试）；同步 F-04=PARTIAL、测试计数（FlightRuntimeBehaviorTest 9 用例）、P1-8 双层、Release/ASan/ROS 最终日志。复验：Debug 29/29（12.45 s）、ASan/UBSan 29/29（55.11 s）、ROS 30/30（12.77 s）、Release 29/29（7.23 s）、hover（sim-run-07）/replay（replay-default-06）/安装（install-sim-05）exit 0。
- **第六轮（目标续作，02:53–03:00）**：F-16 调度器实测频率 measuredFrequencyHz（连续运行段窗口，start()/epoch 重置）与 epoch 重锚（含 now/epoch 读取竞态采样）、F-17 制动一致性（默认 0.3 + guard.braking <= velocity.max_acceleration 启动校验）、F-13 sendInFlight_ 取消提交点、F-07 discardPendingPrestream()；新增测试（SchedulerTest +4 共 24、OutputGateTest testDiscardPendingPrestream、ConfigLoaderTest guard_braking_exceeds_controller、ForwardGuardTest 期望更新）。复验：Debug 29/29（12.41 s）、ASan/UBSan 29/29（52.30 s）、ROS 30/30（11.50 s）、Release 29/29（5.47 s）、hover（sim-run-08，0 mismatch）/replay（replay-default-07，1504/1504）/安装（install-sim-06）exit 0。
- **第四轮独立复验（review/round4-architecture-review.md，202 行，快照 0250/0257/0303，报告 03:02–03:08）**：独立构建 29/29、SchedulerTest 24/24，独立复跑 hover/obstacle/waypoint/replay/install 均 exit 0；发现 R4-01/R4-02（调度器 epoch/now 读取竞态、实测频率跨 stop/start 稀释）已修并经其独立复验（0 miss、run2 50 Hz）；§9 增量复验确认 R4-03（F-13 提交点语义+sendInFlight() 可观测+断言）、R4-04（F-07 独立计数+prestream_missing 残余测试）、R4-05（F-17 2 m/s 用例加宽走廊验证 7.0→Obstacle/7.35→Clear）关闭；§10 文档终核确认 R4-06 关闭、F-13/F-07 保持 PARTIAL、F-17 高速/实机物理未验证、数值与测试计数一致；结论：无 P0/P1，有条件接受交付。
- **第七轮（目标续作，03:05–03:08）**：按 round4 条件接受项修复 R4-03（F-13：新增 sendInFlight() 观测与在途断言、精确措辞“已提交（可能尚未进入 sink）仍会执行一次”、保持 cancel 不等待以守 P0-4）、R4-04（F-07：prestreamDiscardedCount() 独立计数、新增“丢弃后 Flight → prestream_missing fail-closed”测试）、R4-05（F-17：2 m/s 用例改用加宽走廊隔离验证 7.0 m→Obstacle / 7.35 m→Clear 且 lanePointCount=1；docs 注明仅 ≤0.3 m/s 场景回归、高速与实机物理未验证）、R4-06（文档同步与措辞修正）。复验：Debug 29/29（10.77 s）、ASan/UBSan 29/29（46.36 s）、ROS 30/30（10.38 s）、Release 29/29（5.81 s）、hover（sim-run-08，603 指令/0 mismatch）/replay（replay-default-07，1504/1504）/安装（install-sim-06）exit 0。
- **第八轮（目标续作，03:10–03:15）**：F-04 真实 ROS 软件路径落地——`Ros2MavrosBridge` 订阅 MAVROS `local_position/velocity_local`（`TwistStamped`，MAVROS 2.15.1 数值为 local ENU）→ NED `(E.y,E.x,-E.z)`，`mavrosVelocityTimeout`（默认 150 ms）判时效，非有限/过期/无数据 → `px4VelocityEstimateValid=false`＋零向量；`real_hardware` 下缺失有效估计时 runtime 按旧 `_velocityReady` 未就绪语义保持（`resetOutput`、计数 `velocityFeedbackUnavailable`、不闭锁），恢复后继续；环回 smoke 增加 ENU→NED/NaN/超时断言，FRB 新增 `RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable`（10 用例）。复验：Debug 29/29（10.69 s）、ASan/UBSan 29/29（48.81 s）、ROS 30/30（11.61 s）、Release 29/29（7.07 s）、hover/replay/install exit 0。**真实 MAVROS/PX4 仍未验证（F-04 保持 PARTIAL）**。
- **第五轮独立复验（review/round5-architecture-review.md，173 行，快照 0315/0328，03:25/03:35）**：独立非 ROS 构建 29/29（16.31 s，FRB 10）、独立 ROS 构建 123 目标/Ros2BridgeSmoke PASS（velocity=6 invalid=2）/ROS 30/30（22.91 s）；独立 hover/obstacle/waypoint/replay/install 全 exit 0、velocityFeedbackUnavailable=0；源码级核对 MAVROS 2.15.1 与 ros2 分支 velocity_local（TwistStamped+SensorDataQoS、数值 local ENU；2.15.1 frame_id=base_link、PR #2342 后为世界系——桥忽略 frame_id，两版均正确）；结论：F-04 真实 ROS 软件路径可接受、保持 PARTIAL；无 P0/P1；R5-01（持续缺失不闭锁/无超时升级，文档明确+可选升级）、R5-02（NaN 断言强化）、R5-03（选项负向用例）、R5-04（topic/timeout 未接 YAML、0/绝对 leaf）、R5-05（文档小项）、R5-06（非法 stamp 边界）已在第九轮处理/记录。**§8 增量复验（快照 0328，03:35）**：独立 ROS 构建 123 目标、Ros2BridgeSmoke 连续两次 PASS（ROS_DOMAIN_ID=182/183，`velocity=6 (invalid=2)`、0 CHECK failed/0 expected start failure）、ROS ctest 30/30（22.48 s，smoke 5.26 s）；确认 R5-02 NaN 断言不再空转、R5-03 四项选项负向实际执行、R5-01/R5-04/R5-06 文档与 R5-05 文档小项均已处理；新问题仅 2 个 P3 说明（NaN 断言轻微时序依赖；`must_be_relative` 仅拒前导 `/`，未校验空白/尾部 `/`）；结论：**可接受交付（F-04 保持 PARTIAL）**、无阻塞。
- **第九轮（目标续作，03:25–03:30）**：处理 round5 建议——ROS smoke 强化 NaN 立即失效断言（350 ms < 500 ms 缓存超时）并新增 4 项 start() 选项负向校验（空/绝对 topic、负/零 timeout）；bridge 拒绝零 timeout 与前导 /；hal/ros2 README 补时间戳列表/PR #2342 两版 frame_id/持续缺失保持语义/R5-04/R5-06 说明；根 README 与 D-108 同步 round4/round5 与 F-04 ROS 链路；F-04 保持 PARTIAL。复验：ROS 30/30（11.23 s，smoke 4.67 s）；Debug/ASan/Release 未受非 ROS 改动影响（10.69/48.81/7.07 s）；round5 §8 增量独立复验通过（ROS 30/30 22.48 s、smoke 两次 PASS、无 P0/P1/P2）。
- **第十轮（目标续作，03:35–03:46）**：R5-01 有界未就绪——新增 `algorithm.timing.velocity_feedback_timeout_ms`（默认 3000 ms；3 个 runtime YAML + ConfigLoader 范围校验），`real_hardware` 连续缺失速度估计达阈值 → fail-closed 闭锁（短时缺失仍保持；FRB 新增 `RealHardwareVelocityEstimateUnavailableTimesOut`，共 11 用例）；TSan 全量首次完成（`build-tsan`，`setarch x86_64 -R` 禁 ASLR，suppressions 仅外部 OpenCV/TBB，29/29，83.41 s），发现并修复 `ProcessSupervisor` 信号转发竞争（`volatile sig_atomic_t` → `std::atomic<int>`）；复验 Debug 29/29（12.26 s）、ASan/UBSan 29/29（53.47 s）、ROS 30/30（11.95 s）、Release 29/29（6.85 s）、hover/replay/install exit 0。
- **第六轮独立复验（review/round6-architecture-review.md，126 行，快照 0347，03:54）**：独立构建 29/29（FRB 11，新超时用例单独 PASS）；独立 TSan 全量构建 118 目标、29/29（77.35 s，0 warning；`setarch x86_64 -R` + 同 4 条外部抑制）；无抑制复现 100 条外部 OpenCV/TBB 警告（视觉单测 92 + 视觉自测 8），supervisor 用例无抑制 PASS、0 warning；确认 R5-01 逻辑正确、ProcessSupervisor 原子修复无新竞争、TSan 方法学可信但有限定；结论：**可接受交付（F-04 保持 PARTIAL）**；无 P0/P1/P2；P3：R6-01（DELIVERY 残余行旧 TSan 文案）、R6-02（rotateSession 计时重置 + 恢复后 reset 测试）、R6-03（TSan 原始日志/抑制遮蔽/范围限定）、R6-04（自动闭锁权衡/真机阈值）。
- **第十一轮（目标续作，03:55–04:00）**：处理 round6 P3——`rotateSessionForMission` 显式重置 `velocityUnavailableSince_`（新任务不继承旧计时）；FRB 超时用例增加“恢复后再次缺失 160 ms 不闭锁”断言（真实验证 reset 生效）；归档无抑制 TSan 原始日志 `evidence/tsan-unsuppressed.log`归档无抑制 TSan 原始日志 evidence/tsan-unsuppressed.log（27/29、99 条外部警告（此前 100 条），2 个视觉测试因外部库失败；已修复的 supervisor 竞争无警告）；DELIVERY 残余行/TSan 限制/自动闭锁权衡与 MAVROS 频率要求文档化；root README 更新 round6。复验见 §5。
- **第十二轮（目标续作，04:05–04:15）**：目标级真值隔离——新增 bb_sim_app（SimulationDriver）与内部 helper bb_core_sim；bb_app_core 移除 bb_sim_core 依赖；bb_core 仅 onboard/replay（拒绝 simulation 并提示 bb_simulation）；bb_simulation 监督 bb_core_sim；安装 5 对外入口 + 内部 bb_core_sim（6 文件）；测试链接 bb_sim_app；nm 符号检查证实正式可执行 0 个 SimulationWorld/SimulationEvaluator/runSimulation（bb_core_sim 16/6/41）；ApplicationSmokeTest 的 simulation supervisor 用例改用 bb_core_sim 脚本；证据 evidence/sim-isolation.txt。复验见 §5。
- **第七轮独立复验（review/round7-architecture-review.md，118 行，快照 0410 176 文件，04:15）**：独立 Debug 121 目标 + **vision OFF 独立构建 116 目标**；libbb_app_core.a 无 Simulation 成员/符号；bb_core/bb_vision/bb_replay/bb_onboard/bb_simulation 的 SimulationWorld/SimulationEvaluator/runSimulation/SimulationDriver 全 0（vision ON/OFF），bb_core 无 SimulationClock；bb_core_sim 20/7/42 且唯一含真值/评价；独立实测 bb_core --mode simulation rc2、bb_core_sim --mode replay rc2、bb_core --mode replay exit 0（1504/1504、603）、bb_simulation exit 0（603，finished: bb_core_sim）、安装 6 bin、安装后 bb_simulation exit 0；ctest 29/29（FRB 11）；**P2-1 目标级真值隔离 = FIXED**；R6-02/03/04 收尾核对；结论：可接受交付（有条件）；无 P0/P1/P2；P3：R7-01（文件/行数计数与已关闭项文案）、R7-02（ROS-OFF 提示/supervisor usage/bb_core_sim help）、R7-03（raw TSan 100→99）、R7-04（兼容性说明）。
- **第十三轮（目标续作，04:16–04:22）**：处理 round7 P3——R7-01（176 文件/150 .cpp/.hpp/36,146 行/6 exec+13 libs；DELIVERY/README 已关闭项文案）；R7-02（OnboardDriver ROS-OFF 提示改为 `--mode replay` + 说明 simulation 经 `bb_simulation`/`bb_core_sim`；supervisor usage 按 coreName；`coreUsageText(programName)` 使 `bb_core_sim --help` 显示自身用法）；R7-03（raw TSan 99 条）；R7-04（bb_core --mode simulation 破坏性变更/仓外脚本迁移说明）；root README 更新 round7。复验见 §5。
- **第十四轮（目标续作，04:25–04:35）**：补齐 G-04 与 Logger 故障注入——新增 `OutputGapFailsClosedAndStopsCommands`（收紧 `max_step_gap_s=30ms`、控制 2 周期 60ms 未执行、输入持续 20ms；直接触发 `velocity_output_gap_or_reset` → fail-closed）与 `FifoClosedReaderIsCountedAsWriteFailure`（FIFO 关闭读端 EPIPE → writeErrors/flush/healthStatus/stop）；文档更新 §7-18/19、§6.2 G-04/F-08、VERIFICATION §10。复验见 §5。
- **第八轮独立复验（review/round8-architecture-review.md，97 行，快照 0431 176 文件，04:35）**：独立 Debug 121 目标、ctest 29/29（16.74 s；FRB 12、LoggerTest 13）；G-04 新测试单独 PASS ×5；FIFO 用例 repeat 30 全 PASS、LoggerTest 全量 ×5 PASS（无挂死/竞态）；确认 G-04 = FIXED（注入真实命中 compute 分支），并指出默认 0.5 s 时序下会先被 telemetry_stall(150 ms)/telemetry_timeout/vio_gap_reference_invalid(400 ms) 捕获（防御性分支）；FIFO 稳定；无 P0/P1/P2；P3：R8-01（3 处 FRB 11 残留）、R8-02（测试首注释 600ms/0.5s 与实际 60ms/30ms 不符；建议文档写默认时序边界+可选默认 0.5s 对照用例）、R8-03（FIFO 测试 SIGPIPE 非 RAII）。
- **第十五轮（目标续作，04:36–04:42）**：处理 round8 P3——R8-01（FRB 计数 11→13：DELIVERY/README/VERIFICATION F-04 行）；R8-02（修正 G-04 测试注释为 60 ms/30 ms；DELIVERY/VERIFICATION 写明默认 0.5 s 断档的时序边界与防御性；新增默认配置对照测试 `LongControlGapFailsViaTelemetryStallByDefault`：600 ms 断档 → `FaultLatched(telemetry_stall)`、未进 compute、无新指令，FRB 13 用例）；R8-03（FIFO 测试 SIGPIPE 改用 RAII guard，失败路径也恢复处理器）；round8 记录/根 README 同步。复验见 §5。
- **残余信任/边界**：G-07 的 noReturnConfirmed 语义仍以上游驱动诚实为前提（真实驱动不存在）；G-05 的随机窄窗未稳定复现；P1-B 无稳定并发测试；Logger FIFO 等其它写失败路径、TSan 仅 x86_64 非 ROS（外部 OpenCV/TBB 内部竞争为残余）、Gazebo/SITL/SIH、真实硬件未验证。

## 7. 已知问题与未完成项（交付时仍开放）

按严重度/影响排序：

0. **G-01 残余 [P0，真实 TMF 路径 BLOCKED；软件契约/桥接已补齐]**：仿真无丢区混合帧已按“零区确认无回波”修正；纠偏后新增 `tmf8829_v1` 原子契约（逐区有效掩码/显式无回波/三编码/量程/序号/标定版本）与 `Ros2MavrosBridge` 双话题分派（旧 `16UC1` 兼容 + `/boom_birds/tmf_raw` 增强），旧路径仍保持 mask 空/noReturn=false 的保守语义，增强帧缺区/未确认零不会放行；`unit_TmfContractTest`（11）+ ROS smoke 验证。**真实 TMF 发布端/驱动/MCU 协议/实测帧不存在**，真实混合回波帧仍可能 fail-closed；真实 TMF 链路 **未验证/BLOCKED**。`obstacle.yaml` 的 2 m 盒体在 hover 0.8 m 目标航段之外，当前仅证明混合帧可解码与 Clear，不证明“障碍→Obstacle→停”。需定义逐区有效/无回波契约并在仿真/真实驱动/回放统一后重验。
1. **F-04 [P1，真实硬件未验证] 真实 ROS 速度一致性门已接通但未上机**：仿真/回放与真实 ROS 桥（MAVROS `local_position/velocity_local`，ENU→NED、150 ms 时效、非有限/过期 → estimateValid=false；`real_hardware` 缺失估计时保持不发指令，计数 `velocityFeedbackUnavailable`）均已实现并经环回 smoke/运行时单测覆盖（第八轮）；但真实 MAVROS 该话题的 QoS/时间戳/发布频率/坐标约定、PX4 实机速度响应、故障注入与实测标定均**未验证**；MAVROS 版本差异（velocity_local 数值为 ENU；2.15.1 header.frame_id 标 base_link，PR #2342 合并后 ros2 分支改为世界系；桥忽略 frame_id，两版均适用）需上机确认；`px4RestartEpoch`/`frameResetEpoch` 仍恒 0；无向量旧录制按 estimateValid=false 运行（门禁用）；**旧 _velocityReady 的 `localEstimatorReady`/`hoverEstimatorReady`/`externalVisionReady` 估计器健康与外部视觉证据校验未迁移（新栈无对应数据源；本轮仅覆盖速度数值一致性与缺失估计保持）**；完整 PX4 协议/解锁/模式切换/Land/失效未迁。**R5-01 运行语义（第十轮实现有界未就绪）**：`real_hardware` 下缺失速度估计时，短时缺失按旧 `_velocityReady` 保持（不闭锁；会话保持 Executing，1 s Warn+lastError+`velocityFeedbackUnavailable`≈50/s，不误杀瞬断）；连续缺失达到 `velocity_feedback_timeout_ms`（默认 3000 ms，范围 1–3600000 ms）→ `fail("px4_velocity_estimate_unavailable_timeout")` 闭锁（FaultLatched + gate cancel；测试 `RealHardwareVelocityEstimateUnavailableTimesOut` 覆盖 180 ms 保持→恢复发送→500 ms 缺失闭锁）。若话题/插件/QoS/timesync 配错，最长约 3 s 后闭锁而非无限期停发；健康监测仍不消费 `velocityFeedbackUnavailable`。**R5-04**：`mavrosVelocityLocalTopic`/`mavrosVelocityTimeout` 目前是 `Ros2MavrosOptions` 代码选项（未从 YAML 接线；默认 150 ms 仅与默认 telemetry_timeout=150 对齐；改大 telemetry_timeout 时速度窗口仍 150 ms，更严格）；0/负 timeout 与空/绝对 leaf 均被 `start()` 拒绝。**R5-06**：NaN/Inf 帧若同时 stamp 非法会先按丢弃规则丢弃，旧有效速度最多保留 150 ms。**R6-02/R6-04**：`rotateSessionForMission` 与 Waiting 启动均重置未就绪计时（不跨会话继承）；≥3 s 连续缺失 → FaultLatched 不可恢复（此前可等待恢复）——MAVROS `velocity_local` 发布频率需满足 150 ms 窗口（>`6.7 Hz）；3000 ms 为默认可配阈值、未提供关闭开关，需台架/实机标定后确定最终取值（更宽容或更严格）。
2. **F-06 [P1] 阻塞 sink 下 `stop()` 有界关停（纠偏后更新）**：控制环不被 sink 阻塞；**进程监督层已实现有界退出**——`ProcessSupervisor` 按 `algorithm.timing.shutdown_timeout_ms`（默认 3000 ms，配置不可读回退 5000 ms）等待后升级 SIGKILL 并回收，`integration_SupervisorShutdownTest`（7 项）+ 入口端到端（11 项，忽略 SIGTERM 假子进程约 300 ms → 323–346 ms 退出 137、无僵尸）。**残余**：进程内 `FlightRuntime::stop()` 若 sink 永不返回仍无界（防 UAF 等待在途回调），只能由 supervisor 强制结束；`startup_timeout_ms` 仍为保留键。
3. **F-07/G-05 残余 [P1/P2] 输出快照与新鲜度边界**：StateSnapshot.sessionId 核对已消除“旧快照+新 session”（第四轮）；session active 时遗留 pending Prestream 现由 OutputGate::discardPendingPrestream() 丢弃（第六轮，计入独立 prestreamDiscardedCount()、不闭锁）；**残余**：若此前从未成功发送过 prestream 即会话 active，丢弃后首个 Flight 仍以 prestream_missing fail-closed（测试已覆盖，仅闭锁原因不同）；OutputGate 用上一周期快照重验 telemetry/nav freshness，接近超时边界时可能把控制期已接受的命令判 stale 并闭锁（默认余量足）；无 FlightRuntime 级/线程 handover 注入测试。
4. **F-12 残余 [P2] 保留键**：kp/alignment/min_prestream 一致性/telemetry+navigation timeout 交叉校验与 `telemetry_stall_ms` 已生效（第三轮）；**仅 `algorithm.timing.startup_timeout_ms` 与 `shutdown_timeout_ms` 仍无运行时消费者**（保留 schema，config README 注明；进程监督启动/关停超时仍由外部控制）。
5. **F-15 已接入**：位姿错配、跨代和晚到导航已做离线回归，真实时钟偏差仍待实测。
6. **F-16 [P2] 调度器残余**：实测频率 measuredFrequencyHz（连续运行段窗口，start()/epoch 重置）与 epoch 重锚已实现并单测（第六轮，含 now/epoch 读取竞态采样）；epoch 变化后首个周期只重锚不执行；**仍一任务一线程**；无窗口化频率/抖动分布；线程模式 epoch 重锚/实测频率日志只做了 manual 单测，无注入/压测；健康监测在回放 seek 下未专项复验。
7. **F-17 [P2] 实机物理制动与高速未验证**：配置/校验已一致（Guard braking 0.3 == 控制器 maxAcceleration 0.3，启动期强制 <=）；**仅以 ≤0.3 m/s 场景回归，≥1 m/s 高速行为未验证**（默认 16 分区几何在 `4.6 m 外中心射线已超出 0.165 m 垂直走廊、16 分区量程 5 m，2 m/s 停机距离 7.22 m 的可见性受几何限制；2 m/s 停机距离规则用加宽走廊单测隔离验证）；真实物理减速度、制动距离与姿态耦合未实测。
8. **F-13 残余 [P2] 取消屏障**：outputStep 现校验快照 epoch==当前 clock epoch（第三轮）；第六轮 sendInFlight_ 定义提交点：cancel() 返回后不再产生新的发送提交，**已提交（可能尚未进入 sink）的发送仍会执行一次且不可撤回**（可能 latched）；sendInFlight() 可观测（testCancelDuringBlockingSend 断言）；无 commit→send 确定性注入测试；cancel 不等待在途发送以避免慢 sink 阻塞控制线程（P0-4 约束）；仍需条件变量/线性化设计评估。
9. **P1-8 残余 [P2] Gate 层授权位**：OnboardDriver 与 FlightRuntime::initialize 双层强制 `allowRealOutput`（第三轮）；`OutputGate` 本身不持有 CLI 授权位，若新增绕过 FlightRuntime 的入口仍需显式校验（ConfigLoader 仍要求 real_hardware/verified/measured）。
10. **P1-5 PX4 restart/frame reset epochs 恒 0**：Ros2MavrosBridge 固定 `px4RestartEpoch=frameResetEpoch=0`（不检测 PX4 重启/参考系重置）；`px4VelocityEstimateValid` 现由 `velocity_local` 新鲜度决定，但 epoch 重置仍不识别，`OutputGate::epochReason` 的真实 PX4 epoch 分支仅时钟/会话兜底。
11. **P1-6 odom 帧/twist 契约未校验**：桥不校验 `frame_id/child_frame_id`，直接把 twist 当世界 ENU；旧消费者按 body twist 旋转，契约冲突未校验/定案（仅在迁移文档列为后续）。
12. **P1-2 observe 可恢复错误策略不一致**：`VelocityController` 注释称 `vio_velocity_limit` 仅拒绝本帧可恢复，但 `FlightRuntime` 对 active 会话任意 observe 非 Ok 都 fail；需统一策略/注释/测试。
13. **回放 metadata 未交叉校验**：`ReplayDriver` 不比较 `file.metadata` 的 vehicleId/platform/calibrationVersion 与当前配置；多任务/跨车回放有风险。
14. ``**bb_app_core 链接 bb_sim_core**`` → **已关闭（第十二轮）**：`bb_app_core` 不再链接 `bb_sim_core`；`SimulationDriver` 移入 `bb_sim_app` → 内部 helper `bb_core_sim`（`bb_simulation` 启动）；`bb_core`/`bb_vision`/`bb_replay`/`bb_onboard`/`bb_simulation` 均无仿真/评价符号（`evidence/sim-isolation.txt`）；编号保留以避免引用错位。
15. **`ReplayClock` epoch>1（纠偏后已实现）**：`ReplayClock` 支持 initialEpoch/reanchorTo；`ReplayEpochTimeline` 校验同 epoch 单调/跨 epoch 重锚；`ReplayDriver` 在 epoch 变化时单调重定基并记录 epochs/reanchors/rebases；`unit_ReplayCompatTest`（19）覆盖 1→3 时间回退与 epoch 5 起播。旧录制转换器（`bb_replay_convert`）与 L2 合成验证完成；**仓内无真实旧格式录制**，旧流缺 NavigationState 无法闭环。
16. **导航/前视视觉/完整 PX4 协议/Gazebo/SITL/SIH/网页/旧测试（纠偏后状态）**：导航新增 trajectory/mapping/planning 离线实现与旧 27UC 路线任务解析/执行（`MissionManager` 委托 + 仿真端到端）；回波地图/障碍跟踪/投影、避障/恢复/冲击状态机 L1 完成；前视板面几何/PnP/雷达七点/外观描述子 L1 完成；Tag 任务状态机 L1 完成；SITL/SIH 环境策略/test-only 入口/launch 与 Gazebo 软件资产完成（**真实实跑未验证**）；台站只读核心完成（**地形净空/复飞/空地执行 BLOCKED**）；旧评估/比赛评分、完整 PX4 协议/解锁/模式切换/Land/失效、EGO 在线轨迹/失锁重定位/全局检索、CAD 自动绕行、旧自动测试全量仍 **未迁**。详见 `docs/FUNCTIONAL_MIGRATION_MATRIX.md`。
17. **真实硬件/标定/平台**：无实测 TMF/相机/飞控标定（CAD `cad_derived_unverified` 仅仿真）；无真实 TMF 发布端/驱动；RPi5/RK3576 未交叉编译/未上板；RKNN/RGA 未接入；真实输出保持关闭。
18. **Logger 其它故障路径**：已修 flush 失败计 written 的缺陷并新增 `/dev/full` 注入测试（第三轮）与 FIFO 关闭读端注入测试（第十四轮，`FifoClosedReaderIsCountedAsWriteFailure`：EPIPE → writeErrors/flush 失败/healthStatus/stop）；磁盘满中途恢复、NFS/权限中途变化等仍无测试。
19. ``**G-04 断档闭锁无直接运行时注入测试**`` → **已关闭（第十四轮）**：新增 `OutputGapFailsClosedAndStopsCommands` 直接注入 60 ms 控制断档（输入保持 20 ms，`max_step_gap_s=30ms`），证实 `velocity_output_gap_or_reset` → 计数 + `FaultLatched` + gate cancel、无新指令；**默认 0.5 s 阈值在默认 150 ms stall/400 ms 参考断流下会先被其它 fail-closed 门捕获**（纵深防御，见 §6.2）；编号保留。
20. **G-07 noReturn 契约依赖上游诚实**：语义已在 TmfTypes/README 明确，但无真实驱动验证；回放/外部来源错误置 true 可绕过覆盖门（dry_run 记录仍受污染）。
21. **G-09 real_hardware 运动/位置/倾角调参上限**：已加 fail-closed 上限（§3.3），但仍属配置边界而非标定/验收；其他未列键（如 kp/kv）未设上限；真实硬件未验证。
22. **旧 Python 兼容/迁移对照**：未做逐函数金样对照；迁移矩阵为文件/模块级，非逐项等价证明。
23. **TSan 限制 [P3]**：全量 TSan（x86_64 非 ROS）在 `setarch x86_64 -R`（禁用 ASLR，规避 GCC 13 TSan 在 Linux 高熵 ASLR 下的 `unexpected memory mapping`）与 `suppressions=evidence/tsan-suppressions.txt` 下 **29/29、0 warning**；抑制仅 4 条外部库（OpenCV aruco/core/imgproc + libtbb），无抑制时 99 条警告（此前 100 条；随 OpenCV/TBB 并行时序波动）全部来自 `cv::aruco::detectMarkers` → OpenCV/TBB 内部（原始日志归档 `evidence/tsan-unsuppressed.log`，27/29、2 个视觉测试因外部库报告失败）；`called_from_lib` 可能遮蔽“我方数据被 OpenCV/TBB 线程访问”的竞争（当前检测路径仅本地 Mat，未见此类栈）；外部库内部竞争未修复、未向上游报告；`halt_on_error=0` 下需查日志/warning 计数；仅 x86_64 非 ROS 构建，ROS 构建/真实硬件未在 TSan 下运行；**不可宣称“零竞争/全平台通过”**。

## 8. 独立审查 / Codex 入口与命令

本轮独立审查由**独立子 Agent**（非实现者）完成并落盘；如用 Codex/其他代理复核，按同一入口：

1. 阅读：`review/USER_TASK_SPEC.md`（逐条要求）、`docs/REFACTOR_DELIVERY.md`（本文）、`onboard/docs/VERIFICATION.md`、`onboard/README.md`、`onboard/docs/ARCHITECTURE.md`、`onboard/docs/MIGRATION.md`、`audit/*`、`review/*review.md`。
2. 只读复验（不要修改 `onboard/`；在独立构建目录）：
   ```bash
   cd /home/waterc/workspace/Boom_Birds/onboard
   cmake -S . -B /tmp/bb-codex-build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON
   cmake --build /tmp/bb-codex-build -j2
   ctest --test-dir /tmp/bb-codex-build --output-on-failure -j2
   /tmp/bb-codex-build/bb_simulation --config config/runtime/simulation.yaml --output-dir /tmp/bb-codex-sim --duration-s 30
   /tmp/bb-codex-build/bb_replay --config config/runtime/replay.yaml --output-dir /tmp/bb-codex-replay
   ```
3. 复跑第一轮复现：review/foundation/repro/（按 foundation-review.md 顶部命令重编）；review/architecture-gap/evidence/ 中脚本/输出；review/round2-*/evidence；review/round3-architecture/（快照 0236、evidence 含 r3_f04_edge）；review/round4-architecture/（快照 0250/0257/0303、sched_epoch_race/sched_restart 探针）；review/round5-architecture/（快照 0315/0328、r5_options_probe、独立 ROS smoke；报告 §8 增量复验）；review/round6-architecture/（快照 0347、独立 TSan 构建/运行与无抑制复现）；review/round7-architecture/（快照 0410 176 文件、vision OFF 独立构建、入口/安装/TSan 复核）；review/round8-architecture/（快照 0431、G-04/FIFO 测试独立复跑与稳定性 repeat、TSan 构建证据）。TSan 复跑：`cmake -S onboard -B $BE/build-tsan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON -DBB_ENABLE_TSAN=ON && cmake --build $BE/build-tsan -j2 && setarch x86_64 -R env TSAN_OPTIONS="suppressions=$BE/evidence/tsan-suppressions.txt:halt_on_error=0" ctest --test-dir $BE/build-tsan --output-on-failure -j1`（ASLR 关闭；外部 OpenCV/TBB 抑制）。
4. 重点核查：F-01..F-17 状态（§6.2）、§7 开放项、`git status`（未提交、旧代码未删）、真实输出隔离（`OutputGate`/`ConfigLoader`/驱动）、真值隔离（`SimulationEvaluator` 仅仿真）、未验证项声明是否与实际一致、文档链接。
5. 输出建议放 review/roundN-*.md（含快照/命令/行号/复现/严重度；已有 round4-architecture-review.md），不要直接改实现源码；由实现者修复后再复验。

## 9. 交付检查清单（对照用户第 22 节压缩清单）

| 要求 | 状态 | 证据/说明 |
| --- | --- | --- |
| 只读全工程审计、Python 清单、深度/TMF/飞控/感知导航/构建/基线测试 | COMPLETE（只读） | `audit/`，676 行清单 |
| C++20 架构/基础框架（clock/databus/scheduler/logger/health/runtime/HAL/config/types） | COMPLETE | `onboard/`；ARCHITECTURE；单测 |
| 两进程/五任务、Event/Periodic/Background、manual 确定性 | COMPLETE（主线）；F-16 残余（一任务一线程） | runtime/、application/、SchedulerTest（24）、ThreadedRuntimeShutdownTest；实测频率/epoch 重锚第六轮已加 |
| 速度控制主线、唯一出口、预流/回读/会话/取消/授权/时效 | COMPLETE（软件）；F-04 真实硬件/F-06/F-13 残余开放 | flight/、FlightRuntime、OutputGate；一致性门仿真/回放 + ROS velocity_local 软件链路已接通（第八轮，第五轮独立复验）；F-13 提交点已定义（在途不可撤回）/F-07 正常预流路径已修（残余 prestream_missing） |
| TMF8829 统一（几何/编码/状态/无效/覆盖/epoch/仿真/回放/Guard） | PARTIAL（仿真混合帧已修；历史插值与逐区契约已接入，真实驱动与标定未完成；真实路径 BLOCKED） | `perception/tof/`、`simulation/Tmf8829SensorModel`、`ReplayFormat`；§7-0 |
| 任务/会话/来源/能源/比赛状态；不扩机库权限 | COMPLETE（接口/状态） | `mission/`；Dock Unavailable；Energy/Match 不参与控制；无 `mission/tasks` 空目录 |
| 仿真/回放共用正式业务、真值仅进独立评价、无真实输出能力 | COMPLETE（自研仿真/回放）；**目标级真值隔离 COMPLETE（第十二轮）** | SimulationDriver/仿真评价仅进入 bb_sim_app → bb_core_sim（bb_simulation 启动）；bb_app_core/bb_core/bb_vision/bb_replay/bb_onboard 无 sim 符号（sim-isolation.txt）；replay dry_run+Recording |
| Gazebo / PX4 SITL / SIH | **NOT RUN** | 无实现/未启动 |
| RPi5 / RK3576 适配、无实板不称通过 | PARTIAL（条件构建+探针）；**未上板** | `hal/raspberry_pi`、`hal/rk3576`、`PlatformTest`、`evidence/vehicle-id/` |
| 配置重构（VehicleConfig ID 区块、公共参数、来源校验、无虚构标定） | COMPLETE | `config/`；ID 0/2 #error；real_hardware 门槛；校准 provenance |
| 日志（异步有界/级别/模块/Git/构建/参数/标定/场景/输入源） | COMPLETE（含 /dev/full 写失败注入） | runtime/logger、回放 metadata、simulation/replay summary；LoggerTest RuntimeWriteFailureIsCountedAndReported |
| 构建（CMake 目标化/可选依赖/安装/入口/无 Python 运行依赖） | COMPLETE（x86_64） | CMakeLists.txt、evidence/install-sim-06/（6 bin：5 对外入口 + 内部 bb_core_sim）；novision 构建 |
| 自动化测试（单测/集成/故障/多线程/ASan/UBSan/TSan） | COMPLETE（新栈）；**TSan 全量 DONE（29/29，外部库抑制）；旧 Python 全量 NOT RUN** | §3.3/§5；Logger 写失败已注入；TSan 修复 ProcessSupervisor 信号竞争；ROS/实机未在 TSan 下运行 |
| 独立全工程审查 + 修复复验 | 八轮（round1–8） | 第一轮 + 第二轮 round2-* + 第三轮 round3-* + 第四轮 round4-* + 第五轮 round5-* + 第六轮 round6-* + 第七轮 round7-* + 第八轮 round8-*；P0 修复；G-01..G-09、P1-A/B、R3-01/R3-02、R4-01..06、R5-01..06、R6-01..04、R7-01..04、R8-01..03（处理/记录）修复；开放项见 §7 |
| 清理（无空目录/占位/临时文件；旧代码保留；不提交） | COMPLETE（onboard 内）；旧代码未删；构建树/证据按批次保留 | `find onboard -type d -empty` 为空、无 `_placeholder`/`.probe`/`__pycache__`；`.vscode/` 非本轮交付 |
| 文档（onboard/README、架构、验证、迁移、根 README/STATUS/REQUIREMENTS/DECISIONS D-108、旧模块迁移指引） | COMPLETE（范围见文档） | 见 §2、§10 |
| 真实输出默认关闭、实机授权/输出隔离、无部署/实飞/降限制 | COMPLETE（隔离/配置/边界） | onboard.yaml dry_run；real_hardware 门槛；无设备连接记录 |
| 未完成/未验证项标注 PARTIAL/BLOCKED/NOT RUN + 证据 | COMPLETE（本文/VERIFICATION） | §0/§5/§7；不称全量完成 |
| 交付材料（基线/映射/结构/迁移清单/验证表/已知问题/Codex 入口） | COMPLETE（材料齐全；内容如实 PARTIAL） | 本文、MIGRATION、VERIFICATION、ARCHITECTURE、review 报告 |

## 10. 交付材料索引

- 代码入口：[onboard/README.md](../onboard/README.md)、[onboard/docs/ARCHITECTURE.md](../onboard/docs/ARCHITECTURE.md)、各模块 README。
- 验证：[onboard/docs/VERIFICATION.md](../onboard/docs/VERIFICATION.md)（命令/环境/结果/失败/跳过/未执行/证据路径）。
- 迁移：[onboard/docs/MIGRATION.md](../onboard/docs/MIGRATION.md) + `audit/python_inventory.csv`。
- 审查：review/foundation-review.md、review/architecture-gap-review.md、review/round2-foundation-review.md、review/round2-architecture-review.md、review/round3-architecture-review.md、review/round4-architecture-review.md、review/round5-architecture-review.md、review/round6-architecture-review.md、review/round7-architecture-review.md、review/round8-architecture-review.md、快照与复现目录。
- 证据：`evidence/`（构建/测试/仿真/回放/安装/ASan/ROS/车辆 ID/平台日志与产物）。
- 基线：批次 `BASELINE.md`；旧栈状态文档 `docs/STATUS.md`（历史保留）。

## 11. 后续建议（按优先级）

1. 关闭安全项：F-04 真实 MAVROS/PX4 台架验证（velocity_local QoS/时间戳/频率/坐标、实测标定与故障注入、PX4 restart/frame epoch 识别；R5-01 有界未就绪已实现，可选 Health 告警）与 F-06 有界停机；F-07 残余快照 freshness 边界/线程 handover 注入；F-13 在途不可撤回语义与确定性注入测试；F-17 实机物理减速度标定验证（配置一致性已修）；F-16 线程模式定向注入/线程模型。
2. 目标级隔离：**已完成（第十二轮）**——`bb_app_core` 不链接 `bb_sim_core`，`SimulationDriver`/真值评价仅在 `bb_sim_app` → `bb_core_sim`（`bb_simulation` 启动）；后续新增仿真依赖须维持该边界（禁止正式库/可执行重新链接 `bb_sim_core`）。
3. TMF 真实发布端、时间戳和逐区有效位需台架样本比对。受阻航点的离线制动与回放见[验证记录](../onboard/docs/VERIFICATION.md)。
4. 导航/视觉：OpenVINS `NavigationState` 契约、EGO 接口/局部地图、前视装甲板/雷达检测（需实测标定/模型）、YOLO/RKNN 后端。
5. 真实链路：TMF 发布端/驱动/MCU 协议、真实相机、MAVROS/PX4 端到端、安全台架、RPi5/RK3576 交叉构建与上板；在实测标定前保持 real_hardware 关闭。
6. 测试/旧栈：迁移旧 Python 关键场景金样对照、Gazebo/SITL/SIH、旧回放兼容、Logger FIFO 等其它故障注入；TSan 已做 x86_64 非 ROS（外部 OpenCV/TBB 抑制），ROS 构建/实机未在 TSan 下复跑；完成全量迁移后再评估旧入口切换与删除。
