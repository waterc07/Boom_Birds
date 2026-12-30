# Tag 飞行任务状态机（旧 `tag_flight_task.py` 离线迁移）

## 速度闭环与录制回放

在仓库根运行，`BIN` 指向构建或安装目录中的可执行文件，`OUT` 为本次独立输出目录。

```bash
M=onboard/config/missions/tag_forward_land.yaml
C=onboard/config/calibration/sim_nadir.yaml
"$BIN/bb_simulation" --config onboard/config/runtime/simulation.yaml \
  --mission "$M" --tag-camera "$C" --scenario onboard/config/scenarios/tag_forward.yaml \
  --output-dir "$OUT/sim"
"$BIN/bb_replay" --config onboard/config/runtime/replay.yaml --speed 0 \
  --mission "$M" --tag-camera "$C" --replay-file "$OUT/sim/replay.jsonl" \
  --tag-frames "$OUT/sim/tag-frames.jsonl" --output-dir "$OUT/replay"
```

`tag_takeoff_land` 与 `tag_return_turn` 用 `tag_home.yaml`。`tag_forward_land` 的落点在起点前 1 m，用 `tag_forward.yaml`。场景用 `world.ground_tag_enu_m` 单独给出地面板中心。仿真端将四角投影到垂直下视相机，独立向地面和盒体求交测距。任务端按导航采样时间匹配角点、测距与模式回读。输入为合成角点，图像识别由下节单独验证。

`FlightRuntime` 从同一快照驱动 `MissionManager`、`TagFlightTask`、速度控制器和输出闸。`QuadrotorPlant` 在预流满足后分步响应 Offboard、解锁和最终降落请求。切入模拟原生降落后停止发送速度，机体按任务降速接地，连续接地后自动上锁。`bb.nadir.v1` 每帧记录 `timeNs`、`epoch`、`nativeLand`、测距和可见时的四角。原始遥测、导航与前向 TMF 在 `replay.jsonl`。回放只用 recording 出口。

## 下视图像回放

从仓库根运行。`BIN` 指向含 `bb_vision`、`bb_tag_replay` 的构建或安装目录。输入样例由 [verify_tag_replay.py](../../../../tools/verify_tag_replay.py) 的 `--images` 生成。

```bash
set -o pipefail
"$BIN/bb_vision" --replay-down < "$OUT/frames/input.jsonl" |
  "$BIN/bb_core" --mode replay --config onboard/config/runtime/replay.yaml \
    --mission onboard/config/missions/tag_takeoff_land.yaml \
    --tag-camera onboard/config/calibration/sim_nadir.yaml \
    --output-dir "$OUT/from-images" > "$OUT/decisions.jsonl"
```

每行一个控制周期，使用单调纳秒时间戳。`timeNs`、`epoch`、`bootEpoch`、`sessionId` 标识当前会话。飞控状态、ENU 位姿与速度、传感器健康标志的完整示例见脚本 `runCase`。有下视图像时提供 `imagePath`、`imageTimeNs`、`rangeM` 和 `rangeTimeNs`。使用本地、去畸变的单通道 8 位图像。

`bb_vision` 将原记录放在 `tick` 内，附上图像尺寸和 `detections`。已有检测可直接在原记录里填 `detections`，略过视觉进程。只接受与 `poseTimeNs`、`rangeTimeNs` 同步的单个目标。`sim_nadir.yaml` 描述水平仿真相机和地面方形标记，不能替代真实相机外参。`TagObservation` 根据角点、距离和偏航换算地面落点，并检查时效、ID 和实测边长。

`bb_tag_replay` 仅把参考值和动作请求写到标准输出。正常完成返回 0，任务故障 1，输入错误 2，记录提前结束 3。`bb_core` 以回放配置的预流时间为下限，另外保存 `commands.jsonl`。图像管道按输入记录的位姿推进，不能证明机体执行了参考值。

## 1. 旧实现审计（`tag_flight_task.py` / `attitude_lifecycle.py` / `tag_landing_fix.py`）

### 1.1 旧阶段与状态

旧 `TagFlightTask` 继承 `AttitudeLifecycle`（再继承 `Lifecycle`），同时维护独立的 `FlightSession` 镜像。

| 层 | 旧状态/阶段 | 说明 |
|---|---|---|
| 生命周期 | `IDLE → PRECHECK → HOLD_READY → OFFBOARD_PENDING → TAKEOFF → HOLD_READY → EXECUTING → LANDING → COMPLETE`；故障/取消→`FAULT_LATCHED` | `recovery_enabled=True` 在 `AttitudeLifecycle.__init__` 直接拒绝；Tag 不进入 RECOVERING |
| 任务步骤 | `phase = HOLD/MOVE/TURN`（`waypoint` 也映射 `MOVE`）；`land` 步进入 `TAG_ACQUIRE → TAG_DESCEND → PX4_FINAL_LAND` | `beginStage` 按 `takeoffOrigin/initialYaw/groundZ/height_m` 计算段目标；到点 + settle + （可选）Tag 捕获后推进 |
| 会话镜像 | `WAITING/EXECUTING/LANDING/WAIT_DISARM/COMPLETE/FAULT_LATCHED` | 只作状态镜像与完成判定，不直接驱动 setpoint；Tag 输出实际由父 FSM/`LifecycleNode`/`px4_interface_node` 完成 |

### 1.2 旧动作/输出

| 动作 | 触发 | 旧语义 |
|---|---|---|
| `hold_setpoint` | 预流/保持/起飞/步骤/降落/捕获 | 父 `holdSetpoint` 生成位置/速度/加速度；`LifecycleNode._hold` 再生成 `ControlCommand` |
| `offboard` | 预流满 `prestream` 且 sending/sensors/pose 就绪 | 请求 PX4 Offboard，不自行切模式 |
| `arm` | 观察到 `offboard` | 请求解锁；不自行 arm |
| `land` | 原生末段确认、预算耗尽、操作员 LAND、latch 后备 | 请求 PX4 原生 Land；不自行切模式 |
| `disarm` | 原生 Land 已接地且连续 `landed_confirm_s` | 请求 disarm；不自行发送 |
| `cancel` / `disable_planner` | COMPLETE、latch、原生 Land 移交 | 旧动作表顺序：latch 为 `disable_planner,cancel[,land]`；原生 Land 为 `cancel,disable_planner,land` |

### 1.3 旧输入与依赖

| 旧输入/依赖 | 旧用途 | 本次 C++ 输入/处理 |
|---|---|---|
| `time.monotonic()` / `motionClock()` | 时钟单调、超时、段时长 | `TagTaskInput.now`（`RuntimeTime`）；未迁独立 `motionClock`（备注） |
| `Observation.session/connected/armed/landed/status_age/pose_age/position/velocity/mode_detail/alignment/sensors_ready/sending/boot_epoch/fault` | 生命周期门、Tag session 镜像、健康闭锁 | `TagTaskInput` 对应字段；`landed` 用 `TagLandedState`；`modeDetail` 使用完整模式名 |
| `currentYaw`（TagFlightNode 从 `ExecutionStatus.control_yaw_world_rad` 注入） | 捕获/对准/到点/边界 | `input.yawEnuRad` + `yawValid` |
| `landingInputsReady`（下视图像/测距/特征/发布者健康） | 预检、解锁前、垂直阶段 | `input.landingInputsReady` |
| `fix = LandingFix(stamp,target,height,source,yaw_valid,identity_stamp,tag_ids)` | 锁定/对准/降落；`freshFix`、捕获样本、对齐、高度一致性 | `input.tagFix`（`TagLandingFixInput`：stamp/target/height/source/yawValid/identityValid/rangeValid/groundValid/boardIdentity） |
| `TagLandingFix`（相机/板 profile、PnP、pose/range 配对、质量/模糊度/跳变、approach） | 生成合法 `LandingFix`；本模块不重做 | **未迁移**；由上游视觉桥负责，本模块对 DTO 做时效/身份/范围/地面一致性复核（fail-closed） |
| `TaskAvoidance` / `task_depth_guard` / trial depth / EKF projection | 避障绕行、深度门、特征失效投影 | **未迁移**；仅保留 `obstacleClear` 可选输入钩子（`obstacleGuardEnabled` 默认 false） |
| `PlatformMissionGate` / handover / airborneLanding / px4_local_feedback | 平台速度接管、空中遥控接管、本地估计 | **未迁移**；本模块只支持非 handover Tag 任务包 |
| `taskFromProfile`（控制器/障碍 profile 限值） | 启动前校验任务速度/加速度/降落速度 | 仅校验任务包自身限值与预算；运行期 profile 由新栈配置负责 |

### 1.4 可离线迁移 vs 未迁移

**已迁移（纯逻辑，无相机/模型/硬件）**：

- `smoothSegment`、`trapezoidDuration`、`trapezoidSegment`、`consecutiveSamples`、`wrap`（`TagTaskMath.hpp`，旧公式原样）。
- 步骤推进：`hold`（`require_tag` 四帧捕获）、`move`、`turn`（展开 `initialYaw + yaw_deg`）、`waypoint`（起飞参考系 `forward/left`）、`land`。
- 目标参考：`MissionReference`（位置/速度/加速度/yaw/max speed）；起飞、步骤、降落分别用五次平滑或 trapezoid（`runtime.velocityMode`）。
- Tag 捕获/对准：`freshFix`、`max_landing_xy_m_s` 横移、`tag_align_m`/`tag_align_s`、连续 4 帧、来源门、`yaw_tolerance`、`max_tag_correction_m`、`task_tag_outside_landing_area`。
- 末段下降：`TAG_ACQUIRE` 恒高等待、`TAG_DESCEND` 按 `landing_speed_m_s`/`flare_speed_m_s` 下降、`heightAgrees`（含 `groundClearanceM`）、`continuous_final_descent` 与固定 `finalCaptureZ` 两种最终捕获、`final_land_confirm_s` 后转入 `PX4_FINAL_LAND`。
- 原生 Land：`auto:land` 回读确认、`final_land_timeout`、`final_land_mode_not_confirmed`、接地连续 `landed_confirm_s` 后 `disarm`、`armed=false` 才 COMPLETE；`manual_mode`/`flight_controller_restart` 不请求后备 Land。
- 生命周期门：预检、预流/Offboard/arm、起飞曲线与稳定窗、路线预算（仅非 `LANDING` 阶段按 `flight_budget_s - landing_reserve_s`）、降落预留（进入 `LANDING` 后 `entered + landing_reserve_s`；原生 Land 阶段用 `final_land_timeout_s` 或完整 `flight_budget_s`）、armed 输入健康（对齐/姿态/setpoint/sensor）、意外解锁/未解锁、接地前 disarm、边界。
- 旧 `FlightSession` 镜像：`active/WAITING`、`WAIT_DISARM`、`unexpected_disarm`、`landing_unconfirmed`、`landed_disarmed`、`offboard_lost`、`session_changed`、`telemetry_stall`、`clock_reset` 及 `TagFlightTask.latch` 的 `manual_mode→offboard_lost`、`status_missing→telemetry_stall` 映射。

**未迁移（明确阻塞/后续任务）**：

- `TaskAvoidance`、`task_depth_guard` 完整避障/绕行/试飞深度宽容/EKF 特征投影；`inertialTurnHold`。
- 平台 handover/`PlatformMissionGate`、`release_verified`、平台 token；`airborneLanding`/`px4_local_feedback`/空中 Tag 搜索；`tag_approach`/返航提前接管（`TagFixSource::Approach` 仅保留枚举，不执行 confirmedApproach 路径）。
- `TagLandingFix` 的原始视觉/标定/profile/PnP/range 配对；真实下视相机、Tag 板 profile、检测节点与到飞行进程的 IPC。
- 真实 PX4/MAVROS 输出与动作执行；ROS 服务/launch；`taskFromProfile` 控制器/障碍限值校验。

### 1.5 旧测试场景 → 新测试

| 旧 `test_tag_flight_task.py` 场景 | 新 `TagFlightTaskTest` |
|---|---|
| `test_complete_routes_in_takeoff_frame`（三任务 × yaw） | `CompletesAllMigratedTagRoutesInTakeoffFrame`（三任务 × yaw 0/π/2/2.8） |
| `test_velocity_motion_profile...`、`smoothSegment` | `MathHelpersMatchLegacyProfiles` |
| `test_task_validation`、`test_impossible_route_budget...`、`test_reject_retired_task`（配置由 E1 MissionLoader 校验） | `ConsumesMigratedMissionTaskPackAndRejectsInvalidConfig` |
| `test_tag_required_before_departure...`、捕获/预算 | `HoldRequireTagFailureTimesOutWithoutCompletion`、`CompletesAll...` |
| Tag 获取/超时/失锁 | `TagAcquireTimeoutLatchesAndRequestsLand`、`TagLossDuringDescentStopsDescentAndRequestsLand` |
| align 收敛/不收敛、落区 | `TagAlignmentNonConvergenceTimesOut`、`TagOutsideLandingAreaLatchesImmediately`、`CompletesAll...` |
| flare/final descent/confirm、continuous | `NativeFinalLandWaitsForGroundConfirmThenDisarm`、`ContinuousFinalDescentHandsOffAtReducedFinalHeight` |
| 观测 stale/future/identity/range/ground | `InvalidTagObservationNeverCapturesHold` |
| 会话故障/状态/模式/disarm | `StatusTimeoutLatchesTelemetryStall`、`ManualModeLatchDoesNotRequestLand`、`UnexpectedDisarmDuringFlightLatchesWithoutDisarmAction` |
| 接地/未解锁/原生 Land 边界 | `PrecheckUnexpectedArmingAndArmTimeoutLatch`、`LandedDuringCaptureIsNotCompletion`、`NativeFinalDisarmBeforeGroundDoesNotComplete`、`NativeFinalDisarmWithoutGroundConfirmLatchesLandingUnconfirmed` |
| 预算/降落超时 | `BudgetUsesNativeLandInsteadOfUntaggedDescent`、`LandingReserveTimeoutLatches`、`LandingOwnsDeadlineAfterRouteBudgetUntilCaptureAndReserve` |
| `test_capture_may_cross_route_deadline_without_early_descent`、`test_capture_and_descent_share_one_landing_reserve` | `LandingOwnsDeadlineAfterRouteBudgetUntilCaptureAndReserve`（跨路线预算保持 TAG_ACQUIRE、捕获进 TAG_DESCEND、entered+14 触发 landing_timeout） |
| Land/取消命令 | `RequestLandAndCancelProduceExpectedActions` |
| waypoint/move/turn | `WaypointStepUsesTakeoffFrameOffsets`、`CompletesAll...` |

## 2. C++ 接口

### 2.1 文件

| 文件 | 内容 |
|---|---|
| `TagFlightTask.hpp` | 状态/阶段/动作/session 枚举；`TagLandingFixInput`、`TagTaskInput`、`TagTaskRuntimeConfig`、`TagTaskConfig`、`TagTaskEvent`、`TagTaskOutput`、`TagFlightTask` |
| `TagFlightTask.cpp` | 配置校验（消费 E1 `MissionTaskPack`/`MissionStep`）与纯状态机 |
| `TagTaskMath.hpp` | `smoothSegment`/`trapezoidDuration`/`trapezoidSegment`/`consecutiveSamples`/`wrapAngle` |
| `src/tests/unit/TagFlightTaskTest.cpp` | 24 个 GTest；全部离线合成观测 |

### 2.2 最小用法

```cpp
MissionDefinition mission = loadMissionDefinition("config/missions/tag_takeoff_land.yaml");
TagTaskRuntimeConfig runtime;             // 默认取旧 Tag 单测/AttitudeMissionConfig 值
runtime.velocityMode = true;              // 旧 px4_velocity 生产路线应显式打开
TagFlightTask task(mission, runtime);
if (!task.start(RuntimeTime::fromSeconds(0.0), sessionId)) { /* reject */ }
TagTaskInput input = /* 本周期飞控/导航/Tag 观测 DTO */;
TagTaskOutput output = task.update(input);
// output.reference: MissionReference（header.valid 为 false 表示停发）
// output.actions: 请求外部执行器处理的 hold_setpoint/offboard/arm/land/disarm/cancel/disable_planner
// output.phase/state/reason/sessionState/sessionReason/events 供诊断/日志/测试
```

### 2.3 输入 DTO（`TagTaskInput`）

| 字段 | 旧对应/用途 |
|---|---|
| `now` | 当前时刻（`RuntimeTime`）；必须单调不回退，否则 `clock_reset` |
| `sessionId` | 旧 `Observation.session`；活跃镜像/父门要求匹配，否则 `session_changed` |
| `connected`、`armed`、`landedKnown`、`landed` | 旧连接/解锁/接地；`landed` 用 `TagLandedState`（Unknown/Ground/Air/Takeoff/Landing） |
| `modeDetail` | 旧完整模式名：`offboard` 才算 offboardObserved；`auto:land` 确认原生 Land；其他模式触发 `manual_mode` |
| `alignmentValid`、`sensorsReady`、`sending` | 旧对齐/传感器/setpoint 流健康；armed 后分别 `vio_or_attitude_invalid`/`sensor_link`/`setpoint_link` |
| `statusAgeS` | 旧 `status_age`；活跃 Tag session 1 s，父门 3 s |
| `poseAgeS`、`navigationValid`、`yawValid` | 旧 `pose_age`/`currentYaw`；非有限/未来/过期按旧超时 fail-closed |
| `positionEnuM`、`velocityEnuMps`、`yawEnuRad` | 场地 ENU 位置/速度/航向 |
| `bootEpochKnown`、`bootEpoch` | 旧 `boot_epoch`；变化触发 `flight_controller_restart` |
| `landingInputsReady` | 旧下视图像/测距/特征/发布者健康；也用于垂直/预检门 |
| `obstacleClear` | 仅当 `runtime.obstacleGuardEnabled=true` 时参与；避障本体未迁移 |
| `fault` | 旧 `observation.fault`；非空直接闭锁 |
| `tagFix` | 上游已校验的 `LandingFix`；无/非法/过期/未来/身份/range/ground 不通过时按旧行为不捕获、最终超时/失锁 |

### 2.4 输出（`TagTaskOutput`）

- `state`/`phase`/`reason`：当前任务状态、阶段、原因码；`phaseName()` 返回旧风格字符串。
- `reference`：`MissionReference`；`header.valid` 仅当本 tick 请求 `hold_setpoint` 且目标有限时为 true；`targetVelocity`/`targetAcceleration` 在 velocity/trapezoid 模式承载速度前馈，`maxCommandSpeedMps` 按阶段（起飞=0.30 m/s、步骤=0.30 m/s、降落=0.15 m/s、保持=0）。
- `actions`：按旧语义的顺序列表（`disable_planner,cancel[,land]`、`cancel,disable_planner,land`、`hold_setpoint,offboard`、`hold_setpoint,arm`、`disarm`、`cancel`）。
- `sessionState`/`sessionReason`/`sessionActive`：旧 `FlightSession` 镜像；`goalReached`、`nativeLandStarted`、`nativeLandConfirmed`、`disarmRequested`、`captureReady`、`stageIndex`；`events` 为本 tick 状态/阶段迁移事件。
- 终态（`Complete`/`FaultLatched`）后 `update` 只返回空动作/无效参考；`stop` 不可逆，Fault 后同一实例 `start` 返回 false；Complete 后可按旧语义重新 `start` 新架次。

## 3. 配置映射（E1 `MissionDefinition.task`）

- 构造要求 `mission.task.has_value()` 且 `kind == "tag_landing"`；`height_m` 由首个航点 z 与 `home_position_enu_m.z` 之差得到（0.8 m），并要求所有航点同高（E1 语义）。
- `TaskLimits`、`TagLandingParameters`、`TaskLandingParameters`、`MissionStep` 直接消费；步骤字段严格校验（最后一步必须只有 `land`；`hold` duration≥0；`move`/`waypoint` 半径 < `max_radius_m`；`turn` 有限；拒绝非末尾 land）。
- 顶层：`position_tolerance_m`、`speed_tolerance_mps`、`takeoff_speed_mps`、`transit_speed_mps`、`landing_speed_mps`；步骤目标用 `transit_speed_mps`，起飞用 `takeoff_speed_mps`，降落用 `landing_speed_mps`。
- 交叉边界按旧 `loadTask`：`flare_height < height`、`flare_speed <= landing_speed`、`tag.align < tag.max_correction`、`yaw_tolerance < pi`、`final_land_height < flare_height`、`landing_reserve < flight_budget`。
- `validateBudget`：起飞段（attitude 1.875h/v 或 velocity trapezoid）+ `stable_duration_s` + 各步骤时长（含 `settle_s`）；`>= flight_budget - landing_reserve` 抛 `tag_task_nominal_duration_exceeds_flight_budget`。旧 handover 额外 `tag_acquire_timeout` 分支未迁移（handover 不支持）。
- `TagTaskRuntimeConfig` 补充旧 `AttitudeMissionConfig`/`RuntimeConfig` 的时序：默认 `flightBudgetS=45`、`landingReserveS=14`（旧 Tag 单测默认；旧 velocity 生产配置为 60/14，接入时显式设置）；`prestreamS=1.2`、`stableDurationS=1.0`、`statusTimeoutS=1.0`、`modeTimeoutS=3.0`、`poseTimeoutS=0.2`、`precheckTimeoutS=20`、`holdReadyTimeoutS=45`、`landedConfirmS=1.0`、`sensorFaultConfirmS=0.30`、`setpointInterruptTimeoutS=1.0`、`groundClearanceM=0.05`。
- `velocityMode` 默认 false（对齐旧 `makeTask` 默认；此时为五次平滑）；旧生产 `px4_velocity` 路线接入时设 true（trapezoid）。
- `expectedBoardIdentity` 为空表示接受上游 `identityValid=true` 的任意板；非空时 `fix.boardIdentity` 必须匹配，否则 `freshFix` 失败（身份不一致 fail-closed）。

## 4. 必须保留的精确行为/偏差说明

### 4.1 时间与失效

- `now` 必须有限且不早于上次 update/start/entered；回退→`clock_reset` 终态；Tag session 镜像同样拒绝回退。
- 活跃 Tag session 镜像要求 `connected` 且 `0 <= statusAgeS <= 1.0`，否则 `status_missing`（`sessionReason=telemetry_stall`）；父门另外按 3 s 检查（`final_land_status_missing` 在原生 Land 阶段）。
- 观测 `fix.stamp` 必须 `0 <= now-stamp <= tag_timeout_s`；未来（负 age）/过期均视为无有效 fix，不刷新样本年龄、不捕获；最终按阶段超时或 `task_tag_lost` 闭锁。
- 身份/range/ground：`identityValid`、`rangeValid`、`groundValid` 任一 false，或 `expectedBoardIdentity` 不匹配，或 `target.z` 偏离 `groundZ` 超过 `max_tag_ground_error_m`，均视为无有效 fix。
- `log_state`：发生状态/阶段迁移时记录 `TagTaskEvent{at,from,to,phase,reason}`；`history()` 保留完整历史，`output.events` 返回本 tick 新增事件。

### 4.2 任务/捕获/降落

- 起飞/步骤/降落参考按旧 `holdSetpoint`：`hold` 步停在原位；`move/waypoint` 目标 = `takeoffOrigin + R(initialYaw)*(forward,left)`，高度 `groundZ+height`；`turn` 目标 yaw = `initialYaw + yaw_deg`（跨 ±π 展开）。
- 到点 = 段时长已到 + 位置/速度/航向容差；`hold require_tag` 需 `hold` 步在启动后的 `require_tag` 为真且 4 个不同 stamp 的有效 Tag（间隔 ≤ `tag_timeout_s`）；否则阶段超时 `task_stage_timeout`。
- Tag 捕获：`freshFix && yaw_valid`；`landingCaptureSamples>=4`（不同 stamp、`source∈{tag,resolved_tag}`）；`aligned`（位置 xy≤align_m、速度 xy≤stable_speed、yaw≤yaw_tolerance）持续 `tag_align_s`；成功后 `captureReady/goalReached=true`、phase→`TAG_DESCEND`。
- 预算/预留顺序（旧测试 `test_capture_may_cross_route_deadline_without_early_descent` 的依据）：旧 `AttitudeLifecycle.tick` 先处理 `state == LANDING` 返回 `_landingActions`，之后才检查 `flight_budget_s - landing_reserve_s`；因此进入 `LANDING`（`TAG_ACQUIRE`/`TAG_DESCEND`）后路线预算不再触发提前下降或 `mission_time_budget`，仅 `entered + landing_reserve_s` 触发 `landing_timeout`，且捕获成功不重置 `entered`。原生 Land 启动后 `nativeFinalTick` 改用 `final_land_timeout_s` 或完整 `flight_budget_s`。本 C++ 严格按该顺序；回归 `LandingOwnsDeadlineAfterRouteBudgetUntilCaptureAndReserve`（已验证若把预算门放回 `landingWrapper` 之前，该用例失败）。
- `landingSetpoint` 横移按 `max_landing_xy_m_s * dt`（`dt=min(0.05,max(0,now-last))`）；垂直在 `finalCaptureZ` 未锁定且对齐稳定 `align_s` 后按 `flare_speed`（高度≤flare_height）或 `landing_speed` 下降，最低 `groundZ-0.2`。
- 高度一致性：`|fix.height - (position.z - groundZ + ground_clearance)| <= max_tag_ground_error`；不一致时未连续捕获/对准会重置，非 continuous 时以当前位置冻结高度。
- 固定高度模式：`height <= final_land_height_m` 时记录 `finalCaptureZ` 并保持该高度，`height <= final_land_height_m+0.02` 且速度≤stable 时进入 near；`final_land_confirm_s` 后发 `[cancel,disable_planner,land]`，置 `nativeLandStarted`。
- `continuous_final_descent=true`：高度≤flare_height 且 vz 在 `[-(flare_speed+0.03),0.03]` 计入 near；`height<=final_land_height_m` 时 handoff；无需先停在固定高度。
- 原生 Land：仅 `auto:land` 确认；`modeDetail` 非 offboard 且 native 未确认或已确认后切走→`manual_mode`；`landed` 接地且 armed 连续 `landed_confirm_s` 后发 `disarm`；`armed=false` 才 COMPLETE；`landed` 未确认接地时 `disarm` 在 session 镜像中可导致 `landing_unconfirmed`。
- `TagFlightTask.requestLand`/旧 `land` 覆盖：直接 latch `task_land_requested`（不伪造 Tag fix）；已起飞时动作含 `land`。`requestCancel`：`manual_cancel`，已起飞动作含 `land`。

### 4.3 已明确的差异/简化（相对旧实现）

1. **未实现** `handover`/平台接管、`airborneLanding`、`px4_local_feedback`、`TaskAvoidance`、`inertialTurnHold`、approach/airborne 搜索、EKF projection。
2. **未实现** 独立 `motionClock`：统一使用 `input.now`；旧慢仿真用 `motionClock` 的用例未迁；接入仿真回放时由上游提供统一业务时钟。
3. **`TagLandingFix` 原始校验未迁**：不在本模块做 PnP/测距配对/板 profile/质量/模糊度/旋转跳变；要求上游提供已校验的 `TagLandingFixInput`，并额外复核 `identity/range/ground`。
4. **obs 故障/健康为 DTO 输入**：`sending/sensorsReady/alignmentValid/landingInputsReady/modeDetail/statusAgeS` 等当前新栈 DTO 尚未提供，需要 lead 接入设计（见 §6）。
5. **旧 `TagFlightTask.latch` 的 `land` 后备** 已保留：`flightStarted` 后除 `manual_mode`/`flight_controller_restart` 外均追加 `land`；`manual_mode` 不争抢 Land。
6. **`TagFlightTask` 终态不可重启**：Fault 后 `start` 返回 false；Complete 后允许新架次（旧 `start` 语义）；重启会清空历史/事件/会话镜像。
7. **`MissionManager` 的 `waypoints` 映射不参与本模块**：Tag 步骤与 `land` 目标由任务包步骤 + 标签/落点决定；不要用 E1 的 `waypoints` 回 home 语义替代 Tag 降落。
8. **`height_m` 推导**：由 `mission.waypoints[0].z - home.z` 得到；`MissionTaskPack` 本身未保存 `height_m`；如未来任务包出现不同高度航点会直接拒绝（E1 任务包要求同高）。
9. **`MissionReference.docking` 固定 false**：Tag 降落目标是板而非库位；如未来需要库位窄走廊策略，由上层按 `phase/landing` 决定。

## 5. 构建与测试

在 WSL 中：

```bash
export BE=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01
flock /tmp/bb-build.lock cmake --build "$BE/build" --target unit_TagFlightTaskTest -j2
"$BE/build/tests/unit_TagFlightTaskTest" --gtest_color=no
```

- 本次结果：`25 tests from TagFlightTaskTest`，**25 PASS**；日志：`$BE/evidence/dev-tag/unit_TagFlightTaskTest.log`。
- 构建日志：`$BE/evidence/dev-tag/build.log`（目标构建）、`$BE/evidence/dev-tag/shared-build.log`（全量共享 Debug 构建 72/72 通过，收尾复跑）。
- 测试不连接设备、不启动节点、不发送真实输出；所有路线为合成观测 + 简单运动学跟随。

## 6. 机载入口的缺口

### 6.1 当前缺口（事实）

1. 机载 `bb_core` 暂未消费 `bb_vision` 的 Tag 观测。离线管道的接收端是 `bb_tag_replay`。
2. **Runtime 输入字段不足**：`VehicleTelemetry` 目前只有 `armed/offboard/landedKnown/landed/linkConnected/epoch` 等，没有 `modeDetail`、`statusAgeS`、`sending`、`sensorsReady`、`alignmentValid`、`landingInputsReady`、`fault`；`NavigationState` 无独立 pose age/valid（可由 `DataHeader` 与运行时计算）；`StateSnapshot` 无 `TagLandingFixInput`。需 lead/E1 定义最小扩展或由一个适配层从 MAVROS/OutputGate/Guard/Vision 汇总 `TagTaskInput`。
3. **无 Tag 动作执行器**：`TagTaskOutput.actions` 目前只是请求；`MissionManager` 只生成 `MissionReference`，`FlightRuntime`/`OutputGate` 负责命令/输出。接入时必须由 lead 设计已授权、fail-closed 的 action router（arm/offboard/land/disarm）并继续禁止真实解锁/输出，直到用户明确授权。
4. `MissionManager` 执行航点与路线任务，Tag 阶段尚未接入机载会话。

### 6.2 最小接入建议（不改现有文件的思路）

- 在 `MissionManager::update`（或 lead 设计的 `TagTaskExecutor`）增加分支：`definition_.task` 存在且 `kind==tag_landing` 时，创建并驱动 `TagFlightTask`；无 task 的 waypoint/hover 保持现状。
- 输入适配器：`now` = 业务周期时刻；`sessionId` = 当前 `MissionManager`/`FlightSession` 会话；`positionEnuM/velocityEnuMps/yawEnuRad` = `NavigationState`；`armed/offboard/landed` = `VehicleTelemetry`；`modeDetail` 由 MAVROS `State.mode`/`mode_detail` 提供；`statusAgeS` = telemetry header age；`sending/sensorsReady` 来自 OutputGate/FlightRuntime guard；`landingInputsReady` 由 Tag/视觉健康汇总；`tagFix` 由新的 Tag 观测桥提供。
- 输出适配器：`TagTaskOutput.reference` 直接作为 `MissionReference` 返回（已同类型）；`actions` 映射到 lead 的 action router；`state/phase/reason/sessionState/events` 写日志与状态快照；在 action router/输出授权未完成前保持 dry-run/无真实输出。
- 安全：`TagTaskInput.fault`/`landingInputsReady=false`/`modeDetail` 异常/会话/重启/时钟回退/观测过期全部闭锁；`TagLandingFixInput` 身份/range/ground 非法不捕获；不得用仿真或假检测替代真实观测。
- 建议的最小新增运行字段（由 lead/E1 决定）：`TagLandingFixInput`（或等价）；`modeDetail`；`statusAge`；`sending/sensorsReady/alignmentValid`；`landingInputsReady`；`fault`；`bootEpoch`；`sessionId`；最好由 `StateSnapshot` 统一快照。

### 6.3 阻塞项总结

- **硬阻塞**：真实下视相机 + Tag 标定/板 profile + 检测/测距到飞行进程的 IPC（当前不存在）；不得伪造检测/标定/解锁。
- **软阻塞/lead 设计**：Runtime DTO 字段与 action router；`mission/tasks` 接入 `MissionManager`；真实输出授权仍关闭；手眼/时间同步与实机验收未做。
- 在以上阻塞解除前，本次交付仅为**离线状态机与合成观测验证**，不能声称 Tag 降落/实机/全链已通过。

## 7. 证据

- 旧代码：`companion/ros2_ws/src/boom_birds_bringup/boom_birds_bringup/tag_flight_task.py`（阶段/动作/输入/Math）；`tag_landing_fix.py`（原始观测校验，未迁）；`attitude_lifecycle.py`/`lifecycle.py`（旧生命周期门）；`test/test_tag_flight_task.py`。
- 新结构：`onboard/inc/mission/MissionTypes.hpp`（`MissionTaskPack`/`MissionStep`/`TaskLimits`/`TagLandingParameters`/`TaskLandingParameters`）；`onboard/src/mission/MissionLoader.cpp`（task 段严格解析）；`onboard/config/missions/tag_*.yaml`。
- 新测试日志：`/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/evidence/dev-tag/unit_TagFlightTaskTest.log`（25/25 PASS）。
- 构建验证：`bb_mission` 目标与 `unit_TagFlightTaskTest` 目标在共享 Debug 构建中通过；具体日志见 `evidence/dev-tag/build.log`。
