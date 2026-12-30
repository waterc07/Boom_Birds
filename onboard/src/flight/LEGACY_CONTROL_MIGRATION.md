# 旧飞行控制/失效纯模块迁移审计（第二轮增量）

- 状态：**离线纯逻辑迁移完成（IMPLEMENTED / 未接入运行时）**；`unit_LegacyFlightControlTest` **44/44 PASS**。
- 写入范围：`onboard/flight/` 新文件、`onboard/src/tests/unit/LegacyFlightControlTest.cpp`、本文件。未修改 `OutputGate.*`、`FlightRuntime.*`、`VelocityController.*`、`MavrosSetpointMapper.*`、`Ros2MavrosBridge.*`、CMake、总文档。
- 边界：不连接设备/飞控/ROS，不发真实 setpoint/arm/mode 命令；`landing_ekf_*` 为旧 **TEST-ONLY** 语义（无接触检测、无飞控读数/输出）；这些模块**当前速度主线默认不启用**。
- 结论：`handoff` 已被新栈 `SitlHoldRelay` 覆盖（不重复迁移）；`telemetry_budget`、`landing_ekf_{height,reference,projection}`、`control_protocol`、`px4Target/groundTarget/limit` 为纯逻辑缺口，已迁；`external_vision`/`px4_failsafe` 与 `OutputGate`/桥接大范围重叠或依赖 ROS/MAVLink，仅审计并记录缺口。

## 1. 审计方法与旧基线

### 1.1 旧文件与测试

| 旧文件 | 行数/角色 | 旧测试 |
|---|---|---|
| `companion/ros2_ws/src/boom_birds_control/boom_birds_control/handoff.py` | 23 行，接管距离判定 | `boom_birds_nav/test/test_bringup_geometry.py:63-73`；已由 `SitlHoldRelay` 测试覆盖 |
| `.../telemetry_budget.py` | 61 行，请求档/UART 容量 | `test/test_telemetry_budget.py` |
| `.../landing_ekf_height.py` | 76 行，测距→EKF 高度 | `test/test_landing_ekf_height.py` |
| `.../landing_ekf_reference.py` | 185 行，视觉→EKF XY 参考/选择器 | `test/test_landing_ekf_reference.py` |
| `.../landing_ekf_projection.py` | 117 行，特征/EKF XY 投影 | `test/test_landing_ekf_projection.py` |
| `.../control_protocol.py` | 116 行，Command/ControlIngress | `test/test_attitude_control.py:103-115`、`test/test_velocity_guidance.py:247-264,411-439`（集成语义） |
| `.../external_vision.py` | 51 行，VIO→MAVROS ODOMETRY | `test/test_external_vision.py`（依赖 ROS msg/rclpy，未运行） |
| `.../px4_failsafe.py` | 1060 行，PX4 setpoint 发送闸门 | `boom_birds_nav/test/test_px4_failsafe.py`（848 行） |
| `.../mavros_ekf_reference.py` | MAVLink ODOMETRY/ESTIMATOR_STATUS 解析 | `test/test_mavros_ekf_reference.py`（ROS 部分未运行） |
| `companion/ros2_ws/flight/control/rmuc2027_flight_core.py` | 140 行，`limit`/`AttitudeTarget`/`px4Target`/`groundTarget`/`FlightCore.track` | `flight/test/test_rmuc2027_flight.py:264-307`、`test_rmuc2027_onboard.py:298-328`（ROS/仿真依赖，未全跑） |

旧纯测试基线（只读运行，用于确认行为规格）：

- `test_telemetry_budget.py` + `test_landing_ekf_{height,reference,projection}.py`：**42 passed**（系统 Python 3.12 / pytest 7.4.4）。
- `boom_birds_nav/test/test_px4_failsafe.py`：**42 passed**（设置 `PYTHONPATH=.../boom_birds_control`，纯状态机，不导入 rclpy）。
- `test_external_vision.py` / `test_mavros_ekf_reference.py` ROS 部分因系统 Python 无 `rclpy` 未运行；仅按源码与测试逐条审计。
- `rmuc2027_flight_core` 金样用 `companion/ros2_ws/.venv`（numpy 1.26.4 / scipy 1.11.4）直接调用旧函数生成；`pymavlink 2.4.49` development 方言提供 `unpacker.size` 作为 telemetry 载荷输入。

## 2. 覆盖矩阵（旧 → 新栈 → 本轮处理）

| 旧模块 | 新栈当前覆盖（只读审计） | 本轮处理 |
|---|---|---|
| `handoff.py` | **已覆盖**：`onboard/{src,inc}/hal/sitl/SitlHoldRelay.*` 的 `sitlHandoffAllowed` 与旧公式逐项一致（3D 距离 `<= maxDistanceM`、非有限/门限<=0 拒绝）；`SitlGuardTest.cpp:587-638` 覆盖距离、边界 0.5/0.5001、NaN 与锁定转发。旧 `handoffAllowed` 自身仅被 `test_bringup_geometry` 使用，未接入旧生产节点；新栈 SITL 待命/接管由 `SitlHoldRelay` 承担。 | **不重复迁移**，本文件记录覆盖证据。 |
| `telemetry_budget.py` | **未覆盖**：`onboard` 无 MAVROS 流请求档/UART 下行/上行容量核算；当前配置与运行时无遥测请求调度消费者。 | 迁为 `TelemetryBudget.*`（纯计算；不配置/不请求流）。 |
| `landing_ekf_height.py` / `landing_ekf_reference.py` / `landing_ekf_projection.py` | **未覆盖**：`onboard` 无 EKF 高度/视觉参考/投影；`TagFlightTask` 只消费 Tag fix，不消费 EKF 参考；新栈 `NavigationState` 直接来自 VIO/桥接。 | 迁为 `LandingEkfReference.*`、`LandingEkfHeight.*`、`LandingEkfProjection.*`；保持 TEST-ONLY。 |
| `mavros_ekf_reference.py` | **未覆盖**：属 MAVLink ODOMETRY/ESTIMATOR_STATUS 线协议解析 + SIH 时间映射 + 节点时钟；新栈无对应解析器，非纯逻辑。 | **不迁移**（ROS/MAVLink 适配层）。 |
| `control_protocol.py` | **部分概念对应、无直接实现**：`FlightSession` 负责 7 态会话/故障闭锁；`OutputGate` 校验 session/sequence/validUntil/epoch/取消屏障；`MissionManager` 是配置/来源驱动，没有旧 `ControlIngress` 的 uuid 会话、`trajectory_id` 退役、`EXECUTE/CANCEL/HOLD`、`stamp/valid_for` 网络 TTL。 | 迁为 `ControlIngress.*`（入口契约纯状态机；不发给飞控）。 |
| `external_vision.py` | **未迁移**：新 `Ros2MavrosBridge` 只订阅 `/boom_birds/vio/odom_ego`（入站 VIO → `NavigationState`）及 MAVROS `local_position/velocity_local`（入站速度反馈）；**没有** VIO 机体系 odom → MAVROS ODOMETRY 的外部视觉出站发布，也没有 `EKF2_EV_CTRL=4`/协方差/启动门实现。`onboard/docs/MIGRATION.md:43,77` 记录估计器健康/外部视觉证据门未迁。 | **不迁移**；审计记录帧/协方差/启动门契约与缺口（§5）。 |
| `px4_failsafe.py` | **重叠但非等价**：`OutputGate` 覆盖预流前置条件、遥测/导航/命令新鲜度、armed/offboard/landed 回读、epoch 变化、命令 sequence/有效期、故障永久闭锁；不含旧 `Px4FailsafeMonitor` 的 7 路输入逐路超时、事件类闭锁重建、`DEGRADED`、2N 迟滞恢复、`boot_id`/规划拒绝/轨迹作废状态。 | **不迁移**；审计覆盖/缺口（§4.1）；不建议在当前速度主线替换 `OutputGate`。 |
| `flight_core.py` 的 `px4Target/AttitudeTarget/groundTarget/limit` | **未覆盖**：新栈为速度主线（`VelocityController` → `VelocityCommand` → `MavrosSetpointMapper` 的 NED 速度+yaw；type mask 2503/2055），`OutputGate` 无姿态四元数/推力输出路径；`FlightCore.track` 姿态控制律也未迁。`MavrosSetpointMapper` 覆盖 ENU↔NED 速度/yaw 变换。 | 迁为 `Px4Target.*`；`FlightCore.track` 不迁。 |
| `px4_frames.py`（上下文） | 新 `MavrosSetpointMapper` 覆盖速度/yaw NED 变换与 mask；旧 `LocalFrameAlignment`/完整 setpoint 校验/设置点限幅未迁；新 `OutputGate` 检查 epoch 但 ROS 桥 epoch 恒 0。 | 只记录发现（§5）；不在本轮迁移。 |

## 3. 已迁移 API 与旧语义

命名空间统一 `boomBirds::legacy`，文件均在 `onboard/flight/`；`flight/*.cpp` 自动编入 `bb_flight`。

### 3.1 `TelemetryBudget.*`（旧 `telemetry_budget.py`）

- API：`observationIntervals(controlMode, sih, platform, ekf)`、`budgetReport(baud, mavRateBytesPerSecond, payloadSizes, platform, signedFrames, reserve, controlMode)`；返回 `TelemetryBudgetReport`（`status/baud/mavRate/reserve/required/usable/streams/uplink/limitations`）。
- 旧语义完整保留：`companion_attitude` / `px4_velocity` / 其他字符串分支；`sih` 仅 companion_attitude；`platform` 增 85、降 30/32、置 230=100000；`ekf` 再取 331/230 的 min；budget 里 `ekf = controlMode != "px4_velocity"`；8N1 10 bit/byte；`usable=min(baud/10,mavRate)*(1-reserve)`；`reserve∈[0,1)`；signed overhead 25 vs 12；`px4_velocity` 上行四流（331@50/84@50/111@20/0@1）与独立 `baud/10*(1-reserve)`；`required<=usable && uplink` 才 `BUDGET_OK_UNVERIFIED`，否则 `BUDGET_INSUFFICIENT`；固定 limitations 文案。
- 金样（测试锁定）：115200/8000 默认 `required=12099, usable=6400` → INSUFFICIENT；230400/16000 → OK（usable 12800）；230400/8000 → INSUFFICIENT；platform `14079`；platform+signed `16497`；px4_velocity 230400/16000 `11814`，uplink `16081/18432`；`px4_velocity+platform` `12534`；下行够而上行不够（150000/30000）仍 INSUFFICIENT。
- 与旧差异：缺少 `payloadSizes[mid]` 时旧抛 `KeyError`，C++ 抛 `std::invalid_argument("missing_payload_size:<id>")`（fail-closed，不补 0）；其余数值/原因一致。
- 使用边界：只做离线容量核算，**不**保证实际帧、其他流或设备时间戳；不是上电/飞行许可。

### 3.2 `LandingEkfReference.*` / `LandingEkfHeight.*` / `LandingEkfProjection.*`

- `LandingEkfReference`：`check()`（`sample_missing → estimator_unavailable → sample_invalid → position_stale → position_accuracy → ok`，顺序同旧）、`visualValid()`、`seed()`（先 reset；`visual_pair_invalid`/`sample_missing`/`estimator_unavailable` 等）、`update()`（锚点 epoch/counter、乱序、`reference_expired`、`position_jump`（位移/速度/dt==0 移动）、`estimator_reset`；失败 reset 并返回 nullopt）；`hasAnchor()/reason()`。
- `LandingReferenceSelector`：视觉有效时返回视觉误差（即使 EKF 样本缺失/无效）；视觉丢失/过期立即切 `ekf` 并锁存；参考失败后 `failed` 直至 `reset()`；`step()` 返回 `optional<Vec2>`；`markFailed()` 供投影异常路径复用旧 `selector.mode="failed"` 语义。
- `LandingEkfHeight`：六项正有限门限（`height_reference_limits`）；`step(now,sample,rangeStamp,rangeHeight)`；垂直字段校验（`vertical_position_valid`、z/vz/accuracy 必须存在且有限、age/accuracy/|vz| 门）；range 有效时每次重锚定并返回 `range_height`；range 缺失/坏配对后转 EKF；`ekf_vertical_invalid/reset/jump`、`height_anchor_missing/expired/out_of_bounds`；failed 粘滞直到 reset；**不检查水平字段**（旧 TEST-ONLY 语义）；无接触检测。
- `EkfLandingProjection`：`FeatureWorldSample/WorldFeedback`；NED→VIO world 旋转 `[[s,c],[c,-s]]`（`s=sin(worldToEnuYawRad), c=cos`）；视觉/锚点配对校验（`feature_pose_pair_invalid`、`ekf_sample_missing`、`ekf_velocity_limit`、`invalid_vector`、`estimator_reset` 等）；支持 `anchorEkf` 延迟配对并把位置传播到最新 EKF；视觉重新出现后目标冻结；任何失败置 selector failed、reset reference/anchor，reason 为失败码；`reset()` 是唯一恢复。
- 旧测试映射：`test_landing_ekf_height.py` 全部场景、`test_landing_ekf_reference.py` 全部场景、`test_landing_ekf_projection.py` 的纯数学场景（旋转/重置/配对/延迟/速度限制）均在新测试覆盖；`test_landing_ekf_projection.py:63-89` 依赖 `AttitudeController` 的闭环数值未迁（姿态控制器不在本轮范围）。
- 与旧差异：旧 dataclass 的“类型不对/长度不对”在 C++ 由强类型消除；`None` 用 `std::optional`；其余数值门/原因码/粘滞与重置一致。

### 3.3 `ControlIngress.*`（旧 `control_protocol.py`）

- API：`CommandKind{Execute=1,Cancel=2,Hold=3}`、`ControlCommand`（完整旧字段契约）、`ControlIngress(maxTtl=0.2, futureTolerance=0.03, sessionFactory={})`、`openSession/cancel/close/receive/active` 及只读状态。
- 旧语义保留：`old_session` → `unordered` → `invalid_trajectory` → `unknown_command` →（CANCEL 特判）→ `retired_trajectory` → `invalid_landing_command` → `nonfinite` → `invalid_validity` → `expired` → `clock_reset` 的顺序；`landing=true` 仅 HOLD 允许（CANCEL 分支在其之前）；CANCEL 不校验有效期/非有限字段，退役 `max(retired, cmd.trajectory, trajectory)`；接受时 `deadline = monoNow + min(validFor, stamp+validFor-rosNow)`（不续满 TTL）；`active` 先时钟回退、再 `monoNow>=deadline || rosNow>=stamp+validFor`；`lastRos` 只在 accept/active 更新，close 不清除；`cancel()` 默认 `cancelled`；`close()` 清 session。
- 与旧差异：会话 ID 默认生成同格式 UUIDv4（旧 `uuid.uuid4`；非安全随机源，仅标识用途），可注入 `sessionFactory` 供确定性测试；`CommandKind`/bool/3D 向量为强类型；非法 kind 通过强转值检测保留 `unknown_command`。
- 对比现有输出门：`ControlIngress` 是**入口协议**，不判断飞控许可；`OutputGate` 的 `command_expired/sequence_not_increasing/session_mismatch` 等是**出口授权**；两者若未来共同使用，必须保持各自独立，不要把 ingress accepted 当发送许可。

### 3.4 `Px4Target.*`（旧 `rmuc2027_flight_core.py` 子集）

- API：`AttitudeTarget{stamp, quaternionWxyz, thrust, yawRate}`、`limitVector(Vec3, maximum)`、`px4Target(stamp, control[roll,pitch,heading,thrust], yawFeed, offset)`（含显式参数重载）、`groundTarget(stamp, Matrix3)`。
- 旧公式：`yaw = offset - heading`；`q = Rz(yaw) * Ry(-pitch) * Rx(roll)`（等价 scipy `Rotation.from_euler('ZYX',[offset-heading,-pitch,roll])`）；`rate = -yawFeed`（缺省 nullopt）；校验 stamp/offset/roll/pitch/heading/thrust 有限、`0 <= thrust <= 0.78`、yawFeed 有限，否则 `invalid_argument("invalid attitude target")`；`groundTarget` 取 `atan2(R[1,0], R[0,0])`、零推力/零 roll-pitch/无偏航率。
- 金样：测试锁定 8 组旧 `px4Target` 四元数（含 offset=π/2+0.37、负 heading、thrust 0/0.78、yawFeed 正负/0）与 5 组 `groundTarget`（identity/30°/π/-120°/roll-pitch-yaw）；四元数按“最大分量非负”规范化后比较（旧 scipy 不规范化符号，旧测试用 `abs(dot)≈1`；C++ 不强制规范化以保持原公式）。
- `limitVector`：按欧氏范数等比缩放，分母 `max(1e-8, norm)`；旧实现不校验有限性，NaN/inf 会传播（测试明确锁定，不静默归零）；零向量/未超限原样返回。
- 未迁：`FlightCore.track` 姿态控制律、`REFERENCE_HOVER`、`BRIDGING` 等；新栈速度主线不消费姿态目标；无 PX4 姿态 setpoint 输出 sink。`AttitudeTarget` 仅作为 legacy/离线数据与未来姿态路线候选。

### 3.5 已被覆盖、不重复迁移：`handoff`

- `sitlHandoffAllowed(commandRos, positionRos, maxDistanceM)` 与旧 `handoffAllowed` 对齐：先拒绝门限非有限或 `<=0`，再拒绝任一向量非有限，最后 `(command-position).norm() <= maxDistanceM`；`SitlGuardTest.cpp:626-638` 覆盖 0.5/0.51、门限 0、NaN；`:587-624` 覆盖 READY/距离/位姿新鲜/接管后透传/非 READY 透传。
- 旧 `handoff.py` 没有生产节点调用；新栈只需 SITL relay 语义。本轮不新增 `HandoffPolicy.*`，避免两套距离门漂移；若后续 EGO 在线接管恢复，复用 `sitlHandoffAllowed` 或抽公共 helper 即可。

## 4. 与现有实现覆盖关系（只读对照）

### 4.1 `OutputGate` vs 旧 `px4_failsafe` / `px4_frames`

| 旧 `px4_failsafe` 能力 | 新栈现状 | 差异/缺口 |
|---|---|---|
| 7 路信号（setpoint/VIO/IMU/mavlink/heartbeat/camera/odom_ego）逐路超时；必需 5 路阻塞、可选 2 路降级 | `OutputGate` 检查 telemetry/navigation 新鲜度、link/armed/offboard/landed、命令 age/validUntil、session/sequence/epoch；`FlightRuntime`/`Guard` 另查 TMF/Guard/导航 | 无逐路 `SignalId` 年龄/缺失监控；`camera`/`odom_ego`/`IMU`/`mavlink_link`/`heartbeat` 独立门未迁；新栈依赖上游 `DataHeader` 新鲜度与 `VehicleTelemetry` 回读。 |
| `INIT→OK/DEGRADED/STOPPED`；`INIT` 也要连续 N 次新鲜；`DEGRADED` 仍允许发送 | `OutputGate` 预流 `Waiting` 返回等待，首个有效预流后才允许 Flight；任何校验失败 `rejectLocked(..., latch=true)` 永久停发 | 新栈无 `DEGRADED`；不接受“部分放行”；闭锁比旧实现严格（旧事件故障可经 2N 迟滞恢复，新 `OutputGate` 不自动恢复）。 |
| `recovery_fresh_samples=5`：恢复需 2N 次干净评估（清闭锁 + 重新武装）；抖动链路不重开 | 无恢复路径；`stop` 不可逆 | 若运维要求自动恢复，需要 lead 设计显式 reset/新会话；不能在未评审下用旧迟滞替换新 latch。 |
| `planning_rejected` / `trajectory_invalidated` 事件闭锁，需显式清除/新轨迹号 | 新栈无 EGO 轨迹/规划拒绝状态；`MissionManager` 任务失败由 `FlightRuntime` 闭锁 | 旧 EGO 在线轨迹恢复链路不在新速度主线；未来 EGO 接入时需另设计。 |
| `boot_id`/PX4 重启、`px4_failed` 等身份门 | `OutputGate` 检查 `px4RestartEpoch/frameResetEpoch/header.epoch` 变化；`VelocityController` 混合 `header.epoch ^ frameResetEpoch` 使对齐失效 | **桥接缺口**：`Ros2MavrosBridge.cpp:415-416` 两者恒 0；`navigation.frameResetEpoch=0`（`:487`）；真实 ROS 路径无法识别 PX4 重启/参考系重置；`onboard/docs/MIGRATION.md:43` 与 `src/hal/ros2/README.md:145,157,255` 已声明 P1-5 开放。 |
| `allow_setpoint=False` 仅表示本节点停发，不代表飞行器安全；PX4 `COM_OF_LOSS_T`/`COM_OBL_RC_ACT` 在仓库外 | `OutputGate.stopReason`/`latched` 同样是“本进程不再发送” | 语义边界保留；新栈未实机验证 PX4 侧反应。 |

结论：**不迁移 `px4_failsafe`**。`OutputGate` 是当前唯一发送闸门且更严格；直接叠加旧 monitor 会产生第二套超时/恢复语义与两条真源。仅在引入 EGO 轨迹/多路输入监控且 lead 明确需要迟滞恢复时，再按 `SignalId` 与状态机重新设计并评审。

### 4.2 `ControlIngress` vs 新栈会话/输出门

- `FlightSession` 7 态 + `OutputGate` 的 session/epoch/sequence/validUntil/取消屏障是**输出授权**；`ControlIngress` 的 uuid 会话、trajectory 退役、`EXECUTE/CANCEL/HOLD`、ROS/单调双时钟 TTL 是**入口契约**。
- 新栈当前没有网络轨迹命令入口（任务由 Config/Simulation/Dock 来源驱动，`MissionManager` 生成参考）；因此 `ControlIngress` 只作为 legacy/离线候选，**未接入**。
- 若未来接入外部 `/boom_birds/control/command`：最小方案是独立 ingress 线程/适配器，只把 accepted 命令转成受 `OutputGate` 约束的候选；`ControlIngress` 不得自行发送/解锁；帧约定、QoS、时钟映射需与 `FlightSession` 的 epoch 语义统一，当前未设计。

### 4.3 `Px4Target` vs 速度主线

- 新栈 `VelocityController` 输出 ENU 速度/加速度/yaw → `MavrosSetpointMapper` 用冻结 `yawOffset` 转 NED（`NED_TO_ENU * Rz(yawOffset)`）与 `enuYawToNed`；type mask 2503/2055；无姿态四元数/推力。旧 `px4Target` 是姿态路线（ZYX→NED/FRD 四元数）+ 推力/偏航率合法性；两者不是同一控制模式。
- 因此 `Px4Target.*` 不在速度主线调用；若恢复姿态控制/旧 EGO 姿态目标，需要新增姿态输出 sink、OutputGate 的对应授权与实机验证（本轮不做）。

### 4.4 `LandingEkf*` / `TelemetryBudget` 的消费者

- `LandingEkf*`：新栈无 EKF 融合/降落切换逻辑；`TagFlightTask` 只消费视觉 Tag 固定高度/末段降落（且截至本轮为离线状态机，未接运行入口）。这些模块是 TEST-ONLY 参考实现，**不得**在没有传感器/估计器证据与实机验证时启用。
- `TelemetryBudget`：无 MAVROS 请求档/UART 配置消费者；新栈 MAVROS 桥只订阅固定话题；该模块只作为部署规划/容量审查工具。

## 5. 关键发现（PX4 restart/frame epoch、odom 帧契约、external vision）

1. **PX4 restart/frame epoch**：旧 `px4_failsafe` 以 `boot_id` 变化识别重启；旧 `px4_interface_node` 处理 `restart_epoch`/`frame_reset_epoch`、本地反馈重锚与 `flight_controller_reference_changed`/`px4_local_frame_reset`（`test_velocity_guidance.py:240-308` 等）。新栈 `VehicleTelemetry.px4RestartEpoch/frameResetEpoch`、`NavigationState.frameResetEpoch` 已建模，`OutputGate.cpp:176-190` 会因 epoch 变化拒绝发送，`VelocityController.cpp:60-61,108,175` 会把 epoch 变化视为参考不连续；但 `Ros2MavrosBridge.cpp:415-416,487` 在真实 ROS 路径**恒写 0**（源码注释亦承认 P1-5 开放）。仿真/回放会携带真实 epoch（`SimulationSensorSuite.cpp:92-93,123`、`ReplayFormat.cpp:328-341`）。**影响**：真实 MAVROS 路径不会因 PX4 重启或参考系重置闭锁；仅在仿真/回放/未来桥接填充后生效。**未改 runtime**。
2. **旧 `external_vision` 契约（未迁）**：`external_vision.py:15-32` 要求 `header.frame_id == worldFrame`（默认 `global`）、`child_frame_id == bodyFrame`（默认 `body`）、`stamp` 有限且 `>0`、`0 <= now-stamp <= maxAge(0.2)`；输出副本帧改为 `odom`/`base_link`，保留原时间；pose cov=`diag(.04*6)`，twist cov=`diag(.04,.04,.04,1,1,1)`；只允许 EKF2_EV_CTRL=4（速度融合，不融合位置/高度/yaw）；`ExternalVisionStartup` 要求先 `markSent`、`estimatorReady` 且时钟回退重置。新栈**没有**出站 external vision 发布；新 `Ros2MavrosBridge` 的 odometry 回调是相反方向（`/boom_birds/vio/odom_ego` → `NavigationState`），假设 `twist.linear` 已是全局 ENU（`Ros2MavrosBridge.cpp:450-452`），不对 `frame_id/child_frame_id` 做断言，`navigation.frameResetEpoch=0`。**不得**把入站 VIO odom 当成旧 external vision 出站已迁移。
3. **旧 `mavros_ekf_reference.py`**：依赖 MAVLink ODOMETRY(331) 校验 `frame/child/kind/协方差/timesync/epoch` 与 ESTIMATOR_STATUS(230) 的 flags/accuracy，再与 `LandingEkfReference` 配对；新栈无该 MAVLink 解析/时间门/重置计数读取。未迁；仅 `LandingEkf*` 纯参考部分已迁。
4. **`px4_frames`/`LocalFrameAlignment`**：旧 `ROS local Z-up ↔ PX4 NED` 轴/偏航/原点/航向对齐与 `SetpointLimits` 未整体迁移；新 `MavrosSetpointMapper` 已覆盖速度/yaw 轴向与 `yawOffset`，`VelocityController` 冻结/检查对齐；若涉及位置 setpoint、姿态目标或 PX4 本地系原点/航向，仍需单独审计，不能默认等价。

## 6. 测试与构建证据

- 目标：`unit_LegacyFlightControlTest`（6 suites / **44 tests**）：
  - `TelemetryBudgetTest` 6（观察档位金样、companion 金样、platform/signed、px4_velocity 上行、非法输入、缺载荷/容量边界）
  - `Px4TargetTest` 4（px4Target 金样、输入/推力/yawFeed 校验、groundTarget 金样、limit 金样与 NaN/inf 传播）
  - `ControlIngressTest` 11（构造校验、会话/UUID、接受与 TTL 消耗、landing/CANCEL 退役、失效/过期边界、序号/轨迹退役、kind/landing/非有限、取消屏障、手动 cancel/close/open、时钟回退、active 过期与非有限时钟）
  - `LandingEkfReferenceTest` 8（六项门限、check/visualValid 原因、selector 锁存、证据丢失原因/粘滞/reset、seed 同步、未配对视觉/视觉过期、乱序/时效/跳变/位移边界、合成滑行至接地）
  - `LandingEkfHeightTest` 7（门限、测距→EKF、range 重锚定、垂直独立于水平、无效垂直状态、无锚点/坏配对、锚点过期/jump/乱序/越界/重置）
  - `EkfLandingProjectionTest` 8（旋转/独立原点、EKF 重置撤销/粘滞、未同步/缺失证据、特征配对校验、速度限制/非法向量/边界、延迟配对、重置计数、seed/最新样本失败恢复）
- 旧测试对照：旧 42（telemetry+EKF）+42（px4_failsafe）基线只读通过；新测试覆盖旧 EKF/telemetry 全部纯场景 + flight_core 的 px4Target/groundTarget/limit 金样 + control_protocol 入口语义。`px4_failsafe`/external_vision/mavros_ekf_reference 的 ROS 依赖测试未跑，未声称通过。
- 运行结果（见 `$BE/evidence/dev-flight2/`）：`unit_LegacyFlightControlTest` **44/44 PASS**；`unmodified targets` 回归见日志；`bb_flight` 与测试目标编译通过；`-Wall -Wextra -Wpedantic` 无告警（新模块）。
- 测试均为合成输入、纯 C++、无 ROS/飞控/真实输出；唯一非确定性是默认 UUID 会话字符串（测试仅检查格式/唯一性；可注入 factory 确定化）。

## 7. 未迁移、阻塞与后续建议

**未迁移**：

- `px4_failsafe` 完整 7 路 monitor/迟滞/事件重建；`external_vision` 出站 ODOMETRY/启动门/协方差；`mavros_ekf_reference` 线协议解析与 timesync；`px4_frames` 的 `LocalFrameAlignment`/完整 setpoint 契约；`FlightCore.track` 姿态控制律；`handoff` 不重复。
- `telemetry_budget` 的运行期消费者/MAVROS 流请求配置；`LandingEkf*` 的估计器/传感器输入桥；`ControlIngress` 的命令入口与 action router；`Px4Target` 的姿态输出 sink。

**阻塞/边界**：

- 旧 ROS 依赖测试（external_vision/mavros_ekf_reference 部分）在无 rclpy 环境不可复跑；无真实下视相机/标定/EKF/MAVLink 证据；无 SITL/实机/Gazebo 验证。
- 新栈真实 ROS 路径的 PX4 restart/frame epoch 仍恒 0（P1-5）；本轮未改 `Ros2MavrosBridge`/`FlightRuntime`/`OutputGate`，因此不能声称真实路径能闭锁重启/参考系重置。
- `OutputGate` 与旧 `px4_failsafe` 的恢复语义不同（永久 latch vs 2N 迟滞）；在明确运行/运维需求前不应引入自动恢复。

**建议**：

1. **不接入 `px4_failsafe`**：当前速度主线继续以 `OutputGate` 唯一闸门；若未来需要多路输入/规划拒绝/抖动迟滞，先设计新监控层并与 `OutputGate` 的 latch/reset 语义统一，避免双闸门。
2. **不新增 handoff 逻辑**：继续使用 `SitlHoldRelay`；若 EGO 在线接管恢复，复用 `sitlHandoffAllowed` 并补速度连续性门（旧 `handoff_max_speed_m_s`）。
3. **PX4 restore/frame epoch**：若需真实闭环，最小改动是让 `Ros2MavrosBridge` 从 MAVROS 状态/重启事件填充 `px4RestartEpoch/frameResetEpoch` 与 `NavigationState.frameResetEpoch`，并补桥接测试；这触及运行入口与总文档，需 lead 安排（本轮未做）。
4. **EKF 参考**：仅在具备真实下视视觉/测距/EKF 状态与 `mavros_ekf_reference` 等价输入桥后，作为 TEST-ONLY 对照验证；不要将其当作生产降落策略。
5. **TelemetryBudget**：作为部署/带宽规划工具保留；若真实 MAVROS 需要配置请求档，应在桥接/配置层实现并由遥测预算金样校验，不能从纯函数直接发流。
6. **ControlIngress/Px4Target**：仅在引入外部轨迹命令或姿态控制路线时再评审接入；当前速度主线和离线任务不启用。
