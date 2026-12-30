# Python → C++ 迁移映射（批次 refactor-20261229-01）

更新：2026-12-30。基线：`main` @ `7c8caf6f530adee27be643fa080ab6ce27f690de`，旧栈保留在 `companion/ros2_ws`。
本文件如实记录**已迁移 / 部分迁移 / 未迁移**，不把设计或占位当作完成。完整文件级清单见批次
`Boom_Birds-local/refactor-20261229-01/audit/python_inventory.csv`（676 行 = 675 个 `.py` + 1 个无扩展名入口，含 51 个符号链接；
物理去重 625 文件 / 103,908 LOC；按路径 113,555 LOC），统计口径见 `audit/architecture_audit.md`。

> **PARTIAL**。实现位于 `src/`，同模块声明位于 `inc/`，下表新实现以模块名记。旧 Python 入口保留。最新结果见[功能迁移矩阵](../../docs/FUNCTIONAL_MIGRATION_MATRIX.md)与[验证记录](VERIFICATION.md)。

## 1. 旧栈规模（审计基线）

| 类别 | 路径行 | 物理 LOC（按路径） | 本轮状态 |
| --- | --- | --- | --- |
| 正式运行 | 136 | 33,110 | 部分迁移（见下表） |
| 测试 | 225 | 40,112 | 未迁移；新栈以 C++ GTest 重建了速度主线相关覆盖 |
| 工具 | 76 | 15,626 | 按用户边界保留 Python（分析/标定/预览/报告/迁移对照） |
| 历史兼容 | 131 | 11,426 | 旧栈保留；新栈不依赖 |
| 仿真 | 54 | 9,174 | 自研速度仿真、回放、Gazebo 资产和 PX4 测试入口已迁。安装树启动验证限辅助起降和独立的传感器测试。 |
| 回放 | 17 | 2,875 | 新格式录制、旧格式转换、恢复决策与下视帧回放。缺旧真实录包对照。 |
| 网页 | 8 | 1,034 | 只读台站与校验，执行接口未迁。 |

旧 Python 基线测试（只读执行，见 `audit/test_baseline_audit.md` 与 `evidence/test_baseline.txt`）：`test_portable.sh` 94 passed；
TMF input 16、TMF model 40、FlightSession 49、FlightCore 3、onboard 17、frames 6、PX4 frames 纯子集 238、velocity guidance 纯子集 28、
control/MAVROS 纯子集 78、truth 相关 146、sim 纯逻辑 16 通过；裸 venv 下 30 个 rclpy 失败 + 1 个 sensor_msgs_py 缺失；
全量 `test.sh`/CTest/ROS/Gazebo 未跑。

## 2. 模块映射

### 2.1 已迁移/部分迁移（新 C++ 实现有入口、可构建、有测试或仿真/回放证据）

| 旧 Python / 组件 | 新 C++ 位置 | 迁移状态 | 说明与差异 |
| --- | --- | --- | --- |
| `flight/scripts/waypoint_flight`、`flight/onboard/*` 机载进程 | `application/`（`bb_core`/`bb_onboard`/`bb_simulation`/`bb_replay`） | PARTIAL | 新 `bb_core` 五任务运行时 + supervisor；旧 CLI/参数/网页/机库协议未迁 |
| `flight/onboard` 调度/数据分发/时间 | `runtime/{clock,databus,scheduler,logger,health_monitor}`、`common/types` | 已迁移（基础能力） | `IClock`(Real/Simulation/Replay)、`LatestValue/RingBuffer/EventQueue`、Periodic/Event/Background、异步有界 JSONL Logger、`/proc` 健康监测；TaskMetrics 含实测频率 `measuredFrequencyHz` 与 epoch 重锚（第六轮）；**未**实现通用线程池（一任务一线程，F-16 残余） |
| `flight/navigation/rmuc2027_session.py`、`flight/perception/rmuc2027_tof_input.py`（会话/守卫部分） | `flight/FlightSession`、`perception/tof/{Tmf8829Geometry,Tmf8829Processor,ForwardGuard}` | PARTIAL | 7 态会话（Waiting/Executing/Landing/WaitDisarm/Complete/FaultLatched 等）、TMF 几何/三编码/五态/前向走廊/停机距离/库位窄走廊（显式 `MissionReference.docking`）；`tmfCapturePose` 已接入 Guard/回波地图；离线可选 EGO 水平绕行 |
| `flight/control/velocity_guidance.py`、`px4_interface_node.py` 速度回路 | `flight/VelocityController`、`flight/OutputGate`、`hal/common/mavros/MavrosSetpointMapper`、`hal/ros2/Ros2MavrosBridge` | PARTIAL | PD+前馈+限幅+对齐冻结 offset、位置/速度/倾角门、唯一出口/预流/模式回读/会话/取消屏障/授权；**部分迁** PX4 速度反馈一致性门（F-04：仿真/回放 + 第八轮 ROS bridge 订阅 MAVROS `local_position/velocity_local` → ENU→NED/150 ms/非有限；`real_hardware` 缺失估计时保持；真实 MAVROS/PX4 未验证）；未迁完整 PX4 协议/解锁/模式切换/Land/失效策略 |
| `flight/control` MAVROS 桥接子集 | `hal/ros2/Ros2MavrosBridge`、`Ros2ImageBridge` | PARTIAL | MAVROS 遥测/导航/速度估计/图像输入与 setpoint 发布；速度估计来自 `local_position/velocity_local`（ENU→NED；时效/非有限即 false，不伪造）；`px4RestartEpoch`/`frameResetEpoch` 仍恒 0；setpoint 无非零加速度时 2503、非零加速度 2055；未验证真实 MAVROS/PX4 |
| 任务状态/来源/能源/比赛状态 | `mission/{MissionManager,IMissionSource,EnergyManager,MatchManager,MissionLoader}` | 已迁移（接口/状态） | Config/Simulation/Dock 来源；Takeoff/Transit/Hold/Landing/WaitDisarm/Completed；能源/比赛状态接口与加载边界（当前不参与控制）；机库协议未定义 -> Dock 明确 Unavailable；Tag 状态机在仿真与回放中可接管任务，未接机载视觉 |
| TMF 仿真模型/输入解释 | `simulation/Tmf8829SensorModel`、`perception/tof`、`hal/simulation` | PARTIAL | 仿真前向 TMF 按盒体求交（地面仅用于 plant/评价）、16/32 区、丢区/噪声/量程/延迟抖动；真实 TMF 发布端/驱动/MCU 协议不存在，未虚构 |
| 仿真逻辑/传感器模型/评价 | `SimulationWorld`、`QuadrotorPlant`、`SimulationSensorSuite`、`SimulationEvaluator` | PARTIAL | 航点、Tag 和恢复控制闭环。标记按世界固定坐标投影，回放使用保存的观测。没有全场传感器和评分。 |
| 回放逻辑 | `hal/replay/`、`application/ReplayDriver` | PARTIAL | `bb.replay.v1` 录制与回放，支持跨 epoch 重锚。旧格式转换器用合成样本验证，缺真实历史样本。 |
| 基础下视 AprilTag | `AprilTagDetector`、`TagObservation`、`TagFlightTask`、`MissionManager` | PARTIAL | `--tag-camera` 支持仿真、录制回放和检测 JSONL。未接机载进程间传输。 |
| 前向测距/OpenVINS/EGO | `EchoProjector`、`OdometryAdapter`、`EgoDetour` | PARTIAL | 前向 TMF8829、三种里程计坐标约定、离线水平绕行和中间点跟踪。未验证实测外参、CAD 或完整三维轨迹。 |
| 构建/配置/平台 | `CMakeLists.txt`、`config/platform/` | PARTIAL | x86_64 双配置，Pi 5 与 RK3576 配置共用 ARM64 sysroot 和 QEMU。无目标板验证。 |
| 旧自动测试 | `tests/`（C++ GTest） | 部分重建 | [回归结果](VERIFICATION.md)；旧 Python 用例尚未全部迁移。 |

### 2.2 尚未完成的集成

- 机载运行时未接 EGO 自动绕行、失锁扫描与恢复、Tag 观测 IPC、前视完整检测流程。
- MAVROS 只承担现有桥接。完整解锁、模式切换、Land 和失效保护协议尚未迁移。
- SIH 和 x500 默认悬停任务已通过模拟驾驶员辅助起降。SIH 等待自动上锁时丢失 Offboard。175 g 世界已检查图像、扫描线、IMU、仿真测距和未解锁遥测。OpenVINS 联测、实测传感器录包和整场评分未通过验收。
- 新旧入口的逐项对应和测试范围见[功能迁移矩阵](../../docs/FUNCTIONAL_MIGRATION_MATRIX.md)。

## 3. 关键语义差异（审查可见，不当“等价迁移”）

1. **TMF 无效/未知**：新 Guard 在有效覆盖不足（`minimum_valid_zone_ratio`，默认 0.25）时返回 `InvalidData`；走廊/近场无效/未知分区
   射线命中走廊时亦阻塞（`invalid_zone_in_corridor`）。旧 `_depth` 只投影 >0 回波，未检查覆盖。Processor 仍按旧规则：未确认的零 = Invalid。
   **后果与修正（G-01）**：初版仿真 `noReturnConfirmed = !anyHit && !anyDropout` 使有命中帧的未命中 0 区全部 Invalid，obstacle 场景
   因 coverage 不足 fail-closed。2026-12-29 修正为 `noReturnConfirmed = !anyDropout`：无丢区时未命中 0 区为“确认无回波”，混合命中帧
   coverage 完整（obstacle 场景 exit 0/Clear，593 指令）；有丢区时仍保守 Invalid。旧 16UC1 无逐区确认，`tmf8829_v1` 支持 mask 和显式无回波，缺真实发布端。
   `obstacle.yaml` 验证目标段外的混合回波；`blocked_waypoint.yaml` 配合 `waypoint.yaml` 验证受阻后停止、重试和锁定。
   另：Guard 覆盖门增加 0.05 m 步长走廊未知扫描（G-02）与 zoneStates/计数一致性校验（G-06）；`minimum_valid_zone_ratio=0.25` 无实测分布依据。
2. **TMF 时间域**：新栈拒绝同 epoch 内重复/回退 sampleTime（`rejectedOutOfOrderTmf`）和旧 epoch 帧（`rejectedEpochInputs`）；
   时钟跳变后总线旧 epoch 帧按 Stale 处理。采样位姿只在同一定位代次、间隔不超过 100 ms 的导航样本间插值（F-15）。
3. **配置不变量**：新栈在 ConfigLoader 启动期校验 kp>0、alignment_samples>=2、timing/output min_prestream 一致、telemetry/navigation timeout<=gate age；telemetry_stall_ms 接入 FlightSession；`shutdown_timeout_ms` 用于进程退出宽限，`startup_timeout_ms` 仅用于 SIH/SITL 等待输出订阅者。
4. **速度一致性门**：旧 `_velocityReady` 用 PX4 实际 NED 速度与 VIO 预测速度比较（`max_feedback_velocity_error`）；新栈在仿真/回放与真实 ROS 桥（`local_position/velocity_local`，MAVROS 2.15.1 数值为 local ENU → NED `(E.y,E.x,-E.z)`，`mavrosVelocityTimeout` 默认 150 ms，非有限/过期 → `estimateValid=false`）落地 `VehicleTelemetry.px4VelocityNedMps` + runtime 比较（>0.3 m/s 暂停新指令，计数 `velocityFeedbackMismatches`，不闭锁）；`real_hardware` 下缺失有效估计时短时保持（计数 `velocityFeedbackUnavailable`，不闭锁），连续缺失达到 `velocity_feedback_timeout_ms`（默认 3000 ms）则 fail-closed 闭锁（R5-01）；**真实 MAVROS/PX4 端到端未验证**（F-04 PARTIAL，需上机确认 QoS/时间戳/频率/坐标约定与实机响应）；旧 `_velocityReady` 中的估计器健康/外部视觉证据门（`localEstimatorReady`/`hoverEstimatorReady`/`externalVisionReady`）未迁移；第三轮审查 R3-01/R3-02 已修（长时 hold 恢复不闭锁、非有限向量 fail-closed）。
5. **控制失败处理**：新 `FlightRuntime` 对速度控制器任何非 latch 失败不再静默；全部失败（位置误差/速度/倾角/非有限/时钟/输出断档
   `velocity_output_gap_or_reset`）计数 `invalidVelocityCommands` 并 fail-closed 闭锁（G-04 取消了断档豁免）。旧实现仅对部分门限逐周期不 ready。
6. **库位窄走廊**：新实现由 `MissionManager` 在 Landing/WaitDisarm 且目标≈home 时置 `MissionReference.docking`，Guard 需
   `docking && targetLength<dockingRadius`；普通近距航点不收窄（与旧 `target≈home && |nav.pos-home|<1.35` 一致）。
7. **真实输出保护**：`real_hardware` 下 ConfigLoader 强制 `require_prestream=true`、`require_offboard_readback=true`、
   `output.min_prestream_ms>=2000`、`stop_on_invalid_tmf`/`stop_on_stale_tmf=true`、`guard.enabled=true`、
   `minimum_valid_zone_ratio>=0.25`、六项安全窗口 <=1000 ms、运动/位置/倾角上限（G-03/G-09）；旧栈靠硬编码。无实测标定时
   real_hardware 仍被 ConfigLoader 拒绝（provenance 需 measured），真实输出默认关闭。

8. **调度器实测频率与 epoch 重锚（F-16）**：`TaskMetrics.measuredFrequencyHz` 按当前连续运行段窗口计算（`start()` 或 clock epoch 变化后重置，避免停机间隙/跨 epoch 稀释），`firstExecutionTime` 为生命周期首执行；poll/worker/start/add 统一“epoch→now→复核 epoch”采样，epoch 变化重锚定 `now+period` 且不计 miss（含读取竞态重试）；**仍一任务一线程**，线程模式未做注入/压测。
9. **Guard 制动一致性（F-17）**：`braking_deceleration_mps2` 默认 0.3 与控制器 `max_acceleration_mps2=0.3` 一致，且 ConfigLoader 启动期强制 `guard.braking <= velocity.max_acceleration`（报错键 `algorithm.guard.braking_deceleration_mps2`）；旧栈 Guard 假设 3.6 m/s² 的问题在当前配置下不再存在；真实物理制动减速度/制动距离未实测。

10. **输出取消/预流残余（F-13/F-07）**：cancel 的线性化点为 mutex_ 内 stopped_ 检查 + sendInFlight_ 提交；cancel 返回后不再产生新的发送提交，但已提交（可能尚未进入 sink）的发送仍会执行一次且不可撤回（cancel 不等待在途发送，避免慢 sink 阻塞控制线程，保持 P0-4）；sendInFlight() 仅用于观测。session active 时丢弃 pending Prestream（计入独立 prestreamDiscardedCount()）；若此前从未成功发送过预流，首个 Flight 仍以 prestream_missing fail-closed（测试覆盖）。

## 4. 继续迁移

待接入项与验证顺序见[迁移矩阵](../../docs/FUNCTIONAL_MIGRATION_MATRIX.md#5-下一步)。硬件验证和部署状态见 [STATUS](../../docs/STATUS.md)。

## 5. 纠偏后新增迁移（2026-12-29）

纠偏指令停止重复审查/全量矩阵，转向功能迁移。以下为 §2 之后新增/更新的内容（完整状态与测试见 [功能迁移矩阵](../../docs/FUNCTIONAL_MIGRATION_MATRIX.md)）：

| 旧实现 | 新实现 | 实际入口 | 状态与说明 |
| --- | --- | --- | --- |
| `flight/mission/{waypoint_file,plan,route,return_path,guidance,leg}.py` 可移植子集、`navigation/rmuc2027_path_timing.py` | `navigation/trajectory/{RoutePlan,PathTiming,Guidance}.*` | `--mission legacy.json`（旧 27UC `mission.json`/`boom-birds.route.v1`）→ `MissionLoader` → `MissionManager` 委托 `TrajectoryReferencePlayer` | **IMPLEMENTED/VERIFIED**：轨迹工具与旧金样；短路线仿真端到端（exit 0/COMPLETE）；CAD 净空/observe/attack/flat/布障/EGO 在线轨迹未迁。注意：旧 plan x/y 是**场地绝对 ENU**（非 home 相对），h 相对 HOME[2]（lead 已修 A1 迁移缺陷并锁定测试）。 |
| `navigation/rmuc2027_echo_map.py`、`track.py` 纯部分、`tof_input.py` 投影/编码、`active_scan.py` | `navigation/mapping/{EchoMap,ObstacleMap,MappingTypes,TofEchoProjection,ActiveScan,PoseContinuity}` | 模块 API（TMF→EchoProjector→EchoObservation→ObstacleMap） | **IMPLEMENTED**：26 项 L1（旧金样 5000 组随机对照）；`FlightRuntime` 已接入 TMF→EchoProjector→ObstacleMap（`algorithm.avoidance.enabled`）；`crossSection`/`energySweep`/图像边缘与全局检索不迁，静态表面为空。 |
| `navigation/rmuc2027_{avoid,recovery,shock}.py` 离线部分 | `navigation/planning/{ObstaclePolicy,DetourRetry,AvoidanceSupervisor,ShockDetector,RecoverySupervisor}` | `--ego-library`、`--recovery-file` | 二维绕行已接入，恢复默认观察，显式 `--apply-recovery` 可在仿真和回放中返航、降落 |
| `flight/onboard/rmuc2027_ros.py` TMF 输入、旧 `rmuc2027_tmf8829.py` | `inc/perception/tof/TmfInputContract.hpp`、`hal/ros2/TmfRosInputBridge.*`、`Ros2MavrosBridge` TMF 订阅；OnboardDriver 接线 `tmfTopic`/`tmfConfig` | `bb_core`/`bb_onboard` ROS 模式（`/boom_birds/tmf_slant_mm`、`/boom_birds/tmf_raw`） | **IMPLEMENTED（软件）**：旧 16UC1 兼容 + `tmf8829_v1` 逐区掩码/无回波/三编码/量程/序号契约；真实驱动/发布端/实测帧 **BLOCKED**。 |
| `sensing/{camera_geometry,camera_timestamp,timebase,pose_adapter}.py`、`control/mavros_clock.py` | `perception/camera/{CameraCalibration,CameraGeometry,CameraTimestamp,CameraFrame,PoseDepthPairer}` | `bb_vision` 加载标定并传递 frame ID，未接完整 OpenVINS 链路 | **IMPLEMENTED**：23 项；无实测标定；V4L2/录制/外参/IMU 批次未迁。 |
| `flight/perception/{rmuc2027_plates,rmuc2027_radar,rmuc2027_radar_board,rmuc2027_edge_fit}.py`、`evaluation/panel_view.py` | `perception/front/*`（板阵几何、PnP、雷达板/七点检测、位姿残差、外观描述子） | 模块 API（`VisionApplication` 无前视姿态/标定上下文，未接检测流程） | **IMPLEMENTED（离线部分）**：10 项 L1 + 旧 venv 基线 87；真实标定/测绘/模型/A12 资产与完整 `panel_view`、`ArmorTracker` 未迁。 |
| `src/boom_birds_bringup/boom_birds_bringup/{tag_flight_task,tag_landing_fix}.py` 纯状态机 | `mission/tasks/{TagFlightTask,TagTaskMath}.*` | `bb_vision --replay-down`、`bb_core --mode replay`、`bb_simulation` | 合成下视图像、配对、闭环和任务回放，未接机载控制 |
| 旧 `frames.jsonl`/images npz 回放、`ReplayClock` | `hal/replay/{OldReplayConverter,ReplayEpochTimeline,ReplayFormat}`、`src/application/bb_replay_convert_main.cpp`、`ReplayDriver`/`ReplayClock` | `bb_replay_convert`；`bb_replay --replay-file` | **PARTIAL**：转换器/CLI/epoch>1 已实现并 L1/L2 合成验证；仓内无真实旧格式录制；旧流缺 NavigationState（回放只交付遥测/TMF，无法闭环）；真值丢弃。 |
| `flight/config/runtime.py`、`flight_tasks/*.yaml`、旧 launch | `config/missions/tag_*.yaml`、`MissionTaskPack`、`--mission`、`onboard/launch/onboard_ros.launch.py` | `bb_simulation`/`bb_core`/`bb_core_sim` `--mission`；ROS launch（未实跑） | **IMPLEMENTED**：任务 YAML 映射/L1+入口；Tag 闭环限仿真与回放；旧 runtime 路径/空域预算未迁。 |
| `flight/rmuc2027_station/*.py`（8 文件 1,034 LOC） | `web/{Json,PlanCore,Records,Http,StationRouter,bb_station_main}` | `bb_station`（只读记录/计划校验/路线包/静态资源/HTTP 安全） | **PARTIAL**：22 项 + 旧对照 96/96 + 真实旧批次 L2；地形净空/绕行/复飞/回空/空地执行 **BLOCKED**（显式 501 / `clearance_checked:false`）。 |
| 旧 `sih_guard/sitl_hold_relay/mavlink_clock/sih_params`、旧 SITL/SIH launch | `hal/sitl/*`、`hal/ros2/TestOnlyMavrosSink.*`、`OnboardDriver`/`OutputGate`/`ConfigLoader` 环境策略与 test-only 授权、`launch/px4_{sitl,sih}*` | `bb_onboard --environment sih` 或 `sitl` | 安装版 launch 辅助起降通过，见验证记录 |
| `flight/simulation/gazebo*`、`tools/gazebo` | `simulation/gazebo/*`、`launch/gazebo_*` | `gazebo_sitl_mission.launch.py` | PARTIAL，`bb_gazebo_tmf` 可转换前向深度图。未迁动态世界生成、光流与噪声注入。 |
| `flight/config/{airframes,sensors,environments}`、`hardware_profile.py`、`compute_profile.py` | `hal/raspberry_pi/PlatformProfile.*`、`config/platform/*` | 平台 profile 与交叉工具链 | Pi 5 与 RK3576 无 ROS 2 和视觉的 AArch64 构建，未上板 |
| 旧自动测试/行为对照 | `src/tests/unit/MigrationParityTest.cpp`、`fixtures/parity/`、`tools/migration_parity/`、旧 pytest 子集 | `ctest` / 工具脚本 | **PARTIAL**：15 passed、0 skipped；旧 pytest 关键子集通过；旧 225 文件未全量迁移。 |
| 旧 `flight/evaluation/*.py` | [simulation/evaluation](../src/simulation/evaluation/README.md) | `bb_simulation`、`bb_track_score` | PARTIAL，导航误差与覆盖率进摘要，旧 flat 轨迹支持位置对照，缺 CAD、ULog 和整场评分。 |
| 完整 PX4 协议/解锁/模式切换/Land/失效 | 当前由外部 MAVROS/PX4 负责；新栈仅 setpoint 出口 + 会话/授权/失效门 | `bb_core` ROS 路径 | **NOT_STARTED**（直接 MAVLink 后端/旧姿态主线未迁；SITL/SIH 已验证 test-only 速度输出，操作员动作由测试工具负责）。 |

其他：F-06 在进程监督层有界（配置 `shutdown_timeout_ms` 宽限 + SIGKILL 升级，`integration_SupervisorShutdownTest` 7 项 + 入口 11 项）；进程内 `FlightRuntime::stop()` 若 sink 永不返回仍无界（残余，如实保留）；`startup_timeout_ms` 仅用于 SIH/SITL 等待输出订阅者。
