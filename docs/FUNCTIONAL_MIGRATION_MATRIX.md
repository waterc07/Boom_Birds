# 功能迁移矩阵（批次 refactor-20261229-01）

更新于 2026-12-30。新实现中的模块路径相对 `onboard/src/` 与 `onboard/inc/`，配置、数据和启动脚本相对 `onboard/`。
旧实现基线：`companion/ros2_ws/flight/`（正式运行 136 文件 / 33,110 LOC）、旧仿真 54 文件 / 9,174 LOC、旧测试 225 文件 / 40,112 LOC。
状态定义：`NOT_STARTED` 未开始；`IN_PROGRESS` 正在实现/验证；`IMPLEMENTED` 代码/API/入口钩子与 L1/L2 测试完成但未全部运行集成验证；`VERIFIED` 实际入口端到端或独立验证通过；`BLOCKED` 缺外部条件（写明缺什么/已完成什么/可继续什么）。

## 1. 迁移矩阵

| 功能 | 旧实现 | 新实现 | 实际入口 | 测试 | 状态 |
| --- | --- | --- | --- | --- | --- |
| 速度控制主线（PD+前馈+限幅+对齐冻结） | `flight/control/velocity_guidance.py`、`px4_interface_node.py` | `onboard/{src,inc}/flight/VelocityController.*` | `bb_core` / `bb_onboard` FlightRuntime 控制线程 | `unit_VelocityControllerTest`、`integration_FlightRuntimeBehaviorTest` | VERIFIED（真实 MAVROS/PX4 端到端 F-04 仍 PARTIAL） |
| 唯一速度出口/授权/预流/取消屏障 | `flight/onboard/rmuc2027_output.py`、`control_protocol.py` | `onboard/{src,inc}/flight/OutputGate.*`、`runtime/FlightRuntime/*` | `bb_core`、`bb_replay`、`bb_simulation` | `OutputGateTest`、`integration_FlightRuntimeBehaviorTest` | VERIFIED |
| 飞行会话七态/遥测停顿/任务态 | `flight/navigation/rmuc2027_session.py`、`rmuc2027_onboard.py` | `flight/FlightSession.*`、`mission/MissionManager.*` | `bb_core` | `unit_FlightSessionTest`、`integration_FlightRuntimeBehaviorTest` | IMPLEMENTED（采样位姿见 TMF 项） |
| TMF8829 解码、采样位姿、前向守卫 | `flight/perception/rmuc2027_{tmf8829,tof_input}.py` | `perception/tof/{Tmf8829Processor,TmfCapturePose,ForwardGuard}` | `FlightRuntime` | `TmfCapturePoseTest`、`ForwardGuardTest`、`NavigationRuntimeTest` | VERIFIED（软件，含晚到导航、无外推、跨代拒绝与重复入图检查） |
| TMF8829 真实数据契约（逐区有效/无回波/ROS 输入） | `flight/onboard/rmuc2027_ros.py`（旧 16UC1 slant_mm）、真实 TMF 发布端 | `inc/perception/tof/TmfInputContract.hpp`、`hal/ros2/TmfRosInputBridge.*`、`Ros2MavrosBridge` TMF 订阅（`16UC1` 兼容 + `tmf8829_v1` 增强契约） | `bb_core`/`bb_onboard` ROS 模式（`/boom_birds/tmf_slant_mm`、`/boom_birds/tmf_raw`） | `unit_TmfContractTest`（11）、`unit_TmfTest`（14）、ROS bridge smoke + 临时 raw 环回（不在库） | IMPLEMENTED（软件契约/桥接；**真实驱动/MCU 协议/实测帧 BLOCKED**） |
| 相机标定/几何/时间戳 | `sensing/{camera_geometry,camera_timestamp,timebase,pose_adapter}.py` | `onboard/src/perception/camera/` | `bb_vision` 标定加载和图像 frame ID | `CameraTest`、`VisionCameraWiringTest` | IMPLEMENTED（合成图像环回，真实标定与完整 OpenVINS 输入链未验证） |
| 里程计输入 | `pose_adapter.py`、`rmuc2027_ros.py` | `OdometryAdapter`、`Ros2MavrosBridge` | `sensor.odometry` | 坐标旋转、杆臂速度、话题与帧名校验、ROS 2 本机回环 | PARTIAL，原始 OpenVINS IMU 转换仅软件验证 |
| 下视 AprilTag 检测与时间戳映射 | `rmuc2027_downward.py` | `AprilTagDetector`、`TagObservation` | `bb_vision --replay-down` | 480 张合成 PNG 通过 | PARTIAL，未验实拍图像 |
| 前视装甲板/雷达七点/panel_view 检测与板面几何 | `flight/perception/{rmuc2027_plates,rmuc2027_radar,rmuc2027_radar_board,rmuc2027_edge_fit}.py`、`evaluation/panel_view.py` | `perception/front/*`（FrontGeometry/ArmorGeometry/BoardPnp/RadarBoardGeometry/RadarDetector/RadarPose/PanelAppearance） | 模块 API（`VisionApplication` 缺前视姿态/标定/队伍/板位上下文，未接检测流程） | `unit_FrontVisionTest`（10；旧 venv 基线 87） | IMPLEMENTED（离线几何/检测/描述子；真实标定/测绘/模型/A12 资产/`ArmorTracker`/完整 panel_view **BLOCKED**） |
| PnP/YOLO/RKNN 推理 | `flight/perception/rmuc2027_seed_vio.py`、旧模型链路 | 仅接口 `IInferenceEngine` | — | — | NOT_STARTED（缺模型/标定/硬件） |
| 自研确定性仿真 | `flight/simulation` | `SimulationWorld`、`QuadrotorPlant`、`SimulationSensorSuite`、`SimulationEvaluator` | `bb_simulation` | `integration_NavigationReplay`、`integration_ApplicationSmokeTest` | VERIFIED，限航点、仿真下视任务和注入恢复 |
| PX4 SITL / SIH 接入与启动入口 | `flight/simulation`、旧 launch | `hal/sitl`、`OnboardDriver`、`TestOnlyMavrosSink` | 安装树 `px4_sih.launch.py` 和 `px4_sitl.launch.py` | `tools/verify_px4_loopback.py` | PARTIAL，默认悬停和接地测试任务辅助起降通过，SIH 等待自动上锁时丢失 Offboard |
| Gazebo 场景/传感器/评价 | 旧机体世界与传感器桥 | `simulation/gazebo`、`launch/gazebo_*` | `gazebo_sitl_mission.launch.py` | `unit_GazeboTest`、`unit_GazeboTmfTest`、`tools/verify_gazebo_sensors.py` | PARTIAL，175 g 平地世界已有传感器和 PX4 未解锁回读，仿真 TMF 已进桥，OpenVINS 联测未通过 |
| 回放 `bb.replay.v1`（仿真录制/回放） | `flight/onboard/rmuc2027_onboard.py` 回放分支 | `onboard/{src,inc}/hal/replay/ReplayFormat.*`、`application/ReplayDriver.*` | `bb_replay`、`bb_simulation --record` | `unit_ReplayFormatTest`（6）、`integration_DefaultReplayEntryTest`、`integration_ApplicationSmokeTest` | VERIFIED（epoch=1 及新 epoch 支持） |
| 旧回放格式/历史数据兼容与 epoch>1 | 旧 `frames.jsonl`/images npz 回放；`ReplayClock` | `hal/replay/{OldReplayConverter,ReplayEpochTimeline,ReplayFormat}`、`src/application/bb_replay_convert_main.cpp`、`ReplayDriver`/`ReplayClock` epoch 重锚 | `bb_replay_convert` CLI；`bb_replay --replay-file` | `unit_ReplayCompatTest`（19）、`unit_ReplayFormatTest`、`integration_DefaultReplayEntryTest`；L2 合成样本转换+回放 | PARTIAL（转换器/CLI/epoch>1 已 IMPLEMENTED/VERIFIED(synthetic)；**仓内无真实旧格式录制**；旧流缺 NavigationState，回放只交付遥测/TMF、无法闭环） |
| 任务配置/任务包/启动入口 | `flight/config/runtime.py`、`flight_tasks/*.yaml`、`rmuc2027_onboard.py`、旧 launch | `config/missions/tag_*.yaml`、`MissionTaskPack`、`MissionLoader`、`--mission`（YAML 或旧 JSON 路线）、`onboard_ros.launch.py`、`--environment sitl/sih`、`--sih-pid*` | `bb_simulation`/`bb_core`/`bb_core_sim`；`bb_onboard`；PX4 测试 launch | `unit_MissionTaskConfigTest`（10）、`integration_MissionEntryTest`（4）、`unit_CommandLineTest`/`unit_ConfigLoaderTest`、`unit_SitlEntryTest`（14） | IMPLEMENTED（任务包/路线/环境入口 L1+入口；Tag 降落执行限仿真与回放；旧 runtime 资产路径/空域预算未迁） |
| 网页服务核心（任务监控/记录/计划） | `flight/rmuc2027_station/*.py`（8 文件 1,034 LOC） | `onboard/web/{Json,PlanCore,Records,Http,StationRouter,bb_station_main}` | `bb_station`（127.0.0.1；`--batch/--web-root/--port`） | `unit_StationTest`（22）+ 旧 Python 对照 96/96 + 真实旧批次 L2（156 航次、资源/记录/校验/501） | PARTIAL（只读核心/记录/计划结构校验/静态资源安全 VERIFIED；**地形净空/绕行/测距提示、复飞/回空/空地执行 BLOCKED**；显式 501/clearance_checked:false） |
| 任务计划/航点路线（27UC mission.json / route.v1 解析与 RoutePlan） | `flight/mission/{rmuc2027_waypoint_file,plan,waypoints,route,return_path}.py` | `navigation/trajectory/RoutePlan.*`、`src/mission/MissionLoader.cpp`（JSON 分派） | `--mission legacy_mission.json` / `config mission_file` | `unit_NavTrajectoryTest`（26）、`unit_RouteMissionDispatchTest`（5）、`unit_MigrationParityTest`（15，含绝对坐标） | VERIFIED（27UC waypoint/route 子集；CAD 净空/observe/attack/flat/布障未迁） |
| 制导/航段执行（航点/逆序返航/进近/降落/docking/guard/session） | `flight/navigation/rmuc2027_waypoints.py`、`guidance.py`、`leg.py` 的航点/返航可移植子集 | `navigation/trajectory/Guidance.*`（`TrajectoryReferencePlayer`、`makePathMissionReference`）+ `MissionManager` 路线委托 + 0.55 m lookahead | `bb_simulation`/`bb_core`/`bb_core_sim` 路线任务（旧 JSON）；`MissionManager` | `unit_RouteMissionDispatchTest`、`integration_RouteMissionEntryTest`（实际仿真 exit 0/COMPLETE）、`unit_MigrationParityTest` | VERIFIED（短路线仿真端到端；EGO 在线轨迹/VIO 失锁重锁/扫描/攻击/移动布障/CAD 净空未迁 → 完整导航仍 PARTIAL） |
| 轨迹采样/限速/转向重定时/降落降速/中段巡航/侧向与阴影补点 | `flight/navigation/rmuc2027_path_timing.py`、`avoid.py` 限速 | `navigation/trajectory/PathTiming.*` | 模块 API（水平 A* 中间点已接 FlightRuntime，Avoidance 的 modeLimit/allowedSpeed 已在运行时用于限速） | `unit_NavTrajectoryTest`（含旧 Python 金样） | IMPLEMENTED（L1+旧金样；完整三维轨迹待接入，水平绕行见下方；避障 allowedSpeed 已用于运行时限速） |
| 回波栅格/动态障碍聚类跟踪/回波投影 | `flight/navigation/rmuc2027_echo_map.py`、`rmuc2027_track.py` 纯部分、`perception/rmuc2027_tof_input.py` 投影/编码、`rmuc2027_active_scan.py` | `navigation/mapping/{EchoMap,ObstacleMap,MappingTypes,TofEchoProjection,ActiveScan,PoseContinuity}`；`FlightRuntime` 在 `algorithm.avoidance.enabled` 时每新 TMF 帧执行 TMF 轴向深度→EchoProjector→EchoObservation→ObstacleMap | 运行时：`FlightRuntime` 控制线程（`simulation.yaml` 和 `replay.yaml` 开启；`onboard.yaml` 默认关闭）；模块 API | `unit_NavMappingTest`（26，旧金样 5000 组随机对照）、`integration_NavigationRuntimeTest`（5） | IMPLEMENTED（L1+旧金样；TMF→回波图运行时入口已接通；**CAD 静态表面/灯靶扫掠未迁，空静态表面**） |
| 失锁重定位/主动扫描/全局检索 | `flight/navigation/{rmuc2027_active_scan,relock,global,global_index,cold_flight,fusion,localize}.py` | 仅 `ActiveScan`/`PoseContinuity` 纯位姿部分 | — | `unit_NavMappingTest` 子集 | BLOCKED（缺前视图像/EdgeMap/全局检索资产与实测标定；可继续：纯位姿/状态机接口；已完成：ActiveScan 配对/difference、位姿连续性） |
| 局部避障/绕行/重试/失锁恢复 | `flight/navigation/rmuc2027_avoid.py`、`rmuc2027_recovery.py` | `EchoProjector`、`AvoidanceSupervisor`、`EgoDetour`、`FlightRuntime` | 仿真与回放 `--ego-library` | `integration_NavigationReplay`、`unit_OfflineNavigationTest` | VERIFIED，限水平绕行、逐点跟踪及受阻闭锁。无三维轨迹或 CAD 净空 |
| 冲击检测/异常恢复 | `rmuc2027_shock.py`、`recovery.py` | `ShockDetector`、`RecoverySupervisor`、`MissionManager` | `--recovery-file` 默认观察，`--apply-recovery` 启用恢复控制 | 5 组观察，失锁和冲击闭环各 1 组 | PARTIAL，仿真与回放可返航、降落。重定位就绪由样本给出 |
| Tag 飞行任务状态机 | `tag_flight_task.py`、`tag_landing_fix.py` | `TagFlightTask`、`MissionManager`、`FlightRuntime` | `bb_core --mode replay`、`bb_simulation`、`bb_replay`，显式 `--tag-camera` | `integration_TagReplay`、`integration_NavigationReplay` | VERIFIED，三项合成任务和录制回放，未接机载视觉 |
| 平台配置 | `flight/config`、`hardware_profile.py`、`compute_profile.py` | `PlatformProfile`、`VehicleConfig.hpp`、`platformFingerprint` | CMake 机号试编译与运行日志 | `unit_PlatformProfileTest`、`unit_PlatformTest` 和非法机号配置 | PARTIAL，接入平台与机体，算力和硬件探针未用于自动准入 |
| RPi5 / RK3576 | 旧部署脚本 | [交叉构建](../onboard/config/platform/README.md) | Clang 18、LLD、同一 SDK Ubuntu sysroot | 两套 AArch64 配置的 QEMU Tag 仿真、录制回放、冲击恢复 | PARTIAL，未验证 Pi 自有 sysroot、ARM 视觉、ROS 2 与实板 |
| 旧自动测试迁移/行为对照 | 旧 225 文件 40,112 LOC（本次只读跑关键子集） | C++ GTest 48+ 目标（Debug 无 ROS；原 29 项 + 新增 nav/tmf/camera/sitl/gazebo/platform/parity/route/station/tag 等） | `ctest` | `unit_MigrationParityTest`（15 passed、0 skipped）、旧 pytest：TMF 62、FlightSession+Flat 52、航点/路线 86、dynamic 45、frames 6、velocity 纯子集 28 | PARTIAL（关键行为金样对照；旧测试未全量迁移） |
| F-06 有界关停 / F-12 shutdown 超时消费者 | `ProcessSupervisor` 硬编码 5 s；`shutdown_timeout_ms` 无消费者 | `application/ProcessSupervisor.*`（配置宽限+SIGKILL）、`bb_*_main.cpp` 接线 | `bb_onboard`/`bb_simulation`/`bb_replay` supervisor | `integration_SupervisorShutdownTest`（7）+ 入口端到端 11 项 + `integration_ApplicationSmokeTest` | VERIFIED（进程层有界；**进程内 `FlightRuntime::stop()` 若 sink 永不返回仍无界**，仅 supervisor SIGKILL；`startup_timeout_ms` 仅供 SIH/SITL 等待输出订阅） |
| 已知 P0/P1 与集成正确性项 | 见交付文档 §7 | F-06 已处理；G-01 TMF 契约/桥接软件完成；其余见文档 | — | — | IN_PROGRESS（真实 TMF/真实 MAVROS-PX4/RPi5/RK3576 实板 BLOCKED；P1-5 PX4 epoch、P1-6 odom 实测、P1-2 observe 策略未修） |
| 旧评估与比赛评分 | `flight/evaluation/*.py` | [simulation/evaluation](../onboard/src/simulation/evaluation/README.md) | `bb_simulation`、`bb_track_score` | 14 份历史位置记录，独立对照 3620 帧 | IN_PROGRESS，真值仅评分，缺 CAD、ULog、整场评估 |
| 完整 PX4 协议/解锁/模式切换/Land/失效保护 | `px4_failsafe.py`、`px4_interface_node.py`、`px4_backend.py`、`handover.py` | 当前由外部 MAVROS/PX4 负责；新栈仅 setpoint 出口 + 会话/授权/失效门 | `bb_core` ROS 路径 | `OutputGateTest`、`Ros2MavrosBridge` smoke | NOT_STARTED（速度主线只迁出口；直接 MAVLink 后端与旧姿态主线未迁；SITL/SIH 仅辅助起降） |

## 2. 原批次工作组与写入范围

| 组 | Agent | 负责功能 | 写入范围 | 状态 |
| --- | --- | --- | --- | --- |
| A1 | `impl-mission` | 任务规划/航点/路线/轨迹重定时/制导 | `navigation/trajectory/`、`NavTrajectoryTest.cpp` | 完成（lead 已接入 MissionManager/MissionLoader 并修正绝对坐标约定） |
| A2 | `nav-mapping` | 回波栅格/动态障碍跟踪/扫描选对 | `navigation/mapping/`、`NavMappingTest.cpp` | 完成 |
| A3 | `impl-flight` | 避障/恢复/冲击检测 | `navigation/planning/`、`NavPlanningTest.cpp` | 完成 |
| B1 | `impl-tmf` | TMF 真实数据契约/ROS 输入 | `perception/tof/`、`hal/ros2/` TMF 文件、`TmfContractTest.cpp` | 完成 |
| B2 | `impl-vision` | 相机标定/几何/时间戳/图像接口 | `perception/camera/`、`CameraTest.cpp` | 完成 |
| B3 | `audit-perception` | 前视装甲板/雷达七点/panel_view | `perception/front/`、`FrontVisionTest.cpp` | 完成（离线部分） |
| C1 | `impl-ros2` | SITL/SIH 环境策略/启动 + 接入 OnboardDriver/OutputGate | `hal/sitl/`、`launch/px4_*`、`application/OnboardDriver`、`ConfigLoader`/`OutputGate` 最小授权 | 完成（软件/入口；实跑未验证） |
| C2 | `sim-gazebo` | Gazebo 场景/传感器/评价/启动 | `simulation/gazebo/`、`config/scenarios/gazebo_*`、`launch/gazebo_*`、`GazeboTest.cpp` | 完成（实跑 BLOCKED） |
| D | `impl-simulation` | 旧回放兼容/转换器/epoch>1 | `hal/replay/`、`application/Replay*`、`bb_replay_convert_main.cpp`、`ReplayCompatTest.cpp` | 完成 |
| E1 | `impl-application` | 任务配置/任务包/启动入口 | `config/missions/`、`MissionLoader`/`MissionTypes`/`ConfigLoader`、`CommandLine`、`onboard_ros.launch.py` | 完成 |
| E2 | `web-core` | 网页服务核心 | `onboard/web/`、`StationTest.cpp` | 完成（地形/执行 BLOCKED） |
| F | `impl-platform` | 平台适配/交叉构建/安装 | `hal/raspberry_pi/`、`config/platform/`、`PlatformProfileTest.cpp` | 完成（交叉 BLOCKED） |
| G | `audit-tests` | 新旧行为对照 | `MigrationParityTest.cpp`、`fixtures/parity/`、`tools/migration_parity/` | 完成（15 passed） |
| H | `impl-clock-databus` | F-06/F-12 有界关停 | `ProcessSupervisor.*`、`bb_*_main.cpp`、`SupervisorShutdownTest.cpp` | 完成 |
| Tag | `audit-flight` | Tag 飞行任务状态机 | `mission/tasks/`、`TagFlightTaskTest.cpp` | 完成（离线状态机） |
| 索引 | `audit-build` | CodeGraph 唯一同步管理员 | 只读 + 索引 sync | 完成（1,559 文件 / 27,627 节点 / 80,739 边 / Pending 0） |
| 集成 | lead | 路线任务入口（MissionLoader/MissionManager/CMake）、导航运行时接入（TMF→EchoProjector→ObstacleMap→AvoidanceSupervisor、`algorithm.avoidance.enabled`）、矩阵、文档、最终验证 | `MissionManager.*`、`MissionLoader.*`、`MissionTypes.hpp`、`FlightRuntime.*`、`StateSnapshot.hpp`、`AlgorithmConfig.hpp`、`ConfigLoader.cpp`、`CMakeLists.txt`、`src/navigation/README.md`、`config/missions/legacy_route…` 等 | 进行中（本轮完成导航最小运行时接入） |

## 3. BLOCKED 说明（当前）

| 项 | 缺少什么 | 已完成什么 | 可继续什么 | 不依赖阻塞的工作 |
| --- | --- | --- | --- | --- |
| 真实 TMF8829 逐区有效/无回波 | 真实驱动/MCU 协议/实测帧 | 解码/几何/五态/Guard 仿真语义；`tmf8829_v1` 原子契约、旧 16UC1 兼容、逐源 gate、ROS 桥接（L1+smoke） | 真实驱动就绪后实现发布端/标定/逐区语义核对；把临时 raw 环回固化为测试 | 导航/回放/仿真/网页等软件迁移 |
| 真实 MAVROS/PX4 台架（F-04） | PX4/MAVROS 实链路与台架 | 软件路径、仿真/回放、ROS 桥订阅 `velocity_local`、阈值闭锁、SITL/SIH 策略/launch | 实机/台架标定阈值、QoS/时间戳/坐标核对 | 其余软件迁移 |
| RPi5/RK3576 交叉构建与实板 | Pi 目标环境和 ARM ROS 2、OpenCV、EGO 库，板上验证 | 两套 ARM64 配置与 QEMU 用户态回归 | 用目标依赖重建并检查 ABI | x86_64 回归 |
| Gazebo/PX4 SITL | 175 g 世界完整 VIO、TMF 与飞行验证 | 默认世界辅助起降、平地世界传感器和遥测 | 核验外参、机体动力学与时间对齐 | 已有传感器回归 |
| 前视装甲板/雷达七点/panel_view | 实测标定/板面测绘/参考图像/模型 | 接口与下视 AprilTag 基线；板阵/板面几何/PnP/雷达七点检测/位姿残差/外观描述子已迁（10 L1 + 旧基线 87）；真实标定/测绘/模型/A12 资产/完整 panel_view/ArmorTracker 未迁 | 合成图/几何/投影测试已做；实测标定/资产就绪后接入 `VisionApplication` 并验证 | 任务规划/导航/回放 |
| 失锁重定位/全局检索 | 前视图像/EdgeMap/全局检索资产/实测标定 | ActiveScan/PoseContinuity 位姿部分与注入恢复控制 | 图像/资产就绪后迁 relock/global/cold_flight | 其余导航/任务 |
| 旧回放真实历史数据 | 未找到可直接重放的真实旧传感器包，历史 flat 同名文件仅含评价数据 | 旧格式审计、转换器、epoch>1 重锚、合成样本 L1/L2、真值丢弃 | 提供真实旧样本后回归；定义带导航的旧记录或迁移旧导航 | 其它回放/仿真 |
| 网页 27UC 地形净空/绕行/复飞/回空 | C++ 27UC 地形模型（34 STL~206 MB、scipy KD-tree、`_raymap.so`）；旧 `reproduce.sh`/`fly_plan.sh`/flat 运行时 | 记录/只读核心/计划结构校验/routePackage/静态资源与安全（22 测试 + 旧对照 96/96 + 真实批次 L2）；显式 `clearance_checked:false`、501 | 接 A1/地形接口后替换显式阻塞；接 runner 后替换 501 | 其余软件迁移 |
| 旧评估/比赛评分 | 旧 terrain/CAD/真值轨迹/ULog | 轨迹误差接仿真摘要，旧 flat 位置对照 3620 帧 | 旧记录适配与逐场景比对 | 继续跑合成回放 |

## 4. 验证证据

12-30 的下视任务、绕行、恢复控制、PX4 与传感器仿真、两套 ARM64 构建、节点池修复见[验证记录](../onboard/docs/VERIFICATION.md)。

### 12-29 首次集成

- `integration_NavigationRuntimeTest` 5 项通过。新增延迟配对、过期和单帧只更新一次回波地图的断言。
- 路线任务：`unit_RouteMissionDispatchTest` 5/5、`integration_RouteMissionEntryTest` 2/2（`bb_simulation --scenario route_hover --mission tests/fixtures/missions/legacy_route_hover.json` → exit 0、COMPLETE、20.76 s、987 指令、0 碰撞、landed/disarmed）；A1 坐标缺陷已修：旧 mission.json x/y 为**场地绝对 ENU**（非 home 相对偏移），h 相对 HOME[2]。
- 旧金样对照：`unit_MigrationParityTest` **15 passed / 0 skipped**（TMF/速度/会话/路线/航点状态机/坐标）；旧 pytest 子集通过数见矩阵。
- 各模块 L1：NavTrajectory 26、NavMapping 26、NavPlanning 17、RouteMissionDispatch 5、RouteMissionEntry 2、MigrationParity 15、SitlEntry 14、SitlGuard 31、TagFlightTask 25、TmfContract 11、Camera 23、FrontVision 10、Gazebo 26、ReplayCompat 19、PlatformProfile 21、Station 22、MissionTaskConfig 10、SupervisorShutdown 7；构建/运行日志见批次 `evidence/dev-*/`。
- WSL x86_64 安装与回归：ROS 2 Debug 54/54、非 ROS Release 53/53。四组逐条指令和状态时间对照见[验证记录](../onboard/docs/VERIFICATION.md)。
- 早期批次日志仍在 `refactor-20261229-01/evidence`，与本次安装树验证分开。

## 5. 下一步

- SIH 接地后进入 `WAIT_DISARM`。核对停止发送速度、Offboard 超时与 PX4 自动上锁的先后顺序。
- 仍缺旧传感器包、图像重定位、CAD 静态表面与完整评分。恢复控制已用合成输入验证。
- 非 ROS 构建通过 ASan/UBSan 58/58。本轮未重跑 TSan，未验证 ARM 视觉与 ROS 2、实板。
