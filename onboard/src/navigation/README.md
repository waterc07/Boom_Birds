# Navigation 模块（批次 refactor-20261229-01）

更新：2026-12-29。本目录已不再是空占位：已迁移旧 `companion/ros2_ws/flight/` 导航业务中可离线验证的纯逻辑，
并按子模块划分实现与测试。所有位置为场地 ENU 米（x 东、y 北、z 上），时间秒，速度 m/s，加速度 m/s²，yaw 弧度。

## 1. 已实现子模块

| 子模块 | 内容 | 旧实现 | 测试 |
| --- | --- | --- | --- |
| `trajectory/` | 轨迹采样/限速/转向重定时/降落降速/中段巡航/沿轨时钟/侧向与阴影补点/突变检测；旧 27UC `mission.json` 与 `boom-birds.route.v1` JSON 严格解析；`RoutePlan`/返航/进近几何；`TrajectoryReferencePlayer`（航点/返航阶段参考）；`makePathMissionReference` | `navigation/rmuc2027_path_timing.py`、`mission/rmuc2027_{waypoint_file,plan,waypoints,route,return_path,guidance,leg}.py` 的可移植子集 | `unit_NavTrajectoryTest`（26）；`unit_RouteMissionDispatchTest`（5）；`integration_RouteMissionEntryTest`（2） |
| `mapping/` | 回波栅格 `EchoMap`（7 cm 去重、静态表面过滤、连通聚类、确认/过期、遮挡保留、有限外推、预测包络）、`ObstacleMap` 查询门面、TMF 回波投影 `TofEchoProjection`/`EchoProjector`、`ActiveScan`（位姿配对）、`PoseContinuity` | `navigation/rmuc2027_echo_map.py`、`rmuc2027_track.py` 纯部分、`rmuc2027_active_scan.py`、`perception/rmuc2027_tof_input.py` 投影/编码 | `unit_NavMappingTest`（26） |
| `planning/` | 避障策略 `ObstaclePolicy`/`DetourRetry`/`AvoidanceSupervisor`（Clear/Slow/Stop/Retreat/Detour/Retry/Latched、速度上限、重试预算、异步 Detour 接口）、`ShockDetector`、`RecoverySupervisor`（冲击→回稳→制动→探测→返航→对准→下降→接地→Cut 的离线阶段/门限） | `navigation/rmuc2027_avoid.py`、`rmuc2027_shock.py`、`rmuc2027_recovery.py` 的离线部分 | `unit_NavPlanningTest`（17） |

## 2. 实际运行入口（已接通）

- **旧 27UC 路线任务**：`bb_simulation`/`bb_core`/`bb_core_sim` 的 `--mission <file>` 或 `config mission_file` 可直接指向
  旧 `mission.json` / `boom-birds.route.v1` JSON（`MissionLoader` 识别 `.json` 并调用 `trajectory/RoutePlan` 解析）。
  `MissionManager` 在 `MissionDefinition.route` 非空时委托 `TrajectoryReferencePlayer` 推进 Takeoff/Transit/Hold/
  Return（逆序航点 + 1.25 m 进近）/Landing/WaitDisarm，保留 Start/Land/Cancel/fail 生命周期与 missionId；
  控制参考沿视线夹取 0.55 m lookahead（`VelocityController.max_position_error_m` 默认 1.0 m，避免远目标触发门限），
  到达判定仍基于真实航点/进近点；`docking`/`maxCommandSpeedMps`/yaw 语义保持玩家输出。
  证据：`integration_RouteMissionEntryTest`（`bb_simulation` 路线任务 exit 0、COMPLETE、landed/disarmed、0 碰撞；
  阶段 takeoff→out→hold→out(return)→land→cut→complete）；`unit_RouteMissionDispatchTest` 覆盖参考/返航/进近/
  Land/Cancel/guardBlocked 与拒绝仿真专用字段。
- `MissionManager` 执行普通航点、旧路线和显式选择的[离线 Tag 任务](../mission/tasks/README.md)。
- 仿真和回放在输出后通过 `EgoDetour` 搜索局部水平路径，`FlightRuntime` 逐点跟踪。完整三维轨迹尚未接入。

## 3. 未迁移 / 边界

- `mapping/` 的 `crossSection`/`energySweep`（旧 arena CAD 点集/灯靶扫掠）不迁：调用方必须提供静态表面点/边界，
  不使用旧 CAD 文件或仿真真值作为在线输入；`EchoMap` 输出不把空读数当净空。
- `FlightRuntime` 将同步的 TMF 回波与 Guard 结果交给 `AvoidanceSupervisor`。`simulation.yaml` 和 `replay.yaml` 开启避障，`onboard.yaml` 默认关闭。延迟配对和重复入图检查见 `integration_NavigationRuntimeTest`。
- 失锁重定位/全局检索（`relock.py`、`global.py`、`cold_flight.py`、`fusion.py`、`localize.py`、`track.py` 图像部分）依赖
  前视图像/EdgeMap/全局检索资产与实测标定，**未迁/阻塞**；`ActiveScan`/`PoseContinuity` 纯位姿部分已迁。
- 完整旧 `WaypointMission` 的三维轨迹、VIO 丢失/重锁、失锁扫描、攻击/观测/移动布障、CAD 净空与自动绕行未迁；
  `planning/` 的 Detour 需外部 EGO 规划器回调；无 EGO 时保持保守制动/重试/闭锁。
- 旧 `flight/mission/rmuc2027_plan.py` 的 CAD 净空/`_detour`/`terrain_warnings`/`observe`/`attack`、flat 观测路线、
  布障扫掠仍为迁移缺口；`flight/mission/rmuc2027_flight_samples.py`（合成真值回放数据生成）与 `survey_gap.py` 未迁。
- 旧 `rmuc2027_avoid.py` 的 `LocalSearch`/ctypes EGO以及依赖图像/光流的感知部分未迁。
- 地图与真值：仿真 `SimulationWorld`/`SimulationEvaluator` 只在仿真/评价侧；正式业务不消费仿真真值或碰撞真值。

## 4. 仿真与回放

[局部绕行与恢复](planning/README.md)说明 `--ego-library`、`--recovery-file` 和 `--apply-recovery`。不加 `--apply-recovery` 的恢复回放只记录决策。

各子模块的契约、金样来源与语义差异见 `trajectory/README.md`、`mapping/README.md`、`planning/README.md`。
