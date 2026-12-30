# 迁移对照（Migration Parity）工具与结果

本目录用于 G 组“旧 Python → 新 C++”行为对照。金样全部由旧 Python 在固定输入下实际运行生成，
新 C++ 测试只读取金样并断言；不改生产源码、不启动 ROS/Gazebo/设备、不使用共享 .build。
旧 Python 只作为行为/数值 oracle，不进入生产实现。

## 文件

- `generate_parity_golden.py`：从旧实现生成 `onboard/tests/fixtures/parity/` 金样。
- `run_old_pytest.sh`：运行相关旧 pytest 组，日志写入批次 `evidence/dev-parity/old-*.log`。
- `run_parity_test.sh`：运行 `unit_MigrationParityTest` 并传播真实退出码，日志写入
  `evidence/dev-parity/migration-parity-run.log`。
- C++ 测试：`onboard/src/tests/unit/MigrationParityTest.cpp`（CMake 自动 glob，无需改 CMake）。
- 金样目录：`onboard/tests/fixtures/parity/`（约 468 KB，24 个文件，含 `PROVENANCE.txt`）。

## 生成金样

```bash
cd /home/waterc/workspace/Boom_Birds/companion/ros2_ws
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python -B tools/migration_parity/generate_parity_golden.py
```

生成器只读旧实现 `flight/perception/rmuc2027_tmf8829.py`、`rmuc2027_tof_input.py`、
`flight/navigation/rmuc2027_session.py`、`rmuc2027_path_timing.py`、`rmuc2027_avoid.py`、
`flight/mission/rmuc2027_{route,waypoints}.py`、`flight/onboard/rmuc2027_onboard.py`、
`flight/test/test_rmuc2027_waypoints.py`（仅 helper）及 `src/boom_birds_control/.../{velocity_guidance,px4_frames}.py`；
旧输出原样写入金样，不手工填写。生成器写出的 `new_expect_*`/期望列是测试期望，不冒充旧输出。
运行后请检查 `git diff`。

## 金样清单

| 文件 | 旧来源 | 新对照 |
| --- | --- | --- |
| `tmf_geometry_{16,32}.csv`、`tmf_geometry_meta.csv` | 旧 `Sensor(None, zones)` rays/unit/axial/offset/FOV/range | `Tmf8829Geometry`（射线/偏移/FOV/量程） |
| `tmf_decode_cases.txt` | 旧 `TofInput._depth`（9 帧：三编码、掩码、65535、NaN、负值、noReturn、全零） | `Tmf8829Processor::process`（Target/深度/计数/状态/raw 保留） |
| `tmf_freshness_cases.csv` | 旧 `TofInput._observe` 0..0.2 s 年龄窗口 | `classifyTmfInput`（Stale/NoNewData 优先级） |
| `guard_projection_cases.csv` | 旧 `project`（8 个完整覆盖/静态/库位/速度路径用例） | `ForwardGuard::evaluate`（nearest/lanePointCount/状态/原因） |
| `velocity_scenarios.csv`、`velocity_steps.csv` | 旧 `VelocityGuidance.observe` 10 样本对齐 + `calculate`（100 步收敛、offset、前馈、制动、gap、限值、tilt） | `VelocityController::observe/compute` |
| `velocity_mapper_cases.csv` | 旧 `velocityToNed` + `TypeMask.forMode` | `velocityCommandToMavrosSetpoint` |
| `session_sequences.csv` | 旧 `FlightSession` 状态机 14 个场景 / 65 操作 | `FlightSession` 状态/阶段/原因/stopped/active |
| `path_timing_golden.json` | 旧 `path_timing`（retimeDock/retimeTurn/cruiseMiddle/legClock/abruptTurn/obstacleSpeed/samplePath） | A1 `navigation/trajectory/PathTiming` |
| `route_waypoint_golden.json`、`input_route_package_27uc.json`、`input_loadPlan_*.json` | 旧 `routePackage/readRoute/loadPlan` | A1 `parseRoutePackageJson` / `parseWaypointPlanJson` |
| `waypoint_mission_golden.json` | 旧 `test_rmuc2027_waypoints.py::test_no_fault_visits_all_points_before_retracing_and_waits_for_px4` 实跑（plan/snapshots/control/reference） | `WaypointMissionLifecycleMappedToPlayerGolden`：映射到 A1 `TrajectoryReferencePlayer`（目标/阶段/hold/返航/docking 对照；旧 cap/yaw/降落限速为旧 guidance 层，记录差异） |
| `waypoint_semantics_golden.json` | 旧 `WaypointMission` 非完整航次语义（guardBlocked、earlyReturn、cancelBeforeArm、timeouts、unexpectedDisarm）与 `FlightSession`、坐标约定实跑 | `WaypointPlayerGuardBlockedContractVersusOldGolden`、`WaypointPlayerLandDisarmFailResetContract`、`WaypointPlanAbsoluteCoordinateMappingMatchesOldGolden` 等 |
| `old_replay_frames.jsonl`、`old_replay_telemetry.csv` | 旧 `measurement()` + `px4Telemetry`（4 帧） | D `convertOldReplayFile` → `VehicleTelemetry` |

## 实际运行

### 旧 pytest（`run_old_pytest.sh`，旧 venv，2026-12-29）

| 组 | 结果 |
| --- | --- |
| TMF（tof_input/tmf8829/tmf_modes/tof_delay/tmf_audit） | 62 passed |
| FlightSession + FlatNavigation | 52 passed |
| 航点/路线几何 | 86 passed |
| dynamic（路径重定时相关） | 45 passed |
| frames | 6 passed |
| velocity 全文件 | 28 passed, 26 failed（全部 rclpy 缺失，非断言失败） |
| velocity 纯子集 | 28 passed, 26 deselected |

日志：`$BE/evidence/dev-parity/old-*.log`。

### 新 C++ 对照

```bash
cd /home/waterc/workspace/Boom_Birds
flock /tmp/bb-build.lock cmake --build "$BE/build" --target unit_MigrationParityTest -j2
bash companion/ros2_ws/tools/migration_parity/run_parity_test.sh
```

结果（2026-12-29，Debug 共享构建，日志 `$BE/evidence/dev-parity/migration-parity-run.log`）：
**15 passed, 0 skipped, 0 failed**（`unit_MigrationParityTest rc=0`，约 140 ms）；
`ctest -R "^unit_MigrationParityTest$"` **1/1 passed**。
通过项：TMF geometry、TMF decode、TMF freshness、ForwardGuard projection、VelocityController、
Mavros mapper、FlightSession、PathTiming（A1）、RoutePlan parsing（A1）、
WaypointMission 生命周期映射、GuardBlocked 契约、sessionActive 契约、Land/Disarm/Fail/Reset 契约、
WaypointPlan 绝对坐标映射、Old replay conversion（D）。

说明：构建期间曾两次被其他 agent 并行编辑的 `onboard/src/perception/front/RadarDetector.cpp`、
`onboard/src/mission/tasks/TagFlightTask.cpp` 瞬时编译错误阻塞（G 未改这些文件）；待其收敛后构建成功。

## 旧 WaypointMission → A1 TrajectoryReferencePlayer 映射

2026-12-29 新增 5 个测试（`WaypointMissionLifecycleMappedToPlayerGolden`、
`WaypointPlayerGuardBlockedContractVersusOldGolden`、`WaypointPlayerSessionInactiveContract`、
`WaypointPlayerLandDisarmFailResetContract`、`WaypointPlanAbsoluteCoordinateMappingMatchesOldGolden`）。

### 阶段/行为映射

| 旧 `WaypointMission` | 新 `TrajectoryPhase` / API |
| --- | --- |
| boot / takeoff | `begin()` 后 `Takeoff`（无 pre-arm；取消由调用方 `fail("mission_cancelled")`） |
| `out` index 0 | `Takeoff`（首点到达后转 `Transit`/`Hold`） |
| `out` index>0 | `Transit`（带 hold 时显式 `Hold`）；旧 hold 嵌在 `out` |
| `back_entry`（逆序返航） | `Return` + `returnIndex`；速度 `min(1.52, nextPoint.speed)` |
| `home` 段到进近点 | `Return` 的 approach leg（速度 `min(1.52, 0.46)`，docking=false） |
| `home` finalLeg / `align` / `descend` / `touch` | `Landing`（docking=true，统一 `landingSpeedMps=.25`） |
| `cut` | `WaitDisarm`（docking=true） |
| `complete` | `Completed`（终态，返回无效参考；`reset()` 回 Idle） |
| `returnFile` 提前返航（RTL） | 语义不同：旧为制动后逆序经过已访问点；新 `requestLand()` 立即 `Landing(home)`（自动返航由 `Return` 覆盖） |
| guardBlocked（旧 speedGuard=0） | 新：目标=当前 nav 位置、阶段限速不变、yaw 仍指阶段目标；`Landing/WaitDisarm` 忽略 guard |
| `sessionActive=false` | 新：冻结阶段/hold/降落转换，但仍返回当前阶段有效参考；旧 FlightSession 闭锁后不再调用 mission.step |
| cancel before arming | 旧 `abort/rtl_before_arm`；新无 boot 状态，由调用方 `fail("mission_cancelled")` 并锁存 |
| 旧 `leg_limit`/240 s 计时 | 新 player 无计时器；由调用方 `fail("waypoint_timeout")` / `fail("mission_timeout")` |
| `unexpected_disarm` | 新 player 只在 `Landing/WaitDisarm`（sessionActive 时）闭锁；执行段由 FlightSession/MissionManager 负责 |
| `fail()` / `requestLand()` 锁存 | Failed 后请求被忽略、原因保持；`reset()` 可复用 |

### 逐 tick 对照节点（`waypoint_mission_golden.json`，t=0..23 s）

- t=0：begin，Takeoff 目标 p0；t=6：到达 p0 → Transit 目标 p1；t=9：到达 p1 → Transit 目标 p2；
- t=10：到达 p2（hold=.5）→ Hold；t=10.49 仍在 Hold；t=10.51 hold 结束 → Return，target p1，
  速度 `min(1.52, p2.speed=.9)`；t=11：到 p1 → target p0，速度 `min(1.52, p1.speed=1.1)`；
- t=13：到 p0 → approach leg，target=旧 golden 进近点 `[0.56178,1.46055]`，速度 `min(1.52,.46)`；
- t=15：到进近点 → Landing(home)，docking=true，cap=.25；t=17/17.51/20.4 均 Landing；
- t=20.4 接地上锁回读（landedKnown=true, landed=true, armed=true）→ WaitDisarm；t=21 仍 WaitDisarm；
- t=22 已接地且 disarmed → Completed；t=23 保持 Completed、无参考。

每个节点断言 `reference.targetPositionEnuM / maxCommandSpeedMps / yawEnuRad / docking / header.sequence`、
`player.phase()/state()/reason()/docking()/referenceSequence()`；并与旧 golden 的 `goal` 对照。
旧 golden 的 `home=[0.898,1.025]`、`p0=[-1.4,4.0]`、`p1=[1.6,4.0]`、`p2=[1.7,4.1]`、
`targetZ=2.4219/2.4919/2.3919` 全部按绝对 ENU 使用。

### 不能直接对照（旧 guidance/EGO/感知层，A1 README 已列未迁）

- 旧 `slewYaw` 角速率限制及 `turning` 时 `cap=0`；新 player 直接给几何航向（无显式 yaw 时指向目标）与阶段限速。
  旧 golden 的 `after_tick_3.5` 等 cap=0、heading 恒为 2.356 属此类。
- 旧 `Landing` 的 dockSpeed/姿态阶段动态限速（golden: align cap .32、touch/cut 1.1）；新统一 `landingSpeedMps=.25`。
- 旧 `planApproach` 在 CAD field 下为 `home+1.25*bearing(homeYaw)`；旧 golden 无 field 时默认 `home+0.55*dir(first wp)`；
  新 `routePlanFromWaypointPlan` 默认 `approachDistanceM` 与 CAD 无关。生命周期测试以旧 golden 的进近点构造 route，
  避免把 CAD/进近点差异误判为状态机缺陷。
- 旧 `out` 内 hold、旧到达判据（水平 .10/垂直 .06/速度 .16、yaw 估计）、旧 `_at` 历史姿态、
  旧 EGO 在线轨迹、VIO 丢失/重锁/扫描/返航扫描、`dockTurn/clearReturn`、`shock`、`attack/armor`、
  `moving/crossing` 布障、survey/observe 均不在 `TrajectoryReferencePlayer` 层。
- 旧 `returnFile`（RTL 逆序）与新 `requestLand`（立即 Landing）是不同命令，已按新契约断言并在 golden 中留证。

## 对照中确认的差异分类

### 预期差异（文档/契约记录，不算缺陷）

1. **TMF 0 值/无回波语义（G-01）**：旧 `_depth` 仅把 `>0` 当有效，未确认的 0 被忽略/全零未确认抛错；
   新 Processor 在 `noReturnConfirmed=true` 时把 0 区标记 ConfirmedNoTarget；全零未确认/全 0 mask 返回
   `InvalidMeasurement` 而不抛异常。已用 `mixed_16_no_return`、`all_zero_no_return_16`、
   `all_zero_unconfirmed_16`、`mask_all_zero_16`、`no_return_with_pollution_16` 逐类验证。
2. **ForwardGuard 覆盖/未知区 fail-closed（G-01/G-02）**：旧 `project` 忽略未确认 0 区；新 Guard 在覆盖率
   < `minimumValidZoneRatio` 或走廊内有 Invalid 区时返回 `InvalidData`。`coverage_gap_unconfirmed` 金样
   同时记录旧 lane（1 点/0.857 m）与新期望（invalid_data/insufficient_valid_zone_coverage）。
3. **Guard 制动参数（F-17）**：新默认 `brakingDecelerationMps2=0.3` 与速度控制加速度上限一致；旧
   `project` 速度路径假设 3.6。对照用例显式以 `3.6` 构造以比较共同语义；默认值差异已在旧测试
   `ForwardGuardTest.StopDistanceFollowsReactionBrakingAndMargin` 覆盖。
4. **旧 `_at` 历史姿态插值未迁（F-15）**：新 Guard 使用当前导航/遥测姿态；旧延迟帧按采集时刻插值。
   本轮金样不覆盖该路径（`test_delayed_measurement_between_control_ticks` 仅作旧行为记录）。
5. **旧回放 IMU/flow/gyro/dt/distance/quality 不进入新 VehicleTelemetry**：D 转换器按旧规则校验但
   只输出 telemetry/可选 TMF；旧 telemetry CSV 的 IMU 列只留证，不作为新输出字段比较；旧无
   `landed` 字段必须为 `landedKnown=false`，不伪造。图像 `front/tag` 数组不可进入新格式（D 报告计数）。
6. **旧噪声/延迟/RNG**：旧 `RangeNoise` 用 NumPy PCG64；新仿真是 `std::mt19937` + 不同仿真假设；
   不逐帧 RNG 等同；本轮未把噪声/延迟列为数值对照项（见缺口）。
7. **旧 golden 的 cap/yaw 多数是旧 guidance 层结果**：见上节；新 player 的限速契约（出航点速/返航 min(1.52,point.speed)/
   进近 min(1.52,.46)/Landing .25）与目标顺序、hold 时长、返航顺序、docking 均对照通过。
8. **旧 `requestLand`/`returnFile`、guard、sessionActive、timeout、pre-arm cancel、执行段 disarm**：见映射表，
   属新分层设计或由调用方承担，不是 player 缺陷；对应旧行为已由 `waypoint_semantics_golden.json` 留证。

### 未发现迁移缺陷

在上述对照范围内未发现新 `TrajectoryReferencePlayer`/`routePlanFromWaypointPlan` 违反旧行为或 A1 文档契约的案例
（坐标叠加问题由 lead 在测试运行前已修复并用绝对 ENU 对照锁定）。旧 pytest 26 个 rclpy 失败均为环境缺失。
但以下缺口意味着“未覆盖”不等于“已证明等价”。

## 严格化契约确认（不修改 A1，仅建议）

### 1) `retimeDock` 非递增时间：旧返回 None vs A1 抛 `TrajectoryError`

- 旧实现 `flight/navigation/rmuc2027_path_timing.py:41-55` 在时间非严格递增时返回 `None`；
  旧测试 `test_rmuc2027_tmf_audit.py::test_retimeDock_rejects_non_increasing_time`（`retimeDock(dict(p,t=zeros)) is None`）
  把该行为作为契约测试。
- 旧调用方 `flight/navigation/rmuc2027_dynamic.py:113-121`：`retimeDock/retimeTurn/cruiseMiddle` 返回 `None` 时
  置 `reason='infeasible'` 并丢弃该 pending 路径，不会崩溃。
- 新 `PathSamples::validate` 在时间非严格递增时抛 `TrajectoryError`（`path_timing_golden.json` 的 `retimeDock_bad_time`
  记录旧 None，`PathTimingMatchesOldGolden` 断言新抛错）。
- **建议：保留 A1 的严格契约**（纯函数拒绝非法输入，避免静默产生错误采样）；但 lead 接入 EGO/动态路径时应
  **在调用边界 catch `TrajectoryError` 并映射为旧 `infeasible`/rejected**，或在调用前显式检查 `t` 严格递增；
  否则旧调用方语义（返回 None → 丢弃路径）丢失，可能把本应拒绝的路径变成控制环异常。建议在调用方补一条
  “非法时间 → rejected/infeasible”的集成测试；如希望零异常桥接，可另加非抛 `tryRetimeDock` 返回 `optional`，
  不必放宽 `validate`。

### 2) `parseWaypointPlanJson` 间距 <0.25 m：旧 `loadPlan` 接受 vs A1 抛 `RouteError`

- 旧 27UC 规则（`flight/mission/rmuc2027_plan.py:122` `validate_plan` 经 `normalizedWaypoint`）要求水平间距 >=0.25 m；
  27UC route package 的 mission 带 `team/tmf_size/radar_board`，`loadPlan` 会进入 `validate_plan`，因此 27UC 行为一致。
- 旧 `loadPlan` 的“clean”路径（`rmuc2027_waypoint_file.py:14-43`）：仅当 plan 含 `observe/tmf_size/team/radar_board`、
  `moving` 或任一航点 `h<MIN_AGL` 时才调用 `validate_plan`；否则不检查水平间距。旧 flat route 的 `flat_plan.validate` 也不检查间距。
  因此 `input_loadPlan_flat_spacing_below_025.json`（无 27UC 选项键，p1→p2 约 0.141 m）在旧 clean 路径与旧 flat 路径均被接受。
- A1 `parseWaypointPlanJson` 对所有 mission plan 统一要求 >=0.25 m；`parseRoutePackageJson` 对 `terrain=flat` 显式抛
  “flat observation routes are not migrated offline”；`WaypointPlan.terrain` 固定 27uc，纯 bare flat/legacy 任务会被按 27UC 解析。
- **建议：保留 27UC / 已迁移范围的 >=0.25 m 严格契约**（与旧 `validate_plan` 一致；更安全，且未见生产任务含 <0.25 m 情形）。
  对 flat/旧 clean 路径：A1 已明确不迁 flat，**不应静默按 27UC 规则接受或拒绝**——建议 lead 在 `MissionLoader`/route 入口
  显式识别 flat 任务（`terrain=flat` 或 flat 专用字段 `start/target/radar`）并给出“flat 未迁移”的明确拒绝；
  若确需旧 flat/bare 任务载入兼容，应作为独立、显式命名的兼容分支按旧规则校验，不要全局放宽 27UC。
  需 lead 确认是否仍有 bare mission.json（无 team/tmf_size 等）在部署/复飞中使用；若没有，当前严格拒绝可接受。
  金样 `input_loadPlan_flat_spacing_below_025.json` 保留为旧接受行为的证据。

## 尚未覆盖/缺口（建议后续）

1. **TMF noise/delay/落盘**：旧 `test_rmuc2027_tmf_modes.py`、`test_rmuc2027_tof_delay.py` 的
   PCG64 随机、迟到周期仅发最新、`tof_timing.csv/tof_raw.bin/tof.bin/tmf8829.json` 记录未在新栈
   逐值对照。新仿真已有自身 latency/jitter/dropout 测试（`SimulationSensorTest.cpp:258,286,594,639,728`），
   但 RNG/记录格式是不同模型；需明确是否需要旧噪声兼容或仅保留旧工具回放。
2. **TMF 历史帧 `_at` 插值/F-15**：延迟帧按采集时刻位姿投影未迁；如真实 TMF 延迟不可忽略，应补
   历史姿态缓存或明确记录当前姿态的误差边界。
3. **旧 Avoidance 全状态机未逐场景对照**：旧 `Avoidance.tick` 的绕行/重试/清云/恢复与 A3 的
   `AvoidanceSupervisor`/`RecoverySupervisor` 不是同一实现层。A3 已有 `NavPlanningTest` 覆盖
   clear/brake/retry/detour/recovery（`NavPlanningTest.cpp:343,453,710,797,1149`），但本轮 G 金样只
   对照 ForwardGuard 的旧 `project` 投影/停距共同语义，未把旧 `Avoidance.tick` 全程与 A3 逐场景对照。
4. **TMF 四板/薄板几何**：旧 `Sensor.sample` 的四板/12 mm 板侧特判未进入新 `Tmf8829SensorModel`
   （新仅盒体求交）；旧 `test_downward_view_recovers_four_separate_decks_and_gaps`、
   `test_thin_plate_side_and_unfilled_gap` 无对应新测试，若前视 TMF 需板缝可见需补。
5. **TMF 真值评分/审计**：旧 `test_rmuc2027_tmf_audit.py::test_detection_needs_adjacent_updates_at_delivery`
   的飞后真值关联与评分未迁（评估层）。
6. **速度**：旧 `localEstimatorReady/hoverEstimatorReady/externalVisionReady` 估计器健康门、垂直起飞
   `_sendVerticalLift` 系列、机载手动着陆开会话、MAVROS feedback 全链路未在新 `VelocityController`
   对照（F-04 PARTIAL）；新 `FlightRuntimeBehaviorTest` 覆盖部分实机保持/超时，但未与旧 pytest 逐用例对照。
7. **WaypointMission 剩余状态机**：核心阶段推进/返航/hold/降落/guard/session/取消/超时/disarm 契约已映射；
   仍未覆盖旧 `WaypointMission` 的 CAD 净空/避障/重锁/扫描/返航扫描、shock/stabilize、attack/armor、
   moving/crossing 布障、`dockTurn/clearReturn`、slewYaw 角速率限制、home/align/descend/touch 的 dockSpeed 动态限速、
   旧 EGO 在线轨迹与 VIO 重锁；A1 明确不迁 flat/observe/attack/editable 路线与 moving/crossing/manual 布障；
   `TrajectoryReferencePlayer` 不替代 EGO/VIO/感知/飞控。
8. **回放图像/TMF npz**：D 的 `ReplayCompatTest` 已覆盖 inline TOF/images npz/epoch/CLI 等
   （`ReplayCompatTest.cpp:631,721,765,833,1018,1099`）；但旧 `images` 中 front/tag 二进制仍只被
   校验/计数，不进入 `bb.replay.v1`。本轮 G gold 仅 4 行无图像样本，未重复 D 的转换细项。
9. **旧全量测试**：旧 `test.sh` 1552 项/航行/Gazebo/SIH/网页/评分等未迁；本对照只覆盖上述纯逻辑子集。

## 结论

- 已迁移的 TMF decode/geometry/Guard（共同语义）、VelocityController/Mapper、FlightSession、
  A1 PathTiming/RoutePlan、旧 WaypointMission 核心状态机 → `TrajectoryReferencePlayer`、D 旧回放转换
  均通过旧 Python 金样对照（15 个 GTest 通过，0 skip）。
- 未发现业务断言失败；旧 pytest 的 26 个失败只是裸 venv 缺 rclpy。
- 需要 lead 确认的两项严格化契约：`retimeDock` 非法时间抛错（建议保留 + 调用方 catch 映射 infeasible）；
  `parseWaypointPlanJson` 统一 >=0.25 m 间距（建议保留 27UC 严格；flat/bare 旧任务建议入口显式分流/拒绝，
  不静默按 27UC 语义，金样 `flat_spacing_below_025` 留证）。
- 剩余主要迁移缺口是 TMF 噪声/延迟/历史插值、完整 Avoidance 状态机、速度健康门/垂直起飞、
  WaypointMission 的 CAD/EGO/VIO/attack/moving 层与旧回放图像。
