# navigation/planning — A3 避障/恢复/冲击决策逻辑

## 仿真与回放绕行

使用当前 EGO 子模块源码重建 A* 库。12-30 的[节点池修复](../../../../docs/EGO_FORK_PATCHES.md)尚未提交，单独检出原 gitlink 不包含修复。`D` 是新建的构建目录，`BIN` 是本次构建的 `bin/`。仅传入可信的本地动态库绝对路径。

```bash
bash companion/ros2_ws/flight/planning/ego/build.sh "$D/ego"
"$BIN/bb_simulation" --config onboard/config/runtime/simulation.yaml \
  --scenario onboard/config/scenarios/detour.yaml --mission onboard/config/missions/detour.yaml \
  --ego-library "$D/ego/astar.so" --output-dir "$D/detour"
"$BIN/bb_replay" --config onboard/config/runtime/replay.yaml --speed 0 \
  --replay-file "$D/detour/replay.jsonl" --mission onboard/config/missions/detour.yaml \
  --ego-library "$D/ego/astar.so" --output-dir "$D/detour-replay"
```

`algorithm.avoidance.enabled` 打开时，`FlightRuntime` 在控制任务中提交单个请求，先完成本拍输出，再由手动调度线程执行 `EgoDetour`。下一拍由监督器验收路径。搜索期间仿真时钟不前进，墙钟耗时仍计入整个 `poll()`。输入是按采样时间与位姿配对的 TMF 回波。水平栅格 101 × 101，分辨率 0.07 m。规划器膨胀障碍、检查简化后的每段路径，最多返回 8 个中间点。到点且停稳后再换点，Guard 继续检查当前方向。统计看 `detourRequests`、`detourPlans`、`detourWaypointsReached`。

机载模式（含 SIH/SITL）拒绝 `--ego-library`。不指定库时持续受阻沿用原有制动、重试与闭锁。此路径没有比赛场地 CAD 净空或三维轨迹优化。

## 恢复控制与只读回放

仿真使用 `--apply-recovery --recovery-file evidence.yaml`。此时 `RecoverySupervisor` 的有效恢复阶段接管速度参考，原航点停止推进；接地上锁仍由遥测确认。`bb_replay` 用相同两个参数复现。机载、SIH/SITL 和 Tag 模式均拒绝组合。

仿真可在文件顶层写 `rangeSource: simulated_nadir`，不能同时指定样本 `rangeM`。在控制网格的同一时刻，仿真向机体下方发射射线，按毫米量化回波。录制后把 `recovery-input.yaml` 和 `replay.jsonl` 一起交给回放，后者不会访问场景。重定位、光流和观测就绪标志仍由样本提供。示例见 [checkActiveRecovery](../../../../tools/verify_navigation_replay.py)。

仅用 `bb_replay --recovery-file evidence.yaml` 时，按同一 epoch 的回放时钟读取附加样本，在 `runtime.poll` 后向 `ShockDetector`、`RecoverySupervisor` 提供状态快照。阶段、原因、目标和请求写入 `recovery.jsonl`，不改原任务和指令。样例生成器见 [checkRecovery](../../../../tools/verify_navigation_replay.py)。

```yaml
schema: bb.recovery.v1
epoch: 1
geometry:
  home: [0, 0]
  entry: [1, 0]
  approach: [0.5, 0]
  dockZ: 0
  cruiseZ: 0.8
  homeYawRad: 0
  shortRoute: false
samples:
  - timeNs: 6600000000
    flow: true
    rangeM: 0.8
    gyroRadps: [0, 0, 0]
    accelMps2: [0, 0, 9.81]
```

`timeNs` 严格递增。角速度和加速度须成对给出。`flow`、`fix`、`tag`、`coupled`、`vioLost`、`probeReady`、`relockReady`、`vioRecovered` 是外部证据，回放不从图像重新定位。

## 模块与入口

- `ObstaclePolicy`（`ObstaclePolicy.hpp/.cpp`）：`cruiseLimitMps` / `modeLimitMps` 保留旧
  `rmuc2027_avoid.py` 的巡航/模式限速公式；把 `TmfObservation` / `ForwardGuardResult` 映射为
  保守风险判定。无数据、未来时间戳、超时、丢区/无效、未评估的 `ValidMeasurements`、
  Guard Disabled/InvalidData/Stale/Obstacle 无距离均 `stopRequired=true`；只有明确
  `ConfirmedNoTarget` 或 Guard `NoTarget` 才能当作无目标。
- `AvoidanceSupervisor`（`AvoidanceSupervisor.hpp/.cpp`）：移植旧 `Avoidance`/`DetourRetry`：
  Clear/Slow/Stop/Retreat/Detour/Retry/Latched 模式、`modeLimit`/bypass 限速、停机制动、
  到点/慢速出队、绕行/重试预算（最多 3 次、1 s 延迟、新回波门、4 帧无阻 + 0.6 m 进展）、
  返航重走 outbound 点、异步 Detour 规划接口（`DetourPlanner` + `provideDetourResult`）与
  失败闭锁。时间回退、TMF 回退、导航非有限闭锁；TMF 重复新帧/无新帧超时 fail-closed Stop。
- `ShockDetector`（`ShockDetector.hpp/.cpp`）：移植旧 `ShockRecovery.detect` 的冲击/振动/quiet/
  rangeStable/转向时间与回稳窗口；输入带时间戳 IMU 窗口，输出 `ShockObservation`。
- `RecoverySupervisor`（`RecoverySupervisor.hpp/.cpp`）：移植旧 `Mission` 中不依赖图像/地图的
  恢复阶段（Stabilize/Brake/Settle/Probe/BackEntry/Home/Align/Descend/Touch/Cut/Complete/Abort）、
  失锁/流距/控制权/接地下锁看门狗、返航 aiding 门、进近/finalLeg/落点/下降地板约束与速度上限；
  另含 `DockAnchor` 校验。

## 依赖与接入

- 运行时输入来自 `NavigationState`、`VehicleTelemetry` 时间、`MissionReference`/任务阶段/目标、
  `TmfObservation` 或 `StateSnapshot::guard`（ForwardGuard 结果）。
- `StateSnapshot` 已有 `guard`；调用方把 guard 结果、TMF 采样时间、new-frame 标志与投影障碍点
  填入 `ObstacleEvidence`，再调用 `AvoidanceSupervisor::step`。
- `ObstacleEvidence::obstacleCloudEnuM` 来自 `EchoProjector`。无点云时拒绝规划。
- 外部 EGO 规划器实现 `DetourPlanner` 回调：同步返回 Path/NoPath，或返回 Pending 后用
  `provideDetourResult` 交付；`AvoidanceSupervisor` 负责 0.45 s 超时与重试预算。
- 视觉/地图重锁证据不在此伪造：`RecoveryInput::probeReady`、`relockEvidenceReady`、
  `vioRecovered` 由相机/地图/全局检索子系统提供；本模块只推进恢复阶段/约束与超时。
- `ShockDetector::ShockObservation::quiet/stabilized` 可直接接 `RecoveryInput::shockQuiet`，
  `event==Impact` 接 `shockImpact`。

## 未迁移/阻塞（不伪造）

- 旧 `LocalSearch` 的地形遮挡判定、`DepthStream` 的实机采样与录像未迁入本模块。
- `rmuc2027_recovery.py` 的 `Navigator.processDown`/`processVio`/`integrate`/`align`/`applyDelta`/
  `pose`：依赖下视光流/测距/地形 `EdgeMap`/前视 `edges.register`/OpenCV 或 VIO 融合，未迁移。
- `rmuc2027_shock.py` 的 `observe` 中运行时/mapper/front 清理、`reacquire`、`rangeRate`：依赖
  `runtime.mapper`、前视历史、光流/VIO/测距融合与姿态矩阵；本目录只保留纯 IMU detect/回稳/
  转向逻辑，未伪造融合。
- `rmuc2027_flat_navigation.py` 的 `FlightCore`/`preview`/`world` 平地任务控制器与
  `rmuc2027_flight.py` 的 `WaypointFlight/FlatFlight` 运行时编排：属 A1/任务控制/仿真范围。
- `rmuc2027_session.py` 状态/失败语义与 C++ `flight/FlightSession` 的差异见迁移汇报，不改已有会话。

## 验证

测试目标：`unit_NavPlanningTest`（`onboard/src/tests/unit/NavPlanningTest.cpp`），覆盖旧 `test_rmuc2027_avoid.py`、
`test_rmuc2027_shock.py`、`test_rmuc2027_recovery.py`、`test_rmuc2027_detour_retry.py` 的离线逻辑与阈值。

```bash
flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build --target unit_NavPlanningTest -j2
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build/tests/unit_NavPlanningTest
```
