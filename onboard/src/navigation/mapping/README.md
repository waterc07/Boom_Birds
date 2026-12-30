# navigation/mapping — A2 回波栅格、动态障碍跟踪与主动扫描选对

本目录由 `bb_navigation` 自动收集（`navigation/*/*.cpp`），命名空间 `boomBirds::navigation`，
与 `navigation/planning`、`navigation/trajectory` 一致。只做可离线验证的纯逻辑迁移：
不读取旧 CAD 文件路径、不读取 `SimulationWorld`/定位真值、不依赖 OpenCV/numpy/scipy/ROS/设备/系统时钟。
功能矩阵行：**回波栅格/动态障碍聚类跟踪**（IMPLEMENTED + L1 金样测试；lead 接入后为 VERIFIED）。

## 1. 文件与入口

| 文件 | 内容 |
| --- | --- |
| `MappingTypes.hpp/.cpp` | 错误码/状态、7 cm 栅格常量、生命周期常量、`distanceToSegment`/`nearestPointDistances`（旧 `nearestPoint` 语义） |
| `EchoMap.hpp/.cpp` | 旧 `rmuc2027_echo_map.EchoMap` 完整契约：7 cm 去重、静态表面过滤、聚类、航迹确认/过期、遮挡保留、有限外推、预测包络 |
| `ObstacleMap.hpp/.cpp` | 面向 A3/lead 的障碍门面与 DTO：`ObstacleTrack`、`ObstacleGridCell`、`ObstacleSnapshot`、最近距离查询 |
| `TofEchoProjection.hpp/.cpp` | 旧 `perception/rmuc2027_tof_input.py` 的深度编码解码 + `project` 纯几何（无控制器/history 插值） |
| `ActiveScan.hpp/.cpp` | 旧 `rmuc2027_active_scan.difference/selectPair` 纯位姿配对数学 |
| `PoseContinuity.hpp/.cpp` | 旧 `rmuc2027_track.py` 的可移植纯位姿逻辑：`poseDelta`/`fromLocal`/`plausiblePoseStep`/`canRelockFromHold` |
| `onboard/src/tests/unit/NavMappingTest.cpp` | 26 个 GTest 用例，金样来自旧 Python 真实输出 |

坐标：位置/速度/回波/障碍点一律 **ENU 米**（x 东、y 北、z 上），角度弧度，时间秒。
线程模型：`EchoMap`/`ObstacleMap` 非线程安全，由单一控制/感知线程串行调用；`EchoProjector` 构造后只读；
`ActiveScan`/`PoseContinuity` 为纯函数。无效输入通过 `MappingStatus` 显式拒绝（或构造期
`std::invalid_argument`），不静默截断/不伪造净空。

## 2. 实际数据流（A3 避障 / lead 集成）

```
TMF 分区帧（真实驱动/仿真/回放）
  └─ EchoProjector::decodeDepth(frame)          // mm/m 编码、65535 哨兵、有效掩码、noReturnConfirmed
       └─ EchoProjector::project(input)          // 轴向深度 → 高度带 |z|<0.165 m → ENU 回波 + lane + boundary
            └─ EchoObservation{stamp, sensorPos, cloud, boundary}
                 └─ ObstacleMap::update(obs)     // 空云=遮挡，仍必须调用以推进时间/过期
                      ├─ snapshot(t, observedAfter) → 预测包络点/航迹/7 cm 占用栅格
                      ├─ nearestObstacle(pos, t)    → 到预测包络点最近距离
                      └─ nearestObstacleToSegment(a,b,t) → 到路径线段最近距离
```

与 A3 `navigation/planning` 的接入建议：
- `EchoProjection::cloudEnuM` 是当前帧投影后的水平回波（旧 `TofInput.project` 的 cloud），可直接用于
  `ObstacleEvidence::obstacleCloudEnuM` 的“当前回波”语义；`laneDistancesM` 可作为近障制动/走廊距离来源。
- `ObstacleMap::snapshot(t).obstaclePointsEnuM` 等价旧 `OnlinePlanner.dynamic = map.predict(t)`，是带
  遮挡保留与有限外推的障碍包络；供 EGO/Detour 规划器与路径风险检查使用。完整规划云仍应由调用方
  按旧 `OnlinePlanner.solve` 拼入“调用方提供的静态表面点 + 预测包络”（本模块不持有 CAD 场地/真值）。
- `snapshot(t).tracks` 提供 `id/position/velocity/hit/age/confirmed/clipped/cells` 等字段；
  `snapshot(t).occupancy` 提供 7 cm 观测占用栅格（含未确认航迹，可保留首帧近障信息）。
- 旧 `nearestPoint(self.dynamic, pos, target)` 由 `nearestObstacleToSegment` 直接对应；最近距离基于
  预测包络，不等同于原始 TMF 走廊距离（后者仍走 `EchoProjection::laneDistancesM` 或 ForwardGuard）。
- 旧 TofInput._capture/project 的字段映射：bodyFluToWorldEnu = Rz(nav.yawOffset) * attitude
  （机体 FLU→本地 ENU 后再对齐场地；attitude 取 VehicleTelemetry.attitudeBodyFluToWorldEnu），
  yawEnuRad = nav.yaw，velocityEnuMps = nav.vel[:2]，targetEnuM 取当前目标
  （home 非最终段取 approach、bypass 优先），docking = |target-home|<=0.01 且
  |nav.pos[:2]-home|<1.35，includeBoundary = true（旧 OnlinePlanner.needsEdges）。
  旧 OnlinePlanner 在 tick 时把当前 nav.pos[:2] 作为 EchoMap 的传感器位置；
  EchoObservation::sensorPositionEnuM 对应这一入参（若集成层传入历史插值投影时位姿则与旧延迟帧
  行为有细微差异，需自行统一）。
- 时间与新鲜度：EchoObservation::stampSeconds 用 TMF 采样时刻；snapshot/nearest 的 tSeconds
  用当前控制时刻，必须 >= 最后成功 update 的采样时刻。旧 OnlinePlanner 在无新观测时误用上次 stamp 的
  分支未复现；建议每控制周期即使无帧也调用 update(空云, 当前时间) 推进过期（即使未喂，查询时也会按
  1.6/0.13 s 过滤）。**空预测/过期后为空不等于“确认净空”**：是否放行仍由 ForwardGuard/ObstaclePolicy 的
  TMF 时效、丢区与 noReturnConfirmed 语义决定；本模块只表达回波航迹的有限生命周期。
- 静态表面点：调用方用场地几何（CAD 截面/精细包络）生成 ENU 点集传入构造函数；`crossSection`/
  `energySweep` 未迁入（旧 `crossSection` 依赖 arena CAD、`energySweep` 是旧场地安装尺寸常量）。
  `EchoMap` 只做“到最近表面点距离 <= 0.075 m 剔除”的过滤，不读取任何文件或真值。

## 3. EchoMap 契约（与旧 `rmuc2027_echo_map.py` 对齐）

`EchoMap(surfacePointsEnuM, resolution, config)`，`resolution` 仅 `Sparse16`（旧 16）/`Dense32`（旧 32，默认）。

`update(EchoObservation)` 单帧处理（ENU 米/秒）：
1. 校验：时间有限且非降（同刻允许，复现旧 `dt=0`）；位置/回波有限且在 `maxAbsCoordinateM` 内；
   `boundary` 空或与 cloud 等长；规模不超过配置上限。失败返回错误且 **不修剪、不推进时间、不改 ID**。
2. 过期：`age = t - lastObservationTime`，`confirmed` 生命周期 1.6 s、未确认 0.13 s；`age < lifetime`
   保留，达到即过期（与旧严格小于一致）。
3. 空云（遮挡）：只提交修剪结果，不清空未过期航迹；旧样本/历史保持不变。
4. 静态表面过滤：到最近表面点距离 `<= 0.075 m` 的原始回波剔除（空间哈希，邻格大小 = 阈值）。
5. 7 cm 去重：`cell = nearbyint(x/0.07)`；同格多行只投一票；`hit = cell * 0.07`；`boundary`
   按格 OR 得到 `clipped`；样本格按 `(cellX, cellY)` 升序。
6. 聚类：旧 `cv2.dilate(3x3) + connectedComponents(8 邻域)` 等价于对“相对机体像素”
   （`nearbyint((hit - sensorPos)/0.07)`）按 Chebyshev 距离 `<= 3` 单链接聚类；C++ 用像素空间哈希 +
   并查集实现，不分配整幅 mask（长量程回波只平移栅格原点、不截断）。
7. 簇处理：`dense` 跳过单格簇；`sparse` 允许。`hit` 为簇包围盒中心；关联测量中心
   `center = hit + 0.12 * (hit - sensorPos)/max(0.01, |hit-sensorPos|)`（旧 12 cm 前向偏移）。
   候选未用航迹：已确认或距离 `<= 0.21 m`；选最近（并列取低索引）；若无候选或距离 `> 0.40 m` 新建航迹。
   新航迹 `confirmed = !sparse`、`n=1`、`id` 从 1 递增。
8. 关联更新：`dt>0` 即 `confirmed=true`；`clipped && n>0` 时只按已有速度外推 `center += dt*vel`、
   延长寿命、追加样本（样本窗口 0.35 s），不更新速度/历史、`n` 不递增（旧行为）。否则：
   历史窗口 0.70 s；sparse 每 `>=0.05 s` 才记一次历史；仅当本次追加了历史（旧 `history[-1].t == t`）
   且两两基线 `>=0.25 s` 时用分量中位数重估 `vel = limit(0.65*vel + 0.35*median, 0.60)`；
   `residual = center - oldCenter - dt*vel`，`center = oldCenter + dt*vel + 0.35*limit(residual, 0.09)`；
   最后 `n++`、样本裁剪到 0.35 s 并追加本次样本。
9. 有界容器：`maxTracks=512`、`maxCloudPoints=65536`、`maxSurfacePoints=1e6`、
   `maxSamplesPerTrack=128`、`maxHistoryPerTrack=128`、`maxPredictedPoints=200000`、
   `maxAbsCoordinateM=10000`。触限返回 `CapacityExceeded`（整帧不提交）。

`predict(t, observedAfter)`（旧 `predict`）：
- 仅 `confirmed` 航迹；`observedAfter` 给定时跳过 `lastObservationTime <= observedAfter`；
  `n<2 且 age>0.15 s` 跳过；**新增**查询时按 1.6 s 生命周期过滤（旧实现只在 update 时清理）。
- 样本覆盖最近 0.35 s；包围盒 `lo/hi` 至少取 `center ± 0.18 m` 与样本 bbox 的并；
  速度仅 `n>=3` 使用，外推 `motion = vel * min(0.9, age + 0.8)`（有限时长上限）；
  `lo += min(0,motion) - 0.045`、`hi += max(0,motion) + 0.045`；网格 `lo..hi+0.045` 步长 6.5 cm，
  按航迹顺序、每航迹 x 外层 y 内层输出（与旧 `np.mgrid` 点数/位置一致）。

输出 DTO：`EchoTrack{id, centerEnuM, velocityEnuMps, hitEnuM, lastObservationTimeSeconds,
observationCount, cellCount, confirmed, clipped}`；`EchoTrackSnapshot` 追加 `ageSeconds`、`samples`
（含每样本 `clipped` 位）、`history`。`trackSnapshots(t, observedAfter)` 返回所有存活航迹（含未确认，
生命周期按各自 1.6/0.13 s 过滤），供日志/调试/占用栅格。

## 4. ObstacleMap DTO 与查询

`ObstacleMap(staticSurfaceEnuM, resolution, ObstacleMapConfig{echo, maxOccupancyCells=100000})`：
- `update(EchoObservation)` → `EchoUpdateResult`（同 EchoMap）。
- `snapshot(t, observedAfter)` → `ObstacleSnapshotResult{status, snapshot}`；
  `snapshot` 含 `timestampSeconds`、`obstaclePointsEnuM`（预测包络）、`tracks`（`ObstacleTrack`：
  `id/positionEnuM/velocityEnuMps/hitEnuM/ageSeconds/lastObservationTimeSeconds/observationCount/cellCount/
  confirmed/clipped`）、`occupancy`（`ObstacleGridCell{cellX, cellY, centerEnuM = cell*0.07,
  lastObservationTimeSeconds, trackId, clipped}`，按 cell 升序；同格取最后观测，同刻取小 trackId 并 OR clipped）。
  占用栅格来自存活航迹的最近 0.35 s 已观测样本（含未确认），**不是**预测包络。
- `nearestObstacle(pos, t, observedAfter)` → `{status, found, distanceM, nearestPointEnuM}`：
  到预测包络点的最近欧氏距离；无包络点 `found=false`（不是 0/∞）。
- `nearestObstacleToSegment(a, b, t, observedAfter)` → `{status, found, distanceM, obstaclePointEnuM}`：
  对预测包络点求旧 `nearestPoint(points,a,b)` 最小值。
- 查询校验：时间有限、`t >= lastUpdate`（无 update 时允许任意有限 t）、`observedAfter` 有限、
  `pos/a/b` 有限；非法返回对应 `MappingError` 且结果为空。占用格/包络点超限返回 `CapacityExceeded`。
- `reset()` 清空航迹/时间/ID，保留静态表面与配置。

## 5. ActiveScan / PoseContinuity / TofEchoProjection

- `ActiveScan::difference(first, last, turn, motion)`：位置差扣除在第一次曝光机头系（前、左、上）
  表达的位移（按 `first.yaw` 旋到 ENU），偏航差 `wrap((last.yaw-first.yaw)-turn)`；非有限返回 `nullopt`。
- `ActiveScan::selectPair(views, angle, displacement)`：只复核最新曝光；有效视角要求 `ok && pose` 且
  全部分量有限；`|wrap(turn)| >= 0.44` 且 `|wrap(last.yaw-first.yaw)| >= 0.44`；
  `displacement`（若提供）必须返回有限 3 分量，否则跳过；归一化误差
  `max(|Δxy|/0.11, |Δz|/0.09, |Δyaw|/0.05) <= 1.0`；取最小误差，并列保留较小下标。`views<2`/
  最新视角无效/全拒返回 `nullopt`；空 `angle` 回调抛 `std::invalid_argument`。
- `PoseContinuity`：`poseDelta/fromLocal` 实现旧局部→参考平面变换（yaw 在 `fromLocal` 输出时 wrap）；
  `plausiblePoseStep`（`0<dt<=0.34`、`|Δpos|<=0.03+speed*dt`、`|wrap(Δyaw)|<=0.02+spin*dt`，默认
  `speed=5.5 m/s`、`spin=2.25 rad/s`）；`canRelockFromHold`（`before` 存在、`0<age<=8`、
  `anchorAge<=0.75`、`0.08<=dt<=0.35`、`|Δpos|<0.35*dt`、`|wrap(Δyaw)|<0.25*dt`）。
- `EchoProjector(raysBodyFlu, offsetBodyFluM)`：16×16/32×32 row-major 射线（按 1 m 前轴深度缩放，
  长度 `>= 1-1e-6`）。`decodeDepth`：编码 `slant_mm/axial_mm/axial_m`；mm 编码 `>=65535` 无效；
  `validMask` 全 0 拒绝；无有效区且 `noReturnConfirmed=false` → `NoValidMeasurement`；无效区返回 `+inf`。
  `project`：高度带 `|Δz| < 0.165 m`；航向走廊横向 `<0.14 m`；同时提供 `velocity+target` 且目标
  距离 `>0.01 m` 时改用目标/速度走廊（库位低速 `<0.8 m/s` 半宽 0.116 m，否则
  `0.14+0.05*clamp((v-0.8)/1.4,0,1)`；速度 `>0.35` 时加惯性前冲路径
  `min(length, 0.25v+v²/7.2+0.28)`）；首/末列回波带 `boundary=1`。旋转矩阵要求有限、正交、右手
  （容差 `1e-5`）；`velocity/target` 只给一个视为 `InvalidConfiguration`。

## 6. 与旧实现的语义差异（明确列出）

1. **簇处理顺序**：旧实现按 `cv2.connectedComponents` 标签顺序遍历簇（OpenCV 内部实现决定，非空间顺序）；
   C++ 按“最小 7 cm 栅格 `(cellX,cellY)` 字典序”确定性排序。分组成员与旧 Chebyshev<=3 单链接完全一致
   （已用 5000 组随机像素与旧 OpenCV 对照），但同帧多簇的航迹 ID/竞争顺序可能与旧不同；单簇与
   金样场景一致。
2. **查询时过期**：旧 `predict` 只在 `update` 修剪过期航迹；本实现 `predict`/`trackSnapshots` 在查询时
   也按 1.6 s/0.13 s 生命周期过滤，避免无新帧时返回已过期障碍。
3. **失败原子性**：旧 `update` 先修剪再处理且不校验非有限/时间回退；本实现先校验、在副本上处理，
   任一错误不提交（不修剪、不推进时间、不推进 ID）。
4. **边界/图形**：不依赖 OpenCV（dilate/connectedComponents、fillConvexPoly）、scipy cKDTree、numpy。
   旧 `crossSection` 的 CAD 投影与 `energySweep` 固定场地几何未迁入，改由调用方提供静态表面点。
5. **采样时刻**：`FlightRuntime` 按 TMF 的 `sampleTime` 从同一代导航历史取位姿，配对后调用 `EchoProjector`。
   见 [TMF 位姿与投影](../../perception/tof/README.md#姿态选择与投影)。
6. **单侧走廊输入**：旧 `project` 仅当 velocity 与 target 同时非 None 才用目标走廊，单侧时静默退回
   航向走廊；本实现将单侧视为 `InvalidConfiguration` 显式拒绝。
7. **投影旋转校验**：旧接受任意矩阵；本实现要求有限、正交、det≈+1（保守拒绝坏姿态）。
8. **PoseContinuity 非有限**：旧 `canRelock` 对 `anchorAge=NaN` 会因 `NaN > 0.75` 为假而漏过；本实现
   非有限一律返回 false（保守）。`plausiblePoseStep` 同样。
9. **ActiveScan**：`_pose` 旧检查传入向量的全部有限分量；新 `ActiveScanPose` 固定 6 分量并检查
   pos/yaw/pitch/roll 全部有限；其余门限/误差/排序一致。
10. **样本 clipped 位**：旧 samples 仅 `(stamp, cells)`；本实现样本附带 `clipped` 供占用栅格保留边缘语义，
    不改变旧数值逻辑。

## 7. 未迁移 / 后续可继续

- `rmuc2027_dynamic.py` 的 `crossSection`（arena CAD 三角面截面）、`energySweep`（旧场地转盘扫掠常量）、
  `OnlinePlanner` 绕行/重规划/重试状态机：静态面由调用方提供；绕行状态机属 A3 `navigation/planning`。
- `perception/rmuc2027_tof_input.py` 的 `TofInput` 采集历史/姿态插值/`consume` 与控制器 tick。
- `rmuc2027_track.py` 的图像/CAD 依赖部分（`radiansPose` 的 OpenVINS 回放、`EdgeMap`、`competingYaw`、
  `relockEvidence`、`validFix`、`firstState`/`replay`）：需视觉/边缘配准与回放数据，属视觉/失锁检索阻塞项。
- `rmuc2027_active_scan.py` 与 `cold_flight`/`global`/`relock` 的状态机（依赖全局检索图像/特征与
  任务状态）：本目录只迁 `difference/selectPair` 纯数学。
- 真实 TMF 发布端、标定与时钟同步仍待台架验证。

## 8. 金样与验证

旧 Python 可运行（`companion/ros2_ws/.venv/bin/python`：numpy 1.26.4、scipy 1.11.4、cv2 4.6.0；
裸系统 Python 的 cv2 因 numpy 2.x ABI 不兼容不可用）。金样在 WSL 内用旧模块真实输出生成；
测试文件中各断言上方注释标明旧场景/输出。复现思路：

```bash
cd /home/waterc/workspace/Boom_Birds/companion/ros2_ws/flight
../.venv/bin/python - <<'PY'
import numpy as np
from navigation.rmuc2027_echo_map import EchoMap
a = EchoMap(np.array([[1., 1.]]))
a.update(0., np.zeros(2), np.array([[1., 0.], [1.01, .02], [1., .14]]))
print(a.tracks[0]['center'], a.tracks[0]['hit'], a.tracks[0]['cells'])
PY
```

旧 Python 相关基线（本机实测）：`test_rmuc2027_dynamic.py -k "track_and_expiry or clipped_face"` 2 passed；
`test_rmuc2027_sparse.py -k "confirmation_and_long_range_grid or no_single_frame or sparse_motion"` 5 passed；
`test_rmuc2027_active_scan.py -k "pair_crosses_pi or bad_sensors"` 7 passed；`test_rmuc2027_tof_input.py` 16 passed；
`test_rmuc2027_track.py -k "pose_jump or reject_drift_and_loss_in_motion or epoch_change_and_yaw_wrap"` 3 passed。
另外用 5000 组随机像素验证了 C++ 分组规则与旧 OpenCV `dilate+connectedComponents` 成员完全一致，
5000 组随机 `np.arange` 验证了预测网格点数规则（值差最大 `3.9e-14`）。

C++ 模块级验证（共享 Debug 构建）：
```bash
flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build --target unit_NavMappingTest -j2
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build/tests/unit_NavMappingTest
```
2026-12-29 实测：`26 tests from 1 test suite`，`[ PASSED ] 26 tests`，退出码 0（无 ROS/设备/构建矩阵）。
