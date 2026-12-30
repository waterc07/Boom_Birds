# onboard/src/perception/tof：TMF8829 几何、解码与前进走廊守卫

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程；实现文件为
`Tmf8829Geometry.{hpp,cpp}`、`Tmf8829Processor.{hpp,cpp}`、`ForwardGuard.{hpp,cpp}`，
真实输入契约 `TmfInputContract.hpp`（header-only inline），
测试为 `onboard/src/tests/unit/TmfTest.cpp`、`TmfContractTest.cpp` 与 `onboard/src/tests/unit/ForwardGuardTest.cpp`。
本模块只做纯计算：不订阅 ROS、不访问设备、不启动线程、不写日志、不授予输出权限。
命名空间为 `boomBirds`；配置类型来自 `onboard/config/{SensorConfig,AlgorithmConfig}.hpp`。
真实 ROS 输入桥在 `onboard/{src,inc}/hal/ros2/TmfRosInputBridge.*`，契约文档见
[`onboard/src/hal/ros2/TMF_INPUT_CONTRACT.md`](../../hal/ros2/TMF_INPUT_CONTRACT.md)。

旧实现对照：

- 几何与分区顺序：`companion/ros2_ws/flight/perception/rmuc2027_tmf8829.py` 的 `FOV_DEG`、`Sensor`；
- 解码、输入时效与投影：`companion/ros2_ws/flight/perception/rmuc2027_tof_input.py` 的 `TofFrame`、`TofInput._depth`、`project`；
- 走廊触发规则：`companion/ros2_ws/flight/navigation/rmuc2027_avoid.py` 的 `Avoidance.tick` 与 `modeLimit`/`cruise_limit`；
- 旧测试：`flight/test/test_rmuc2027_tof_input.py`、`test_rmuc2027_tmf8829.py`。

## 文件清单

| 路径 | 用途 |
| --- | --- |
| `Tmf8829Geometry.hpp/.cpp` | 16/32 分区几何、FOV 推导、每区射线/单位射线/轴向因子、最大斜距、光心安装偏移 |
| `Tmf8829Processor.hpp/.cpp` | `Tmf8829Processor::process` 解码原始帧；`classifyTmfInput` 输入时效/新帧分类 |
| `ForwardGuard.hpp/.cpp` | `ForwardGuard::evaluate` 投影、走廊筛选、停机距离与安全状态输出 |
| `TmfInputContract.hpp` | 真实 ROS 输入的纯逻辑契约（旧 16UC1 兼容 / `tmf8829_v1` 原子包 / `TmfInputGate` 逐源时序门；header-only，非 ROS 可测） |
| `onboard/inc/hal/ros2/TmfRosInputBridge.hpp`、`onboard/src/hal/ros2/TmfRosInputBridge.cpp` | ROS Image → 契约分派 + 逐源 gate（B1 新增） |
| `onboard/src/tests/unit/TmfTest.cpp` | 几何/解码/输入分类测试（14 项） |
| `onboard/src/tests/unit/TmfContractTest.cpp` | 真实数据契约/时序门/仿真语义/Guard 链路测试（11 项） |
| `onboard/src/tests/unit/ForwardGuardTest.cpp` | 投影/姿态/走廊/状态测试（23 项） |

`onboard/CMakeLists.txt` 以 `perception/tof/*.cpp` 收集本模块源文件，`onboard/tests/CMakeLists.txt` 以
`unit/*.cpp` 收集测试；本任务未修改任何 CMake 文件。

## 数据流与使用顺序

~~~cpp
const config::TmfConfig& tmf = appConfig.sensor.tmf;
const config::TofMountConfig& mount = appConfig.sensor.tofMount;

Tmf8829Geometry geometry(tmf, mount);            // 缺失 offset 会抛 std::invalid_argument
Tmf8829Processor processor(tmf);                 // 或 Tmf8829Processor(geometry)
ForwardGuard guard(appConfig.algorithm.guard, geometry, appConfig.algorithm.timing.tmfFreshness);

TmfObservation observation = processor.process(rawFrame);   // 结构错误抛 std::invalid_argument
TmfInputState inputState = classifyTmfInput(observation, hasNewFrame, now, freshness);
ForwardGuardResult result = guard.evaluate(observation, navigation, telemetry, missionReference, now, hasNewFrame);
~~~

`FlightRuntime` 已按上述方式接入：`Tmf8829Geometry(tmf, *tofMount.offsetBodyFluM)`、`Tmf8829Processor(tmf)`、
`ForwardGuard(guard, geometry, timing.tmfFreshness)`；解码异常计为 malformed 帧，Guard 的
`Obstacle`/`InvalidData`/`Stale` 作为阻塞状态。

## 真实 ROS 输入契约与桥接（B1）

旧真实路径只有 `/boom_birds/tmf_slant_mm` 的 `16UC1` 斜距图（无逐区有效位、无 `noReturnConfirmed`、无编码/量程/标定版本），
旧仓库没有真实 TMF 发布端/驱动/MCU 协议。B1 保留旧路径语义（保守 fail-closed：mask 空、noReturn=false，全零帧由
Processor 判 `InvalidMeasurement`），并新增原子化 `tmf8829_v1` 契约（`sensor_msgs/Image`，encoding=`tmf8829_v1`）：三编码、
逐区 mask、显式 noReturn、最大斜距量程、源序号、标定版本与精确长度/越界/非有限/缺区校验；逐源 `TmfInputGate` 拒绝重复/回退
`sampleTime` 或 `sequence`、旧 epoch 与无效 header。桥的完整字节布局、语义表、拒绝原因与接入方式见
[`onboard/src/hal/ros2/TMF_INPUT_CONTRACT.md`](../../hal/ros2/TMF_INPUT_CONTRACT.md)；当前实际入口为 `Ros2MavrosBridge`
（`tmfRawTopic` 默认 `/boom_birds/tmf_raw`，与旧 `tmfTopic` 共用按 encoding 分派的 TMF 回调），accepted 帧仍经既有
`OnboardDriver` handler 写入 `FlightRuntime::submitTmf` 输入队列。

> 状态：真实 TMF 驱动/发布端/硬件仍不存在，软件契约与合成帧已验证，**未上机验证**；旧 `src/hal/ros2/README.md` 的 TMF 小节
> 未在本任务修改，以 `TMF_INPUT_CONTRACT.md` 为准。

## Tmf8829Geometry

- 构造：`Tmf8829Geometry(const config::TmfConfig&)`（偏移缺省零）、
  `Tmf8829Geometry(const config::TmfConfig&, const Vec3& offsetBodyFluM)`、
  `Tmf8829Geometry(const config::TmfConfig&, const config::TofMountConfig&)`。
  `TofMountConfig.offsetBodyFluM` 为空时抛 `std::invalid_argument`，不补默认值；实机入口必须来自标定。
- 分区：`zonesPerSide` 仅支持 16 或 32，其他抛 `std::invalid_argument`（消息包含 `zonesPerSide`）。
- FOV：由 `fovDiagonalDeg` 与 `aspectRatio` 推导。设半对角正切 `t = tan(fovDiagonalDeg/2)`：
  `tanHalfHorizontal = aspectRatio * t / sqrt(1 + aspectRatio^2)`，
  `tanHalfVertical = t / sqrt(1 + aspectRatio^2)`。
  默认 80°、4:3 时即旧 `FOV_DEG` 的 `tan(half) = [0.8, 0.6] * tan(40°)`（约 67.38° × 53.13°）。
- 射线：`grid(i) = ((N-1)/2 - i)/(N/2) = (N-1-2i)/N`，
  `ray(row, col) = (1, grid(col) * tanHalfHorizontal, grid(row) * tanHalfVertical)`，即 1 m 前轴深度处的 FLU 方向。
  `row 0` 在上（+z）、`row N-1` 在下；`col 0` 在左（+y）、`col N-1` 在右；按 row-major 存储，
  `index(row, col) = row * zonesPerSide + col`。
- `unitRays[i] = rays[i] / |rays[i]|`；`axialFactor[i] = 1 / |rays[i]| = unitRays[i].x()`；
  因此斜距(米) × `axialFactor` = 前轴深度(米)。`axialFactor <= 1`，中心和 32×32 模式更接近 1。
- `maxSlantRangeM()`：16×16 取 `config.maxSlantRange16M`（默认 5.0 m），32×32 取 `config.maxSlantRangeM`（默认 2.3 m）。
  本模块不解码量程截断，最大斜距只作为几何元数据供上游/日志使用（与旧 `modeParams` 一致）。
- 安装偏移 `offsetBodyFluM()` 为机体系 FLU 光心偏移（米），仅投影使用；`TmfConfig` 本身不含偏移。
- 校验：`zonesPerSide`、`fovDiagonalDeg∈(0,180)`、`aspectRatio>0`、两种最大斜距 >0 且有限、偏移各分量有限；
  违反抛 `std::invalid_argument`，消息给出字段名。

## Tmf8829Processor 与 classifyTmfInput

`Tmf8829Processor(const config::TmfConfig&)` 校验配置 `zonesPerSide∈{16,32}` 并预构建 16/32 两套轴向因子；
`process(frame)` 按帧的 `zonesPerSide` 选择轴向因子，因此一个实例可解码 16 或 32 帧（不要求等于配置中的模式）。
也可用 `Tmf8829Processor(const Tmf8829Geometry&)` 从已有几何取 FOV 配置。`process` 无跨帧状态，`const` 可重入。

结构校验（失败抛 `std::invalid_argument`，消息含字段名；不修改输入）：

| 检查 | 失败条件 |
| --- | --- |
| `zonesPerSide` | 不是 16 或 32 |
| `encoding` | 不是 `SlantMillimeters` / `AxialMillimeters` / `AxialMeters`（例如越界强转值） |
| `encodedValues` 长度 | `size() != zonesPerSide^2`（空向量同样拒绝） |
| `zoneValidMask` 长度 | 非空且 `size() != zonesPerSide^2`（空表示来源未提供逐区有效位） |

分区状态判定（严格按 `TmfTypes.hpp` 注释与旧 `_depth`/`TofFrame` 规则）：

| 条件 | 分区状态 | `axialDepthM` |
| --- | --- | --- |
| 非空 mask 且 `mask[i] == 0` | `Invalid`（掩码污染，不因值为 0 而当无回波） | NaN |
| `encodedValues[i]` 为 NaN/inf，或 ≤0 的负值 | `Invalid`（非有限/越界污染） | NaN |
| `encodedValues[i] == 0`，mask 通过，且 `noReturnConfirmed == true` | `ConfirmedNoTarget` | NaN |
| `encodedValues[i] == 0`，mask 通过，但 `noReturnConfirmed == false` | `Invalid`（未确认的零不得当空） | NaN |
| 有限、>0、mask 通过；mm 编码还要求 `< 65535` | `Target` | 前轴深度（见下） |

编码换算：

| `TmfEncoding` | 有效回波条件 | `axialDepthM` |
| --- | --- | --- |
| `SlantMillimeters`（`slant_mm`，uint16） | 有限、`0 < v < 65535`、mask 通过 | `v * 0.001 * axialFactor[i]` |
| `AxialMillimeters`（`axial_mm`，uint16） | 有限、`0 < v < 65535`、mask 通过 | `v * 0.001`（不再乘轴向因子） |
| `AxialMeters`（`axial_m`，float） | 有限、`v > 0`、mask 通过 | `v`（直接采用） |

注意：65535 是 `TmfTypes.hpp` 为 uint16 原始编码定义的无效哨兵，因此只对 `slant_mm`/`axial_mm` 生效；
`axial_m` 为浮点编码，没有该哨兵，旧规则也不对 `axial_m` 做 `<65535` 截断（65.535 km 级读数在实机上不可能出现，
但语义上按有限正值处理）。非有限值不是结构错误，而是按分区记为 `Invalid`，用于识别“无效污染”。

帧级状态与计数：

- `validZoneCount > 0` -> `ValidMeasurements`（即使同时存在无效/无回波分区；有效回波优先，污染仍计入 `invalidZoneCount`）。
  `noReturnConfirmed=true` 同时存在有效回波时也按此规则报告 `ValidMeasurements`（任务接口明确规定 `validZoneCount>0` 优先），
  不把来源冲突当作结构错误；`validZoneCount`/`noTargetZoneCount`/`zoneStates` 保留冲突证据供上层诊断。
- 否则，仅当 `noReturnConfirmed == true` 且 `invalidZoneCount == 0` 且 `noTargetZoneCount == zonesPerSide^2`
  -> `ConfirmedNoTarget`。
- 其他一切情况（含全零但未确认、全零且 mask 全 0、noReturn 确认但含 65535/NaN/inf/负值/掩码无效）-> `InvalidMeasurement`。
- `zoneStates` 每区一个 `TmfZoneState`；`validZoneCount + noTargetZoneCount + invalidZoneCount == zonesPerSide^2`。
- `axialDepthM` 长度恒为 `zonesPerSide^2`，非 `Target` 分区为 NaN；原始 `raw`、`header`、`sourceEncoding`、
  `sourceKind`、`calibrationVersion`（含空串）全部原样保留，`raw` 是独立拷贝。
- 输出 `header` 来自 `raw.header`；`receiveTime`/`publishTime` 等由运行时代码按需填充（`FlightRuntime` 会补 `publishTime`）。

`classifyTmfInput(observation, hasNewFrame, now, freshness)` 为无状态函数，顺序固定：

1. `age = now - observation.header.sampleTime`；`age < 0` 或 `age > freshness` -> `Stale`（恰好等于 `freshness` 仍新鲜）；
2. 否则 `hasNewFrame == false` -> `NoNewData`；
3. 否则按 `observation.status` 映射 `ValidMeasurements` / `ConfirmedNoTarget` / `InvalidMeasurement`。

年龄判断先于 `NoNewData`：长时间无新帧但旧帧仍在时先变 `Stale`；未来时间戳（负年龄）也直接 `Stale`。
年龄判断后检查 `header.valid=false` -> `InvalidMeasurement`（旧 epoch 等由 `FlightRuntime` 入口拒绝/失效）；`freshness` 为负时任何年龄都被判 `Stale`。

## ForwardGuard

构造：`ForwardGuard(config::ForwardGuardConfig, Tmf8829Geometry, Duration tmfFreshness = milliseconds(200))`。
`tmfFreshness` 缺省 200 ms，与旧硬编码 0.2 s 和 `FlightTimingConfig.tmfFreshness` 默认值一致；运行时传入
`algorithm.timing.tmfFreshness`。`evaluate` 为 `const`、无状态，可在控制线程逐周期调用。

输入约定：

- `navigation`：`positionEnuM`、`velocityEnuMps`、`yawEnuRad`、`attitudeBodyFluToWorldEnu`、`header.valid`；
- `telemetry`：`attitudeBodyFluToWorldEnu`、`header.valid`；
- `missionReference`：只使用 `targetPositionEnuM` 作为当前航段目标（ENU，米）和 `docking` 标志（库位/返航降落阶段，目标=home）；
  `targetVelocityEnuMps` 不使用（旧 `project` 的速度取 `nav.vel[:2]`）。`MissionManager` 在任务未激活时返回 `header.valid=false` 且目标为零的参考，此时 Guard
  视为“无目标参考”，退回沿 `nav.yawEnuRad` 的航向走廊，避免把原点当作目标；为兼容只填目标的调用方，`header.valid=false`
  但目标非零时仍按该目标计算；目标非有限（无论 `header.valid`）时返回 `InvalidData`/`invalid_mission_reference`；
- `observation`：使用 `status`、`zoneStates` 与 `axialDepthM`；要求 `zonesPerSide`、`axialDepthM.size()` 与几何一致，
  `zoneStates.size() == zoneCount`，且 `valid+noTarget+invalid == zoneCount` 并与 `zoneStates` 逐项一致，否则 `InvalidData`/
  `observation_geometry_mismatch`、`observation_zone_state_mismatch`、`observation_zone_count_mismatch`、
  `observation_zone_state_count_mismatch`；仅 `zoneStates[i] == Target` 的分区按 `axialDepthM` 投影（目标深度非有限/非正 ->
  `observation_target_depth_invalid`）；`ConfirmedNoTarget` 分区正常跳过；
- 所有判定使用传入的 `now` 与 `tmfFreshness`，不读取系统时钟。

### 姿态选择与投影

1. `FlightRuntime` 将最近 64 条导航样本交给 `tmfCapturePose`。精确命中直接取值，否则要求相邻样本间隔 ≤100 ms，
   位置和速度线性插值，四元数球面插值，航向走最短角。只查同一 epoch、坐标系重置代次、来源和会话的连续有效样本。
   `evaluateAtCapture` 没有匹配位姿时将有回波的帧判为 `InvalidData/missing_capture_pose`，后续周期可在新鲜窗口内重新配对。
   同步接口 `evaluate` 仍优先使用遥测姿态，缺失时用导航姿态。
2. 局部点：`local = geometry.rays[i] * axialDepthM[i] + geometry.offsetBodyFluM()`（机体 FLU）。
3. 相对当前飞机的位移为 `delta = capture.positionEnuM - navigation.positionEnuM + R_capture * local`。无效区走廊扫描也应用此变换。
4. 高度带：`|delta.z| < verticalHalfHeightM`，超出即丢弃。
5. 水平位移 `d = delta.xy`；水平速度 `speed = |navigation.velocityEnuMps.xy|`（2D 范数）。
6. 航向：`forward = (cos(nav.yawEnuRad), sin(nav.yawEnuRad))`，`left = (-forward.y, forward.x)`。

### 走廊 lane

- 目标距离 `targetLength = |targetPositionEnuM.xy - navigation.positionEnuM.xy|`。
  `targetLength > 0.01 m` 时使用目标/速度走廊（旧 `project` 的目标分支）；否则退回沿 `nav.yawEnuRad` 的静态航向走廊。
- 普通宽度：`laneHalfWidthM + laneWidthSlope * clamp((speed - dockingSpeedThresholdMps) / laneWidthSpeedSpanMps, 0, 1)`。
  低速（≤ 阈值）即 `laneHalfWidthM`；高速最多展开到 `laneHalfWidthM + laneWidthSlope`。
- 库位窄走廊：仅当 `missionReference.docking == true`（`MissionManager` 只在 Landing/WaitDisarm 且目标≈home 时置位，对应旧
  “目标是 home 且距 home < 1.35 m”）并且 `targetLength < dockingRadiusM`、`speed < dockingSpeedThresholdMps` 时，宽度取
  `dockingHalfWidthM`（默认 0.116 m）；普通近距航点（`docking=false`）保持普通宽度 0.14 m 及速度展开。速度达到
  `dockingSpeedThresholdMps` 后恢复普通宽度。
- 目标路径：`axis = goal / targetLength`，`span = targetLength`；`along = d·axis`，
  `cross = |d - clamp(along, 0, span) * axis|`，`lane |= along > 0 && hypot(cross, delta.z) < laneWidth`。
- 速度路径：`speed > minSpeedForDynamicLaneMps` 时追加 `axis = velocity.xy / speed`，
  `span = requiredStopDistanceM + minLaneLengthM`（不按目标距离截断，保证近目标时速度方向上的障碍仍能被停机距离规则
  覆盖；对应旧 `0.25*v + v^2/7.2 + 0.28` 的制动前冲走廊，参数改为配置值）。
- 静态回退：`distance = d·forward`，`lane = distance > 0 && hypot(d·left, delta.z) < laneHalfWidthM`（固定用普通半宽，
  与旧 `project` 一致；不应用库位宽度和速度展开）。
- lane 内距离：目标/速度走廊为水平欧氏距离 `|d|`；静态回退为沿航向纵向距离 `d·forward`（均与旧 `project` 返回的 `x` 一致）。

### 安全判定（按顺序）

| 条件 | `status` | 说明 |
| --- | --- | --- |
| `!config.enabled` | `Disabled` | 优先于一切输入状态；`inputState` 仍按 `classifyTmfInput` 填写；`lanePointCount=0`、`nearest` 为空；`reason=forward_guard_disabled` |
| `inputState == Stale` | `Stale` | 无论 `stopOnStaleTmf`：true -> `tmf_stale`，false -> `tmf_stale_not_stopping`；仍为阻塞状态，不返回 Clear/Obstacle |
| `inputState == InvalidMeasurement`，或 `NoNewData` 且持有帧状态为 `InvalidMeasurement` | `InvalidData` | 无论 `stopOnInvalidTmf`：true -> `invalid_measurement`，false -> `invalid_measurement_not_stopping`；绝不返回 Clear/NoTarget |
| `inputState == ConfirmedNoTarget`，或持有帧 `status == ConfirmedNoTarget`（含新鲜无新帧） | `NoTarget` | `reason=confirmed_no_target`；`nearest` 为空、`lanePointCount=0` |
| 有效帧（`ValidMeasurements`，含新鲜无新帧） | `Obstacle` / `Clear` / `InvalidData` | 先校验导航/目标/姿态/几何、有效覆盖与走廊未知分区；再投影并计算 lane；`nearest <= requiredStopDistanceM` 或 `nearest <= targetLength + laneHalfWidthM` -> `Obstacle`；否则 `Clear` |

**无效/未知不判空闲（F-02 修复，2026-12-29）**：

- 有效覆盖率 = `(validZoneCount + noTargetZoneCount) / zonesPerSide^2`；若 `< algorithm.guard.minimum_valid_zone_ratio`
  （默认 0.25，必须 `(0,1]`），返回 `InvalidData` / `insufficient_valid_zone_coverage`。`ConfirmedNoTarget` 帧不受影响。
- 即使覆盖率达到阈值，仍逐区检查 `zoneStates[i] == TmfZoneState::Invalid` 的分区：未知分区射线按 **0.05 m 步长**从近场扫到
  `max(requiredStopDistanceM + minLaneLengthM, targetLength + laneHalfWidthM)`（上限 50 m），若任一步落入当前走廊高度/横向范围，返回
  `InvalidData` / `invalid_zone_in_corridor`（G-02；修复了两点采样漏掉斜射线的问题）。已确认无目标（`ConfirmedNoTarget`）分区不是未知，不触发。
- 仍然保留 `ValidMeasurements` 语义：`validZoneCount > 0` 即有效帧；但 Guard 不再仅凭“有 1 个有效回波”就放行。
- **仿真/真实语义（G-01）**：仿真模型 `noReturnConfirmed = !anyDropout` —— 无丢区时，未命中分区的 0 是“确认无回波”，
  命中区为 Target、其余为 ConfirmedNoTarget，coverage 完整（**可出现在混合命中帧**）；存在任意丢区时 `false`，未命中 0 为未确认
  Invalid，由覆盖/走廊策略保守阻塞。**旧 16UC1 真实路径**仍清空 `zoneValidMask` 且固定 `noReturnConfirmed=false`，混合回波帧会
  coverage 不足并 fail-closed；**增强 `tmf8829_v1` 路径**可携带逐区 mask 与显式 `noReturnConfirmed`（仅来源置位，不由全零推断），
  因此无丢区的混合命中帧可像仿真一样达到 coverage=1.0；丢区仍为 Invalid 并触发覆盖/走廊保守阻塞。真实驱动/协议/标定仍缺，
  真实设备未验证，见 `onboard/src/hal/ros2/TMF_INPUT_CONTRACT.md`。
- `obstacle.yaml` 场景（2 m 盒体在 hover 0.8 m 目标航段 0.94 m 之外）现在 exit 0/Clear；它证明混合帧可解码与 Clear，
  **不演示**“障碍→Obstacle→停”。障碍在目标航段/停机距离内会判 `Obstacle`，任务被守卫保持（当前仿真在地面保持会被 auto-disarm 判失败，
  属 fail-closed；未作为通过用例）。

- 停机距离：`requiredStopDistanceM = speed * reactionTimeS + speed^2 / (2 * brakingDecelerationMps2) + stopMarginM`；
  速度 0 时为 `stopMarginM`（默认 0.15 m）。速度取 `navigation.velocityEnuMps` 的水平范数。
- 障碍条件：任一 lane 点距离 ≤ 停机距离，**或** 位于目标航段内（`nearest <= targetLength + laneHalfWidthM`）。
  目标在当前位置（`targetLength≈0`）时第二项即 `<= laneHalfWidthM`，与旧 `Avoidance` 的 `nearest > dist + 0.14` 放行条件一致；
  同时目标在附近时静态回退仍覆盖 0.14 m 内回波。两个条件都满足时 `reason=obstacle_within_stop_distance_and_target_leg`，
  仅停机距离时 `obstacle_within_stop_distance`，仅目标航段时 `obstacle_in_target_leg`。
- `NoNewData`（最新帧仍新鲜但本周期无新帧）：不直接当空闲，继续使用持有帧：有效帧照常投影 -> `Clear`/`Obstacle`；
  确认无目标 -> `NoTarget`；无效帧 -> `InvalidData`。`inputState` 始终为 `NoNewData`。
- 无效/过期/全零：`InvalidData`/`Stale` 绝不返回 `Clear`/`NoTarget`。`ForwardGuard` 直接 API 仍接受
  `stopOnInvalidTmf=false`/`stopOnStaleTmf=false`（只改 `reason` 含 `not_stopping`，状态不变），但 **ConfigLoader 对所有模式拒绝
  这两个键为 false**（`algorithm.guard.stop_on_invalid_tmf` 报错，fail-closed 不可关闭）；`FlightRuntime` 也始终将两者视为阻塞。
- 非输入类错误（导航位置/速度/yaw 非有限、目标非有限、姿态不可用、观测与几何不匹配）-> `InvalidData`，原因分别为
  `invalid_navigation_state`、`invalid_mission_reference`、`invalid_attitude`、`observation_geometry_mismatch`。
- `requiredStopDistanceM` 在未禁用且速度有限时按速度计算并随结果输出（即使 Stale/InvalidData/NoTarget 也便于日志）；
  禁用时同样按可用速度计算（速度无效为 0）；`Disabled` 不投影、不计 lane 点。

`ForwardGuardResult` 字段：`status`（`ForwardGuardStatus`，含 `Clear/NoTarget/Obstacle/InvalidData/Stale/Disabled`，
`ForwardGuardResult::Status` 为别名）、`inputState`、`nearestLaneDistanceM`（`std::optional<double>`）、
`requiredStopDistanceM`、`lanePointCount`、`reason`。`toString(ForwardGuardStatus)` 返回小写标签。

`ForwardGuard` 构造时校验：`verticalHalfHeightM`、`laneHalfWidthM`、`dockingHalfWidthM`、`laneWidthSpeedSpanMps`、
`brakingDecelerationMps2` 必须有限且 >0；`dockingRadiusM`、`dockingSpeedThresholdMps`、`laneWidthSlope`、
`minSpeedForDynamicLaneMps`、`reactionTimeS`、`stopMarginM`、`minLaneLengthM` 必须有限且 ≥0；`tmfFreshness` 必须 ≥0；
违反抛 `std::invalid_argument`。ConfigLoader 对这些字段的 YAML 范围更严格（如 `reaction_time_s>0`、`docking_half_width_m<=lane_half_width_m`），
运行时配置以 ConfigLoader 为准；Guard 的宽松下界允许单元测试构造 `reactionTimeS=0` 等边界。

## 与旧 Python 的对应与差异

- 分区顺序、FOV、`rays`/`axialFactor`、斜距→前轴换算、0/65535/NaN/mask 规则、`ConfirmedNoTarget` 仅由 `noReturn` 确认、
  `project` 的高度带与目标/速度/静态走廊、docking 宽度、停机距离参数、`nearest <= stop` / `nearest <= remaining + halfwidth`
  触发条件均按旧实现迁移；旧 `RangeNoise`、`Sensor` 对仿真世界的求交不在本模块范围内。
- `NavigationState` 已在 ENU 系，采样姿态取导航四元数，不再叠加旧 `nav.yawOffset`。当前航段目标、速度及制动距离仍按本控制周期计算。
- 回波地图使用采样时刻位置、姿态和速度。同一帧只在首次成功配对后更新一次。过期、无效、跨定位重置的回波不入图。
- 旧 `TofInput` 在无新帧时控制器保留上一帧 `nearest` 直到 0.2 s 后判 stale；新 Guard 在 `NoNewData` 时明确重算持有帧
  并保留 `Clear/NoTarget/Obstacle/InvalidData` 语义，不会因一次缺帧把障碍当空闲。
- 旧 `Avoidance.tick` 的绕行/制动状态机、`DetourRetry`、`minLaneLength` 巡航限速逻辑不在本模块；本模块只输出检查结果与
  停机距离。
- 旧 `_depth` 对“无有效回波且未确认”抛 `ValueError`；新 `process` 返回 `InvalidMeasurement` 观察值，由 Guard/上层阻止放行，
  结构错误才抛 `std::invalid_argument`。
- 旧 `docking` 由 `target≈home && |nav.pos-home|<1.35` 判定；新接口由 `MissionManager` 在 Landing/WaitDisarm 且目标≈home
  时置 `MissionReference.docking=true`，Guard 再叠加 `targetLength < dockingRadiusM`；普通近距航点不再误收窄。

## 数值容差与验证

测试容差：`TmfObservation::axialDepthM` 是 `float`（5 m 处约 5e-7 m 舍入），涉及米制距离的断言统一用 **1e-6 m**；
几何/三角/轴向因子等 `double` 量用 **1e-12**。测试不依赖 ROS、Gazebo、设备或系统时钟。

2026-12-29 在 WSL Ubuntu-24.04、g++ 13.3.0、Eigen 3.4.0、GTest 1.14.0 下，在仓库根用独立临时构建目录执行（未触碰正式构建树）：

~~~bash
g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic -Wshadow -I onboard -I /usr/include/eigen3 \
  -DBB_VEHICLE_ID=1 -DBB_PLATFORM_ID=1 \
  onboard/src/perception/tof/Tmf8829Geometry.cpp onboard/src/perception/tof/Tmf8829Processor.cpp \
  onboard/src/perception/tof/ForwardGuard.cpp \
  onboard/src/tests/unit/TmfTest.cpp onboard/src/tests/unit/ForwardGuardTest.cpp \
  -lgtest -lgtest_main -pthread -o "<tmp>/tmf_guard_test"
"<tmp>/tmf_guard_test" --gtest_color=no
~~~

结果（既有 tof 套件）：`TmfTest` 14 项 + `ForwardGuardTest` **23 项**全部通过；CMake 构建 `unit_ForwardGuardTest` 23/23、`unit_TmfTest` 14/14 通过
（见 `onboard/docs/VERIFICATION.md` 与批次证据）。新增覆盖：稀疏 1/1024 帧、最小覆盖边界、走廊未知阻塞（含 G-02 斜射线）、
计数/状态不一致、docking 正反例、processor 混合帧 `noReturnConfirmed=true` 与未确认零的对比。

B1 新增（2026-12-29）：`TmfContractTest` **11/11** 在独立 g++ 构建与共享 Debug `unit_TmfContractTest` 均通过；
`build-ros` 目标 `integration_ros2_bridge_smoke` 构建成功，独立 DDS domain 193 下 `Ros2BridgeSmoke PASS`；
临时 ROS 适配层测试直接以 `sensor_msgs/Image` 调用 `TmfRosInputBridge::acceptImage` 验证 `tmf8829_v1`/旧 16UC1 分派、
gate 与拒绝路径：`TMF_ROS_ADAPTER_TEST PASS`；临时 raw-topic 端到端环回（独立 DDS domain 194）发布 `tmf8829_v1` 经
`Ros2MavrosBridge` 订阅到 handler，验证字段、重放拒绝与下一帧接受：`TMF_RAW_SMOKE PASS`（临时目录，不落库）。
契约/字节布局/失败原因见 `onboard/src/hal/ros2/TMF_INPUT_CONTRACT.md`。

覆盖摘要：

| 测试套件 | 覆盖 |
| --- | --- |
| `TmfTest` | FOV=80°/4:3 与自定义 90°/2:1 推导；16/32 射线方向、row0 上/col0 左、180° 对称、`x=1`、单位化、`axialFactor=1/|ray|`、最大斜距；offset 构造/缺失/非有限与非法配置；三种编码、轴向因子是否施加、mask、65535/NaN/inf/负值/0；全零未确认、noReturn 确认、65535/NaN/掩码污染、有效回波优先；结构错误异常；单实例 16/32；raw/标定/元数据保留；`classifyTmfInput` 年龄边界/未来时间/NoNewData/状态映射 |
| `TmfContractTest` | 旧 16UC1 原码/步长/元数据与拒绝；`tmf8829_v1` 三编码与元数据映射；契约轴向因子与 `Tmf8829Geometry` 交叉核对及量程边界；逐区 mask/noReturn（全零未确认、noReturn 全零、mask=0 丢区、混合帧、65535 哨兵）；缺区/截断/尾字节/magic/version/保留位/量程超限/非有限/负值/越界拒绝；`TmfInputGate` 重复/回退/旧 epoch/新 epoch 重置；解码后重放/回退/旧 epoch；仿真 noReturn 语义不回退（混合命中 coverage=1.0、丢区失败）；Guard 链路（Obstacle/Clear/NoTarget/InvalidData/insufficient coverage/invalid_zone_in_corridor） |
| `ForwardGuardTest` | identity 投影与目标航段；静态航向 yaw、停机距离、目标在当前位置；速度 0/1/2 m/s 停机距离公式与阈值；高度/横向过滤；telemetry 俯仰与 nav 滚转姿态补偿（当前姿态，无历史插值）；目标方向/yaw；速度前冲走廊超出目标距离仍按停机距离触发；docking 半径/速度阈值/窄走廊；确认无目标；无效帧即使携带近距深度也不放行；stale（边界、未来、优先级、stop flag）；NoNewData 持有帧；Disabled 优先级；未激活任务参考（invalid 零目标）回退航向走廊与非零目标兼容；processor→guard 端到端全零/确认无目标/有效回波；非法姿态/导航/目标/几何；非法配置与负 freshness |

## 未验证与限制

- 未连接任何 TMF8829 硬件、串口/MCU 驱动或真实 ROS 话题；`onboard` 工程当前没有 TMF 发布端，旧仓库也未发现 TMF 驱动/发布者。
  本模块只覆盖纯软件解码/几何/走廊逻辑；B1 的 `TmfRosInputBridge` + `tmf8829_v1` 已提供真实输入契约与合成消息验证，
  但不代表实机驱动/协议/量程/掩码/`noReturnConfirmed` 状态位、标定或时序验收。
- 80° 对角 FOV、4:3、2.3 m/5.0 m 量程、`cad_derived_unverified` 偏移仍是仿真/CAD 初值；真实器件标定后须更新配置/标定文件。
- 未验证 `ForwardGuard` 的 `missionReference.docking` 在真实任务/库位阶段与真实传感器下的取值；当前只有 `MissionManager` 单测与
  `WaypointMissionTest` 仿真覆盖 Landing/WaitDisarm；真实库位/机库协议未定义（Dock 来源 Unavailable）。
- `TmfCapturePoseTest`、`ForwardGuardTest` 和 `NavigationRuntimeTest` 覆盖单帧、插值、延迟配对、重置、超时。真实传感器与导航的时间同步尚待台架验证。
- 有效覆盖率阈值/走廊未知策略当前由确定性单测、SimulationSensorTest 混合帧单测与 obstacle 场景覆盖；真实 TMF 的每区无效/无回波语义未在硬件上验证。旧 16UC1 路径仍为保守 fail-closed；`tmf8829_v1` 契约已支持逐区 mask/显式 noReturn，但真实发布端缺失，真实 TMF 路径仍 BLOCKED。
- Guard 的 `minimum_valid_zone_ratio=0.25` 无实测覆盖率分布依据；仿真无丢区场景 coverage=1.0（96/1024 命中 + 其余确认无回波）；真实稀疏回波可能低于阈值而阻塞，需实测后调参/补逐区语义。
- TMF 帧的 epoch 与 sampleTime 单调性由 `FlightRuntime` 入口校验（`rejectedEpochInputs`/`rejectedOutOfOrderTmf`，旧 epoch 存储帧按
  Stale 处理），不在 `ForwardGuard` 内；见 `onboard/docs/VERIFICATION.md` 与 `FlightRuntimeBehaviorTest`。
- `ReplayClock` 仅支持 epoch=1 的录制；epoch>1 的回放事件当前会被 epoch 校验丢弃（已知兼容限制，见交付文档）。
- 旧 `Avoidance` 的绕行规划、`DetourRetry`、任务阶段闭锁与速度上限（`modeLimit`/`cruise_limit`）不在本模块；
  `ForwardGuardResult` 只给出阻塞类状态、最近距离和所需停机距离，不直接发送控制指令。
- `axial_m` 的 65535 语义按旧规则/`TmfTypes.hpp` 注释处理（无 uint16 哨兵）；若后续驱动定义为无效值，需要同步更新 README 与测试。
- 未更新 `docs/STATUS.md`/`docs/history`（不在本任务允许文件范围内）；当前状态由 lead 汇总。
