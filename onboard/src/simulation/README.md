# onboard/simulation — 仿真世界、机体、传感器与评价

本目录只服务仿真入口（`ApplicationMode::Simulation`）与离线测试，**不是正式业务模块**：

- `TruthState` 只允许 simulation 模块与 `SimulationEvaluator` 访问；业务模块不得包含/链接真值。
- 送往正式运行时的只有 `VehicleTelemetry`、`NavigationState`、`TmfRawFrame`（`SimulationPayload` 不含真值或场景内部状态，编译期 `static_assert` 已检查）。
- 仿真入口仍需遵守 `config/runtime/simulation.yaml` 的 `output.authorization=simulation_only` 与 `hardware_verified=false` 门限；本模块不授予真实输出权限。

## 文件与职责

| 文件 | 职责 |
| --- | --- |
| `SimulationTypes.hpp` | `SimulationConfig`、`TruthState`、`AxisAlignedBox`、`SimulatedEvent`（仅头文件）。 |
| `SimulationWorld.cpp` | 地面 + 轴对齐盒体几何：射线斜距、碰撞判定。 |
| `QuadrotorPlant.cpp` | 速度环简化四旋翼：解锁/offboard 状态、速度限加速、位置积分、落地、自动上锁、yaw。 |
| `Tmf8829SensorModel.cpp` | 从真值位姿按 `Tmf8829Geometry` 生成 TMF8829 原始分区帧。 |
| `SimulationSensorSuite.cpp` | 真值 → 遥测/导航/TMF 观测，加延迟、抖动、噪声与序列号。 |
| `SimulationEvaluator.cpp` | 飞行结束后基于真值统计碰撞、离地、落地、上锁、速度/高度/目标偏差与 summary。 |
| `SimulationScenario.hpp/.cpp` | 仿真场景 YAML（schema=1）加载/校验。 |
| `SimulationCommandSink.cpp`（`hal/simulation/`） | 将速度命令委托给 `QuadrotorPlant::applyCommand`。 |
| `RecordingCommandSink.cpp`（`hal/common/`） | 有界记录型 sink（drop-oldest），供 dry-run/replay 留证。 |
| `ReplayFormat.cpp`（`hal/replay/`） | `bb.replay.v1` JSONL 读写、录制器与校验。 |

真值只留在仿真与评价侧；`SimulationEvaluator` 不得被正式业务库链接/调用。

## 仿真假设（明确声明）

以下均为**仿真假设**，不代表实机标定/动力学/器件实测结果：

### 世界几何

- 地面为水平面 `z = groundHeightM`；障碍为轴对齐盒体（AABB）。无天花板/上界（`collides` 不设高度上限）。
- 射线方向按单位向量定义（实现仍会归一化），返回米制斜距；无交返回 `+inf`；起点在盒内或盒表面返回 `0`；地面交点仅在方向 `z < 0` 时有效，并与盒体取最近距离。
- `collides(position, radius)`：盒体按 `radius`（默认 0.08 m）向外膨胀后做闭区间判定（含边界）；`z < groundHeightM` 判触地，`z == groundHeightM`（正常落地/停放）不算碰撞；位置非有限按碰撞处理；`radius` 非有限或为负抛 `std::invalid_argument`。
- **TMF 只对障碍盒体求交，不把地面作为前向障碍**：`Tmf8829SensorModel` 调用 `SimulationWorld::traceSlantDistanceMBoxesOnly(origin, dir)`。这是仿真假设——真实 TMF8829 近地地面回波的处理尚未验证；旧仿真 home 高度约 2.14 m，等价于忽略近地地面回波。地面仍用于 `QuadrotorPlant` 落地与 `SimulationEvaluator`/`collides` 碰撞评价；原接口 `traceSlantDistanceM(origin, dir)` 保持含地面语义。
- 盒体尺寸必须有限且每轴 `> 0`，中心/地面高度必须有限；否则构造 `SimulationWorld` 抛 `std::invalid_argument`。

### QuadrotorPlant

- 速度指令模型：忽略重力、气动阻力、姿态动力学；机体 FLU→世界 ENU 姿态简化为 `rotationFromYaw(yaw)`（水平偏航旋转，无 roll/pitch）。无指令时速度保持（不会自由落体）。
- 命令接受条件（`applyCommand` 只记录原因，不抛异常）：
  - `header.valid == true`，purpose 合法，速度/加速度/yaw/yawRate 有限。
  - `header.sampleTime` 不得晚于 `truth().time`（**拒绝未来命令**）；`validUntil` 必须晚于 `sampleTime` 且晚于当前 `truth().time`；`sampleTime` 相对当前时间超过 250 ms 的旧样本拒绝。
  - `Prestream`：速度必须为零；任何状态下可接受，并作为零目标。
  - `Flight`：仅当 `armed && offboard` 为真时可接受，作为目标速度；`yawRequired` 时同时更新目标 yaw。
  - 接受时清空 `lastCommandRejectReason()`、递增 `acceptedCommandCount()` 并写入有界命令历史；拒绝时写入原因且不改目标/历史。
- 命令历史最多保留最近 **256** 条（`commandHistory()`，记录接受时的 `truth().time`）。
- 调用顺序约定：每个仿真 tick 先 `plant.stepTo(now)`，再采样/运行运行时，使命令 `sampleTime <= plant 当前时间`；否则会被当作未来命令拒绝。
- 自动解锁：连续 prestream 流自首次 prestream 起累计；相邻命令间隔 `> 200 ms` 视为断流并重新计时；累计达到 `autoArmPrestream` 后若 `autoArmAfterPrestream` 为真则置 `armed=true, offboard=true`。`autoArmAfterPrestream=false` 时不自动解锁（可由初始真值或外部流程提供 armed/offboard）。
- 过期/断流：存在已接受命令时，若当前时间超过 `validUntil` 或距最后接受命令 `> 250 ms`，目标速度清零（按加速度上限制动）、`hasCommand_=false`、`staleCommandCount()` 仅递增一次，并写入拒绝原因。该超时也适用于 prestream。
- 时间倒退：`stepTo(now)` 若 `now` 早于上次步进时刻，拒绝并记录原因，所有状态（时间/位置/速度/stale 计数等）保持不变。
- 运动积分：速度向量按 `|Δv| <= maxPlantAccelerationMps2 * dt` 向目标速度限幅跟踪；随后 `position += velocity * dt`（半隐式欧拉，每 `stepTo` 一次）；`z` 不低于地面且向下速度分量触地归零。位置积分使用限幅后的速度，较大 `dt` 不细分子步。
- 偏航：以固定最大角速度 **1.5 rad/s** 朝目标 yaw 跟踪（不是实机辨识值）；`wrapAngleRad` 归一化；姿态始终由 yaw 得到。
- 落地判定：`z <= ground + 0.03 m`、目标 vz `<= 0.03 m/s`、实际 vz `<= 0.05 m/s` 时吸附到地面：`z=ground`、速度清零、`landed=true`，并清零目标速度；之后未指令爬升时保持落地。`z > ground + 0.12 m` 时 `landed=false`。`landed` 状态由 plant 维护，构造时也会按该阈值校正。
- 自动上锁：落地且 `armed || offboard`、且未处于指令爬升（目标 vz `> 0.03`）时，连续落地计时；达到 `autoDisarmAfterLanding` 后置 `armed=false, offboard=false`，清空目标速度、活动命令与 prestream 累计。计时在离地/指令爬升时重置。`autoDisarmAfterLanding=0` 表示首次落地步立即上锁。
- prestream 自动解锁与落地自动上锁是两套独立状态：上锁后若 prestream 再次连续满足条件可重新解锁（默认配置）。
- 配置校验：`groundHeightM` 有限；`maxPlantAccelerationMps2 > 0` 且有限；`autoArmPrestream`、`autoDisarmAfterLanding` 非负；否则构造抛 `std::invalid_argument`。初始位置/速度/yaw 必须有限。

### Tmf8829SensorModel

- 几何来自 `Tmf8829Geometry(config, offsetBodyFluM)`（每区单位射线/轴向因子/FOV/分区数 16 或 32）；`eye = truth.positionEnuM + R * offset`，`ray = R * unitRay`，`R = truth.attitudeBodyFluToWorldEnu`。调用方须保证 attitude 与 yaw 一致（Plant 生成的真值总是如此）。
- 每区对盒体求交（忽略地面，见上）。仅当 `slant <= geometry.maxSlantRangeM()`（16 区用 `maxSlantRange16M`，32 区用 `maxSlantRangeM`）且有限时视为命中；无交点或超量程为无回波。
- 噪声（`noiseEnabled=true`）：命中区斜距加高斯噪声，`sigma_mm = 15 + 15 * clip(slant, 0, 2.3) / 2.3`（`clip` 到 [0, 2.3]；16 区也使用 2.3 参考，按需求固定）；`measuredSlant = max(0, slant + N(0,sigma_mm)*0.001)`。`noiseEnabled=false` 时数值精确四舍五入。
- 丢区（`tmfDropoutProbability`，在 [0,1]，**独立于 `noiseEnabled`**）：按均匀分布逐区判定；`0` 不抽签、`1` 全丢。
- 编码（`config.encoding`）：

| 情况 | `slant_mm` / `axial_mm` | `axial_m` | mask |
| --- | --- | --- | --- |
| 命中 | `round((slant 或 slant*axialFactor)*1000)`，clamp 到 [1, 65534] | `float(max(axialDepthM, 0.001))` | 1 |
| 无回波 / 超量程 | `0`（浮点值 `0.0f`） | `0.0f`（0 才表示无回波；NaN 仅表示无效污染/丢区） | 1 |
| 丢区 | `65535` | `NaN` | 0 |
| 真值位置/姿态非有限 | `65535` | `NaN` | 0 |

- `noReturnConfirmed = !anyDropout`（2026-12-29 语义修正，G-01）：无丢区时，未命中分区的 0 视为“确认无回波”（可出现在无命中或混合命中帧）；存在任意丢区时为 false，未命中区的 0 保持“未确认” -> Processor 计为 Invalid，由 Guard 覆盖/走廊策略保守阻塞。空盒体世界（含贴地）全部无回波、`noReturnConfirmed=true` -> `ConfirmedNoTarget`；有盒体命中但无丢区时，命中区为 `Target`、其余区为 `ConfirmedNoTarget`（coverage 完整）；`SimulationSensorTest` 有 `MixedEchoWithoutDropoutConfirmsZeroZonesForCoverage` 覆盖。`zoneValidMask` 总是输出完整 `zonesPerSide^2` 长度（0=无效/丢区，非 0=有效）。
  **与 ForwardGuard 交互**：无丢区混合命中帧可通过覆盖门，Guard 按走廊/停机距离判定；命中在目标航段/停机距离内 -> `Obstacle` 并保持（仿真中地面保持 1 s 后 Plant 自动上锁 -> `FAULT_LATCHED`，fail-closed），有丢区则覆盖可能不足/走廊未知阻塞。`obstacle.yaml` 的 2 m 盒体在 hover 0.8 m 目标航段外，默认运行 `Clear` 并完成（`integration_WaypointMissionTest.ObstacleScenarioKeepsMixedEchoFramesValidAndCompletes`），不演示“障碍→Obstacle 后停”。真实 ROS 桥仍 fail-closed（交付 §7-0）。
- 头字段：`sampleTime = receiveTime = publishTime = sampleTime`（延迟由 `SimulationSensorSuite` 填）；`valid=true`；`sourceKind=Simulated`；`header.epoch = truth.restartEpoch`；`sourceId=0`；`header.sequence` 使用传入 `sequence`（0 时用内部 `nextSequence_` 兜底）。`calibrationVersion` 单独使用模型时默认 `"simulated_tmf8829"`；`SimulationSensorSuite` 若配置了 `appConfig.sensor.tofMount.calibrationVersion` 则覆盖。
- 配置校验：`encoding` 必须为三种合法值；`tmfDropoutProbability` 有限且在 [0,1]；分区/FOV/量程/offset 由 `Tmf8829Geometry` 校验。非法构造抛 `std::invalid_argument`。

### SimulationSensorSuite

- 构造：需要 `appConfig`、`SimulationConfig`、`SimulationWorld`。TMF 安装偏移取 `appConfig.sensor.tofMount.offsetBodyFluM`，缺省按零偏移（仿真假设；真实配置由 `ConfigLoader` 强制标定文件）；`calibrationVersion` 为空时保留模型默认值。`world` 与两个配置对象须比 suite 长寿。
- 配置校验：位置/速度/yaw 噪声 sigma 有限且非负；`telemetryLatency`/`tmfLatency` 非负；`tmfJitterMs` 有限非负；`tmfDropoutProbability` 有限且在 [0,1]；否则抛 `std::invalid_argument`。
- `sampleTelemetryAndNavigation(truth, sampleTime, sequence)` 返回 2 个事件，顺序为 [VehicleTelemetry, NavigationState]：
  - 两者 `availableTime = sampleTime + telemetryLatency`；`header.sampleTime = sampleTime`；`header.receiveTime = header.publishTime = availableTime`；`valid=true`；`sourceId=0`；`sessionId=0`；`header.epoch = truth.restartEpoch`。
  - Telemetry：`attitudeBodyFluToWorldEnu = truth.attitude`（不注入噪声，允许的“truth”方案）；`linkConnected = true`；`armed/offboard/landed = truth`；`landedKnown = true`；`px4VelocityEstimateValid = true`；`px4RestartEpoch = truth.restartEpoch`；`frameResetEpoch = truth.frameResetEpoch`。
  - Navigation：`position/velocity/yaw` 在 `noiseEnabled=true` 时分别加独立高斯噪声（sigma 为 `navPositionSigmaM`/`navVelocitySigmaMps`/`navYawSigmaRad`，各轴独立；yaw 归一化）；`noiseEnabled=false` 时等于 truth；`attitudeBodyFluToWorldEnu = rotationFromYaw(noisyYaw)`；`frameResetEpoch = truth.frameResetEpoch`。
  - 序列号：传入非零 `sequence` 且大于该流当前计数器时沿用；否则用该流内部计数器递增（各流独立，从 1 起）。正常传入递增 tick 序号即可得到递增 header.sequence。
- `sampleTmf(truth, sampleTime, sequence)`：
  - 延迟 `tmfLatency + U(-tmfJitterMs, +tmfJitterMs)`（`tmfJitterMs == 0` 不抽签），并 clamp 到非负（抖动大于基准延迟时不会产生早于采样时刻的可用时间）；`availableTime = sampleTime + delay`；`header.sampleTime = sampleTime`；`header.receiveTime = header.publishTime = availableTime`；`header.valid=true`；`sourceKind=Simulated`；`header.epoch = truth.restartEpoch`。
  - 帧内容来自 `Tmf8829SensorModel`；`calibrationVersion` 用 `appConfig.sensor.tofMount.calibrationVersion`（非空时）覆盖。序列号规则同 telemetry/nav，TMF 独立计数；传给模型的 `sequence` 与 header 一致。
- payload 只含正式类型，不携带 `TruthState` 或场景内部状态。

### SimulationEvaluator

- 仅用于仿真的飞后评价；每 `record(truth, targetPositionEnuM, targetActive)` 累加：
  - `samples`；
  - `collisionSamples`：真值位置 `world.collides(position, 0.08)`（盒体膨胀 0.08 m；严格低于地面算触地，`z==ground` 不算）；
  - `maxSpeedMps = max |velocity|`；
  - `maxAltitudeM = max (z - groundHeightM)`（相对配置地面，初始 0）；
  - `maxPositionDeviationFromTargetM`：仅 `targetActive=true` 且坐标有限时累计最大 `|position - target|`；从未激活则为空；
  - `sawAirborne`（内部）：`z > ground + 0.12` 或 `truth.landed == false` 时置真；
  - `landedAfterFlight = sawAirborne && truth.landed`；`disarmedAtEnd = !truth.armed`（取最后一次 record 的状态；无样本时均为 false）。
- `finish()` 返回快照并生成 summary，可重复调用；summary 形如：
  `samples=… collisionSamples=… offlineSamples=… sawAirborne=… landedAfterFlight=… disarmedAtEnd=… maxSpeedMps=… maxAltitudeM=… maxPositionDeviationFromTargetM=…`（无目标偏差时为 none；浮点固定 6 位小数）。
- 评价器不参与任何业务控制；`groundHeightM` 由调用方与 `SimulationWorld` 保持一致。

`SimulationEvaluator::recordNavigation` 使用控制线程当期读到的导航样本，按 `sampleTime` 回填同一时钟和定位代次的真值行。
`simulation-summary.json` 的 `navigationTrack` 包含采样数、有效数、XY 均方根误差、XY/Z/航向误差 P95（米/度）。
`coverage` 与 `passRate` 分母均为控制周期数，前者计有效帧，后者计 XY 误差 ≤0.5 m 且航向误差 ≤5° 的帧。
仍在传感器延迟队列的末帧计未到达。同一帧重复读取只计一次，未观测到的数据不补零。该指标不参与任务成功判定。

## 命令 Sink

- `SimulationCommandSink`：`capabilities = {Simulation, supportsYaw=true, isRealHardware=false, supportsPrestream=true}`；`send()` 委托 `plant->applyCommand()`，仅当 `acceptedCommandCount()` 增加才返回 ok 并递增 `sentCount()`；plant 拒绝时返回 `Status::error(plant.lastCommandRejectReason())`（不改 sent 计数）；`close()` 后拒发（返回错误、不触碰 plant）；空 plant 构造抛 `std::invalid_argument`。非线程安全（由 OutputGate 串行调用）。
- `RecordingCommandSink`：线程安全（mutex）；容量 `capacity`，满时丢弃最旧并递增 `droppedCount()`，`sentCount()` 统计已接收发送；容量 0 时全部丢弃（仍计 sent/dropped）；`commands()` 返回拷贝；`close()` 后 `send()` 返回错误且不改计数；`close()` 幂等。

## 仿真场景 YAML（schema=1）

`SimulationScenario`：

```cpp
struct SimulationScenario {
    SimulationConfig simulation;
    std::vector<AxisAlignedBox> boxes;
};
SimulationScenario loadSimulationScenario(const std::filesystem::path& path);
```

- 错误类型 `SimulationScenarioError`（继承 `std::runtime_error`），message 含 `[file=...] [key=...]`。
- 顶层允许键：`schema`（必填，整数 1）、`name`、`duration_s`、`world`、`sensor`；未给出的字段沿用 `SimulationConfig` 默认值（`schema: 1` 即最小合法文件）。
- 重复键、未知键（任何层级）、类型错误、非有限数、空名称、尺寸 `<= 0` 均拒绝。

```yaml
schema: 1
name: hover                 # 非空字符串；写入 simulation.scenarioName
duration_s: 30.0            # 有限且 > 0
world:
  ground_height_m: 0.0      # 有限；写入 simulation.groundHeightM
  boxes:                    # 默认 []
    - center_enu_m: [2.0, 0.0, 0.5]
      size_m: [0.4, 0.4, 1.0]   # 每轴有限且 > 0
sensor:                     # 以下均可省略，默认见 SimulationConfig
  seed: 27                  # uint32，[0, 4294967295]
  noise_enabled: true
  nav_position_sigma_m: 0.01          # 有限 >= 0
  nav_velocity_sigma_mps: 0.01        # 有限 >= 0
  nav_yaw_sigma_rad: 0.005            # 有限 >= 0
  tmf_dropout_probability: 0.0        # 有限，[0, 1]
  telemetry_latency_ms: 20            # 有限 >= 0（毫秒，可小数；四舍五入到 ns）
  tmf_latency_ms: 60                  # 有限 >= 0
  tmf_jitter_ms: 10.0                 # 有限 >= 0
  auto_arm_after_prestream: true
  auto_arm_prestream_s: 2.0           # 有限 >= 0（秒）
  auto_disarm_after_landing_s: 1.0    # 有限 >= 0（秒）
  max_plant_acceleration_mps2: 3.0    # 有限且 > 0
```

- `config/scenarios/hover.yaml`：无遮挡、30 s、无 TMF 丢包、默认噪声与延迟。
- `config/scenarios/obstacle.yaml`：前方 2 m 处落地障碍盒 `center=[2,0,0.5], size=[0.4,0.4,1.0]`。
- 读取结果可直接构造 `SimulationWorld(scenario.simulation.groundHeightM, scenario.boxes)`。

### 航点受阻回归

在 `onboard` 目录运行。两个输出目录应独立，`$bin` 指向构建或安装的可执行目录，`$out` 指向本次验证目录。

```sh
"$bin/bb_simulation" --config config/runtime/simulation.yaml --scenario config/scenarios/blocked_waypoint.yaml \
  --mission config/missions/waypoint.yaml --output-dir "$out/blocked"
"$bin/bb_replay" --config config/runtime/replay.yaml --replay-file "$out/blocked/replay.jsonl" \
  --mission config/missions/waypoint.yaml --output-dir "$out/replay"
```

箱体覆盖首个航点。当前未接外部绕行规划器，预期仿真退出 1、回放退出 3，均为 `FAULT_LATCHED/avoidance_return_requested`。
比较两份 `commands.jsonl` 时仅忽略 `sink`。`integration_ApplicationSmokeTest` 同时核对状态迁移时间和入图次数。

## 回放文件 on-disk schema（`bb.replay.v1` JSONL）

```cpp
ReplayFile loadReplayFile(const std::filesystem::path& path);       // 校验并读取
void writeReplayFile(const std::filesystem::path& path, const ReplayFile& file);
class ReplayRecorder { ... };                                      // record 时校验 availableTime 非递减
```

- 文件为 UTF-8 JSONL：第一非空行是元数据对象，其后每行一个事件对象；空行跳过；允许 LF/CRLF；首行可带 UTF-8 BOM。每行必须是单个 JSON 对象。
- **时间字段全部为整数纳秒**（`int64`，无小数/科学计数法/字符串）；`uint64` 字段按无符号整数解析。JSON 由实现手写转义（双引号、反斜杠、控制字符转义为对应 JSON 转义序列；UTF-8 原样保留）；浮点使用最短往返格式。
- 对象/数组：键必须是带引号字符串；重复键、未知键、缺少必填键、数组尺寸不符、类型不符、非有限数（`.nan`/`.inf`/溢出）均拒绝。解析基于 yaml-cpp 逐行，但标量按 JSON 语法与 yaml-cpp tag 严格校验（带引号才是字符串，未加引号才是数字/布尔/null）。
- 错误均为 `ReplayFormatError`，字符串包含 `[file=...]`，逐行错误包含 `[line=N]`（1 起）与 `[key=...]`。
- 事件 `availableTimeNs` 必须随文件顺序非递减（相等允许）；读取、`writeReplayFile` 与 `ReplayRecorder::record` 均校验。

### 第 1 行：元数据对象

`kind` 固定 `"metadata"`，`schema` 固定 `"bb.replay.v1"`；其余字段全部必填，字符串可为空串，不得为 null：

| 字段 | JSON 类型 | 说明 |
| --- | --- | --- |
| `kind` | string | `"metadata"` |
| `schema` | string | `"bb.replay.v1"` |
| `recordedAtWall` | string | 录制墙钟时间（ISO-8601 文本） |
| `vehicleId` | uint32 | 飞机编号 |
| `platform` | string | `linux_x86_64` / `raspberry_pi5` / `rk3576` 等 |
| `applicationMode` | string | `simulation` / `replay` / `onboard` |
| `gitBaseline` | string | 源码基线/提交 |
| `gitDirty` | string | 工作树是否脏（文本，如 `"false"`） |
| `submoduleStatus` | string | 子模块状态摘要 |
| `buildType` | string | 构建类型 |
| `calibrationVersion` | string | 标定版本 |
| `missionName` | string | 任务名 |
| `scenario` | string | 场景名 |
| `timeSource` | string | 时源（如 `simulation`） |
| `inputSource` | string | 输入来源（如 `simulated`） |

### 事件行公共字段

`kind` 为事件类型（未知值拒绝；首行之后出现 `"metadata"` 也拒绝），`availableTimeNs` 为整数纳秒。事件 `kind` 取值：

- `vehicle_telemetry`：`kind, availableTimeNs, header, attitudeBodyFluToWorldEnu, linkConnected, armed, offboard, landedKnown, landed, px4VelocityEstimateValid, px4RestartEpoch, frameResetEpoch`
- `navigation_state`：`kind, availableTimeNs, header, positionEnuM, velocityEnuMps, attitudeBodyFluToWorldEnu, yawEnuRad, frameResetEpoch`
- `tmf_raw_frame`：`kind, availableTimeNs, header, zonesPerSide, encoding, sourceKind, encodedValues, zoneValidMask, noReturnConfirmed, calibrationVersion`
- `mission_command`：`kind, availableTimeNs, type, reason, definition`

所有字段必填且完整（无省略）。`header` 对象字段：

| 字段 | 类型 |
| --- | --- |
| `sampleTimeNs` / `receiveTimeNs` / `publishTimeNs` | int64 纳秒 |
| `sequence` / `epoch` / `sessionId` | uint64 |
| `sourceId` | uint32 |
| `valid` | bool |

约定：

- `attitudeBodyFluToWorldEnu` 为 4 元数组 `[w, x, y, z]`（四元数，有限且单位范数，容差 1e-3）；非法拒绝。
- 向量为 3 元有限数数组 `[x, y, z]`；`positionEnuM`/`velocityEnuMps` 为 ENU 米 / m/s。
- 整数/浮点字段按对应 JSON 数字类型；布尔仅 `true`/`false`。

`tmf_raw_frame`：

- `zonesPerSide` 仅 16 或 32；`encoding` ∈ `"slant_mm"`、`"axial_mm"`、`"axial_m"`；`sourceKind` ∈ `"unspecified"`、`"simulated"`、`"replay"`、`"ros_topic"`、`"device"`。
- `encodedValues` 长度必须为 `zonesPerSide^2`（原始码值，不转换）：毫米编码为 [0, 65535] 内整数（0 无回波、65535 无效、禁止 null/NaN）；`axial_m` 为有限数或 `null`（`null` 读回为 NaN，仅用于丢区/无效）。±inf 一律拒绝。
- `zoneValidMask` 长度必须为 0 或 `zonesPerSide^2`，元素只能是 0 或 1；空数组表示来源未提供有效性位。
- `noReturnConfirmed` 为 bool；`calibrationVersion` 为字符串。原样保存原始编码、掩码、noReturn、encoding、zones、calibrationVersion。

`mission_command`：`type` ∈ `"start"`、`"cancel"`、`"land"`；`reason` 为字符串；`definition` 对象字段：

```
name: string
homePositionEnuM: [double, double, double]
homeYawEnuRad: double
waypoints: [ { positionEnuM: [3 doubles], yawEnuRad: double, holdTimeS: double }, ... ]
positionToleranceM / speedToleranceMps / takeoffSpeedMps / transitSpeedMps / landingSpeedMps: double
landAtEnd: bool
```

所有数值必须有限；`type`/未知键/缺少字段/错误数组尺寸均拒绝。

### 示例与 fixture

`onboard/tests/fixtures/replay/basic_replay.jsonl` 是合法最小 fixture：元数据 + 遥测 + 导航 + 16×16 原始 TMF（含一个 65535/mask=0 丢区）+ 任务指令，可用 `loadReplayFile` 读取并由 `writeReplayFile` 往返。格式示例（单行，实际文件中无换行）：

```json
{"kind":"metadata","schema":"bb.replay.v1","recordedAtWall":"2026-12-29T01:30:00Z","vehicleId":1,"platform":"linux_x86_64","applicationMode":"simulation","gitBaseline":"7c8caf6","gitDirty":"false","submoduleStatus":"clean","buildType":"Debug","calibrationVersion":"cad-175g-v1","missionName":"hover","scenario":"hover","timeSource":"simulation","inputSource":"simulated"}
{"kind":"navigation_state","availableTimeNs":20000000,"header":{"sampleTimeNs":0,"receiveTimeNs":20000000,"publishTimeNs":20000000,"sequence":1,"sourceId":0,"epoch":1,"sessionId":0,"valid":true},"positionEnuM":[0,0,0],"velocityEnuMps":[0,0,0],"attitudeBodyFluToWorldEnu":[1,0,0,0],"yawEnuRad":0,"frameResetEpoch":0}
{"kind":"mission_command","availableTimeNs":200000000,"type":"start","reason":"fixture mission","definition":{"name":"hover","homePositionEnuM":[0,0,0],"homeYawEnuRad":0,"waypoints":[{"positionEnuM":[0,0,0.8],"yawEnuRad":0,"holdTimeS":2}],"positionToleranceM":0.08,"speedToleranceMps":0.12,"takeoffSpeedMps":0.3,"transitSpeedMps":0.3,"landingSpeedMps":0.25,"landAtEnd":true}}
```

`ReplayRecorder`：构造时校验 `metadata.schema == "bb.replay.v1"`（否则 `ReplayFormatError`）；`record*` 校验 `availableTime` 非递减（相等允许），只追加不修改已记录事件；`write(path)` 委托 `writeReplayFile`。读取/写入失败、坏内容、坏 IO 均抛 `ReplayFormatError`。

## 测试

- `src/tests/unit/SimulationCoreTest.cpp`：世界求交/地面/盒体/碰撞边界与校验；Plant prestream 自动解锁/断流重置/关闭自动解锁、命令拒绝（purpose/valid/未来/过期/旧样本/非有限）、加速限幅与位置积分、起飞-下降-落地-自动上锁、yaw 限速与姿态、过期/间隔 stale 制动、时间倒退、落地计时；Evaluator 统计/边界/相对高度/空样本；Recording sink 容量 drop-oldest/关闭/并发；Simulation sink 委托/有界历史/关闭；Scenario 正确加载（hover/obstacle/默认/全量覆盖）与错误用例。
- `src/tests/unit/SimulationSensorTest.cpp`：TMF 空世界（贴地）32/16 区全 0 且 noReturnConfirmed（三种编码，经 Processor 验证 ConfirmedNoTarget）；前墙三编码一致性与解码；安装偏移/偏航；16/32 量程选择；全丢/混合丢区/无墙+丢区；噪声 sigma 统计；精确无噪；非法配置；SensorSuite 延迟/抖动/时间戳/标志/epoch/序列号/标定版本/偏移/噪声统计/独立模型一致性。
- `src/tests/unit/ReplayFormatTest.cpp`：fixture 读取与往返；四种 payload + NaN + 特殊字符转义往返；Recorder 非递减与写出；读取错误 schema/元数据/未知 kind/乱序/类型/缺失/未知键/重复键/四元数/TMF 数组尺寸/枚举/非有限等并检查行号；写入端非法内容与 IO 失败。

测试通过 GTest 自动发现（`tests/CMakeLists.txt` glob `unit/*.cpp`），无需改 CMake。独立手工校验可用下列源文件组合（`-I. -I/usr/include/eigen3 -DBB_VEHICLE_ID=1 -DBB_PLATFORM_ID=1 -DBB_BUILD_ROS2=0`，链接 `-lgtest -lgtest_main` 与 scenario/replay 所需的 `-lyaml-cpp`、`-pthread`）：

- Core：`src/tests/unit/SimulationCoreTest.cpp src/simulation/SimulationWorld.cpp src/simulation/QuadrotorPlant.cpp src/simulation/SimulationEvaluator.cpp src/simulation/SimulationScenario.cpp src/hal/common/RecordingCommandSink.cpp src/hal/simulation/SimulationCommandSink.cpp`
- Sensor：`src/tests/unit/SimulationSensorTest.cpp src/simulation/SimulationWorld.cpp src/simulation/Tmf8829SensorModel.cpp src/simulation/SimulationSensorSuite.cpp src/perception/tof/Tmf8829Geometry.cpp src/perception/tof/Tmf8829Processor.cpp`
- Replay：`src/tests/unit/ReplayFormatTest.cpp src/hal/replay/ReplayFormat.cpp`

## 已知限制 / 未验证项

- TMF 忽略地面回波、sigma 公式、丢区概率、偏航角速度 1.5 rad/s、姿态仅偏航、无重力/气动、落地阈值、0.08 m 碰撞半径等均为**仿真假设**，未用实机数据辨识。
- 真实 TMF8829 的近地地面回波、红外/多路径/反射率、16×16 与 32×32 实测差异未验证；本模型仅用于软件闭环。
- 世界仅 AABB + 平面地面；不支持旋转盒、三角面、天花板或高度上限。
- Plant 仅速度环运动学，不模拟 PX4 姿态/推力/电池/风；Euler 单步积分对大 `dt` 有离散误差。
- 回放解析基于 YAML 子集，接受 YAML 的少量宽松语法（例如数组/对象末尾逗号）；写出的文件严格为标准 JSON。每行多文档/尾随内容未额外检测（yaml-cpp 按单文档解析）。
- 正式入口与本模块的集成、CMake 构建与整机验收由应用/构建负责人完成；本目录测试为模块级验证。
