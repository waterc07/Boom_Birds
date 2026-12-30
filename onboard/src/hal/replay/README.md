# onboard/src/hal/replay — 回放格式、旧数据兼容与 epoch>1

本目录实现 `bb.replay.v1` 的读写、epoch 时间线校验、旧回放格式转换器（`OldReplayConverter`），并由
`application/ReplayDriver` / `bb_replay` 消费；`src/application/bb_replay_convert_main.cpp` 提供独立 CLI
`bb_replay_convert`。回放**只写 RecordingCommandSink + dry_run**，不接触真实输出；转换器/回放均不链接仿真真值。

| 文件 | 职责 |
| --- | --- |
| `ReplayFormat.hpp/.cpp` | `bb.replay.v1` JSONL 读取/写出/`ReplayRecorder`；字段、TMF 原始数据、epoch 时间线校验。 |
| `ReplayEpochTimeline.hpp/.cpp` | 事件 epoch 时间线（同 epoch availableTime 单调、epoch 非递减、mission 继承、旧 epoch 拒绝）。 |
| `OldReplayConverter.hpp/.cpp` | 旧 `frames.jsonl` 回放输入 → `ReplayFile`（只输出遥测与可选 TMF，不伪造导航）。 |
| `runtime/clock/ReplayClock.*` | 回放时钟：`initialEpoch` 起播、同 epoch 单调、`reanchorTo` 跨 epoch 重锚。 |
| `src/application/ReplayDriver.cpp` | 按 epoch/availableTime 门控释放事件；跨 epoch 重锚；输出 summary。 |
| `src/application/bb_replay_convert_main.cpp` | 转换 CLI。 |
| `src/tests/unit/ReplayCompatTest.cpp` | 旧格式转换、TMF 编码/掩码、truth 丢弃、ReplayClock/Driver epoch>1、CLI 退出码。 |
| `tests/fixtures/replay/legacy_*` | 旧格式夹具（历史旧格式合成的副本 + images npz 夹具；见下“样本审计”）。 |

`bb.replay.v1` 的逐字段 on-disk schema 见 `onboard/src/simulation/README.md`。本文档补充历史兼容、旧格式审计与
epoch>1 语义。本文中“旧回放格式”特指旧 `flight/onboard/rmuc2027_stream.py::replayFrames` 读取的 `frames.jsonl` 测量行。

## 1. 旧回放格式审计（基于旧 Python 代码与仓内/本地样本）

### 1.1 旧 `frames.jsonl` 行格式

由旧 `onboard/rmuc2027_ros.py::Measurements.tick` 构造、经 `rmuc2027_stream.py::FlightStream._accept` 消费，
回放时由 `replayFrames` 逐行读取并调用 `stream.accept`（即走与 ROS 实时输入完全相同的校验/周期）：

| 字段 | 旧语义 / 单位 | 校验（旧实现） |
| --- | --- | --- |
| `stamp` | flow_frd 积分窗时间戳，秒（float） | 有限；`FlightSession.checkStamp`：必须严格递增且相邻间隔 `<= 0.15 s`（否则 `clock_reset` / `telemetry_stall`）。 |
| `attitude_wxyz` | PX4 姿态四元数 `[w,x,y,z]`（PX4 NED/FRD；`rmuc2027_ros.px4Attitude` 由 MAVROS ENU/FLU 转换而来） | 4 有限数，范数与 1 偏差 `<= 0.01`。旧 `px4Telemetry` 用 `_FLIP R _FLIP`（`_FLIP=diag(1,-1,-1)`）得到旧机载“局部 FLU”姿态。 |
| `imu_frd` | N×7 的 FRD IMU 行 `[t, wx,wy,wz, ax,ay,az]`；角速度 rad/s，加速度 m/s² | 旧 `px4Telemetry` 只取最后 200 行：`N>=4`，每行 7 有限数，时间严格递增、最大间隔 `<= 0.032 s`，`0 <= stamp - last_t <= 0.032 s`。 |
| `armed` / `offboard` | bool | 必须是 JSON 布尔（`type is bool`）。 |
| `flow_frd` | 2 元去旋光流（integrated_x/dt, integrated_y/dt） | 2 有限数。 |
| `gyro_frd` | 3 元角速度（FRD） | 3 有限数。 |
| `dt` | 光流积分时间，秒 | `0.005 <= dt <= 0.15`。 |
| `quality` | 光流质量 | 整数 `0..255`（旧实现拒绝 float/bool）。 |
| `distance` | 平台下视测距（m；**不是 TMF**） | `0 < distance <= 6`。 |
| `landed`（可选） | 旧 `ExtendedState.landed_state == 1` 回读 | 缺省/`null` 允许；存在时必须是 bool；旧 `px4Telemetry` 将其传给 `Telemetry.landed`。 |
| `images`（可选） | 相对 JSONL 目录的 `.npz` 路径 | 旧 `replayFrames` 仅从中取 `front` / `tag` / `tof` 数组：`front_stamp`、`tag` 用于前视/下视导航，`tof_stamp` 配 `TofFrame(tof_stamp, images['tof'])`；旧格式未规定写盘器，仓内也没有写入 `images` 的旧代码。 |
| `front_stamp` / `tof_stamp`（可选） | 秒 | 仅在 `images` 含对应数组时使用；旧 `TofInput` 要求 `0 <= control_stamp - tof_stamp <= 0.2 s`。 |

旧回放输入**没有**：epoch 字段、truth/真值字段、导航位置/速度/姿态估计、PX4 速度向量、TMF 编码/有效掩码/量程元数据。
旧回放闭环所需的导航估计（FlatNavigation/航点导航/OpenVINS/EGO/TofInput）都在旧 Python 内部由这些原始测量计算，
并不存在于 JSONL 行中。旧回放没有“延迟队列/availableTime”概念：行一旦读出即在该行 `stamp` 时刻消费，
时间门控只有 `checkStamp` 的严格递增与 `<=0.15 s` 间隔约束。

### 1.2 旧数据的时间/epoch/有效位/真值语义

- **epoch**：旧 `frames.jsonl` 行**没有时钟代际字段**。旧代码里两个不同概念：
  - VIO 估计器 `epoch`（0 起，`LiveVio.reset`/`nav.epoch` 每次重置 +1）出现在 `vio/epoch-XXX/states.jsonl`、
    `track.csv` 的 `epoch` 列；它表示旧估计器重置，不是业务时钟 epoch；
  - PX4 `restart_epoch`/`frame_reset_epoch` 只在 `rmuc2027_output.OutputGate` 实时发送时从 MAVROS 状态读取，
    用于在发送前发现飞控参考变化（变化即中止），**没有记录进入回放输入**。
  旧 `checkStamp` 禁止任何时间回退，故旧回放没有“跨 epoch 重置”样本。**结论**：旧回放缺省 epoch=1；转换器保留可选
  行内 `epoch`（扩展字段，见 `2.3`）与 `--epoch` 显式指定；不把旧 VIO epoch 冒充业务时钟 epoch。
- **有效位**：旧 `TofFrame.valid` 默认 `None`（来源未提供逐区有效位）；`replayFrames` 构造 `TofFrame` 时只用
  `values`，使用默认 `encoding='slant_mm'`、`noReturn=False`。旧 `TofInput._depth`：有效 = `isfinite && > 0`，
  mm 编码再要求 `< 65535`；0 表示无回波，65535 为无效哨兵；NaN/负值/>65535 为无效；整帧无有效回波且 `noReturn=False`
  按无效处理（不得当自由空间）。TMF 量程：16×16 名义 5 m / 32×32 名义 2.3 m（旧几何/配置），旧 `TofInput` 不做量程裁剪，
  只做上述码值有效性判断。
- **真值是否混入**：
  - 旧 `frames.jsonl` 回放输入**不含**真值；但旧 `closed_loop.py`/`braking.py`/`realtime.py` 产出的 `track.csv` 记录
    同时含真值列（`t, tx, ty, tz, tvx, tvy, tvz, tyaw, tpitch, troll`）、导航估计列（`x,y,z,vx,vy,vz,yaw`）与 VIO epoch 等；
    该 CSV 是**评价/调试日志，不是回放输入**，不得直接喂给正式回放。
  - 旧 Gazebo 调试 `frames.jsonl`（`flight/simulation/gazebo/flat_flight.py` 写出）是另一套 schema：
    `t,x,y,z,yaw,estimate,imu_flu,flow_rad_s,flow_error,stage,radar,ref,visible,wall`，含真值；与旧回放 `frames.jsonl` 不同，
    转换器明确拒绝。
  - 本转换器对旧回放行中额外出现的真值字段（`tx/ty/tz/tvx/tvy/tvz/tyaw/tpitch/troll/truth/truth_*` 等）一律丢弃并计数，
    只保留在报告的字段名中，**绝不进入输出 `bb.replay.v1`**。

### 1.3 仓内/本地历史样本审计结论（不虚构“真实历史数据”）

在 `Boom_Birds` 与 `Boom_Birds-local` 中实际检索到的旧回放格式样本：

- `$BB_LOCAL/bb_data/flight-runtime-20261226-01/replay.jsonl`（12 行，10,911 B）；
- `$BB_LOCAL/bb_data/flight-session-20261227-01/{check,final}-{27uc,flat}-{gap,legacy,loss}.jsonl`（12 个文件，8 或 12 行）；
- 以上 13 个文件均为同一旧格式：`stamp` 2.00..2.44 步长 0.04，keys 仅 `stamp, imu_frd, attitude_wxyz, armed, offboard,
  flow_frd, gyro_frd, dt, distance, quality`；无 `landed`/`images`/`epoch`/真值。
- **它们不是真实传感器录制**：`$BB_LOCAL/bb_data/flight-runtime-20261226-01/fixtures.py` 明确注释
  “合成数据，仅用于脱机测试”，其 `replay.jsonl` 循环生成 12 行（`t=2.+i*.04`，固定零 IMU/零光流/单位姿态）。
  本仓库/本机数据中**没有真实旧格式回放录制**（未发现含 `images`/`tof_stamp` 的旧 `frames.jsonl`，也未发现 `.bag`/`.mcap`
  旧回放输入）。真实历史文件是：
  - 936 个 `track.csv`（如 `aircraft-175g-20261220-01/release/E4/track.csv`，582 KB，含真值与导航估计，非回放输入）；
  - 约 14 个 Gazebo 调试 `frames.jsonl`（如 `waypoint-output-20261226-01/flat/frames.jsonl`，248 行，不同 schema+真值）；
  - VIO `states.jsonl`（`epoch-000/001/002`，`t x y z …`）、`session.jsonl`/`received.jsonl`/`candidates.jsonl` 等会话/候选日志；
  - `events.json`/`fixes.json`/`case.json`/相机与 TMF 截图。
- 因此本任务的旧格式兼容回归**只使用上述旧格式合成夹具**（原样复制为
  `tests/fixtures/replay/legacy_frames_20261226.jsonl`，并标注“历史旧格式合成夹具，非真实传感器录制”），
  以及由旧 `replayFrames` `images`/`TofFrame` 约定构造的 `legacy_frames_images.jsonl` +
  `legacy_tof_images.npz` / `legacy_front_only.npz`。**不声称**已在真实历史录制上验证。

## 2. OldReplayConverter 与 CLI `bb_replay_convert`

### 2.1 API（`inc/hal/replay/OldReplayConverter.hpp`）

```cpp
OldReplayConversionResult convertOldReplayFile(const std::filesystem::path& inputPath,
                                               const OldReplayConversionOptions& options = {});
OldReplayConversionResult convertOldReplayStream(std::istream&, sourceName, baseDirectory, options);
ReplayMetadata defaultLegacyReplayMetadata(const ReplayMetadata& overrides);
```

`OldReplayConversionResult{ReplayFile file; OldReplayConversionReport report;}`；
`OldReplayConversionOptions{ReplayMetadata metadata; std::uint64_t defaultEpoch{1};}`；
错误类型 `OldReplayConversionError`（message 含 `[file=...] [line=N] [field=...]`）；非法选项（`defaultEpoch < 1`）抛
`std::invalid_argument`；元数据 schema 非 `bb.replay.v1` 抛 `OldReplayConversionError`。

### 2.2 字段映射、显式默认与拒绝

**每个旧行 → 1 个 `VehicleTelemetry` 事件**（`availableTime = row.stamp` 的整数纳秒）：

| 输出字段 | 来源 / 规则 |
| --- | --- |
| `header.sampleTime/receiveTime/publishTime` | 均为 `stamp`（秒→`llround(seconds*1e9)` ns；拒绝非有限/超出 int64 范围）。 |
| `header.sequence` | 独立遥测流计数器，从 1 递增（输出顺序稳定）。 |
| `header.sourceId=0`、`sessionId=0`、`valid=true`、`epoch=row epoch` | 旧行无这些字段；sourceId/sessionId 显式 0，epoch 见 `2.3`。 |
| `attitudeBodyFluToWorldEnu` | 按旧 `px4Telemetry`：对 `attitude_wxyz` 做 `_FLIP R _FLIP`（`_FLIP=diag(1,-1,-1)`）并归一化；范数容差沿用 0.01。 |
| `linkConnected` | 显式 `true`（旧回放来自飞控遥测链路）。 |
| `armed` / `offboard` | 取自旧行（已按旧规则校验 bool）。 |
| `landedKnown` / `landed` | 旧行有 `landed`（bool）时 `true`+值；缺省或 `null` → `false`/`false`（未知，不猜）。 |
| `px4VelocityEstimateValid` / `px4VelocityNedMps` | 显式 `false` / 零向量：旧回放无 PX4 速度估计，不伪造读数（新速度一致性门不会启用）。 |
| `px4RestartEpoch` / `frameResetEpoch` | 显式 `0`/`0`：旧回放未记录这两个 PX4 参考 epoch。 |

**不生成** `NavigationState` 与 `MissionCommand`：旧回放行没有导航估计，旧导航估计器未迁移；转换器不合成位置/速度/姿态
（不把 `imu_frd`/`flow_frd`/`distance` 猜成导航）。旧 `imu_frd`/`flow_frd`/`gyro_frd`/`dt`/`distance`/`quality` 按旧
`_accept`/`px4Telemetry` 规则完整校验（损坏则拒绝），但不进入新 payload（`bb.replay.v1` 无对应原始字段）。

**校验/拒绝**（带行号/字段）：非法 JSON/非对象/重复键；缺少必填旧字段；`attitude_wxyz` 范数；`imu_frd` 行数/形状/
时间递增/最大间隔/last 年龄；`flow_frd`/`gyro_frd` 尺寸/有限性；`dt`、`distance`、`quality` 范围与类型；`armed`/
`offboard`/`landed` 布尔类型；同 epoch `stamp` 非严格递增或间隔 `>150 ms`；epoch 回退/`<1`；空输入；`images` 缺失/
不可读/非 ZIP/TMF 压缩或 ZIP64/dtype 不支持；`tof`/`tof_stamp` 值或形状错误；`tof` 与 `images` 同时出现（歧义）。

**TMF 转换**（行内 `tof` 扩展或旧 `images` npz）：

- 旧 `replayFrames` 的 `images` 路径：仅 `tof.npy` 可进入新回放；`front.npy`/`tag.npy` 等图像没有 `bb.replay.v1`
  payload，跳过并计入 `report.ignoredImageArrays`；缺 `images` 文件/坏 npz/坏 `tof.npy` 明确报错。
  `tof.npy` 仅支持 ZIP_STORED（`np.savez` 默认）与 `uint8/uint16` 原始码（含大小端/`|u1`/`|u2`）；
  支持 16×16/32×32 与等价的 256/1024 扁平数组、Fortran order；压缩 npz/ZIP64/其他 dtype 明确拒绝。
  旧 `images` 路径没有编码/掩码/noReturn：按旧 `TofFrame` 默认值输出 `slant_mm`、`zoneValidMask=[]`（来源未提供
  有效性位）、`noReturnConfirmed=false`（不推断）。
- 行内可选 `"tof"` 对象（**扩展字段，旧 `replayFrames` 不读取**；镜像旧 `TofFrame` 字段，用于保留旧代码中
  `encoding/valid/noReturn` 而旧 JSONL/npz 无法表达的信息）：`stamp`（秒，必填；要求 `0 <= row.stamp - stamp <= 0.2 s`）、
  `encoding`（默认 `slant_mm`，或 `axial_mm`/`axial_m`）、`values`（N×N，N=16/32；mm 编码必须是 [0,65535]
  整数原始码；`axial_m` 为有限数或 `null`→NaN）、`valid`（可选 N×N 布尔掩码→`zoneValidMask` 0/1）、
  `no_return`/`noReturn`（可选 bool，默认 false→`noReturnConfirmed`）。未提供 `valid` 时掩码为空，不伪造。
- **量程/码值**：输出 `TmfRawFrame` 的 `encodedValues` 为原始码值，**不做量程裁剪或重编码**：`0` 保留为无回波，
  `65535` 保留为无效哨兵；16×16 5 m / 32×32 2.3 m 只是旧几何名义量程，旧 `TofInput` 也不裁剪；超出名义量程的原始码值
  原样保存（是否有效由消费者/Processor 判断）。`sourceKind` 置 `Replay`（转换产物）；`calibrationVersion` 取
  元数据 `calibrationVersion`（CLI 默认 `unknown`）；`zoneValidMask` 仅在来源提供 `valid` 时输出完整 N² 长度。
- `TmfRawFrame.header`：`sampleTime=tof.stamp`；`receiveTime=publishTime=row.stamp`（旧 `_accept` 在本行时刻把 TMF
  交给控制周期）；`availableTime=row.stamp`；`sequence` 独立递增；`epoch=row epoch`。每行最多 1 条 TMF，事件顺序固定为
  “遥测 → TMF”，同 `availableTime` 稳定追加。

**元数据**（确定性，不读取墙钟；空字段填显式默认，不伪造 git/build）：

| 字段 | 默认 |
| --- | --- |
| `schema` | `bb.replay.v1` |
| `recordedAtWall` | `unknown`（或 `--recorded-at`） |
| `vehicleId` | `0`（或 `--vehicle-id`） |
| `platform` | `unknown`（或 `--platform`） |
| `applicationMode` | `replay` |
| `gitBaseline` / `gitDirty` / `submoduleStatus` / `buildType` | `unknown` |
| `calibrationVersion` | `unknown`（或 `--calibration-version`；同时用于 TMF `calibrationVersion`） |
| `missionName` | `unknown`（或 `--mission-name`） |
| `scenario` | `legacy_replay`（或 `--scenario`） |
| `timeSource` | `legacy_replay_seconds` |
| `inputSource` | `legacy_frames_jsonl` |

**真值/未知字段**：不在旧已知字段集合（旧 `replayFrames` 字段 + 扩展 `epoch`/`tof`）中的键：
- 命中真值字段集合（`truth, truth_state, truth_pose, truth_velocity, truth_time, tx, ty, tz, tvx, tvy, tvz, tyaw,
  tpitch, troll, t_truth, truth_x, truth_y, truth_z, truth_yaw`）→ 丢弃，累计 `droppedTruthFieldValues`，
  名称排序写入 `droppedTruthFields`；
- 其它未知键 → 忽略，累计 `unknownFieldValues`/`unknownFields`；
- 两者都**不写入输出**；报告只含字段名/计数，不含真值数值。测试断言输出文本不含这些键与真值内容。

**确定性**：同一输入+选项 → 相同字节输出（无墙钟/随机/遍历顺序不确定）；测试比较两次写出字节相等。
CLI 报告 JSON（`--report`）固定字段顺序，schema `bb.legacy-replay-report.v1`。

### 2.3 epoch 扩展与旧数据缺省

旧行没有 `epoch`：缺省用 `options.defaultEpoch`（CLI `--epoch`，默认 1，必须 `>=1`）。扩展字段 `"epoch": <uint >=1>`
可保留带代际的记录（旧样本无此字段，属于兼容扩展而非旧格式既有能力）：行 epoch 必须非递减；同 epoch 内 `stamp` 严格
递增且间隔 `<=150 ms`（旧 `checkStamp`）；epoch 递增时允许时间重新起算（转换器接受并原样保留较低 `stamp`，交给
`ReplayDriver` 重锚）。输出 `header.epoch` 即行 epoch；时间线再由 `ReplayEpochTimeline` 校验。

### 2.4 CLI `bb_replay_convert`

```
bb_replay_convert --input <legacy_frames.jsonl> --output <out.replay.jsonl> [options]
  --report <path>               确定性转换报告（bb.legacy-replay-report.v1）
  --epoch <uint>=1              无行内 epoch 的旧行的缺省 epoch（>=1）
  --vehicle-id <uint>=0 --platform <text> --calibration-version <text>
  --mission-name <text> --scenario <text> --recorded-at <text>
  -h, --help
```

退出码（实测见 `4`）：**0** 成功；**2** CLI 用法/选项错误（缺必填、未知选项、`--epoch 0`、非整数等）；
**3** 旧输入格式/校验错误或 images/npz 不支持（stderr 含 `legacy replay error ... [file=...] [line=N] [field=...]`，
不写输出文件）；**1** 输出/报告写入失败（如目录不存在，stderr 含 `output error`）。成功时 stdout 输出确定性摘要
（`converted legacy replay: rows=... telemetryEvents=... ...`；有被丢弃真值时追加 `droppedTruthFields=...` 说明）。

## 3. ReplayClock / ReplayDriver 的 epoch>1 与时间线

### 3.1 ReplayClock

- 构造 `ReplayClock(initialTime = 0, initialEpoch = 1)`：`initialEpoch` 可 `>1`（从录制首 epoch 起播），必须 `>=1`
  （0 抛 `std::invalid_argument`）；`epoch()` 返回该值；`initialEpoch()` 保留构造值。
- 同 epoch：`advanceTo/tryAdvanceTo` 仅接受 `target >= now`，回退拒绝且状态不变；相等不清 `dataAvailable`；
  前进置 `dataAvailable=false`。
- 跨 epoch：`jumpTo(target)`（任意方向，epoch 递增）、`reset()`（回 initialTime，epoch 递增）语义保持；新增
  `reanchorTo(target, newEpoch)`：`newEpoch` 必须严格大于当前 epoch（否则抛 `std::invalid_argument` 且状态不变）；
  `now=target`（允许任意方向，供新 epoch 重新计时/重锚）、`epoch=newEpoch`、`dataAvailable=false`；累计
  `reanchorCount()`（`Snapshot` 同步新增字段）；不改变 jump/reset 计数。
- 既有 `ClockTest` 行为保持；新增测试在 `ReplayCompatTest`。线程安全语义不变（单一 mutex）。

### 3.2 ReplayEpochTimeline（读取/写出/Recorder 共用）

规则：
- 带 `header` 的事件（遥测/导航/TMF）`header.epoch` 必须 `>=1`；真实 `DataHeader::epoch` 从 1 起。
- 事件按文件顺序：`epoch` 必须非递减；**新 epoch 可以大于旧 epoch（可跳过中间值），旧 epoch 再次出现即拒绝**
  （`old-epoch events are not accepted`）。
- **同一 epoch 内** `availableTime` 非递减（相等允许）；**epoch 递增时**允许 `availableTime` 回退（新代际时钟重算/重锚）。
- `mission_command` 无 `DataHeader`：继承其前一个带 header 事件的 epoch；若文件开头尚无带 header 事件则为 epoch 1；
  其 `availableTime` 按当前 epoch 的单调性校验。
- `analyzeReplayEpochs` 返回逐事件 `eventEpochs`、`firstEpoch/lastEpoch/epochTransitions` 及错误 `eventIndex/key/message`。
- 加载器错误带行号（`[line=N]`，由事件行映射）；写出与 `ReplayRecorder::record` 使用同一规则（非法时 Recorder 回滚
  刚追加的事件并抛 `ReplayFormatError`；错误含 `[event=...] [key=...]`）。空文件：`ok`，first/last=1。
- `replayEpochRelation(eventEpoch, clockEpoch)`：`Stale/Current/Future`（纯函数）。

### 3.3 ReplayDriver 行为

- 读取后校验 epoch 时间线；非法输入由加载器/驱动以退出码 2 拒绝（含行号），不生成 summary。
- 本工程仿真录制从 0 起按控制周期交付，其他来源以 `max(0, 首事件 availableTime - controlPeriod)` 起播。
  `replay.yaml` 和 `simulation.yaml` 均启用避障。回放自定义任务应传与录制时相同的 `--mission`、控制周期和算法参数。
- 释放循环：
  - 仅当事件 epoch `== clock.epoch()` 且（该 epoch 内）有效 `availableTime <= t` 时释放；**旧 epoch 事件**（`Stale`）
    永不送入运行时（防御性丢弃并计 `staleEventsDropped`；加载器已拒绝回归顺序）；**未来 epoch**（`Future`）在旧 epoch
    不提前释放，留给主循环重锚。
  - 当前 epoch 无待释放事件且下一事件 epoch `> clock.epoch()`：主循环重锚到新 epoch（`reanchorTo`），
    计数 `reanchors`；之后按新 epoch 的 `availableTime` 门控。
  - **跨 epoch 重锚的单调回放时基**（重要）：`FlightRuntime/MissionManager` 要求业务时钟整体单调
    （`MissionManager` 在活动任务期间遇到 `now < lastUpdate` 会 `clock_non_monotonic` 闭锁；该模块不在 D 组写入范围）。
    因此当新 epoch 的 nominal 起点 `firstAvailable - controlPeriod` 早于当前时钟 `t`（录制时间回退/重叠）时，
    驱动把新 epoch 起算点重锚到 `t + controlPeriod`，并把新 epoch 内所有事件的
    `sampleTime/receiveTime/publishTime/availableTime` 同步平移 `epochShift = (t+period) - firstAvailable`；
    同 epoch 内相对时间与事件顺序/门控保持不变，运行时看到的时钟始终单调、freshness 一致。该平移只改变回放时域
    数值，不改变 epoch 或事件内容；summary 记录 `rebases`/`lastRebaseShiftNs`。若新 epoch 录制时间足够靠后
    （nominal `>= t`），不平移，直接重锚。
  - 新 epoch 若录制时间已单调前进，则 `epochShift=0`、`rebases=0`。
- summary 新增 `"epochs": {"initial","final","firstEvent","lastEvent","epochTransitions","reanchors","rebases",
  "lastRebaseShiftNs","staleEventsDropped"}`；既有字段与 `"transitions"`（session 迁移数）保持原位不变。
  运行时计数 `rejectedEpochInputs` 应保持 0（时钟 epoch 与事件一致）；`rejectedOutOfOrderTmf` 逻辑同前（同 epoch TMF
  sampleTime 严格递增；跨 epoch 新 epoch 首帧重置基准）。
- 退出码 0 为完成，1 为输入尚未耗尽时的故障或输出错误，2 为配置/输入错误，3 为输入耗尽或被截断后仍未完成。
  最后一批事件触发故障时 `exitReason=runtime_fault_on_final_batch`。补跑期间触发的故障以 `fault.observedDuringTail=true` 区分。
- 限制：旧 PX4 `restart_epoch/frame_reset_epoch` 若在录制中变化，新 `OutputGate` 仍会按“参考变化”故障；
  `epoch` 只表示时钟/来源代际，不等于 PX4 参考 epoch。跨 epoch 重锚后业务时间被重定基（见上），不保留录制绝对时刻；
  若未来 runtime/MissionManager 支持 epoch 感知的回退，可直接改回精确录制时刻（`ReplayClock::reanchorTo` 已允许回退）。

## 4. 验证与证据

### 4.1 模块级 L1（实际执行，2026-12-29）

构建（共享 Debug，flock 串行，-j2）：

```
flock /tmp/bb-build.lock cmake --build $BE/build --target unit_ReplayCompatTest unit_ReplayFormatTest bb_replay_convert bb_replay -j2
flock /tmp/bb-build.lock cmake --build $BE/build --target bb_core unit_ClockTest integration_DefaultReplayEntryTest integration_ApplicationSmokeTest -j2
```

结果：
- `unit_ReplayCompatTest`：**19/19 PASS**（6 suites：ReplayCompatClock 2、ReplayEpochTimeline 3、ReplayFormatEpoch 3、
  LegacyReplayConverter 5、ReplayDriverCompat 2、BbReplayConvertCli 2；覆盖旧样本确定性转换、态度解释、三种 TMF 编码/
  掩码/noReturn、images npz、front/tag 跳过、损坏输入、truth 丢弃、epoch 扩展、ReplayClock 起播 epoch>1/reanchorTo、
  加载/写出/Recorder 同 epoch 单调与旧 epoch 拒绝、多 epoch 驱动重锚 + 重定基、CLI 进程退出码/确定性/错误）。
- `unit_ReplayFormatTest`：**6/6 PASS**（既有 v1 roundtrip/校验/旧遥测缺 px4VelocityNedMps 兼容 + 新 epoch 规则）。
- `unit_ClockTest`：**15/15 PASS**（ReplayClock 既有语义无回归）。
- `integration_DefaultReplayEntryTest`：**1/1 PASS**（默认 replay.yaml + basic_replay.jsonl：1504/1504、603 命令、COMPLETE，exit 0）。
- `integration_ApplicationSmokeTest` replay 相关子集：**3/3 PASS**（ReplayMatchesSimulationTransitionsCommandsAndEvents、
  TruncatedReplayIsExplicitPartialWithExitCode3、ReplayMaxEventsLimitsDeliveryAndIsPartial）。

### 4.2 针对性 L2：旧样本转换后跑 `bb_replay`（日志在 `$BE/evidence/dev-replay/`）

样本：`$BB_LOCAL/bb_data/flight-runtime-20261226-01/replay.jsonl`（12 行，旧格式**合成**夹具；原样复制为
`legacy-source-20261226.jsonl`，SHA-256 见 `inputs.sha256`）。命令与真实退出码：

```
bb_replay_convert --input evidence/dev-replay/legacy-source-20261226.jsonl \
  --output evidence/dev-replay/converted-epoch2.jsonl --report evidence/dev-replay/convert-report-epoch2.json \
  --epoch 2 --scenario legacy-flat --mission-name legacy-flat --calibration-version cad-175g-v1
# => exit 0; rows=12 telemetryEvents=12 tmfEvents=0 droppedTruthFieldValues=0 firstEpoch=2 lastEpoch=2

bb_replay --config onboard/config/runtime/replay.yaml \
  --replay-file evidence/dev-replay/converted-epoch2.jsonl \
  --output-dir evidence/dev-replay/bb_replay-epoch2
# => exit 1; session FAULT_LATCHED, mission failed (navigation_timeout), eventsDelivered=3/12
```

`bb_replay-epoch2/replay-summary.json` 关键实测值：`initial_epoch=2`（startup log）、`epochs.initial=2, final=2,
epochTransitions=0, reanchors=0, rebases=0, staleEventsDropped=0`；`rejectedEpochInputs=0`（epoch 2 被运行时接受）；
`events.delivered=3, remaining=9, byType.telemetry=3, navigation=0`；故障原因 `navigation_timeout`（第 3 条遥测在
2.08 s 出现 armed=true/offboard=true 后，新运行时进入执行态并等待新格式 NavigationState；旧原始回放没有该估计，
转换器不伪造）。这是**预期且已记录的语义差异**：转换后的旧原始流在新栈只能作为遥测（+TMF）输入；要闭环飞行需要
旧导航估计迁移或提供独立导航记录（不在本任务范围，未用假数据替代）。

CLI 错误路径（实际退出码，日志见 `cli-*.log/.exit`）：损坏 JSON **3**（含 line=1 invalid JSON）；不支持的 Gazebo 调试
`frames.jsonl` **3**（line=1 field=stamp missing required）；输出目录不存在 **1**（output error）。转换成功时确定性：
两次转换输出字节一致（`ReplayCompatTest` 断言）；本 L2 的转换输出与报告已留档。

## 5. 未完成 / 阻塞 / 可继续

- **缺少真实旧回放录制**：仓内/本地只有旧格式合成夹具（`fixtures.py` 注释“合成数据，仅用于脱机测试”）；真实历史
  `track.csv`/Gazebo 调试 `frames.jsonl` 不是旧回放输入且含真值，未转换。真实旧 `frames.jsonl`（含 `images` npz、
  真实 `tof`/front/tag、真实时间抖动/丢帧）验证 **未做**；NPZ 读取器只用合成 npz 验证。
- **旧回放闭环不可在新栈直接完成**：旧回放输入没有导航估计与 PX4 速度向量；转换器只输出遥测+可选 TMF，不生成
  NavigationState。故转换旧样本的 `bb_replay` 以 `navigation_timeout` 退出 1（3/12 条遥测已交付）。可继续：迁移旧导航
  估计器，或定义带导航估计的旧记录/侧车格式并由转换器导入（需新契约，不应伪造）。
- **epoch>1 跨代时间回退**：因 `MissionManager`/`FlightRuntime` 目前只接受整体单调时钟（不在 D 写入范围），
  `ReplayDriver` 将新 epoch 时间**重定基**到当前+控制周期（summary `rebases/lastRebaseShiftNs`）；不是原录制绝对时刻。
  单测已覆盖 1→3 回退（8/8 交付、rebases=1、shift=40 ms）与从 epoch 5 起播（4/4 交付）。若 lead 允许改
  `MissionManager`/`FlightRuntime` 为 epoch 感知单调，驱动可改用精确 `reanchorTo` 回退，无需重定基。
- **旧 PX4 restart/frame_reset epoch**：旧回放未记录，转换器填 0；若录制中 PX4 参考变化，新 `OutputGate` 仍按参考变化
  故障（不在 D 范围）。旧 `frames.jsonl` 无对应字段可恢复。
- **旧 `images` 压缩 npz**：仅支持 ZIP_STORED（`np.savez`）；压缩 `np.savez_compressed`/ZIP64/非 uint8/uint16
  `tof.npy` 明确拒绝（exit 3）；仓内没有真实 `images` 样本，无法证实旧写盘器实际使用哪种压缩方式。
- **`bb_replay_convert` 安装项**：CMake 的 `application/*_main.cpp` 自动 glob 已生成并构建目标 `bb_replay_convert`；
  `CMakeLists.txt` 的 `install(TARGETS ...)` 列表尚未包含该新入口（D 组未改 CMake，由 lead 决定是否加入安装列表）。
- 真实 TMF8829 数据契约/驱动（B1）、真实导航/EGO 等未迁移，故旧原始流的完整语义等价闭环仍受这些上游阻塞。
