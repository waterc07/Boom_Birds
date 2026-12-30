# TMF8829 真实 ROS 输入契约与桥接（B1）

更新：2026-12-29。实现：

- `onboard/inc/perception/tof/TmfInputContract.hpp`（header-only inline；解码/校验/逐源时序门，纯逻辑、非 ROS 可单测）
- `onboard/inc/hal/ros2/TmfRosInputBridge.hpp`、`onboard/src/hal/ros2/TmfRosInputBridge.cpp`（按 `sensor_msgs/Image.encoding` 分派并保持逐源 gate）
- `onboard/inc/hal/ros2/Ros2MavrosBridge.hpp`、`onboard/src/hal/ros2/Ros2MavrosBridge.cpp`（仅 TMF 输入部分接线：新增 `tmfRawTopic` 订阅、`tmfConfig` 选项、统一 TMF 回调与计数）
- `onboard/src/tests/unit/TmfContractTest.cpp`（11 项非 ROS 测试）

状态口径：**真实发布端/驱动/MCU 协议与硬件均不存在于仓库，也未在实机上验证**。本文件定义的是一份
可用于真实驱动适配的软件输入契约与桥接实现；旧真实路径只有 `16UC1` 斜距图，不能凭本文宣称实机通过。

## 1. 旧真实路径（保持兼容、保守 fail-closed）

旧 `flight/onboard/rmuc2027_ros.py` 只订阅 `/boom_birds/tmf_slant_mm`（`sensor_msgs/Image`，`16UC1`），
没有逐区有效位、没有 `noReturnConfirmed`、没有编码/量程/标定版本字段。旧 `TofFrame(stamp, values)` 使用默认
`encoding='slant_mm'`、`valid=None`、`noReturn=False`。仓库旧栈（`companion/ros2_ws/src`、`tools`、`flight`）
未发现 TMF8829 发布端/驱动/MCU 协议。

桥的内置旧路径（`tmfTopic` 默认 `/boom_birds/tmf_slant_mm`）保持旧语义：

- `Image`: `encoding == "16UC1"`、`width == height ∈ {16,32}`、`is_bigendian == 0`；
  `step == 0` 视为紧凑 `width*2`，否则要求 `step >= width*2`；`data` 至少 `(height-1)*step + width*2`（允许行尾填充）。
- 每区按小端拼 uint16 原码转 float；不换算单位、不解释 `0`/`65535`、不做量程过滤或逐区推断。
- 输出 `TmfRawFrame`: `encoding=SlantMillimeters`、`sourceKind=RosTopic`、`zoneValidMask` 为空、
  `noReturnConfirmed=false`、`calibrationVersion` 为空；`sequence` 由桥按回调递增（被丢弃/拒绝的回调也消耗序号）。
- 全零帧仍会作为原始帧提交；`Tmf8829Processor` 因 `noReturnConfirmed=false` 判 `InvalidMeasurement`，
  `ForwardGuard` 返回 `InvalidData`，**不会**当作无目标/空闲。

新桥对旧路径额外施加逐源时序 gate（见 §4）：重复/回退 `sampleTime` 或 `sequence`、旧 epoch 帧在桥层即丢弃；
这比旧桥更严格，不改变正常递增帧的字段映射。

## 2. 增强真实契约：`tmf8829_v1` 原子包

为弥补旧路径缺少逐区有效位/显式无回波/三编码/量程/标定版本的问题，定义单消息原子包，避免跨话题（值、掩码、状态）
不同步或丢一半导致的错配：

- 话题：`Ros2MavrosOptions.tmfRawTopic`，默认 `/boom_birds/tmf_raw`（空串禁用订阅）。
- 消息：`sensor_msgs/msg/Image`。`encoding == "tmf8829_v1"`；`width == height == zonesPerSide ∈ {16,32}`；
  `is_bigendian == 0`；`step` 不参与解析（`data` 即完整原子包）；`header.stamp` 为采样时刻（经桥时间映射）。
  旧话题 `tmfTopic` 上的 `tmf8829_v1` 也会被同一回调按 encoding 识别；推荐发布到 `tmfRawTopic`。
- 桥同时订阅 `tmfTopic` 与 `tmfRawTopic`（均 `SensorDataQoS`），同一回调按 `Image.encoding` 分派：
  `tmf8829_v1` → 增强契约；`16UC1` → 旧路径；其他 → `UnsupportedFormat` 丢弃。两话题相同会在 `start()` 返回
  `ros2_bridge_tmf_topics_conflict`。

### 2.1 字节布局（小端，精确长度，无尾随字节）

| 偏移 | 长度 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | 4 | magic | ASCII `TMF1`（`54 4D 46 31`） |
| 4 | 1 | version | 必须 `1` |
| 5 | 1 | encoding | `0=slant_mm`、`1=axial_mm`、`2=axial_m` |
| 6 | 1 | zonesPerSide | `16` 或 `32`，必须等于 Image 宽/高 |
| 7 | 1 | flags | bit0=`noReturnConfirmed`；bit1..7 必须为 0 |
| 8 | 4 | rangeMm | u32 最大斜距（毫米）；`1..20000`，且不得超过对应模式 config 量程 |
| 12 | 8 | sourceSequence | u64，必须 `>0`；映射为 `TmfRawFrame.header.sequence` |
| 20 | 2 | calibrationVersionLength | u16，`<=128` |
| 22 | L | calibrationVersion | L 字节 UTF-8/不透明字节；允许空串，原样保留 |
| 22+L | N²×2 或 N²×4 | encodedValues | mm 编码为 u16×N²；`axial_m` 为 IEEE-754 float32×N² |
| 22+L+值字节 | N² | zoneValidMask | 每区 1 字节：`0`=无效/未知/丢区，非 `0`=有效 |

`N=zonesPerSide`；总长度必须严格等于 `22 + L + N²×(mm?2:4) + N²`。

### 2.2 量程、编码与校验

- `rangeMm` 是**最大斜距**（毫米）。对应 config 上限：16×16 用 `maxSlantRange16M`（默认 5000 mm），
  32×32 用 `maxSlantRangeM`（默认 2300 mm）；声明值大于 config 上限 -> `range_exceeds_config`。
  config 量程更紧时按 config 拒绝；允许声明更小量程（更保守）。
- 有效区（`mask != 0`）的编码值检查：
  - `slant_mm`: `0` 无回波；`65535` 为 uint16 无效哨兵；其余必须 `<= rangeMm`。
  - `axial_mm`: `0` 无回波；`65535` 无效哨兵；其余按 `slantMm = v / axialFactor[i]` 校验 `<= rangeMm`。
  - `axial_m`: `0` 无回波；其余按 `slantMm = v*1000 / axialFactor[i]` 校验 `<= rangeMm`；没有 65535 哨兵。
- `mask == 0` 的丢区/未知区：值保留在 `raw` 中，但不参与量程判断、不作为目标；仍要求有限且非负。
- 所有区（含 mask=0）出现 NaN/inf 或负值 -> 整帧拒绝（`non_finite_value`/`negative_value`）；
  因此真实 v1 发布端丢区必须写 `0` 或对应 mm 哨兵，不能写 NaN。
- 轴向因子由与帧分区匹配的 config FOV/宽高比按 `Tmf8829Geometry` 同一公式计算（header-only，测试交叉核对）；
  量程容差 `0.001 mm`（`1e-6 m`，覆盖 float32 与轴向因子换算舍入）。
- `65535` 在 mm 编码下允许进入 `raw`，由 `Tmf8829Processor` 记为污染/无效区；它不能作为距离，也不能让
  `ConfirmedNoTarget` 成立。`0` 只有来源显式 `noReturnConfirmed=true` 时才是确认无回波。

说明：`TmfRawFrame`/`TmfObservation` 当前没有量程字段，`rangeMm` 只在契约/桥层用于量程校验，不写入 raw/observation；
若后续回放/审计要求保存量程证据，需要扩展 `TmfTypes`（本任务未改 `common/types`）。

### 2.3 逐区有效/无回波语义（与 Processor/Guard 对齐）

| 帧内容 | Processor 结果 | Guard 行为 |
| --- | --- | --- |
| 全零，mask 全非 0，`noReturnConfirmed=true` | `ConfirmedNoTarget` | `NoTarget` |
| 全零，mask 全非 0，`noReturnConfirmed=false` | `InvalidMeasurement` | `InvalidData` |
| 命中区 + 其余 0 区，`noReturnConfirmed=true`（仿真 G-01 语义） | `ValidMeasurements`；0 区为 `ConfirmedNoTarget`；coverage=1.0 | 按走廊投影；可 `Clear`/`Obstacle` |
| 命中区 + 其余 0 区，`noReturnConfirmed=false` | `ValidMeasurements`；0 区为 `Invalid` | coverage 通常不足 -> `InvalidData`（即使覆盖足够，走廊内无效区也会 `invalid_zone_in_corridor`） |
| 任意丢区 `mask=0`（即使值为 0 或 65535）且无有效回波 | `InvalidMeasurement`（丢区为 Invalid，剩余 0 区即使确认也无目标） | `InvalidData` |
| 混合帧中 `mask=0` 丢区 | 该区 `Invalid`；其余按 0/回波分类；状态仍可 `ValidMeasurements` | coverage/走廊未知策略保守阻塞或放行（不把丢区当无回波） |

桥层不做业务推断：`noReturnConfirmed` 只来自 wire flag；`zoneValidMask` 只来自 wire 字节；缺失区域/字节
由长度校验直接拒收，不用默认值补齐。

### 2.4 拒绝原因（`TmfContractResult.reason`）

- `UnsupportedFormat`: `unsupported_image_encoding`, `invalid_image_dimensions`, `big_endian_unsupported`, `invalid_step`
- `InvalidPacket`: `truncated_packet`, `trailing_bytes`, `bad_magic`, `unsupported_packet_version`,
  `unsupported_encoding`, `invalid_zones`, `zones_mismatch`, `invalid_flags`, `invalid_range`,
  `range_exceeds_config`, `missing_sequence`, `calibration_version_too_long`, `non_finite_value`,
  `negative_value`, `value_out_of_range`, `invalid_tmf_config`, `truncated_image`
- `DuplicateOrRollback`: `duplicate_sequence`, `rollback_sequence`, `duplicate_sample_time`, `sample_time_rollback`
- `StaleEpoch`: `stale_epoch`；`InvalidHeader`: `invalid_header`

## 3. 时间戳、epoch、序号与来源映射

回调时间映射继续沿用 ROS 桥规则（`mapMessageTime`）：`sampleTime = header.stamp + (nowRuntime - rosNow)`，
`receiveTime = publishTime = nowRuntime`；`header.stamp <= 0` 或 `> rosNow + 100ms` 直接丢弃（计数
`dropped_zero_stamp`/`dropped_future_stamp`）。`header.epoch = clock->epoch()`（业务 epoch），`sessionId=0`，
`sourceId=3`。增强包的 `sourceSequence` 写入 `TmfRawFrame.header.sequence`；旧路径仍用回调递增序号。
业务 epoch 是业务时域概念，不放在 wire 包里；驱动若重启导致序号/时间回退，gate 会拒绝，需等业务 epoch 变化/重启桥。

## 4. 逐源时序 gate（`TmfInputGate`）

每个输入源（旧 16UC1 / 增强 v1）分别持有独立 gate；桥层先拒收，`FlightRuntime` 入口仍二次校验 epoch 与单调性。
规则：

1. `frame.header.valid` 必须为真，否则 `invalid_header`；
2. `frame.header.epoch` 必须等于当前业务 epoch，否则 `stale_epoch`（旧 epoch 不重置/不推进基准）；
3. `sequence > 0`，同 epoch 内严格递增；相等 -> `duplicate_sequence`，回退 -> `rollback_sequence`；
4. `sampleTime` 同 epoch 内严格递增；相等 -> `duplicate_sample_time`，回退 -> `sample_time_rollback`；
5. 首次接收或业务 epoch 变化后首帧重置基准并接受。

## 5. 桥接入与计数

- `Ros2MavrosOptions` 新增：`tmfRawTopic`（默认 `/boom_birds/tmf_raw`，空串禁用）与 `tmfConfig`（默认值与
  `onboard.yaml` 一致：32/2.3 m、16/5.0 m）。旧 `tmfTopic` 语义不变。
- 订阅：`tmfTopic` 与 `tmfRawTopic` 均 `SensorDataQoS`，同一回调；`start()` 重置 gate/计数；`stop()` join 后 reset。
- 计数：`tmfFrames`（accepted）、`droppedUnsupportedTmf`（格式）、`droppedInvalidTmf`（包损坏/缺区/越界/非有限）、
  `droppedOutOfOrderTmf`（重复/回退/旧 epoch/无效 header）；停止摘要打印
  `dropped_tmf_format/dropped_tmf_invalid/dropped_tmf_order`。
- 被拒帧不调用 `TmfHandler`，因此不会进入 `FlightRuntime::submitTmf`/输入队列；accepted 帧由既有
  `OnboardDriver` 的 TMF handler 调用 `runtime->submitTmf(frame)` 写入输入队列（`bb_core`/`bb_onboard` ROS 模式）。

### 5.1 最小接线建议（不改 application/ 的前提下）

`OnboardDriver` 当前使用默认 `Ros2MavrosOptions`：`tmfTopic=/boom_birds/tmf_slant_mm`、`tmfRawTopic=/boom_birds/tmf_raw`、
`tmfConfig={}`（默认 32×32/2.3 m、16×16/5.0 m），与 `onboard.yaml` 一致，因此当前配置无需改动即可工作。
若 E1/lead 要让配置改动生效，最小 diff：

~~~cpp
Ros2MavrosOptions rosOptions;
rosOptions.tmfTopic = config.sensor.cameras.tmfTopic;
rosOptions.tmfConfig = config.sensor.tmf;   // 量程上限/分区模式配置生效
~~~

若还需 YAML 可配 `tmf_raw_topic`，需 E1 在 `SensorConfig`/ConfigLoader 增加字段并透传；本任务未改 config/、application/。

### 5.2 未改动的既有文件/文档

- 未改 `onboard/CMakeLists.txt`、`onboard/tests/CMakeLists.txt`、`onboard/src/navigation/README.md`、`docs/*`、`onboard/docs/*`、
  `onboard/src/runtime/FlightRuntime/*`、`onboard/src/application/*`、图像/速度桥逻辑。
- `onboard/src/hal/ros2/README.md` 的 TMF 小节（旧 16UC1 描述）未由本任务修改；以本文为准，建议 lead 后续合并。
- `Ros2MavrosBridge` 只改 TMF 选项、TMF 回调/计数/订阅与 start/stop 的 TMF 重置；图像/速度/导航/输出逻辑未动。

## 6. 验证记录（2026-12-29，WSL Ubuntu-24.04，g++ 13.3.0，ROS 2 Jazzy）

1. 非 ROS：`TmfContractTest`（`onboard/src/tests/unit/TmfContractTest.cpp`）覆盖旧 16UC1 兼容、三编码、逐区掩码/无回波、
   重复/回退/旧 epoch gate、缺区/越界/非有限拒绝、仿真 noReturn 语义不回退、Guard 链路保守性；
   手动独立构建 11/11 PASS；共享 Debug 构建 `unit_TmfContractTest` 11/11 PASS；含契约轴向因子/量程边界与 `Tmf8829Geometry` 交叉核对。
2. ROS 构建：`build-ros` 目标 `integration_ros2_bridge_smoke` 构建成功（`bb_hal_ros2`/`bb_perception`/link 全通过，无 CMake 改动）。
3. 既有 ROS smoke：`integration_ros2_bridge_smoke` 在独立 DDS domain 193 下 PASS（旧 16UC1 TMF 16/32、零 stamp 丢弃、
   mono8 格式拒绝、停止摘要含新计数均通过）。
4. 临时 ROS 适配层验证（不落库）：直接以 `sensor_msgs/Image` 调用 `TmfRosInputBridge::acceptImage`，覆盖 v1 axial_m
   解析/序号/标定/掩码/noReturn、重放/回退拒绝、旧 16UC1 路径与独立 gate、格式/缺包/非有限拒绝：PASS。
5. 临时 raw-topic 端到端环回（不落库）：构造 `Ros2MavrosBridge`（默认 `tmfRawTopic=/boom_birds/tmf_raw`）与本进程 fake publisher，
   发布 `tmf8829_v1` 包，验证桥订阅→handler 输出 `TmfRawFrame`（sequence=77、axial_m、mask/noReturn/calibration）与 Processor 语义；
   重放同序号帧被 gate 拒绝（`dropped_tmf_order=1`，日志 `out_of_order: reason=duplicate_sequence`），下一序号 78 接受：
   `TMF_RAW_SMOKE PASS`。
6. 未验证：真实 TMF8829 驱动/MCU/ROS 发布端、真实量程/掩码/noReturn 状态位、真实时间戳、以及真实 MAVROS/PX4 联调；
   本桥只做软件契约、字段校验与合成消息验证。
