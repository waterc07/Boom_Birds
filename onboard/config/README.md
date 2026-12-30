# onboard/config：运行配置与标定加载

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程；实现文件为 `onboard/src/config/ConfigLoader.cpp`（接口见 `ConfigLoader.hpp`），
运行配置在 `onboard/config/runtime/`，标定在 `onboard/config/calibration/`。
本模块只负责**严格解析与校验**，不启动应用、不写日志、不连接设备、不授予真实输出权限。

## 文件清单

| 路径 | 用途 |
| --- | --- |
| `onboard/src/config/ConfigLoader.cpp` | `loadApplicationConfig`、`loadCalibration` 实现与全部校验 |
| `onboard/config/runtime/onboard.yaml` | 机载入口默认配置：`mode: onboard`、`dry_run`、`hardware_verified: false` |
| `onboard/config/runtime/simulation.yaml` | 仿真入口配置：`mode: simulation`、`simulation_only`、`hardware_verified: false` |
| `onboard/config/runtime/replay.yaml` | 回放入口配置：`mode: replay`、`dry_run`、`hardware_verified: false`、显式 `replay_file` |
| `onboard/config/calibration/tof_cad_reference.yaml` | 175 g 机体 TMF8829 CAD 安装偏移，`provenance: cad_derived_unverified` |
| `onboard/config/missions/hover.yaml` | 三份运行配置引用的本地悬停任务（由任务模块提供；ConfigLoader 只要求 `mission_file` 非空，不解析任务内容） |
| `onboard/src/tests/unit/ConfigLoaderTest.cpp` | GTest 覆盖（19 项，见“验证”一节） |

标定来源说明：`tof_mount.offset_body_flu_m` 使用现有 175 g CAD 中心偏移
`(0.05608412694438869, 0.00082871272153067, 0.01911856477543360)` 米，版本 `cad-175g-v1`。
该值标注为 `cad_derived_unverified`：来自 CAD 导出，**不是**台架/实机测量结果；本轮配置任务未重新测量或复核 CAD 导出过程。
因此它只能用于 `dry_run` 和仿真软件闭环，不能作为真实硬件输出的准入依据。

## 接口与错误格式

~~~cpp
ApplicationConfig loadApplicationConfig(const std::filesystem::path& path, ApplicationMode expectedMode);
void loadCalibration(ApplicationConfig& config, const std::filesystem::path& path);
~~~

- `loadApplicationConfig`：读取并校验全部 YAML 字段，绑定 `expectedMode`，解析所有路径，内部调用 `loadCalibration` 填充 `sensor.tofMount`，返回完整 `ApplicationConfig`。
  - `config.configPath` 存配置文件绝对路径（`lexically_normal`）。
  - `config.allowRealOutput` 始终为 `false`，只能由命令行显式授权；YAML 不得设置该字段。
- `loadCalibration`：可独立调用；只解析标定文件并填充 `sensor.tofMount`，不修改 `calibrationFile` / `configPath`。
  - 独立调用时 `config.mode` 与 `config.output.authorization` 必须已设置，才能执行“Onboard + RealHardware 必须 measured”这一跨文件校验。
- 所有失败抛 `ConfigError`。消息格式固定为
  `config error [file=<绝对文件路径>] [key=<键路径>]: <原因>`。
  应用配置错误的 `file` 是应用配置文件，`key` 如 `logging.queue_capacity`；标定内容错误的 `file` 是标定文件，`key` 如 `tof_mount.provenance`；
  标定文件缺失时 `file` 是应用配置文件、`key` 是 `calibration_file`，原因中包含解析后的标定路径。
- 错误不回退到结构体默认值：普通字段缺键即报错。

## 严格校验规则

1. `schema: 1` 必填且必须等于 `kConfigSchemaVersion`（当前 1）；标定文件同样要求 `schema: 1`。
2. 所有映射块只允许下文列出的键；**未知顶层键、未知嵌套键、重复键**均报错（`allow_real_output` 出现在 YAML 中按未知顶层键拒绝）。
3. 普通字段全部必填；仅以下字段按条件/可选处理：
   - `mission_file`：`mission_source: config` 时必填且非空；`simulation` / `dock` 时可省略或为空串，省略时存空串。
   - `replay_file`：`mode: replay` 时必填且非空；其他模式可省略或为空串，省略时存空串。
   - `replay_output_directory`：可选；省略或空串时存空串。
4. 类型严格：映射/序列/标量类型必须匹配；布尔仅接受小写 `true` / `false`；整数按十进制整数解析，不接受小数或指数写法；
   `*_ms` 字段必须是整数毫秒；浮点数必须是有限值（`.nan`、`.inf`、溢出文本均拒绝）。
5. 枚举值大小写敏感，仅接受表中所列字符串。
6. 数值范围与字段间约束见下表。范围端点 `[ ]` 为闭区间，`( )` 为开区间；`kMaxDurationMs = 3600000`（1 小时）。

### 顶层键

| 键 | 类型 | 必填 | 说明 |
| --- | --- | --- | --- |
| `schema` | 整数 | 是 | 必须为 `1` |
| `mode` | 枚举 | 是 | `onboard` / `simulation` / `replay`；必须等于 `expectedMode`，否则报 `mode` 不匹配 |
| `logging` | 映射 | 是 | 见下 |
| `sensor` | 映射 | 是 | 见下；TMF 安装偏移只来自标定文件，不在传感器块内 |
| `algorithm` | 映射 | 是 | 见下 |
| `output` | 映射 | 是 | 见下 |
| `calibration_file` | 路径 | 是 | 非空；相对配置文件目录解析；必须是存在且可读的常规文件，内容随即校验 |
| `mission_source` | 枚举 | 是 | `config` / `simulation` / `dock` |
| `mission_file` | 路径 | 条件 | 仅 `mission_source: config` 必填非空；不检查文件存在性 |
| `mavros_namespace` | 字符串 | 是 | 非空、以 `/` 开头、不含空白 |
| `replay_file` | 路径 | 条件 | 仅 `mode: replay` 必填非空；不检查文件存在性（由回放应用检查并报明确错误） |
| `replay_output_directory` | 路径 | 否 | 可省略或空串；非空时解析为绝对路径 |

### `logging`

| 键 | 类型 | 范围 / 取值 | 说明 |
| --- | --- | --- | --- |
| `directory` | 字符串 | 非空 | 原样保存，不按配置目录解析；由日志模块按运行目录解释 |
| `queue_capacity` | 无符号整数 | `[1, 4294967295]` | 日志队列容量，必须 `> 0` |
| `level` | 枚举 | `trace` / `debug` / `info` / `warn` / `error` / `critical` | 运行日志级别 |
| `console` | 布尔 | `true` / `false` | 是否输出到控制台 |
| `flush_timeout_ms` | 整数毫秒 | `[1, 3600000]` | 刷盘超时，必须 `> 0` |

### `sensor.tmf` 与 `sensor.cameras`

| 键 | 类型 | 范围 / 取值 | 说明 |
| --- | --- | --- | --- |
| `sensor.tmf.zones_per_side` | 整数 | `16` 或 `32` | TMF8829 分区边长；16×16 对应 `max_slant_range_16_m` |
| `sensor.tmf.encoding` | 枚举 | `slant_mm` / `axial_mm` / `axial_m` | 原始数值口径 |
| `sensor.tmf.fov_diagonal_deg` | 浮点 | `(0, 180)` 度 | 对角视场；80° 为旧仿真模型初值，器件实测后须更新 |
| `sensor.tmf.aspect_ratio` | 浮点 | `(0, 10]` | 宽高比 |
| `sensor.tmf.max_slant_range_m` | 浮点 | `(0, 20]` 米 | 32×32 标称最大斜距 |
| `sensor.tmf.max_slant_range_16_m` | 浮点 | `(0, 20]` 米 | 16×16 最大斜距 |
| `sensor.cameras.enabled` | 布尔 | `true` / `false` | 相机采集开关 |
| `sensor.cameras.front_topic` | 字符串 | 非空 | 前视话题 |
| `sensor.cameras.down_topic` | 字符串 | 非空 | 下视话题 |
| `sensor.cameras.tmf_topic` | 字符串 | 非空 | TMF 话题 |
| `sensor.cameras.capture_width` | 整数 | `[1, 8192]` 像素 | 采集宽度 |
| `sensor.cameras.capture_height` | 整数 | `[1, 8192]` 像素 | 采集高度 |
| `sensor.cameras.capture_rate_hz` | 整数 | `[1, 240]` Hz | 采集频率 |
| `sensor.cameras.device_path` | 字符串 | 可为空串 | 设备路径；无设备时显式写 `""` |

### `algorithm.velocity`（速度导引）

| 键 | 类型 | 范围 / 取值 |
| --- | --- | --- |
| `kp`、`kv` | 3 元浮点序列 | 每个分量 `[0, 100]`，全部有限 |
| `max_velocity_mps` | 浮点 | `(0, 20]` |
| `max_command_velocity_mps` | 浮点 | `(0, max_velocity_mps]` |
| `max_acceleration_mps2` | 浮点 | `(0, 50]` |
| `max_position_error_m` | 浮点 | `(0, 100]` |
| `max_feedback_velocity_error_mps` | 浮点 | `(0, max_velocity_mps]` |
| `max_tilt_rad` | 浮点 | `(0, π/2)` |
| `alignment_samples` | 整数 | `[1, 10000]` |
| `alignment_tilt_rad` | 浮点 | `(0, π/2)` 且 `<= max_tilt_rad` |
| `alignment_tolerance_rad` | 浮点 | `(0, alignment_tilt_rad]` |
| `reset_position_margin_m` | 浮点 | `[0, 10]` |
| `alignment_stable_speed_mps` | 浮点 | `(0, max_velocity_mps]` |
| `acceleration_feedforward` | 布尔 | `true` / `false` |
| `max_step_gap_s` | 浮点 | `(0, 10]` 秒 |
| `initial_step_s` | 浮点 | `(0, max_step_gap_s]` 秒 |

### `algorithm.guard`（前向 TMF 走廊守卫）

| 键 | 类型 | 范围 / 取值 |
| --- | --- | --- |
| `enabled` | 布尔 | `true` / `false` |
| `stop_on_invalid_tmf` | 布尔 | **仅 `true`**（`false` 被 ConfigLoader 拒绝：无效 TMF 始终阻塞，fail-closed 不可关闭） |
| `stop_on_stale_tmf` | 布尔 | **仅 `true`**（`false` 被拒绝，同上） |
| `minimum_valid_zone_ratio` | 浮点 | `(0, 1]`；`ValidMeasurements` 帧有效区（目标+确认无目标）占比下限；不足 -> Guard `InvalidData`；交付配置为 `0.25` |
| `vertical_half_height_m` | 浮点 | `(0, 5]` 米 |
| `lane_half_width_m` | 浮点 | `(0, 5]` 米 |
| `docking_half_width_m` | 浮点 | `(0, lane_half_width_m]` 米 |
| `docking_radius_m` | 浮点 | `(0, 50]` 米 |
| `docking_speed_threshold_mps` | 浮点 | `(0, 20]` |
| `lane_width_slope` | 浮点 | `[0, 5]` |
| `lane_width_speed_span_mps` | 浮点 | `(0, 20]` |
| `min_speed_for_dynamic_lane_mps` | 浮点 | `[0, lane_width_speed_span_mps]` |
| `reaction_time_s` | 浮点 | `(0, 10]` 秒，必须 `> 0` |
| `braking_deceleration_mps2` | 浮点 | `(0, 100]`，启动期还校验 `<= algorithm.velocity.max_acceleration_mps2`（F-17）；交付配置 0.3 与控制器 0.3 一致 |
| `stop_margin_m` | 浮点 | `[0, 10]` 米 |
| `min_lane_length_m` | 浮点 | `(0, 20]` 米 |

### `algorithm.timing`

| 键 | 类型 | 范围 |
| --- | --- | --- |
| `control_period_ms` | 整数毫秒 | `[1, 1000]`（即 1–1000 ms） |
| `background_period_ms` | 整数毫秒 | `[1, 3600000]` |
| `telemetry_timeout_ms` | 整数毫秒 | `[1, 3600000]`，必须 `> 0` |
| `navigation_timeout_ms` | 整数毫秒 | `[1, 3600000]`，必须 `> 0` |
| `tmf_freshness_ms` | 整数毫秒 | `[1, 3600000]` |
| `telemetry_stall_ms` | 整数毫秒 | `[1, 3600000]` |
| `velocity_feedback_timeout_ms` | 整数毫秒 | `[1, 3600000]`；real_hardware 连续缺失有效 PX4 速度估计的容忍上限（默认 3000 ms），达到即 fail-closed 闭锁（FaultLatched，不可恢复）；短时缺失保持不闭锁；仅 real_hardware 生效；MAVROS `velocity_local` 发布频率需满足 150 ms 窗口（>`6.7 Hz）；阈值可配、无关闭开关，需台架标定 |
| `command_validity_ms` | 整数毫秒 | `[1, 3600000]` |
| `min_prestream_ms` | 整数毫秒 | `[1, 3600000]` |
| `startup_timeout_ms` | 整数毫秒 | `[1, 3600000]`，必须 `> 0` |
| `shutdown_timeout_ms` | 整数毫秒 | `[1, 3600000]`，必须 `> 0` |

### `output`

| 键 | 类型 | 范围 / 取值 | 说明 |
| --- | --- | --- | --- |
| `authorization` | 枚举 | `dry_run` / `simulation_only` / `real_hardware` | 必须与 `mode` 兼容，见下节 |
| `hardware_verified` | 布尔 | `true` / `false` | 仅真实链路经台架/实机验收后才可为 `true`；`real_hardware` 必须为 `true` |
| `max_command_age_ms` | 整数毫秒 | `[1, 3600000]` | 命令最大年龄，必须 `> 0` |
| `future_tolerance_ms` | 整数毫秒 | `[0, 3600000]` | 未来时间戳容差，允许 `0` |
| `max_telemetry_age_ms` | 整数毫秒 | `[1, 3600000]` | 遥测最大年龄，必须 `> 0` |
| `max_navigation_age_ms` | 整数毫秒 | `[1, 3600000]` | 导航最大年龄，必须 `> 0` |
| `min_prestream_ms` | 整数毫秒 | `[1, 3600000]` | 最小预发送时长，必须 `> 0` |
| `require_prestream` | 布尔 | `true` / `false` | 是否强制预发送 |
| `require_offboard_readback` | 布尔 | `true` / `false` | 是否要求 Offboard 回读 |
| `expected_producer_id` | 无符号整数 | `[1, 4294967295]` | 期望的指令生产者 ID，必须 `> 0` |

## 启动期不变量（2026-12-29，F-12 / F-17）

ConfigLoader 在加载时校验以下运行时不变量，避免“配置可加载但到飞行阶段才失败/静默失效”：

- `algorithm.velocity.kp` 三个分量必须 > 0（与 `VelocityController::configValid` 同条件）；
- `algorithm.velocity.alignment_samples >= 2`；
- `algorithm.timing.min_prestream_ms` 与 `output.min_prestream_ms` 必须相等（两处重复键必须一致，报错键为 `algorithm.timing.min_prestream_ms`）；
- `algorithm.timing.telemetry_timeout_ms <= output.max_telemetry_age_ms`、`navigation_timeout_ms <= output.max_navigation_age_ms`（控制层容差不得大于出口 gate 容差）；
- `algorithm.guard.braking_deceleration_mps2 <= algorithm.velocity.max_acceleration_mps2`（F-17：Guard 停机距离假设不得比速度控制器实际可达减速度更乐观；报错键 `algorithm.guard.braking_deceleration_mps2`）；
- `algorithm.timing.telemetry_stall_ms` 已接入 `FlightSession`（新会话使用该值；缺省 150 ms 与旧硬编码一致）。
- `algorithm.timing.velocity_feedback_timeout_ms` 为 real_hardware 速度估计未就绪容忍上限（默认 3000 ms；范围 `[1, 3600000]`，0 被范围校验拒绝）：短时缺失保持不闭锁，连续缺失达到该值 → `fail("px4_velocity_estimate_unavailable_timeout")` 闭锁（F-04/R5-01；仅 real_hardware 生效，见交付 §7-1）；新任务/新会话重置计时（R6-02）；≥阈值后 FaultLatched 不可恢复，未提供关闭开关，需台架标定（R6-04）。
- **消费者**：`algorithm.timing.shutdown_timeout_ms` 已由 `ProcessSupervisor`（`bb_onboard`/`bb_simulation`/`bb_replay`）消费为优雅关停宽限（SIGTERM 后等待，超时 SIGKILL；默认 3000 ms，配置不可读/非法回退 5000 ms）。`startup_timeout_ms` 仅用于 SIH/SITL 启动时等待 setpoint 订阅者。相关测试见 `ConfigLoaderTest.RejectsOutOfRangeAndNonFiniteValues` 与
  `integration_FlightRuntimeBehaviorTest.TelemetryStallUsesConfiguredValue`。

## 模式、输出授权与实机门槛

| 配置 `mode` | 允许的 `output.authorization` | 拒绝的示例 |
| --- | --- | --- |
| `onboard` | `dry_run`；满足全部实机门槛时为 `real_hardware` | `simulation_only`（报 `output.authorization`） |
| `simulation` | `dry_run`、`simulation_only` | `real_hardware`（报 `output.authorization`） |
| `replay` | 仅 `dry_run` | `simulation_only`、`real_hardware`（报 `output.authorization`） |

额外规则：

- `mode` 必须等于 `loadApplicationConfig` 的 `expectedMode`；不匹配在 `mode` 报错。
- `output.authorization: real_hardware` 无论哪种模式都要求 `output.hardware_verified: true`，否则在 `output.hardware_verified` 报错；
  由于 `simulation` / `replay` 已拒绝 `real_hardware`，实际只有 `onboard` 可能启用真实输出。
- `onboard` + `real_hardware` 还要求标定 `tof_mount.provenance` 为 `measured`，否则加载标定时在 `tof_mount.provenance` 报错。
- `real_hardware` 下不允许用 YAML 关闭安全保护或放大到失去意义（G-03/G-09）：
  - 必须 `output.require_prestream: true`、`output.require_offboard_readback: true`、`output.min_prestream_ms >= 2000`；
  - 必须 `algorithm.guard.enabled: true`、`algorithm.guard.minimum_valid_zone_ratio >= 0.25`；
  - 安全窗口上限 1000 ms：`algorithm.timing.{telemetry_timeout_ms,navigation_timeout_ms,tmf_freshness_ms}`、
    `output.{max_command_age_ms,max_telemetry_age_ms,max_navigation_age_ms}`；
  - 运动/位置/倾角保护上限：`max_velocity_mps <= 5.0`、`max_command_velocity_mps <= 2.0`、`max_acceleration_mps2 <= 5.0`、
    `max_position_error_m <= 2.0`、`max_tilt_rad <= 45°`。
  - 违反时分别报对应键；`ConfigLoaderTest.RejectsRealHardwareWithDisabledSafetyGates` 覆盖上述负向与全开对照组。
  - 这些上限是 fail-closed 配置边界，不代表实机参数已标定/验收。
- `real_hardware` 下不允许用 YAML 关闭安全保护：必须 `output.require_prestream: true`、`output.require_offboard_readback: true`、
  `output.min_prestream_ms >= 2000`、`algorithm.guard.stop_on_invalid_tmf: true`、`algorithm.guard.stop_on_stale_tmf: true`；
  违反时分别报 `output.require_prestream`、`output.require_offboard_readback`、`output.min_prestream_ms` 或
  `algorithm.guard.stop_on_invalid_tmf`。`ConfigLoaderTest.RejectsRealHardwareWithDisabledSafetyGates` 覆盖负向与全开对照组。
- YAML 通过全部检查也不等于获得真实发送权：`config.allowRealOutput` 恒为 `false`，必须由命令行另外显式授权；发送前仍由 `OutputGate` 检查硬件门槛和时效。
- 三份交付运行配置均显式声明 `hardware_verified: false` 且未启用真实输出；`onboard.yaml` 使用 `dry_run`，明确只做记录，不写真实链路。

## 标定文件契约

`onboard/config/calibration/tof_cad_reference.yaml`：

~~~yaml
schema: 1
tof_mount:
  offset_body_flu_m: [0.05608412694438869, 0.00082871272153067, 0.01911856477543360]
  version: cad-175g-v1
  provenance: cad_derived_unverified
~~~

- 顶层只允许 `schema`、`tof_mount`；`tof_mount` 只允许 `offset_body_flu_m`、`version`、`provenance`；三者必填，未知/重复键拒绝。
- `offset_body_flu_m`：必须为 3 元浮点序列且每个分量有限（单位米，机体 FLU）；不额外设幅值上限。
- `version`：非空字符串（含纯空白视为空）。
- `provenance`：仅 `measured`、`cad_derived_unverified`、`simulation_configured`。
- 跨文件规则：`config.mode == Onboard` 且 `config.output.authorization == RealHardware` 时，`provenance` 必须为 `measured`。
  `dry_run`、`simulation`、`replay` 允许任一合法 provenance；但 `cad_derived_unverified` 仅表示“CAD 推导、未经实测验证”，不构成实机标定证据。
- 标定文件缺失/不是常规文件：在应用配置的 `calibration_file` 报错并给出解析后路径；标定语法、缺键、未知键、非法值等：
  在标定文件对应键路径报错（如 `tof_mount.provenance`、`tof_mount.version`、`tof_mount.offset_body_flu_m[0]`）。

## 路径解析

- `calibration_file`、`mission_file`、`replay_file`、`replay_output_directory`：相对路径按**配置文件所在目录**解析为绝对路径（`lexically_normal`）并存入 `ApplicationConfig`；
  已是绝对路径时保留并规范化；空串保持空串。
- `loadApplicationConfig` 不检查 `mission_file` 与 `replay_file` 是否存在：任务加载器和回放应用在消费时检查并报明确错误。
  `calibration_file` 则在加载阶段检查存在性并完整解析。
- `onboard/config/runtime/onboard.yaml` 与 `simulation.yaml`：`calibration_file: ../calibration/tof_cad_reference.yaml`、
  `mission_file: ../missions/hover.yaml`，解析到 `onboard/config/calibration/tof_cad_reference.yaml` 与 `onboard/config/missions/hover.yaml`。
- `onboard/config/runtime/replay.yaml`：`replay_file: ../../tests/fixtures/replay/basic_replay.jsonl`，
  从 `onboard/config/runtime/` 出发 `../..` 到 `onboard/`，解析到 `onboard/tests/fixtures/replay/basic_replay.jsonl`（由仿真/回放组创建；ConfigLoader 不检查其存在性）。
- `logging.directory` 保留 YAML 原字符串（只校验非空），不转换为绝对路径；由日志模块决定相对运行目录的落盘位置。

## 三份运行配置概览

| 文件 | mode | output.authorization | hardware_verified | calibration_file | mission | replay_file |
| --- | --- | --- | --- | --- | --- | --- |
| `runtime/onboard.yaml` | `onboard` | `dry_run` | `false` | `../calibration/tof_cad_reference.yaml` | `config` / `../missions/hover.yaml` | `""` |
| `runtime/simulation.yaml` | `simulation` | `simulation_only` | `false` | `../calibration/tof_cad_reference.yaml` | `config` / `../missions/hover.yaml` | `""` |
| `runtime/replay.yaml` | `replay` | `dry_run` | `false` | `../calibration/tof_cad_reference.yaml` | `config` / `../missions/hover.yaml` | `../../tests/fixtures/replay/basic_replay.jsonl` |

三份配置均显式写出全部普通字段（含 `replay_file: ""`、`replay_output_directory: ""`、`device_path: ""`），不依赖加载器默认值。
参数值与头文件默认值一致：`kp/kv=(2,2,2)/(1,1,1)`、`max_velocity_mps=2.0`、`max_command_velocity_mps=0.3`、
`max_acceleration_mps2=0.3`、`control_period_ms=20`、`telemetry_timeout_ms=150`、`max_command_age_ms=60`、`min_prestream_ms=2000` 等；
`max_tilt_rad=0.3490658504`。环境为 175 g 机体、TMF 32×32、斜距毫米编码；这些是软件初值，不代表实测性能或实机准入。

## 启动日志字段与 dry-run 标定说明

ConfigLoader 自身不写日志；应用启动时必须将下列字段与配置一起输出，便于审计授权与标定来源（`onboard.yaml` 注释中也已列出）：

- `mode`、`output.authorization`、`output.hardware_verified`、`allow_real_output`（`config.allowRealOutput` 是否被 CLI 授权）；
- `sensor.tof_mount.calibration_version`、`sensor.tof_mount.provenance`、实际解析的 `calibration_file`；
- `config_path`、`mission_source` / `mission_file`，以及回放模式的 `replay_file`（和可选的 `replay_output_directory`）。

dry-run 与 CAD 标定说明：

- `onboard.yaml` 显式配置 `output.authorization: dry_run`、`output.hardware_verified: false`，标定使用 `cad_derived_unverified`；
  这在 `dry_run` 下是允许的，但日志必须显示 `provenance=cad_derived_unverified` 与 `hardware_verified=false`，避免被误读为实机验收通过。
- 任何把 `onboard` 输出改为 `real_hardware` 的配置，必须同时写 `hardware_verified: true` 并把标定替换为 `provenance: measured`（`version` 与 offset 也须来自实测）；
  否则分别在 `output.hardware_verified` 或 `tof_mount.provenance` 拒绝加载。
- 回放/仿真配置即使把 `hardware_verified` 写成 `true`，也不能启用 `real_hardware`；回放仅 `dry_run`，仿真不接受 `real_hardware`。

## 验证

测试文件：`onboard/src/tests/unit/ConfigLoaderTest.cpp`。2026-12-29 在 WSL Ubuntu-24.04、g++ 13.3.0、yaml-cpp 0.8.0、GTest 1.14.0 下，
在仓库根用独立临时输出目录执行（不触碰正式 `.build`）：

~~~bash
g++ -std=c++20 -DBB_VEHICLE_ID=1 -Ionboard -I/usr/include/eigen3 -Wall -Wextra -Wpedantic \
  onboard/src/config/ConfigLoader.cpp onboard/src/tests/unit/ConfigLoaderTest.cpp \
  -lgtest -lgtest_main -lyaml-cpp -pthread -o "<tmp>/config_loader_test"
"<tmp>/config_loader_test" --gtest_color=no
~~~

结果：**19/19 PASS**。测试列表：

| 测试 | 覆盖 |
| --- | --- |
| `LoadsAllFields` | 全字段自定义值正常加载，含非默认 mode/路径/枚举/向量/守卫/时序/输出 |
| `LoadsDeliveredRuntimeConfigs` | 三份 runtime YAML 以对应模式加载；绝对路径、CAD 偏移/版本/provenance、输出授权与回放路径断言 |
| `ResolvesRelativePathsAgainstConfigDirectory` | 四个路径字段相对配置目录解析、绝对路径保留、空串语义 |
| `RejectsMissingRequiredKey` | 缺 `logging.queue_capacity`、`mode`、`output.hardware_verified` |
| `RejectsTypeMismatch` | 字符串/布尔/向量长度/整数/`mode` 类型错误 |
| `RejectsOutOfRangeAndNonFiniteValues` | 容量 0、`control_period_ms` 0/1001、timeout 0、守卫参数越界与耦合、`.nan`/`.inf`、速度耦合、producer 0、非法 level/namespace/zones/fov 等 |
| `RejectsUnknownKeys` | 顶层未知键、`allow_real_output`、`logging` 与 `algorithm.velocity` 嵌套未知键 |
| `RejectsModeMismatchAndInvalidMode` | `mode` 与 `expectedMode` 不一致；非法模式字符串 |
| `RejectsReplayRealHardwareOutput` | replay 拒绝 `real_hardware`（即使 `hardware_verified: true`）与 `simulation_only` |
| `RejectsSimulationRealHardwareOutput` | simulation 拒绝 `real_hardware` |
| `RejectsOnboardSimulationOnlyOutput` | onboard 拒绝 `simulation_only` |
| `RejectsRealHardwareWithoutHardwareVerification` | onboard `real_hardware` + `hardware_verified: false` 被拒 |
| `RejectsOnboardRealHardwareWithUnverifiedCalibration` | onboard `real_hardware` + `hardware_verified: true` 但 CAD 标定被拒 |
| `AcceptsOnboardRealHardwareWithMeasuredCalibration` | `measured` 标定 + 显式验证可通过；`allowRealOutput` 仍为 `false` |
| `RejectsMissingCalibrationFile` | 标定文件不存在、`calibration_file` 缺键 |
| `RejectsInvalidCalibrationContent` | 坏 provenance、空 provenance/version、非有限/短 offset、缺 provenance、未知键、坏 schema、onboard real_hardware + CAD |
| `LoadCalibrationStandalone` | 独立 `loadCalibration` 填充 `sensor.tofMount`、不改 `calibrationFile`、CAD→measured 门槛、缺失文件报错 |
| `ValidatesMissionSourceAndConditionalMissionFile` | `mission_source` 三值解析；`config` 源缺/空 `mission_file` 报错；`simulation`/`dock` 可空；非法源报错 |
| `RequiresReplayFileInReplayMode` | replay 的空串/纯空白/缺键 `replay_file` 报错；其他模式可空且不检查存在性 |

未在本任务验证/范围外：

- 未运行 lead 维护的正式 CMake 目标与完整工程构建（本任务按要求仅做独立 g++ 编译与 GTest 临时二进制；临时目录已清理）。
- 未检查 `onboard/tests/fixtures/replay/basic_replay.jsonl` 是否存在（加载器只要求 `replay_file` 非空；fixture 由仿真/回放组创建，消费端检查）。
- 未解析任务 YAML、未做回放、未连接设备、未做任何硬件或实机验证；175 g CAD 偏移未重新测量。
- 应用启动日志字段需要应用入口实际输出；本模块仅提供 `ApplicationConfig` 字段与 README 约定。

## 导航避障开关（2026-12-29）

- `algorithm.avoidance.enabled`（可选，缺省 `false`）：`FlightRuntime` 启用 TMF→EchoProjector→ObstacleMap→AvoidanceSupervisor 运行时避障监督；`config/runtime/simulation.yaml` 和 `replay.yaml` 显式 `true`，`onboard.yaml` 未启用。Stop/Retry/Retreat 保持当前位置、Clear/Slow 用 `allowedSpeedMps` 限速、Latched/returnRequested fail-closed；当前无 EGO Detour 规划器/CAD 静态表面，持续障碍会重试后闭锁。
