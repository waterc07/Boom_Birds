# Mission 模块

本机任务生命周期、任务指令来源、任务 YAML 装载、能源/比赛状态约束。
不负责架次分配、机库机械/充电调度，也不直接修改 Navigation/FlightSession 内部状态；
任务层只输出 `MissionReference`（含 `targetPositionEnuM`/`targetVelocityEnuMps`/`targetAccelerationEnuMps2`/`yawEnuRad`/
`maxCommandSpeedMps`/`docking`）。

## 文件

| 文件 | 内容 |
| --- | --- |
| `MissionManager.cpp` | 任务状态机、来源轮询、参考生成 |
| `MissionSources.cpp` | Config / Simulation / Dock 指令来源 |
| `EnergyManager.cpp` | 能源状态约束（显式配置关闭、初始化、stale、故障锁存） |
| `MatchManager.cpp` | 比赛阶段/剩余时间约束（状态矩阵同 EnergyManager） |
| `MissionLoader.cpp` | yaml-cpp 严格装载 `onboard/config/missions/*.yaml` |
| `src/tests/unit/MissionManagerTest.cpp` | 生命周期、参考数值、取消/替换、guard、session、时钟 |
| `src/tests/unit/EnergyMatchManagerTest.cpp` | 能源与比赛状态矩阵 |
| `src/tests/unit/MissionLoaderTest.cpp` | 成功/拒绝路径（临时 YAML 文件）与内置任务配置 |

## MissionManager

### 状态与阶段

- 状态：`Idle -> Active -> Completed | Failed | Cancelled`。
- 阶段：`Takeoff -> Transit/Hold -> Landing -> WaitDisarm -> Completed`（终态失败/取消时阶段为 `Failed`/`Cancelled`）。
- `missionId` 从 1 开始，每次成功 Start 递增；`reset()` 归零。
- `referenceSequence_` 只对有效参考递增，跨任务保持单调；`reset()` 归零。
- 终态（Completed/Failed/Cancelled）不会被晚到的 `fail()`、Cancel 或时钟回退改写；终态后可以接受新的 Start，旧航点索引、Hold 计时与时钟基线都不会带入新任务。

### 指令处理

| 输入 | 当前状态 | 结果 | `lastCommandReason()` |
| --- | --- | --- | --- |
| Start（有效定义） | Idle / 终态 | 进入 `Active/Takeoff`，`missionId += 1` | `mission_started` |
| Start | Active（含 Landing/WaitDisarm） | 保留当前任务，不替换 | `mission_already_active` |
| Start（无效定义） | 非 Active | 不启动，保持原状态；定义需有限、速度/容差 > 0、hold >= 0、至少 1 航点 | `invalid_mission_definition: ...` |
| Cancel | Idle / Active | 进入终态 `Cancelled`（reason 取命令 reason，缺省 `mission_cancelled`） | `cancel_command` |
| Cancel | 终态 | 保持原终态 | `no_active_mission` |
| Land | Active 且非 Landing/WaitDisarm | 立即进入 `Landing`（reason 取命令 reason，缺省 `landing`） | `land_command` |
| Land | Active 且已在 Landing/WaitDisarm | 保持当前阶段 | `already_landing` |
| Land | 非 Active | 忽略 | `no_active_mission` |
| `fail(reason)` | Idle / Active | 进入终态 `Failed`（空 reason 记 `fault`） | 不变 |
| `fail(reason)` | 终态 | 保持原终态与首个原因 | 不变 |

来源命令在每次 `update()` 中最多消费一条；终态/Idle 也会继续轮询，因此脚本来源可以在上一任务结束后再触发 Start。

### 阶段推进与参考

到达判定（Takeoff/Transit）：`||nav.position - target|| <= positionToleranceM` 且 `||nav.velocity|| <= speedToleranceMps`，位置或速度非有限一律视为未到达。

| 阶段 | 目标位置 | yaw | `maxCommandSpeedMps` | 推进 |
| --- | --- | --- | --- | --- |
| Takeoff | `waypoints[0]` | 该航点 yaw | `takeoffSpeedMps` | 到达后：`hold>0 -> Hold`；否则按下一航点/结尾分支 |
| Transit | `waypoints[waypointIndex_]` | 该航点 yaw | `transitSpeedMps` | 到达后：`hold>0 -> Hold`；否则 `advanceWaypoint` |
| Hold | 当前航点 | 该航点 yaw | `transitSpeedMps` | 连续 `elapsed >= holdTimeS` 后 `advanceWaypoint` |
| Landing | `homePositionEnuM`（地面点） | `homeYawEnuRad` | `landingSpeedMps` | `landedKnown && landed -> WaitDisarm`；`!armed` 且未确认接地 -> `Failed("unexpected_disarm")` |
| WaitDisarm | `homePositionEnuM` | `homeYawEnuRad` | `landingSpeedMps` | `landedKnown && landed && !armed -> Completed`；`!armed` 且未确认接地 -> `Failed("unexpected_disarm")` |

`advanceWaypoint`：有下一航点则 `waypointIndex_ += 1` 并进入 `Transit`；否则若 `landAtEnd=true` 进入 `Landing`；
否则（`landAtEnd=false`）保持 `Active/Hold` 并重启最终 Hold 计时（reason `hold_at_end`），永不 `Completed`，直到 Land/Cancel/fail。

- `holdTimeS == 0` 的航点到达后不产生可观察的 Hold 停留，直接执行 `advanceWaypoint`；最后一个航点且 `landAtEnd=false` 时进入 Active/Hold。
- Hold 要求连续满足：`guardBlocked` 或 `sessionActive=false` 会清空 Hold 起点，恢复后重新计时。
- `landAtEnd=true` 且最后一航点 `holdTimeS==0` 时，到达后进入 `Landing`。

### sessionActive 与 guardBlocked

- `sessionActive=false`（Wait/预发送）：状态仍为 Active，仍输出 `header.valid=true` 的当前阶段参考，但不推进任何阶段、不累计 Hold、不做 Landing/WaitDisarm 转换、不做 `unexpected_disarm` 监视；Hold 计时清空。
- `guardBlocked=true` 只影响 Takeoff/Transit/Hold：冻结阶段推进并清空 Hold 起点；参考有效，`targetPositionEnuM = navigation.positionEnuM`（若导航位置非有限则回退到阶段目标），yaw 与速度上限保持当前阶段定义。
- `guardBlocked` 在 Landing/WaitDisarm 完全不生效； touchdown/disarm 转换正常推进。

### 时钟、无效输入与 NaN

- `update()` 中 `now` 小于上一次 update 的 `now`：非终态（含 Idle）进入 `Failed("clock_non_monotonic")`；相等允许；终态保持原状态。
- 新任务（Start）重置单调时钟基线，终态后重启不受上一任务时间影响；同一任务内仍严格检查。
- 导航位置/速度出现 NaN 或 inf：不触发到达；guard 保持参考回退到有限的阶段目标；参考中的位置/yaw/速度上限始终有限。
- 无效任务定义不会进入 Active，避免非有限定义产生 NaN 参考。

### 参考 header

Active（含 Landing/WaitDisarm）且生成了参考时：`header.valid=true`、`sampleTime=receiveTime=publishTime=now`、`sequence=++referenceSequence_`；
`targetVelocityEnuMps`/`targetAccelerationEnuMps2` 为零、`yawRateRadps=0`、`yawRequired=true`；yaw 用 `wrapAngleRad` 归一化。
Idle/Completed/Failed/Cancelled 时 `header.valid=false`（其余字段为有限默认值）。
`sourceId/epoch/sessionId` 保持 DataHeader 默认值（0）；会话绑定由上层负责。

`reset()`：清空定义/原因/命令原因、`missionId=0`、`referenceSequence_=0`、阶段与 Hold/时钟状态回到 Idle；不重置来源对象（ConfigSource 消费后保持已消费）。
`source_ == nullptr` 安全：`sourceName()=="none"`、`sourceState()==NotInitialized`、空原因，`update()` 不产生任务。

## 来源

- `ConfigMissionSource`：构造时保存定义，首次 `poll()` 返回一次 Start（reason `config`），此后永远 `nullopt`；状态 `Ready`。
- `SimulationMissionSource`：构造时按 `at` 稳定排序（同一 `at` 保留输入原序）；每次 `poll(now)` 最多返回一条 `at <= now` 的命令，按排序顺序消费，已消费命令不再重复。
- `DockMissionSource`：`Unavailable`、reason 说明协议/通信硬件未定义、`poll()` 恒为 `nullopt`，不伪造成功。

## EnergyManager / MatchManager

构造：配置 `enabled=false` -> `DisabledByConfig`；`enabled=true` -> `NotInitialized`。

| 操作 | 条件 | 结果 |
| --- | --- | --- |
| `initialize()` | disabled | 保持 `DisabledByConfig` |
| `initialize()` | enabled 且非 Fault | `Ok`（不清除已保存数值；Stale 也回到 Ok） |
| `initialize()` | enabled 且 Fault | 保持 `Fault`（锁存） |
| `update(sample, now, staleAfter)` | disabled | 完全无效，保持 `DisabledByConfig` |
| `update` | `Fault` / `NotInitialized` | 保持原状态（未初始化只能由 `initialize()` 离开） |
| `update` | `!sample.valid` / 非有限 / Energy 负能量 | `Fault`，不覆盖已保存数值 |
| `update` | `age = now - header.sampleTime < 0`（未来时间戳） | `Fault`，不覆盖数值 |
| `update` | `age > staleAfter` | `Stale`，不覆盖数值/阶段（如之前无值则保持 `nullopt`/`Unknown`） |
| `update` | 其余（`sample.valid` 且 `0 <= age <= staleAfter`） | `Ok`，Energy 更新 `remainingEnergyJ`；Match 更新 `phase` 与 `remainingTimeS` |
| `reportFault(reason)` | disabled | 无效果 |
| `reportFault(reason)` | enabled 且非 Fault | `Fault`；reason 保留首个（空 reason 为 `energy_fault` / `match_fault`） |
| `reportFault(reason)` | enabled 且已 Fault | 保持，保留首个原因 |

说明：

- `DisabledByConfig` 只由配置产生；运行期故障/非法值/未来时间戳不会变成 `DisabledByConfig`。Fault 在本对象内锁存不恢复，只能新建对象；本模块不提供运行期 disable。
- `Stale` 不是故障锁存：新的 fresh 有效样本可恢复 `Ok`。
- `Stale` 不覆盖数值；`Fault` 不覆盖数值；`Ok` 才更新。
- 有效性使用 `sample.valid`（业务有效位），`header.valid` 不参与判定；`header.sampleTime` 参与年龄计算。
- 年龄边界：`age == staleAfter` 仍 fresh；`age == staleAfter + 1ns` 为 stale；`age < 0` 为 Fault。
- `reportFault()` 在 `NotInitialized` 时也会锁存 `Fault`（显式故障优先于未初始化）。
- Match 的 `remainingTimeS` 只要求有限；负值（加时/超时）不视为故障；Energy 负能量视为故障。
- 原因码：`disabled_by_config`、`not_initialized`、`invalid_energy_sample`、`non_finite_remaining_energy`、`negative_remaining_energy`、`future_energy_sample`、`stale_energy_sample`、`energy_fault`；Match 对应 `invalid_match_sample`、`non_finite_remaining_time`、`future_match_sample`、`stale_match_sample`、`match_fault`。

## MissionLoader

`loadMissionDefinition(path)` 使用 yaml-cpp 严格解析；成功返回完整 `MissionDefinition`，失败抛 `MissionConfigError`。

- 根与航点均只接受下列键，**未知键**、**重复键**与缺失键报错；所有物理参数都是必填，不用默认值补齐。
- 根键：`schema`、`name`、`home_position_enu_m`、`home_yaw_enu_rad`、`position_tolerance_m`、`speed_tolerance_mps`、`takeoff_speed_mps`、`transit_speed_mps`、`landing_speed_mps`、`land_at_end`、`waypoints`。
- 航点键：`position_enu_m`、`yaw_enu_rad`、`hold_time_s`。
- `schema` 必须为整数 1。
- `name` 必须为非空字符串（两端空白会裁剪；纯空白报错）。
- `home_position_enu_m` / `position_enu_m` 必须是长度 3 的有限数值序列；`home_yaw_enu_rad` / `yaw_enu_rad` 必须有限（不做范围限制，MissionManager 输出时归一化）。
- `position_tolerance_m`、`speed_tolerance_mps`、`*_speed_mps` 必须有限且 `> 0`；`hold_time_s` 必须有限且 `>= 0`。
- `land_at_end` 必须为布尔标量（接受 true/false 及 YAML 1.1 的 yes/no/on/off，忽略大小写；数字与其它字符串拒绝）。
- `waypoints` 必须为非空序列，每个元素为映射。
- 错误消息形如 `<文件路径>: <键路径>: <原因>`，例如 `foo.yaml: waypoints[0].hold_time_s: must be greater than or equal to 0`；根级错误键为 `<root>`。
- 文件缺失、无法读取、语法错误（含空文档/非映射根）同样抛 `MissionConfigError`，消息包含文件路径。
- 不校验 YAML 多文档；`loadMissionDefinition` 只使用 yaml-cpp 读入的首个文档。

示例配置见 `onboard/config/missions/hover.yaml`（单航点悬停）与 `waypoint.yaml`（三航点）。

## 测试

共 48 个 GTest：

- `MissionSourceTest`（4）：Config 单次 Start、Simulation 排序/同刻原序/只消费一次、Dock Unavailable、source 元数据与空来源安全。
- `MissionManagerTest`（14）：悬停全生命周期与参考数值/速度上限/Home yaw、位置+速度容差到达、guard 冻结与当前位置保持参考、sessionActive=false 冻结、Start 拒绝替换与终态重启（missionId/序列/旧状态隔离）、Cancel 终态（含 Idle）、fail 终态锁存、时钟非单调（Active/Idle/重启）、Landing/WaitDisarm unexpected_disarm 与接地优先、landAtEnd=false 保持 Active/Hold 与 Land 命令、Transit 中 Land、无效定义拒绝与 NaN 防护、reset。
- `EnergyManagerTest`（10）与 `MatchManagerTest`（10）：配置禁用、未初始化、fresh/边界/stale 不覆盖、invalid/负能量/非有限/未来时间戳 Fault 锁存、reportFault 自定义原因与首因保持、Stale 恢复、header.valid 不参与、负 Match 剩余时间、Fault 不回落 DisabledByConfig。
- `MissionLoaderTest`（10）：完整成功解析、land_at_end=false/零 hold/名称裁剪、内置 hover/waypoint YAML、未知键（根/航点）、重复键、schema、航点结构、缺失必填键、数值范围/类型/NaN/inf、缺失文件与语法错误。

手工构建/运行（不依赖 CMake）：

```bash
cd onboard
g++ -std=c++20 -Wall -Wextra -Wpedantic -Wshadow -I . -I /usr/include/eigen3 \
  mission/*.cpp src/tests/unit/MissionManagerTest.cpp src/tests/unit/EnergyMatchManagerTest.cpp \
  src/tests/unit/MissionLoaderTest.cpp -lgtest -lgtest_main -lyaml-cpp -pthread \
  -o /tmp/bb_mission_tests
/tmp/bb_mission_tests
```

CMake 集成后目标按单文件注册为 `unit_MissionManagerTest`、`unit_EnergyMatchManagerTest`、`unit_MissionLoaderTest`。
测试临时文件写到系统临时目录并在 RAII 析构中删除；内置配置测试通过 `__FILE__`/工作目录回溯定位 `onboard/config/missions`，找不到时 `GTEST_SKIP`。
