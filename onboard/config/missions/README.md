# onboard/config/missions：任务 YAML 与旧任务包迁移

更新：2026-12-30。本目录的 YAML 由 `src/mission/MissionLoader.cpp` 严格解析（yaml-cpp），
由 `ConfigMissionSource` / `SimulationMissionSource` 交给 `MissionManager` 执行。
本文件说明纯航点 schema、旧 `flight_tasks/*.yaml` 任务包迁移（可选 `task` 段）、
旧运行时配置的可映射性评估，以及未迁移项。

## 执行方式

仅传 `--mission` 走普通航点兼容路径。仿真或回放同时传 `--tag-camera` 执行任务包的 `task.steps`。`tag_forward_land` 用 `tag_forward.yaml` 场景，另两项用 `tag_home.yaml`。见[闭环与回放命令](../../src/mission/tasks/README.md)。

[px4_sim_contact.yaml](../../tests/fixtures/missions/px4_sim_contact.yaml) 不随任务目录安装，只供 PX4 回环测试。该任务悬停高度为 0.65 m，降落速度为 0.30 m/s，垂直参考延伸到 −0.30 m。

## 文件

| 文件 | 来源 | 说明 |
| --- | --- | --- |
| `hover.yaml` | 既有交付 | 纯航点：原点起飞 0.8 m、保持 2 s、回原点上锁（仿真/回放/默认入口回归用） |
| `waypoint.yaml` | 既有交付 | 纯航点：三航点、含 yaw 参考与 1 s 保持 |
| `tag_takeoff_land.yaml` | 旧 `flight_tasks/tag_takeoff_land.yaml` | 迁移：hold(1 s, require_tag) → land；`task` 段保留旧参数 |
| `tag_forward_land.yaml` | 旧 `flight_tasks/tag_forward_land.yaml` | 迁移：hold(1 s) → move(forward 1 m) → land；`task` 段保留旧参数 |
| `tag_return_turn.yaml` | 旧 `flight_tasks/tag_return_turn.yaml` | 迁移：hold(1 s) → move(forward 1 m) → turn(180°) → move(0) → land；`task` 段保留旧参数 |

`waypoint.yaml` 沿用原数值。`hover.yaml` 为 PX4 仿真单独指定降落速度。
旧任务包源文件仍保留在 `companion/ros2_ws/src/boom_birds_bringup/config/flight_tasks/`，供对照与回滚。

## 纯航点 schema（既有）

必填根键（缺失、未知或重复键均报错）
`schema: 1`、`name`、`home_position_enu_m`、`home_yaw_enu_rad`、`position_tolerance_m`、
`speed_tolerance_mps`、`takeoff_speed_mps`、`transit_speed_mps`、`landing_speed_mps`、`land_at_end`、`waypoints`。

普通航点可选 `px4_sim_landing_speed_mps`，值须为正，不能与 `task` 同用。`hover.yaml` 设置 0.30 m/s。仅在 SIH/SITL 测试授权下、降落位置进入水平容差且未执行恢复时使用，仍受全局速度上限约束。其余入口沿用 `landing_speed_mps`（0.25 m/s）。

航点键为 `position_enu_m`、`yaw_enu_rad`、`hold_time_s`（位置 ENU 米、yaw 弧度、hold 秒）。
`MissionManager` 以 `home_position_enu_m` 为起飞/返航降落点，Takeoff→(Transit/Hold)→Landing→WaitDisarm→Completed。

## 可选 `task` 段：旧任务包迁移载荷

仅当 mission YAML 显式给出 `task` 时解析；`task: null` 明确拒绝（避免静默忽略）。键集合封闭：

```yaml
task:
  kind: tag_landing                 # 目前仅支持 tag_landing
  source: flight_tasks/tag_xxx.yaml # 迁移来源（相对旧包 config 目录），仅溯源
  limits:                           # 旧任务包飞行包线（Tag 任务使用）
    max_accel_m_s2: 0.3
    max_yaw_rate_rad_s: 0.8
    max_yaw_accel_rad_s2: 0.8
    yaw_tolerance_rad: 0.1
    settle_s: 0.6
    stage_timeout_s: 8.0
    max_radius_m: 1.5
    ceiling_margin_m: 0.3
    # continuous_final_descent: false   # 旧可选字段，缺省 false
  tag:                              # 旧 tag_* 下视 Tag 参数（Tag 任务使用）
    timeout_s: 0.15
    acquire_timeout_s: 3.0
    loss_timeout_s: 0.5
    align_m: 0.05
    align_s: 0.5
    max_correction_m: 0.3
    max_ground_error_m: 0.15
  landing:                          # 旧末段降落剖面（Tag 任务使用）
    max_xy_speed_mps: 0.1
    flare_height_m: 0.4
    flare_speed_mps: 0.08
    final_land_height_m: 0.35
    final_land_confirm_s: 0.5
    final_land_timeout_s: 8.0
  steps:                            # 旧 steps 语义原样保留（动作+精确字段集合）
    - {action: hold, duration_s: 1.0, require_tag: true}
    - {action: land}
```

### 旧字段 → 新字段映射（差异列仅指普通航点兼容路径）

| 旧 `flight_tasks/*.yaml` 字段 | 新位置 | 说明 |
| --- | --- | --- |
| `name` | `name`（顶层） | 同名 |
| `schema: 1` | `schema: 1` | 旧任务 schema 1 映射到 mission schema 1（由 loader 分别按顶层/task 键集合校验） |
| `height_m` | `waypoints[*].position_enu_m[2]` = `home.z + height_m` | 任务包航点必须都在同一高度层（loader 交叉校验） |
| `max_speed_m_s` | `takeoff_speed_mps` + `transit_speed_mps` | 旧 task 的全程速度上限；新栈分为起飞/巡航限速，迁移任务两者同值 |
| `position_tolerance_m` | `position_tolerance_m` | 同名同值 |
| `stable_speed_m_s` | `speed_tolerance_mps` | 到达判定速度容差 |
| `landing_speed_m_s` | `landing_speed_mps` | 同名语义；旧约束 `flare_speed_m_s <= landing_speed_m_s` 在新 loader 交叉校验 |
| `steps[*].hold` | 航点 `hold_time_s`（合并到当前航点） | hold 的 `require_tag` 原样保留在 `task.steps`，当前执行器不消费 |
| `steps[*].move` | 新航点：`x = 当前 x + forward_m`，`y` 不变，`z = height`，yaw 保持 | 相对起飞原点累计（旧 takeoff 参考系） |
| `steps[*].waypoint` | 新航点：`x = forward_m`、`y = left_m`（相对起飞原点）、`z = height`、当前 yaw | 旧任务包中该动作要求隔离仿真；本迁移 3 个任务未使用 |
| `steps[*].turn` | 合并到当前航点的 `yaw_enu_rad` = 当前 yaw + `yaw_deg`（弧度化） | 语义差异：新栈以航点 yaw 为目标，在飞往该航点期间转向；旧实现在到达后原地转 |
| `steps[-1].land` | `land_at_end: true`（回 `home_position_enu_m` 降落） | 语义差异：旧任务由 Tag 引导在当前位置/落点降落；新栈目前只能回 home |
| `max_accel_m_s2` / `max_yaw_rate_rad_s` / `max_yaw_accel_rad_s2` / `yaw_tolerance_rad` / `settle_s` / `stage_timeout_s` / `max_radius_m` / `ceiling_margin_m` | `task.limits.*` | 原值保留；新栈当前运行时加速度/偏航速率仍取 `ApplicationConfig.algorithm.velocity`，这些字段只校验/保留 |
| `tag_timeout_s` / `tag_acquire_timeout_s` / `tag_loss_timeout_s` / `tag_align_m` / `tag_align_s` / `max_tag_correction_m` / `max_tag_ground_error_m` | `task.tag.*` | 原值保留；仅 Tag 模式使用 |
| `max_landing_xy_m_s` / `flare_height_m` / `flare_speed_m_s` / `final_land_height_m` / `final_land_confirm_s` / `final_land_timeout_s` | `task.landing.*` | 原值保留；仅 Tag 模式使用 |
| `continuous_final_descent`（旧可选） | `task.limits.continuous_final_descent`（可选，缺省 false） | 保留语义；未消费 |
| `steps` 顺序与字段集合 | `task.steps` | 严格校验（见下） |

### 迁移后的航点（新栈可执行形式）

| 任务 | waypoints（ENU 米 / yaw rad / hold s） | 执行阶段（MissionManager） |
| --- | --- | --- |
| `tag_takeoff_land` | `[0,0,0.8]`, yaw 0, hold 1.0 | Takeoff(0.30 m/s) → Hold(1 s, 0.30 m/s) → Landing(home, 0.15 m/s) → WaitDisarm → Completed |
| `tag_forward_land` | `[0,0,0.8]` yaw 0 hold 1.0；`[1,0,0.8]` yaw 0 hold 0.0 | Takeoff(0.30) → Hold(1 s) → Transit(1 m, 0.30) → Landing(home, 0.15) → WaitDisarm → Completed |
| `tag_return_turn` | `[0,0,0.8]` yaw 0 hold 1.0；`[1,0,0.8]` yaw π hold 0.0 | Takeoff(0.30) → Hold(1 s) → Transit(yaw→π, 0.30) → Landing(home yaw 0, 0.15) → WaitDisarm → Completed |

航点与旧步骤的一致性由测试 `MissionTaskConfigTest` 独立按上表规则从旧 YAML 重算比对；
loader 负责高度层一致性及旧 `loadTask` 全部边界校验。

### `task` 段校验（与旧 `loadTask` 对齐，错误消息含文件与键路径）

- `kind` 必须为 `tag_landing`；`source` 非空字符串；`limits/tag/landing/steps` 均必填。
- `limits` 8 个数值键必填且有限 `> 0`；`continuous_final_descent` 可选布尔（缺省 false）。
- `tag` 7 个键、`landing` 6 个键必填且有限 `> 0`；未知/重复/缺失键报错。
- 边界关系：`flare_height_m < height_m`（height_m = 首航点相对 home 高度）、
  `flare_speed_mps <= landing_speed_mps`、`tag.align_m < tag.max_correction_m`、
  `yaw_tolerance_rad < π`、`final_land_height_m < flare_height_m`。
- `steps` 非空；最后一步必须恰为 `{"action": "land"}`；`land` 只允许出现在最后；
  其余动作字段集合精确：`hold` = {action,duration_s,require_tag}（duration 有限且 >= 0、require_tag 布尔）；
  `move` = {action,forward_m}（有限且 `|forward_m| < max_radius_m`）；
  `turn` = {action,yaw_deg}（有限）；`waypoint` = {action,forward_m,left_m}
  （有限且 `hypot(forward_m,left_m) < max_radius_m`）；未知 action 拒绝。
- 与顶层映射一致性：任务包所有航点必须在同一高度层（`home.z + height_m`），且首航点高于 home；
  否则报 `waypoints[i].position_enu_m`，防止 waypoints 与 task.steps 静默漂移。

## 旧运行时配置：可映射性评估（`flight/config/*`）

| 旧配置 | 内容 | 本轮处理 |
| --- | --- | --- |
| `config/runtime.py` + `runtime.json` | 资产路径解析（`autopath/ego/gpu/global_index/...`，`BB_FLIGHT_PATHS` 绝对路径覆盖、`BB_BUILD_ROOT`/`bb_data` 重定位） | **不映射为 mission YAML**：新栈无 EGO/OpenVINO/PLY 等资产路径消费者；入口路径由 `--config/--mission/--scenario/--replay-file/--output-dir` 显式给出。`BB_FLIGHT_PATHS`/`BB_BUILD_ROOT` 未迁移（无对应资产）。 |
| `airframes/{175g,340g}.json` | 机体资产/模型名/SIH clearance/质量推力（340g legacy） | 属平台配置（F 组 `config/airframes`/`hal/*`）与仿真模型（C2），不是任务定义；**不写入 mission YAML**。 |
| `sensors/simulation.json` | 仿真剖面 seed=27、nominal 因子、flow/IMU 噪声参数 | seed/nominal 已由仿真场景 `config/scenarios/hover.yaml`（seed 27、noiseEnabled）体现；flow/IMU/标定因子噪声在新仿真模型中无对应项，未迁移。 |
| `environments/27uc.json` | 场地 home_enu_m=(0.898,1.025,1.842)、min_agl_m=0.2 | 属旧 27UC 路线/净空（A1 路线与 C2 Gazebo）；不是任务包；仅高 1.842 m 的 home 与 flat 场地初始高度假设不同，**不伪造为新 mission 航点**。若后续 A1 迁 27UC 路线，应以新 mission `home_position_enu_m` + waypoints 表达。 |
| `environments/flat.json` | flat 场地 x/y/height/speed/hold/yaw 包络（x±13.8、y±7.3、height 0.2–4、speed 0.5–3、hold 0–10、yaw ±360） | 旧 `rmuc2027_flat_plan` 的输入校验包络；新栈尚无 flat 任务/包络校验消费者（A1/A3/C2），**未转成 mission YAML**（没有对应旧任务文件，避免伪造任务）。 |
| 旧 `AttitudeMissionConfig` 默认值（`attitude_lifecycle.py`） | prestream 1.2 s、takeoff .3、landing .25、budget 45 s、reserve 14 s、landed_confirm 1 s | 可映射项：takeoff/landing 速度进入 mission YAML；prestream 由新 `algorithm.timing.min_prestream_ms`（2000 ms）控制；budget/reserve/landed_confirm 由新仿真场景 `duration_s` 与 `auto_disarm_after_landing_s` 替代；**未迁移任务时间预算/降落保留时间校验**（旧 `validateBudget`）。 |

## 使用

```bash
# 命令行覆盖 mission（优先于 config.mission_file；要求 config mission_source != dock）
bb_simulation --config onboard/config/runtime/simulation.yaml \
  --mission onboard/config/missions/tag_takeoff_land.yaml --output-dir <out>
bb_core --mode replay --config onboard/config/runtime/replay.yaml \
  --replay-file <replay.jsonl> --mission onboard/config/missions/hover.yaml --output-dir <out>
bb_onboard --config onboard/config/runtime/onboard.yaml \
  --mission onboard/config/missions/tag_forward_land.yaml   # ROS 构建；默认 dry_run

# 或直接改 config.mission_file（ConfigLoader 相对配置文件目录解析）
# ROS 启动：ros2 launch onboard/launch/onboard_ros.launch.py mission:=<abs yaml> ...
```

`--mission` 相对工作目录解析，通过 `loadApplicationConfig` 的第三个参数替换当次 `mission_file`。
未传时用 YAML 值。传空路径、文件不存在、任务校验失败或与 `mission_source=dock` 混用时退出 2。

## 两种执行方式的差异

普通航点只执行 `waypoints`，降落目标为 `home_position_enu_m`，不会等待识别 Tag。`tag_return_turn` 中普通航点的偏航跟随航点，Tag 模式在到达后转向并按任务步骤返回。在 Tag 模式中，任务包提供限速、对准、收敛和降落参数，运行时仍经过速度控制器限幅。任务默认预算 45 s，降落保留 14 s。仿真另受场景总时长限制。

**`--mission` 与旧入口**：旧 `tag_task_launch.py` 的 `flight_task_file` 对应新 `--mission`；其余旧参数
   （`tag_config_file`、`obstacle_config_file`、`start`、`dry_run`、`allow_arming`、`handover`、计算/sensing profile 等）
   映射见 `onboard/launch/README.md`；旧默认 `start=false` 的“等待操作员开始”在新栈无等价入口（新栈首个控制周期
   由 ConfigMissionSource 发 Start），安全默认仍是 dry_run/不授权真实输出。

## 早期普通航点验证（共享 Debug 构建 `BE/build`，BB_BUILD_ROS2=OFF）

构建（flock 串行，仅模块级目标，非全量矩阵）：

```bash
flock /tmp/bb-build.lock cmake --build $BE/build --target unit_MissionTaskConfigTest integration_MissionEntryTest \
  unit_MissionLoaderTest unit_ConfigLoaderTest unit_CommandLineTest integration_ApplicationSmokeTest \
  integration_WaypointMissionTest bb_simulation bb_core_sim bb_core -j2   # exit 0
```

| 测试 | 结果 | 覆盖 |
| --- | --- | --- |
| `unit_MissionTaskConfigTest` | exit 0，**10/10 通过**（65 ms） | 迁移 YAML 加载/映射；与旧 3 个 `flight_tasks/*.yaml` 逐字段 + 独立重算 waypoints 对照（29 键全覆盖）；纯航点任务保持无 task；任务包结构/数值/边界/steps/半径/land 位置/映射高度层拒绝（约 40 条变异）；TaskLimits 边界；MissionManager 三任务阶段/目标/yaw/限速（Takeoff 0.30→Hold 0.30→Transit 0.30→Landing 0.15→WaitDisarm→Completed）；`--mission` 解析、ConfigLoader 覆盖/清除、缺失 mission_file 补足、dock 拒绝、缺失文件报错 |
| `integration_MissionEntryTest` | exit 0，**4/4 通过**（2.16 s） | 真实入口 `bb_simulation --config simulation.yaml --mission tag_takeoff_land.yaml` → exit 0、COMPLETE、criteria 全过、summary/replay metadata 记录 tag_takeoff_land；缺失 mission → exit 2（不写 summary）；缺 --config / 错 mode / 非法 mission / dock+mission → exit 2；--help 含 --mission（core/core_sim）；非 ROS 构建 onboard --mission 解析通过后按构建要求 exit 2 |
| 回归 | exit 0 | `unit_MissionLoaderTest` 10/10、`unit_ConfigLoaderTest` 20/20、`unit_CommandLineTest` 17/17、`integration_WaypointMissionTest` 3/3、`integration_ApplicationSmokeTest` 13/13、`integration_DefaultReplayEntryTest` 1/1 |

证据日志：`/tmp/bb-e1/{build,unit_mission,entry,unit_*Test,integration_*Test}.log`（本次会话临时目录；最终结果见本表）。

未在本轮验证 / 限制：

- 未运行 ROS 构建（本轮只做非 ROS 共享构建）；`bb_onboard --config ... --mission ...` 在真实 ROS 环境中未实跑（只验证了参数解析、ConfigLoader 覆盖与 launch 离线校验）。
- 未运行 `tag_forward_land`/`tag_return_turn` 的仿真飞行（仅 MissionManager 级阶段/限速验证）；`tag_forward_land` 1 m 航段处于速度控制器位置误差门边界，受噪声影响可能闭锁，未宣称可稳定飞完。
- 此批次只验证普通航点兼容路径。Tag 任务的后续结果见[验证记录](../../docs/VERIFICATION.md)。
- 旧运行时配置中 airframes/sensors/environments/runtime 路径不做 mission 迁移（理由见上表）；无 `BB_FLIGHT_PATHS`/`BB_BUILD_ROOT` 等价物。
