# Boom_Birds C++ 上位机架构

本文件描述 `onboard/` 下 C++20 上位机栈的实际实现。验证状态和未完成项见
[`docs/REFACTOR_DELIVERY.md`](../../docs/REFACTOR_DELIVERY.md) 与 `docs/VERIFICATION.md`；
不要把本文件的“已实现”理解为“已完成实机验收”。

## 1. 范围与边界

- 目标平台：Linux；当前实机为 Raspberry Pi 5，后续 RK3576，开发/仿真为 x86_64。
- 主语言 C++20；`tools/` 保留 Python 辅助工具；旧 `companion/ros2_ws` 代码保留为迁移基线与既有 ROS 组件。
- ROS 2 负责进程间通信；进程内用 `common/types` 与 `runtime/databus` 的类型化容器。
- OpenVINS 保留独立进程。仿真和离线回放按需加载 EGO 导出的 `astar.so`，只调用局部栅格搜索。
- 当前生产控制路线为速度控制（三轴速度 + 航向 yaw），不建立新的姿态/推力生产路线；姿态旧路线未接入本栈。
- 前向测距统一为 TMF8829 数据契约；新栈正式链路不计算或消费双目稠密深度。双目采集/标定/VIO 输入仍需由外部组件提供。
- 唯一控制出口为 `OutputGate`；真实 MAVROS 写入在配置和构建上默认关闭，且未经实机验收不得开启。
- 紧急停桨、解锁权限、底层电机/PWM/DShot 由 PX4 负责；上位机不提供这些接口。

## 2. 进程与入口

| 可执行文件 | 作用 |
| --- | --- |
| `bb_core` | 核心运行时进程（onboard 与 replay）。按 `--mode onboard` 或 `--mode replay` 装配时钟、数据源、任务来源与输出 sink；**不链接 `bb_sim_core`**，不接受 `--mode simulation`（报错并提示用 `bb_simulation`）。 |
| `bb_vision` | 订阅前视和下视图像话题或执行 `--self-test`。`--replay-down` 从标准输入读取下视图像记录。 |
| `bb_tag_replay` | 读取带时间戳的检测、位姿、测距与状态，向标准输出写入 Tag 阶段、参考值和动作请求。 |
| `bb_onboard` | 薄进程监督器：同目录启动 `bb_core --mode onboard` 与 `bb_vision --config ...`；转发信号并回收子进程。 |
| `bb_core_sim` | 内部仿真核心 helper（非对外入口；由 `bb_simulation` 启动，`--mode simulation`）。链接 `bb_sim_app` → `bb_sim_core`，是唯一包含 `SimulationWorld` / `SimulationEvaluator` / 真值的可执行文件。 |
| `bb_simulation` | 薄进程监督器：启动 `bb_core_sim --mode simulation`，使用仿真世界/机体/传感器与仿真 sink。 |
| `bb_replay` | 薄进程监督器：启动 `bb_core --mode replay`，使用回放时钟与记录型 sink；不创建真实输出链路。 |

监督器只做进程生命周期管理，不包含业务逻辑。正式业务核心为 `bb_core`（onboard/replay）；仿真核心为内部 helper `bb_core_sim`；两者共用同一 `FlightRuntime`/业务库，只有 `bb_core_sim` 链接仿真与真值评价。
`bb_vision` 默认由 `bb_onboard` 启动；相机启用时订阅 `/boom_birds/front_rect`、
`/boom_birds/down_rect`，不打开设备；相机采集驱动仍需外部提供并保持单一采集源。

## 3. 目录与职责

`onboard/src/` 存实现，`onboard/inc/` 存头文件。下列模块名相对这两个根目录。`config/` 下的 YAML、`tests/fixtures/` 和 `simulation/gazebo/` 下的资源直接相对 `onboard/`。构建入口见[目录](../README.md#目录)。

```text
  application/          入口解析、运行时装配、仿真/回放驱动、进程监督、VisionApplication
  common/types/         RuntimeTime/SteadyTime、DataHeader、TMF 与跨模块 DTO、几何/坐标
  config/               编译期 ProjectConfig/VehicleConfig + 运行期 Sensor/Algorithm/Output/ApplicationConfig
                        ConfigLoader 解析运行配置
  flight/               FlightSession、VelocityController、OutputGate、FlightTypes
  hal/interface/        ICommandSink、IPlatform 等接口
  hal/common/           RecordingCommandSink、MAVROS 映射、Linux 平台
  hal/replay/           bb.replay.v1 JSONL 读/写/录制
  hal/simulation/       SimulationCommandSink
  hal/raspberry_pi/     RPi5 平台能力探测
  hal/rk3576/           RK3576 平台能力探测
  hal/ros2/             Ros2MavrosBridge、Ros2ImageBridge
  mission/              MissionManager、Config/Simulation/Dock 来源、EnergyManager、MatchManager
  perception/tof/       TMF8829 几何/解码、输入分类、ForwardGuard
  perception/april_tag/ AprilTagDetector（OpenCV ArUco/tag36h11）
  perception/vision/    ImageFrame、IDetector、IInferenceEngine
  runtime/clock/        IClock、RealClock、SimulationClock、ReplayClock
  runtime/databus/      LatestValue、RingBuffer、EventQueue
  runtime/scheduler/    TaskScheduler（Periodic/Event/Background、manual/线程模式、指标）
  runtime/logger/       异步有界 JSONL Logger
  runtime/health_monitor/ HealthMonitor（/proc RSS/CPU、任务指标）
  runtime/FlightRuntime/ StateSnapshot 与五任务运行组织
  simulation/           世界射线求交、QuadrotorPlant、TMF 传感器模型、传感器套件、真值评价、场景加载
  tests/                unit/、integration/、support/
  web/                  bb_station 只读台站
  navigation/           轨迹、回波地图、避障与恢复
```

依赖方向（编译目标）：
`common` → `config` → `runtime`（clock/scheduler/logger/health/databus）→
`hal`（接口/映射/回放/平台，可选 ROS 2）→ `perception` → `flight` / `mission` →
`flight_runtime` → 正式应用库 `bb_app_core`（不含仿真）→ 可执行 `bb_core`/`bb_vision`/`bb_onboard`/`bb_replay`/`bb_simulation`；
仿真支路 `bb_app_core` + `bb_sim_core` → `bb_sim_app` → `bb_core_sim`（由 `bb_simulation` 启动）。
`common` 不依赖任何业务模块；业务模块不包含平台宏分支；ROS 类型只出现在 `hal/ros2`。仿真真值类型
（`TruthState`、`SimulationWorld`、`SimulationEvaluator`）只在 `simulation`、
`hal/simulation`、`application/SimulationDriver`（`bb_sim_app`）与 `bb_core_sim` 使用；`bb_app_core` 与正式可执行不包含它们。

## 4. 运行时线程模型（bb_core onboard）

线程模式下 `TaskScheduler` 为每个任务建立等待线程（一任务一线程，当前实现明确如此）：

| 任务 | 类型 | 周期/触发 | 工作 |
| --- | --- | --- | --- |
| T0 input | Event | 输入队列有数据 | 取事件、校验 TMF 结构、转换/入队；不做算法与文件 IO |
| T2 navigation | Event | 新导航样本 | 校验时间/有限值/epoch/单调性，发布 `NavigationState` |
| T1 control | Periodic | 配置 20 ms（初始目标 50 Hz） | 一致快照 → 遥测/导航有效性 → FlightSession → MissionManager → TMF Guard → VelocityController → OutputGate.accept |
| T3 output | Event | 控制提交候选 | `OutputGate.transmit` 重新校验并调用唯一 sink；不重放旧命令 |
| T4 background | Background | 配置 1 s | HealthMonitor 采样与健康日志 |
| Logger worker | — | 队列 | 唯一 JSONL 写盘线程 |

仿真/回放使用 `manualMode=true`：`TaskScheduler` 不创建任务线程，由
`SimulationDriver`/`ReplayDriver` 在唯一驱动线程按业务时域调用 `poll()`；
同一 `poll()` 内按注册顺序完成 input→navigation→control→output→background 的通知链。
驱动线程仍产生与线程模式相同的快照、状态机、Gate 与业务调用。业务周期频率以调度器
`executionCount` 与实际时钟测量记录；50 Hz 是配置目标，不是性能承诺。

`FlightRuntime::stop()`：先取消唯一 OutputGate，再停止调度、关闭 sink、停止日志并排空。
`bb_vision` 的停止由 `VisionApplication` 与监督器信号共同完成。

## 5. 数据流与控制周期

```
ROS/仿真/回放输入
  └─ submitTelemetry / submitNavigation / submitTmf（有界输入队列，RejectNewest）
       └─ T0 input：epoch 校验、TMF 结构/解码、入队
            ├─ telemetryBus（LatestValue）
            ├─ tmfBus（LatestValue<TmfObservation>）
            └─ T2 navigation：校验后 navigationBus（RingBuffer，64 条）
T1 control（每个周期）
  1. 取一致快照（telemetry/navigation/tmf 各读一次；tmfIsNew 与 age 分类）
  2. 遥测有效/新鲜且为新 sequence 时 FlightSession.begin；等待中不因无输入闭锁
  3. 导航新鲜/epoch 正确；新导航时 VelocityController.observe 建立/校验 VIO→PX4 水平偏置
  4. MissionManager.update 生成 MissionReference（或冻结/失败）
  5. ForwardGuard 以当前 TMF/导航/目标评估；障碍/无效/过期时冻结目标到当前位置
  6. VelocityController.compute 生成候选 VelocityCommand（ENU 速度/加速度/yaw）
  7. OutputGate.accept 做轻量会话/序号/有效期/生产者和 sink 能力检查并入唯一发送槽
T3 output
  - OutputGate.transmit 读取最新遥测/导航，重验会话终态、预流、会话/序号/epoch/时间/有效期/sink 授权
  - 仅调用唯一 sink（仿真/记录/MAVROS），不重试不重放
```

`StateSnapshot` 是控制周期唯一一致视图：`cycleTime`、`cycleIndex`、遥测、导航、
TMF 观察与五态分类、MissionReference、ForwardGuard 结果、guardBlocked、missionId 与问题列表。
控制计算只使用快照，不再次回读可能已变化的总线；OutputGate 发送前额外读取最新总线和
飞行会话状态做二次校验。

## 6. 飞行会话、任务与控制权限

- `FlightSession`：7 状态 `WAITING/EXECUTING/RECOVERING/LANDING/WAIT_DISARM/COMPLETE/FAULT_LATCHED`；
  时间非单调/epoch 变化/超时闭锁；`WAITING` 仅在 armed+offboard 回读后激活；`WAIT_DISARM`
  必须确认接地与解除武装；终态不可重开；每次任务新建会话，旧任务状态不继承。
- `MissionManager`：本机任务生命周期与参考生成；`ConfigSource`（本机任务文件）、
  `SimulationSource`（仿真时间脚本）、`DockSource`（协议硬件未定，明确 Unavailable）。
  Hover 是单航点特例；Waypoint 为转场/保持/返航/降落。任务与 FlightSession 生命周期独立：
  任务完成以接地解除武装为准，程序不因任务结束退出。活动任务期间新 Start 被拒绝并记录；
  终态后可开始新任务，missionId 递增。
- `VelocityController`：位置 PD + 速度阻尼 + 可选加速度前馈；速度/加速度/位置误差/倾角/航向参考
  校验；输出限幅与按实际 `RuntimeTime` 间隔的斜率限制；冻结 VIO→PX4 水平偏置；
  任务级速度上限 `maxCommandSpeedMps` 可低于配置上限。
- `OutputGate`：唯一发送者。授权矩阵：
  - `dry_run`：仅 `Recording` sink（非硬件）；
  - `simulation_only`：仅 `Simulation` sink（非硬件）；
  - `real_hardware`：仅 MAVROS sink，且配置 `hardware_verified=true`、标定 provenance 为 measured、
    命令行显式 `--allow-real-output`。
  预流（零速度）只允许在 WAITING、未解锁/未 Offboard、已接地回读、链路有效且满足最小预流时间；
  飞行命令要求会话 active、armed/offboard 回读、遥测/导航新鲜、epoch 一致、有效期未过、
  序列严格递增、sink 能力匹配。发送失败/校验失败立即闭锁；取消屏障清空发送槽且不可恢复。
  `WAIT_DISARM` 阶段不再生成/发送飞行命令，只等待解除武装回读，避免在落地后向已上锁飞控发送
  setpoint。`close()/cancel()` 只停止本 Gate，不关闭应用共享的 sink。
- 航向语义：当前速度输出为“三轴速度 + yaw”，与旧 `px4_velocity` 的 mask 2503 一致；
  所有既有任务都需要 yaw，故不把三轴速度误当作无航向接口。速度路线真实输出默认关闭；
  姿态/推力生产路线不在本栈启用，历史姿态实现仅作旧基线保留。

## 7. TMF8829 数据契约

- `TmfRawFrame` 保留原始编码（`slant_mm` / `axial_mm` / `axial_m`）、分区码值、
  可选驱动有效掩码、显式 `noReturnConfirmed`、来源与标定版本；不得用派生距离覆盖原始证据。
- `Tmf8829Processor` 输出 `TmfObservation`：轴向深度（无效为 NaN）、每区状态、五类计数与
  帧状态 `ValidMeasurements` / `ConfirmedNoTarget` / `InvalidMeasurement`。
  全零未确认无目标或含 65535/NaN/掩码无效污染时为 Invalid，不得解释为空闲；`noReturnConfirmed`
  仅由明确来源置位。`classifyTmfInput` 增加消费侧 `NoNewData` / `Stale`（年龄超限优先）。
- `ForwardGuard` 投影（采样位姿、航向/目标/速度走廊、docking 窄走廊、停机距离）并输出
  Clear/NoTarget/Obstacle/InvalidData/Stale/Disabled。Invalid/Stale 即使配置 not_stopping
  也绝不返回 Clear。
- 现状限制：真实 TMF 发布端/驱动/MCU 协议/状态位/时间戳/标定不存在于仓库；采集/编码/状态
  均以现有资料与仿真模型实现。`FlightRuntime` 从同一导航快照取最新值和 TMF 采样位姿，按
  [投影规则](../src/perception/tof/README.md#姿态选择与投影)检查当前走廊。真实近地地面回波处理未在实机验证（仿真 TMF 仅对障碍盒体求交，地面用于
  机体落地/评价）。

## 8. 仿真与回放

`--ego-library` 只用于手动调度。控制任务提交一次请求，本拍输出后执行二维搜索，结果在后续控制周期验收，绕行期间暂停原任务进度。`--recovery-file` 单独使用时只记录决策。加 `--apply-recovery` 后，仿真与回放在任务更新前根据快照读取 IMU、测距和重定位证据，恢复阶段复用速度控制器与输出闸。见[输入格式](../src/navigation/planning/README.md)。

- 仿真：`SimulationWorld`（轴对齐盒体+TMF 射线求交）、`QuadrotorPlant`（速度环简化动力学、
  自动预流解锁/落地自动上锁，仅仿真）、`Tmf8829SensorModel`（FOV/编码/量程/丢区/延迟）、
  `SimulationSensorSuite`（遥测/导航/TMF 延迟与噪声，输出观测，不携带真值）、
  `SimulationEvaluator`（真值碰撞/落地/上锁/最大速度/高度/目标偏差，独立评价）。
  真值 `TruthState` 仅存在于仿真与评价；业务接口只接收 `VehicleTelemetry`、
  `NavigationState`、`TmfRawFrame` 等实机一致观测。
- 回放：`bb.replay.v1` JSONL（元数据 + `vehicle_telemetry` / `navigation_state` /
  `tmf_raw_frame` / `mission_command` 事件），每个事件保留 `sampleTime` 与
  `availableTime`。`ReplayDriver` 只在 `availableTime <= t` 时交付事件；初始相位对齐到
  记录的首事件前一个控制周期，使控制 tick 与原始记录相位一致；回放使用 `dry_run` +
  `Recording` sink，不链接/创建真实输出路径，输出 `commands.jsonl`/`session.jsonl`/
  `replay-summary.json`。加速与实时节拍可配置；事件耗尽未终态返回 PARTIAL 退出码 3。
- 仿真输出 `replay.jsonl` + `simulation-summary.json`（含配置/授权/任务/会话/评价/周期/
  TMF 实测频率/计数/元数据）；回放可复现同一会话转移与命令序列（本轮 hover：655 tick、
  1504 输入事件、603 条门控命令；前后端一致由集成测试验证）。

## 9. 配置与平台

- 编译期：`BB_VEHICLE_ID` 选择 `VehicleConfig.hpp` 同一个文件内的参数区块；当前只存在
  1 号机，2 号及无效 ID 编译期 `#error`，不虚构其他飞机或未测量参数。`BB_PLATFORM`
  独立选择 `linux_x86_64` / `raspberry_pi5` / `rk3576`，不通过飞机 ID 推断平台。
- 运行期：`ConfigLoader` 严格解析三份模式配置与标定文件；缺键/未知键/重复键/类型/范围
  错误包含文件与键路径；`onboard` 真机授权要求 measured 标定，当前 CAD 标定仅允许
  dry-run/仿真/回放。业务代码不读取平台宏；平台能力由 `IPlatform` 工厂提供。
- 平台后端仅探测能力：Pi 读 device-tree、检查 `/dev/video*` 存在但不打开、不加载相机；
  RK3576 只读探测设备节点/固定库路径，当前能力为 `rknn_unavailable`、不加载库；
  x86 为开发/仿真平台。目标板未运行，未做交叉编译。

## 10. 视觉

下视回放可由 `bb_vision --replay-down` 通过 JSONL 接入 `bb_core --mode replay --tag-camera …`。独立 `bb_tag_replay` 只看任务决策。速度闭环由 `bb_simulation --tag-camera …` 驱动，`bb_replay` 按采样时间配对 `replay.jsonl` 和 `tag-frames.jsonl`。`MissionManager` 持有 `TagFlightTask`，机载入口不接受仿真角点。见[回放契约](../src/mission/tasks/README.md)。

`Ros2MavrosBridge` 可接收世界系速度、机体系速度或带外参的原始 IMU 里程计。坐标转换见[ROS 输入](../src/hal/ros2/README.md)。

`bb_vision` 提供 `ImageFrame`（不可变共享像素缓冲）、`IDetector`、`IInferenceEngine`
接口与 OpenCV ArUco 的 `AprilTagDetector`（tag36h11）；`--self-test` 生成 ID7 图并解码。
正常模式订阅前/下视话题，下视 TagThread 执行 AprilTag；前视板面几何/PnP/雷达七点/外观描述子已迁为
`perception/front/*` 库（10 项 L1），但 `VisionApplication` 仍缺前视曝光姿态/标定/队伍/板位上下文，
前视线程只做帧统计/健康并明确标记 `front detector not configured`，不伪造检测；相机标定/`CameraFrame` 契约见
`perception/camera/*`（尚未接入图像桥，见第 12 节）。
检测写 `detections.jsonl` 与 `vision_summary.json`，可选发布 `/boom_birds/vision/observations`
（`std_msgs/String`）；`bb_core` 当前不消费该话题。YOLO/RKNN 推理仅保留接口，无模型与实现。

## 11. 真值隔离与验证边界

- **目标级真值隔离（第十二轮完成）**：`bb_app_core` 不再链接 `bb_sim_core`；`SimulationDriver`
  移入 `bb_sim_app` 并只链接到内部 helper `bb_core_sim`（`bb_simulation` 启动）。`bb_core`、
  `bb_vision`、`bb_replay`、`bb_onboard`、`bb_simulation` 均不含 `SimulationWorld`/`SimulationEvaluator`/`runSimulation` 符号
  （`evidence/sim-isolation.txt`）；`bb_core --mode simulation` 被拒绝并提示 `bb_simulation`；
  `bb_core_sim` 仅接受 `--mode simulation`。真值仍只进入独立评价器，不进入任何消息 payload。
- 测试覆盖与未验证项见 `docs/VERIFICATION.md` 与 `docs/REFACTOR_DELIVERY.md`。
  真实 MAVROS/PX4/相机/TMF/RK3576/RPi5 实板运行、Gazebo/SIH 全链、旧 Python 算法完全对齐
  均未被本轮证据覆盖，须在已知问题中逐项列明。

## 12. 纠偏后新增模块与运行时接入（2026-12-29）

- **导航**：`navigation/trajectory`（`PathTiming`/`RoutePlan`/`Guidance`，旧 27UC mission.json/route.v1 解析与
  `TrajectoryReferencePlayer`）；`MissionLoader` 对 `.json` 路线任务分派，`MissionManager` 在 `MissionDefinition.route`
  非空时委托玩家推进 Takeoff/Transit/Hold/Return/Landing/WaitDisarm（控制参考 0.55 m lookahead，到达判定基于真实航点）。
  `navigation/mapping`（`EchoMap`/`ObstacleMap`/`TofEchoProjection`/`ActiveScan`/`PoseContinuity`）与
  `navigation/planning`（`ObstaclePolicy`/`DetourRetry`/`AvoidanceSupervisor`/`ShockDetector`/`RecoverySupervisor`）。
- **运行时避障**：`FlightRuntime` 在 `algorithm.avoidance.enabled=true`（`simulation.yaml` 和 `replay.yaml` 开启；`onboard.yaml` 默认关闭）
  时，每帧新 TMF 轴向深度经 `EchoProjector` 投影为回波云并更新 `ObstacleMap`；`ObstacleEvidence`（ForwardGuard + 回波云）
  与任务 leg 元数据送入 `AvoidanceSupervisor`：Stop/Retry/Retreat 保持当前导航位置、Clear/Slow 用 `allowedSpeedMps` 限速、
  Latched/returnRequested fail-closed（`avoidance_return_requested`/`avoidance_latched_*`）。静态表面当前为空（旧 CAD
  `crossSection`/`energySweep` 未迁）；无 EGO Detour 规划器时持续障碍经重试后 fail-closed；本开关不改变 Guard 的独立阻塞语义。
- **TMF 真实输入**：`TmfInputContract`/`TmfRosInputBridge`，`Ros2MavrosBridge` 同时订阅旧 16UC1 与 `tmf8829_v1`
  增强契约，`OnboardDriver` 从 `sensor.cameras.tmf_topic`/`sensor.tmf` 接线；真实驱动/发布端未迁（BLOCKED）。
- **SITL/SIH**：`hal/sitl/*` 环境策略、SIH 守卫/中继/时钟、`TestOnlyMavrosSink` 与 `--environment sitl/sih`/`--sih-pid*`；
  仅显式 test-only 授权。SIH 和 x500 的安装版 launch 用默认悬停任务通过辅助起降。仿真启动先等待 setpoint 订阅，运行中仍逐条检查发送条件。
- **Gazebo 软件资产**：`simulation/gazebo/*`（场景/rig/可达性/评价/矩阵）与 `launch/gazebo_*`；真值只进评价侧；
  175 g 平地世界通过图像、IMU、下视扫描线与未解锁遥测检查，未用这些输入完成飞行。
  `bb_gazebo_tmf` 将仿真深度图转成 `tmf8829_v1`。`bb_onboard --gazebo-clock` 用 `/clock` 驱动 `SimulationClock` 和调度器，仅允许 `dry_run` 且不创建 MAVROS 输出端。
- **回放兼容**：`OldReplayConverter` + `bb_replay_convert`；`ReplayClock`/`ReplayDriver` 支持 epoch>1 重锚；旧真实录制缺失。
- **台站/平台/关停**：`bb_station` 只读核心（21/22 项 L1 + 真实旧批次 L2，地形/执行 BLOCKED）；平台 profile/`config/platform/*`
  （x86 安装与两种 ARM64 平台配置的最小交叉构建）；`ProcessSupervisor` 以 `shutdown_timeout_ms` 宽限 + SIGKILL 实现进程层有界关停
  （进程内 `FlightRuntime::stop()` 若 sink 永不返回仍无界，残余）。
- 模块级证据与 BLOCKED 明细见 `docs/FUNCTIONAL_MIGRATION_MATRIX.md` 与各模块 README。
