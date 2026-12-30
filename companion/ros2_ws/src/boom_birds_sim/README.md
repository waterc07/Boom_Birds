# SIH、Gazebo 与回放基准

> **迁移期说明（2026-12-29，D-108）**：本模块的旧 Python 实现保留为迁移基线；上位机 C++20 重写目标在 [onboard/](../../../../onboard/README.md)（当前 PARTIAL，速度控制主线/TMF/会话/自研仿真回放/下视 Tag 等子集已迁，详见 [交付说明](../../../../docs/REFACTOR_DELIVERY.md) 与 [迁移映射](../../../../onboard/docs/MIGRATION.md)）。本轮未切换正式部署、未删除旧代码。

## 快速了解内部架构

本包提供合成输入、SIH/SITL、Gazebo 采集回放与离线评估。`boom_birds_sim/` 包含场景生成、运行、回放和评估工具；`launch/` 与 `config/` 组织仿真入口及参数；`worlds/`、`assets/`、`gazebo/` 保存场景、资源与 Gazebo 相关实现；`test/` 保存回归测试。

感知诊断通常沿场景 → 模拟传感器 → 采集/回放 → VIO 与深度 → 独立评估进行；完整导航闭环的目标与实际阶段进度分开说明，见下文和 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)。


环境为 WSL Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。飞控仿真只连接本机 SITL，传感器台不连接飞控；数据和日志写入指定的新目录。

## RMUC2027 仿真架构

Gazebo 与机载代码一起集成到 `main`。仿真场景、传感器适配和 launch 归本包，使用独立构建与运行前缀。当前完成项见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)，首轮数据见 [10-29 记录](../../../../docs/history/STATUS_2026-10.md#2026-10-29-rmuc2027-gazebo-地图仿真分支)。尚未实现的入口和配置在表中标为“拟新增”。

### 目标与两条运行链

目标是在 RMUC2027 地图上验证项目自己的“同帧双目＋飞控 IMU → 双目 VIO／稠密深度 → 局部地图／EGO → Companion 姿态控制 → PX4”闭环，逐层记录失败原因。地图用于生成视觉、碰撞和评估参考；不把地图网格或真值位姿直接提供给规划、定位或正常任务控制。

```mermaid
flowchart LR
    Arena[RMUC2027 场地] --> GZ[Gazebo 世界与四旋翼动力学]
    GZ --> Stereo[同帧左右目与 CameraInfo]
    GZ --> Sensor[模拟 IMU]
    Sensor --> PX4[本机 PX4 SITL]
    PX4 --> Mavros[MAVROS 与飞控输入适配]
    Mavros --> IMU[项目 FRD IMU]
    Stereo --> VIO[双目 OpenVINS]
    IMU --> VIO
    Stereo --> Depth[双目计算深度]
    VIO --> Pose[pose_adapter]
    Depth --> Map[局部地图与 EGO]
    Pose --> Map
    Map --> Exec[会话与轨迹执行]
    Exec --> Control[Companion 位置速度闭环]
    Pose --> Control
    Mavros --> Control
    Control --> Att[姿态与推力 setpoint]
    Att --> Mavros
    Mavros --> PX4
    PX4 --> GZ
    GZ -. 真值位姿与深度 .-> Eval[独立记录与离线评估]
    VIO -. 算法输出 .-> Eval
    Depth -. 算法输出 .-> Eval
```

图为目标闭环，不代表现有 capture/replay 已实现这些连线。PX4 到 Gazebo 的边是模拟器内部执行器接口；Companion 仍只发送高层姿态／推力，不输出 PWM/DShot。

| 运行模式 | 用途 | 运动与输入 | 控制边界 |
| --- | --- | --- | --- |
| `sensor_rig` | 图像、标定、同步、VIO、深度排查；保留现有 capture/replay/evaluate | 现有无重力力驱动传感器台；Gazebo 原生 IMU；先录后回放 | 不启动 PX4/EGO 飞行控制；通过也只代表感知基准 |
| `flight`（拟新增） | 起飞、规划、避障、到达、降落与故障停发 | 有重力四旋翼；Gazebo 负责运动和传感器；PX4 SITL 负责底层闭环 | 复用生产算法与会话门控，仿真专用启动；默认不自动开始任务 |

完整闭环只用一个动力学后端：Gazebo＋PX4 Gazebo 接口。已有 SIH 森林／Tag 测试保留为独立回归，不把 SIH 的运动、Gazebo 的相机和另一套地图混成同一闭环。官方 X500 仅用于接口对照；项目机体的质量、惯量、碰撞包络、推力模型未定义并验证前，不能宣称项目机体动力学通过。

### 模块与文件归属

继续使用现有包，不新增第二套 VIO、规划器、位置控制器或轨迹协议。仿真配置与适配器归 `boom_birds_sim`；通用行为修复才进入 sensing/control/bringup。

| 层 | 复用与拟新增内容 | 职责 |
| --- | --- | --- |
| 场地／模型 | `sim/assets/rmuc2027/`、`sim/worlds/rmuc2027.sdf`、`sim/config/arena/*.yaml`；机体 `sim/models/`（拟新增） | 场地来源／散列、起点、局部测试区域、机体／传感器安装；本包收纳运行模型，原始 CAD／归档不复制入库 |
| 场景生成 | 现有 `gazebo_fixture.py`；`gazebo_arena.py`（已实现配置／资产校验） | fixture 保留传感器与标定生成；arena 负责外部场地、区域与模型组合；不在 fixture 中持续堆叠任务逻辑 |
| 仿真输入 | 现有 `gazebo_capture.py`；`gazebo_inputs.py`（拟新增） | 独占左右图配对、CameraInfo、编码、帧名和采样戳适配；flight 不依赖录包器转发实时输入 |
| 运行编排 | 现有 `gazebo_run.py`；`gazebo_session.py`（已实现感知采集编排） | 资源锁、进程所有权、启动状态机、超时、退出与结果清单；命令行薄封装 |
| 算法／任务 | sensing 的 depth/pose_adapter，OpenVINS，EGO，bringup 的 lifecycle，control 的 PX4 接口 | 保留现有职责、参数校验、执行许可及失效门控；不直接启动带 V4L2 输入的 hardware launch |
| 闭环入口 | `sim/launch/gazebo_navigation.launch.py`、`tools/run_gazebo_mission.sh`（拟新增） | 组合模拟输入、算法和本机 PX4；不修改实机默认入口；Mission.START 前不飞行 |
| 回放／评估 | 现有 replay/evaluate/matrix；按需扩展任务评估 | 回放发布白名单输入；真值只进入独立评估；每项给出 PASS/FAIL/NOT RUN |

表内 `sim/` 指 `companion/ros2_ws/src/boom_birds_sim/`。拟新增文件随相应阶段实现，不提前创建空壳。前视深度导航是仿真主线；下视 Tag、测距与返库沿用独立任务接口，在基础导航通过后再加入场景，不作为首轮全部启动的依赖。

### 文件目录与地图目标

以下目录已经落盘；上表中的新节点／闭环入口仍为拟新增，不创建空壳。

```text
boom_birds_sim/
├── assets/rmuc2027/
│   ├── models/rmuc2027_terrain/{model.config,model.sdf,meshes/}
│   ├── provenance/                      # 来源、许可与转换记录
│   ├── planning/                        # 几何检查脚本／结果、targets.png
│   ├── manifest.json                    # 82 个模型文件的 SHA256
│   └── README.md
├── worlds/
│   ├── rmuc2027.sdf                     # 场地、光照、物理系统；无无人机
│   └── rmuc2027_targets.sdf             # 调试预览，7 个无碰撞可视标记
├── config/arena/
│   ├── rmuc2027.yaml                    # 模型路径、坐标与范围
│   └── rmuc2027_scenarios.yaml          # 目标、相对偏移与故障用例
├── boom_birds_sim/
│   ├── gazebo_arena.py                 # 资产／场景校验、相对目标转换
│   ├── gazebo_session.py               # 受控感知启动与阶段编排
│   ├── gazebo_texture.py               # 可选表面纹理派生；几何／碰撞保留
│   ├── gazebo_fixture.py               # 现有传感器／标定生成
│   ├── gazebo_run.py                   # 现有 baseline/capture
│   ├── gazebo_capture.py
│   ├── gazebo_replay.py
│   └── gazebo_evaluate.py
└── launch/                             # 现有 SIH 等入口；Gazebo 闭环待实现
```

地图约 205 MiB，独立保留模型层级；世界使用 `model://rmuc2027_terrain`，不依赖 Windows 原件。构建安装清单包含 assets/worlds/config；构建及来源核验结果见 STATUS。模型来源和复制校验见[地图说明](assets/rmuc2027/README.md)。配置路径以包根为基准；session 已读取地图 YAML、校验目标 YAML 并使用 S00 参考位置。导航／故障用例仍为禁执行规划，尚未接入飞行运行器。`rmuc2027_targets.sdf` 为目标预览：7 个唯一位置用无碰撞球标记，蓝色为参考悬停点，绿色为一般目标，红色为绕障终点；模型名 target_00～target_06。该 world 只供调试展示，感知／闭环评估使用不带标记的 world，避免额外视觉特征。

候选参考悬停点 P0=`(-11,-4.5,1.5)`，以下坐标均为 `arena_world` 米制坐标；P0 不是接地出生位姿，z 不是离地高度。

| 用例 | 候选目标 | 验证目的 |
| --- | --- | --- |
| S00 静止 | P0 无位移 | 完整初始化、双目／IMU 时序与视觉更新 |
| S01 直行 | P0 → `(-9,-4.5,1.5)` | 2 m 跟踪、悬停与到达 |
| S02 侧移 | P0 → `(-11,-2.5,1.5)`，初始 yaw=0 | 2 m 侧向速度／坐标与观测覆盖 |
| S03 非零航向 | 同 S02 终点，初始 yaw=π/2 | 沿机头前进 2 m 的非零航向闭环 |
| S04 绕障 | `(-11.6,-2,1.0)` → `(-11.6,2,1.0)` | 直线经过地图现有高障碍，只给终点让 EGO 绕行 |
| S05 往返 | P0 → `(-7,-4.5,1.5)` → `(-7,-2.5,1.5)` → P0 | 分段目标、返程和原局部参考保持 |
| S06～S09 故障 | 基于 S01 | 深度停发、VIO 停发、时钟暂停／回跳 |

[目标图与离线几何检查](assets/rmuc2027/README.md#候选目标与几何检查)用于筛选场景，不代表轨迹、可见性或飞行通过。配置同时给出 `goal_offsets_start_flu_m`；运行时冻结 READY 的测量位置和水平航向后转换到原 VIO `global` 系，整个往返使用同一个参考。地图坐标和评估对齐不能成为真值控制输入；侧移与返程还需核验前视覆盖／偏航策略。

### 配置、坐标与时间契约

- 每次运行由一份场景配置解析并冻结运行配置：地图路径／散列、传感器尺寸与频率、K/D/基线／安装变换、机体档位、初始世界位姿、目标、随机种子、任务预算、故障计划及各构建前缀。字段与校验随实现落地，感知 session 已加载并校验场地配置、模型散列与目标坐标一致性；飞行任务配置加载器仍未实现。
- SDF 传感器、NPZ、Kalibr chain、pose_adapter 外参和 bridge 配置必须来自同一份几何定义；生成后逐项核对。目标档显式设置 `max_cameras=2/use_stereo=true`。现有 mono/noiseless 回放保留为诊断档，不能默认为双目或真实噪声验收；不用全局字符串替换隐式决定新档位。
- 地图世界系 `arena_world` 为米制 Z 向上；VIO 的 `global` 仍由估计器初始化，不设为真值原点。保存 `T_arena_global` 只供离线误差对齐。任务目标在原 VIO 局部系内给出；若需要场地坐标目标，必须另有显式、可验证的定位来源，不能读取评估变换下发目标。
- `body` 为 FLU；flight 的 `/boom_birds/imu` 按现有接口为 FRD，来自 PX4→MAVROS→IMU 适配；Gazebo 原生 IMU只接模拟器后端或独立诊断话题。当前 sensor_rig 的 FLU IMU及对应外参保持独立档位；切换到 FRD 时连同 `T_I_C0/T_I_B` 一起生成，禁止只翻 IMU 轴而保留旧外参。IMU 融合姿态不作为 VIO 输入。
- 左右图必须使用原始相同采样戳；不近似配对、不重写时间戳。深度为米制光轴 Z、32FC1／NaN，XYZ 同帧；无效、过期和未知观测不能清空地图。生产话题、速度所在坐标系与 QoS 以 [接口契约](../boom_birds_interfaces/config/contract.yaml) 为准。
- 每轮只有一个 `/clock` 发布源。Gazebo 运行和 bag 回放互斥；算法、EGO、会话、控制相关 ROS 节点显式核验 `use_sim_time`，不从 launch 参数存在推断节点已使用。采样配对／轨迹有效期用已对齐的仿真时域，进程启动／退出死锁保护用墙钟。
- flight 前必须核对 PX4 仿真时钟、MAVLink TIMESYNC／time_boot_ms、ROS Header 与控制器内部计时；当前墙钟定时器与超龄判断是否兼容低实时因子属于待验证项。先做暂停／恢复、倍速与回跳试验；回跳撤销会话并重启，不能静默修正旧轨迹。未通过前，不用放大控制超时解决约 0.088 的实时因子。
- PX4 的原生估计与后备链单独标注。模拟 GPS 可用于 `gnss_diagnostic` 接口对照，但不进入 Companion 的导航定位，也不能据此宣称无 GPS 返航／降落通过；无 GPS 后备光流／测距输入及 PX4 融合须另做场景和失效验证。

### 启动状态机与证据隔离

目标顺序为 `PREPARE → WORLD_PAUSED → INPUT_READY → STATIC_INIT → ESTIMATOR_READY → READY → RUNNING → STOPPING → CLOSED`；新 `session` 已实现感知采集的暂停加载、实际输入就绪及阶段触发；旧 `capture` 的固定 `sleep(2)` 仅保留为兼容入口，不满足此设计。

1. PREPARE：校验模型、配置、安装来源与本机端点；持有独立 ROS domain、GZ partition、PX4 instance／UDP 端口锁和新输出目录。完整闭环先用一个冻结安装闭包；拒绝缺包或混入旧 API，记录 Python 导入路径、ELF／插件来源和 Git／子模块 SHA。
2. WORLD_PAUSED：加载 world、渲染资源、ROS 桥、记录器及算法订阅；显式暂停。冷启动允许墙钟等待，但初始化与运动计时不能提前开始。
3. INPUT_READY：从图关系和受控步进实际确认两目、两份 CameraInfo、IMU、时钟及录包写入；只看到话题名称不算就绪。预热帧也记录，传感器台保持静止；flight 保持未解锁。
4. STATIC_INIT：输入齐备后从当前仿真时刻开始计静止窗口；后续运动以本轮阶段时刻为基准，替换绝对 5～40 s 自动激励。VIO 需实际初始化、视觉更新和新鲜状态；单纯 IMU 输出或首条 odom 不能代替。
5. READY：感知阶段允许启动预设台体运动；flight 还要求姿态参考、控制输入、PX4 未解锁状态及模式回读满足已有门控，然后等待显式 Mission.START。规划失败、过期输入和初始占用不能绕过。
6. STOPPING：撤销执行许可并记录停发；flight 正常收尾须独立确认 landed/disarmed，再退出本轮进程组。无回读或进程崩溃记异常，不能用杀进程表示降落成功；最终只清理由本轮创建的资源。

原始传感器与真值分开记录；至少保留 `inputs/`、`truth/`、`outputs/`、`logs/`、冻结配置与 `manifest.json`、`processes.json`、`evaluation.json`。回放器只允许发布图像、CameraInfo、IMU、时钟和该阶段显式需要的非真值状态；拒绝真值位姿、真值深度、全局碰撞网格进入算法域。现有把评估话题混在 inputs bag 的格式保留可读，新增格式再做物理分离与白名单检查。RViz 评估视图可叠加真值，但不能产生算法依赖。

### 分阶段交付与通过条件

| 阶段 | 交付 | 进入下一阶段的条件 |
| --- | --- | --- |
| A0 运行闭包与数据契约 | 配置校验、冻结前缀／来源清单、真值发布白名单、FLU/FRD／外参检查 | 输入源唯一，几何一致，旧 API 不混用；本机资源冲突可拒绝并清理 |
| A1 完整传感器采集 | 就绪握手、静止／运动分段、完整 bag、冷启动耗时与实时因子 | 从静止窗口开始录到完整请求时长；原图像／IMU门限及单调时间检查通过；暂停／重置行为明确 |
| A2 双目 VIO 与深度 | 显式双目档、实际视觉更新、独立轨迹误差、分距离／材质深度误差 | 沿用现有质量门限并记录配置；无尺度／时间拟合掩盖误差。单目仅保留对照，不代替双目主线 |
| A3 局部地图与 EGO | 回放及在线无控制规划，深度／位姿配对诊断、地图与轨迹记录 | 已知自由起点、可见障碍与未知区语义正确；有周期可执行轨迹及碰撞失效停发；不向 EGO 注入全场地图 |
| A4 PX4 Gazebo 控制对照 | 动力学与时钟接口、姿态参考、起飞／悬停／降落 | 先用独立显式控制对照排除 VIO/EGO变量，证据标注输入替身；真实算法闭环中替身全部关闭。位置／速度／航向响应与最终 landed/disarmed 均需实证 |
| A5 完整导航与故障 | 双目感知→EGO→Companion→PX4→Gazebo 的到达／降落与故障矩阵 | 无真值进入正常控制，轨迹／到达／碰撞／边界／失效后实际动作分别通过；同配置重复后保留逐轮结果，不能只取成功轮 |

A4 的最小启动／时钟／未解锁接口检查可在 A0 后单独准备；有动力运动与 A5 闭环须满足对应前置条件，不把 A4 控制对照当作 A2/A3 已通过。

场景按“小范围空旷运动 → 单障碍直行／侧向／非零航向 → 局部复杂通道 → 地图多区域”推进；每场景固定起点、目标、种子和允许的机体包络。故障至少覆盖单目丢帧、IMU／VIO／深度停发、规划撤销、setpoint 停发、模式确认失败、时钟回跳、PX4 重启与进程退出。每项同时记录 Companion 拒绝／停发和 PX4 后续状态，不用一种证明另一种。

感知采集的 45 s 不等于允许飞行 45 s。闭环任务区分工程诊断预算与规则评估预算，仍按 [规则基线](../../../../docs/RULE_BASELINE.md) 核对；不修改既有 30 s 规则口径或历史 45 s 工程测试决策。路径坐标、机体参数与新场景任务门限需在相应阶段固定，不在本规划中编造数值。

实现顺序固定为 A0、A1、A2、A3、A4、A5。阶段结果及当前阻塞只维护在 STATUS；上表作为进入下一阶段的条件，不随单例结果放宽。运行与回放命令见下节。

## 受控感知 session

`run_gazebo.sh session` 是地图感知采集入口；不启动 PX4／EGO 或飞行任务。`--case perception_motion` 使用 S00 的参考位置并施加独立台体激励；`--case S00_static` 全程保持静止。导航目标配置的 execution_enabled 仍为 false，不能用此入口执行 S01～S09。

本轮使用独立复制的 Cyclone DDS／loopback 配置，激活路径由 `BB_GAZEBO_MIDDLEWARE_ENV` 指定；不修改系统默认 RMW。session 使用独立 ROS domain/GZ partition，先暂停启动 Gazebo，再受控步进（原生 Gazebo 时钟确认上一批完成后才排下一批）直到实际收到双目、两份 CameraInfo、IMU、深度真值、位姿真值和时钟。随后通过插件服务置位阶段原点：先静止 5 s，5～40 s 台体激励，末尾静止；计时不再从世界绝对 0 s 开始。记录完整请求时长；冷启动和采集分别用墙钟限制。session 使用地图模型生成本轮 `sensor_world.sdf`（world 名 bb_sensor），不直接运行无传感器的基础 world 文件。静止窗口是输入阶段，不等于 VIO 已初始化；实际视觉更新和质量另由 replay/evaluate 核对。

新录包格式把传感器留在 `inputs/`、真值放在 `truth/`；不发布真值 ROS 话题。replay 的输入白名单不变，evaluate 同时支持旧混合 bag 和新分离格式。现有单目／FLU 诊断档保留，新 session 显式生成双目／FLU 模拟标定；此输入不是正式 FRD 飞控链。

当前隔离构建批次为 `/home/waterc/workspace/Boom_Birds-local/bb_build/gab-map-validation-20261029/implementation-01/`，包含源快照、构建脚本与散列。构建和实测状态以 STATUS 为准。隔离运行需关闭源码覆盖，且指定运行根检查导入与 OpenVINS 来源：

```bash
# 在主工程根执行；要求该批次 install 已构建并通过来源核对。
export BB_GAZEBO_BUILD_ROOT=/home/waterc/workspace/Boom_Birds-local/bb_build/gab-map-validation-20261029/implementation-01
export BB_NAV_INSTALL=$BB_GAZEBO_BUILD_ROOT/install
export BB_OV_INSTALL=$BB_GAZEBO_BUILD_ROOT/install
export BB_GAZEBO_SOURCE_OVERLAY=0
export BB_GAZEBO_MIDDLEWARE_ENV=$BB_GAZEBO_BUILD_ROOT/middleware/activate.sh
export LIBGL_ALWAYS_SOFTWARE=1
bash companion/ros2_ws/tools/run_gazebo.sh session \
  --runtime-root "$BB_GAZEBO_BUILD_ROOT/install" \
  --root "$BB_GAZEBO_BUILD_ROOT/source" \
  --case perception_motion --duration 45 --headless-rendering \
  --out "$BB_GAZEBO_BUILD_ROOT/capture-NEW"
```

本轮脱机质量对照显式使用 `replay --rate 0.25`，预算档和 `--depth-profile fullres` 分别写入新输出目录，再执行 evaluate。该倍率是墙钟回放速度，不代表实时计算通过；同一 bag 的两次回放不是两个独立场景。门限与精确匹配真值方法不变，远场失败不能靠缩小评估范围改成 PASS。实际结果见[本轮记录](../../../../docs/history/STATUS_2026-10.md#2026-10-29-受控地图采集与双目回放)。

前台运行使用 `--gui`，可用 `--gui-config <文件>` 设置视角；与 `--headless-rendering` 互斥。地图俯视配置为 `config/gazebo/foreground_gui.config`。按用户要求，当前仿真运行须先检查后台与可用内存，确认没有并行采集／回放／构建，再以前台窗口运行；完整采集退出后才运行算法回放。

WSL＋NVIDIA 的前台命令（已激活同一隔离安装及私有 DDS 后执行）：

```bash
unset LIBGL_ALWAYS_SOFTWARE
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
export QT_QPA_PLATFORM=xcb
python3 -m boom_birds_sim.gazebo_session \
  --runtime-root "$BB_GAZEBO_BUILD_ROOT/install" \
  --root "$BB_GAZEBO_BUILD_ROOT/source" \
  --gui --gui-config "$BB_GAZEBO_BUILD_ROOT/install/boom_birds_sim/share/boom_birds_sim/config/gazebo/foreground_gui.config" \
  --duration 45 --out "$BB_GAZEBO_BUILD_ROOT/capture-GUI-NEW"
```

不能只凭窗口标题或进程存在判断可见；需看到实际地图画面。WSLg 标题含 `[WARN:COPY MODE]` 且窗口透明时，先检查 `/mnt/shared_memory` 和 weston.log；本机的临时修复是创建该目录并挂载 128 MiB tmpfs，未改 fstab 或 WSL 全局配置。依据与实测见[前台记录](../../../../docs/history/STATUS_2026-10.md#2026-10-29-前台-gpu-运行与-wslg-显示修复)。不强制 `QT_XCB_GL_INTEGRATION=xcb_egl`：本机此组合出现 GLX 当前上下文错误。

`--pause-test` 在阶段开始约 2 s 暂停／恢复，检查暂停期间时钟不前进；`--reset-test` 则注入世界重置，只有采集检测回跳并拒绝继续才通过该故障项。两者互斥。输出含 runtime/environment/manifest/session/capture/processes JSON 与两份 bag；失败目录保留，不覆盖重试。


### 可选表面纹理诊断

原 STL 的纯色表面缺少可唯一匹配的纹理。`gazebo_texture` 将视觉 STL 转为保留三角面及其顶点位置的 OBJ，按主法向投影 UV，再叠加固定 seed 的表面纹理；碰撞网格逐字节复制。它改变外观，只能建立独立的纹理诊断结果，不能替代原 CAD 场景的质量结论。感知诊断 session 默认保留原模型。

在已激活的隔离安装环境中生成一次，输出必须是源模型以外的新目录：

```bash
python3 -m boom_birds_sim.gazebo_texture \
  --source "$BB_GAZEBO_BUILD_ROOT/install/boom_birds_sim/share/boom_birds_sim/assets/rmuc2027/models/rmuc2027_terrain" \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gab-map-validation-20261029/texture-NEW/rmuc2027_terrain
```

session 显式增加 `--texture-model <生成模型目录>` 才选择派生模型。加载前核对原 SDF 散列、派生文件散列及碰撞字节；运行清单记录 appearance_profile 和独立 texture-manifest.json。派生模型含绝对资源 URI，生成后保持原路径。OBJ／PNG 写在 bb_build，不重复纳入 Git 或默认安装资产。K/D、基线、传感器位置、物理几何、质量门限及评估 ROI 不变。

不要读取正在写入的 SQLite bag；等待 session 关闭并核对退出状态后再回放或分析。运行时进度读取 capture-status.json，不打开数据库。

## 构建

依赖：已有 ROS/MAVROS、Gazebo Harmonic、python3-gz-transport13、python3-gz-msgs10、ros-jazzy-ros-gz-bridge、ros-jazzy-rosbag2-py、ros-jazzy-rosbag2-transport。兼容构建入口沿用既有 OpenVINS／导航前缀；新 session 使用上节隔离批次。

~~~bash
cd /home/waterc/workspace/Boom_Birds
bash companion/ros2_ws/tools/build_gazebo.sh
~~~

默认安装在 `~/workspace/Boom_Birds-local/bb_build/gazebo-workspace/install`；可用 `BB_GAZEBO_BUILD_ROOT` 覆盖。主开发安装树提供基础包，Gazebo 安装树提供仿真插件与配套包。仅在调试源码时设置 `BB_GAZEBO_SOURCE_OVERLAY=1`。构建使用 `build_all.sh` 的锁和并发限制。Gazebo 插件只有 `BB_BUILD_GAZEBO_MOTION=ON` 才编译，常规 SIH/Pi 构建保持关闭。

## 阶段 0：PX4 与 MAVROS

~~~bash
bash companion/ros2_ws/tools/run_gazebo.sh baseline \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-baseline
~~~

启动官方 X500、PX4 daemon 和 MAVROS，观察 40 s。baseline.json 检查连接、IMU、位置消息和全程未解锁；结束时关闭本轮进程组。官方模型使用模拟 GPS，此测试不属于无 GPS 导航验收。

## 二代铝件板 175 g 机体

[Gazebo 动力入口](../../tools/run_aircraft_motor_sitl.py)、[任务场景生成](../../tools/prepare_task1_gazebo.py)、[实时 SIH](../../flight/scripts/rmuc2027_realtime.py) 和[制动重定位](../../flight/scripts/rmuc2027_braking.py) 默认读取 `~/workspace/Boom_Birds-local/bb_build/aircraft-175g-20261220-01/`。Windows 同名 `artifacts/` 目录保留输入、模型和本机启动脚本 `Start-Gazebo.cmd`。Gazebo 可用 `--assets` 指定含 `dynamics.json` 和 `models/` 的目录。SIH 的 `--model-dir` 指向其下的 `models/aircraft_175g_collision/`。

- 总装 V212.12，FLU 质心原点。STEP 以 mm 导入，前、左、上对应总装 −Z、−X、+Y。365 个实体以同一体密度分配 175 g。隐藏球体未导出，两件完全重合的镜像支架只计一次。电池、相机和四个电机均计入整机。Gazebo 拆分附加 link 后扣除相应质量、一阶矩和惯量。
- 电机中心间距 58 × 58 mm。Gazebo 使用相对质心的实际力臂和分段推力，悬停初值 0.275。PX4 SIH 采用对称等效力臂 29 mm、线性推力和完整 FRD 惯量，悬停初值 0.286885。推力、反扭矩及电机时间常数沿用旧估计。两者的 rate K 均为仿真初值。
- 27UC 板面 z = 1.812 m，脚底相对质心 −29.8814 mm。出生留 2 mm，质心 z = 1.8438814 m。Gazebo 解算碰撞接触。SIH 限制质心高度，保留这 2 mm 几何余隙，不能验证四脚接触力。
- 新模型贴地时，测距头离地约 5.5 mm，下视相机离地 12.75 mm。两者均低于 20 mm 近端限制。静止不要求有效测距，原任务由 IMU 起步。

在仓库根生成空地场景。需要 WSL 的 PyYAML、NumPy、Gazebo Transport 13 Python 绑定和 PX4 SITL 构建。ROS 入口使用 Jazzy 的 ros_gz_bridge 和 MAVROS。

```bash
tool=companion/ros2_ws/tools
python3 "$tool/run_aircraft_motor_sitl.py" --generate-only \
  --out "$HOME/workspace/Boom_Birds-local/bb_build/aircraft-175g-$(date +%Y%m%d-%H%M%S)"
```

把 `--generate-only` 换成 `--gui` 启动本机联调。重建输入时，用 [STEP 导入工具](../../flight/simulation/rmuc2027_step_solids.py) 读取 SolidWorks 导出的 `assembly.step` 并生成 `solids.npz`（本轮 OCP 7.9.3.1）。[模型生成器](../../flight/scripts/rmuc2027_build_aircraft175.py) 还需同一总装的 `bodies.tsv`。以下命令直接使用已归档的积分和三角网格。

```bash
assets=/mnt/d/Users/Admin/Desktop/G-Master/Boom_Birds/artifacts
python3 companion/ros2_ws/flight/scripts/rmuc2027_build_aircraft175.py \
  "$assets/aircraft-175g-20261220-01" "$(mktemp -d)" \
  "$assets/outputs/aircraft-340g-gazebo-20261120/models/aircraft_340g_collision/motor_thrust.yaml"
```

### 340 g 机体动力联调

四个入口显式传 `--airframe 340g` 选择旧机型。不要把旧资产目录和默认的 175 g 机型混用。历史批次的散列复跑见下文。

入口连接本机 PX4 SITL instance 0，工作目录必须为新目录。按 Ctrl-C 停止本轮进程。SITL 输出先按 0～1000 归一化为油门，再按 YAML 插值为推力，最后换算成 Gazebo 电机插件的等效转速。满推力等效速度为 1000 rad/s，反扭矩与升降时间常数沿用 X500 初值。IMU、气压计、磁力计和 NavSat 也采用 X500 仿真定义。验证范围见 [11-20 动力记录](../../../../docs/history/STATUS_2026-11.md#2026-11-20-340-g-机体动力联调)。

默认场景是空地，`--scene rmuc2027` 选择 RMUC2027 地图正 XY 停靠台。旧 340 g 默认生成 300×300×12 mm 跨格板，单格净宽 142.5 mm。默认机头与停机板边缘平行，世界偏航角 +135°，朝 −X、+Y。本轮安装参数和出生坐标见输出目录的 `aircraft-config.yaml`。启动默认运行桥接和 MAVROS，ROS domain 默认 193，发现范围为本机，MAVROS 使用仿真时钟。`--no-ros` 只启动 Gazebo 和 PX4；`--generate-only` 只生成配置。每轮输出 `world.sdf`、`px4-params.json`、`bridge.yaml`、`stereo_sim.npz` 及供 FRD IMU 适配后使用的 `stereo_imu_frd.yaml`。

共用[内参与场景模板](config/aircraft_340g.yaml)。175 g 的外参和基线取自 `dynamics.json`。前视双目使用半分辨率理想针孔模型，基线 65 mm，旧版为 67.737 mm。前视绝对光心、下视内外参及测距安装值是仿真初值。下视相机使用独立固定 link，避免 Gazebo 将它自动计入前视双目的投影基线。桥接输出 `/boom_birds/stereo/{left_raw,right_raw}` 和两路 CameraInfo、`/boom_birds/downward/image`、`/boom_birds/platform/range`、`/clock`。原生 FLU IMU 输出 `/boom_birds/sim/imu_flu` 供诊断；`/mavros/imu/data_raw` 已读到仿真时间戳，项目 FRD IMU 适配、VIO 和任务节点由后续启动编排接入。

旧单板中心绘制 A4 AprilTag 板，使用项目印刷模板 `tag36h11 / ID 7 / 黑框 70 mm`。板面标记为视觉元素，白底和黑格从同一 SVG 生成。

机底 MTF-02P 一体模块和独立下视相机分别安装。仿真光流使用独立的 100×100 下视画面，Gazebo 计算积分光流并送入 PX4 SITL 的 `sensor_optical_flow`。同一模块的单束 ToF 发布到 `/boom_birds/platform/range`。仿真保留近处遮挡，按 0.02–6 m 量程处理，过近返回 `-Inf`，过远返回 `+Inf`。光流与 ToF 光心是仿真初值。仿真台架与 Task 1 结果见 [停机板起步验证](../../../../docs/history/STATUS_2026-11.md#2026-11-21-rmuc2027-原停机板测距盲区)。

### 175 g 多相机独显渲染

[飞行器入口](../../tools/run_aircraft_motor_sitl.py)在本机实际启动 `--airframe 175g --scene rmuc2027` 时自动选择 WSLg NVIDIA。空地、340 g 和默认 `--generate-only` 沿用 Ogre2 与单束测距。显式指定 `--renderer ogre2` 可回到原传感器引擎。机体、相机内外参、ROS 话题和飞控参数不随渲染选项变化。

Windows 入口为资料目录 `artifacts/outputs/rmuc2027-gpu-20261220-01/Start-175g-GPU.cmd`。双击启动 27UC 场地、Gazebo 窗口、机载传感器、PX4 SITL 实例 0、ROS 桥和 MAVROS。加 `--server` 关闭窗口，保留全部传感器。加 `--check` 只检查依赖。关闭窗口或按 Ctrl-C 停止。脚本占用 `px4-gazebo-0`，在终端打印本次输出目录，不发送解锁或起飞指令。

WSL 从主工程根运行。另开终端测量时将 `run` 设为启动时打印的绝对路径。

```bash
bash "$HOME/workspace/Boom_Birds-local/bb_data/rmuc2027-gpu-20261220-01/start-175g.sh"
python3 -Bs companion/ros2_ws/tools/check_gazebo_sensors.py "$run" \
    --seconds 30 --out "$run/check-$(date +%H%M%S)-$$"
```

- [渲染配置](../../tools/gazebo_render.py)只传给 Gazebo 子进程。显式 `--renderer wsl-nvidia` 需要 WSLg 的 DISPLAY、NVIDIA、D3D12、Boost.Thread 1.83 和 Gazebo 8 的 Ogre 插件。无窗口也用 GLX，WSL 本机的 EGL 无窗口路径回落至 llvmpipe。自动选择尊重软件渲染环境变量。
- 机载相机用 Ogre，窗口用 Ogre2。前左、前右和下视均为 640×480 L8、20 Hz。光流保持 100×100 RGB、50 Hz。Ogre 的地胶亮度和反光与 Ogre2 有差异，感知数据对照时记录运行目录的 `renderer.txt`。
- Ogre 在 1×1 GPU lidar 下实测一直返回近裁剪面。改用水平和垂直各 ±0.003 rad、5×5 的内部 `down_range_grid`，只取中心射线还原 `down_range_raw`。原量程处理后仍为单束 `down_range`，盲区内为 −Inf。显式导出加速场景后，单独启动 SDF 不含 Python 测距转发。
- [RealtimePacer](../../flight/native/rmuc2027_mechanism.cpp)按单调时钟对齐 1×，物理步长 2 ms，SDF 中 1.5 是短时追赶上限。暂停、仿真复位或落后超过 50 ms 时重新对时。
- [采样工具](../../tools/check_gazebo_sensors.py)读取当前运行目录的 Gazebo 分区，输出 `samples.csv`、`result.json`、标定和最后一帧。墙钟频率包含渲染等待，仿真频率按消息时间戳计算。窗口边界可能截断首尾帧，另查三路重叠区间的时间戳和最大帧间隔。停止后检查运行目录各进程的 `*.exit`，0 表示正常退出。见[本机验证](../../../../docs/history/STATUS_2026-12.md#2026-12-20-175-g-多相机独显渲染)。

### 27UC 动态场地

在 WSL 主工程根运行。只启动 Gazebo，不启动 PX4、ROS 或相机。已有场景直接运行最后一条命令，`out` 指向该场景目录。

```bash
out="$HOME/workspace/Boom_Birds-local/bb_build/field-$(date +%Y%m%d-%H%M%S)-$$"
python3 -Bs companion/ros2_ws/flight/simulation/rmuc2027_visuals.py --out "$out" --seed 2027
gz sdf -k "$out/world.sdf"
GZ_IP=127.0.0.1 GZ_PARTITION="field_$$" gz sim -r --gui-config "$PWD/companion/ros2_ws/src/boom_birds_sim/config/gazebo/foreground_gui.config" "$out/world.sdf"
```

生成端使用系统 Python 的 NumPy、SciPy、OpenCV，及 g++、pkg-config、gz-sim8、gz-plugin2-register。[分件脚本](../../flight/simulation/rmuc2027_field.py)读取仓库内 V1.0.0 的 STL，按连通零件和轴向位置拆分，写入独立的 `terrain-visuals/`。SDF 用绝对路径引用生成物和仓库中未拆分的静态碰撞文件。移动工程后重新生成。

[关节驱动](../../flight/native/rmuc2027_mechanism.cpp)以 Gazebo 仿真秒计时，暂停期间不推进。生成时随机抽取旋向及变速参数，`--seed` 可复现。重开同一 SDF 沿用 `terrain-visuals/field.json` 对应的参数。运动依据《RoboMaster 2027 机甲大师超级对抗赛比赛规则手册》V1.0.0（2026-10-15）印刷页 95–97、110–111，仅用于场景运动。

- 两座前哨站中部装甲同向，绕各自倾斜 1.5° 的轴转动。前 5 s 线性升至 0.8π rad/s，180 s 回到起始角停转。可用 `--stop 蓝方秒数 红方秒数` 模拟首次被击毁或对方基地护甲展开，提前停在触发角。顶部飞镖靶和塔身固定。
- 基地靶与绿灯沿 Y 轴在 ±0.28 m 间匀速往复。默认 `--dart-speed 0.28` m/s，周期 4 s。连续往复是训练设定，不模拟发射窗口、命中或随机停靶。
- 两面五臂共用一根轴，R 标志固定。小机关和未在激活过程中的大机关为 π/3 rad/s。默认在 180、255、330 s 模拟双方同时触发，每次持续 20 s。每段用局部时间从零计算 `a sin(ωt) + 2.090 − a`，a 在 0.780–1.045、ω 在 1.884–2.000 范围内重新抽取，角度连续。用 `--idle` 取消触发。没有接入裁判系统。
- 地胶、标线和红蓝发光面单独保留。其余运动件按 4 mm、能量机关按 7 mm、静态目标附近按 6 mm、背景按 22 mm 网格选取原顶点。场地关闭阴影。碰撞层剔除运动件原位置的网格，用随关节运动的盒体和圆柱近似，不能据此标定命中边缘。
- 任务和机体生成入口见[地胶](#27uc-地胶)。独立感知场景和旧网页 E/F 复飞保留原版本。新建网页航点任务的场地、左目与测距见[独显配置](../../flight/rmuc2027_station/README.md#新场地与独显)。实测范围见[验证记录](../../../../docs/history/STATUS_2026-12.md#2026-12-20-27uc-动态场地)。

### 27UC 地胶

`tools/prepare_task1_gazebo.py` 的完整场地（任务 1～3、`hover`）和 `tools/run_aircraft_motor_sitl.py --scene rmuc2027` 使用同一套地胶和[动态场地](#27uc-动态场地)。空地、`--terrain` 局部对照和独立感知诊断不套用这组材质。

[地胶生成器](../../flight/simulation/rmuc2027_pvc.py) 使用 `python3 -s` 环境中的 NumPy、OpenCV。印花按 4 × 2 m 重复，底材、间距 2 m 的拼缝和磨损按全场生成。印花和磨损分别使用独立种子，默认均为 2027。深浅底色的线性反照率分别为 0.078、0.21。

[场地生成器](../../flight/simulation/rmuc2027_visuals.py) 按 V1.0.0 网格分组选取朝上的路面、坡道和台面。OBJ 的 UV 为 `(x/32 + 0.5, y/16 + 0.5)`。地胶顶点不减面，保留原标线和碰撞。运行目录的 `terrain-visuals/` 保存 OBJ、MTL 和 4096 × 2048 PNG（128 px/m）。Ogre2 加载反照率、粗糙度和法线贴图时生成 mipmap。

已有场景不会自动更新。用新目录生成，只检查场景时加 `--generate-only`。

### 27UC 场馆与前视单目

在主仓库根执行。输入是 Task 3 已生成的目录，含 `base.sdf`、`world.sdf` 和 `bridge.yaml`。默认双目启动入口不变。

```bash
tools=companion/ros2_ws/tools
work=$HOME/workspace/Boom_Birds-local
src="$work/bb_build/rmuc2027-pvc-20261220-01/task3"
out=$(mktemp -d "$work/bb_build/venue.XXXXXXXX")
export GZ_SIM_RESOURCE_PATH="$PWD/companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models"
python3 -s "$flight/simulation/rmuc2027_venue.py" --source "$src/world.sdf" --output "$out/stereo" --gain 2.3
python3 -s "$flight/perception/rmuc2027_mono.py" --source "$src" --output "$out/mono" --openvins
python3 -s "$flight/simulation/rmuc2027_venue.py" --source "$out/mono/world.sdf" --output "$out/mono/venue" --gain 2.3
gz sdf -k "$out/mono/venue/world.sdf"
```

- [场馆](../../flight/simulation/rmuc2027_venue.py)接受场地或含机体的世界文件。输出目录须不存在。网、看台、操作间、灯架、屏幕只参与渲染，原碰撞体不变。横向网片在 x=±14、y=±7.5 m，上沿 z=2.4 m。网距 `--pitch 0.05`、丝宽 `--wire 0.0025`、顶网 z=6.8 m、相对光强 `--gain`（默认 1）为仿真假设。`--no-overhead` 关闭顶网，`--seed` 改变看台布置。原地胶和模型路径须继续可读。替换印花时把 OBJ、配套 MTL 和新贴图放到同一新目录，检查 MTL 的 `map_Kd`、SDF 的网格 URI 与 PBR 路径，避免仍读到原印花。
- [单目](../../flight/perception/rmuc2027_mono.py)沿用左目针孔内参，光心改到机体 FLU 的 (0.071, 0, 0.0144) m。保留下视、测距、光流、IMU、机体质量和原外壳碰撞体。桥接用 `$out/mono/bridge.yaml`，图像和相机信息为 `/boom_birds/front_mono/{image_raw,camera_info}`。仿真外参见 `front_mono.yaml`。加 `--openvins` 后生成 `openvins/estimator_config.yaml` 与两份链文件，只接原生 FLU IMU `/boom_birds/sim/imu_flu`。原双目任务、实机 FRD 外参和当前 Pi 标定不能直接套用。
- [离线定位](../../flight/navigation/rmuc2027_localize.py)输入单帧 L8 PNG 与已知场地的参考点库。按机位显式指定 `--rig mono` 或 `--rig left`，`--mode structure` 过滤靠近地胶的参考点，`--mode full` 保留地胶纹理。输出机体在场地世界系的坐标（m）和角度（°）。无解不更新位置。该工具不向飞控发消息。

```bash
data="$work/bb_data/rmuc2027-landmark-20261220-01"
python3 -s "$flight/navigation/rmuc2027_localize.py" --map "$data/kp" \
  --image "$data/venue/rgb/q048.png" --rig mono --mode full
```

`raw` 取首解，`fused` 合并本帧候选，`verified` 至少需要两张参考图支持融合解。`conservative` 要求首解与多参考图复核均通过，首解和融合解的水平距离 ≤0.25 m、航向差 ≤3°。各项独立返回，拒绝时对应的 `p` 为空。门槛只用于本批离线测试。使用边缘库时指定 `--map "$data/edges/map" --mode full`。下例额外输入机体原点相同、相对航向已知的两张图。独立的 `heading_check` 取三组融合结果中首对一致解（位置相差 ≤0.45 m，航向对齐后差 ≤4°）。仅供离线复核。

```bash
python3 -s "$flight/navigation/rmuc2027_localize.py" --map "$data/kp" --rig mono --mode full \
  --image "$data/venue/rgb/q050.png" --plus45 "$data/venue/rgb/q051.png" \
  --minus45 "$data/venue/rgb/q049.png"
```

### 27UC 连续定位与回库

[样本生成](../../flight/mission/rmuc2027_flight_samples.py)按 15 Hz 单目、300 Hz FLU IMU 采样。机库上空的已知 XYZ 和偏航用于对齐初始化状态。A 至 D 更换地胶，E 在 C 的轨迹上改用无印花恒定材质。生成器只输出位姿、文件名和 IMU，图像需另行渲染。

[构图](../../flight/perception/rmuc2027_line_map.py)按 CAD 提取结构棱边和标线。[局部配准](../../flight/perception/rmuc2027_edge_fit.py)从 VIO 预测位姿投影可见线段，沿图像梯度法向修正 XYZ 和偏航。不存地胶关键点。离线回放沿用中线单目。175 g SIH 闭环用左镜头，FLU 平移约 [56.084, 33.329, 19.119] mm。渲染、地图和 OpenVINS 使用同一位置。图像送入 [OpenVINS](../../flight/evaluation/rmuc2027_replay_mono.py) 时保留全部像素。仅用于离线分析，未接入飞行 launch。

从仓库根复跑已有 C 组，输入需要本机 runtime 和前一批 ray 模块。以下命令新建目录，测试停留时双流中断。

```bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
t=companion/ros2_ws/tools
localRoot="$HOME/workspace/Boom_Birds-local"
f="$localRoot/bb_data/rmuc2027-track-20261220-01"
ray="$localRoot/bb_data/rmuc2027-landmark-20261220-01/ray"
out=$(mktemp -d "$localRoot/bb_build/track-XXXXXXXX")
m="$localRoot/bb_build/runtime"
source /opt/ros/jazzy/setup.bash
source "$m/install/local_setup.bash"
python3 -sB "$t/rmuc2027_replay_mono.py" --build-from "$m" --exe "$out/replay"
python3 -sB "$t/rmuc2027_replay_mono.py" --exe "$out/replay" \
  --config "$f/vio/config/estimator_config.yaml" --input "$f/C" --outage 14 15 --output "$out/vio/reset"
python3 -sB "$t/rmuc2027_track.py" --frames "$f/C" --vio "$out/vio/reset" \
  --segments "$f/map/segments.npz" --ray-path "$ray" --output "$out/fused/reset"
ln -s "$f/C" "$out/C"
python3 -sB "$t/rmuc2027_track_score.py" "$out" C:reset --methods fused --out "$out/results"
python3 -sB "$t/rmuc2027_return.py" "$out" --method fused --case reset --out "$out/check"
```

- [融合](../../flight/navigation/rmuc2027_track.py)按时间戳读取 frames.csv、各代首个内部状态和新鲜视觉位姿。去掉 `--segments` 和 `--ray-path` 得到纯 VIO 基线。新坐标系无法复核时不给位置，禁止用上一帧填补。
- 双流间隙超过 0.5 s 后重开 OpenVINS。另有 `--reset-on-stale` 在曾经有效且视觉更新过期时重置。开关仅用于故障对照。重锁要求失效前低速、末次地图修正够近、两类边缘连续三次吻合、无 ±1° 初值给出的可信冲突解。局部搜索不能从未知位置全场找回。
- [评分](../../flight/evaluation/rmuc2027_track_score.py)独立读 poses.csv，输出 all 和 mission（t ≥ 4 s）。[回库](../../flight/evaluation/rmuc2027_return.py)按重锁后连续有效样本和历史路径判断能否返回机库上空。冻结放行时的坐标系偏差，只做 20 Hz 运动学反馈及静态净空检查。未模拟下视 Tag、降落或飞控闭环。

### 27UC 运动中断流与闭环回库

[闭环入口](../../flight/scripts/rmuc2027_closed_loop.py)只接受本机 PX4 SIH 实例 3–8。MAVLink UDP 对端为 127.0.0.1。它用 [SIH](../../flight/simulation/rmuc2027_sih.py) 的 HIGHRES_IMU 和姿态做导航，HIL 真值只供生成传感器和评分。伴飞端给 SET_ATTITUDE_TARGET，PX4 闭合姿态和角速度环。GPS 模拟、GPS 融合和 EKF2 外部视觉、测距融合关闭。仿真步进会暂停本实例等待图像处理。

- [前视](../../flight/simulation/rmuc2027_front_render.py) 640×480，10 Hz。沿用换胶批次的无印花模型、标线与结构图。新建 [OpenVINS](../../flight/perception/rmuc2027_live_vio.py) 进程时只复制配置到本次输出目录，按 SIH 调整 IMU 噪声密度和静止检测。
- [下视 LK](../../flight/perception/rmuc2027_down_lk.py) 100×100，使用换胶图像、SIH 陀螺积分和 [测距](../../flight/perception/rmuc2027_downward.py)。测距结合估计位置处 CAD 地面高程。库顶另用下视 Tag36h11 ID 7。纯色面缺少角点时光流会失效。
- [状态机](../../flight/navigation/rmuc2027_recovery.py)在有速度、VIO 正在融合时停前视。最后有效 VIO 超过 250 ms 后制动。稳定后重开估计器，[局部搜索](../../flight/navigation/rmuc2027_relock.py)以光流推算为先验，限水平 0.58 m、高度 0.18 m、偏航 0.126 rad。转向后要第二次搜索并通过连续三帧复核。VIO 连续三次独立更新与融合速度一致才记为 vio_map。等待超时但地标、光流、测距都通过可走 map_only。两类返航均需看到下视 Tag 才进入对准和下降。abort 表示中止 SIH 子进程，不能移植为飞行处置。
- [ULog 审计](../../flight/evaluation/rmuc2027_sih_audit.py)检查模式、融合标志、解锁后的起飞、触地及自动解除武装。[评分](../../flight/evaluation/rmuc2027_recovery_score.py)读取独立 CAD 碰撞检查和 ULog。机库已知起点。SIH 地面为库顶高度的无限平面，路径净空和脚柱支撑另验，不含真实碰撞响应。

第一版在悬停后重开估计器。第二版在命令行加 `--restart-from-estimate`。前视恢复后先完成转向、局部搜索与配准，再由 [SeedVio](../../flight/perception/rmuc2027_seed_vio.py) 用伴飞端估计姿态和速度初始化局部系，关闭空中零速更新。[C++ 入口](../../flight/native/rmuc2027_seed_vio.cpp) 调用 OpenVINS 的 `initialize_with_gt` 装载 17 维向量，位置和偏置初值为零。未读仿真真值。首帧不算视觉证据。连续三次不同的更新通过增量和速度门限后，最近接纳时间仍需在 0.25 s 内。第二版还增加回正过程和进库减速点，末段目标速度上限 0.20 m/s。两版差异不能归因于单个参数。

从本机仓库根复跑第二版。需保留同级 PX4 构建、runtime、前两批地图及本批二进制。脚本检查 SHA-256，依次占用实例 6、7、8，输出目录必须不存在。正式批次三个实例并行。调度和传感器时序会导致复跑差异。

```bash
localRoot="$HOME/workspace/Boom_Birds-local"
batch="$localRoot/bb_data/rmuc2027-recovery-20261220-01"
bash "$batch/v2/reproduce.sh" "$localRoot/bb_data/rmuc2027-recovery-$(date +%Y%m%d)-02"
```

第一版用 `$batch/reproduce.sh`，调用批次中保存的旧版入口。第二版原始数据在 `$batch/v2/`。每次的 `events.json`、`track.csv`、`vio/epoch-*/states.jsonl`、`audit.json` 和 `root/fs/log/*/*.ulg` 保留在批次内。汇总看 `score.csv`。正式组只统计 plan.csv 中 flow=lk 的 9 次。X1 同时遮挡光流，另列。Windows 的同名 reports 目录有离线回放和日志包。

### 27UC 实时闭环

[实时入口](../../flight/scripts/rmuc2027_realtime.py)限定 WSL x86_64 的本机 SIH。连续运行，倍率 1。以停机板中心和规定机头方向为起点，离库前估计 PX4 航向偏置。只在本次子进程设置[机型参数](../../flight/simulation/rmuc2027_airframe175.py)，不修改飞行入口或 PX4 安装树。相机、下视 LK、测距、Tag 及闭环边界见上一节。

- 运行批次传 `--sim-only --guarded --retry`。飞行器上升时和重定位后用估计姿态、速度初始化[单目 OpenVINS](../../flight/native/rmuc2027_realtime_vio.cpp)。初始标准差依次为姿态 0.006 rad、位置 0.05 m、速度 0.040 m/s、陀螺偏置 0.001 rad/s、加计偏置 0.015 m/s²。以上为仿真调试值。初始帧不计视觉更新。
- [前视渲染](../../flight/simulation/rmuc2027_fast_front.py)与 OpenVINS 共用一个顺序任务，地标搜索用另一个任务。用图像采集时刻的状态检查增量，结果超过 160 ms 不再融合。控制循环跳过排队超过 10 ms 的遥测，记录 `queue_s`、`wall`、`dispatch`。沿用 3 次独立视觉更新、增量误差 <0.12 m、速度差 <0.38 m/s、最近接纳 ≤250 ms 的返航统计。
- 测距可用时由测距定高，[局部配准](../../flight/perception/rmuc2027_edge_fit.py)拟合倾角偏差，地图不回写高度。静稳后搜索结构和标线，东线再转 45°，其他路线转 1.55 rad，做第二视角复核。用过去 0.45 s 斜距乘俯仰、横滚修正系数后的斜率估计重启垂速。返航开始边转向边缓行。持续 0.65 s 无融合时，若地标、光流与测距仍新鲜且未进入 Tag 接管，最多补做两次初始化。

### 27UC 340 g 实时闭环

旧批次使用归档源码核验散列。保留同级 PX4、runtime、地图、渲染库、估计器和原始批次。复跑脚本先验散列，串行占用实例 6–8。正式采集使用独立进程并发，时序会变化。

```bash
localRoot="$HOME/workspace/Boom_Birds-local"
batch="$localRoot/bb_data/rmuc2027-realtime-20261220-01"
cd "$localRoot/bb_data/aircraft-175g-20261220-01/legacy"
bash "$batch/reproduce_release.sh" "$localRoot/bb_data/rmuc2027-realtime-$(date +%Y%m%d)-02" main
bash "$batch/reproduce_release.sh" "$localRoot/bb_data/rmuc2027-realtime-$(date +%Y%m%d)-03" east
```

本批主组在 `release/`，追加东线在 `east_release/flight/`。综合判定看 `score.csv`，按时长计的可用率看 `formal_runs.csv` 和 `formal_segments.csv`，实测倍率与周期看 `timing.csv`。上一批第二版对配准脚本有散列校验，现用 `python3 "$batch/replay_old.py" --check` 核对。将 `--check` 换成全新输出目录可在临时目录使用当时的配准版本复跑。

### 27UC Gazebo 四板东线

[网页飞行台](../../flight/rmuc2027_station/README.md)支持自定义航点与布障、机头方向、绕行中断流、途中回库、三维回放、传感器抽帧、航次对比和 12 个原方案的单次实时复飞。

[场景生成](../../tools/run_aircraft_motor_sitl.py)加 `--scene rmuc2027` 时，175 g 默认 `--deck v1`。旧 340 g 默认 `--deck single`，沿用 300 mm 单板、ID 7。基础任务入口保持原单板。[制动工具](../../flight/scripts/rmuc2027_braking.py)省略 `--gazebo-scene` 运行 SIH，175 g 可传 `--deck single` 复跑旧板。Gazebo 分支只接受 175 g 四板。

[板位](../../flight/perception/rmuc2027_plates.py)和 [SDF 纹理](../../flight/simulation/rmuc2027_deck.py)共用 [32 枚码](../../flight/assets/rmuc2027_plates.json)。阵列中心 ENU 为 (1.032376, 1.032376, 1.812) m。以世界 +45° 为右、+135° 为前。P01、P02、P03、P04 的右前偏移依次为 (−100, +90)、(−100, −90)、(+100, +90)、(+100, −90) mm。P01、P03 机头 +135°，另两板 −45°。单板 188 × 166 × 12 mm，净缝 12、14 mm。总宽长 388 × 346 mm，相对原 300 mm 方板单边悬出 44、23 mm。仿真按固定刚体处理，未核实支撑与归中机构。

[Gazebo 闭环](../../flight/simulation/rmuc2027_gz_hover.py)按 PX4 M1 右前、M2 左后、M3 左前、M4 右后分配。175 g 横滚、俯仰 `RATE_K` 为惯量初值的 2.6 倍（0.5353、0.5230），`MC_ROLL_P` 和 `MC_PITCH_P` 均为 5.5，两轴 `RATE_I` 为 0.12。仿真补齐磁场和 GCS 心跳，悬停测试按起始航向对齐，航点任务读 PX4 本地姿态。先连续发送姿态目标再请求 Offboard 和普通解锁。电机转发在 Gazebo 接收线程进行。PX4 负责姿态环和落地判定，`COM_DISARM_LAND=1.5`。

- 实际运行的 `physics.sdf` 保留 Gazebo 旋翼、刚体、接触、IMU、磁力计和气压计，去掉原生相机、光流、测距、NavSat。外部仿真按 Gazebo 位姿合成左前单目、下视图像和斜距。导航端从 PX4 取 IMU 和姿态，使用 OpenVINS、地标、LK 与测距。网页航点任务从机位先验起飞，离板后用 Tag 复核。PX4 的 `EKF2_GPS_CTRL` 和 `EKF2_RNG_CTRL` 均为 0。
- 网页航点的[全场盲检索试验](../../flight/rmuc2027_station/README.md#全场盲检索)同时清空位置先验，单独启用。
- `--fault-mode vio` 暂停给 OpenVINS 送帧，保留前视地标检索。东线高速档在 VIO 超过 125 ms 未更新时预制动，250 ms 确认失效。当前高速制动工具沿来向回退。网页航点任务按航段切换并复核地图，见[共用导航入口](../../flight/rmuc2027_station/README.md#共用导航入口)。
- 返航目标固定 P01。下视只用 ID 100–107，按黑边角点做 PnP，可退到单码。主码右偏 5 mm。邻板 P02、P03、P04 分别用 110–117、120–127、130–137。每帧的 `visible_ids`、`tag_ids` 和 `tag` 依次记录解码结果、参与求解的 ID、导航是否采用。

在 WSL 主工程根复跑本机快照。需保留原批次、同级 PX4 SITL、Gazebo、OpenVINS runtime、场地资产和外部渲染库。`check` 校验依赖和入口。E 组用 `release` 和实例 8，F 组用 `high` 和实例 7。末尾不指定架次则串行跑全组，输出目录须为新建。

```bash
batch="$HOME/workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01"
bash "$batch/reproduce.sh" high check
bash "$batch/reproduce.sh" high "rerun-$(date +%Y%m%d-%H%M%S)" F1
```

复跑查看 `rerun-*/score/summary.csv` 和 `rerun-*/replay.html`。单独验证悬停用 `python3 -Bs companion/ros2_ws/flight/simulation/rmuc2027_gz_hover.py --sim-only --scene "$batch/final-scene" --instance 3 --out "$batch/hover-$(date +%Y%m%d-%H%M%S)"`（需提前加载含 pymavlink 的开发环境），目标 0.8 m，保持 5 s。计时、CAD 容差和调试中止见[验证记录](../../../../docs/history/STATUS_2026-12.md#2026-12-20-27uc-gazebo-四板东线)。

### 27UC 制动与并行重定位

以下为 SIH 口径。[仿真入口](../../flight/scripts/rmuc2027_braking.py)默认使用二代 175 g SIH，沿用 OpenVINS、图像及 IMU 时钟。限定本机进程，参数为 `--sim-only --guarded --retry`。本节的 `--speed` 控制故障注入所在航段。长线进场限 1.38 m/s，返航上限 1.32 m/s，经原入口及库前点。下降沿用 0.17 m/s 目标斜率，离库面 18–10 cm 逐步撤去倾角指令。

- `--fault-mode camera` 在 `--gap` 期间同时停前视和 VIO。重获图像后立刻提交地图搜索。若下视光流、斜距和估计速度通过检查，独立启动新一代 VIO。
- `--fault-mode vio` 只停 VIO。制动接管后可用前视图像搜索。制动期首解只确定复核角度，第二视角仍从下视光流、测距和 IMU 推算的位置出发。地图修正按采图时刻算残差，保留计算期间的运动。
- 继续使用结构和标线，竞争解检查后至少再转 0.44 rad。第二次全局搜索成功、连续 3 次严格局部匹配、当前代 VIO 连续 3 次视觉更新通过且仍新鲜，才允许返航。故障后 13 s 仍未通过则中止。接管阶段光流超过 420 ms 或定高超过 650 ms 未更新即中止。中止仅结束仿真实验。
- `events.json` 中的 `search_sent` 为首次提交，第三列为采图时间。`first_view` 为首次有效全局解返回。`vio_map` 为允许返航。`flight_time.csv` 以 ULog 机体高度穿零插值求离地和接地时刻，另列 PX4 落地和自动上锁。`score.csv` 的接地误差取停止前最后一个空中样本。验收要求 CAD 为 `CLEAR`。

旧单板 175 g SIH 复跑使用本机快照，`check` 只验证依赖和入口。运行名以 `rerun-` 开头，目录须不存在。轨迹在本批次同名目录，参数和脚点在 `audit/` 下。

```bash
batch="$HOME/workspace/Boom_Birds-local/bb_data/aircraft-175g-20261220-01"
bash "$batch/reproduce.sh" check
bash "$batch/reproduce.sh" "rerun-$(date +%Y%m%d-%H%M%S)"
```

下列命令复跑旧 340 g 批次。脚本核对 `delivery.sha256` 并逐个占用实例。输出目录须不存在。

```bash
data="$HOME/workspace/Boom_Birds-local/bb_data"
batch="$data/rmuc2027-braking-20261220-01"
cd "$data/aircraft-175g-20261220-01/legacy"
bash "$batch/rerun.sh" "$data/rmuc2027-braking-$(date +%Y%m%d)-02" final
bash "$batch/rerun.sh" "$data/rmuc2027-braking-$(date +%Y%m%d)-03" moving
```

`final` 是断图回平组，`moving` 是仅停 VIO 且延后修正组。复跑使用当次快照。对照组 `main` 为初版断图，`stop` 与 `vio` 对照首次提交时机，`final_vio` 为回平后直接写入首解。并发、调度和图像采样会改变时序，逐次结果见[验证记录](../../../../docs/history/STATUS_2026-12.md#2026-12-20-27uc-制动与并行重定位)。

### Task 1 原地起降和下视跟踪

默认加载[动态场地](#27uc-动态场地)和原停机板。准备脚本保留停机板附近原网格，前哨站竖灯条沿各自朝向外移 12 mm。可加 `--terrain "$PAD_COLLISION_STL"` 做局部场景对照。准备脚本启动 Gazebo 前台、隔离的 PX4 SITL instance 1 和 ROS 桥接。Gazebo 主窗口内的下视面板显示 AprilTag 检测和 LK 跟踪。运行目录的 `flight-instruments.png` 每 5 墙钟秒更新。先安装项目 ROS 接口、PyYAML、OpenCV、Gazebo 绑定和 pymavlink，再启动两个终端。

```bash
source /opt/ros/jazzy/setup.bash
export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH}"
python3 companion/ros2_ws/tools/prepare_task1_gazebo.py \
  --assets "$ASSET_DIR" --px4 "$PX4_SRC" --out "$RUN_DIR"
```

```bash
source /opt/ros/jazzy/setup.bash
source "$ROS_INSTALL/local_setup.bash"
BB_TIMING_PROFILE=trial python3 companion/ros2_ws/tools/run_task1_gazebo.py \
  "$RUN_DIR" --px4 "$PX4_SRC/build/px4_sitl_default/bin/px4" --continuous-descent
```

验证入口只接已经核验的本机 Gazebo 进程。IMU 姿态起步，待 ToF 和光流融合后切到速度闭环，居中后交给现有 Tag 降落任务。任务日志写入 `task1-integrated.jsonl`。成功条件包括 PX4 接地确认和解除武装。验证结果见[完整 27UC 场地复测](../../../../docs/history/STATUS_2026-11.md#2026-11-21-task-1-回到完整-27uc-场地)。

IMU 按 Gazebo 物理步采样。光流融合并进入速度闭环后，在爬升中使用完整 Tag 对准板中心，按 ToF 高度闭环悬停。任务启动前在 POSCTL 确认居中。

Task 1 可加 `--continuous-descent`，在慢降时累计对准证据，离板高度到 0.16 m 后交给 PX4。该档设置 `MPC_LAND_CRWL=0.20` m/s。Gazebo Task 1 不设任务总时间或阶段截止，保留姿态、传感器、遥测和飞行模式保护。Tag 降落轨迹和近地对准确认使用 Gazebo 仿真时钟。完整场地验证使用 PX4 基线 `ff5b948436` 与 [#28283 回移植记录](../../../../docs/history/STATUS_2026-11.md#2026-11-21-task-1-ekf2-测距高度计时补丁)。另加 `--test-tag-decode-loss-below 0.23` 可在 ToF 低于 0.23 m 时停止 Tag 解码，保留原始图像和特征跟踪。每组对照用新的仿真实例和输出目录。

### Task 2 原地起降、前飞和返航

准备及任务脚本均加 `--task 2`。使用原停机板和原地图，前向航段不放置额外板。仿真任务档生成 `task2-gazebo.yaml`，目标为离起飞板 0.40 m、沿机头前飞 1 m、转向 180°、返航至原 Tag 降落。仿真直飞限速 0.24 m/s，偏航限速 0.55 rad/s。总时限及阶段截止关闭。加 `--continuous-descent` 使用 0.16 m 交接和 0.20 m/s 近地慢降。

Task 2 准备端需要加载含 `ov_msckf` 的 ROS 安装前缀。使用独立 PX4 SITL 源码副本，在 Task 1 的 #28283 回移植基础上应用 [测距地形模式补丁](../../../../px4/patches/ekf2-range-terrain-only.patch)，重建 `px4_sitl_default`。准备脚本用本机共享内存传输 15 Hz 双目原图，OpenVINS 使用原图和 Gazebo IMU，重力和 IMU 噪声按生成的 SDF 配置。双目极线检查开启，三角化距离上限 7 m。

OpenVINS 在地面完成静态初始化。起飞沿用 IMU、板面 ToF 和光流。悬停后先确认 PX4 融合 OpenVINS 的 Z 和机体三轴速度，再切到 `EKF2_RNG_CTRL=3`。板外 ToF 只更新地形估计。直线航段保留光流辅助，转向时停用光流融合。直飞和转向允许 ToF 短时丢测，下视图像心跳仍须有效。Tag 下降重新要求有效 ToF。回到原 Tag 上方后，需确认测距与 Tag 高度一致才重新允许条件式测距高度融合。航段高度以起飞板为基准，Gazebo 真值用于回看误差。任务和控制定时器按单调时钟运行，轨迹和传感器时间戳沿用 Gazebo 时钟。

返航进入 `RETURN_LANDING` 后持续检测原 Tag。连续四个新鲜、通过身份和几何检查的观测可提前结束返航位置指令，进入 `TAG_ACQUIRE`。此时保持高度，用视觉横移回中。水平回中可用尚未与 ToF 一致的 Tag 位姿，`TAG_DESCEND` 仍要求有效的测距和对准。任务日志用 `tag_approach_takeover` 标记提前接管。

Gazebo 主窗口同时显示三维场地、左相机、右相机及下视跟踪。左右显示灰度图和 LK 特征。任务事件写到 `task2-integrated.jsonl`，PX4 高度源状态及真值在 ULog。见[板边对照](../../../../docs/history/STATUS_2026-11.md#2026-11-21-27uc-task-2-原地形验证)和[高度源切换试飞记录](../../../../docs/history/STATUS_2026-11.md#2026-11-22-27uc-task-2-高度源切换)。

### Task 3 27UC 环线

准备端及任务端均用 `--task 3`，沿用 Task 2 的本机 PX4 SITL、OpenVINS 和停机板。起飞目标为相对初始位置 0.30 m。航线由启动时冻结的航向和位置生成，按 `tools/arena_lap_gazebo.py` 中的 27UC 航点绕一圈后，从北侧进入红方基地上方，逆时针掉头，再沿北侧返回原 Tag。总计划航程约 89.0 m。直线巡航目标 5.0 m/s，速度指令上限 5.9 m/s，航段加速度上限 2.0 m/s²。规划偏航上限随巡航目标等比提高至 3.82 rad/s，PX4 SITL 偏航限速为 219°/s。短航段按停车距离限制峰值速度。直线参考领先飞控位置超过 0.4 m 时放慢航段时钟，0.65 m 时暂停推进。PX4 SITL 巡航倾角目标限制为 18°。航线用原碰撞地图检查，地面显示见 [27UC 地胶](#27uc-地胶)。

PX4 在起飞悬停后先融合 VIO 高度和速度，再在 POSCTL 中接入 VIO 水平位置，确认融合后开始绕场。板外 ToF 只更新地形，末段复用原 Tag 的提前接管。到估计库位 1.2 仿真秒后仍无 Tag 时，保持水平位置并升至最多相对初始位置 0.52 m，扩大下视范围。Tag 水平修正范围为 0.75 m。记下最近通过校验的 Tag 位置和看见它时的飞机位置。回库搜索可用最近 15 仿真秒的 Tag 位置。重置后弃用旧位置，下降仍需新鲜的 Tag 和测距。实际任务状态以 `task3-integrated.jsonl` 为准。

悬停、直飞、转向和返航向导阶段丢失前视视觉时，暂停航段并保持高度，用 PX4 EKF 的惯性预测刹停。制动仍检查 20° 倾角上限，速度降到 0.18 m/s 以下且倾角不超过 12° 时才推进偏航扫描。转向沿原方向扫描，直飞朝下一转向方向扫描。静止恢复最多 2.60 仿真秒，移动中丢失时最多 3.50 仿真秒。恢复还受 85° 偏航、0.12 m 高度变化和水平偏移限制。水平偏移限值为 0.20 m，移动中按初速度增加制动距离。PX4 恢复视觉时允许一次不超过 0.40 m 的水平估计修正，按修正量平移保持点。窗口内已恢复融合时，最多另等 0.35 仿真秒确认。至少两次新视觉更新且 PX4 融合连续稳定 0.16 s 后，从当前位置重算该航段。直飞恢复后保留找到特征时的航向。Tag 引导下降沿用下视和 ToF。该策略用于本机 Task 3 Gazebo。

Task 3 主视角默认从机身斜后上方跟随本轮生成的机体。主窗口的组合面板还显示俯视轨迹、最近 30 仿真秒的 XYZ 对比及三维误差。真值由 Gazebo PosePublisher 直接提供，按仿真时间和 OpenVINS 原始状态配对。只在首个新鲜视觉样本做平移和偏航对齐。

任务端可加 `--test-base-turn`，跳过绕场，直接到红方基地复现向场外的掉头。默认完整航线从朝场内的一侧掉头。

`vio-trajectory.jsonl` 记录 OpenVINS 原始三轴位置。绘图读取运行目录中的 Task 3 事件、计划航点和 ULog `vehicle_local_position_groundtruth`，按仿真时间配对。用初次视觉就绪时的平移和偏航对齐，后续无尺度校正或时间拟合。输出 PNG、CSV 和 JSON。运行环境需有 Matplotlib、NumPy 和 pyulog。

```bash
python3 companion/ros2_ws/tools/plot_gazebo_vio_trajectory.py "$RUN_DIR" --out "$RUN_DIR/vio-comparison.png"
```

### 原地悬停

准备端和运行端均指定 `--task hover`。场景标识为 `hover`，默认日志为 `hover-integrated.jsonl`，只复用任务 1 的起飞、原地保持 1 s、降落流程。运行前检查任务配置，只允许保持和降落两步。不加载前视检测器。旧任务号 4 和旧场景不能复用。验证范围见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)。

### Task 4 27UC 基地前装甲板撞击

> 历史记录（2026-12-14 停用）。本节中的入口、配置和命令已移除，仅供查阅。

沿用完整 RMUC2027 和原停机板。出生位置为世界系 `(1.0324, 1.0324, 1.8449) m`，偏航 +135°。起飞抬升 0.30 m 后在板上方原地转向约 −140.6°，直飞约 8.60 m，目标为 +X 侧基地朝场内的中央装甲板。板中心参考来自原网格保留区域，约 `(11.585, 0, 1.070) m`。航线为起飞悬停点到板心的三维直线，撞击速度 3 m/s、命中半径 0.15 m。静态预检对原网格检查转向区与整段下降直线的净空，并核对起点仍能看到板面。

准备端和任务端都用 `--task 4`，使用 Task 3 的 PX4 SITL 补丁、OpenVINS、原停机板和仿真 IMU 起步。任务先等 PX4 确认 VIO 高度、速度和水平位置融合。前视双目各输出原生 RGB 320×240。场景、OpenVINS 和深度使用同一套 320×240 标定，视场角和基线沿用原配置。OpenVINS 和深度匹配在内部使用灰度，校正后的彩色左图直接供 YOLO26n，GUI 保留彩色预览。YOLO26n 识别结果与原相机位姿配对。多个框同时出现时，仅接收与配置装甲板位置唯一匹配的观测。首帧有效观测即切入视觉引导并继续保持撞击速度，目标丢失后按最后方向继续；命中后记录 ram_impact、转 COMPLETE 并停止下发 setpoint，不请求 Land。此 Task 4 Gazebo SITL 入口关闭前向深度走廊门控，双目深度仍用于目标测距。实机入口保留原有门控。

不启动仿真时只执行配置生成，产出 `world.sdf`、`task4-gazebo.yaml`、`base-standoff-route.json`、`stereo_sim.npz` 和桥接配置。使用独立输出目录。

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 companion/ros2_ws/tools/prepare_task1_gazebo.py \
  --task 4 --generate-only --assets "$ASSET_DIR" --px4 "$PX4_SRC" --out "$CONFIG_DIR"
```

#### 在已配置 Task 3 的电脑上拉取 Task 4

在 Ubuntu 24.04 WSL 的 Boom_Birds 仓库根目录执行：

```bash
git pull --ff-only origin main
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
bash companion/ros2_ws/tools/setup_python_env.sh --install
export TASK_PYTHON="$PWD/companion/ros2_ws/.venv/bin/python"
task4Build="$HOME/workspace/Boom_Birds-local/bb_build/task4"
export ROS_INSTALL="$task4Build/install"
BUILD_BASE="$task4Build/build" INSTALL_BASE="$ROS_INSTALL" LOG_BASE="$task4Build/log" \
  bash companion/ros2_ws/tools/build_all.sh --packages-up-to boom_birds_bringup boom_birds_sim ov_msckf
```

复用上次 Task 3 的机体资产（目录内包含 `collision-geometry.json` 和 `models/`）以及打好 #28283 回移植和测距地形补丁的 PX4 SITL 源码与构建。如果 PX4 尚未构建，按上面的 Task 2/3 说明准备，确认 `$PX4_SRC/build/px4_sitl_default/bin/px4` 存在。仿真地图随仓库提供。装甲板模型使用该电脑训练完成后归档的 `runs/yolo26n_320_500e/weights/best.pt`，SHA-256 为 `209859c594ce37675cc146dbd06c5a9bae349077a7ac09eb67fa5e171c7fbfa7`。

为检测进程准备与 ROS Jazzy 同为 Python 3.12 的独立 CPU 环境。已有能导入 Ultralytics 和 `cv_bridge` 的 3.12 环境时，直接设置 `DETECTOR_PYTHON`。

```bash
detectorEnv="$HOME/workspace/Boom_Birds-local/bb_build/task4/detector-venv"
python3 -m venv --system-site-packages "$detectorEnv"
export DETECTOR_PYTHON="$detectorEnv/bin/python"
PYTHONNOUSERSITE=1 "$DETECTOR_PYTHON" -m pip install \
  'torch==2.7.0' 'torchvision==0.22.0' --index-url https://download.pytorch.org/whl/cpu
PYTHONNOUSERSITE=1 "$DETECTOR_PYTHON" -m pip install \
  'ultralytics==8.4.211' 'numpy==1.26.4' 'opencv-python<4.12'
```

运行命令中的变量在两个 WSL 终端设置为相同值。旧机已传过 Task 3 资产时，`ASSET_DIR` 可用 `$HOME/workspace/boom-birds-task3-deps/assets`。按本机路径设置 `PX4_SRC` 和 `ARMOR_WEIGHTS`，并启用 Gazebo 配置发现路径 `export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH:-}"`。

以后运行时使用新的 `RUN_DIR`。两端加载含更新后的 `boom_birds_bringup`、`boom_birds_sensing` 和 `ov_msckf` 的 ROS 安装环境。`TASK_PYTHON` 使用能导入 pymavlink 和 Gazebo 绑定的项目 Python 环境。检测端的 `DETECTOR_PYTHON` 需能导入 ROS Jazzy 的 Python 模块、OpenCV 和 Ultralytics，`ARMOR_WEIGHTS` 指向归档的 YOLO26n `best.pt`。

```bash
source "$ROS_INSTALL/setup.bash"
PYTHONNOUSERSITE=1 "$TASK_PYTHON" companion/ros2_ws/tools/prepare_task1_gazebo.py \
  --task 4 --assets "$ASSET_DIR" --px4 "$PX4_SRC" --out "$RUN_DIR" \
  --armor-weights "$ARMOR_WEIGHTS" --detector-python "$DETECTOR_PYTHON"
```

```bash
source "$ROS_INSTALL/setup.bash"
PYTHONNOUSERSITE=1 BB_TIMING_PROFILE=trial "$TASK_PYTHON" companion/ros2_ws/tools/run_task1_gazebo.py \
  "$RUN_DIR" --task 4 --px4 "$PX4_SRC/build/px4_sitl_default/bin/px4"
```

任务事件写入 `task4-integrated.jsonl`。关闭走廊门控时记录 `ram_corridor_gate_disabled`。异常中止会向同一 SITL 实例请求 PX4 Land，并在最多 150 秒墙钟内读取接地和解锁状态。以 `abort_landed_disarmed` 确认中止降落完成。出现 `abort_landing_unconfirmed` 或缺少终态记录时，该次中止降落未验证。按 `ram_impact`、`ram_impact` 和 `complete` 分别读取悬停确认、Land 请求、接地与解除武装。检测器和深度进程各有启动日志。

## 阶段 1：双目、IMU、时钟

~~~bash
bash companion/ros2_ws/tools/run_gazebo.sh capture \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-capture --pause-test
~~~

生成有纹理的室内场景、独立模拟标定与 ros_gz_bridge 配置；默认录制 45 s 仿真时间；`--duration` 只改变录制时长，清单保存实际请求值，不改变 5～40 s 的激励窗口。默认 range_3m，可用 --scene range_5m 切换远场。运动默认 nominal；--motion-profile gentle 选择弱激励。三维刚体由物理力/力矩驱动，重力关闭；IMU 比力仍包含重力项。运动时段为 5～40 s，末尾静止。此平台不包含本项目机体/动力模型。

- 双目：每目 640×480，20 Hz，基线 0.0676718 m。
- IMU：Gazebo 物理传感器，200 Hz、FLU；本阶段不经过飞控 MAVROS IMU 上行。
- 渲染数据用 reliable QoS；左右图仅按原始相同时间戳配对，不近似配对或重写时间戳。
- CameraInfo 对照 Gazebo 原生内参检查；左右投影矩阵保留基线。
- 图像、IMU、真值和 /clock 同为仿真时间。capture.json 给出采样频率、最大间隔、配对丢弃、墙钟时长和实际时间比。
- 为避免渲染丢帧，场景目标实时因子为 0.2；45 s 数据约需 225 s 墙钟时间，另有启动开销。这里的 Hz 按仿真时间计算。
- --reset-test 在约 2 s 重置世界；只有采集因时钟回跳拒绝继续才判测试通过。reset.json 是故障测试结果，capture.json 应为拒绝状态。
- --pause-test 在约 2 s 仿真时间暂停世界，核验时钟停止，再恢复；结果写入 pause.json。
- manifest.json、stereo.npz、OpenVINS YAML、sensor_world.sdf、bridge.yaml 与 inputs/ 一起保存。基准传感器未加噪声，滤波器噪声参数仅用于算法配置。
- ROS 域通过本机锁分配，Gazebo 使用独立 partition，避免不同录制相互串入。

### 外部 RMUC2027 场地

```bash
export GZ_SIM_RESOURCE_PATH=/home/waterc/workspace/Boom_Birds/companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models
export LIBGL_ALWAYS_SOFTWARE=1
bash companion/ros2_ws/tools/run_gazebo.sh capture \
  --headless-rendering \
  --arena-model /home/waterc/workspace/Boom_Birds/companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models/rmuc2027_terrain \
  --rig-pose -11 -4.5 1.5 0 0 0 --duration 45 --wall-timeout 1200 \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gab-map-validation-20261029/capture-NEW
```

`--arena-model` 指向包含 `model.sdf` 的模型目录，替换合成房间、地板和障碍；不叠加无限地平面。场地运行网格保存在 `assets/rmuc2027/models/`，Windows 原件保留；也允许显式选择其他模型目录。清单记录模型目录内全部文件的 SHA256。依赖模型通过 `GZ_SIM_RESOURCE_PATH` 解析。
`--rig-pose` 为世界系 `x y z roll pitch yaw`（m、rad）；省略时为 `0 0 1.5 0 0 0`。地图保留原世界坐标，z 不是离地高度；上例是感知取样位置，不是起飞点或航线。`--headless-rendering` 使用 EGL 渲染；上述软件渲染环境变量仅作用于当前 shell。三个参数仅用于 capture，原 range_3m/range_5m 默认不变。

脚本加载当前 sim/control/sensing/depth Python 源码，运动插件仍来自 Gazebo 安装前缀。`--wall-timeout` 控制采集墙钟上限（默认 300 s），复杂场地应显式设置；不改变仿真时长或采样门限。外部场地使用相同传感器、原始时间戳配对和采集门限；后续 replay/evaluate 命令不变。此入口仍为无重力的力驱动传感器台，不包含无人机动力学、EGO 或 PX4 控制闭环。

## 阶段 2：图像 VIO 与双目深度

~~~bash
bash companion/ros2_ws/tools/run_gazebo.sh replay \
  --input /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-capture \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-replay

bash companion/ros2_ws/tools/run_gazebo.sh evaluate \
  --input /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-capture \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-replay
~~~

该 Gazebo 回放入口仍使用单目 VIO 对照配置，不代表当前实机双目开发主线；实机配置见[bringup](../boom_birds_bringup/README.md#双目-vio-与启动配置)。

回放只发布左右图、CameraInfo、IMU 和回放时钟；真值只在离线评估读取。OpenVINS 使用左目、KLT 图像前端、100 跟踪点/6 克隆/0 长期地标，从传感器数据初始化；双目继续走默认 SGBM，输出 320×240 米制 32FC1/NaN。未注入真值初始状态或预生成特征。

模拟无噪声配置启用起始 ZUPT，zupt_max_disparity=0.001 px；fi_max_baseline=200、fi_max_cond_number=100000 适配 6 克隆短窗口。只修改模拟配置，不覆盖生产 OpenVINS 参数。跟踪上限 21 Hz 避免 20 Hz 输入在浮点边界被额外抽帧。OpenVINS 使用可选 `graceful_shutdown=true` 回放模式：同步处理回调，释放发布对象后关闭 ROS context；当前 ROS 2 订阅入口默认也为 graceful_shutdown=true；显式关闭后的异步退出未验收。参数说明见 [OpenVINS 回放入口](../open_vins/ReadMe.md#项目-ros-2-回放退出模式)。

输出：outputs/、replay.json、processes.json、evaluation.json、trajectory.csv、state-estimate.txt、state-std.txt、图像样例。默认 DEBUG 日志记录视觉更新数；INFO 日志不能证明实际视觉更新。质量门限在 gazebo_replay.GATES 定义并保存为 gates.json；评估失败返回非零退出码。

- VIO：先按时间插值真值，再用首条姿态/位置对齐航向和平移；不拟合尺度或时间偏移。统计位置 RMSE、终点误差、姿态 P95、状态输出覆盖率。首 pose 时间是初始化完成的上界，不等于内部初始化时刻。
- 深度：只比较与模拟深度时间戳完全一致的输出；固定中心 ROI [40:200,60:280]，报告误差和有效率。模拟深度 10 Hz、双目 20 Hz，未匹配帧另计，不插值真值图。
- IMU：用三维真值位姿差分核验比力与角速度，避免仅修改运动速度导致模拟加速度错误。

### 距离与运动对照

四组分别录制 range_3m/range_5m × nominal/gentle。固定 seed=12、标定、20/200 Hz、45 s；两档场景也改变了障碍布局，属于近/远场场景对照，不是只平移同一面墙。

旧 bag 保留原配置。回放旧 bag 时用 --zupt-mode noiseless --feature-profile low-parallax 选择修正后的模拟配置；source 可复现原配置。imu、disparity-strict 是诊断对照。noiseless 的 0.001 px 阈值只针对无噪声传感器，不直接用于真实数据。

~~~bash
bash companion/ros2_ws/tools/run_gazebo.sh replay \
  --input /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-capture \
  --out /home/waterc/workspace/Boom_Birds-local/bb_build/gazebo/new-fullres-replay \
  --zupt-mode noiseless --feature-profile low-parallax --depth-profile fullres
~~~

默认 --depth-profile budget：320×240 匹配、5×5 窗口、发布 320×240。
fullres：640×480 匹配、3×3 窗口、64 视差，按最近邻缩回 320×240；CameraInfo 同步缩放。输出单位和 NaN 不变，未部署 Pi。64 视差在 fullres 下理论最近深度约 0.451 m，此测试不验证 0.2 m 近距覆盖。

evaluate 使用回放启动时保存的 gates.json（缺失时直接失败，不回落到当前代码常量）；位置、深度阈值保持原值。新增 require_visual_updates：日志必须出现实际 MSCKF 特征更新，避免纯 IMU 积分的位置误差偶然很小而被判为 VIO PASS。诊断同时输出 5 s 误差窗口、状态最大间隔、最终偏置和按真实距离分档的深度误差。

~~~bash
bash companion/ros2_ws/tools/run_gazebo.sh matrix \
  --run /path/near-nominal /path/near-nominal-replay \
  --run /path/near-gentle /path/near-gentle-replay \
  --run /path/far-nominal /path/far-nominal-replay \
  --run /path/far-gentle /path/far-gentle-replay \
  --out /path/new-matrix.json
~~~

matrix 重新评估四组，核对输入标定、配置散列、统一门限和参数档位、真值未发布、三个子进程退出码。可以重复 --run 增加同一组的重复回放；同一 bag 重放不算独立场景或随机种子。

已有结果及失败记录见项目 [STATUS](../../../../docs/STATUS.md)。基础场景通过不包含跨场景 VIO、远场深度质量、EGO/Companion 飞行闭环、真实传感器同步、Pi 共载或飞行验收。


## SIH 完整任务与故障矩阵


```bash
# 单次完整任务（TEST-ONLY，只连本机 SIH）
bash companion/ros2_ws/tools/run_sih_mission.sh \
  --scenario <名字> --scene local --goal 5.0 1.0 2.5 \
  [--fault 规划取消|深度断流|里程计断流|setpoint中断|模式确认失败] \
  [--obl-action land|rtl] [--timeout 240]

# 故障/反向矩阵（新批次名，拒绝覆盖既有证据）
bash companion/ros2_ws/tools/run_sih_matrix.sh recheck-faults companion/ros2_ws/tools/sih_cases/faults.spec
```

每次运行都会：显式下发并**回读** PX4 参数基线（`COM_OF_LOSS_T` 固定为本地版本缺省，不放大）、
生成合成标定、启动本机 PX4 SIH 与整条链、记录 `mission/control/execution` 周期快照与故障/状态变化、逐条控制命令及
PX4 独立回读、结束时核对 **Disarmed**，并把逐场景证据留在独立目录（失败证据不被覆盖）。
汇总行由 `tools/sih_matrix_row.py` 生成，包含状态序列、最近距目标、setpoint 计数与最终 armed/landed。
仓库保存 [正常/进程会话用例](../../tools/sih_cases/session.spec)、[故障/反向用例](../../tools/sih_cases/faults.spec)、[密集森林反向用例](../../tools/sih_cases/forest.spec)、[30 m 参考森林 seed 1–5](../../tools/sih_cases/forest-reachable.spec)。
spec 的可选字段为 fault_at、forest_seed、inject_alt_below、when_ready、stable_s、transient_relaunch_s、inject_mode_detail、planner_suspend_s、forest_profile；顺序见脚本 read 参数。

森林可达性检查依赖系统包 `python3-scipy`（`sudo apt-get install python3-scipy`）；CI 与 sim package.xml 已声明。
森林任务显式选择 `--forest-profile reference_30m|dense`。默认参考布局为 20 根柱、20 个环、X 宽 40 m、X 中心 0；dense 保留旧矩阵的 250/250、26 m、15 m 参数。布局定义在 sim/config/forest_scenes.yaml，不改变控制阈值。例：

```bash
bash companion/ros2_ws/tools/run_sih_mission.sh --scenario forest-reference-seed3 \
  --scene forest_30m --forest-profile reference_30m --forest-seed 3 --goal 15 0 1 --timeout 300
bash companion/ros2_ws/tools/run_sih_matrix.sh forest-reference companion/ros2_ws/tools/sih_cases/forest-reachable.spec
```

森林入口在 Mission.START 前保存规划器实际参数与完整场景点云，并按地图分辨率、立方膨胀、边界和虚拟顶棚检查连通性。报告 scene_reachability.json 区分 6/26 邻接；仅 6 邻接连通、起终点未占据时允许开始，拒绝时退出 5 并核对 PX4 Disarmed。参数/点云错误同样阻止任务。参考检查不向 EGO 注入地图或路线，不证明传感器可见性、机体外廓、轨迹动力学或闭环任务通过；最终仍检查目标到达、Offboard/failsafe 与降落。


## SIH 启动边界与参数来源

| 阶段 | 检查与动作 | 未满足时 |
| --- | --- | --- |
| 起飞参数 | 脚本经 `boom_birds_sim.sih_params` 从 `RuntimeConfig` 下发 PX4 参数 | 参数二进制缺失或任一条失败即非零退出 |
| 起飞/锁点 | 编排器（`lifecycle_node`）判定高度与稳定窗口（`stable_*`），请求解锁/起飞 | 未达条件不进入后续；不证明稳定悬停 |
| 起点设定点 | 编排器按 `hold_lock_min_altitude_agl_m` 与稳定窗口锁定位置 | 未锁定前不发悬停点 |
| 切 OFFBOARD | 编排器经 PX4 接口服务请求并回读确认 | 未确认按 `mode_timeout_s` 闭锁 |
| 激活 EGO 目标 | EGO 可提前启动；编排器确认 Offboard 后才发 PlannerRequest | 缺匹配 CameraInfo、地图或 Offboard 确认时不规划 |
| 轨迹接管 | 编排器检查首条轨迹指令的距离与速度连续性（`handoff_max_distance_m` / `handoff_max_speed_m_s`） | 保持起点设定点，等待可接管指令 |
| 控制失效 | `px4_failsafe` 与坐标对齐闸门决定是否停发 | PX4 后续动作仍须单独验收 |

shell 不承担高度/模式判定：`run_px4_sitl_takeoff_visible.sh` 只下发经校验的 PX4 参数并显示
回读值，`run_px4_sitl_offboard_visible.sh` 只等编排器状态，两个脚本都不再用 `px4-commander`
切模式、也不用 NED z 判高度；接管距离判定由编排器与共享判定函数完成，避免两处各判一套。
解锁/起飞/切 OFFBOARD 的统一入口是 `px4_sih_mission.launch.py` + `/boom_birds/mission`
（`python3 -m boom_birds_nav.lifecycle_cli start --goal X Y Z`）。

`px4_sitl_motion.launch.py` 的 `output_scale` 默认 0.75；深度与内置 EGO 由同一标定和
实际输出尺寸生成内参。分段 `*_goal_visible.sh` 从 `/boom_birds/depth/camera_info` 获取
P 矩阵，不接受 `fx/fy/cx/cy` 覆盖；10 s 内没有新鲜有效消息则拒绝启动。
这是启动时快照，运行中换标定或改变尺寸必须重启规划链，不支持动态重配置。
独立调用 EGO 子模块原始 launch 时仍由调用方保证内参一致。

运行脚本按自身位置定位主工程；`INSTALL_BASE` 覆盖 ROS 安装根，`PX4_SOURCE` / `PX4_BUILD`
覆盖本机 SIH 源码/构建位置。坐标原点由 `runtime_config.SCENES` 提供，launch 使用
`scene:=local|forest_30m`，只适用于当前零航向偏移的 SIH 配置；
修改场景原点须同时核对真值源、控制对齐和脚本配置。

验收命令见 [工作空间入口](../../README.md#架构修整后的脱机回归入口)。



三类高度参数不互换：takeoff_altitude_agl_m 是 PX4 起飞参数，hold_lock_min_altitude_agl_m 是锁点下限，image_publish_min_altitude_agl_m 是合成输入发布下限。位置路线 recovery_enabled 仅 SIH 显式启用，不等同于姿态控制器的 recovery_mode。

分段可视化脚本与旧接口验证记录见[历史导航说明](../../../../docs/history/NAV_GUIDE_2026-09.md)。当前任务优先使用本节统一入口。

## 运行与开发边界

本包及 `config/attitude_sih.yaml`、`config/platform_landing*_test.yaml` 仅用于开发验证，不由 `build_runtime.sh` 构建。SIH 起飞参数生成器位于 `boom_birds_sim.sih_params`；参数值仍从 `boom_birds_control.runtime_config` 读取。SIH 进程身份、安全门控和反馈适配仍由控制接口执行，不随测试工具移除。

## 速度坐标契约

SITL 真值源的 body/IMU 反馈按消息姿态将世界系线速度旋转到 child_frame_id 的机体系；EGO 话题保留世界系线速度，使用独立消息。合成 VIO 源也把位置导数转入 IMU 局部系再写 twist。控制入口再将 body 线速度转回世界系，不依赖仿真航向为零。此约定与 pose_adapter 的 body/EGO 两路输出一致。

## 特征及测距失效的 EKF 参考（本机 SIH）

在仓库根目录加载 `companion/ros2_ws/tools/platform_env.sh` 和隔离 DDS 环境后执行：

```bash
python3 companion/ros2_ws/tools/run_tag_flight_sih.py \
  --task tag_takeoff_land --scenario tag_border_loss --no-handover \
  --observe-ekf-reference --sih-ekf-fallback --sih-range-loss \
  --allow-simulated-arming --compute-load idle --out /tmp/tag-ekf-sih-NEW
```

输出目录必须不存在。脚本验证本机 PX4 SIH 进程，注入特征失效和测距失效，将 EKF XYZ 参考送入旧任务与姿态控制器；只在测试进程内接线。该场景使用模拟 GNSS，不模拟光流失效后的真实 EKF 误差，精度阈值 0.4 m 仅供测试。未验证真实硬件或正式控制入口。
