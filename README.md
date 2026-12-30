# Boom Birds

RoboMaster 2027 微型智能无人机预研。导航选型已确定；定位、避障与返库的集成和飞行尚未验收。

进度见 [STATUS](docs/STATUS.md)，操作见各模块 README，协作规则见 [AGENTS.md](AGENTS.md)。

## C++ 重构栈（2026-12-30，迁移中）

上位机 C++20 工程见 [onboard/](onboard/README.md)。实现放 `src/`，头文件放 `inc/`。新栈使用 TMF8829 前向深度和速度控制。旧 Python/ROS 入口与正式部署保持原状。当前实现、默认入口与验收分别见[状态表](docs/STATUS.md#实现默认入口部署与验收)。

- 功能迁移矩阵（功能/旧实现/新实现/入口/测试/状态）：[docs/FUNCTIONAL_MIGRATION_MATRIX.md](docs/FUNCTIONAL_MIGRATION_MATRIX.md)
- 交付说明（基线/迁移状态/验证证据/已知问题/Codex 入口）：[docs/REFACTOR_DELIVERY.md](docs/REFACTOR_DELIVERY.md)
- 验证记录：[onboard/docs/VERIFICATION.md](onboard/docs/VERIFICATION.md) · 迁移映射：[onboard/docs/MIGRATION.md](onboard/docs/MIGRATION.md) · 架构：[onboard/docs/ARCHITECTURE.md](onboard/docs/ARCHITECTURE.md)
- 历史独立审查（round1–8，按用户纠偏已停止继续轮次审查；保留发现与复现）：批次目录 `/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/review/`（含 `round3-architecture-review.md`、`round4-architecture-review.md`、`round5-architecture-review.md`、`round6-architecture-review.md`、`round7-architecture-review.md`、`round8-architecture-review.md`）；F-04 真实 ROS 软件链路（MAVROS `local_position/velocity_local` → NED 环回、`real_hardware` 缺失估计短时保持/连续缺失≥3 s 闭锁）见 [交付说明](docs/REFACTOR_DELIVERY.md#3-实际架构与实现)，目标级真值隔离（`bb_core_sim` / vision OFF 独立验证）与 TSan 全量见 [交付说明](docs/REFACTOR_DELIVERY.md#5-验证结果摘要完整命令环境证据见-onboarddocsverificationmd)；路线决策见 [D-108](docs/DECISIONS.md#d-108上位机-c20-重构与速度控制主线批次-refactor-20261229-01)。
- 旧架构、旧入口、旧需求/验收状态保留在下方与 docs/ 中，D-108 不改变历史实机验收结论。

## 文档入口

| 需要查什么 | 文档 |
| --- | --- |
| 当前完成项、阻塞、标定选择与下一步 | [STATUS](docs/STATUS.md) |
| C++ 重构交付、验证与迁移（2026-12-30） | [交付说明](docs/REFACTOR_DELIVERY.md) · [验证](onboard/docs/VERIFICATION.md) · [迁移映射](onboard/docs/MIGRATION.md) · [决策 D-108](docs/DECISIONS.md#d-108上位机-c20-重构与速度控制主线批次-refactor-20261229-01) |
| 27UC、空地、机载航点与任务包 | [flight 模块入口](companion/ros2_ws/flight/README.md) · [上位机](companion/ros2_ws/flight/rmuc2027_station/README.md) |
| 环境、构建、部署、子模块 | [ROS 工作空间](companion/ros2_ws/README.md) |
| 双目运行库、相机标定、预览与性能回放 | [运行库](companion/ros2_ws/src/stereo_depth/README.md) / [标定](companion/ros2_ws/tools/camera_calibration/README.md) / [预览](companion/ros2_ws/tools/depth_preview/README.md) / [回放](companion/ros2_ws/tools/depth_benchmark/README.md) |
| 采集、IMU / 相机—IMU标定与噪声 | [感知包](companion/ros2_ws/src/boom_birds_sensing/README.md) / [标定工具](companion/ros2_ws/tools/vio_calibration/README.md) |
| 实机姿态控制、算力配置与验证顺序 | [bringup](companion/ros2_ws/src/boom_birds_bringup/README.md) |
| SIH 集成、兼容入口、接口与参数 | [导航索引](companion/ros2_ws/src/boom_birds_nav/README.md) |
| 平台降落 / Gazebo | [控制包](companion/ros2_ws/src/boom_birds_control/README.md) / [仿真包](companion/ros2_ws/src/boom_birds_sim/README.md) |
| 规则、需求、硬件与决策 | [规则基线](docs/RULE_BASELINE.md) / [需求](docs/REQUIREMENTS.md) / [BOM](hardware/bom/README.md) / [决策](docs/DECISIONS.md) |
| 平台特征跟踪接口与限制 | [局部特征跟踪](docs/PLATFORM_FEATURE_TRACKING.md) |
| EGO fork 修改与历史补丁 | [补丁索引](docs/EGO_FORK_PATCHES.md) |
| 日期化验证与失败证据 | [验证记录](docs/STATUS.md#验证记录) |

## 开发与运行入口

唯一主开发根：WSL Ubuntu-24.04 `/home/waterc/workspace/Boom_Birds`。Git、编辑和构建使用 WSL Linux 工具；在根目录运行 `code .` 并确认编辑器处于 WSL。

```bash
git clone --recurse-submodules https://github.com/waterc07/Boom_Birds.git
# 已有 clone：在项目根执行
git submodule update --init --recursive
```

- [ROS 2 工作空间](companion/ros2_ws/README.md)：开发环境、子模块、Git 与部署约定。
- [双目深度运行库](companion/ros2_ws/src/stereo_depth/README.md)：构建、导入和默认标定；独立操作见[预览](companion/ros2_ws/tools/depth_preview/README.md)与[相机标定](companion/ros2_ws/tools/camera_calibration/README.md)。
- [PX4](px4/README.md)：独立源码与 FC-001 实板验收步骤。

运行部署使用[独立运行构建入口](companion/ros2_ws/README.md#运行与开发隔离)；标定采集、噪声分析、预览和回放位于工作空间 `tools/`，ROS 2 仿真与 TEST-ONLY 配置归 `boom_birds_sim`，27UC 和空地网页任务归 `flight/`，这些工具和网页不进入运行安装树。bringup 安装[航点计算入口](companion/ros2_ws/flight/README.md#机载航点计算)，默认记录候选，显式启用后通过 MAVROS 发布姿态目标。WSL 合成链路与分层启动方式见 ROS 工作空间说明，真实 VIO 与全导航实机闭环的验收状态见 STATUS。

## 系统架构

```text
USB 同帧双目 → 统一采集 / 左右拆分 / 时间戳 / 标定
                ├─ 左右目图像 + 飞控 IMU → 双目 OpenVINS → 位姿 / 速度
                └─ 校正 / 双目匹配 → 米制深度 / XYZ
                                      ↓ 与对应时刻位姿结合
任务目标 → EGO-Planner ← 局部地图 + 里程计
                ↓
          轨迹执行 → 控制接口 → Px4Interface → MAVROS → PX4 → ESC
                                  ↑            ↓
                                  └── IMU / 状态
空地 / 27UC 航点周期 → PX4 姿态目标 ┬→ Gazebo SITL 的 MAVLink 接口
                                  └→ waypoint_flight → MAVROS（显式启用）
MTF-02P 独立光流 / 测距 ───────────────────→ PX4
```

空地、27UC 航点和基础 Tag 共用 [FlightSession](companion/ros2_ws/flight/README.md#航点会话) 判定控制权、故障闭锁和接地上锁。各任务保留自己的导航、着陆和传感器超时处理。

无 EGO 的三项 AprilTag 基础验证使用独立入口，默认高度 0.8 m、basic 计算档、关闭平台速度交接：固定航点＋双目 VIO＋下视完整 Tag＋测距 → Pi 位置误差到速度导引 → MAVROS 速度目标 → PX4 速度/姿态/推力闭环；前视米制深度负责停车、单次绕行和回撤检查，不启动地图/EGO，VIO 全程保留；机体速度另经 MAVROS ODOMETRY 送入 PX4，仅作 EKF 速度融合。任务文件、输入与命令见 [bringup](companion/ros2_ws/src/boom_birds_bringup/README.md#独立-apriltag-飞行任务)。

任务 1 另有经现场授权的 PX4 本地估计候选。该入口关闭前视 VIO 和深度，保留下视 Tag／局部特征和测距，支持地面 `fly` 与遥控起飞后的 `land` 交接。见 [任务 1 PX4 本地估计入口](companion/ros2_ws/src/boom_birds_bringup/README.md#任务-1-px4-本地估计入口)。

深度另有按完整执行包络裁剪的显式候选，VIO 保留全画面；参数与全幅回退条件见[执行需求裁剪](companion/ros2_ws/src/boom_birds_sensing/README.md#执行需求深度裁剪)。VIO 稀疏点尚未接入占据地图。

上图为原 ROS 双目路线。C++ 重构栈见[运行时与数据流](onboard/docs/ARCHITECTURE.md)，验收与部署状态见 STATUS。Ubuntu 24.04 / ROS 2 Jazzy 为开发基线，硬件保持 Pi 5 与现有相机。双目 VIO 与双目深度共用图像，分别估计位姿和稠密深度；全链算力与定位质量仍待验收。正式 launch 默认值尚未切换，配置区别见[实机入口](companion/ros2_ws/src/boom_birds_bringup/README.md#双目-vio-与启动配置)。

- VIO 使用图像与飞控加速度/角速度，不能用稠密深度或飞控融合姿态代替输入。IMU 来源已确定为飞控；消息接口与时间门控已实现，已有受限真机短测；正式导航负载、标定候选和真实 VIO 的验收状态见 STATUS。
- 完整导航保留 Companion 位置/速度闭环 → MAVROS 姿态＋推力 → PX4 姿态/角速度闭环；旧 PX4 位置 setpoint 路线保留。该路线以 VIO 世界系定位，解锁前冻结与 PX4 姿态参考的水平旋转，不要求两套位置原点一致，也不回传外部视觉。物理端口、真实标定、机体参数与 PX4 独立安全接管仍待实机验收。见 [接入与验证入口](companion/ros2_ws/src/boom_birds_bringup/README.md)。
- 算法通过 `Px4Interface` 获取状态和发送 setpoint，不直接依赖串口；Companion 不输出 PWM/DShot。VIO 与安全光流/测距处于不同故障域。
- Companion 超时后由 PX4 执行经验证的安全动作；定位失效时不能默认仍可悬停，不能持续盲冲。
- 软件职责包括采集/记录、估计、深度、建图、规划、轨迹执行和控制适配；下视 AprilTag/平台末段速度降落已有脱机与 SIH 实现，真实速度确认适配器未验证。前视目标检测/跟踪、能源管理与真实设备任务验收待完成；未实现的职责不创建空模块。
- 后续前视任务为检测/跟踪/视觉伺服；下视相机用于软件光流与降落 Tag，配合下视距离传感器辅助返库。多区 ToF 为补充候选，不替代主建图链路。

RMUC2027 仿真与机载代码一同集成到 main，使用独立启动入口和安装前缀。仿真目标架构为 Gazebo 动力学＋本机 PX4 SITL，复用上述双目 VIO、深度、EGO、会话执行与 Companion 姿态控制。现有力驱动传感器台保留为感知诊断入口；完整闭环仍按阶段实现，当前阶段结果见 STATUS。运行地图已收纳到 `boom_birds_sim/assets/rmuc2027/`，目标配置在 `boom_birds_sim/config/arena/`，均未进入飞行验收。模块分工、真值隔离、时间／坐标契约与交付顺序见[仿真架构](companion/ros2_ws/src/boom_birds_sim/README.md#rmuc2027-仿真架构)。

[空地测试](companion/ros2_ws/flight/rmuc2027_station/README.md#空地测试)使用独立平面世界和按任务配置的训练板。网页顶部切换 27UC、空地和对应的机载离线模式，导入或导出 `boom-birds.route.v1` 任务。各场地的仿真与机载适配器共用[航点周期](companion/ros2_ws/flight/navigation/rmuc2027_flight.py)、[FlightCore.track 和 px4Target](companion/ros2_ws/flight/control/rmuc2027_flight_core.py)。控制律改这里。[地图、规划与任务](companion/ros2_ws/flight/README.md#代码入口)不依赖网页服务。场地导航与传感器接口见[共用导航入口](companion/ros2_ws/flight/rmuc2027_station/README.md#共用导航入口)。

27UC 网页航点任务采用[共用导航入口](companion/ros2_ws/flight/rmuc2027_station/README.md#共用导航入口)，前视单目、下视光流与测距、TMF8829 和 EGO 共用航点控制。机载数据适配器独立于现有 ROS 2 双目 launch。空地与 27UC 航点任务均要求[己方雷达双板辅助定位](companion/ros2_ws/flight/rmuc2027_station/README.md#己方雷达双板)。航点任务的[冲击和振动恢复](companion/ros2_ws/flight/rmuc2027_station/README.md#冲击和振动恢复)使用 IMU 和下视速度检测突停，地图复核后重启 VIO。Gazebo 航点断流试验可选[清空位置先验、悬停转向与全场盲检索](companion/ros2_ws/flight/rmuc2027_station/README.md#全场盲检索)。

## 工程基线

`LOCKED` 为已锁定项，变更需新证据或约束冲突并追加决策；`CURRENT BASELINE` 可依据 CAD、手册或实测修订；`CANDIDATE` 未完成选型验证；`TBD` 未定义；`HISTORICAL` 不作为当前要求。

| 子系统 | 状态 | 当前基线 |
| --- | --- | --- |
| 外包络 | CURRENT BASELINE | 118–120 mm；必须通过 CAD 闭合验证，并按最大包络边保守校核当前规则 |
| 整机质量 | CURRENT BASELINE | 比赛设计要求，非当前试飞机实测值；仅按当前规则限制：`150 g ≤ m ≤ 322.5-1.225D`；118 mm时上限约177.95 g，120 mm时上限约175.5 g，不另设165 g硬上限 |
| 构型 | CURRENT BASELINE | 同平面、固定前向任务方向、全包围桨保四旋翼；完整涵道非强制；桨叶和机体不得外露，原开放式保护框架须重新审查任意角度碰撞保护 |
| 电机 | LOCKED | 4 × T-MOTOR 1103 8000KV |
| 桨叶 | LOCKED | 4 × Gemfan 2216S-3，2.2 inch 三叶 |
| 开发能源 | LOCKED | 3S 300 mAh、95C、23 g、约 19×18×50 mm；化学体系及接口待确认 |
| 飞控/AIO | LOCKED | 已购入 MicoAir743v2-AIO-45A，运行 PX4 |
| ESC 协议 | CURRENT BASELINE | DShot600 |
| 安全定位 | LOCKED | 已购入 MTF-02P 光流测距一体传感器，直接输入 PX4，不依赖 Companion |
| Companion | CURRENT BASELINE | Pi 5；硬件固定，全链负载待验收 |
| 旧 ROS 双目深度输入 | 旧入口 | USB 免驱、硬件同帧左右拼接；具体模式、转正方向与标定见双目模块 README；型号、快门与距离精度待验证 |
| 前视相机 | CANDIDATE | 彩色全局快门，约 0.5–1 MP+、60–120+ FPS、MIPI CSI |
| 下视相机 | CANDIDATE | 现有 IMX219 用于下视标定与平台验证；单色全局快门为候选要求，未完成选型；下视不替代双目 + 飞控 IMU 主定位 |
| 主定位 | CURRENT BASELINE | OpenVINS；输入同帧左右目图像与飞控 IMU，输出位置、姿态、速度；尚未集成验收 |
| 路径规划与避障 | 迁移中 | C++ 仿真与回放使用 TMF8829 回波，可选 EGO A* 局部水平绕行。原 ROS 双目路线使用双目深度与里程计建图。个人 fork https://github.com/waterc07/ego-planner-swarm；精确版本由母仓库 gitlink 固定，维护分支为 `boombirds-jazzy`；子模块更新约定见 [ROS 工作空间](companion/ros2_ws/README.md#子模块)；补丁索引见 [EGO fork 补丁索引](docs/EGO_FORK_PATCHES.md)；设备验证范围见 STATUS |
| 补充避障传感器 | CANDIDATE | 8×8 multi-zone ToF 类传感器，不替代双目建图与规划主线 |
| 最终能源 | TBD | 高概率超级电容 + 独立电容管理模块 |
| 撞击/拦截结构 | CANDIDATE | 必须覆盖直接撞击与主动迎击能力方向；具体判定、载荷路径和实现待细则与实测 |

> 2026-12-14 更新：上表末行保留历史选型记录，对应任务已停用。见 [D-096](docs/DECISIONS.md#d-096停用-task-4保留仿真原地悬停)。

45A 是 AIO 工程冗余，不代表单电机设计电流。上述为设计基线，采购与测量证据见 [BOM](hardware/bom/README.md)，详细验收项保留在 [需求表](docs/REQUIREMENTS.md)。

比赛规则以 [RULE_BASELINE](docs/RULE_BASELINE.md) 为唯一合规入口：2026-09-09 书面前瞻优先，未述项沿用旧规范，均未定义者 TBD；实测不能放宽规则。人工飞行属于研发验证，比赛要求全自动。规则分析与未采纳设计见 [2026-09-09 评审](docs/RULE_REVIEW_2026-09-09.md)。

动力研究以约 160 g 为参考点而非质量限制，目标推重比至少 2.5、理想 2.5–3.0，总静推力约 400–480 gf、单电机 100–120 gf，须由当前电机/桨/ESC 实测确认。先覆盖现有电池的实测电压范围；推力台记录电压、命令、电流、功率、推力、RPM 和电机/ESC 温度，形成 `T=f(V,u)`、`P=f(V,T)`、`T/P`。

电池化学体系、满充电压与连接器仍未确认，不擅自写成 LiPo/LiHV/XT30。后续 Energy Module 可替换，逻辑电源与动力母线受控；不默认裸 EDLC 直连 ESC。电容稳压、限流、均衡、保护、遥测和总线策略均 TBD，可研究 `remaining_energy_J`，不阻塞当前电池验证。

## 源码与资料位置

源码和当前工程文档在 WSL 维护。编译入口见 [ROS 2 工作区](companion/ros2_ws/README.md#脱机开发环境与构建wsl)。原始采集和交付证据按下表查找。

| 内容 | 归属与维护方式 |
| --- | --- |
| 源码、Git、子模块、当前项目文档 | WSL 主工程；Windows 不保留另一份可编辑副本 |
| Python/ROS 环境、构建缓存 | WSL Linux 文件系统；不跨系统复制环境或编译产物 |
| 默认标定与必要回归样例 | 运行所需文件随 WSL 代码版本保存；测试日志与过程记录留在本机 |
| 原始采集与回放 | WSL `Boom_Birds-local/bb_data/`、Windows `data/`，按采集批次查找 |
| 手册、规则原件与采购资料 | Windows `references/`，作为来源而非实时状态 |
| 正式报告与导出产物 | Windows `reports/`、`artifacts/`，注明日期、代码版本及输入来源 |
| 凭据与备份 | 私有目录，不进入 Git；备份独立于日常资料管理 |

本机目录入口：

| 位置 | 内容与边界 |
| --- | --- |
| `.build/ros2/{build,install,log}` | 当前旧栈 ROS 2 主构建、安装和日志，Git 忽略 |
| `/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/` | C++ 重构批次：审计 audit/、独立审查 review/、验证证据 evidence/、构建/安装树（未提交；不属于运行路径） |
| `.build/cyclone/` | WSL 本机 Jazzy Cyclone DDS 依赖，系统已安装时优先使用系统包 |
| `~/workspace/Boom_Birds-local/bb_build/` | 独立 runtime 与 Gazebo 构建、SIH 证据及历史验证批次 |
| /home/waterc/workspace/Boom_Birds-local/bb_data/ | 已回收 bag、配置、分析与部署证据；保留原路径和校验信息 |
| /home/waterc/workspace/Boom_Birds-local/boombirds-data/ | 独立 stereo_depth 工具的采集与输出 |
| [hardware/calibration/vio/](hardware/calibration/vio/README.md) | WSL 本机标定候选与 `current-vio` 选择。实际配置由 Git 忽略，Pi 部署记录见 [STATUS](docs/STATUS.md#当前配置与标定) |
| Windows reports/README.md、artifacts/README.md | 日期化报告与导出产物索引；不维护当前工程状态 |

本机浏览入口为 `/home/waterc/workspace/Boom_Birds-local/`，PX4 和 MAVLink 独立源码在 `/home/waterc/workspace/`。开发和构建使用表中的新路径。历史记录保留采集时的原路径。Windows 打印文件在 artifacts/。本机清单与外部证据不随 Git 分发。

资料流向：Windows 原件 → WSL 开发/分析 → 保存证据或交付物 → 更新 STATUS 或模块说明。少量读取可直接访问 `/mnt/d/...`；大量反复处理可按需复制到 WSL 仓库外的临时工作区，记录来源，缓存不作为唯一原件。

Windows 可通过 VS Code WSL 模式或 `\\wsl.localhost\Ubuntu-24.04\home\waterc\workspace\Boom_Birds` 查看/编辑主工程。树莓派目录属于部署现场，更新前比较差异，现场修改取回 WSL。Git 和同机资料目录不能替代独立备份；现有迁移备份保留，清理策略另行确定。

| 路径 | 职责 |
| --- | --- |
| `companion/ros2_ws/src/boom_birds_interfaces/` | 项目消息、生命周期服务、说明性契约 |
| `companion/ros2_ws/src/boom_birds_sensing/` | 采集、时间同步、深度发布、位姿适配 |
| `companion/ros2_ws/src/boom_birds_control/` | PX4 后端、坐标转换、执行许可、校验后的运行配置 |
| `companion/ros2_ws/src/boom_birds_bringup/` | 生命周期编排、生产集成启动 |
| [boom_birds_sim](companion/ros2_ws/src/boom_birds_sim/README.md) | 合成输入、SIH 真值与场景、Gazebo 传感器录制和回放评估 |
| `companion/ros2_ws/src/boom_birds_nav/` | Python 模块与 launch 的兼容转发；无第二份实现 |
| `companion/ros2_ws/src/stereo_depth/` | 双目运行库、原生计算核、默认标定与自动测试夹具 |
| [`companion/ros2_ws/flight/`](companion/ros2_ws/flight/README.md) | 网页上位机、27UC 与空地仿真、机载航点入口、共用导航和控制 |
| `companion/ros2_ws/tools/{camera_calibration,vio_calibration,sensor_replay,depth_preview,depth_benchmark}/` | 相机/VIO 标定、噪声、传感器回放、预览与性能工具；不随运行包安装 |
| `companion/ros2_ws/tools/camera_calibration/output/` | 标定会话输出；由 Git 忽略 |
| `~/workspace/Boom_Birds-local/boombirds-data/stereo_depth/` | 双目方向候选与深度导出；深度默认写入 `depth_outputs/` |
| `/home/waterc/workspace/Boom_Birds/hardware/calibration/vio/current-vio` | 已选 VIO 开发配置；用途与默认深度标定分开，见 STATUS |
| `companion/ros2_ws/src/open_vins/` | 个人 OpenVINS fork 子模块 |
| `companion/ros2_ws/src/ego-planner-swarm/` | 单机 EGO 规划器 fork 子模块（目录名保留上游名称） |
| `docs/`、`hardware/` | 当前文档、规则、需求、BOM 与硬件证据 |
| `docs/tasks/`、`docs/workflows/`、`px4/manifests/` | 本机历史验证记录与迁移清单，不再纳入新提交 |
| `tools/` | ULog 离线分析；显式传入日志文件与输出目录 |
| `/home/waterc/workspace/PX4-Autopilot` | 独立 PX4 仓库与已有构建目录 |
| `/home/waterc/workspace/mavlink` | 独立 MAVLink 仓库，不等同于 PX4 自带依赖 |
| Pi `/home/gmaster/boombirds/current` | Companion 部署入口；`current/run.sh` 为特征→EKF dry-run 入口，外部感知/MAVROS 单独提供，`activate.sh` 仅加载环境；SSH 地址与主备 Wi-Fi 见 [设备网络](docs/STATUS.md#设备网络)，版本与检查结果见 STATUS |
| `/home/gmaster/boom_birds_ws/stereo_depth` | Pi 5 旧源码、标定与测量数据，保留原位 |

Windows 根：`D:\Users\Admin\Desktop\G-Master\Boom_Birds`；WSL 对应 `/mnt/d/Users/Admin/Desktop/G-Master/Boom_Birds`。该目录不是 WSL 仓库的父目录。

| 相对资料根的目录 | 内容 |
| --- | --- |
| `data/px4_logs/` | 原始 ULog |
| `data/stereo_depth/windows_snapshot_20260922/` | 原始 captures/depth_outputs |
| `references/manuals/`、`references/rules/` | 厂商手册、比赛规则原件 |
| `reports/flight_analysis/`、`artifacts/calibration/` | 历史分析与棋盘格等产物 |
| `archive/` | 历史临时资料 |
| `.local/` | 凭据、备份与清单，不输出或提交 |

旧 Windows 代码副本已移入回收站，完整备份位于资料根 `.local/backups/windows-retirement-20260922/`。原始证据不因文档清理而删除。

Markdown 相对链接按所在文件解析。日期化历史记录中的旧相对路径按当时目录解释；当前外部数据路径统一使用上述资料根，不沿用 `../data` 等假设。

## 任务生命周期

位置路线的状态迁移、恢复窗口和任务驱动见 [bringup](companion/ros2_ws/src/boom_birds_bringup/README.md#位置路线生命周期)。实机姿态路线见同一模块的接入说明；两条路线的恢复机制不混用。

## 控制协议（EGO ↔ 控制）

会话、序号、有效期、取消屏障与 PX4 出口见[控制包](companion/ros2_ws/src/boom_birds_control/README.md#控制协议ego--控制)；消息定义与单位见[接口契约](companion/ros2_ws/src/boom_birds_interfaces/config/contract.yaml)。

## 参数来源

自有双目采集的导航与 Tag launch 支持采集/深度共享进程，OpenVINS 仍独立运行；两目图像、内参及同帧时间戳接口保留。

共享配置、节点覆盖及修改检查见 [ROS 工作空间](companion/ros2_ws/README.md#参数来源)。当前部署与验收只维护在 [STATUS](docs/STATUS.md)。

## 文档维护

README 管架构与入口；STATUS 管当前事实和下一步；模块 README 管接口与操作；日期化证据放在 docs/history/。修改要求见 [AGENTS](AGENTS.md#文档维护)。
