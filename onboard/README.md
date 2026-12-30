# Boom Birds Onboard — C++20 重构栈

更新于 2026-12-30。构建时用 `onboard/` 作为 CMake 源目录。

本目录是 Boom Birds 上位机（companion）C++20 重构工程：`bb_core` 业务运行时、`bb_vision` 视觉进程、
仿真/回放共用正式业务、TMF8829 输入链路、速度控制出口、导航业务（轨迹/回波地图/避障恢复）、
SITL/SIH/Gazebo 软件资产、旧回放兼容、网页台站只读核心、RPi5/RK3576 平台边界与构建/测试/入口。
旧 Python 工程仍在 `companion/ros2_ws` 保留为迁移基线与既有 ROS 组件；**全量 Python 迁移尚未完成**，
当前功能迁移状态以 [功能迁移矩阵](../docs/FUNCTIONAL_MIGRATION_MATRIX.md) 为准，
详细迁移映射见 [MIGRATION.md](docs/MIGRATION.md)，验证记录见 [VERIFICATION.md](docs/VERIFICATION.md)。

> 真实输出默认关闭：`onboard.yaml` 为 `authorization: dry_run`、`hardware_verified: false`；
> 真实硬件输出仍需显式 `--allow-real-output` 且配置/标定/硬件条件同时满足。SITL/SIH 仅能通过显式
> `--environment sitl/sih` 获得 test-only MAVROS 输出（不授予真实硬件权限）。本轮没有连接真实飞控、相机、
> TMF 或实板；无实飞、部署、烧写或降低安全限制。

## 目录

```text
onboard/
├── src/                .c/.cpp，按模块分目录，测试放 src/tests/{unit,integration}
├── inc/                .h/.hpp，路径与 src/ 对应，公共类型放 inc/common
├── config/             运行参数、标定、任务、场景、平台与交叉工具链
├── tests/              测试目标和 fixtures，回放数据路径不变
├── simulation/gazebo/  世界和传感器配置
├── launch/             ROS 2 入口与仿真预检
├── docs/               架构、迁移对照与验证记录
├── CMakeLists.txt
└── package.xml
```

例如 `src/flight/VelocityController.cpp` 对应 `inc/flight/VelocityController.hpp`。通过 `bb_build_options` 继承 `inc/` 搜索路径，代码写 `#include "flight/VelocityController.hpp"`。
模块入口见 [应用](src/application/README.md)、[导航](src/navigation/README.md)、[任务](src/mission/README.md)、[仿真](src/simulation/README.md) 和 [平台](config/platform/README.md)。

## 依赖与构建

已验证环境：WSL Ubuntu-24.04、g++ 13.3.0、CMake ≥3.22、Ninja、Eigen 3.4、yaml-cpp、GTest 1.14；
可选 OpenCV 4.6（vision/前视）、ROS 2 Jazzy（`BB_BUILD_ROS2=ON`）。不依赖自研 Python 运行时代码。

```bash
cd /home/waterc/workspace/Boom_Birds
out=$(mktemp -d "$HOME/workspace/Boom_Birds-local/bb_build/onboard-XXXXXXXX")
cmake -S onboard -B "$out/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON
cmake --build "$out/build" -j5
ctest --test-dir "$out/build" --output-on-failure -j1
cmake --install "$out/build" --prefix "$out/install"
```

ROS 2 构建先执行 `source /opt/ros/jazzy/setup.bash`，再把 `BB_BUILD_ROS2` 改为 `ON`。设置 `BB_EGO_TEST_LIBRARY` 时使用可信的 `astar.so` 绝对路径，运行完整[绕行回归](docs/VERIFICATION.md)。

编译期选择：`-DBB_VEHICLE_ID=1`（仅 1 号机；其它 ID 由 `inc/config/VehicleConfig.hpp` 的 `#error` 拒绝）、
`-DBB_PLATFORM=linux_x86_64|raspberry_pi5|rk3576`。平台配置与探针见 `src/hal/raspberry_pi/PlatformProfile.cpp`、`config/platform/`。
构建元数据（Git HEAD、dirty、子模块、build type）由 CMake 注入回放 metadata。

## 入口

| 可执行文件 | 用途 | 说明 |
| --- | --- | --- |
| `bb_core` | 正式业务核心（5 任务；onboard/replay） | 默认 `config/runtime/onboard.yaml`（dry_run）；`--allow-real-output` 仅在 real_hardware/授权/标定/硬件门槛满足时生效；不含仿真/评价代码 |
| `bb_onboard` | 机载 supervisor：预检环境后启动 `bb_core` + `bb_vision`，转发信号 | 支持 `--environment sitl/sih` 与 `--sih-pid*`（test-only 输出，显式 opt-in；real_hardware 仍严格授权）；`shutdown_timeout_ms` 控制优雅关停宽限，超时 SIGKILL |
| `bb_simulation` | 离线仿真入口；监督内部 helper `bb_core_sim` | `--config config/runtime/simulation.yaml`、`--scenario`、`--mission`（YAML 或旧 27UC mission.json/route.v1 JSON）、`--duration-s`、`--output-dir` |
| `bb_replay` | 回放入口（正式业务 + Recording sink）；监督 `bb_core --mode replay` | 默认 fixture `tests/fixtures/replay/basic_replay.jsonl`；支持 `--replay-file`、`--max-events`；epoch>1 录制按 epoch 重锚 |
| `bb_track_score` | 旧 flat 轨迹位置评分 | `bb_track_score 目录/frames.jsonl`，只读真值与估计 XYZ，不产生控制输入 |
| `bb_replay_convert` | 旧回放 `frames.jsonl`/images npz → `bb.replay.v1` 转换器 | `--input --output [--report --epoch ...]`；丢弃真值字段；退出码 0/1/2/3；真实旧样本缺失（见限制） |
| `bb_vision` | 下视 AprilTag 检测、前视帧统计 | `--replay-down` 从标准输入逐帧读取离线图像，其他模式见[视觉](src/perception/vision/README.md) |
| `bb_tag_replay` | 下视观测与任务状态机的离线回放 | 接收 JSONL，输出逐帧决策，不向飞控发指令。见 [Tag 回放](src/mission/tasks/README.md) |
| `bb_station` | 本机台站网页服务核心（只读记录/计划校验/路线包/静态资源） | 默认绑定 127.0.0.1；`--batch`、`--web-root`、`--port`、`--threads`；复飞/回空/空地执行与地形净空显式 BLOCKED/501 |

`bb_simulation` 和 `bb_replay` 可显式指定 `--ego-library /绝对路径/astar.so`。`--recovery-file` 单独使用仅回放决策，`--apply-recovery` 执行恢复阶段。见[绕行与恢复](src/navigation/planning/README.md)。

`bb_core` 与 supervisor 的参数/退出码见 `src/application/README.md` 与 `--help`。`bb_core --mode simulation` 被拒绝（请用 `bb_simulation`）；退出码：2=CLI/配置/格式错误；1=运行故障/输出失败；3=回放 PARTIAL。

## 配置入口

- 运行时：`config/runtime/{onboard,simulation,replay}.yaml`（模式、输出授权、guard/velocity/timing、日志、任务、场景）。
- 标定：`config/calibration/tof_cad_reference.yaml`（`cad_derived_unverified`；real_hardware 要求 `provenance: measured`，本轮无实测标定）。
- 任务由 `config/missions/` 提供。`--tag-camera` 让仿真和回放执行 [Tag 任务](src/mission/tasks/README.md)。单独传 `--mission` 保留普通航点兼容路径。
- 路线：旧 27UC `mission.json` / `boom-birds.route.v1` JSON 可直接作为 `--mission`/`mission_file`（`MissionLoader` 分派；fault/obstacle/moving/crossing/manual/flat 显式拒绝）。
- 场景：`config/scenarios/{hover,obstacle,detour,route_hover,gazebo_*}.yaml`；平台：`config/platform/*`（airframe/sensor/environment/compute/hardware admission）。
- 车辆：`inc/config/VehicleConfig.hpp`（编译期 ID 区块）。字段与取值范围见 `config/README.md`。

## 运行架构（摘要）

- `bb_core`：五任务 Input(Event) / Navigation(Event) / Control(Periodic 20 ms 初始目标) / Output(Event) / Background(Periodic 1 s)；
  线程模式一任务一线程 + logger worker + ROS executor；仿真/回放使用 manual 模式确定性推进。
- 唯一输出：`VelocityController` → `OutputGate`（会话、生产者、序号、时间戳/有效期、预流 2 s、回读、epoch/重置、取消屏障、授权/硬件隔离、sink 能力）→ 唯一 sink；预流只依赖遥测，飞控指令依赖遥测+导航+Offboard 回读。
- 反馈闭环：输入去重/单调/epoch 校验 → `ForwardGuard`（TMF 无效/过期/覆盖不足/走廊未知一律阻塞）→ `MissionManager`（普通航点；路线任务委托 `TrajectoryReferencePlayer`，逆序返航/进近/降落）→ `VelocityController` → `OutputGate`。
- 旧路线任务：`MissionLoader` 载入 JSON → `RoutePlan` → `MissionDefinition.route`；`MissionManager` 委托 `TrajectoryReferencePlayer` 推进阶段并输出参考；控制器输入目标沿视线夹取 0.55 m lookahead 以适配 `max_position_error_m` 门限，到达判定仍基于真实航点。
- 隔离：`bb_app_core`/`bb_core`/`bb_vision`/`bb_replay`/`bb_onboard` 不链接 `bb_sim_core`；仿真仅 `bb_sim_app → bb_core_sim`（`bb_simulation` 启动）；Gazebo 评价/真值只在 `src/simulation/gazebo/`（编入 `bb_sim_core`）；真值不入正式业务；`real_hardware` 拒绝 SITL/SIH/真值源；SITL/SIH 仅显式 `--environment` 的 test-only sink。
- 完整模块/线程/数据流见 [ARCHITECTURE.md](docs/ARCHITECTURE.md)；`docs/FUNCTIONAL_MIGRATION_MATRIX.md` 记录逐功能状态。

## 测试

开发机安装 GTest、OpenCV 并启用视觉时，仓库含两项 Python 回归。ROS 2 另加 `integration_ros2_bridge_smoke`。
[验证记录](docs/VERIFICATION.md)列出分配置跳过项、安装后回放和故障复现结果。
[航点受阻回归](src/simulation/README.md#航点受阻回归)给出仿真与回放命令。

## 平台状态

| 平台 | 状态 | 证据 |
| --- | --- | --- |
| Linux x86_64（开发机） | ROS 2 与非 ROS 构建，仿真、录制回放和下视图像管道 | [验证记录](docs/VERIFICATION.md) |
| Raspberry Pi 5 | 共用 Ubuntu ARM64 sysroot 交叉构建和 QEMU，未编 ROS 2 和视觉。未验证 Pi 系统镜像或实板 | [平台](config/platform/README.md) |
| RK3576 | Clang 交叉构建 AArch64，无 ROS 2 和视觉。QEMU 用户态运行，未上板 | [构建方法](config/platform/README.md) |

## 主要未完成/未验证（完整见矩阵）

- 全量 Python 迁移未完成：完整 EGO 在线轨迹/失锁重定位与全局检索、CAD 净空/三维绕行/观测攻击/移动布障、前视 PnP 实测标定/模型、
  完整 PX4 协议/解锁/模式切换/Land/失效、完整比赛评分与旧记录适配、旧自动测试全量迁移、网页复飞/空地执行与地形净空。
- 真实 TMF 驱动/MCU 协议/逐区有效位、真实 MAVROS/PX4 台架、真实相机/标定、175 g 传感器世界中的完整飞行、
  接地后等待 PX4 自动上锁、RPi5/RK3576 实板尚未通过验证。
- 已知 P1/P2：F-04 真实速度一致性台架；F-06 进程内 `FlightRuntime::stop()` 若 sink 永不返回仍无界（进程层已有界）；
  F-07/F-13 残余注入；F-16 线程模型；F-17 实机物理；P1-5 PX4 epoch、P1-6 里程计实测、P1-2 observe 策略。
详见 `docs/FUNCTIONAL_MIGRATION_MATRIX.md` 与 `docs/REFACTOR_DELIVERY.md` §7。
