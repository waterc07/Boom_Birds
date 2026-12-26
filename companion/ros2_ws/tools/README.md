# 开发与维护工具

运行部署使用 `build_runtime.sh`，安装边界见[工作空间说明](../README.md#运行与开发隔离)。开发工具不随运行包安装；在仓库根加载 `activate_development_env.sh` 后，以 `python3 -m tools.<目录>.<模块>` 运行。

| 目录 | 内容 |
| --- | --- |
| [build](build/) | 环境、构建和独立安装树 |
| [diagnostics](diagnostics/) | 脱机检查、配置与证据核对 |
| [gazebo](gazebo/) | 通用模型、渲染、基础任务与传感器检查 |
| [sih](sih/) · [sitl](sitl/) | 本地 SIH 任务、矩阵和可视化 SITL 入口 |
| [hardware](hardware/) | 实机检查和三项测试脚本入口 |
| [calibration](calibration/) · [replay](replay/) | 打印标记、轨迹绘图。标定和传感器回放包见下表 |

根目录旧命令通过相对符号链接保留。`test1_takeoff_land.sh`、`test2_return_turn.sh`、`test3_forward_land.sh` 和 `tag_flight_test.py` 仍放在一起，保留现场环境文件与配置的相对路径。请使用 WSL 原生 Git 检出。

| 内容 | 入口 |
| --- | --- |
| 开发构建与完整脱机检查 | `build_all.sh`、`check_offline.sh` |
| 临时隔离网络中的 ROS/UDP 回归 | `run_network_isolated.sh COMMAND [ARG ...]`；仅 lo，不改宿主路由 |
| USB/MIPI 相机采集与标定 | [camera_calibration](camera_calibration/README.md) |
| 相机—IMU标定、IMU 噪声 | [vio_calibration](vio_calibration/README.md) |
| 深度预览与保存 | [depth_preview](depth_preview/README.md) |
| 深度实验与性能回放 | [depth_benchmark](depth_benchmark/README.md) |
| EGO 失败几何日志分类 | [ego_diagnostics](ego_diagnostics/README.md) |
| 图像、MAVLink、rosbag 离线回放 | [sensor_replay](sensor_replay/README.md) |
| 175 g 多相机独显渲染 | [WSLg NVIDIA 与机载传感器](../src/boom_birds_sim/README.md#175-g-多相机独显渲染) · [采样工具](check_gazebo_sensors.py) |
| 27UC 动态场地 | [单独启动场地、前哨站、基地靶和能量机关](../src/boom_birds_sim/README.md#27uc-动态场地) |
| 空地测试 | [启动脚本、自由布置、预演与 PX4 SITL](../flight/rmuc2027_station/README.md#空地测试) |
| 27UC 己方雷达双板 | [等尺寸印刷、板位测绘、前视定位与日志](../flight/rmuc2027_station/README.md#己方雷达双板) |
| 27UC 无位置先验试验 | [建索引、主动转向和双视角复核](../flight/rmuc2027_station/README.md#全场盲检索) · [绕行重试](../flight/rmuc2027_station/README.md#前视下视和绕行) |
| 27UC 共用导航 | [机载输入、坐标与时序、重定位](../flight/rmuc2027_station/README.md#共用导航入口) |
| 27UC 网页上位机 | [标点、彩色前视与下视检测、TMF8829、自定布障、EGO 绕行中断流、回库与回放](../flight/rmuc2027_station/README.md) |
| 27UC Gazebo 四板东线 | [175 g 悬停、VIO 中断、复跑与上锁计时](../src/boom_birds_sim/README.md#27uc-gazebo-四板东线) |
| 二代 175 g 仿真机体 | [总装转换、动力参数与机型选择](../src/boom_birds_sim/README.md#二代铝件板-175-g-机体) |
| 27UC 制动与并行重定位 | [断图、VIO 中断和计时复核](../src/boom_birds_sim/README.md#27uc-制动与并行重定位) |
| 27UC 175 g 实时闭环 | [实时单目重定位、回库和复跑](../src/boom_birds_sim/README.md#27uc-实时闭环) |
| 27UC 运动中断流 | [PX4 SIH、光流制动、重定位和落库](../src/boom_birds_sim/README.md#27uc-运动中断流与闭环回库) |
| 27UC 换胶轨迹与重锁 | [单目惯导、CAD 配准和回库](../src/boom_birds_sim/README.md#27uc-连续定位与回库) |
| 27UC 场馆、单目与离线定位 | [场景生成与单帧解算](../src/boom_birds_sim/README.md#27uc-场馆与前视单目) |
| SIH、SITL、Gazebo 与故障注入 | `run_sih_*`、`run_px4_*`、`run_gazebo.sh`、`sih_*`；[仿真包](../src/boom_birds_sim/README.md) |
| 平台降落合成/回放验证 | `check_platform_*`、`run_platform_*`、`scan_platform_offline.py`、`soak_platform_offline.py` |
| 三项 0.8 m Tag 测试 | `test1_takeoff_land.sh`、`test2_return_turn.sh`、`test3_forward_land.sh`；[模式与配置](../src/boom_birds_bringup/README.md#三个实机测试脚本) |
| 实机接入前检查与监测 | `check_attitude_hardware.py`、`monitor_attitude_hardware.py`；[接入说明](../src/boom_birds_bringup/README.md) |
| IMU→机体→姿态控制轴向契约 | `check_body_frame_contract.py --extrinsics-file PATH --calibration-file PATH --out REPORT.json`；实际节点接收合成输入，不连接设备；需已加载配套运行环境 |

采集与硬件脚本仍需其文档列出的接线和许可条件。开发环境脚本只加载软件，不启动设备。过程数据写入仓库外目录，不放在 `src/`、`tools/` 或安装树内。

[维护工具回归](test/test_maintenance.py)随 `portable_behavior` 运行。pytest 组按[进程退出码和 JUnit 计数](offline_results.py)判定。非零退出、报告缺失或过期、XML 解析失败、用例失败或报错均记 `FAIL`。无上述错误但有跳过或用例数为零的 pytest 组记 `PARTIAL`。`--exclude-groups` 至少保留一组。

`check_launch_executables.py` 静态读取 `Node` 的字面量包名和入口名，核对 `setup(entry_points=...)` 中的 `console_scripts` 和 ROS 安装结果。动态生成的 `entry_points` 无法静态解析时检查失败。

GitHub 脱机检查使用 Cyclone DDS，配置文件为 [offline_cyclonedds.xml](offline_cyclonedds.xml)，仅使用本机回环。WSL 复用 CI 配置时，需加载 Jazzy 的 `rmw_cyclonedds_cpp`，并从仓库根设置：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/companion/ros2_ws/tools/offline_cyclonedds.xml"
```

也可在临时网络命名空间中复核跨进程收发：

```bash
bash companion/ros2_ws/tools/run_network_isolated.sh \
  bash companion/ros2_ws/tools/check_offline.sh --out /home/waterc/workspace/Boom_Birds-local/bb_build/checks/isolated/report.json
```

默认使用主开发安装树。Python 与 EGO 分开构建时，`BUILD_BASE` 指向 EGO build，`EGO_INSTALL` 指向配套 EGO install，检查报告记录两个安装前缀、实际 RMW 实现、相关环境设置与外部 DDS 配置文件 SHA256。证据目录须为空。脚本需要 Linux 允许非特权 user/network namespace；不满足时直接失败，不回退到宿主网络。仅适用于全部通信进程均由该命令启动的脱机回归，不能与外部进程或真实设备通信；设备文件未隔离。该检查不能证明 Pi 传输或实机导航通过。

## SIH 启动与失败记录

`run_sih_mission.sh` 直接启动 `boom_birds_sim/px4_sih_mission.launch.py`，不依赖 nav 兼容入口。其服务发现与图快照使用 `--no-daemon --spin-time 1`，直接查询本轮 ROS_DOMAIN_ID，避免依赖已有 CLI daemon；任务服务调用和导航验收判据不变。

SIH 启动前核对场景所需地图生成包：local/recovery_local 为 `mockamap`，forest_30m 为 `map_generator`；它们安装在开发前缀，不进入 14 包运行树。任务链提前退出或任务服务未发现时直接失败，证据保留在 simulation-packages.txt、launch.log 和 service-discovery.log。

`run_platform_ros_sih.py` 和 `run_tag_flight_sih.py` 仅归档本次 PX4 控制台宣布打开、位于该实例日志目录、且启动前不存在的完整 ULog。报告只在成功归档后记录文件 SHA256。

## 遥测预算离线核算

`check_telemetry_budget.py` 不连接设备、不写 PX4 参数。控制器请求档来自 `boom_birds_control.telemetry_budget.observationIntervals`，另计 IMU 50 Hz、测距 20 Hz、TIMESYNC 10 Hz 及基础状态。按 MAVLink 2 完整载荷上界、可选签名和 UART 8N1 计算，默认预留 20%。其他客户端请求流须另计。

```bash
source companion/ros2_ws/tools/platform_env.sh
python3 companion/ros2_ws/tools/check_telemetry_budget.py --baud 115200 --mav-rate 8000
python3 companion/ros2_ws/tools/check_telemetry_budget.py --baud 230400 --mav-rate 16000
# 可附加已归档 RX，duration 为完整采集秒数，不打开串口：
# --rx-bin /absolute/path/serial-rx.bin --duration 87.94
```

退出码 2 表示预算不足，0 仅为 `BUDGET_OK_UNVERIFIED`。自动预算 `MAV_X_RATE=0` 拒绝当作已知容量；不能用工具默认值代替实际参数回读。RX 分析报告各流接收频率、源时间戳间隔和非递增次数，不作定位或时序验收。

设备阶段先确认地面、拆桨、未解锁，再回读对应 MAVLink 实例的模式、串口映射、`MAV_X_RATE` 与对应 `SER_*_BAUD`，保存旧值。波特率须两端一致，不能只改 Companion；修改后检查实际消息频率、姿态配对、重置计数和输入门控。当前实机配置及验证范围见 [STATUS](../../../docs/STATUS.md#实现默认入口部署与验收)，不能把示例值当作其他设备的配置。

开发工具类 `TelemetryLink(device, out, baud=230400)` 支持显式选择 115200/230400，不修改飞控波特率；默认值仍为 115200。使用前回读实际链路参数。旧标定/观察脚本未传 baud 时仍使用 115200，不能直接用于已切换到 230400 的链路。退出时保留 raw、无回显串口设置，不恢复 canonical/echo，避免空闲 UART 自动回显飞控数据。


## 外部视觉速度接口

三个基础任务使用 MAVROS 2.15.1；Pi 当前系统 extras 2.14.0 与主包不匹配，不能直接启用其 odometry 插件。以下工具只构建上游 odom.cpp，注册 bb_odometry；生成源码、许可证、SHA256 来源清单和安装树均位于仓库外，不升级系统包。

```bash
# 先激活项目 Python/ROS 环境，再构建本机架构插件。
python3 companion/ros2_ws/tools/build_mavros_odometry.py --out "$HOME/workspace/Boom_Birds-local/bb_build/mavros-odometry-2.15.1"
source "$HOME/workspace/Boom_Birds-local/bb_build/mavros-odometry-2.15.1/install/local_setup.bash"
# 本机独占 UDP 测试；不使用实际串口或飞控。
python3 companion/ros2_ws/tools/check_external_vision_wire.py --out "$HOME/workspace/Boom_Birds-local/bb_build/ev-wire-check-01"
```

线端检查验证 LOCAL_FRD/BODY_FRD、机体速度符号、四元数、协方差及原采样时间；不证明 PX4 已融合或 VIO 实测误差达标。生产控制不使用 pymavlink；该工具仅将其作为回环测试对端。

速度模式 UART 预算同时计算两向：

```bash
python3 companion/ros2_ws/tools/check_telemetry_budget.py --baud 230400 --mav-rate 16000 --control-mode px4_velocity
```

上行包括 ODOMETRY 50 Hz、速度目标 50 Hz 和时间同步；全双工 UART 两向分别核算，MAV_X_RATE 只约束飞控下行。未计入其他客户端、参数重拉峰值与链路误码，仍须在实机核对速率与源时间。

本机 SIH 的速度路线：run_tag_flight_sih.py --control-mode px4_velocity --no-handover --room-half-extent 2。--room-half-extent 2 显式选择 4×4 m 有限房间，保持原 5 m 深度有效范围；默认旧 6×6 m 房间保留。--external-vision 仅对已核验的本机 SIH 进程临时设置 EKF2_EV_CTRL=4，检查融合回读并恢复旧值；--external-vision-only 从模拟启动起关闭 GNSS 融合并将模拟高度参考设为气压计，结束后恢复原参数文件；不沿用 GPS 高度参考。无这些选项不写参数。预检主题读取期间继续处理传感器；OpenCV 默认 1 线程，可用 --opencv-threads 显式选择。该工具继续使用合成 VIO/深度/Tag，不运行 OpenVINS，不连接实机。--acceleration-feedforward 是独立对照选项，未作为默认验收路线。
