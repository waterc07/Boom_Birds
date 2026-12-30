# 感知包

> **迁移期说明（2026-12-29，D-108）**：本模块的旧 Python 实现保留为迁移基线；上位机 C++20 重写目标在 [onboard/](../../../../onboard/README.md)（当前 PARTIAL，速度控制主线/TMF/会话/自研仿真回放/下视 Tag 等子集已迁，详见 [交付说明](../../../../docs/REFACTOR_DELIVERY.md) 与 [迁移映射](../../../../onboard/docs/MIGRATION.md)）。本轮未切换正式部署、未删除旧代码。

## 快速了解内部架构

本包将相机、飞控 IMU 和 VIO 数据适配为项目使用的 ROS 接口。`boom_birds_sensing/` 包含采集、时间戳、深度发布、位姿适配和下视平台观测；`cpp/` 包含原生辅助实现，`config/` 保存感知配置，`test/` 保存测试。

典型数据流：同帧双目 → 原图发布并送往 OpenVINS，同时送往 stereo_depth 计算深度；飞控 IMU 经 MAVROS 适配后送往 OpenVINS；VIO 输出再经位姿适配供规划和控制使用。主要文件职责见下表。


导航主线将同帧双目和飞控 IMU 输入 OpenVINS；同一对图像也用于独立计算稠密深度。硬件入口和配置见 [bringup](../boom_birds_bringup/README.md)，算法与标定见 [stereo_depth](../stereo_depth/README.md)。

原点重合只确定 p_I_B_m=[0,0,0]。当前 raw HIGHRES_IMU 先转为门控输入 FLU，ImuGate.accept 再转回项目 FRD；/boom_birds/imu 最终为 FRD。控制 body 为 FLU，故中心假设的 R_I_B=diag(1,-1,-1)，不是单位阵。必须标注非测量并保留未验证状态；不能自动替换原始 T_I_B=null。候选与默认选择的区别见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)。

Gazebo 感知 session 使用原生 FLU 模拟 IMU，以及同源生成的双目 NPZ／Kalibr chain；该独立档位不使用本节实机 FRD 标定。输入、录包与回放命令见[受控感知 session](../boom_birds_sim/README.md#受控感知-session)。

## 入口与实现

pose_adapter 的 `odom_body` 使用 ROS Odometry 约定：pose 在世界系，线/角速度在 child_frame_id 指定的机体 FLU；`odom_ego` 的线速度保留世界系供 EGO 使用。控制消费者读取 `odom_body` 后需旋转线速度，不能与 `odom_ego` 的 twist 混用。

| 文件 | 职责 |
| --- | --- |
| `stereo_capture.py`、`stereo_source.py` | 采集/回放、单次相机打开、同帧拆分、时间戳与按订阅需求发布 |
| `shared_stereo_depth.py` | 同进程采集与深度入口；解码后的左右数组直接交付深度线程 |
| `depth_core.py`、`depth_node.py` | 算法适配与 ROS 发布；无点云需求时只生成 Z |
| `camera_geometry.py` | 标定与 CameraInfo 几何校验、内参缩放、原图尺寸与缩放 |
| `frame_worker.py` | 单槽最新帧、限频与退出；平台观测异常后继续，深度异常后停止并上报 |
| `mavros_imu_node.py`、`pose_adapter.py` | 飞控 IMU 门控上行与 VIO 位姿适配 |
| `platform_observation.py`、`platform_observation_node.py` | 下视板检测与 ROS 观测 |

原图缩放使用 `camera_geometry.py`，图像线程使用 `frame_worker.py`；合成板图渲染位于独立回放工具。

ROS 双目 `mode=replay` 按 `replay_fps` 生成时间戳并控制读帧节奏，`rate_hz` 限制发布频率。独立 `ReplayFrameSource.nextFrame()` 仍按调用取帧。

## 已选开发配置

当前标定选择、部署记录和未验收项只维护在 [STATUS](../../../../docs/STATUS.md#当前配置与标定)。WSL 与 Pi 的路径不同，不复制另一台机器的绝对路径。

~~~bash
# WSL 双目。单目对照使用同目录 calibration.mono.env
source /home/waterc/workspace/Boom_Birds/hardware/calibration/vio/current-vio/calibration.env

# Pi：先加载对应 release 的 ROS/安装环境，再加载选择
# source /home/gmaster/boombirds/current/activate.sh
# source /home/gmaster/boombirds/hardware/current-vio/calibration.env

printf '%s\n' "$BB_VIO_CONFIG" "$BB_CALIBRATION"
readlink -f "$BB_VIO_CONFIG"
readlink -f "$BB_CALIBRATION"
sha256sum "$BB_VIO_CONFIG" "$BB_CALIBRATION"
~~~

`BB_VIO_CONFIG` 与 `BB_CALIBRATION` 必须来自同一选定批次。独立深度 CLI 未显式传参时使用模块默认 NPZ，不自动读取这两个环境变量；显式使用 `--calibration "$BB_CALIBRATION"` 才选择该批次。

默认配置选择、Pi 部署与验收分别见 [STATUS 状态表](../../../../docs/STATUS.md#实现默认入口部署与验收)；目录名含 stereo 不表示估计器已启用双目。双目开发须显式选择 max_cameras=2、use_stereo=true 的 estimator 和双目 chain，并核对两目方向、内参与时间偏移；不能直接复用 10-21 旧方向测试配置接入转正图像。

环境读取和 hash 一致只证明配置文件选择。启动节点后还须核对实际加载的 estimator/chain、内参缩放、时间偏移以及深度 NPZ；各入口的参数见 [bringup](../boom_birds_bringup/README.md)。无 T_I_B 时不能用 pending 文件作为完整控制外参。外参读取兼容 OpenCV 的 `%YAML:1.0` 文件头；正文仍按 YAML 和外参矩阵约束校验，`T_I_B: null` 仍被拒绝。

共享采集/深度由 `shared_stereo_depth` 启动：同一解码数组交付有界深度线程，同时发布两目 Image/CameraInfo。转正方向、左右身份和采集时间戳保持一致；几何由所选 NPZ 与 VIO chain 决定。导航与 Tag launch 的选择见 [bringup](../boom_birds_bringup/README.md#双目-vio-与启动配置)。

自有采集 launch 使用 `track_frequency=0` 关闭 OpenVINS 二次限频；独立入口的正数配置继续限频，重复/倒退图像戳拒绝。线程参数名为 `multi_threading_subs`、`multi_threading_pubs`，不使用 `use_` 前缀；需要配套重建 OpenVINS 程序和动态库。

三项基础 Tag 任务默认 basic 档显式开启双目极线检查，并使用 20 个长期地标；图像/标定输入仍按本节核对。configured、balanced 和独立 OpenVINS 默认不随此入口改变。

## OpenVINS 初始化与视觉更新状态

basic 使用 `init_wait_for_motion=false`、`try_zupt=false`、`init_window_time=6.0`，先等待完整连续的 IMU 初始化窗口，从静止完成惯性初始化后进入正常双目更新。该开关默认 true；configured/balanced 沿用原文件。只有实际接受的视觉更新才能刷新就绪时间；不把初始化、ZUPT 或纯惯性传播视为视觉就绪。

以下接口由 ROS2 OpenVINS 发布，默认命名空间为 /ov_msckf：

| 话题 | 条件与用途 |
| --- | --- |
| state_poseimu、state_odomimu | 状态初始化后输出估计值和协方差，包括静止零速更新与纯惯性传播；只用于诊断，不接地图、规划或控制 |
| poseimu、odomimu、pathimu | 至少有实际通过 MSCKF/SLAM 更新的特征，且最近更新未过期；原 pose_adapter 仍订阅 odomimu |
| status | IMU 回调驱动，最多 5 Hz；JSON 含 state_initialized、zero_velocity_update、visual_tracking_ready、visual_update_count、last_visual_feature_count、last_visual_update_stamp_s、stamp_ns |

ROS 参数 visual_update_timeout_s 默认 0.5 s，须为正有限值。零特征更新不刷新门限；没有 IMU 时 status 也停止，接收端还须检查 stamp_ns/话题接收年龄。visual_tracking_ready 只说明近期有视觉更新，不证明米制尺度、漂移、外参、导航或飞行许可。

双目静止更新使用的长期地标预算由所选配置决定；Tag 的 balanced 档覆盖 `max_slam=20`，configured 仍沿用 YAML。长期地标观测须实际通过视觉更新，不用零速或纯惯性传播刷新新鲜度。配置与限制见[bringup](../boom_birds_bringup/README.md#双目静止更新与长期地标)。

显式离线候选 `stereo_geometry_check` 在时间跟踪之后拒绝不满足标定极线约束的左右同 ID 观测，默认关闭；参数、支持条件与限制见 [bringup](../boom_birds_bringup/README.md#双目跟踪极线检查候选)。该检查不刷新视觉时间，只有实际接受的视觉约束才计入 visual_update_count。

诊断 ROS 参数 `camera_diagnostics` 默认 false。开启后，`status.camera_diagnostics` 增加最近完成相机帧的时间、阶段、各目当前跟踪 ID 数、跨目去重数，以及 MSCKF 候选、短轨迹/三角化/精化/卡方拒绝数、接受约束数和累计值。`msckf_state_update_applied` 单独标记实际调用 EKFUpdate；接受约束不等于应用了状态更新。`last_visual_feature_count` 仍是上次成功视觉更新的接受数，不是当前跟踪数。诊断不改变视觉就绪或输出门控；需重建 OpenVINS 并核对实际加载库。相机处理停止时最近帧诊断会冻结，接收端须检查相机帧时间与计数。

ROS2 run_subscribe_msckf 默认 graceful_shutdown=true：关闭后台图像发布，保留订阅线程配置。启用 `multi_threading_subs` 时，有相机帧才派发更新线程，下一次 IMU 传播前等更新结束。退出时等更新和初始化线程结束，再释放发布者并关闭 ROS context。处理时延和 Pi 共载需在该模式下实测；显式关闭此模式的异步退出尚未验收。

传播与零速更新要求真实 IMU 覆盖请求区间的起止边界，区间内相邻采样间隔不得超过 100 ms；缺少边界或内部缺样时记录原因并拒绝更新，保留状态时间、协方差与克隆。高频预测同样拒绝未覆盖区间，不向最后一条采样之外外推；终点恰好等于最后一条真实采样时正常使用该采样。此处理不补齐丢失的 IMU，也不解除视觉更新和输入年龄门控。

## 连续 VIO 数据采集准备

本节用于下一轮传感器验证，不启动控制或解锁。真实设备开始前重新核对部署版本、动态库、选定标定和设备路径；10-19 隔离脚本固定了旧证据目录和静止条件，不能直接复用为运动采集入口，也不覆盖旧会话。

- 操作员确认已拆桨、飞控 USB 供电且未解锁；固定相机与飞控的相对安装，线缆留出活动余量。相机朝向有纹理、照明均匀的静态场景，避开反光、纯白墙和人员遮挡。
- 地面标出 A/B 两点，量取并记录距离与机体朝向；现场具备受控移动条件时，等待输入连续、初始化和采集就绪提示，再缓慢平移、短暂停留并返回 A 点。运动段与静止段分别记时，不通过只移动棋盘格代替整机运动。仅能静止时不执行移动。
- 每轮新建会话，先核算 RAM 可用容量并设置容量/时长退出条件。图像、CameraInfo、IMU、时间同步诊断、VIO status、导航输出和诊断输出分别记录；原始 header 与接收时间同时保留，保存配置、源码/运行库散列及运动事件。
- 观察实际视觉更新计数、导航输出、有效 IMU 连续性和消息年龄。零视觉更新的静止状态输出不能作为有效 VIO，也不能作为全链算力验收负载。沿用输入中断、时间同步与写盘错误门控，不为完成采集放宽阈值。
- 结束先停止输入，等待录盘关闭和遥测间隔恢复回读；再把 RAM 数据复制到持久存储，逐文件 SHA256 对比、SQLite integrity 检查并完成落盘。确认复制校验通过前保留 RAM 原件，完成前不关机或拔电；记录最终未解锁、设备释放与进程退出结果。

第一轮只验证输入连续性和有效视觉更新；独立尺度、方向、漂移与回零误差在全链预算通过后评价。1800 s 共载长测采用另行核算的记录策略，不能把短时 RAM 全量录盘方案直接延长。

## 飞控 IMU 时间门控

`mavros_imu_node` 只使用目标飞控的完整 `HIGHRES_IMU` 采样，时间戳由 PX4 boot 时间和 MAVROS 偏移映射。频率请求收到 ACK 后仍须检查实际采样频率。UART 预算核算见 [遥测预算](../../tools/README.md#遥测预算离线核算)。

- IMU 入口默认 `hold_last_sync_on_rtt=true`：单次 RTT 超过 50 ms 时丢弃该同步样本（2026-11-10 由 20 ms 松绑），已收敛映射最多保留到最后一次合格同步后的 1.5 s；异常样本不更新偏移或延长有效期。失联、飞控重启、ROS 时钟跳变、过期或偏移未收敛仍阻断输出；映射过期后须重新收敛。控制姿态同步行为见[控制包](../boom_birds_control/README.md#配置)。
- MAVROS 时钟滤波与 IMU 配置均等待 500 个合格同步样本。IMU 的 `preserve_convergence_on_rtt=true` 仅保留未过期的累计预热进度；超 RTT 样本仍丢弃，不刷新偏移或 1.5 s 有效期，未达到所选样本数不出 IMU；默认 500，fast_start 显式采用 50。
- `pose_adapter` 的 body/ego 里程计每个源时间戳只发布一次，保留源采样时间；相机位姿仍独立按深度帧配对。生产者变化、回跳与重置保护保留。
- `max_future_wait_s` 默认为 0.02，允许范围 0～0.02 s。映射时间略晚于接收时刻的 IMU 可在最多 64 条的队列中等待，由 5 ms 定时器重检；等待预算另加ROS 回调调度延迟；不改采样时间戳。到期仍在未来的样本按原门控拒绝，0 可关闭等待。该等待不证明时钟映射精度或相机—IMU时间标定通过。
- `/boom_birds/imu/mavlink_status` 包含 `imu_received`、`imu_sensor_rate_hz`、`imu_published`、`imu_rejection_counts`、`sync_rejection_counts`、`last_imu_age_s`、`last_good_sync_age_s`、`imu_future_buffered` 和 `imu_pending`。原始有效采样的频率按最近最多 200 条 PX4 采样时间计算；同步、心跳准入和接收节点调度仍须单独核验。


## 标定与回放工具

mavros_imu_node 的 SIGINT/SIGTERM 仅设置停止标志；当前回调结束后再清理执行器、节点和 ROS context，避免在 DDS take_message 内抛出 KeyboardInterrupt。

相机—IMU标定、静止 IMU 噪声采集与分析见 [VIO 标定工具](../../tools/vio_calibration/README.md)。图像清单、rosbag 与 MAVLink 离线回放见 [传感器回放工具](../../tools/sensor_replay/README.md)。这些工具不随感知运行包安装。

## 验证

在主工程根构建后执行 `bash companion/ros2_ws/tools/check_offline.sh`；非默认构建前缀须设置对应 `BUILD_BASE`、`INSTALL_BASE` 和 `OV_INSTALL`。该检查不连接设备，不验收真实 VIO、Pi 全链负载或飞行。当前结果见 [STATUS](../../../../docs/STATUS.md)。

深度实验参数（定点映射、缓冲、LUT/native、Census、位姿先验、ELAS/RKNN）和分档回放见 [深度实验与回放说明](../../tools/depth_benchmark/README.md)。实验参数默认关闭，实机主线配置未切换。


## 采集时间戳实现与边界

`stereo_source` 的 `v4l2`/`replay` 模式已将「取帧 + 驱动时间戳判定 + 同帧左右共享 +
ROS 时域映射」接入左右图与 CameraInfo 发布路径，脱机回放测试通过。
**真实曝光时刻及与飞控 IMU 的同步未经验证**：记录帧的 `capture.json` 写的是
`host save time, not exposure time`；驱动时间戳与曝光中点的偏差还需用真实数据标定。

真实相机采集时间戳的来源是 V4L2 `VIDIOC_DQBUF` 返回的 `v4l2_buffer.timestamp`。
`camera_timestamp.py` 提供：

- `CameraTimestampSource`：直接 ioctl 取帧，返回**驱动时域**时间戳；
  只接受可核实时域（`MONOTONIC` 直接用；`REALTIME` 需显式允许并检查偏移不确定度；
  其它一律 `CameraTimestampError`）。
- `StereoFrameClock` / `decodeStitched`：一个拼接帧只取一个时间戳；拼接格式沿用现有
  采集链（**一整幅拼接 MJPEG**，解码后按宽度对半切，与 `depth_preview.py` 一致），
  **左右共享同一个 `capture_ros_s`**；驱动时间戳或映射后时间不递增即报错。
- `probeV4l2()` / CLI：部署前核验设备与时间戳能力。

结构体布局按 64 位 Linux 的 `struct v4l2_buffer`（88 字节）实现，
字段偏移由编译期 `offsetof()` 在测试中核对（`test_camera_timestamp.py`），
不靠记忆写偏移。

```bash
# 只读探测设备能力（不排队缓冲）
python3 -m boom_birds_sensing.camera_timestamp --probe --device /dev/video0
# 抓几帧观察时间戳时域与 payload
python3 -m boom_birds_sensing.camera_timestamp --device /dev/video0 --size 2560x960 --frames 5
# 退出码 0 = TIMESTAMP_TRACEABLE，1 = 时域不可用/未完成，2 = 参数缺失
```

旧的独立 `depth_preview.py` 使用 `cv2.VideoCapture.read()`，不能提供本链路要求的
V4L2 采集时间戳；真实 ROS 发布应使用 `stereo_source` 的 `v4l2` 模式，并在设备上
先通过时间戳时域核验。硬件验收范围见 [STATUS](../../../../docs/STATUS.md)。



## 双目 ROS 发布与回放

stereo_source 或 shared_stereo_depth 统一持有相机；其他节点只订阅。同帧左右图与各自 CameraInfo 共用采集时间戳。旧混合 /boom_birds/stereo/camera_info 默认关闭，仅供显式启用的兼容订阅者使用。

内参随图像尺寸缩放，物理基线不缩放；右目 P[0][3] = -fx_scaled·B。缩放不是重新标定，跨分辨率复用须核对实际成像模式。原图方向与标定必须成套转换，接口见[运行库](../stereo_depth/README.md#数据接口)。

~~~bash
source companion/ros2_ws/tools/activate_python_env.sh
source /home/waterc/workspace/Boom_Birds/.build/ros2/install/setup.bash
ros2 launch boom_birds_bringup stereo_camera.launch.py mode:=replay
~~~

frames_dir、尺寸、标定及话题参数见 [stereo_camera.yaml](config/stereo_camera.yaml)。replay 不打开相机；真实 v4l2 模式须另行核对设备号、像素格式和时间戳时域。旧记录帧只有保存时间时，不作为曝光同步证据。OpenVINS 的默认话题与项目话题不同，须在 estimator/chain 中显式对应。

MAVROS 是唯一 FCU 连接；IMU 节点不接受旧 connection/baud，端口由 MAVROS fcu_url 管理。vio_source 与真实 IMU 节点不得同时发布 /boom_birds/imu。 实机串口配置见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)；旁路测试采集器也须显式选择实际 baud，不能沿用旧脚本默认值。

## 独立 AprilTag 任务输入

> 历史记录（2026-12-14 停用）。下段参数和话题已移除。
>
> `publish_rectified_left` 为定距悬停入口单独启用，在 `<depth_topic>/left_rect` 发布与主深度和 CameraInfo 同时间戳、同光学系及同像素尺寸的左图，默认编码为 `mono8`。Task 4 在原始彩色双目输入上启用 `rectified_left_color`，输出 `bgr8` 校正左图。前视检测节点按采集时间戳严格配对三路数据。

[无 EGO 任务](../boom_birds_bringup/README.md#独立-apriltag-飞行任务)的 VIO 入口使用前视双目＋IMU 运行 VIO，并计算 32FC1 米制深度供前向走廊检查；不生成地图或 XYZ 点云。下视图像可由外部驱动提供，或显式选择 downward_input:=v4l2；platform_observation_node 只订阅图像。任务将完整 Tag／局部特征与同采样时域的 odom_body、Range 配对，保留原时间；相机/IMU标定与默认导航入口不变。

任务 1 的 PX4 本地估计候选使用飞控本地位姿配对下视 Tag／特征与测距，停用前视双目、深度与 OpenVINS。见 [入口说明](../boom_birds_bringup/README.md#任务-1-px4-本地估计入口)。

板检测在 PnP 前排除边长小于 min_edge_px 的已知标记，再检查 min_tags；quality.ignored_small_ids 保留被排除的 ID。未改变重投影或平面歧义门限。多尺度板需要在相机视场内保持至少一个满足尺寸门限的完整标记。


### 实机待测打印板

约定板为 A4 210 × 297 mm，tag36h11 ID 7，黑框 70 × 70 mm（不含白边），四边至少留 8.75 mm 白边。使用[已有 SVG](../../../../docs/assets/tag36h11-id7-black70mm-a4.svg)；几何片段为 [tag_validation_a4_70mm.yaml](config/tag_boards/tag_validation_a4_70mm.yaml)。旧 A3 多码候选已撤回，不作为本轮打印配置。

仓库根运行 python3 companion/ros2_ws/tools/generate_tag_board_print.py --out 新目录，生成 A4 PDF、预览和清单。工具需 ReportLab、PyYAML、NumPy、OpenCV；PDF 依赖仅放工具环境。打印选择“实际大小/100%”，关闭适应页面，打印后量黑框和 100 mm 标尺。片段只能将 board 合入实测完整 profile，不能直接作为 tag_config_file；hardware_verified=false 保留到实测。

### 下视与测距输入

独立任务 launch 支持下列参数；默认 dry-run，不代表真实传感器已经核验。

- downward_input:=external（默认）：已有驱动发布 /boom_birds/downward/image。
- downward_input:=v4l2 downward_device:=/dev/v4l/by-id/实际设备：启动 downward_source；设备必须显式指定并与前视设备不同。支持 MJPG、YUYV、GREY 和 IMX219 pRAA RAW10；默认 30 fps 采集、最高 20 Hz 发布。不切半、不旋转；默认使用 profile 原尺寸。若显式填写 native_config_file，只允许 1/4～1 倍的等比例软件缩图，工作 K 必须等于原生 K 按同一比例缩放，D 不变。Image/CameraInfo 同步使用工作尺寸和内参。Image/CameraInfo 保留 V4L2 采样时间；拒绝过期、时钟跳变和时间不确定度超限。真实曝光偏移仍须测量。
- range_input:=mavros（默认）：启动 mavros_range_node，读取原始 DISTANCE_SENSOR。range_sensor_id 默认 -1，仅报告候选，不发布 Range；实测选定 ID 后填写。只接收所选 system/component、下向 orientation=25、有效量程/质量和已收敛的 TIMESYNC；使用飞控 boot 采样时间。节点只请求消息频率，不发解锁或模式命令。 测距桥仅在未来时间戳样本等待发布时启用 5 ms 轮询；空队列、断链或同步失效时停用，原采样时间和过期检查不变。
- range_input:=external：外部提供 sensor_msgs/Range；必须使用原采样时间、range_sensor 帧、真实 min/max 和斜距，不能用收到时间代替。

观察 /boom_birds/downward/status 与 /boom_birds/platform/range_status。采集与解码通过单槽 LatestFrameWorker 分开；积压时替换待解码旧帧，解码前后检查 150 ms 年龄。超龄帧丢弃并计数，格式/时钟等错误停止出图；不会给旧帧改时间戳。实际设备格式、测距 ID、相机/测距安装外参和飞控消息支持须拆桨核验。

10-27 已将 CSI IMX219 的 media 配置、pRAA 解码和驱动时间戳接入 downward_source。原生模式允许 1640×1232（crop (8,8)/3280×2464）或 1920×1080（crop (688,700)/1920×1080），格式为 SRGGB10_1X10；驱动读回尺寸及裁剪必须匹配。1920×1080 须使用对应裁剪内参，不能沿用 1640×1232 的 K；不使用旧标定工具的管道读完时刻。media_device 的编号可能在重启后变化；以 rp1-cfe 的 IMX219/csi2 拓扑及 rp1-cfe-csi2_ch0 路由为准，不能固定假设 /dev/media0 或 /dev/media2。启动前拒绝设备占用、翻转或测试图，关闭时恢复媒体格式和链路。真实曝光中点偏移仍未验证。

RAW10 可显式配置 raw10_native_library，加载包含 bb_unpack_raw10 的 libstereo_depth_kernels.so；缺文件或 ABI 时拒绝启动，不自动退回。该路径保留相同 10 位解包、黑电平/gamma LUT 和 Bayer 转灰度，输出与 NumPy 参考逐像素比较。opencv_threads 默认 1。上述两种传感器模式以外的尺寸及非等比软件缩图不支持。

局部特征跟踪对同一图像尺寸和 K/D 缓存去畸变映射，使用固定点映射与线性插值；尺寸或 K/D 变化时重建。像素仍采用原 K、原尺寸和黑色边界，不裁剪、不重新定义主点。跟踪丢失只清空身份/特征状态，不清空相机映射。 角点搜索仅计算原 mask 非零包围框外扩 4 px 的区域，保留默认 Sobel/block/NMS 邻域，输出还原为全图坐标后进行原来的亚像素精化。Tag 解码仍使用完整工作图像。

原生相机配置和工作相机配置可以独立于带板布局/外参的 tag_config_file。相机源的配置只描述真实采集/内参，不因此将板外参或实机控制设为已验证。当前 Pi 真正 Tag 捕获和整栈共载状态见 STATUS；暗画面或没有有效 ID 不能计为视觉验收通过。

### 完整 Tag 到局部特征

platform_observation_node 的 `feature_tracking_enabled` 默认 false。Tag launch 在旧姿态路线和任务 1 PX4 本地估计入口启用特征跟踪。完整板观测仍走原严格 PnP 门限；局部观测单独发布到 /boom_birds/platform/feature_observation，类型为 board_local_features_v1 的 JSON，不伪造有效 BoardObservation。

完整解码在捕获区间播种中心区域角点；图像先去畸变，双向 LK、RANSAC 和空间分布检查维护固定 3D/2D 点对应，不自动补点或更新身份时间。任务端用多点 IPPE PnP，并以同采样测距、姿态和安装外参检查候选解。Tag 边框消失可继续使用合格局部点；身份、测距、采样、几何或特征失效立即撤销下降。接口和限制见[局部特征说明](../../../../docs/PLATFORM_FEATURE_TRACKING.md)。


### 下视时间戳拒绝与停源

`downward_source` 对单帧 `downward_clock_uncertainty` 拒绝发布并累加 `dropped_uncertain`，下一帧仍按原不确定度和新鲜度门限检查。单次调度延迟不再终止解码 worker。默认遇到 ROS 时钟跳变时停源。任务 1 的 `land` 入口启用 `recover_ros_clock`，丢弃跨时钟代次的帧后使用新映射。MAVROS 测距遇到对时跳变会清空待发队列，等待 TIMESYNC 重新收敛。

### Tag 检测候选参数

Tag profile 可选 detector.corner_refinement_window_px（整数 1～7，默认 5）及 detector.image_preprocessing（none 默认，或 percentile）。未知字段拒绝加载。percentile 对 uint8 图像的稀疏采样估计 1%/99.5% 分位并映射灰度；跨度不足 8 时保持原图，不改变尺寸、K、质量门限或 PnP 歧义检查。RAW10 路径已包含 gamma 与 RGGB 解马赛克，不应再次解马赛克。

pose_adapter 和 mavros_range_node 使用 Python SIGINT/SIGTERM 退出路径，先停止 spin 并销毁节点，再关闭 ROS context，避免信号异步关闭 context 与订阅取样并发。其他运行错误仍抛出。当前构建、设备与验收状态见[状态表](../../../../docs/STATUS.md#实现默认入口部署与验收)。


## 执行需求深度裁剪

深度节点参数：

| 参数 | 默认值 | 语义 |
| --- | --- | --- |
| `roi_demand_topic` | 空 | 空值全幅；非空订阅 `geometry_msgs/PolygonStamped` |
| `roi_margin_fraction` | `0.5` | 投影包围框的半宽、半高各乘 `1+margin`；中心不变 |
| `roi_timeout_s` | `0.1` | 包络采样戳相对图像、单调接收年龄的上限；未来戳拒绝 |

需求点以米表示，位于 `frame_id` 指定的校正左目光学系。`polygon.points` 是完整执行包络的 8～256 个边界顶点，包含近场、制动段及所需机体尺寸；不是二维图像多边形，也不能只传远端截面或 VIO 特征点。生产者负责提供覆盖整段路径的包络；节点不从角点推断未声明的运动。

包络缺失、空值、错帧、非递增、过期、含相机后方点或加余量后越出视场时，全幅计算并报告原因；回退全幅不授予运动许可。匹配前裁切，保留搜索边界；输出图尺寸、CameraInfo、采样时间与米制 XYZ 坐标不变，ROI 外 NaN/valid=false，不清除未知空间。VIO 继续使用完整左右图。当前只接 SGBM，不接 Census、ELAS 或 RKNN。

`<depth_topic>/roi_status` 为每帧 JSON：`stamp_ns`、`frame_id`、`bounds`、`reason`、`roi_area_fraction`、`match_area_fraction`。比例按匹配图计算，非发布缩放尺寸，也不是性能验收。

Tag 候选生产者及显式开启方法见[bringup](../boom_birds_bringup/README.md#执行需求深度裁剪候选)。实现、默认入口、Pi 部署与验收见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)。


任务 1 首飞候选保留原 Tag 几何与未验收标记，通过独立 flight_trial 记录取得本次使用许可，不声明新增标定或安装测量通过。地面输出 valid=false 的新鲜检测消息仍表示图像链路在工作；空中的 Tag 身份、重投影、配对和时效检查不变。近地测距量程处理由任务节点按阶段判断，传感器入口不伪造有效距离。

IMX219 的 `media_device` 可设为 `auto`：扫描 media 控制器，要求指定传感器实体存在，且 `rp1-cfe-csi2_ch0` 对应指定采集 device；仅唯一匹配才配置，不依赖重启后 `/dev/mediaN` 编号。显式路径仍按原方式核验。裁切、翻转、像素格式与原配置恢复检查不变。

`platform_observation_node.max_processing_rate_hz` 默认 0（不限频），允许 0～30 Hz；`process_latest_only=true` 时在单槽 worker 中限频，不积压旧图像，不修改采样时间。basic 的下视原始图像 20 Hz、检测 10 Hz，分别控制相机链路心跳和检测负载。

OpenVINS ROS 2 的 IMU 订阅缓存为 200 条，图像订阅保留原配置。缓存用于保留短时处理阻塞期间的 IMU 序列；传播器的 100 ms 缺口保护、原采样时间和下游 VIO 新鲜度检查不变。下视原始图像订阅只留最新 1 帧，避免相机心跳与检测 worker 读取排队旧图像。

`mavros_config_node` 的 `timesync_rate_hz` 默认 10（允许 1～50），`convergence_samples` 默认 500（允许整数 50～500）。快速候选显式选择 20/50，并同步覆盖 IMU 的 converge_samples=50；不能只改其中一端。样本依然必须满足 50 ms RTT（2026-11-10 由 20 ms 松绑）和原偏差检查，不放行高延迟样本。

mavros_observation_relay 是只读 rclcpp 节点，将 /uas1/mavlink_source 中 framing_status=1 且 ID 为 0、1、30、32、77、230、245、331、436、253 的消息原样转发到 /boom_birds/mavros/control_observations；保留 header、载荷、ACK 和 reset_counter，不发送飞控命令。30/32/230 分别输出到该话题的 /latest_30、/latest_32、/latest_230，接收深度 1；其余状态、ACK 和重置消息保留独立队列，避免高频状态积压延迟新反馈。仅快速候选启用，input_topic/output_topic 可覆盖。

快速入口的 IMU raw_topic 为 /boom_birds/mavros/control_observations/sensor_105，测距 raw_topic 为同前缀的 /sensor_132。原生 relay 保留原帧、时间戳和队列深度 1000，只按消息 ID 分流；不合并 IMU 样本。其他入口仍订阅 /uas1/mavlink_source。
