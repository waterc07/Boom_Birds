# 控制、会话与平台降落

> **迁移期说明（2026-12-29，D-108）**：本模块的旧 Python 实现保留为迁移基线；上位机 C++20 重写目标在 [onboard/](../../../../onboard/README.md)（当前 PARTIAL，速度控制主线/TMF/会话/自研仿真回放/下视 Tag 等子集已迁，详见 [交付说明](../../../../docs/REFACTOR_DELIVERY.md) 与 [迁移映射](../../../../onboard/docs/MIGRATION.md)）。本轮未切换正式部署、未删除旧代码。

## 快速了解内部架构

本包承接任务或规划请求，处理控制会话、反馈与飞控接口。`boom_birds_control/` 中，`control_protocol.py` 定义会话协议，`px4_interface_node.py` 组织控制出口，`mavros_backend.py` 对接 MAVROS，`attitude_control.py` 与 `velocity_guidance.py` 实现控制计算；`platform_*` 负责平台降落相关引导和执行。`config/` 为配置，`test/` 为回归测试。

典型关系：任务/规划命令 + 感知与飞控反馈 → 会话及有效性检查 → 控制计算 → MAVROS 高层 setpoint → PX4。实现、默认入口和验收状态见 [STATUS](../../../../docs/STATUS.md#实现默认入口部署与验收)。


平台速度降落默认关闭，仅允许测试配置、dry-run 或已核验的本机 SIH。真实入口仍缺硬件速度控制确认适配器。三个使用姿态控制并在近地交给 PX4 Land 的 AprilTag 起降/往返任务见 [bringup](../boom_birds_bringup/README.md#独立-apriltag-飞行任务)。姿态控制实机准备见 [bringup](../boom_birds_bringup/README.md)。

往返导航沿用 OpenVINS（同帧双目＋飞控 IMU）与现有控制链。降落时检测下视板，由 Companion 生成 NED 速度和偏航角速度参考，PX4 执行速度闭环。原点起飞仍由现有 VIO 路线完成；原点降落和返航到板附近后的降落使用同一流程。新增引导器的可选 takeoff 路径保留 VIO，达到高度后停在 TAKEOFF_HOLD；尚未实现从该路径自动反向交接到导航。

[航点入口](../../flight/README.md#机载航点计算)复用 MavrosPx4Backend 的 companion_attitude 出口，独占原始姿态话题。verify_only 模式只核验 thrust_scaling，不改参数。默认忽略三个角速度字段，传入 yawRateFlu 时启用机体 FLU 的 Z 轴角速度。

## 实现位置

- `platform_model.py`：板观测与配置校验；`platform_landing.py`：引导状态机。
- `platform_executor.py`：输出所有权、计算释放、有界历史和分段记录。
- `platform_bridge.py`：ROS 输入与状态发布；`platform_sih_feedback.py`：本机 SIH 回读。

## 配置

`px4_interface_node` 与 `lifecycle_node` 的 `diagnostic_rate_hz` 默认 5 Hz，只限制可读 JSON 状态；关键状态变化同周期发布。控制、任务状态机和结构化 `ExecutionStatus` 的周期不变。

MAVROS `companion_attitude` 请求 ATTITUDE 20 Hz、LOCAL_POSITION_NED 2 Hz，EXTENDED_SYS_STATE、CURRENT_MODE、ODOMETRY 各 1 Hz；HIGHRES_IMU 由感知节点另请求 50 Hz。已核验本机 SIH 进程且 FCU URL 两端均为回环地址时，姿态路线将 ATTITUDE、LOCAL_POSITION_NED 改为 50 Hz，供模拟反馈配对与真值源生成合成双目；不改变实机频率。`px4_position` 保留原请求频率。消息请求不等于实际接收频率；串口波特率和 PX4 `MAV_i_RATE` 必须另行核对，本节点不写 PX4 参数。

姿态路线拒绝 RTT >50 ms 的同步样本（2026-11-10 由 20 ms 松绑；实测 P95 27 ms、最大 75 ms）；已收敛映射可保留至最后一个合格样本后 1.5 s，超限样本不刷新偏移或有效期。映射过期、飞控重启、ROS 时钟跳变仍须重新收敛。映射后稍处于未来的姿态/位置观测及速度路线的 ESTIMATOR_STATUS 最多等待 20 ms，再按原采样时间和年龄限制检查；不提前用于配对。等待队列为空时取消轮询定时器，有待处理样本时才唤醒。

测试配置：[boom_birds_sim/config/platform_landing_test.yaml](../boom_birds_sim/config/platform_landing_test.yaml)，必须显式使用 `test_only=true` 或 CLI 的 `--test-only`。参数均为合成值，不作为实测值。现有 VIO 起飞高度仍在 [config/runtime.yaml](config/runtime.yaml)；新引导器和独立 SIH 起飞高度取本配置 takeoff_height_m。

| 配置 | 内容 |
| --- | --- |
| board | family、name、每个 Tag 的 ID/黑色外边框实测尺寸（m）/`T_platform_tag`、落点、目标朝向 |
| camera | 固定图像尺寸、K/D、`T_body_camera`；只接受 pinhole/radtan，4 或 5 项畸变 |
| range | `T_body_sensor`；本阶段只接受机体向下的传感器 +z 波束，计入安装平移和飞控倾角 |
| quality | 最少 Tag 数、最小边长（px）、最大重投影误差（px）、可区分两解的误差比 |
| guidance | P 增益、水平/上升/下降/flare 速度、变化率、新鲜度、位姿/测距跳变、对准窗、起飞高度、采集/交接/接地确认超时 |
| evidence | 内参、相机外参、板实测、采样时域、测距、PX4 速度估计及近地验证记录文件 |

改板布局、落点、朝向、起飞高度或场地门限只改配置。当前检测器只支持共面的 Tag，平台 z=0；布局中的 Tag 旋转只能绕平台 +z。尺寸量到印刷 Tag 的黑色外边框，不包含纸张白边。板内坐标按角点对应定义：Tag +x 指印刷图案右侧，+y 指上侧，+z 指板正面；实际打印图案的旋转须写入布局。

真实配置必须 `synthetic: false`、`hardware_verified: true` 且七类证据文件存在。随后控制入口仍会报 `hardware_velocity_confirmation_adapter_not_verified`，不会连接或开放平台控制。文件存在本身不证明标定正确；本阶段不填假标定解除闸门。

## 坐标与输入

姿态路线订阅 `/boom_birds/vio/odom_body`：pose 位于 `header.frame_id` 世界系，twist 位于 `child_frame_id` 机体 FLU。入口按同一消息姿态将线速度转为世界系，再交给位置控制器；不得把 body twist 直接用于世界系速度误差。转换不改消息、时间戳或反馈有效期。

`T_A_B` 把 B 系坐标变到 A 系。相机采用 OpenCV optical（右、下、前），body 为 FLU（前、左、上），平台 +z 指板正面，PX4 控制系为局部 NED。

项目 /boom_birds/imu 为 FRD。PoseAdapter 使用 T_W_B=T_W_I*T_I_B 输出控制所需 body FLU；零杆臂不代表单位旋转。当前 IMU 中心假设使用 R_I_B=diag(1,-1,-1)，从而把 body FLU 坐标映射到 IMU FRD。合成输入的跨节点检查见工具 check_body_frame_contract.py。

检测器先求 `T_camera_platform`，再算：

```text
T_body_platform = T_body_camera * T_camera_platform
落点误差（body） = T_body_platform * landing_point_platform
v_NED = R_NED_FRD(飞控 roll/pitch/yaw) * diag(1,-1,-1) * v_FLU
```

引导水平分量使用落点误差转到 NED 后的 x/y，不依赖 VIO/PX4 原点相同。平台 +x 和配置目标朝向经同一旋转生成偏航误差。测距从传感器 +z 波束转换到 NED，计入安装平移；平台视觉高度与测距高度必须一致，板法向须满足倾角门限。range_min/range_max 针对原始斜距。

观测输出含板名、机体相对位姿、采样时间、valid/reason、有效 ID、最小边长、重投影误差、两解比及质量字段。控制器再次核对 ID、质量、帧、时间与位姿。平面 PnP 的两解明显不同而重投影误差接近时拒绝；几何等价的两解不当作歧义。算法采用 [OpenCV IPPE](https://docs.opencv.org/4.12.0/d5/d1f/calib3d_solvePnP.html)，本机检测 API 验证版本为 OpenCV 4.6.0。

| ROS 接口 | 类型与时间 |
| --- | --- |
| /boom_birds/downward/image | sensor_msgs/Image；固定配置尺寸；header.stamp 必须为图像采样时间 |
| /boom_birds/platform/observation | std_msgs/String，BoardObservation JSON；stamp 保持 ROS 采样时域 |
| /boom_birds/platform/range | sensor_msgs/Range；header.frame_id=range_sensor；stamp 为测距采样时间 |
| /boom_birds/platform/request | std_msgs/String，`{"action":"land","session":"当前会话","yaw_offset_rad":可选}`；取消为 `{"action":"cancel"}`。`yaw_offset_rad` 是相对板 +x 的末段航向偏置（绝对值为 ±pi，只由任务侧在交接前给出），用于任务 2 的 180° 航向；不读取 VIO 世界系航向 |
| /boom_birds/platform/status | std_msgs/String，状态、原因、会话/token/序号、速度、下降许可、依赖/释放状态和测试标记 |

ROS 桥接保留采样年龄，将时间映射到主机单调时钟。回放使用原 header.stamp，不用 rosbag 写入时间或读取时间替代。驱动/录包时间可追溯不证明曝光时间、图像—IMU同步或传感器时延。

## 交接与近地处理

`NAVIGATION → ACQUIRE → PREPARE → ALIGN → DESCEND/FLARE → TOUCHDOWN → COMPLETE`。

- ACQUIRE 保留 VIO、IMU与双目依赖，连续不同采样的板/测距观测合格；导航保持当前位置与高度，停止转发规划轨迹。合格样本按"新的板观测 + 当拍新鲜有效测距"计数——图像与测距各自独立更新，不能要求两者在同一控制周期同时变化（否则异步传感器永远攒不满）；测距新鲜度、跳变、盲区与板/测距一致性仍逐拍检查。没有板或缺导航依赖则等待，采集超时转原生 Land。
- PREPARE 撤销旧导航指令，关闭姿态发布者后建立速度发布者。只发零速度。MAVROS 后端绑定交接 token，并拒绝旧姿态及非速度 mask 的目标。
- 确认要求同一飞控 epoch、新鲜速度估计、连续独立回读、有效序号及实际速度目标一致；OFFBOARD 回读或本地 send 成功均不足。本机 SIH 读取 offboard_control_mode、trajectory_setpoint、vehicle_control_mode 和 vehicle_local_position；位置入口、姿态入口须关闭，速度控制与 Offboard 须启用。PX4 的 yawspeed 会使 OCM.body_rate 为 true，不能把它误判为第二条姿态输出。
- 确认前 VIO 不得释放。确认后 release_compute 才可请求停止 VIO/双目；只有停止回读通过才置 released。失败保留诊断，不自动声称停止成功。ComputeResources 只管理调用者持有的子进程，不枚举或终止其它任务。
- 对准需要连续合格样本；失准、错误 ID、过期/未来观测、丢标、位姿/测距跳变或估计器失效立即撤销下降，零下降速度不受原下降变化率延迟。持续故障、失去速度确认、飞控 epoch 变化、退出 Offboard 或人工取消转原生 Land。计算释放后不自动回到 VIO。
- 近地设计交接：横向/航向已连续对准且高度达到配置 `touchdown_height_m` 时主动请求 PX4 原生 Land（本机 70 mm 测试板配置 0.35 m，留出 ±8 cm 对准容差下 Tag 仍在 640×480 视场的余量）。视觉/测距高度只用于发起交接，不用于判定接地；COMPLETE 仍需 PX4 landed 与 armed=false 回读。下降中失去有效 Tag 则立即停下降并在 `loss_land_timeout_s` 内有界重捕获，持续失效转原生 Land。
- 原生 Land 的请求成功不代表已落地。仿真报告另检查最终 landed/Disarmed；实机的光流/测距融合与后备 Land 能力仍待接机验证。

`Px4InterfaceNode` 参数 `platform_config_file` 默认为空，`platform_test_only=false`。任务编排参数 `platform_landing_enabled=false`。显式启用后，Mission LAND 和既有任务进入 LANDING 时改走平台采集；起飞/往返导航沿用原路线。任务编排收到平台接管状态后停止导航动作，状态丢失请求原生 Land。ROS 桥接、任务门控与发布者互斥已有脱机测试；受控导航输入加平台收尾的 ROS/MAVROS/SIH 已执行；完整 EGO/OpenVINS 任务尚未执行。

计算释放服务为 /boom_birds/compute/release（std_srvs/Trigger）。ComputeReleaseNode 由持有 VIO/双目子进程的调用者构造，接收同会话、有效 token 与新鲜的交接确认后才接受停止请求；未确认、错误会话或退出未完成均回报 false。该节点须在独立 executor 中运行，避免等待进程退出阻塞控制周期。既有 launch 未托管这些进程句柄，未注册管理节点时不会停止计算。

SIH 任务 launch 可传 platform_config_file；非空时向控制节点转发测试配置并开启任务平台门控。下视 Image/Range 输入须另行提供，不默认打开真实下视相机。默认空配置保留原流程。

生产传输仍为 MAVROS。独立 SIH 脚本使用仅回环的历史 MAVLink 测试后端，不作为生产传输迁移回 pymavlink。

本机 SIH 的速度回执读取可放到独立进程：`sih_feedback_probe.py` 读取 offboard_control_mode / trajectory_setpoint / vehicle_control_mode / vehicle_local_position 并写 JSON，控制进程在设置 `BB_SIH_FEEDBACK_FILE` 时只读该文件（`SihVelocityFeedback` 文件模式）。这是 TEST-ONLY 的负载隔离；回执的 token/epoch/序号/目标一致性检查不变。速度估计有效性只取本地位置估计，trajectory/OCM 过期只使回执不可用，不把可用的速度估计判成不可用。

## 执行脱机与回放

在仓库根：

```bash
source companion/ros2_ws/tools/platform_env.sh
BB_PLATFORM_PREFIX=/home/waterc/workspace/Boom_Birds-local/bb_build/platform-20261007/install \
  bash companion/ros2_ws/tools/check_platform_landing.sh /tmp/platform-offline-new

python3 -m tools.sensor_replay.platform_replay \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --manifest /path/to/frames.jsonl --test-only --out /tmp/platform-observations.jsonl

# 或 --bag /path/to/rosbag --topic /boom_birds/downward/image
# 支持 sensor_msgs/Image 和 CompressedImage。
python3 companion/ros2_ws/tools/run_platform_fake.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --out /tmp/platform-fake-new
```

frames.jsonl 每行仅包含 `{"stamp":123.45,"image":"frame.png"}`，图像路径相对清单目录。空输入、缺采样时间、配置不全和图像尺寸不符均不产生有效观测。回放输出为逐帧 JSONL，旁边的 summary.json 保存完整配置与配置 SHA256。

只启动图像观测节点：

```bash
ros2 launch boom_birds_bringup platform_observation.launch.py \
  config_file:=/absolute/path/platform.yaml test_only:=true
```

不启动相机、不启动飞控通信，也不发控制命令。图像由回放或已有下视采集节点提供。

## SIH

仅在无其它 PX4 实例时运行。入口核验启动环境与 PID，只连接 127.0.0.1；不写 PX4 参数、不连接硬件。

```bash
source companion/ros2_ws/tools/platform_env.sh
python3 companion/ros2_ws/tools/run_platform_sih.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --scenario return --out /tmp/platform-sih-return-new --allow-simulated-arming

bash companion/ros2_ws/tools/run_platform_sih_matrix.sh /tmp/platform-sih-matrix-new
```

输出目录必须是新的。矩阵包含 origin、return、tag_loss、range_jump、handoff_failure。默认由 PX4 真值渲染下视 Tag 图像，经过实际检测/PnP；测距和导航输入仍是合成值。独立脚本用 PX4 位置目标完成仿真起飞/外出/返回，再交接到平台速度目标；不运行 OpenVINS/EGO，也不证明姿态导航到平台速度的整段运动链。测试用 release receipt 没有实际 VIO/相机进程；真正子进程停止由脱机资源测试覆盖。

证据分开存储：回放图像/CDR/观测、模拟飞控逐步输入/输出/进程状态、SIH 配置/源码哈希/逐步输入与输出/uORB原文/控制台及最终模式。结果位置与本轮 PASS/FAIL 见 [STATUS](../../../../docs/STATUS.md)。相机精度、Pi 实时性、实际传感器融合、近地可见范围和落点精度均未验收。

## 有界运行与联合验证

可选 runtime 配置：history_capacity（默认 0，即关闭；离线 soak/测试需要证据时显式开启）、release_retry_s（0.2 s）、release_timeout_s（2 s）、release_max_attempts（5）、trace_queue_capacity（256）、trace_segment_records（1000）。开启 history 后超限移除最旧记录；ROS 参数 platform_trace_directory 非空时开启分段 JSONL。控制周期只尝试入队，队列满时记 dropped，不等待磁盘。分段文件不限制目录总容量，长时间运行前须安排磁盘保留策略。

计算释放的服务请求在独立 executor 内执行。等待结果时不重复发送；失败按间隔重试，总等待和尝试次数均有上限。结果必须匹配当前 token，取消、飞控 epoch 变化和超时后的迟到结果不能确认释放。状态包含 release_state、release_attempts 和 release_verified。

平台状态带 producer、status_sequence、stamp_monotonic、fcu_epoch。任务门控拒绝倒序、过期和生产者重启；重复消息不刷新有效期。释放管理节点再次核验状态年龄、序号、会话、token 和 epoch。这些单调时间只适用于同一主机。`failure_reason` 保留第一次故障，接地后的 COMPLETE 仍携带该字段；任务侧即使漏收 NATIVE_LAND 中间状态，也不得报告故障任务成功。

`platform_feedback_source` 默认 `sih_uorb`；`mavlink_candidate` 只用于 dry-run/本机 SIH 候选验证。候选从 MAVROS 原始上行读取 POSITION_TARGET_LOCAL_NED（85）和 ESTIMATOR_STATUS（230），检查源系统/组件、PX4 采样时间、epoch、估计器标志、NED 坐标及速度目标关联；还要求 OFFBOARD、姿态出口已关闭和当前 token。它读取飞控控制器目标输出，与 uORB 直接读取 OCM 的证据不同，不能因此移除真实入口的 `hardware_velocity_confirmation_adapter_not_verified` 闸门。字段定义见 [MAVLink common](https://mavlink.io/en/messages/common.html#POSITION_TARGET_LOCAL_NED)。

只读候选参数 `platform_ekf_reference_observe` 默认为 false，仅在平台测试入口和 MAVROS 后端可用。启用后从 PX4 ODOMETRY（331）的同一采样读取 NED XY、水平速度和 reset_counter，与 ESTIMATOR_STATUS（230）配对，检查来源、时钟、新鲜度、水平位置/速度标志、常值位置模式及精度；诊断写入平台状态的 `ekf_reference_observation`，不参与控制。显式启用时向飞控请求 331 与 230 各 20 Hz（MAV_CMD_SET_MESSAGE_INTERVAL）；消息频率请求不是纯被动接收，实机使用前须核验串口负载及恢复策略。视觉→EKF 选择器、世界系水平投影和测距→EKF 高度参考用于离线、本机 SIH 适配器及独立实机 dry-run 桥接。后者由 bringup 的 `feature_ekf_candidate` 连接任务和姿态控制，强制 dry-run、禁解锁/硬件动作，不接正式 launch；使用不超过 0.2 m 的精度上限，仿真 0.4 m 上限不可用于该入口。EKF 替代位置/速度和测距高度后仍需新鲜 VIO 姿态。切换不按高度，失效后不再选择视觉或测距。阈值仅为测试值，现场接口与精度未验收。

候选申请 85 为 20 Hz、230 为 10 Hz，并保留已有更快的姿态/位置请求频率。启用候选不应把本机 SIH 已选的 50 Hz 姿态/位置请求降为 20 Hz。实机串口带宽与持续回读仍需单独验证。

下视 ROS 节点默认 process_latest_only=true：一条待处理图像，新帧替换旧帧；检测过程和状态机互不等待。observation_metrics 发布替换次数、处理数量、错误和最近 1000 次耗时。离线回放仍按输入顺序逐帧处理。

在仓库根执行，输出目录须不存在：

```bash
source companion/ros2_ws/tools/platform_env.sh
python3 companion/ros2_ws/tools/run_platform_ros_sih.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --scenario return --control-mode companion_attitude \
  --out /tmp/platform-ros-return-new --allow-simulated-arming
python3 companion/ros2_ws/tools/scan_platform_offline.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --out /tmp/platform-scan-new
python3 companion/ros2_ws/tools/soak_platform_offline.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --out /tmp/platform-soak-new
python3 companion/ros2_ws/tools/check_platform_feature_track.py \
  --config companion/ros2_ws/src/boom_birds_sim/config/platform_landing_test.yaml \
  --out /tmp/platform-track-new
```

联合脚本运行实际 Px4InterfaceNode、LifecycleNode 的 Mission.LAND、图像观测节点、MAVROS 和 ComputeReleaseNode。本机 PX4 产生反馈与 ULog；VIO/IMU/depth 是两个实际受管进程提供的合成输入，导航指令为受控 HOLD。停止这些进程证明资源交接流程，不能证明 OpenVINS 停止或真实相机释放。

scenario 支持 origin、return、service_late、tag_loss、range_jump、old_session。记录输入、配置、源码哈希、控制状态、MAVROS 输出、子进程状态、uORB 原文和 ULog；脚本不写 PX4 参数。未配置真实标定时仍拒绝真实运行。

[局部特征跟踪](../../../../docs/PLATFORM_FEATURE_TRACKING.md)采用 0.5～1.5 m 完整 Tag 捕获，再延续中心附近纹理。当前原型只输出像素目标，未接入下降许可。

150 mm 历史候选使用 boom_birds_sim/config/platform_landing_a4_test.yaml；本轮约定为 A4、tag36h11 ID7、黑框 70 mm，使用 platform_landing_70mm_test.yaml 做合成验证。原 platform_landing_test.yaml 的 300 mm 板保留为既有回归基线。打印尺寸与白边见 [局部跟踪说明](../../../../docs/PLATFORM_FEATURE_TRACKING.md)。

独立 Tag 任务使用完整解码播种、LK 点对应和多点 PnP，并由测距/姿态约束检查几何。交接关闭时保留 VIO 与旧下降路径；交接开启时由本包平台速度层接管并在确认后释放 VIO（见 [bringup](../boom_birds_bringup/README.md#tag-捕获控制交接与-vio-释放)）。平台接管只接收完整 BoardObservation；LK/PnP 的米制解依赖 odom_body，VIO 释放后不作为下降依据。真实速度确认适配器仍未验证，真实入口继续拒绝。

## VIO 与飞控姿态配对

`companion_attitude` 保留最多 16 条待配对里程计，按输入顺序处理；新位姿到达和现有控制周期会重试。队列保留原始采样时间，仍执行 200 ms 位姿年龄、30 ms 配对差和 300 ms 已接受反馈间隔检查。不增加重试定时器，不允许外推飞控姿态。

队列过期不刷新旧反馈；时钟倒退、VIO 发布者变化、飞控重启或参考重置会清队列并闭锁。状态 `attitude_controller.pending` 与 `feedback_counters` 报告积压、接受、过期、重复、溢出和终止拒绝原因。等待配对期间旧反馈照常按采样年龄失效。

## VIO 空档恢复

以下参数在 px4_interface_node 声明；部署与验收状态统一见 [STATUS 状态表](../../../../docs/STATUS.md#实现默认入口部署与验收)。

| 参数 | 默认值 | 语义 |
| --- | --- | --- |
| recovery_mode | off | off 在姿态参考建立后，保持已接受反馈间隔超过 300 ms 后闭锁；test_dry_run 与 flight_bounded 在恢复边界内保留参考 |
| max_resume_gap_s | 1.0 s | 可恢复的相邻已接受 VIO 采样戳间隔上限 |
| max_resume_position_jump_m | 0.3 m | 空档前后位置变化上限 |
| max_resume_attitude_jump_rad | 0.2 rad | 空档前后四元数夹角上限 |

非关闭模式使用相同的恢复判断，保留冻结 offset、不重新对齐；已有闭锁不由该路径解除。只有速度、飞控旋转与姿态参考检查全部通过的反馈才推进 lastStamp/lastPosition/lastQ；恢复计数也在该路径更新，拒绝样本不缩短下次间隔检查。test_dry_run 的名称不自动强制 dry_run，调用者仍须独立设置 dry_run、禁解锁和禁止硬件动作。flight_bounded 是实现中的模式名，不表示经过飞行验证。

参数在 px4_interface_node 声明并传入控制器，attitude_hardware.launch.py 已增加 recovery_enabled/recovery_mode 透传（默认 false/off）。状态 attitude_controller 增加 recovery_mode、recovery_count、last_gap_s 与 last_recovery。夜间试验使用的 30 s/1 m/0.5 rad 不是默认值或飞行安全边界；测试结果见[夜间记录](../../../../docs/history/STATUS_2026-10.md#2026-10-22-超频降载与夜间长测交付)。

## 控制协议（EGO ↔ 控制）

两个 EGO 侧的入口由同一个 launch 参数 `require_session` 切换（EGO 子模块内 `src/planner/plan_manage/launch/boom_birds_offline.launch.py`、
`ego_replan_fsm.cpp`、`traj_server.cpp`）：`false` 走上游的 `planning/bspline` + `/position_cmd` 直连；
`true` 走下面这张会话化接口表。SIH 任务入口固定 `require_session=true`。

| 方向 | 话题/服务 | 类型 | QoS / 深度 | 谁发布 → 谁订阅 |
| --- | --- | --- | --- | --- |
| 编排 → EGO | `/boom_birds/planner/request` | `boom_birds_interfaces/PlannerRequest` | depth 50 | `lifecycle_node.py` → `ego_replan_fsm.cpp` |
| 编排 → 控制 | `/boom_birds/control/command` | `boom_birds_interfaces/ControlCommand` | depth 50（发布）/ reliable depth 10（订阅） | `lifecycle_node.py` → `px4_interface_node.py` |
| EGO → 编排 | `/boom_birds/planner/command` | `boom_birds_interfaces/ControlCommand` | depth 50 | EGO `traj_server.cpp` → `lifecycle_node.py` |
| 执行器 → 编排 | `/boom_birds/planner/executor_status` | `boom_birds_interfaces/PlannerStatus` | depth 10 | `traj_server.cpp` → `lifecycle_node.py` |
| EGO → 编排 | `/boom_birds/planner/status` | `boom_birds_interfaces/PlannerStatus` | depth 10 | `ego_replan_fsm.cpp` → `lifecycle_node.py` |
| 控制 → 编排/EGO | `/boom_birds/control/execution_status` | `boom_birds_interfaces/ExecutionStatus` | 发布 reliable depth 10（`QOS_RELIABLE`）/ 订阅 depth 50 ×3 | `px4_interface_node.py` → `lifecycle_node.py`、`ego_replan_fsm.cpp`、`traj_server.cpp` |
| 编排 → 控制 | `/boom_birds/control/action` | `boom_birds_interfaces/srv/VehicleAction` | 服务 | 客户端 `lifecycle_node.py`；服务端 `px4_interface_node.py` |
| 外部 → 编排 | `/boom_birds/mission` | `boom_birds_interfaces/srv/Mission` | 服务 | 服务端 `lifecycle_node.py` |
| 编排 → 外部 | `/boom_birds/mission/status` | `std_msgs/String`（JSON） | depth 10 | `lifecycle_node.py`（含 `hold_ready_gate` 与 `recovery` 诊断） |
| 控制 → 外部 | `/boom_birds/control/status` | `std_msgs/String`（JSON） | depth 10 | `px4_interface_node.py` |
| EGO 内部（会话模式） | `planning/session_bspline` | `traj_utils/SessionBspline` | depth 50 | `ego_replan_fsm.cpp` → `traj_server.cpp` |
| EGO 内部（上游模式） | `planning/bspline` | `traj_utils/Bspline` | depth 10 | `ego_replan_fsm.cpp` → `traj_server.cpp`；launch 重映射到 `/boom_birds/ego/planning/bspline` |
| 直连模式专用 | `/position_cmd` | `quadrotor_msgs/PositionCommand` | depth 50（发布）/ reliable depth 10（订阅） | `traj_server.cpp` → `px4_interface_node.py`；`frame_id` 必须在允许集合内，无会话、无序号 |

QoS 常量：`QOS_SENSOR` = best_effort / depth 5，`QOS_RELIABLE` = reliable / depth 10。

### session 语义

任务会话由 PX4 接口生成；EGO 与轨迹执行器另各自生成随机进程 ID。
`PlannerStatus.producer_session_id` 在规划器状态与 `/boom_birds/planner/executor_status` 中注册生产者。
编排器绑定本任务的两个进程 ID；执行命令、取消与内部 `SessionBspline` 均携带对应 ID。
活动任务中进程 ID 改变即 `session_changed` 闭锁，旧进程的序号或轨迹号不能重新解释为新命令。
EXECUTE/CANCEL/HOLD 共用可靠、有序的控制话题；取消形成退役屏障，后续旧轨迹不再发送。

`ExecutionStatus` 分开报告 accepted、sending 与模式回读。恢复还需新鲜 CURRENT_MODE 的实际/意图模式、
ODOMETRY reset counter、落地状态及 SIH PX4 原生 failsafe 原因；缺少任一必要观测拒绝恢复。
对齐 yaw/translation 由控制后端回读，编排器按同一变换换算位置和速度；运行中变化闭锁。

- **开会话**：`VehicleAction.OPEN_SESSION` 生成 `uuid4` 会话并把闸门上限绑定到当时的飞控启动周期。开会话**不是**规划拒绝，它清掉上一轮的 `PLANNING_REJECTED` 闭锁。
- **消息字段**：`ControlCommand.msg` 的字段是 `header / session_id / planner_session_id / executor_session_id / trajectory_id / sequence / valid_for / command_type / position /
  velocity / acceleration / yaw / yaw_rate`——**没有 `frame_id` 字段**；坐标系由 `std_msgs/Header.header.frame_id` 携带，`control_protocol.Command.frame` 即取自它。`command_type` 常量
  `EXECUTE=1 / CANCEL=2 / HOLD=3`。
- **接收校验（顺序即拒绝优先级）**：会话一致 → `sequence` 严格递增 → `trajectory_id > 0` → `command_type` 合法 →
  `CANCEL` 形成屏障（退役并取消，不需延续旧 setpoint）→ 未退役/未回退的轨迹 → 全量有限 → `frame` 非空且 `0 < valid_for ≤ max_ttl`
  （`max_ttl = command_timeout_s`，0.2 s）→ `-0.03 ≤ rosNow - stamp < valid_for` → 时钟回退即 `clock_reset`。
- **有效期**：`deadline = monoNow + min(valid_for, stamp + valid_for - rosNow)`，`active()` 每周期复核，过期即 `cancel("expired")`。`traj_server` 发出的 `ControlCommand.valid_for` 取 `command_timeout_s`（当前 200 ms）。
- **trajectory id**：`traj_server` 每接受一条新的 `SessionBspline` 序号即 `++project_trajectory_id_` 并写入消息；编排器侧在轨迹号变化时再 `+1`，`recover`/`replan` 时也 `+1`。
- **retire / `clearPlanningRejected`**：`PLANNING_REJECTED` 是**外部事件闭锁**，只能由**新** `trajectory_id` 清除——同一 id 继续出现
  只说明规划器还在拒绝同一个目标。
  `TRAJECTORY_INVALIDATED`（`trajectory_flag != READY`、空 Bspline、`order == 0`）由"带**不同** id 的 setpoint 到达"清除。
- **EGO 侧门限**：`traj_server` 只接受"会话一致 ∧ `offboard_confirmed` ∧ 授权时间戳 0.2 s 内"的样条；`cmdCallback` 每周期复核授权，
  失配即清空轨迹并停发。`ego_replan_fsm` 在 `projectRequest` 里对 `offboard_confirmed`、
  odom、`mapReady()` 三项不满足时**直接返回**，并在 `execFSMCallback` 里同样按 0.2 s 窗口门控。

门限数值取 RuntimeConfig，见[参数来源](../../README.md#参数来源)。accepted 表示协议接收，sending 表示后端发送，均不等于 PX4 已进入 Offboard；须检查新鲜模式回读。停发 setpoint 后的 PX4 接管仍需独立验收。

## 位置 setpoint 兼容入口

px4_position 与 companion_attitude 互斥。直连模式接收 quadrotor_msgs/PositionCommand；位置、速度、加速度和偏航统一经过局部系到 NED 的变换及新鲜度检查。航向与原点对齐证据不完整时拒绝输出；飞控重启或坐标系重置后不得续用旧轨迹。

默认假后端、dry-run、禁解锁：

~~~bash
ros2 launch boom_birds_bringup px4_interface.launch.py
~~~

参数见 [px4_interface.yaml](config/px4_interface.yaml)。MAVROS 是唯一 FCU 连接；算法不直接打开串口，不输出 PWM/DShot。allow_setpoint=false 仅表示停止外部发送，不代表 PX4 已悬停或接管。


## PX4 速度闭环导引

`control_mode=px4_velocity` 用于三个独立 0.8 m Tag 任务，原 `companion_attitude` 和完整导航入口保留。`velocity_hardware.yaml` 保存 Pi 位置误差到速度的位置/速度误差导引增益、速度/加速度上限及姿态参考条件，不含 hover_thrust、归一化推力上下限或姿态 PD。参数名 attitude_config_file 为兼容入口保留，速度路线指向该文件。

Pi 计算 `v_ref = v_path + Kp * (p_path - p_vio) + Kv * (v_path - v_vio)`，模板 Kp=2、Kv=1（各轴相同）；向量限速 0.3 m/s、变化率 0.3 m/s²；停发超过 0.5 s 或时间回跳后撤销历史输出，不积累一次跳变额度。冻结的参考为 VIO 世界系到 PX4 ENU 的水平旋转，再显式转 NED，速度不需要位置原点平移。VIO/机体姿态、30 ms 配对和重置闭锁复用原实现；位置误差仍由 Pi 导引，PX4 负责速度积分控制、姿态与推力。

默认输出 SET_POSITION_TARGET_LOCAL_NED，mask=2503：忽略位置、加速度与 yaw_rate，保留三轴速度和 yaw。acceleration_feedforward=true 时 mask=2055，作为单独待验证选项；不得设置 FORCE_SET。MAVROS ROS 字段使用 ENU，插件完成 MAVLink NED 转换。同一节点不创建 AttitudeTarget 发布者；存在其他姿态或位置目标发布者时拒绝输出。

PX4 的 LOCAL_POSITION_NED 和 ESTIMATOR_STATUS 必须来自已核验目标、同一启动/重置周期并保持 0.2 s 内新鲜；速度有效标志、有限速度和 vel_ratio<1 均满足才放行。参数插件仅在 mavros_velocity.yaml 开启，通过只读 ParamPull 和 GetParameters 核对 MPC_USE_HTE=1、EKF2_EV_CTRL=4；查询不写飞控参数。MAVROS 重拉缓存时，NOT_SET 最多保留同启动周期最近确认值 10 s；显式禁用立即拒绝，重启清空确认。它确认估计器启用，不证明地面时已经获得有效的在线推力估计。飞控内部仍可能在估计无效时使用初始值。

本机 SIH 为 PX4 1.18 开发版，已删除 MPC_USE_HTE 并始终消费有效 HTE；SIH 工具核对运行二进制 git-hash 与干净源码，再允许仅回环/真实本机 SIH 进程使用 TEST_ONLY_SIH_HTE_ALWAYS_ON 证据。该路径不能用于实机 1.17 参数检查。真实估计器无效、VIO/姿态参考重置、目标过期或人工切模式时保留取消/后备 Land 行为。当前部署和验收范围见 STATUS。

三个 Tag launch 的 VIO 速度入口开启 `external_vision`；控制节点独立检查 VIO 发布者、原时间、坐标、速度和位置跳变后，将机体里程计送到 /mavros/odometry/out。保留原采样时间，frame_id=odom、child_frame_id=base_link；原 twist 已是机体 FLU，不再按世界系旋转。MAVROS 输出 LOCAL_FRD/BODY_FRD ODOMETRY，PX4 只融合速度。没有位置原点对齐要求。重复/过期样本不续期。首次发送后，PX4 参考稳定至少 10 s 才收集并冻结原 10 样本姿态参考；仅地面未解锁且参考尚未冻结时，首次融合的 EKF 重置重做初始化窗口。参考冻结后、已解锁或 VIO 重置均保留闭锁，不自动恢复。dry_run 不发送外部视觉数据，真实发送仍要求硬件授权与已核验 profile。

当前 pose_adapter 的 twist covariance 沿用 pose covariance，不能直接视为速度方差。该接口显式使用未标定的 0.2 m/s 速度标准差假设；位置/姿态均不参与融合。此假设及实际融合须在台架核验，不能由线端坐标测试代替。MAVROS 2.15.1 odometry 消息的 reset_counter 固定为 0，因此此路线不支持 VIO 重置后无缝续飞；必须保留重置闭锁。

速度路线需要 bb_odometry 插件。tools/build_mavros_odometry.py 从 MAVROS 2.15.1 固定源码及 SHA256 构建隔离插件，保留上游许可证；不替换系统 extras。构建、环境加载和仅回环线端检查见[工具说明](../../tools/README.md#外部视觉速度接口)。


速度路线仅在参考尚未冻结、未建立任务会话且飞控新鲜回读为接地/未解锁时，允许 VIO 启动间隙重新开始参考采样，最多两次，并重新等待 10 s 外部视觉预热。已有锁定不会清除；参考冻结、START/会话建立或解锁后仍按原间隙保护闭锁。状态字段 `external_vision.bootstrap_restarts` 记录次数。

### 任务 1 首飞授权

配置可增加 `flight_trial: {authorized: true, task: tag_takeoff_land, control_mode: px4_velocity, record: <已有授权记录绝对路径>}`。该许可不改变 hardware_verified；状态单独报告 flight_trial_authorized。Tag/避障候选仍保留原几何、synthetic 和未验收标记；只有该显式授权允许用于任务 1 首飞，数学/输入质量检查不变。Tag launch 和任务节点拒绝将其用于其他任务、高度或更高速度/加速度。普通配置的实机验收门槛不变。见 [D-081](../../../../docs/DECISIONS.md#d-081仅任务-1-使用用户授权的首次试飞配置)。

`external_vision_feedback_startup` 默认 false，保留原 10 s 预热。快速候选 true 时，自身已发送 EV 且当前 PX4 速度估计有效即可采集参考，不追加固定预热/连续稳定等待；静态参考采用 3 对样本，建立时配对容差 100 ms，建立后恢复 30 ms。VIO/PX4 反馈年龄、速度一致性、会话、解锁与异常闭锁检查仍保留。修改参考采样数的候选不沿用普通 hardware_verified 标记；任务 1 使用已有 flight_trial 授权。

EV 发送最多 20 Hz，限频前仍检查每份新 VIO 的时间与位置连续性。速度模式请求 EXTENDED_SYS_STATE 为 5 Hz，以检查新鲜接地状态。快速入口的 mavros_observation_topic 指向 /boom_birds/mavros/control_observations；30/32/230 各使用 /latest_<ID> 深度 1 的订阅，ACK/reset 等仍在独立原始消息队列。默认仍使用 MAVROS 原始话题。消息原时间戳保留，过期姿态/速度/估计器观测在解码前丢弃并计数。

快速速度入口保留最多 128 份原始 VIO 位置/时间样本。两次成功姿态配对间隔超过原 VIO 门限时，必须用该链完整覆盖两端并逐段满足原时间和位置连续性限制，才将其识别为配对中断；source_bridge_count 单独计数，不清除闭锁、不更换冻结航向，也不增加恢复次数。缺样、源断流、跳变及新配对的航向重置仍拒绝；反馈年龄检查不变。其他入口仍使用原缺口判定。

### 任务 1 PX4 本地估计

`px4_local_feedback=true` 仅用于授权的任务 1 首飞配置，要求飞控回读 `EKF2_EV_CTRL=0`。地面离地阶段使用 MAVLink 掩码 2335，发送垂直速度、零水平加速度和航向。PX4 速度有效性仍是 Offboard 的前置条件。离地且水平辅助有效后使用三轴速度掩码 2503。入口、起步限值及空中交接见 [bringup](../boom_birds_bringup/README.md#任务-1-px4-本地估计入口)。
