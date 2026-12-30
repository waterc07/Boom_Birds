# Ros2MavrosBridge / Ros2MavrosWire

ROS 2 Jazzy + MAVROS 适配层：把 MAVROS/VIO/TMF 输入映射到 `boomBirds` 业务类型，并提供唯一真实 MAVROS 输出 sink 与速度 wire 转换。对应实现与测试：

- `onboard/src/hal/ros2/Ros2MavrosBridge.cpp`（头文件 `Ros2MavrosBridge.hpp` 定义公共接口）
- `onboard/src/hal/common/mavros/Ros2MavrosWire.cpp`（头文件 `Ros2MavrosWire.hpp`）
- `onboard/src/tests/unit/Ros2MavrosWireTest.cpp`（GTest，无 ROS 依赖）
- `onboard/src/tests/integration/ros2/Ros2BridgeSmoke.cpp`（独立 `main`，仅 `BB_BUILD_ROS2` 时手工构建）

本层只做消息互转、时间映射、失效判定与发布；不包含任务、会话、控制律、模式切换、解锁、参数写入或重试逻辑。

> 本 README 只覆盖 `Ros2MavrosBridge` / `Ros2MavrosWire`。同目录的 `Ros2ImageBridge.*` 由视觉模块单独维护，不在本文档范围内。

## 依赖与构建

- ROS 2 Jazzy：`rclcpp`、`mavros_msgs`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`；C++20；Eigen3。
- `Ros2MavrosWire.cpp` 属于 `bb_hal`（`hal/common/mavros/*.cpp`），始终编译，不依赖 ROS；`Ros2MavrosWireTest.cpp` 只依赖 `bb_hal` 与 GTest。
- `Ros2MavrosBridge.cpp` 属于 `bb_hal_ros2`（`BB_BUILD_ROS2=ON` 时 `hal/ros2/*.cpp` 自动收集），不需要调整 CMake。
- `Ros2BridgeSmoke.cpp` 放在 `onboard/src/tests/integration/ros2/`，**不在** `onboard/tests/CMakeLists.txt` 的 `integration/*.cpp` 默认 glob 内，不加入 `bb_integration_tests`；需要手工构建。

### 单元测试（无 ROS）

仓库内可直接用 `bb_unit_tests`（GTest），也可独立编译：

```bash
cd /home/waterc/workspace/Boom_Birds/onboard
g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic -Wshadow -I. -I/usr/include/eigen3 \
  src/hal/common/mavros/Ros2MavrosWire.cpp src/hal/common/mavros/MavrosSetpointMapper.cpp \
  src/tests/unit/Ros2MavrosWireTest.cpp -lgtest -lgtest_main -pthread \
  -o /tmp/ros2_mavros_wire_test
/tmp/ros2_mavros_wire_test
```

### Smoke（手工、仅本机环回 DDS）

smoke 不启动真实 MAVROS/PX4/设备，只在本进程内创建 fake ROS 节点，经独立 `ROS_DOMAIN_ID` 的环回 DDS 通信。临时 CMake 示例（不写入仓库、不使用共享 `.build`）：

```cmake
cmake_minimum_required(VERSION 3.16)
project(bb_ros2_smoke LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(rclcpp REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
add_executable(ros2_bridge_smoke
  /home/waterc/workspace/Boom_Birds/onboard/hal/ros2/Ros2MavrosBridge.cpp
  /home/waterc/workspace/Boom_Birds/onboard/hal/common/mavros/Ros2MavrosWire.cpp
  /home/waterc/workspace/Boom_Birds/onboard/hal/common/mavros/MavrosSetpointMapper.cpp
  /home/waterc/workspace/Boom_Birds/onboard/tests/integration/ros2/Ros2BridgeSmoke.cpp)
target_include_directories(ros2_bridge_smoke PRIVATE /home/waterc/workspace/Boom_Birds/onboard)
target_compile_definitions(ros2_bridge_smoke PRIVATE BB_VEHICLE_ID=1 BB_PLATFORM_ID=1 BB_BUILD_ROS2=1)
target_link_libraries(ros2_bridge_smoke PRIVATE rclcpp::rclcpp
  ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${mavros_msgs_TARGETS}
  Eigen3::Eigen Threads::Threads)
```

```bash
source /opt/ros/jazzy/setup.bash
cmake -S <tmp-src> -B <tmp-build> -DCMAKE_BUILD_TYPE=Debug
cmake --build <tmp-build> -j1
ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  <tmp-build>/ros2_bridge_smoke
```

> 本机并发编译较重时请用 `-j1`，避免与其它会话同时启动多个重型 ROS 构建。

## 订阅与 QoS

`start()` 创建 `rclcpp::Node(options.nodeName)`（默认 `NodeOptions`）与一个 `SingleThreadedExecutor`，所有输入订阅使用 `rclcpp::SensorDataQoS()`（best-effort、depth 5、volatile）。输出发布者也使用 `SensorDataQoS`。

| 输入 | 话题 | 消息 | 回调行为 |
| --- | --- | --- | --- |
| 飞控状态 | `<mavrosNamespace>/state` | `mavros_msgs/msg/State` | 只缓存；`connected`、`armed`、`mode=="OFFBOARD"`、映射采样时间 |
| 着陆状态 | `<mavrosNamespace>/extended_state` | `mavros_msgs/msg/ExtendedState` | 只缓存 `landed_state`、映射采样时间 |
| 飞控速度估计 | `<mavrosNamespace>/<options.mavrosVelocityLocalTopic>`（默认 `local_position/velocity_local`） | `geometry_msgs/msg/TwistStamped` | 缓存线速度并转 NED（MAVROS 2.15.1 的 velocity_local 数值为 local ENU）；非有限标无效；不单独发布遥测 |
| 飞控姿态 | `<mavrosNamespace>/imu/data` | `sensor_msgs/msg/Imu` | 驱动遥测输出（每次回调发布一帧 `VehicleTelemetry`，含 invalid 帧） |
| 导航里程计 | `options.odometry.topic`（默认 `/boom_birds/vio/odom_ego`） | `nav_msgs/msg/Odometry` | 每次回调发布一帧 `NavigationState`（含 invalid 帧） |
| TMF 图像 | `options.tmfTopic`（默认 `/boom_birds/tmf_slant_mm`） | `sensor_msgs/msg/Image` | 校验格式后发布 `TmfRawFrame`；不支持格式丢弃 |

`mavrosNamespace` 必须是 `options` 中非空字符串；构造 `state`/`extended_state`/`imu/data`/`local_position/velocity_local`/输出冲突检查话题时按以下规则拼接：去掉尾部 `/`，必要时补前导 `/`；`/` 作为根命名空间。`options.mavrosVelocityLocalTopic` 是相对 `mavrosNamespace` 的 leaf（默认 `local_position/velocity_local`），必须非空且不得以 `/` 开头，否则 `start()` 返回 `ros2_bridge_velocity_topic_empty` / `ros2_bridge_velocity_topic_must_be_relative`；`options.mavrosVelocityTimeout`（默认 150 ms）必须 > 0，零/负值分别返回 `ros2_bridge_velocity_timeout_zero` / `ros2_bridge_velocity_timeout_negative`。这两个是 `Ros2MavrosOptions` 代码选项，**未从 YAML 暴露**（`OnboardDriver` 使用默认值）；默认 150 ms 仅与本批默认 `telemetry_timeout_ms=150` 对齐，实机若改大 `telemetry_timeout_ms`，速度窗口仍 150 ms（更严格、不会误放行）。`odometry.topic`、`tmfTopic` 按调用方给出的字符串原样使用，不做命名空间拼接或改写。

## 时间映射与输入丢弃

`options.clock` **必填**；为空时 `start()` 返回 `Status::error("ros2_bridge_clock_required")` 且不初始化 ROS。每个消息在回调中独立计算：

```text
nowRuntime = options.clock->now()
rosNow     = node->now()                          // node clock（默认系统时间；RCL_ROS_TIME）
offset     = nowRuntime - rosNow
sampleTime = nowRuntime - (rosNow - msg.header.stamp)
receiveTime = publishTime = nowRuntime
```

即 `sampleTime = msg.header.stamp + offset`；offset 按消息重算，不缓存、不钳制、不强制单调。ROS 时间回跳时由消息自身 stamp 决定映射结果，业务层（`FlightSession`/`VelocityController` 等）按 sampleTime 检测重置/回跳，适配层不伪造单调时间。

**丢弃规则（遥测、导航、TMF 以及 state/extended/velocity_local 相同）**：

- `header.stamp` 为 0 或负值（`stamp <= 0`）：丢弃，计数 `droppedZeroStamp`，限频 WARN。
- `header.stamp > rosNow + 100 ms`（`kFutureStampToleranceNs = 100ms`）：丢弃，计数 `droppedFutureStamp`，限频 WARN。
- **不使用** `nowRuntime` 回退伪造 `sampleTime`；也不会重新打时间戳。上游时间无效时业务层会看到输入缺口/超时。
- 若 ROS 时间未就绪（例如 `use_sim_time` 但 `/clock` 尚未到达，`node->now()==0`），任何正 stamp 都会按“未来”丢弃，表现为输入超时；这是 fail-closed 行为。
- 允许 `(rosNow, rosNow+100ms]` 内的轻微未来 stamp；映射后 `sampleTime` 可能略大于 `nowRuntime`，业务层按自己的 future tolerance 再判定；state/extended 的新鲜度判定要求 age ∈ `[0, timeout]`，因此这种帧对遥测新鲜度不生效。

节点 clock 说明：`start()` 在 `rclcpp::ok()` 为 false 时调用 `rclcpp::init(0, nullptr)`，不传 ROS 参数，默认 `use_sim_time=false`（系统时间）。如需要 sim time，请在 `start()` 之前由外部进程用 `--ros-args -p use_sim_time:=true` 初始化 rclcpp（此时 bridge 不拥有 init/shutdown）；或通过外部/桥内方式设置全局参数后再创建节点。

**`source sequence`**：每个 source 在回调入口递增自己的 sequence，被丢弃/拒绝的回调也消耗序号；因此输出序号可能有缺口（表示有输入未发布）：

- telemetry：`state`、`extended_state`、`imu/data` 三个回调都递增 `telemetrySequence`；IMU 发布的 `header.sequence` 是本次 IMU 回调后的值（state/extended 会导致 IMU 帧序号跳变）。
- navigation：每次 `Odometry` 回调递增；invalid 帧仍带着该序号发布。
- velocity_local：不计入任何 source sequence，只更新速度缓存（由后续 IMU 遥测帧携带 `px4VelocityEstimateValid`/`px4VelocityNedMps`）。
- TMF：每次 `Image` 回调递增，包括不支持格式被丢弃的帧。

`tmfStaleCheck` 已从 `Ros2MavrosOptions` 移除。桥不做 TMF 年龄丢弃；TMF 的 stale/NoNewData 判定由业务层 `Tmf8829Processor`/`classifyTmfInput`（配置 `tmf_freshness_ms` 等）负责。

## 遥测 `VehicleTelemetry`（sourceId = 1）

输出频率由 `/mavros/imu/data` 回调驱动；`state`/`extended_state` 只更新缓存，不单独发布。

在 IMU 回调中：

- 时间：`header.sampleTime` = 该 IMU 的映射采样时间；`receiveTime = publishTime = nowRuntime`；`header.epoch = clock->epoch()`；`header.sessionId = 0`；`header.sequence` 为该 IMU 回调的 telemetry sequence。
- `state` 新鲜条件：缓存存在且 `0 <= nowRuntime - state.sampleTime <= options.mavrosStateTimeout`。
- `extended_state` 新鲜条件：缓存存在且 `0 <= nowRuntime - extended.sampleTime <= options.extendedStateTimeout`。
- `velocity_local` 新鲜条件：缓存存在、该帧线速度有限（`valid`），且 `0 <= nowRuntime - velocity.sampleTime <= options.mavrosVelocityTimeout`（默认 150 ms）。MAVROS 2.15.1 `local_position` 插件已把 PX4 `LOCAL_POSITION_NED` 线速度转为 local ENU 后发布（`transform_frame_ned_enu`）；本桥转回 NED：`(N,E,D) = (ENU.y, ENU.x, -ENU.z)`。`header.frame_id` 仍可能被 MAVROS 标为 `base_link`（数值是 ENU，按 ENU 解释，不按 frame_id 旋转）。非有限线速度把缓存标为无效（不保留更早的有效值）。
- 姿态有效条件：四元数四分量有限，且 `| ||q|| - 1 | <= 0.01`；通过后按范数归一化再写入；不通过时姿态回落单位四元数。
- `header.valid = stateFresh && attitudeValid`。state 缺失/过期时即使 IMU 姿态有效，`header.valid=false`。

字段映射：

| 字段 | 行为 |
| --- | --- |
| `attitudeBodyFluToWorldEnu` | MAVROS `/mavros/imu/data` 的 `orientation`（MAVROS ENU/FLU 约定）直接映射为业务四元数（w,x,y,z）；容差内归一化；无效时单位四元数 |
| `linkConnected` | `stateFresh ? state.connected : false`（state 缺失/过期 fail-closed） |
| `armed` | `stateFresh ? state.armed : false` |
| `offboard` | `stateFresh ? (state.mode == "OFFBOARD") : false` |
| `landedKnown` | `extendedFresh` |
| `landed` | `extendedFresh && extended.landed_state == 1`（`MAVROS landed_state==1` 表示 ON_GROUND） |
| `px4VelocityEstimateValid` | 仅当最近一帧 `velocity_local` 线速度有限、且 age ∈ [0, `options.mavrosVelocityTimeout`] 时为 `true`；无订阅/无数据/非有限/过期均为 `false`（不伪造） |
| `px4VelocityNedMps` | `estimateValid=true` 时为本帧 MAVROS local ENU 速度转换后的 NED `(ENU.y, ENU.x, -ENU.z)`；否则零向量。`real_hardware` 下若缺失有效估计，`FlightRuntime` 按未就绪保持（暂停新指令、不闭锁，计数 `velocityFeedbackUnavailable`） |
| `px4RestartEpoch` / `frameResetEpoch` | 恒为 `0`：未识别 PX4 重启/参考系重置代次（link epochs，P1-5 仍开放） |

`header.valid` 只表达结构/时间/必要输入可用，不等价于 `linkConnected` 或 armed；`linkConnected=false` 时仍可能 `header.valid=true`（state 帧新鲜且姿态有效），由 `OutputGate`/`FlightSession` 另行检查链路和控制回读。state 过期后 `linkConnected/armed/offboard/landedKnown/landed` 全部 fail-closed 为 `false`。

## 导航 `NavigationState`（sourceId = 2）

`sensor.odometry` 缺省时沿用 `/boom_birds/vio/odom_ego`，速度值为世界 ENU。显式配置时需给 `topic`（绝对话题）、`source`、`world_frame` 和 `child_frame`。两个帧名须不同且逐帧匹配。姿态和位置的父坐标系均为 ENU，来源必须与发布端一致。

| `source` | 输入 | 处理 |
| --- | --- | --- |
| `ego_enu` | 机体位姿、世界系速度 | 直接采用，不能按 `child_frame_id` 再次旋转 |
| `body_flu` | 机体位姿、机体系速度 | 用机体到世界的旋转将线速度转到 ENU |
| `openvins_imu` | IMU 位姿、IMU 系线速度和角速度 | `T_W_B = T_W_I T_I_B`，`v_W_B = R_W_I (v_I + ω_I × p_I_B)` |

原始 IMU 路径还须提供 `body_origin_in_imu_m`（机体原点在 IMU 系的三维坐标）和 `body_to_imu_wxyz`（机体 FLU 到 IMU 的单位四元数）。角速度单位 rad/s。缺外参或外参非法时拒绝配置。另两种来源拒绝重复提供外参。此处仅转换里程计，未启动 OpenVINS 或采集图像。

- 姿态取 `pose.pose.orientation`（x,y,z,w → 业务 w,x,y,z）；仅要求四分量有限且范数 `>= 1e-6`，然后归一化（任意有限非零四元数均归一化，不设单位容差）；`yawEnuRad = atan2(R(1,0), R(0,0))`（`yawFromRotation`）。
- 有效条件：位置三轴、`twist.linear` 三轴、四元数四分量有限，且四元数范数 `>= 1e-6`。
- 有效帧：`header.valid=true`，写入位置/速度/归一化姿态/yaw；`frameResetEpoch=0`；`header.sourceId=2`；`header.epoch=clock->epoch()`；`header.sessionId=0`。
- 无效帧：**仍发布** `header.valid=false`，保留映射后的 `sampleTime`/`receiveTime`/`publishTime` 与 `header.sequence`（便于业务层看到时间连续性与缺口），位置/速度清零、姿态单位四元数、yaw=0；计数 `navigationInvalidFrames`。
- 时间戳为 0/负或未来超过 100ms 的 Odometry 直接丢弃（同上），不发布 invalid 帧。

## TMF 原始帧 `TmfRawFrame`（sourceId = 3）

来自 `options.tmfTopic` 的 `sensor_msgs/msg/Image`。仅接受以下格式，其余一律丢弃，绝不猜测单位/字节序/尺寸：

- `encoding == "16UC1"`；`width == height` 且 `width ∈ {16, 32}`。
- `is_bigendian == 0`（小端；大端直接丢弃）。
- 行跨度：`step == 0` 视为紧凑行 `width*2`；否则要求 `step >= width*2`；数据长度至少 `(height-1)*step + width*2`（支持行尾填充；不足则丢弃）。

通过后：

- 每像素按小端读 2 字节拼出 uint16 原始码值，直接转成 `float` 存入 `encodedValues`（行优先，保持首行在上、首列在左；保持原码，不换算单位、不把 0/65535 解释为空闲/无效）。
- `zonesPerSide = width`；`encoding = SlantMillimeters`；`sourceKind = RosTopic`；`zoneValidMask` 为空；`noReturnConfirmed = false`；`calibrationVersion` 为空（真实发布端标定版本未核实，不伪造）。
- `header.sampleTime` 映射值；`receiveTime = publishTime = nowRuntime`；`header.valid=true`；`header.sourceId=3`；`header.epoch=clock->epoch()`；`header.sessionId=0`；`header.sequence` 为该回调的 tmf sequence。
- 全零帧仍然发布（`header.valid=true`、值全 0）；由于 `noReturnConfirmed=false`，`Tmf8829Processor` 会判为 `InvalidMeasurement`，不会当成无目标/空闲空间。
- 不支持格式（encoding/宽高/字节序/step/data 不足）丢弃，计数 `droppedUnsupportedTmf`，限频 WARN 包含 encoding/width/height/step/bytes/bigendian 与累计数；该回调消耗 sequence。
- 不对 TMF 做年龄丢弃；stale/NoNewData 由业务层处理。

## 真实输出 sink 与 wire 转换

### `createCommandSink()`

- 仅当 `start()` 成功且 bridge 处于运行态（accepting、publisher 存在、`rclcpp::ok()`）时返回非空 `std::unique_ptr<ICommandSink>`；未 start、stop 后或运行异常退出则返回 `nullptr`。
- `name()` = `"mavros"`；`capabilities()` = `{SinkKind::Mavros, supportsYaw=true, isRealHardware=true, supportsPrestream=true}`。
- 每次调用返回一个新的 sink；多个 sink 共享同一个 bridge node/publisher。**只应有一个 `OutputGate` 持有并使用一个 sink**；不要多 gate 并发持有同一 bridge 的不同 sink。
- sink 持有 `shared_ptr` 到桥共享状态，可在 bridge 停止/析构后继续存在；此时 `send()` 返回错误（不会悬空访问）。`close()` 只关闭该 sink 自身，不停止 bridge、不销毁 publisher；重复 `close()` 幂等。

### `send(command)` 前置条件与行为

每次 `send()` 在同一共享锁内串行完成：校验、wire 转换、图状态检查、构造并 `publish` 一次 `PositionTarget`；不重试、不自动重放历史命令、不排队、不切模式、不解锁、不写参数、不调用任何 MAVROS 服务。

错误原因（`Status::error`，按检查顺序）：

| 原因前缀 | 条件 |
| --- | --- |
| `ros2_mavros_sink_closed` | 本 sink 已 `close()` |
| `ros2_bridge_not_running` | bridge 正在停止/未运行（`accepting=false`） |
| `ros2_setpoint_publisher_missing` | node/publisher 不存在（例如已 stop） |
| `ros2_context_not_running` | `rclcpp::ok()` 为 false |
| `ros2_velocity_command_invalid:<what>` | `command.header.valid==false` 或速度/加速度/yaw/yawRate/yawOffset 非有限（由 wire 抛 `invalid_argument`） |
| `ros2_type_mask_invalid` | wire mask 不是 2503（零加速度）或 2055（非零加速度前馈） |
| `ros2_wire_non_finite` | wire 输出出现非有限值 |
| `ros2_setpoint_publisher_conflict:local=N` | `node->count_publishers("<ns>/setpoint_raw/local") != 1`（含 N=0 的图缓存未就绪或 N>1 的额外发布者） |
| `ros2_attitude_publisher_conflict:attitude=N` | `node->count_publishers("<ns>/setpoint_raw/attitude") != 0` |
| `ros2_setpoint_no_subscriber` | `publisher->get_subscription_count() == 0` |
| `ros2_setpoint_publish_failed[:...]` | 构造/发布阶段抛异常 |

通过全部条件后：

- 用 `command.vioToPx4YawOffsetRad` 调用 `makeRos2VelocityWireMessage(command, offset)`；该冻结偏置由 `VelocityController::compute()` 写入 `VelocityCommand`（prestream 命令为 0，表示 yaw 已在 PX4 ENU）。
- `header.stamp = node->now()`（ROS 输出时刻，使用 bridge node clock；不是业务时域时间）；`header.frame_id` 保持空。
- `coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED`（数值 1）。
- `type_mask`：零加速度时 `2503`（忽略 position xyz、acceleration xyz、yaw_rate；使用 velocity xyz 与 yaw）；
  非零加速度前馈时 `2055`（忽略 position xyz、yaw_rate；使用 velocity xyz、acceleration xyz 与 yaw）。
  bridge 对两种 mask 均接受并原样发布 `message.type_mask`。
- `position = (0,0,0)`；`velocity = wire.velocityEnu*`；`acceleration_or_force = wire.accelerationEnu*`；`yaw = wire.yawEnuRad`；`yaw_rate = -wire.yawRateNedRadps`。当前 `velocityCommandToMavrosSetpoint` 固定 `yawRateNedRadps = 0`，因此实际发送 `yaw_rate = -0.0f`（数值 0）。
- 发布成功返回 `Status::ok()`；本次 send 至多一次 publish。

### `makeRos2VelocityWireMessage(command, yawOffsetRad)`

实现位于 `src/hal/common/mavros/Ros2MavrosWire.cpp`，复用已锁定的 `velocityCommandToMavrosSetpoint(command, yawOffsetRad)`：

```text
setpoint = velocityCommandToMavrosSetpoint(command, yawOffsetRad)   // 旧 velocityToNed 数学
wire.velocityEnu*     = (setpoint.velocityNedMps.y,     setpoint.velocityNedMps.x,     -setpoint.velocityNedMps.z)
wire.accelerationEnu* = (setpoint.accelerationNedMps2.y, setpoint.accelerationNedMps2.x, -setpoint.accelerationNedMps2.z)
wire.yawEnuRad        = wrapAngleRad(pi/2 - setpoint.yawNedRad)
wire.yawRateNedRadps  = setpoint.yawRateNedRadps   // 当前恒为 0
wire.typeMask         = setpoint.typeMask          // 2503（零加速度）或 2055（非零加速度）
wire.sequence         = command.header.sequence
```

- 轴向 `(y, x, -z)` 与 MAVROS 2 `setpoint_raw/local` 的 ENU↔NED 重标记一致（已核对上游 `transform_frame_enu_ned`）。因此 `offset=0` 时命令 ENU 往返恒等；`offset != 0` 时 ROS 字段恰为 `Rz(offset) * command ENU`，yaw 为 `wrap(command.yaw + offset)`，插件再转回 NED 得到冻结参考。
- `velocity/accel` 的示例（命令 ENU `(0.1, 0, 0.2)`、yaw 0）：offset 0 → `(0.1, 0, 0.2)`/yaw 0；π/2 → `(0, 0.1, 0.2)`/yaw π/2；π → `(-0.1, 0, 0.2)`/yaw π；-π/2 → `(0, -0.1, 0.2)`/yaw -π/2。
- `Ros2VelocityWireMessage` 结构**没有 `sessionId` 字段**；sessionId 仍通过 `MavrosVelocitySetpoint.sessionId` 透传，但不会出现在 ROS wire 上（`PositionTarget` 无此字段）。`sequence` 保留。
- **无效输入策略**：`command.header.valid == false`，或 `velocityEnuMps`/`accelerationEnuMps2`/`yawEnuRad`/`yawRateRadps`/`yawOffsetRad` 任一非有限时，抛 `std::invalid_argument`（不返回 mask=0 的报文，避免被误当成有效零速指令）。mapper 返回 2503/2055 之外的 mask 时抛 `std::logic_error`（防御性，不应发生）。sink 捕获 `std::invalid_argument` 后返回 `ros2_velocity_command_invalid:<what>` 并拒发。

与旧实现对照：`sendSetpoint` 的 `nedToEnu(v) = (v[1], v[0], -v[2])`、`yaw = wrap(pi/2 - yawNed)`、`yaw_rate = -values["yaw_rate"]`、`coordinate_frame=1`、位置恒 0、加速度/速度 ENU 字段，本实现保持一致；`MavrosSetpointMapper` 的旧数学未改动。唯一有意的差异：旧实现 `type_mask` 恒为 2503 导致加速度前馈字段被飞控忽略；新实现非零加速度时改用 2055 使前馈真正生效（与旧实现 2055 路径对齐）。

## 线程模型与生命周期

- `start()`：参数/图初始化完成后启动一个 `std::thread` 运行 `SingleThreadedExecutor`。spin 线程循环执行有界 `exec->spin_all(50ms)`，入口条件 `!stopRequested && rclcpp::ok()`；`stop()` 先置 `accepting=false`、`stopRequested=true` 再 `exec->cancel()`，随后 join。**不再使用裸 `exec->spin()`**，因此即使 `cancel()` 早于 spin 进入也不会丢失唤醒、不会永久 join。
- `stop()`：幂等；并发 `stop()` 的后来者等待至 `Idle`；**join 期间不持生命周期锁/共享锁**；join 完成后才清空 publisher/node/缓存并（若本对象拥有 rclcpp）调用 `rclcpp::shutdown()`。停止摘要以 INFO 日志打印（telemetry/nav/tmf 帧数、invalid 数、setpoints、zero/future stamp、TMF 格式丢弃数）。
- 析构调用 `stop()`。**不要从任何 ROS 回调、用户 handler 或其它由 bridge 回调线程调用的代码中直接调用 `stop()`/析构 bridge**（会对 spin 线程自 join）。
- `stop()` 后 `isRunning()==false`、`createCommandSink()==nullptr`；既有 sink 的 `send()` 返回错误（已 close 或 `ros2_bridge_not_running`）。
- **rclcpp 所有权**：仅当 `start()` 发现 `!rclcpp::ok()` 时调用 `rclcpp::init(0, nullptr)` 并记录 `ownsRclcpp`；`stop()` 仅在该对象拥有时 `rclcpp::shutdown()`。若外部已 `rclcpp::init`（`ok()==true`），bridge 不初始化也不关闭外部上下文；此模式下 stop 后可再次 start（外部上下文仍在）。
- **重启限制**：一旦本实例执行过进程级 `rclcpp::shutdown()`，同实例再次 `start()` 固定返回 `Status::error("ros2_bridge_process_shutdown_completed")`。这是为了避免 Jazzy/Fast DDS 下关闭后立即重建节点的 `rclcpp::init` 可能长时间阻塞（实测曾出现）；需要重启时请重启进程，或由外部保持 rclcpp 上下文初始化（此时 bridge 不拥有 shutdown）。
- 同一进程内不支持多个 `Ros2MavrosBridge` 各自管理 init/shutdown；进程级 init 所有权假定同一时刻只有一个 bridge 拥有者。若必须共存，请由外部统一 init/shutdown，所有 bridge 以外部所有权启动。
- 回调线程：单个 executor 线程；用户 handler 在释放共享锁后调用（handler 内可安全投递到 runtime 的线程安全入口）；handler 抛异常会被捕获并限频记录 ERROR，不会杀死 executor 线程。回调入口会检查 `accepting`，stop 开始后新回调直接返回。
- `send()` 与回调共享状态用 `std::mutex` 保护；发送全段持锁，保证与 stop/其它 sink 不交错；不持锁调用用户 handler。

## 已知限制与未验证项

- **未运行真实 MAVROS/PX4/设备**：未验证真实 `/mavros/state`/`extended_state`/`imu/data` 的 header.stamp 行为、真实 MAVROS 插件 QoS/订阅匹配、真实飞控控制响应；smoke 仅在独立 DDS domain 的本机环回内运行。本适配器不发送模式/解锁/参数请求，因此不会改变飞控状态，但真实上链正确性需实机/台架验证。
- **输入时间戳要求**：state/extended/IMU/Odometry/velocity_local/TMF 的 `header.stamp` 必须非零且不超过 `rosNow+100ms`；若真实 MAVROS 某些插件不填 header.stamp，消息会被丢弃（计数/日志），表现为遥测缺失/超时。`node->now()` 必须已就绪（`use_sim_time` 需外部先初始化 `/clock`）。
- **PX4 速度估计依赖 MAVROS `local_position/velocity_local`**：MAVROS 2.15.1 的线速度数值为 local ENU（`header.frame_id` 实际标为 `base_link`，见 MAVROS PR #2342；该 PR 已于 2026-10-23 合并，ros2 分支新版将 `header.frame_id` 改为世界系，但数值仍为 ENU；本桥忽略 `frame_id`、按数值语义解释，两版均适用）。真实 MAVROS 该话题的 QoS、时间戳、发布频率、坐标约定与丢包行为**未在真实设备上验证**；若 MAVROS 未发布 `LOCAL_POSITION_NED` / 该话题，则 `px4VelocityEstimateValid=false`，`real_hardware` 下运行时会保持不发指令（不伪造速度）；`onboard` dry_run 下不发送真实输出。`px4RestartEpoch=frameResetEpoch=0`、`NavigationState.frameResetEpoch=0` 仍不检测 PX4 重启/参考系重置。F-04 真实路径环回已验证，真实 MAVROS/PX4 端到端 **未验证**。
- **TMF**：仅支持 16UC1 小端、16×16/32×32、行跨度>=width*2 或 step=0；calibrationVersion 为空，真实发布端标定/来源未核实；全零→InvalidMeasurement（非 ConfirmedNoTarget）；桥不做 stale 丢弃；不支持格式仅丢弃并计数/日志（无公共 counter 访问器）。
- **遥测**：`state` 新鲜度基于其映射 sampleTime（不是本地接收时间）；状态帧本身映射后若 age<0（轻微未来）不算新鲜；`header.valid` 与 `linkConnected` 独立；`armed/offboard` 在 state 过期时清零，不保留旧值。
- **sink/graph**：冲突检查依赖 ROS graph cache 的 `count_publishers` 与 `get_subscription_count`，刚启动/图变化瞬间可能因缓存滞后返回 `publisher_conflict:local=0/2` 等错误（fail-closed，不发送）；不对发布者身份做进一步端点核验，不检查 loopback/hardware 授权（由 `OutputGate` 的 `RealHardware`/`hardwareVerified` 与部署配置负责）。
- **QoS**：SensorDataQoS 为 best-effort/depth 5；高负载下可能丢帧，不重试；不要依赖可靠传输。
- **序列语义**：state/extended 回调消耗 telemetry 序号、丢弃/非法帧消耗各自源序号，因此输出序号不一定连续；如需连续帧计数请用业务层/数据总线计数。
- **多 sink/多 bridge**：sink 共享 publisher；多 gate 并发使用同一 bridge 的不同 sink 不在安全保证内。多个 bridge 进程级 init 所有权不协调。
- **real_hardware 缺失速度估计：短时保持、连续缺失超时闭锁（R5-01）**：短时缺失（< `algorithm.timing.velocity_feedback_timeout_ms`，默认 3000 ms）按旧 `_velocityReady` 语义保持——暂停新 Flight 指令、不闭锁、仅 1 s Warn+`lastError`+`velocityFeedbackUnavailable`≈50/s；连续缺失达到该阈值则 `fail("px4_velocity_estimate_unavailable_timeout")` 闭锁（`FaultLatched`、gate cancel）。若话题/插件/QoS/timesync 配错，最长约 3 s 后闭锁（无需操作员长时间兜底；短时瞬断不误杀）；健康监测仍不消费 `velocityFeedbackUnavailable`。自动闭锁阈值 3000 ms 可配但无关闭开关，需台架标定；MAVROS `velocity_local` 发布频率需满足 150 ms 窗口（>`6.7 Hz）；新任务/会话重置未就绪计时（R6-02/R6-04）。
- **非法 stamp 的 NaN/Inf 速度帧（R5-06）**：先在时间映射处按丢弃规则丢弃（共享 `droppedZeroStamp`/`droppedFutureStamp`），旧有效缓存最多保留到 `mavrosVelocityTimeout`（默认 150 ms）；与其它输入“非法时间戳=无信息”策略一致。
- **velocity 选项为代码选项（R5-04）**：`mavrosVelocityLocalTopic`/`mavrosVelocityTimeout` 未从 YAML 接线（默认 150 ms）；0/负 timeout 与空/绝对 leaf 均在 `start()` 被拒绝（零 timeout 不再被接受为“禁用”）。
- **其他**：`PosTarget.header.frame_id` 未赋值（空）；wire 无 sessionId；`Ros2MavrosBridge` 未暴露公共计数器/统计 API（仅停止摘要日志，含 velocity 计数）；`start()` 参数校验覆盖 clock/nodeName/mavrosNamespace/vioOdomTopic/tmfTopic/mavrosVelocityLocalTopic 非空、mavrosVelocityLocalTopic 相对 leaf、mavrosVelocityTimeout > 0，未对 state/extended 超时正值做额外校验；smoke 未覆盖所有错误分支（例如 attitude publisher 冲突、publish 失败、非有限 sink 输入等已由代码路径/单测覆盖的静态检查）。

## 验证记录（2026-12-29，WSL Ubuntu-24.04）

- 工具链：g++ 13.3.0；ROS 2 Jazzy（rclcpp 28.1.22、mavros_msgs 2.15.1）；Eigen 3.4；GTest 1.14；默认 RMW `rmw_fastrtps_cpp`。
- 语法检查（仅语法，ROS 头文件用 `-isystem` 隔离）：`g++ -std=c++20 -fsyntax-only -Wall -Wextra -Wpedantic -Wshadow` 对 `Ros2MavrosWire.cpp`、`Ros2MavrosBridge.cpp`、`Ros2MavrosWireTest.cpp` 均成功（`WIRE_SYNTAX_OK`/`BRIDGE_SYNTAX_OK`/`TEST_SYNTAX_OK`）。
- 单元测试：独立 GTest 可执行构建并运行，**7/7 tests PASS**（`Ros2MavrosWireTest`：mask/sequence、offset=0 往返、offset 0/π/2/π/-π/2、任意 offset 与旧 mapper 对照、±π 边界 yaw、yawRate 零语义、非法输入抛 `invalid_argument`）。
- Smoke：独立 DDS domain（173 与 174）本机环回，**`Ros2BridgeSmoke PASS`** 两次。覆盖并观察到：
  - state/extended/IMU/Odometry/TMF 正常映射；`valid telemetry seq=11`、`valid navigation seq=2`、`valid tmf16 seq=2`；
  - F-04 MAVROS 速度：发布 `velocity_local` local ENU (0.3, 0.2, 0.05) → 遥测 `px4VelocityEstimateValid=true`、`px4VelocityNedMps=(0.2, 0.3, -0.05)`；发布 NaN 线速度 → 在 350 ms 内（<500 ms 缓存超时）即 `estimateValid=false` 且向量清零；`mavrosVelocityTimeout=500 ms` 内未更新速度（仅 IMU/state 新鲜）→ 回落 `estimateValid=false`；
  - F-04 选项负向（smoke 断言）：空 topic → `ros2_bridge_velocity_topic_empty`；绝对 topic → `ros2_bridge_velocity_topic_must_be_relative`；timeout=-1 → `ros2_bridge_velocity_timeout_negative`；timeout=0 → `ros2_bridge_velocity_timeout_zero`（均在进入 rclcpp init 前拒绝）；
  - state 缺失、state/extended 过期时遥测 `valid=false` 且控制回读 fail-closed；姿态范数 1.5 超容差时 `valid=false` 且姿态回落单位四元数；
  - 零/未来 stamp 被丢弃并计数：`dropped_zero_stamp=5`、`dropped_future_stamp=3`，未伪造 sampleTime；
  - TMF 16×16 与 32×32 原始码值保真；`mono8` 丢弃并计数/日志（`dropped_tmf_format=3`）；
  - sink：无订阅者时 `ros2_setpoint_no_subscriber` 拒发；有订阅者时（带非零加速度命令）发送 `type_mask=2055 yaw=0.95 yaw_rate=-0`，字段与 `makeRos2VelocityWireMessage` 及 `Rz(offset)` 预期一致；额外 local 发布者导致 `ros2_setpoint_publisher_conflict:local=2` 拒发；`close()` 后发送被拒；
  - 生命周期：owned init 的 `stop()` 调用 `rclcpp::shutdown()`（`rclcpp::ok()==false`），同实例 restart 返回 `ros2_bridge_process_shutdown_completed`；外部 init 模式下 stop 不关闭外部上下文，且可再次 start/stop；
  - 停止摘要日志（示例）：`telemetry=7 (invalid=5) navigation=2 (invalid=1) tmf=2 setpoints=1 dropped_zero_stamp=5 dropped_future_stamp=3 dropped_tmf_format=3`。
- 未执行：真实 MAVROS/PX4/设备启动与上链；真实硬件解锁/切模式/参数写（本实现不提供这些能力）；Gazebo/SIH 闭环；CycloneDDS 或跨主机 DDS 验证。

## TMF 输入（纠偏后新增）

Ros2MavrosBridge 同时订阅 `tmfTopic`（旧 `sensor_msgs/Image` `16UC1` 斜距图）与 `tmfRawTopic`（默认 `/boom_birds/tmf_raw`，`encoding="tmf8829_v1"` 原子契约），由 `TmfRosInputBridge` 分派并逐源 gate；字节布局、掩码/无回波/三编码语义与拒绝原因见 `TMF_INPUT_CONTRACT.md`。旧 16UC1 路径保持保守（无逐区掩码/noReturn=false）；真实驱动/发布端未迁。
