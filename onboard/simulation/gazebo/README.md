# onboard/simulation/gazebo — Gazebo 场景、传感器契约、评价与启动资产（C2）

更新于 2026-12-30。175 g 世界的相机、下视扫描线、IMU 和视觉进程已在本机运行。`--px4` 可同时检查未解锁的 MAVROS 状态和位姿。[复现命令](../../../tools/README.md#gazebo-传感器)与[验证结果](../../docs/VERIFICATION.md)。机体世界生成、PX4 参数覆盖与 OpenVINS 仍需外部提供。

两个传感器 launch 均可显式传 `keep_boost_thread:=true`。本机 Harmonic 退出时曾在 Boost.Thread 的地址范围内崩溃。该参数只给 Gazebo server 预加载系统 `libboost_thread`，默认关闭。启用前核对系统动态库版本。

### 前向测距

ROS 2 构建安装 `bb_gazebo_tmf`。单独启动该节点，要求世界提供前向深度相机，并另配 `ros_gz_bridge` 将轴向深度送到 `/boom_birds/sim/tmf_axial`。默认机体桥接模板不含该话题。输入为小端 `32FC1` 米，宽高比 4:3，对角视场 80°。本次使用 128×96 图像，远裁剪面 5.2 m。

节点采样各区中心，将轴向距离换算成斜距，保留原时间戳，以 `tmf8829_v1` 发布到 `/boom_birds/tmf_raw`。`zones_per_side` 默认为 32，可选 16。NaN、零和负值为无效区，所有区均为正无穷或超量程才标记整帧无回波。

`bb_onboard --gazebo-clock` 仅支持无输出授权的 `dry_run`，使用 `/clock` 调度。单独启动 `bb_vision` 时设 `use_sim_time:=true`。检查 MAVROS 各插件与图像、IMU 采用相同时间基准。仿真测距接收与 OpenVINS 的结果见[联测记录](../../docs/VERIFICATION.md#175-g-传感器与-openvins)。

## 1. 环境事实（2026-12-29 实测，只读探测）

| 项 | 实测结果 |
| --- | --- |
| Gazebo | `/usr/bin/gz` 可用；`GZ_CONFIG_PATH=/usr/share/gz gz sim --versions` → **8.15.0**（Harmonic）。`source /opt/ros/jazzy/setup.bash` 会把 `GZ_CONFIG_PATH` 改成 ROS vendor 路径，直接运行系统 `gz` 会报无可用命令；launch/validate 脚本显式使用 `/usr/share/gz`。 |
| ROS 2 | Jazzy；已安装 `ros_gz_bridge`、`ros_gz_image`、`ros_gz_interfaces`、`mavros`、`mavros_msgs`；**没有 `ros_gz_sim` 包**（所以 launch 直接调用 `gz sim`，用 `ros_gz_bridge` 的 `parameter_bridge` 二进制）。 |
| PX4 SITL | 源码/构建在 `/home/waterc/workspace/PX4-Autopilot`；二进制 `build/px4_sitl_default/bin/px4` 存在，git `15bc57098c`；`gz_plugins`、`etc`、`rootfs`、`Tools/simulation/gz/models` 均存在。未启动 PX4。 |
| 旧 Gazebo 资产 | `companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027` 约 206 MB，仍在旧源码树；未复制。`worlds/rmuc2027*.sdf`、`config/aircraft_340g.yaml`、`foreground_gui.config` 已逐字节复制（SHA-256 核对一致）。 |
| SDF 离线校验 | `gz sdf -k`（`GZ_CONFIG_PATH=/usr/share/gz`，`SDF_PATH` 指向旧 `assets/rmuc2027/models` + PX4 models）对两个迁移 world 均输出 `Valid.`，exit 0。 |
| Gazebo 有界冒烟 | 无传感器 PX4 `worlds/default.sdf`（`gz sim -s -r --iterations 10`）**exit 0**，说明 Gazebo server 本身可启动；但对已有生成传感器世界 `/home/waterc/workspace/Boom_Birds-local/bb_data/rmuc2027-radar-20261221-01/flat-world/trial1/world.sdf` 用 `--headless-rendering` 运行（软件渲染 `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` 与默认后端各一次）均 **SIGSEGV，exit 139**；日志 `/tmp/bb-gz-smoke.log`、`/tmp/bb-gz-smoke2.log` 仅见 `gz_frame_id` 警告，无 core 保留，进程已清理。渲染/生成世界插件或模型哪一项导致崩溃尚未隔离。**未完成任何真实传感器/飞行实跑，不能宣称 Gazebo 传感器链路可用。** |
| launch 离线校验 | `gazebo_validate.sh` PASS；`ros2 launch ... --show-args` 两入口均 OK；`preflight_only:=true` 在已有生成机体世界上通过（未启动进程）；迁移的 `rmuc2027.sdf`（仅地形）被明确拒绝。 |

上述 SIGSEGV 对应 12-29 的启动方式。12-30 的复查和处理方式见本文开头。

## 2. 已迁移功能与状态

| 功能（矩阵行子项） | 旧实现 | 新实现 | 状态 |
| --- | --- | --- | --- |
| 场景/合成房间/障碍/森林布局校验 | `gazebo_fixture.py` 的 `range_3m/range_5m` 生成参数、`forest_scenes.py`、`config/forest_scenes.yaml` | `gazebo_scenes.yaml`、`loadSceneCatalog` / `SyntheticScene` / `ForestProfile` | **IMPLEMENTED / L1 VERIFIED**；动态世界生成未迁 |
| 场地元数据、候选目标绑定与 S00–S09 用例 | `gazebo_arena.py`、`config/arena/rmuc2027*.yaml` | `gazebo_arena.yaml`、`gazebo_arena_scenarios.yaml`、`loadArenaConfig` / `loadArenaScenarios` / `bindLocalGoals` | **IMPLEMENTED / L1 VERIFIED**；82 文件资产 SHA-256 清单校验未迁；网格碰撞/真实可达性未迁 |
| 场景点云静态可达性（6/26 邻域、膨胀、顶棚、容差） | `scene_reachability.py` | `GazeboReachability.*`（`GridSpec`、`checkReachability`） | **IMPLEMENTED / L1 VERIFIED**（旧向量逐项对照） |
| 传感器 rig 契约（内参/基线/外参/投影/速率/运动档/门限） | `gazebo_fixture.py`、`gazebo_replay.GATES` | `gazebo_sensor_rig.yaml`、`GazeboConfig.*`（K/P、双目投影、`rigMotionVelocity`、gates、隔离话题） | **IMPLEMENTED / L1 VERIFIED** |
| 真值/估计位姿评价、深度距离残差、IMU 真值一致性、诊断日志 | `gazebo_evaluate.py`、`gazebo_fixture.checkImuTruth` | `GazeboEvaluation.*`：`evaluatePoseErrors`、`evaluatePoseGates`、`evaluateDepth`、`checkImuTruth`、`parse/loadEstimatorDiagnostics` | **IMPLEMENTED / L1 VERIFIED**；ROS bag/图像解码与 OpenVINS/深度进程编排未迁 |
| 四组场景 matrix 汇总、真值白名单隔离、指纹/门限一致性 | `gazebo_matrix.py` | `GazeboMatrix.*`：`summarizeMatrix`、`inferMatrixCaseFromSdf` | **IMPLEMENTED / L1 VERIFIED**；真实录制目录/进程产物采集未迁 |
| 任务级距离/到达/碰撞/轨迹/门控评分 | 旧 `gazebo_evaluate` 无到达/碰撞/评分；任务评分散在 `flight/evaluation/*` 与旧站点 | `evaluateMissionTruth`：终点/最小目标距离、到达时间、AABB+地面碰撞、轨迹门限、三等同权门 `gateScore` | **IMPLEMENTED / L1 VERIFIED（新组合，非旧任务评分等价迁移）** |
| 机体目录（175g/340g 质量、推力、力矩比、资产路径） | `flight/config/airframes/*.json`、`tools/gazebo/gazebo_airframe.py`、`aircraft_340g.yaml` | `gazebo_airframes.yaml`、`loadAirframeCatalog`；`config/aircraft_340g.yaml` 原样参考 | **IMPLEMENTED / L1 VERIFIED（配置）**；PX4 机体构建/参数覆盖未迁 |
| 启动入口 | `run_aircraft_motor_sitl.py` 等 | `gazebo_sitl_mission.launch.py`、`gazebo_sensor_bench.launch.py`、桥接与校验脚本 | PARTIAL，已在旧平地世界核对传感器和 PX4 未解锁遥测，未验证该机体飞行 |
| 旧 `gazebo_texture`（CAD→OBJ/纹理派生） | `gazebo_texture.py`（OpenCV/STL/资产） | 未迁 | NOT_STARTED（依赖 206 MB 资产与 OpenCV 几何生成） |
| 前视 TMF / 下视测距 / 光流 / 传感器噪声 | `flight/simulation/sensors/*` | `gazebo_airframe_bridge.yaml.in`、机体世界适配 | PARTIAL，前向深度需另接 `bb_gazebo_tmf`。已接 `down_range_grid` 到 `/boom_birds/sim/down_range_grid`。此世界的 ROS LaserScan 只有 5 个值，不能取代原 5×5 阵列、前向 TMF 或光流。 |
| 旧 `gazebo_fixture.prepare` 动态生成 sensor_world/相机标定/bridge | `gazebo_fixture.py` | 仅迁移契约与静态桥接/场景配置；动态生成未迁 | BLOCKED（缺传感器运动插件 `libbb_sensor_motion.so` 的迁移/构建与 OpenVINS 标定模板） |

### 真值隔离边界（构建图 + 类型 + 话题）

- `simulation/gazebo/*.cpp` 由 `onboard/CMakeLists.txt` 的 `BB_SIM_SOURCES` 自动编入 `bb_sim_core`（未改 CMake）。
- `bb_app_core` 不链接 `bb_sim_core`；`bb_core`/`bb_onboard` 只链接 `bb_app_core`；仅 `bb_core_sim`/`bb_simulation` 经 `bb_sim_app` 链接 `bb_sim_core`。`GazeboTest.cpp` 对 CMake 文本做静态守卫（去注释后检查），并 `static_assert` 评价/真值类型不是 `SimulationPayload` 的可构造替代。
- 本模块头文件只依赖 `inc/common/types/Geometry.hpp` 与标准库/yaml-cpp/Eigen，不依赖 Gazebo/ROS/OpenCV；不进入 `SimulationPayload`（`VehicleTelemetry`/`NavigationState`/`TmfRawFrame`）。
- 真值话题固定为 `/gazebo/evaluation/odometry` 与 `/gazebo/evaluation/depth`（`kTruthOdometryTopic`/`kTruthDepthTopic`）。`gazebo_bridge.yaml` 仅把 `/gz/bb/truth`、`/gz/bb/depth/image` 映射到这两个评价话题；`gazebo_airframe_bridge.yaml.in` **不发布**真值。回放白名单不得包含真值话题（配置校验 + matrix 测试 + validate.sh 静态检查）。
- 评价器/矩阵只接受已提取的样本（`PoseSample`/`ImuSample`/ROI 深度帧/证据结构），不订阅 ROS；真值只在评价侧，不进入控制或 MAVROS 输入。

## 3. C++ API 与配置

| 头文件 | 主要入口 | 说明 |
| --- | --- | --- |
| `GazeboConfig.hpp` | `loadSensorRigConfig`、`loadSceneCatalog`、`loadArenaConfig`、`loadArenaScenarios`、`loadAirframeCatalog`、`validateSensorRig`、`cameraInfoK/P`、`projectStereoPixel`、`rigMotionVelocity`、`bindLocalGoals` | 严格 YAML 校验（未知/重复键、缺失键、非有限值、非法尺寸/范围、正交外参、目标绑定一致性、planning-only 门控）；错误为 `GazeboConfigError`，含 `[file=...] [key=...]`。 |
| `GazeboReachability.hpp` | `GridSpec::validate/shape/originM`、`checkReachability`、`toString(ReachabilityVerdict)` | 原始完整点云体素检查；返回 `START_OCCUPIED`/`GOAL_OCCUPIED`/`CORNER_ONLY`/`DISCONNECTED`/`REACHABLE`；非有限/空点云、越界起终点、非法网格抛 `std::invalid_argument`。 |
| `GazeboEvaluation.hpp` | `evaluatePoseErrors`、`evaluatePoseGates`、`checkImuTruth`、`parse/loadEstimatorDiagnostics`、`evaluateDepth`、`evaluateMissionTruth` | 见下节；不依赖 ROS/OpenCV/Gazebo。 |
| `GazeboMatrix.hpp` | `makeMatrixGeometry`、`inferMatrixCaseFromSdf`、`summarizeMatrix`、`expectedMatrixCases` | 四组 `range_3m/5m × nominal/gentle` 汇总；缺组合/异常组合/白名单含真值/非 noiseless/几何/种子/噪声/速率/门限/estimator profile/进程退出不一致均不通过。 |

### 3.1 配置文件

| 文件 | 来源/内容 |
| --- | --- |
| `config/scenarios/gazebo_sensor_rig.yaml` | 640×480、fx/fy=420、cx/cy=319.5/239.5、baseline=0.0676718 m、左目光心 `[0.1, baseline/2, 0]`、光学→FLU 旋转、20/10/200 Hz、重力 9.81、RTF 0.2、static/nominal/gentle 运动档（5–40 s、2 s ramp）、旧 `GATES`、真值/回放话题白名单。 |
| `config/scenarios/gazebo_scenes.yaml` | 旧 `range_3m/range_5m` 房间的 floor/walls/3 个 obstacle 轴对齐盒与 `front_wall_pose_x_m`（中心平面 3.2/5.0，与旧 matrix 读取的 pose x 一致）；旧 `forest_scenes.yaml`（reference_30m/dense）。 |
| `config/scenarios/gazebo_arena.yaml` | RMUC2027 场地元数据（`planning_only`、`execution_enabled=false`、world/model URI、碰撞包围盒、三角形/模型数量、`asset_source` 相对路径指向旧树 206 MB 资产、限制说明）。 |
| `config/scenarios/gazebo_arena_scenarios.yaml` | S00–S09 十个候选/故障用例；从 READY 参考位姿与 FLU 偏移离线绑定目标并校验候选坐标（1e-6 m）；禁用执行；fault/base_case 引用与类型校验。 |
| `config/scenarios/gazebo_airframes.yaml` | 175g/340g 质量、推力、力矩比、SIH 间隙、资产环境变量/默认路径（旧运行区，不复制）。 |
| `simulation/gazebo/worlds/rmuc2027.sdf`、`rmuc2027_targets.sdf` | 与旧树逐字节一致（SHA-256 已核对）；`rmuc2027_targets.sdf` 仅 7 个可视图标，**不作感知评估**。 |
| `simulation/gazebo/config/aircraft_340g.yaml` | 旧相机/下视/光流/测距外参参考原样复制；当前仅作参考，未接入 C++ 加载器或 PX4 机体生成。 |
| `launch/gazebo_foreground_gui.config` | 旧前台 GUI 配置原样复制；`gui:=true` 时使用。 |

### 3.2 评价语义（与旧 `gazebo_evaluate.py` 对照）

- **位姿对齐**：估计先裁剪到真值时间范围；真值位置线性插值、姿态 SLERP；用第一条重叠估计的偏航差做 Rz 对齐、首位置平移对齐；**不拟合尺度**（`scaleFitted=false`）。要求真值时间严格递增（旧 `evaluate` 在读入真值后先按时间戳去重；C++ 层把去重责任留给调用方并显式校验）。
- **指标**：位置 RMSE、P95（numpy 默认 linear 分位）、终点误差、姿态 P95（deg）、参考轨迹行程、最大姿态间隔、0–45 s 每 5 s 时间窗 RMSE/最大值；`yawAlignmentRad = yawTrue - yawEst`（不 wrap）。
- **VIO 门限**：旧 `evaluate()` 的样本数、首姿态相对采集首帧的耗时、覆盖率（`min(1, samples / max(剩余图像帧数,1))`）、位置 RMSE、终点、姿态 P95、`require_visual_updates`。
- **IMU 真值校验**：真值位置一阶/二阶差分（非均匀二阶中心差分，端点一阶）与 SLERP 姿态；比力 `R*accel + [0,0,-9.81]`；P95 门限 0.05 m/s²、0.02 rad/s、世界加速度行程 >0.05、高度行程 >0.01 m。
- **深度距离误差**：输入为已按 ROI `[40,200)×[60,280)` 裁剪的观测/真值（长度 160×220=35200）；只统计真值有限且 ∈[0.2,15] m、观测有限的像素；输出绝对值中位/P95、带符号中位、有效像素比、按 `[0.2,2)/[2,3)/[3,4)/[4,6)/[6,15)` 参考距离分桶误差、合约（`32FC1`、320×240、非 inf、非零）与旧门限 pass。旧 `evaluate` 的 ROS bag 读取、图像解码/缩放、OpenVINS 进程与 `gates.json` 装载未迁。
- **诊断日志**：与旧正则等价：ANSI 颜色剥离、`successful initialization`、`[ZUPT]: accepted/rejected`、`MSCKF update (N feats)` 帧数/非零更新帧/总特征/最近 100 帧非零数、最后 `bg/ba`；`msckfNonzeroUpdateFrames==0` 不算有效视觉更新。
- **matrix**：`GEOMETRY` 指纹含 width/height/fx/fy/cx/cy/baseline/image_rate/imu_rate/camera_to_imu_rotation/left_camera_position/seed/sensor_noise；缺组合、意外组合、不同 estimator/depth profile、几何/种子/噪声/速率不一致、门限不一致、manifest 与保存 world 不一致、回放白名单含真值、进程退出非 `{openvins:0,depth:0,playback:0}`、无视觉更新、算法 fail 均不通过。兼容 manifest 缺字段时从 `sensor_world.sdf` 的 `front_wall` pose 与 `SensorMotion` 插件参数识别（atol 1e-10）。
- **任务级评价（新组合）**：`evaluateMissionTruth` 用真值轨迹计算到目标的最小/最终距离、首次进入 `arrivalRadiusM`（默认 0.30 m，旧 `goal_tolerance_m`）时间、地面以下与 AABB（默认机体半径 0.08 m，同新自研仿真假设）碰撞样本、与真值轨迹的 `PoseErrors`；轨迹门只取 RMSE/终点/姿态 P95；到达/无碰撞/轨迹三门等权，`gateScore = 通过数/3`。**这不是旧 `flight/evaluation/score_plan.py` 的比赛/任务评分，也未迁移旧站点评分规则。**

### 3.3 可达性语义

- `GridSpec`：原点 `(-sx/2,-sy/2,ground)`，体素 `shape=ceil(size/res)`，最多 3200 万体素；`ceiling > -0.5` 时 `height=floor((ceiling-ground)/res)-1`，要求 `0 < height <= shape.z`。
- 点云非空且有限；地图外点忽略但计入 `pointsInsideMap`；起点/终点索引须在地图内，否则抛错；起终点在顶棚外或体素被占 -> `START_OCCUPIED`/`GOAL_OCCUPIED`，`reachable*` 为空。
- 膨胀为切比雪夫半径 `ceil(inflation/res)`（与 `scipy.ndimage.maximum_filter(size=2*steps+1, mode='constant')` 等价，采用可分离滑动窗口实现）；`free = ~inflated[:,:,:height]`。
- 6/26 邻域从起点 BFS；`REACHABLE` 优先（6 邻域可达），否则 `CORNER_ONLY`（仅 26 邻域可达），否则 `DISCONNECTED`。容差球按体素中心到目标的盒距离 `<= tolerance` 筛选；对角线用例在 tolerance=0 时 26 邻域容差可达（目标体素中心到目标盒距离为 0），6 邻域不可达，与旧 scipy 组件语义一致。

## 4. 启动入口（onboard/launch/gazebo*）

### 4.1 `gazebo_sitl_mission.launch.py`（完整组合）

组合 Gazebo server（+可选 GUI）+ `ros_gz_bridge` + PX4 SITL + MAVROS + `bb_onboard`。**不生成机体/世界，不修改 PX4 参数，不解锁**；对缺失资产 fail-closed，不假装可运行。

前置条件（脚本在启动任何进程前检查）：
1. `world:=<生成 world.sdf>`（或 `BB_GAZEBO_WORLD`）含 `<model name="<aircraft>">` 及相机/IMU 话题；迁移的 `rmuc2027.sdf` 仅地形，会被拒绝；必须提供旧 `run_aircraft_motor_sitl.py` / `prepare_task1_gazebo.py` 生成的机体世界或等价物。
2. `px4_dir` 下有 `build/px4_sitl_default/{bin/px4,etc,src/modules/simulation/gz_plugins}`。每次启动在输出目录下分配 `px4-*/`，实例 0 使用本机 UDP 14540 和 14580。
3. `/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge`、`/opt/ros/jazzy/lib/mavros/mavros_node`；`ros_gz_sim` 不需要。
4. 启用上位机时需 ROS 2 构建。可显式指定 `onboard_binary` 或 `BB_ONBOARD_BINARY`。安装目录下默认取同一前缀的 `bin/bb_onboard`。
5. 默认把 `gazebo_airframe_bridge.yaml.in` 的 `@WORLD@`/`@AIRCRAFT@` 渲染到 `<output_dir>/bridge.yaml`；显式 `bridge_config:=...` 可覆盖。模板要求世界存在 `/<aircraft>/left/image` 与 `/<aircraft>/downward/image`。

示例（**仅 preflight，不启动进程**；生成世界路径为本机已有只读资产，供核对，不随仓库交付）：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/waterc/workspace/Boom_Birds/onboard/launch/gazebo_sitl_mission.launch.py \
  world:=/home/waterc/workspace/Boom_Birds-local/bb_data/rmuc2027-radar-20261221-01/flat-world/trial1/world.sdf \
  output_dir:=/tmp/bb-gazebo-run preflight_only:=true
```

关键参数：`world`、`aircraft`（默认 `aircraft_175g`）、`world_name`（空则从 SDF 推断）、`px4_dir`、`px4_model`、`px4_sys_autostart`、`px4_speed_factor`、`mavros_fcu_url`、`mavros_target_system`、`mavros_plugin_allowlist`（默认 `[sys_status,sys_time,command,imu,local_position,setpoint_raw]`，同旧 `boom_birds_bringup/config/mavros.yaml`）、`mavros_params`、`bridge_config`、`bridge_template`、`onboard_config`、`onboard_binary`、`output_dir`、`gui`、`headless_rendering`、`launch_px4`、`launch_mavros`、`launch_onboard`、`resource_paths`、`gz_config_path`、`gz_partition`、`gz_ip`、`ros_domain_id`、`preflight_only`。

### 4.2 `gazebo_sensor_bench.launch.py`（传感器基准）

仅启动 Gazebo server（+可选 GUI）+ `ros_gz_bridge`，使用 `gazebo_bridge.yaml`；不启动 PX4/MAVROS/onboard。世界必须是旧 `gazebo_fixture.prepare` 生成的 `sensor_world.sdf` 或等价物（含 `/gz/bb/left/image`、`/gz/bb/imu`、`/gz/bb/truth` 与相机传感器）；迁移的 `rmuc2027.sdf` 或仅有相机但无 `/gz/bb/*` 话题的世界会被拒绝。本轮**未复制**旧 `libbb_sensor_motion.so` 或 `sensor_world.sdf`，故无内置可实跑世界。

`gazebo_bridge.yaml` 映射（相对旧 fixture 的直接化差异）：`/gz/bb/left/image → /boom_birds/stereo/left_raw`、right → `right_raw`、`/gz/bb/imu → /boom_birds/imu`、`/gz/bb/depth/image → /gazebo/evaluation/depth`、`/gz/bb/truth → /gazebo/evaluation/odometry`、camera_info → `left_raw/right_raw camera_info`；`/clock → /clock`。旧 `gazebo_capture` 的二次转发/分 bag 未迁，故本桥直接发布输入与评价话题；真值只进评价话题。

### 4.3 `gazebo_airframe_bridge.yaml.in`（机体桥接模板）

`/@AIRCRAFT@/left/image → /boom_birds/front_rect` 与 `/boom_birds/stereo/left_raw`（分别供新 `bb_vision` 与旧 OpenVINS 双目输入）；right → `/boom_birds/stereo/right_raw`；downward → `/boom_birds/down_rect`；camera_info → 对应 `front_rect`/`down_rect`/`right_raw`；`down_range → /boom_birds/platform/range`；world 内 IMU → `/boom_birds/sim/imu_flu`；`/world/@WORLD@/clock → /clock`。**不发布真值**。已知缺口：不生成 `/boom_birds/vio/odom_ego` 与 `/boom_birds/tmf_slant_mm`；`bb_onboard` 在缺少 VIO/TMF 时会 fail-closed，因此默认 `launch_onboard:=true` 仅能证明进程/参数编排，不能证明任务可执行。

### 4.4 `gazebo_validate.sh`（离线只读校验）

不启动 Gazebo/PX4/MAVROS/bb_onboard：检查文件清单、launch Python AST、YAML/bridge/真值隔离、`gz sdf -k`、`ros2 launch --show-args`、环境事实；设置 `BB_GAZEBO_WORLD` / `BB_GAZEBO_SENSOR_WORLD` 时额外运行 `preflight_only:=true`。本轮实际输出：SDF 两份 `Valid.`、两 launch `--show-args OK`、环境 `gz 8.15.0 / PX4 15bc57098c / ros_gz_bridge+mavros / ros_gz_sim MISSING`、两个 preflight OK。

## 5. 与 bb_simulation / bb_core / MAVROS 的接入边界

- **自研确定性仿真**（`bb_simulation` → `bb_core_sim`，链接 `bb_sim_app`/`bb_sim_core`）与 **Gazebo 模式**（`bb_onboard` 经 MAVROS/ROS 输入）是两条独立路径：本模块不把 Gazebo 真值喂给 `bb_core_sim`，也不把 `SimulationDriver`/`SimulationWorld` 接入 Gazebo launch。
- Gazebo 全链建议接入方式：PX4 SITL 经 `ros_gz_bridge` 与 Gazebo 交换 IMU/电机（PX4 自带 gz_bridge 插件）；MAVROS 连接 PX4（`fcu_url`）并向 `bb_core` 提供 `/mavros/state`、`/mavros/extended_state`、`/mavros/imu/data`、`/mavros/local_position/velocity_local`；外部 OpenVINS/EGO 提供 `/boom_birds/vio/odom_ego`，外部 TMF 发布端提供 `/boom_birds/tmf_slant_mm`；`bb_vision` 订阅 `/boom_birds/front_rect`、`/boom_birds/down_rect`。这些外部组件（OpenVINS/EGO/TMF 发布端、旧世界生成）不在本轮 C2 交付中。
- C1 的 `px4_sitl.launch.py`/`px4_sih.launch.py` 负责 PX4/SITL/SIH 基础启动；本文件不修改它们。若 lead 希望统一 PX4 启动逻辑，可将本 launch 的 Gazebo 世界/桥接/bb_onboard 组合并入 C1 入口或由 lead 选择使用本入口；两条路径不应同时启动同一 PX4 实例/partition。
- 真值隔离：本模块所有评价/真值类型只供仿真/离线评价；`bb_core`/`bb_onboard` 不链接 `bb_sim_core`；真值话题不在桥接/回放输入中。真值只能由录制/离线适配器传给 `evaluate*`，不得经 ROS 输入节点进入控制。
安装内容包括启动入口、两个世界、机体配置和桥接模板。生成世界与模型目录需单独提供。

## 6. 测试与验证

```bash
flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build \
  --target unit_GazeboTest -j2
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build/tests/unit_GazeboTest --gtest_color=no
# 结果：26 tests from 6 suites PASS；约 2.05 s（2026-12-29 实测）
```

- `GazeboConfigTest`（5）：rig 契约/门限、非法 YAML/几何参数拒绝、合成场景与森林布局、arena+10 用例目标绑定/故障/禁用执行、机体目录。
- `GazeboGeometryTest`（2）：旧 `test_gazebo_geometry` 的光学轴/基线/正视差/CameraInfo；运动档边界与 ramp。
- `GazeboReachabilityTest`（7）：旧 `test_scene_reachability` 的开阔连通、实墙断开、目标占用不迁移、膨胀闭缝、顶棚、对角接触 CORNER_ONLY、非法点云/越界起点/超大网格。
- `GazeboEvaluationTest`（6）：旧首姿态对齐不拟合尺度向量（RMSE<1e-12、姿态 P95<1e-10、放大 2 倍 RMSE>0.5）、VIO 门限、旧 IMU 正弦/纯重力向量、旧诊断日志向量、深度 ROI/分桶/合约/门限、任务到点/碰撞/轨迹/评分。
- `GazeboMatrixTest`（4）：旧缺组合/真值污染向量、完整四组合通过、几何/种子/噪声/门限/profile/manifest/进程/视觉更新失败、SDF 运动档推断。
- `GazeboIsolationTest`（2）：类型不可进入 `SimulationPayload`；CMake 构建图隔离守卫。
- 旧 `test_gazebo_geometry` 的 `prepareReplayConfig`/`estimatorDiagnostics` 中配置文本保留与 `test_gazebo_session` 的 `packagePath`/受控采集、`test_gazebo_texture` 未迁；已迁部分见上表。

## 7. 未完成 / 语义差异 / 风险

1. `gazebo_sitl_mission.launch.py` 的传感器与遥测测试关闭 `launch_onboard`，单独运行 `bb_vision --ros-args -p use_sim_time:=true`。x500 辅助起降用另一套默认世界和模拟导航，两个结果不能合并为 175 g 飞行验证。
2. **机体/传感器世界生成未迁**：旧 `run_aircraft_motor_sitl.py` 的模型构建、PX4 参数、世界生成，以及 `gazebo_fixture.prepare` 的 sensor_world/OpenVINS 标定、`libbb_sensor_motion.so` 未迁。launch 依赖外部生成世界并 fail-closed；这不是可直接从仓库启动的完整任务入口。
3. **VIO/TMF/EGO 发布端缺失**：airframe 桥接模板不产生 `/boom_birds/vio/odom_ego`、`/boom_birds/tmf_slant_mm`；bb_onboard 默认会阻塞。`front_rect`/`down_rect` 映射自 Gazebo 原始相机（仿真零畸变，等价于已校正）；真实外参/标定仍需 B2/C1 对齐。
4. **评价输入抽取未迁**：C++ 只处理 Pose/Imu/ROI 深度/证据结构；ROS bag 读取、图像解码/缩放、`sources`/`outputs` 目录、OpenVINS/深度进程编排、`gates.json` 装载与进程退出采集未迁；`poseErrors` 要求真值严格递增，调用方需先按时间戳去重（旧 `evaluate` 已去重）。
5. **任务指标为新组合**：旧 `gazebo_evaluate.py` 本身不计算到达/碰撞/`score`；`gateScore` 是本模块为离线汇总新增的三门通过比例，默认 0.30 m 到达半径与 0.08 m 机体半径是旧/新仿真假设，不是实机标定；旧 `flight/evaluation/score_plan.py` 等站点评分未迁。
6. **arena 资产未复制**：206 MB CAD 网格留在旧树，`asset_source` 指向旧树；未迁移 82 文件 SHA-256 核验、网格求交/连续可达性、纹理诊断（`gazebo_texture`）。`rmuc2027_targets.sdf` 是无碰撞可视调试图标，不应用于感知评估。
7. **bridge 直接映射差异**：sensor bench 桥不再经旧 `gazebo_capture` 二次转发，直接发布 `/boom_birds/stereo/left_raw` 等输入与 `/gazebo/evaluation/*` 真值；旧消费者若仍订阅 `/gazebo/left` 等中间话题需适配。`/clock` 使用 `/clock` 约定（旧 fixture）；若 Gazebo 仅发布 `/world/<name>/clock`，需按世界调整（airframe 模板使用 world 路径 clock）。`down_range` 旧映射 `sensor_msgs/msg/Range` 与 `gz.msgs.LaserScan` 的组合按旧 `bridgeConfig` 保留，未在运行中验证。
8. 机体世界的 `bridge.yaml` 由 launch 写入 `output_dir`，各批次需使用独立输出目录。

## 8. 文件清单

- C++：`GazeboConfig.{hpp,cpp}`、`GazeboReachability.{hpp,cpp}`、`GazeboEvaluation.{hpp,cpp}`、`GazeboMatrix.{hpp,cpp}`。
- 配置：`onboard/config/scenarios/gazebo_{sensor_rig,scenes,arena,arena_scenarios,airframes}.yaml`（新增；未改 `hover.yaml`/`obstacle.yaml`）。
- 资产：`simulation/gazebo/worlds/rmuc2027*.sdf`、`simulation/gazebo/config/aircraft_340g.yaml`、`launch/gazebo_foreground_gui.config`。
- Launch/校验：`onboard/launch/gazebo_sitl_mission.launch.py`、`gazebo_sensor_bench.launch.py`、`gazebo_bridge.yaml`、`gazebo_airframe_bridge.yaml.in`、`gazebo_validate.sh`。
- 测试：`onboard/src/tests/unit/GazeboTest.cpp`（26 用例，自动目标 `unit_GazeboTest`）。
