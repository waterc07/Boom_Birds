# 27UC 飞行台

在 Ubuntu-24.04 主工程根运行，保留这个 WSL 进程。

```bash
station=companion/ros2_ws/flight/rmuc2027_station
bash "$station/station.sh" serve
```

浏览器打开 [127.0.0.1:8765](http://127.0.0.1:8765/)。另一个终端可用 `bash "$station/station.sh" check` 检查或用 `stop` 关闭。Windows 报告目录 `reports/rmuc2027-vision-v1-20261220-01/` 的 `Open-Station.cmd` 会保持 WSL 进程并打开网页，`Stop-Station.cmd` 关闭本实例。没有开机自启。启动脚本使用 systemd 用户服务，运行中的航次持锁到评分和导出结束。

- 首页回放 F6。有仿真运行时优先展示实时数据。点时间轴事件暂停，方向键逐帧，空格播放或暂停。跟随看机身，斜视看航线，拖动旋转、滚轮缩放。没有 WebGL 时显示 ENU 平面轨迹。
- [F5 制动](http://127.0.0.1:8765/?run=F5&event=brake) · [F6 接地](http://127.0.0.1:8765/?run=F6&view=follow&event=contact&sensor=down) · [F6 最大误差](http://127.0.0.1:8765/?run=F6&event=worst)。青线为 Gazebo 真值，橙色虚线为估计。前视显示增亮，图像按保存帧号取最近过去帧，静态抽帧不能判断实际相机帧率。
- “启动仿真”提供预设 E1–E6、F1–F6，确认后启动本机 Gazebo + PX4 SITL。不接收飞控地址、路径或命令。关闭网页后继续飞行，刷新重连。网页复飞带时间戳，原始组保持不变。
- 实时数据约每 135 ms 请求一次，另有计算和网络耗时。实时计时从起飞指令开始，橙色段从停帧开始，缺即时停帧记录的旧版按制动确认开始。结束后用 events.json 补入准确停帧点，以离板 0.5 mm 为零点，ULog 自动上锁为终点。30 s 结果看完整评分。目标速度只针对东向故障段。返航 VIO 按恢复返航到对准前的可用时长计算。

## 空地测试

Windows 双击资料目录 `artifacts/rmuc2027-radar-20261221-01/Start-Station.cmd`。默认打开[空地测试](http://127.0.0.1:8765/flat.html)，参数 `--uc` 打开原规划页，`--check` 只启动并检查。需要本机 Ubuntu-24.04、已构建的 175 g 模型、PX4 和 Gazebo。页面顶部切换场地，空地方案单独保存在当前浏览器。

1. 选「起飞点」后点地图或填坐标。28 × 15 m 的空地中心为原点，东为 +X、北为 +Y，东向 0°，逆时针为正。起飞点兼作回库点。空地不加载 UC 机构、高台、P01 或边线地图。
2. 可选基地或前哨站静态训练板，必须设置己方雷达双板。板位 Z 为板面中心距地高度，双板取两板中心连线中点，朝向为印刷面法向。空地高度与赛场安装限制分开。可仅设置航点，或仅选观测板。
3. 添加至多 12 个航点，飞行高度按质心离地 0.2–4 m，速度 0.5–3 m/s。配置速度是参考值。按航向飞行，停点可指定角度。任务按顺序飞经各点，选目标时在其正面 0.85 m 停留，然后优先直返起飞点。预演金色虚线是返程。直线受板架阻挡时，按已飞航点从起点向外找第一个能直达的点，每段重新检查。去程穿越板架时需另加绕行点。
4. 先预演检查路线和视野，可下载单文件 SDF。再确认启动 PX4。两场地共用实例 7，互斥执行。起飞前按回库取消，出航和观测时按回库提前折返。实时页白线为仿真轨迹，橙线为估计。每个预演 ID 仅执行一次。
5. [空地闭环](../simulation/gazebo/flat_flight.py)使用 Gazebo 的相邻位置合成去旋角流并加入测量误差，斜距仍为理想值，再按 PX4 姿态积分。前视取 Gazebo RGB，紫圈为 R7 七点，绿框为两条同色竖条。训练板类别来自任务配置。观测计时要求估计相机距板中心 ≤1 m、速度 <0.15 m/s 且有新检出。无效帧或超过 350 ms 的间隔打断连续计时。该模式不运行 OpenVINS、UC 几何检索或 EGO，不验证无纹理地面光流质量。

### 175 g 仿真传感器误差

- 启动前设置 `BB_SENSOR_PROFILE=baseline|nominal|stress` 和 `BB_SENSOR_SEED=27`。默认 nominal。已启动的上位机要先停服再切换。baseline 只关闭新增误差，保留原有 IMU 白噪声和 27UC 图像跟踪误差。stress 将新增误差幅度乘 3。种子固定初始偏置、比例和角流随机序列，Gazebo 自身随机源和调度仍会变化。
- nominal 每轴独立采样。光流比例误差标准差 0.8%，恒偏 0.0015 rad/s，逐帧白噪声 0.008 rad/s。27UC 只处理有效 LK 输出，空地处理合成角流。无丢帧或新增延迟模型。
- Gazebo 250 Hz IMU 在 PX4 前注入。陀螺、加速度计初始偏置标准差分别为 0.0015 rad/s、0.025 m/s²，动态偏置参数分别为 0.0004、0.006，相关时间 60 s。参数是仿真假设，未由实机标定。
- 每架次 `physics.sdf` 同目录的 `sensor-errors.json` 记录配置和各轴抽样值。空地 `frames.jsonl` 记录去旋角流、角流误差及抽样的 FLU IMU，原始 Gazebo 数据见 `sitl/gz_imu.csv`。运动学预演不加噪。

6. 每次预演写入批次 `rmuc2027-vision-v1-20261220-01/flat-runs/<id>/`。查看 `plan.json`、`world.sdf`、`frames.jsonl`、`radar.jsonl`、`live.json`、`flight.log` 与 `sitl/px4.log`。训练板是静态板架，机体显示使用碰撞轮廓，动力学保留原 175 g 模型。

## 航点任务

[打开规划页](http://127.0.0.1:8765/?page=plan)后在场图点选，拖动修正，右侧可以直接改 ENU 坐标、顺序、相对高度、机头、航段目标速度和停留秒数。地图支持缩放、拖动和平移。草稿需要点“保存到本机”，保存在当前浏览器本站点的 localStorage。同名覆盖前确认。已执行任务从“架次对比 → 航点任务”打开，点“编辑此航线”载回。页面参数 `?page=plan&run=航次ID` 只载入，不执行。

每条任务 1–12 点，起降固定 P01。高度以 P01 静置时质心为零。离台首段与 P01 回库点 0.20–0.85 m，后续巡航点可低到 −1.64 m。低位切段检查升降高度带及逆序路径。航点、规划直线和 EGO 样条另查质心到正下方 CAD 表面的距离，最小 0.20 m。起降不受该门槛限制。速度 0.5–3.375 m/s，停留 0–5 s。可指定一个去程航段触发 VIO 停帧，选段至少 2.5 m、目标速度至少 0.85 m/s。普通航线过段中点，手动布障任务过选段 56% 后，在速度和 VIO 条件满足时触发，间隔 0.25–6 s。恢复后继续原目标。默认优先直返 P01。规划虚线只表示候选直线，执行时从当前估计位置检查净空。自定义任务默认关闭注入。

- 飞行中机头跟随当前航段。新航段先转向再平移。金色箭头表示入段方向，填写 `yaw` 只改变停稳后的朝向。东 0°、北 90°，输入 ±360°，保存为 [−180°, 180°)。指定朝向时，到点判定要求估计误差 ≤6°、偏航角速度 ≤0.35 rad/s，飞后复核到点和停留的估计误差与真值误差均须 ≤8°。VIO 失效后按地图结构和标线可见性选择扫描方向，再转回中断的航段。
- 航点走完、一键回库或绕行连续三次失败后，优先直返 P01（`rtl_direct`）。按当前高度和进近高度检查静态结构，分帧检查时保持制动。净空不足、低位需爬升、定位未锁定、检查超过 0.8 s 或估计漂移超过 2 cm 时保留原进近路径（`rtl_fallback`）。返航期间仍执行前向避障。
- “加回库点”在末尾添加 P01，之前的点可用作返程。末点到 P01 的水平距离 ≤1 cm 时转入原位对准、下降和自动上锁，距 P01 1.35 m 内的进近速度参考上限为 0.46 m/s。标注的高度和速度为目标，短段可能达不到。
- 飞行监控的“一键回库”仅适用于正在执行的航点任务。`POST /api/return` 接收当前航次的 `{"id":"live-…"}`，同源令牌校验后创建 `WP/return.request`。制动至水平速度 <0.2 m/s 后检查直返通道；若正在重定位，等 `vio_map` 通过再返航。提前回库按 `rtl_success` 评分，未完成航线的 `success` 为 0。固定复飞和历史回放不接收指令。
- [速度试验](http://127.0.0.1:8765/speed.html)读取 `bb_data/rmuc2027-heading-20261220-01/replay.html`。3.375 m/s 是短东线达速判据回退 10% 的指令。2.925 m/s 是按首个定位误差超限档回退的指令。原 E/F 复飞仍使用冻结的控制器。

`POST /api/validate` 与 `POST /api/start` 共用 [航线校验](../mission/rmuc2027_plan.py)，使用同源 JSON 和会话令牌。规划直线每 4 cm 检查静态三角面，机体包络半径 110 mm，加半步余量。依赖同级 `bb_data/rmuc2027-recovery-20261220-01/down/audit_clearance.py`。校验时额外以目标偏航、水平姿态投射五条测距射线，复查水平偏移 ±4 cm 的八个位置。高差超过 6 cm 等情况返回 `warnings`，不阻断启动。验证会在受阻的直线间插入绕行点，保留原点、停留和故障段编号关系。故障段不拆分，原点被挡、超时或超过 12 点时返回错误。启动接口只接收通过严格校验的完整航线。任务有 240 s 仿真时间上限，超时或辅助定位丢失会中止试验。

[fly_plan.sh](fly_plan.sh) 校验本机依赖，调用当前工作树的 [控制器](../mission/rmuc2027_waypoints.py)，实例 7。与快照复飞分开。计划与版本在 `rerun-web-*/plan.json`、`flight.sha256`，轨迹在 `WP/`。到点按估计水平 10 cm、高度 6 cm、水平速度 0.16 m/s 和垂速 0.12 m/s 的上限连续保持。飞后 [score_plan.py](../evaluation/score_plan.py) 对照真值，接受水平 20 cm、高度 12 cm 内的样本。逐点见 `score/visits.json`，完整评分见 `score/summary.csv`。前两条开发航次另用 `verified-score/` 复核，保留原评分。航点任务的恢复时间截至 vio_map，返航 VIO 覆盖率从 wp_return 计至 align。

## 共用导航入口

[27UC](http://127.0.0.1:8765/?page=plan) 和 [空地](http://127.0.0.1:8765/flat.html) 顶部可切换仿真和机载离线。离线模式只校验、导入和导出 JSON。导入只更新草稿，切换前先保存。离线包不保存模拟箱体轨迹和断流指令，重做布障试验时要重新布置。

| 要修改的行为 | 入口 |
|---|---|
| 位置和速度反馈、加速度限幅、姿态、推力 | [FlightCore.track](../control/rmuc2027_flight_core.py)，空地传轨迹速度前馈，27UC 传航段限速和避障状态 |
| ENU/FLU 转 PX4 局部 NED/FRD 四元数、偏航角速度 | 同文件 `px4Target`，Gazebo 与机载适配器都调用 |
| 27UC 地图融合、VIO 恢复、航段推进与回库 | [NavigationRuntime](../navigation/rmuc2027_navigation.py) 和 [WaypointMission](../mission/rmuc2027_waypoints.py) |
| 空地去旋光流积分、航迹推进、回库和接地 | [FlatNavigation](../navigation/rmuc2027_flat_navigation.py)，无 Gazebo 依赖 |

`POST /api/offline` 返回 [boom-birds.route.v1](../mission/rmuc2027_route.py)。[机载航点计算](../README.md#机载航点计算)使用 flightSession。空地传入悬停推力、静置质心高度和带测绘板位的 FlatVision。27UC 传入下述机位、地图、双板测绘和估计器。

现有 ROS 2 基础任务启动文件和历史 E/F 复飞未迁移。离线入口不含驱动、串口或网络发送，不向飞机下发任务。

### 27UC 数据接口

[NavigationRuntime](../navigation/rmuc2027_navigation.py) 按一个下视采样周期运行。输入为 PX4 姿态和 IMU、前视、下视、单束斜距与 TMF 分区帧。地图、机位、标定参数由调用方提供。姿态输出扣除场地与 PX4 本地的航向偏差。

- [仿真入口](../scripts/rmuc2027_braking.py) 负责生成传感器、控制故障注入、切换 Offboard 和解锁。场景位姿用于模拟传感器、时间配对、画图和评分。导航读取静态场地图、回波和估计位姿，不接收飞机和三箱的位置、箱体相位或预定运动轨迹。
- [机载接口](../onboard/rmuc2027_onboard.py) 用 `with onboardNavigation(...) as io` 管理一架飞机。传入测绘的 `DockAnchor`、机位号、机体安装参数、下视内外参、静态网格、边线 NPZ、已启动的 OpenVINS 和 EGO 实例、分区射线和传感器偏移。同一进程只用一套板阵和前视标定。航点在初始化时复制，按当前板面高度换算并检查场地净空。机载端禁止主动注入断流。
- `px4Telemetry` 接收 WXYZ、FRD 陀螺 rad/s、加速度 m/s²，IMU 行为 `[t,wx,wy,wz,ax,ay,az]`。帧和遥测共用单调秒。前视调用 `io.runtime.front.push(t, pixels)`，输入 RGB8 或 mono8，640×480，整流到 [边线模型](../perception/rmuc2027_edge_fit.py) 的焦距和主点。相机外参须同时写入 OpenVINS。
- [下视](../perception/rmuc2027_down_lk.py) 调用 `io.downward.update(t, flowImage, distance, gyroFrd, tagImage)`，光流图 100×100 单通道，斜距 m。模块直接给未去旋角速度时用 `updateRates`。同一周期只用一个新样本。飞控和下视采样不同步时，由驱动先对齐时间。
- [TofFrame](../perception/rmuc2027_tof_input.py) 接受 16×16 或 32×32，默认斜距 mm。无新帧传 `None`。只有设备能确认无目标时才设置 `noReturn=True`。按曝光时刻的估计位姿投影，拒绝乱序、超过 200 ms 或没有相应位姿的回波。整帧失效不刷新测距时间。
- `io.cycle(telemetry, down, tof)` 在已解锁且处于 Offboard 时返回候选姿态、推力和可选偏航角速度。[waypoint_flight](../README.md#机载航点计算) 可显式启用预发送与姿态发布。驱动和时钟同步由设备端提供，模式与解锁由外部管理。网页只运行本机 SITL。机载接口脱机用例见 [test_rmuc2027_onboard.py](../test/test_rmuc2027_onboard.py)。

### 起飞与重定位

起飞前以选定机位和板前向作先验。离板后用目标机位的连续三帧 Tag 核对板心和偏航。偏航差跨度须 ≤0.035 rad，中值须在 ±12° 以内。未确认不得进入首段。离板前看不全标签，仍需按选定机位摆放。

普通出航首次 VIO 中断，最近更新已超过 250 ms、水平速度 >0.25 m/s 且下视有效时记 `vio_lost`，转入制动。预设试验的 `vio_off` 由注入器触发。前视保留时，制动过程中从下视光流、测距和 IMU 推算的位置搜索场地结构和标线。候选相对先验的水平差上限 0.58 m，高度差 0.18 m，偏航差 0.126 rad。首视角只提供候选，转动至少 0.44 rad 后复核。第二视角有多解且检索期间已转过至少 0.24 rad 时，静态航点每次断流最多在当前方向补查一次（`scan_recheck`）。仍有多解则换角，地图和里程计均确认后再恢复。默认流程需要静态地图和有效短时推算。清空位置先验的试验见[全场盲检索](#全场盲检索)。

普通静态航点保留短时位置先验。自动加载的 `BB_SHOCK_INDEX` 只供冲击恢复，显式指定 `BB_GLOBAL_INDEX` 才在断流试验清空位姿。静态直线高速制动后可沿原段回退最多 0.43 m。台阶处连续三帧测距落在同一高度簇才限幅校正高度，不用跨面距差估算垂速。局部地图连续三帧满足重锁条件、光流和高度新鲜且机体稳住后，才重启 VIO 并短移验证。看到机库 Tag 不能单独解锁。曝光和处理时刻都在 120 ms 内见过 Tag 时，恢复期间前视只校正航向。

在 `WP/fixes.json` 中，`reason=ok` 表示该次检索成功，`proposal_only=true` 表示未写入位姿。静态任务两个视角给出的修正不一致时，若次解与光流推算的水平差 <75 mm、航向差 <0.02 rad，保留推算位置并记 `verification=flow_prior`，交给局部配准复核。否则继续换角度。两帧相容的小修正可以多保留当前视角至 1.05 s，不计作三帧重锁证据。已有一到两帧确认且下一帧正在配准时，曝光年龄不超过 240 ms、上一确认年龄小于 450 ms 才延后切角。过期结果清零连续计数。恢复总时限仍为 13 s。

探测回退后，已通过地图确认但最新配准超过 300 ms 未更新时，允许稳机换角。换角要求光流、测距年龄均不超过 120 ms，速度不超过 0.20 m/s。此时 VIO 可以尚未恢复，继续航段仍需重新满足地图和 VIO 条件。

### 冲击和振动恢复

[检测器](../navigation/rmuc2027_shock.py)读取原始 IMU 窗口、下视速度和 VIO 增量。仿真阈值为加速度模长 ≥40 m/s²、角速度 ≥8 rad/s，或两者同时达到 20 m/s² 和 3 rad/s。短脉冲漏采时另查 180 ms 内角速度 >2.5 rad/s、估计水平速度 >1.3 m/s 而连续两帧高质量光流速度 <0.55 m/s 的突停。若转速也不高，保留 160 ms 的融合前光流速度。先前速度 >1.1 m/s、连续两帧降幅 >1 m/s 且速度 <0.55 m/s 时也触发。100 ms 内单轴标准差 >7 m/s² 且至少 5 次过零视作振动。光流新鲜时连续三次 VIO 速度增量偏差 >2 m/s 也触发隔离。阈值未在实机标定。

- 航点出航、返航和抵近阶段可触发。先失锁后撞网时，制动和重定位阶段仍检查冲击。停止采用旧 VIO、取消旧配准，三帧下视速度一致并回稳 250 ms 后制动。回稳和转向测高使用独立的角速度判据，水平转向时以连续测距估计垂速。2 s 内无法恢复辅助观测记 `shock_aiding_timeout`。
- 靠近围网且刚走过平直航段时，静态场景可沿该段保持航向退约 0.8 m，避开台阶测距跳变。退完后以不超过 1 rad/s 的指令转向场内。局部双视角搜索仍需连续配准。网页启动脚本检测到 `bb_build/rmuc2027-global-20261221-01/{index2.npz,global.so}` 时启用全场回退，可用 `BB_SHOCK_INDEX` 指定索引。进入 `settle`（有短退时从退完起算）后 4.5 s 未获双视角，或 7 s 仍未重启 VIO，低速且测距、光流有效时清除先验。全场双解后，两帧一致的小偏差可以先校正，仍须连续三次通过原配准门限才重启 VIO。靠近边界时，清空前的估计仅决定全场扫描先往哪侧转。每航次最多清除一次。无索引只走局部流程。
- `second_view` 只表示地图复核。检查 `events.json` 中的 `map_ready`、`new_epoch`、`vio_map` 和 `track.csv` 的 `epoch,streak,vio_ok`。碰撞后制动回库，出航时的振动或速度分歧恢复后续飞原航点。冲击恢复以触发时刻计时，settle 和 probe 阶段超过 30 s 中止。
- Gazebo 航点命令加 `--vibration`，出航 2.8 s 后在伴随机 IMU X 轴叠加 60 Hz、24 m/s² 正弦扰动，同时丢弃 0.42 s 前视输入。注入见 `vibration.csv`。不向 PX4 注入扰动，不模拟机架形变。

## 己方雷达双板

空地和 27UC 均要求己方双板。27UC 导入旧航线自动启用，空地缺板位须先补齐。紫色 R7 圈只表示检出七点。

- 任务字段为布尔值 `radar_board`。启用后 Gazebo 与定位程序从同一份 [场地配置](../assets/rmuc2027_radar_sim.json) 读取本侧板位。命令行仿真可用 `BB_RADAR_BOARD` 指定配置绝对路径，设置即启用。网页不接收路径。配置、网格散列和逐帧结果在该航次的 `WP/{radar_board.json,scene.json,radar.jsonl}`。仿真前视远裁剪仍为 15 m。
- [板面尺寸与坐标](../perception/rmuc2027_radar_board.py)供印刷、[三维网格](../simulation/worlds/rmuc2027_radar_scene.py)和[前视检测](../perception/rmuc2027_radar.py)共用。每板 1120 × 320 mm，中心距 2000 mm，板面共面且竖直。面向己方雷达左四右三。两板中点距平台面 1300 mm，板面朝向场内。见[答疑和制作限制](../../../../docs/RULE_BASELINE.md#雷达防护板专项核对)。
- 在 Windows 从 flight 目录用 `python -B -X utf8 -m scripts.rmuc2027_radar_print --out <新目录>` 重新出图，需 NumPy、ReportLab、PyMuPDF 和微软雅黑。交付目录为 Windows 资料根的 `artifacts/rmuc2027-radar-20261221-01/`。PDF 第 1、2 页原尺寸打印，第三页为装配图。
- 检测端在整流后的前视灰度图上提取成对矩形，用俯仰、横滚修正采样网格。逐点检查圆心、面积、背景和点序。单板、缺点、反向或多组矛盾图案不输出观测。两队若使用相同图案，单靠七点无法区分队别，需更换图案并重新验证后再使用。
- 地图已锁定时，以曝光姿态、相机安装偏移和七条视线解算机体 XYZ，不输入位置。radar.jsonl 记录 xyz_m、rms3d_px 和 z_error_m。代回导航高度再次检查重投影，失败记 height。仅出航、返航及回库入口允许修正。光流和测距须在 120 ms 内更新，最近 250 ms 见到机库 Tag 时让位。七点跨度至少 55 px，重投影 RMS < 0.95 px，水平残差 ≤ 35 cm。相邻有效曝光间隔 ≤ 160 ms，补偿地图修正后两帧差 ≤ 8.5 cm。按视距预留航向噪声余量，地图刚更新时余量加倍。单帧水平修正上限 2 cm，不改高度、航向和 VIO 锁定状态。
- `radar.jsonl` 中 `applied` 记录实际增量，`consistent` 在误差余量内，`confirm` 等待复核。盲检索清除历史。检出双板时用七点重投影剔除不相符的候选，全部冲突返回 `radar_conflict`。未检出沿用原检索。仍须满足场地边缘、颜色、测距及双视角运动一致性检查。查看 `global.jsonl` 的 `radarDetected`、`radarDiscarded`、`radarRms`。
- 机载适配器需指定 `plan["team"]`、`plan["radar_board"]=True` 和 `onboardNavigation(..., radarSurvey=path, radarLog=stream)`。日志流可省略。按实际场地 ENU 原点分别测绘平台中心、两板印刷面中心连线的中点及朝内法向角，+X 为 0°，逆时针为正。核对安装间距、板面垂直度、相机内外参和时间同步后使用本侧 `source="surveyed"` 记录。示例仅有仿真假设，接口拒绝 `simulation`。未接入实机 launch，未做飞行验收。

## 全场盲检索

[建索引](../scripts/rmuc2027_global_index.py)只读固定几何、表面高度和标线图。按 0.34 m 间距保存可见边缘，航向 3° 一格。[检索器](../navigation/rmuc2027_global.py)的 `locate(rgb, pitch, roll, distance)` 接收前视 RGB、曝光时刻的俯仰和横滚（rad）、下视斜距（m）。不传航向、场地位置、队色、航点或上次匹配结果。先用各格地面高度与实测斜距估算机高，再按边缘方向投票，取空间分散的候选做 CAD 重投影拟合。红蓝固定标线的颜色参与排序和复核，不用地胶纹理或 YOLO。`color=False` 关闭颜色，红蓝近似对称时仍检查旋转 180° 的竞争解，歧义大就拒识。

在仓库根目录运行。`T` 为 `companion/ros2_ws/flight`，`G` 为含 `map/segments.npz` 的场地边缘批次，`GPU` 为 27UC 场景目录，`BB_RAY_LIBRARY` 为匹配该场景的射线库，`H` 为新建的绝对路径。索引和动态库放在同一目录，换标定、模型或地图后重建。

```bash
g++ -O3 -march=native -ffast-math -fopenmp -fPIC -shared -std=c++17 "$T/native/rmuc2027_global.cpp" -o "$H/global.so"
PYTHONPATH="$T" python3 -Bs -m scripts.rmuc2027_global_index --segments "$G/map/segments.npz" --scene "$GPU" --ray "$BB_RAY_LIBRARY" --out "$H/index2.npz"
```

只对单次 Gazebo 航点断流试验设置 `BB_GLOBAL_INDEX="$H/index2.npz"`。不支持观测任务或实机 launch。首段三箱试验在进度 58%–70% 且 EGO 正在绕行时注入。`global_clear` 清除场地位姿、地图任务、旧 VIO、标签和障碍航迹，局部坐标归零，保留速度、IMU、光流和测距制动，不继续执行原样条。

普通清位试验的 `BB_GLOBAL_TRIGGER_FRACTION` 可设为 0.30–0.68，在选段进度达到该值且速度、VIO 融合、光流和测距都通过检查时断流。记录 `case.json` 设定和实际 `vio_off`。若预定位置之前已发生 `vio_lost`，该架不计作成功注入。等高、无手动箱的普通盲测在首点高度至少 0.40 m 时检查末点至机库的直线，净空通过才直返。提前回库仍按已到航点逆序执行。

[恢复控制](../navigation/rmuc2027_cold_flight.py)只取清空后曝光的帧。制动时发送首帧，进入悬停后以 1.55 rad/s 的指令速率向同一侧转动，每 45° 一次，最多八个视角。光流或测距超过 120 ms 暂停转动。超出原断流保护时间、八帧无一致解或 13 s 内未恢复，中止本次仿真。

- `global_fix` 只记首候选。每帧独立全场检索，[配对](../navigation/rmuc2027_active_scan.py)检查曝光间的实测转角和光流位移。基线至少 0.44 rad，水平、垂直、航向差分别不得超过 0.11 m、0.09 m、0.05 rad。首候选不一致时后续两帧仍可配对。
- `second_view` 才用曝光时的局部位姿和盲解建立地图变换。在此之前不读取地图高度，不融合机库标签，不重启 VIO。复核时用估计位置和 CAD 遮挡预测不同方向的标线、结构边缘和位置不确定度。当前方向连续复核失败再转向。预测不计确认帧。
- 连续三帧通过 `relockEvidence` 后才允许重启 VIO。新一代 VIO、地图和流距均有效才记 `vio_map` 并续飞。检查 `WP/global.jsonl`、`global_*.npy`、`fixes.json`、`events.json`、`inputs.csv`。
- [离线多视角回放](../evaluation/rmuc2027_active_eval.py)先运行 `vote` 保存每组采用的帧号，再用 `score` 读取真值。耗时累计到首个通过的配对，拒识计所有已查帧。静态样本不计实际转动和稳机时间。

恢复后在高速航段起点折返，既有地图锁定、航向对正且近期有测距、光流和地图更新时，可沿航段以不超过 0.32 m/s 短移取视差。距航段起点达到 0.48 m、进入航段 3 s、测距或光流超过 120 ms、地图超过 240 ms 或触发制动时退出该模式。

## 前视、下视和绕行

- 仅新航点任务启用。前视 RGB 640×480，同帧转灰度给 OpenVINS 和边缘地图。前视检测显示 OpenVINS 特征 ID 对应的像素轨迹，地图计数取 0.45 s 内的拟合候选。原图和叠图每 5 帧取样。新帧解码后一起更新图像、叠加层、帧号和放大图。计数读同名 JSON，遥测 `vio_tracks` 是最近一次异步返回值。
- 下视默认「叠加」。[板面配准](down_view.py)读取同帧同时间的 `tags_*.json`、`vectors_*.json` 和当前机型的 `airframe.json`。按可见标签估计板平面，只把两端都落在同一块可见板内的 LK 位移画到标签图。蓝点为光流，绿色框为 PnP 采用的标签，黄色框为仅检出。没有同帧标定时不合并。离开机位后显示光流图，选「光流」随时查看全部内点。显示结果不传入导航。
- [TMF8829](../perception/rmuc2027_tmf8829.py) 位于前视两镜头中心，机体 FLU 偏移 (56.08, 0.83, 19.12) mm。任务字段 `tmf_size` 为整数边长，缺省 32。32×32 用 15 Hz、斜距上限 2.30 m，16×16 用 30 Hz、5.00 m。上限取 [DS001140 v3-00 第 16 页](https://look.ams-osram.com/asset/8da17612-465c-40aa-923f-32bbc82cc400/TMF8829-Time-of-flight-sensor.pdf#page=16) 的 350 lux、1.5 m 方形 18% 灰卡中心值。旧记录以 `WP/tmf8829.json` 的 `max_range_m` 为准。80° 对角视场，每区一条中心射线，未模拟边缘衰减、反射率、串扰和多回波。
- `WP/tof.bin` 每条为一个小端 float64 仿真秒和 N×N 个小端 uint16 前轴毫米，N 取 `tmf8829.json` 的 `zones`，历史无该字段时为 32。按行排列，无回波填 0，热图显示为黑色。
- [回波投影](../navigation/rmuc2027_avoid.py)检查当前速度方向和目标航段。速度上限按 `v × 0.25 + v² / (2 × 3.6) ≤ R − 0.75` 计算。32×32 的 R=2.30 m，上限 2.560 m/s。16×16 仅计入 R=3.00 m，上限 3.224 m/s。两档手动布障另限 2.295 m/s。实际峰速取解锁飞行期间 Gazebo 相邻真值位置的水平差分。
- [局部规划](../navigation/rmuc2027_dynamic.py)只接收导航估计、固定 CAD 和分区回波。16×16 允许单格候选，130 ms 内须再匹配一次，中心差不超过 21 cm 才进入规划。近障制动仍检查原始单帧。按 7 cm 网格聚类，跨帧估速，预测 0.8 s 内的占据。目标移出视野时保留实测回波，剔除被画面边缘截断的中心测量。航段同高度绕行。[本机进程](../planning/ego_full/README.md)调用 EGOPlannerManager 的 reboundReplan。每条曲线用位置、速度、加速度跟踪，按样条切线和估计运动方向调整机头。三箱任务另加偏航角速度前馈。
- `WP/ego.jsonl` 记录各次规划的年龄、求解与复核时间、拒绝原因和采纳样条。旧轨迹有效时边飞边更新，过期解不切入。测距超时、轨迹即将碰撞或剩余距离不足时仍会制动。原地转向、到点减速、VIO 断流保护独立于避障制动。无新构建时普通航线仍可运行原版 [A*](ego/bridge.cpp)，移动场景拒绝启动。
- [绕行重试](../navigation/rmuc2027_avoid.py)按同一次受阻计数，首次失败后最多重试两次。已有可执行轨迹时，一次更新失败不消耗次数。无可用路径时先刹停，间隔至少 1 s，等失败之后的新测距帧（帧龄 ≤200 ms）再求解。EGO 对旧航迹继续制动，只有占道目标本身有新回波才再次请求规划。通道恢复后可在连续四帧净空且对正时继续。单次求解成功、VIO 恢复或回波闪断不清零，沿航段前进至少 0.6 m 且连续四帧畅通或进入新航段才重新计数。出航第三次失败请求返航，返航受阻耗尽次数后保持制动。查 `*_attempt_failed`、`*_retry`、`*_resumed` 和 `*_blocked` 事件。
- 固定试验用 `obstacle: true`。与首段断流互斥，检查实际摆放位置和航点间距。中点放置 0.38×0.38×0.90 m 固定碰撞体。寻板限时仍为 15 s。固定箱回库实际执行过 EGO 绕行，已在库位 10 cm 内持有新鲜标签、光流和测距且水平速度 ≤0.16 m/s 时，可按余下转角一次性补足对正时间，最多 3 s，记为 `dock_turn_until`。飞后 `obstacle_margin_m` 扣除 110 mm 机体包络和半个采样步长。

### 非接触观测

「航线规划」的「己方」可选蓝方或红方，缺省蓝方。切换会把草稿中的航点、箱体、运动轴和朝向绕场地中心旋转 180°。坐标仍为场地 ENU。红方 P01 在 (−0.898, −1.025) m，机头 −45°。仿真只移动飞机和四块停机板。场地和两队机关留在原位，飞后 `team_spawn_ok` 检查显式阵营任务的出生和板位。

选对方前哨站或基地，点「编辑航线及障碍」改途经点，或用「接在手动草稿之后」保留原路和箱体。用「＋ 障碍物」添加 1–3 个箱体。可以切换观测目标，途经点与障碍物保留。固定模板可点「预览航线」查看去程、停留和返航。

「执行观测并回库」启动 175 g SITL。任务字段 `team` 为 `blue` 或 `red`，`observe` 为 `outpost` 或 `base`，`observe_side` 必须是对方。自定路线带 `editable: true`，至少保留一个途经点。末点沿用模板位置、朝向和 5.1 s 停留，返回己方 P01 降落上锁。前哨站与基地的观察高度分别比 P01 低 0.26 m 和 0.45 m。带箱返航按 175 g 的阻力和加速度限制延长样条时间，末段规划参考限 1.20 m/s，样条终速限 0.18 m/s。下视锁定后切回板心位置控制，测距制动优先。

- 前视默认「叠加」，将同一架次、帧号和曝光时间的识别框画到 VIO 轨迹图上。「原图」关闭标注。回放点「识别帧」或用 `?run=<架次>&event=observation`。老架次没有实时叠图，仍显示飞后整景结果。
- [上位机判读](../evaluation/live_review.py)每 5 个已取用的 Gazebo 左目帧送检一次，上一帧还在处理就跳帧。用 [模板和灯条](../evaluation/panel_view.py) 复核板面与阵营，红方参考图在 `red_cards/`，蓝方在 `inspection_cards/`。每张 640×480 图最多框一块。观测框只用于显示和评分。
- `WP/plates.jsonl` 和 `WP/plates_*.jpg` 记录飞行中已发布的框。按 `WP/rgb.csv` 取停留窗内曝光，核验帧号、时间、原图与叠图散列。取帧至发布 ≤150 ms 且在返航开始前发布才计入检出。至少 3 帧、占比 ≥60%、跨度 ≥0.30 s。漏帧、超时保留在分母。网页分列及时同类检出和同帧框准数。后者要求可辨认板面与同类框 IoU ≥ 0.50，使用同样的帧数、比例和时长门槛。
- `score/observation.json` 记录逐帧结果。汇总表的 `observation_mode=live` 表示飞行中识别。`observation_ok` 与 `observation_return_ok` 分开，`observation_wall30` 还要求整架和时钟通过、仿真与墙钟解锁至自动上锁均 ≤30 s。回放用 `event=vio_off` 跳到折返断流，`event=vio_map` 跳到地图复核。
- [飞后距离和框复核](../evaluation/inspection_audit.py) 先核对两进程退出码、场地和射线库散列。整个停留窗含两端，姿态缺口超过 50 ms 判失败。检查静态与移动箱体遮挡。左目光心至对方可见同类板面首个交点 ≤1 m，板边内缩 5 mm，至少 4 个跨行列像素。允许转盘各板轮替。框复核另要求板面完整入镜、视线与法向夹角余弦 ≥0.32。`range_ok`、`hold5_ok`、`box50_ok` 和 `survey_gap_ok` 均计入整架结果。悬停复核同时检查仿真和墙钟。
- 仅在仿真试验进程设置 `BB_SURVEY_GAP_S=0.50` 注入折返断流，默认关闭，可取 0.25–3 s。与普通航线的 fault 独立。相机继续采样，`survey_gap_begin` 与 `wp_return` 同时，`survey_gap_reset` 后新代首次更新、连续三帧融合和独立位置锚分别记为 `survey_gap_first`、`survey_gap_ready`、`survey_gap_relocked`。光流和测高接管期间不爬升。下视各阶段见 `WP/down_profile.csv`，标签与光流并行，分段耗时不可直接相加。
- 观测任务启用返航速度融合。下视光流、测高、地图与姿态支持观测点已停稳，前视连续至少 4 次更新速度 ≥0.19 m/s 且跨度 ≥0.18 s 时，按估计姿态和速度重启 OpenVINS，单架最多一次。`survey_vio_slip`、`survey_vio_reset`、`survey_vio_ready` 分别记录发现失配、重启、新代连续融合恢复。观测点停留结束时已有两次连续失配才补等，最多 0.22 s（按控制周期检查），记为 `survey_vio_wait`。失配消失或重置完成即停止补等。返航统计仍使用 `wp_return` 到 `align`。
- 观测任务或 16×16 模式的 TMF8829 预览 PNG 和下视回放共用写线程。测距预览最多积压 4 帧，跳过帧数见 `WP/replay.json` 的 `dropped_tof_frames`。`WP/loop.csv` 新增 `step_ns`、`sample_ns`、`project_ns`、`preview_ns`，分别记录任务更新、采样、投影及入队完成的单调时间。

### 装甲板攻击

在「航线规划」选择对方前哨站或基地后，勾选「抵近后撞击装甲板（撞击速度至少 3 m/s）」。任务沿用固定观测航线，另带 `attack: true`；默认关闭。只允许固定观测模板：带 `editable` 的攻击计划被服务端拒绝。未检出目标时到点后按原观测路线返航。

- 仿真入口注入 [ArmorObserver](../scripts/rmuc2027_braking.py)。[NavigationRuntime](../navigation/rmuc2027_navigation.py) 将异步检测结果与原帧曝光位姿一起交回，丢弃断流期间的结果。飞行中不读取 `field.json.motion`。
- 首次有效定位记 `armor_locked`。导航有效且未返航才进入跟踪。0.6 s 时效用于新帧和进入跟踪前的检查。跟踪期间缺帧不触发会话闭锁，保留原有 10 s 阶段超时。导航失锁、辅助量测过期或返航请求报 `observation_interrupted`。故障闭锁后不恢复输出。冲击后清除目标缓存，沿用公共稳机、双视角复核和重锁条件。
- `attack_ok` 单独记录板面判定。整架次 `success` 还要求 `WP/session.jsonl` 首个终态为 `COMPLETE` 且原因为 `landed_disarmed`。旧航次缺少会话记录时重评为 `unverified`，原始记录不变。
- 攻击阶段仍允许既有地图配准（宽配准门限）和己方雷达双板辅助定位修正。
- 飞后按真值判：板心进入 0.15 m 为命中，`attack_speed_mps` 取进入前最后一个真值样本的速度，须 ≥3 m/s。`attack_ok`、`attack_speed_mps`、`attack_impact_s`、`attack_plate`、`attack_note` 写入 `score/summary.csv` 和 `score/attack.json`；飞行中只按传感器冲击触发恢复。`attack_impact` 不证明命中，飞后评分不参与控制。未开始攻击时 `attack_note=not_started`。
- 2026-12-26 175 g 仿真最终版本：红方基地中央板 27.2 s 检出并锁定、28.12 s 进入 0.15 m 内，速度 2.339 m/s 记 `too_slow`；红方前哨 25.9 s 检出并锁定、25.928 s 开始跟踪、26.81 s 冲击，最近板心 0.1916 m 记 `no_impact`。两次 `success=0`，见[验证记录](../../../../docs/history/STATUS_2026-12.md#2026-12-26-装甲板接近检测与跟踪撞击)。
- 2026-12-22 的 3.096 / 3.143 m/s 通过使用旧“后退再加速 + 前哨运动配置预测”逻辑，仅作历史，不证明当前实现。

### 装甲板练习

新航点任务的前视窗口点“装甲板”，选“前哨装甲板”或“基地中央板”，点“下一靶帧”。[练习](public/armor.js)按帧和板号去重，点中金色圈得 10 练习分。可清零。前视圈由仿真姿态和场地几何近似投影，筛掉背面和箱体遮挡，未做全场静态网格遮挡测试。

[回放触板](public/armor_geometry.js)按仿真机体和板的简化包围盒估算，连续接触只记一次。回放列出时刻和板号，姿态缺帧会提示。实时任务只提供抽帧练习。点击不影响触板记录。两种结果均不对应裁判伤害，不下发飞控指令。

### 中止、测高和重定位

- `WP/pose_timing.csv` 记录位姿回调的单调时间和 CPU。与 `ingress.csv`、`loop.csv` 对齐时用 `read_ns` 和 `start_ns`。内核 `rx_ns` 使用实时时钟，校时会使包龄跳变。过期包可补 IMU 历史，保留同一位姿供新包配对。
- 带箱手动巡航已锁定且光流和测高年龄均 <120 ms 时，配准残差从 0.60 增至 0.72 px，边缘水平修正权重从 1 线性降至 0.08。航向、板面和重定位确认不套用此权重。
- 回放中止时查看中止卡。高度、光流、VIO 融合和地图的年龄来自中止帧。旧记录缺帧时只显示退出码。时间线的「VIO 注入断流」指任务触发，不表示飞控停发 IMU。
- 在斜面上，单束斜距可能与下视光流的特征深度不同。自定义路线按导航先验与静态网格检查测距，连续两帧一致后才使用。斜距在坡面只验证高度相容性，水平修正每轴不超过 1.8 cm，垂速由惯导和通过融合检查的 VIO 约束。至少八个 LK 内点且深度集中时可修正尺度。计数为 `track.csv` 的 `slope_updates`、`scaled_tracks`。跨台阶后，4.5–18 cm 的高度残差需要 24 cm 邻域内 90% 的采样在同一平面附近，连续两帧地面高差 <1.8 cm 且残差变化 <2.5 cm 才能恢复测高。次数见 `flat_updates`。高度更新失效 650 ms 的退出条件仍在。
- 带箱自定义路线转完头，若前视因缺少视差停止更新，起点附近最多以 0.32 m/s 沿下一段取视差。限航段开始 3 s 内、距段起点 <0.48 m，要求地图、光流和高度有效，记 `depart_probe`。已重定位的本段尾部另有 `short_bridge`，限 6 s 内、余程 <2.25 m 和 0.60 m/s。两种情况均保留前向制动。
- 重定位的局部地图确认会减去从曝光到返回期间已应用的修正。两次搜索的水平修正相差 <6 cm、偏航差 <0.02 rad 时，下调后续相近帧的权重。仍需双视角复核、连续地图确认和 VIO 有效更新。见 `fixes.json` 的 `consistent_views` 和 `applied`。
- 三箱预设在断流重启时读取 `config/relocalized.yaml`，OpenVINS 特征数上限从 285 提到 400，最小间隔从 10 调到 8 px。第二视角出现多解时继续同向扫描，每次最多 0.32 rad，总角度上限 1.56 rad，记录 `scan_retry`。首段绕行断流任务在末点前 50 cm 减速时，若连续 650 ms 没有融合 VIO，光流、测高、地图仍有效且速度在 0.2–1.0 m/s，可提前重启。检查 `retry_epoch` 是否早于 `wp_return`。
- 带箱手动航段对中段回波向两侧各补三格（21 cm），保留距起点 60 cm、终点 65 cm 内的原占据。直飞和 EGO 参考速度上限为 2.295 m/s，制动后新样条仍限 1.65 m/s。高速段按 175 g 模型的水平阻力和可用加速度重新分配样条时间，几何采样点不变。沿轨落后超过 7 cm 时减慢样条，累计延后超过 100 ms 记 `ego_lag`。长样条只在限速和加速度允许时缩短中段。已绕过障碍且终速大于 0.32 m/s，最后 1.05 m 内直达净空检查通过后允许位置环收尾，记 `ego_finish`。P01 进库时下视标签和高度有效才提前接管，保留近障制动。
- 带箱手动航线在正常飞行和重定位后都用光流检查 VIO 增量。前视[四机位板面](../navigation/rmuc2027_deck_anchor.py)与[固定结构、标线](../perception/rmuc2027_edge_fit.py)按曝光时刻先验配准。板面分数 ≥0.67，两帧相隔 ≤340 ms、同一坐标系下偏差 ≤7.5 cm 时，4 cm 内不更新，单次水平修正上限 7.2 cm。下视标签刚更新时不叠加板面观测。`WP/fixes.json` 的 `source` 区分 `edges`、`front_deck`，实际写入量看 `applied`。
- 三箱预设和带箱自定义航线在下降 0.4 s 后检查偏心。下视标签和高度有效、水平速度 ≤0.06 m/s 且偏心 ≥22 mm 持续 140 ms 时，增加最多 0.16 m/s² 的水平反馈。低于板面上方 12 cm 时撤去，见 `events.json` 的 `dock_trim`。
- 新场地任务记录 `WP/gz_imu.csv`、`setpoints.csv` 及实例本地全频惯导 ULog。核对原始采样、发送、飞控接收时分别看仿真时间、单调时间和 ULog 时间。内核 `rx_ns` 属于实时时钟，遇到系统校时先对照 `read_ns`。控制端丢弃过期包，最近处理帧落后超过 150 ms 仍中止。

### 新场地与独显

- 新建航点任务用 `rmuc2027-vision-v1-20261220-01/final-scene` 的四板、175 g 惯量、外参和电机。[装配](../simulation/worlds/rmuc2027_scene_upgrade.py)从同级 `bb_build/rmuc2027-gpu-20261220-01/server` 载入轻量地形、前哨站、飞镖靶、能量机关和碰撞体。四周围网各有一个高 2.4 m、厚 0.06 m 的碰撞盒，顶部无碰撞。场外观众席和防护网来自 `rmuc2027-track-20261220-01/flat/world.sdf`。场地依赖和 [独显启动条件](../../src/boom_birds_sim/README.md#175-g-多相机独显渲染)需就绪。旧 E/F 复飞保留原批次。
- 通过 WSLg 启动。Gazebo 子进程用 D3D12 和 Ogre，物理步长 2 ms。RealtimePacer 目标 1×，1.5 是追赶上限。只启用彩色前视左目 640×480。最低相对航点高度 <0.40 m 时用 20 Hz，其余用 30 Hz。以曝光时刻插值导航姿态、速度与 IMU。回放图像为抽帧，`WP/rgb.csv` 记录采用帧及控制时刻。失锁时前视图仍供地图检索，送入 VIO 的帧以 `inputs.csv` 为准。
- [下视和分区测距](../simulation/worlds/rmuc2027_scene_vision.py)使用新网格及地胶。传感器仿真使用 `mechanisms.jsonl` 同戳机构实测位姿，导航只用静态面与已知机关行程。规划保留能量机关两个灯盘的扫掠区。无可用样条且首求解失败时暂限速 0.18 m/s。自定义布障任务进入最后进近段，如求解器只报终点受阻，按前方回波与预测占据的较小距离限速 0.18–0.44 m/s。近障和缺测仍制动。网页 3D 机构按 `field.json` 配置与仿真时钟推算，旧任务无配置时静止。页面资源 `field-v2.bin`、`field-v2.json` 见 `station-assets/`。
- 低于 0.40 m 的首航点按原高度飞行。退回原航线时在 W1 进入 P01 的最后进近段，如爬升与进近路径净空通过，改用 0.46 m 识别停机板，再对准下降。记录为 `dock_height`。手动打断回库及显式末点 P01 保持原路径。已核过上述净空、首点高度 ≤0.30 m 时，起飞 2.4 s 后若 VIO 超过 0.4 s 未更新且板心标签和测距有效，在板心上方临时抬升目标 0.14 m，最多 1.1 s，记 `lift_probe`。8 s 内仍未取得初始 VIO 则结束仿真。

### 移动障碍东线

[场景 1](http://127.0.0.1:8765/?page=plan&moving=1)、[场景 2](http://127.0.0.1:8765/?page=plan&moving=2)、[场景 3](http://127.0.0.1:8765/?page=plan&moving=3)。P01 → (−1.4, 4) → (1.6, 4) → P01。高度 0.58 m，默认 1.56 / 2.50 m/s，默认在首段绕行中断开 VIO 2.2 s。可切回第二段进度 ≥56% 后断流。末点直返前检查静态净空。可改速度和断流时长。

[自定义航线](http://127.0.0.1:8765/?page=plan)标点后点「＋ 障碍物」，用「＋ 箱体」增加到三个。选 A / B / C，拖动或点空白处设置中心。输入框设置轴向、振幅、周期、初相位及尺寸。振幅为 0 时固定。可预演、撤销，或点「恢复预设」。修改后点「检查并绕障」再执行。任务保存到当前浏览器。手动任务设 `manual: true`，带 `moving`、1–3 项 `crossing`，可给箱心指定场地系 `z`（0.1–4 m），沿用自定义航线的回库逻辑。

- `?page=plan&moving=1&tmf_size=16&team=red` 打开红方第一档。下列预设坐标为蓝方。对比页可按分区筛选，勾选架次后复制「所选架次链接」。
- `WP/tof_tracks.csv` 只记录当帧实际更新的候选。飞后对每个箱体要求连续两个已送达使用的采样中同一轨迹与真值中心水平误差均 ≤25 cm，送达间隔 ≤160 ms，第二帧已送规划。按该帧送达时刻传感器至箱面最短三维距离计 `tmf_boxN_m`。首段最早确认的距离为 `tmf_detection_m`，确认箱数为 `tmf_boxes`。漏检不填零距离，真值不送入跟踪器。
- 配对试验可在启动进程指定 `BB_TMF_NOISE_SEED`（uint32）及 `BB_TMF_ARM_AFTER_S`（0 到 18 秒，不含 0）。后者仅推迟三箱预设的首次解锁请求，以 Gazebo 时钟计，原有解锁条件和故障触发窗口不变。普通任务不指定。
- 三箱预设含 `moving: 1/2/3` 和三项 `crossing`。每项均需 `x,y,axis,amp,period,phase,sx,sy,sz`。位置和尺寸单位 m，箱心 Z 固定 2.422 m。运动轴单位度，东 0°，北 90°。振幅 0–1.5 m，周期 2–12 s。初相位 0° 从正端出发，180° 从负端出发。服务端检查边界、航点和箱体间行程冲突。旧任务无 `crossing` 时保留原单箱横穿布置。
- [Gazebo 弹簧关节](../simulation/worlds/rmuc2027_movers.py)驱动三个 0.30 × 0.30 × 0.74 m 箱体，在首段 1.27、1.88、2.49 m 处横穿。三档振幅 26 / 32 / 38 cm，周期 4.4 / 5.0 / 6.0 s。实际位置用于碰撞、传感器仿真、显示和评分。控制器不读预设轨迹或箱体真值。
- `WP/tof_raw.bin` 保存原始帧，`tof.bin` 保存加噪帧，均以采样时刻为准。每区独立高斯噪声，标准差按斜距从 15 mm 线性增至 2.3 m 处的 30 mm，之后保持 30 mm，丢区概率 1.5%。整帧延迟 60 ±10 ms，控制轮询产生额外延迟。按采样位姿投影，到达后才可用。种子和参数在 `tmf8829.json`，到达时间和采用标志在 `tof_timing.csv`。这些参数未用实测数据标定。
- 起飞爬升阶段开始积累回波。遮挡区保留占据，切轨前检查新旧曲线 0.28 s 和 0.55 s 处的方向。转弯时按估计速度和桨盘法向预测 60 ms 后的航向，向 PX4 发送偏航和角速度。配置了 `crossing` 的 SITL 覆盖 `MC_YAWRATE_K`、`MC_YAW_P`、`MC_YAW_TQ_CUTOFF`，见 `WP/settings.json`。
- 未开启全场盲检索时，首段预设在采纳 EGO 曲线、沿航段进度 22%–70%、估计水平速度 >0.49 m/s、VIO 和光流测距均有效时触发。未触发记失败。
- 默认流程在 `vio_off` 后保留前视和 IMU，下视 LK、测距接管。首段 `flow_bypass` 继续跟踪曲线，最长 `min(gap, 2.45)` s。剩余距离不足制动预留量（至少 0.75 m）、光流或高度间隔 ≥150 ms、失去曲线或需要避障制动时退出，转 `flow_brake`。首个地图候选只确定视角。第二视角位置增量超过 18 cm 时拒绝，用新的观测重试。低速平移取视差时机头保持看向地标。若地图和 VIO 同时失去更新，或地图复核已通过而 VIO 进入首次重试，光流和测距可用时沿刚探过的短段退回，记 `probe_reverse`。地图和新一代 VIO 均通过后记 `vio_map`。
- [架次对比](http://127.0.0.1:8765/?page=moving)显示 `strict_30`。预设任务需到点、断流、恢复、落板与自动上锁通过，两种解锁至上锁计时均 ≤30 s。要求首段过箱结束前在速度 ≥0.35 m/s 时采纳 EGO 解，无避障制动，从首箱前 0.5 m 至末箱后 0.5 m 速度 ≥0.25 m/s。首段注入要求区间内正执行 EGO，真值速度 ≥0.45 m/s。此时速度下限检查剔除故障制动至恢复段，另列 `ego_continuous` 和 `ego_min_mps` 检查整个区间。三箱须在此区间越过原航段中心线，过线相差 ≤50 ms。手动配置单列任务结果。
- `WP/movers.csv` 与 `pose.csv` 同戳，覆盖解锁至上锁，最大间隙 ≤50 ms。最小净距扣 110 mm 机体包络和半段相对位移。回放事件有 `crossing`、`heading`、`ego_replan`、`ego_nearest`。机头角差按真值速度 ≥0.35 m/s 统计。转弯要求前后 0.1 s 速度也达标，方向变化率 ≥30°/s。返航覆盖率含原地转向和标签接管，最近 0.25 s 有标签时由标签修正位置。布障返航时仍可融合通过速度和位移一致性检查的 VIO 速度。
- 高度设定低于 0.45 m，常规五束地图测距因跨面无效时，要求最近有光流及定位更新、连续两次中心和三个邻点同深（极差 ≤6 cm）、中心与实测相差 ≤25 mm。计数在 `track.csv` 的 `edge_updates`。
- `WP/loop.csv` 分拆控制各阶段耗时，`ingress.csv` 记录收包和 IMU 时刻。下视回放最多排四帧，`replay.json` 记录丢弃的展示帧。可用逻辑 CPU ≥16 时，按可用编号排序，Gazebo 独用第 5–8 个，PX4 从第 9 个起用 4 个，≥20 时改用 6 个。24 核 WSL 上 PX4 使用 8–13。新场地航点仿真在独立进程中运行，循环引用回收安排在启动前和进程收尾，计时与峰值内存见 `WP/collections.json`。

构建航点模式的本机依赖（从主工程根执行，目标文件须不存在）：

```bash
tools=companion/ros2_ws/flight
base="$HOME/workspace/Boom_Birds-local/bb_build"
ray="$base/rmuc2027-overlap-20261220-01"
mkdir "$ray" && g++ -O3 -ffp-contract=off -std=c++17 -march=native -fPIC -shared -fopenmp "$tools/native/rmuc2027_raymap.cpp" -o "$ray/ray.so" && sha256sum "$ray/ray.so" "$PWD/$tools/native/rmuc2027_raymap.cpp" > "$ray/ready"
out="$base/rmuc2027-autopath-20261220-01"
mkdir -p "$out"/{front,vio}
test ! -e "$out/front/fast.so" && g++ -O3 -march=native -std=c++17 -pthread -fPIC -shared "$tools/native/rmuc2027_fast_front.cpp" -o "$out/front/fast.so"
PYTHONPATH="$tools" python3 -Bs "$tools/perception/rmuc2027_seed_vio.py" --build-from "$base/runtime" --exe "$out/vio/seed_vio" --realtime-tracks
bash "$tools/rmuc2027_station/ego/build.sh" "$out/ego"
live="$base/rmuc2027-ego-moving-20261220-01"
mkdir -p "$live/front"
test ! -e "$live/front/fast.so" && g++ -O3 -march=native -std=c++17 -pthread -fPIC -shared "$tools/native/rmuc2027_fast_front.cpp" -o "$live/front/fast.so"
here="$PWD/$tools/rmuc2027_station/ego_full"
bash "$here/build.sh" "$live/ego_full"
sha256sum --quiet -c "$live/ego_full/runtime.sha256"
BB_EGO_BUILD="$live/ego_full" python3 -Bs -m pytest -q -p no:cacheprovider "$here/test_bridge.py"
sha256sum "$live/ego_full/ego_bridge" "$here/bridge.cpp" "$here/__init__.py" "$here/build.sh" > "$live/ego_full/ready"
```

## 数据与本机依赖

[运行配置](../README.md#运行配置)列出目录默认值和覆盖方式。`fly_plan.sh` 将当前实现、配置及使用的覆盖文件散列写入航次目录的 `flight.sha256`。

[服务端](server.py)只监听回环地址。数据在本机固定批次，代码仓库单独检出不含仿真运行环境、记录及网格。原批次、实例、脚本和机型限制见[东线复跑](../../src/boom_birds_sim/README.md#27uc-gazebo-四板东线)。

```bash
localRoot="$HOME/workspace/Boom_Birds-local"
batch="$localRoot/bb_data/rmuc2027-vision-v1-20261220-01"
bash "$batch/reproduce.sh" high check
bash "$batch/reproduce.sh" release check
```

`station-api/live-*.log` 记录复飞过程，`rerun-web-live-*/` 保存新轨迹、图像、ULog、`score/summary.csv`。固定方案另导出离线 `replay.html`。每次复飞占用额外磁盘，无自动轮换。若准备失败，先查上述日志和实例 7、8 的锁。

`station-assets/` 仅供显示，含减面场地、机体和 Three.js 0.164.1（含 OrbitControls 与 MIT 许可）。重新导出到独立空目录比较，不覆盖在用资产。

```bash
out=$(mktemp -d)
python3 -Bs "$station/make_arena.py" --scene "$batch/scene/release" \
  --aircraft "$localRoot/bb_build/aircraft-175g-20261220-01/models" \
  --three "$batch/scene/arena-check/three.tgz" --out "$out/assets"
```
