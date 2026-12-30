# 验证记录（onboard C++ 栈）

更新于 2026-12-30。所有命令在 WSL Ubuntu-24.04 执行，源码根 `/home/waterc/workspace/Boom_Birds`，
批次根 `/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01`（下称 `$BE`）。
各节只对应注明的批次与配置。部署与验收见[状态表](../../docs/STATUS.md#实现默认入口部署与验收)。

## 2026-12-30 默认悬停与仿真测距

日志根目录为 `~/workspace/Boom_Birds-local/bb_build/`。`finish-20261230-01/` 保留 PX4、传感器和 ASan/UBSan 结果。`publish-20261230-01/` 保留提交前的干净构建与回放结果。均在 WSL 执行，未连接实机。

### PX4 回环

按[本机 PX4 回环](../../tools/README.md#本机-px4-回环)执行，使用安装版 `hover.yaml`，不加 `--contact`。目标高度 0.8 m，导航用 MAVROS 本地位置与速度，TMF 固定为 2000 mm。接地后由模拟驾驶员请求上锁。峰值取 `result.json`，发送数取 `launch.log` 中的 `sentCommands`。

| 目录 | 环境 | 峰值高度 | 发送数 | 结果 |
| --- | --- | ---: | ---: | --- |
| `sih4/` | SIH | 0.78448 m | 2113 | COMPLETE，outputFaults=0 |
| `x500/` | Gazebo x500 | 0.77481 m | 1939 | COMPLETE，outputFaults=0 |

- `sih-default/` 在 85 s 超时。该版本 PX4 接地判据要求下降指令达到 `1.1 × LNDMC_Z_VEL_MAX`，即 0.275 m/s。原值为 0.25 m/s，靠近地面时位置参考还会减速。`hover.yaml` 的 [PX4 仿真降落速度](../config/missions/README.md#执行方式)设为 0.30 m/s，普通入口保持 0.25 m/s。
- `sih3/` 加 `--auto-disarm`，不请求上锁。`logs/onboard.jsonl` 中 `WAIT_DISARM` 停发后 1.44 s 触发 `offboard_lost`。本次 `COM_OF_LOSS_T=1`、`COM_DISARM_LAND=2`，未调整这两项。自动上锁未通过。

### 175 g 传感器与 OpenVINS

`stack3/vision.log` 中 `Ros2MavrosBridge` 收到 276 帧仿真 TMF，格式、无效帧、乱序丢弃均为 0，速度输出 0。`unit_GazeboTmfTest` 覆盖深度转换。`stack1.log` 静态场景有 8048 条估计，符合视觉更新要求的样本为 0。`stack3.log`、`stack4.log` 的运动场景均未获得估计。OpenVINS 联测未通过，实验世界、标定和联测脚本扩展保留在本机。

### 构建与离线回放

- `finish-20261230-01/asan-test.log` 记录非 ROS Debug、视觉开启、ASan/UBSan 的 58/58 项通过。
- `publish-20261230-01/ctest.log` 记录 ROS 2 Jazzy、视觉开启、Release 的 59/59 项通过。使用 EGO `c3e074a` 对应的 `astar.so`。首次只导出部分源码，`unit_GazeboTest` 缺少 `companion/ros2_ws/src/boom_birds_sim/assets/rmuc2027/models`，见 `ctest-partial-snapshot.log`。导出完整 Git 树后重跑，未更改测试。
- 按[离线回归](../../tools/README.md#上位机离线回归)验证安装版。`nav.log` 记录航点、Tag、绕行、恢复与故障注入。`tag.log` 中三项 Tag 任务完成，图像回放 480 帧得到 480 次定位。

## 2026-12-30 C++ 任务闭环与安装验证

批次 `D=~/workspace/Boom_Birds-local/bb_build/migrate-20261230-01`。母仓库 `7c8caf6`、EGO `937b3e3` 均含本地修改，OpenVINS `34950f6`。PX4 仿真程序来自独立工作树 `15bc57098c`。无设备连接、烧写、部署或飞行。原始构建和失败日志留在该批次。

### 构建与回归

以下命令从仓库根执行，复测用空目录 `D`。本批先以原 EGO 生成 `ego/astar.so`，修复节点池后用 `ego-fixed/astar.so` 重配两个构建目录。

```bash
source /opt/ros/jazzy/setup.bash
bash companion/ros2_ws/flight/planning/ego/build.sh "$D/ego-fixed"
for mode in ros noros; do
  flag=ON
  prefix="$D/install"
  if [ "$mode" = noros ]; then flag=OFF; prefix="$D/noros-install"; fi
  cmake -S onboard -B "$D/$mode" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$prefix" -DBB_BUILD_TESTS=ON -DBB_BUILD_VISION=ON \
    -DBB_BUILD_ROS2="$flag" -DBB_EGO_TEST_LIBRARY="$D/ego-fixed/astar.so"
  cmake --build "$D/$mode" -j3
  cmake --install "$D/$mode"
  ctest --test-dir "$D/$mode" -j2 --output-on-failure
done
python3 -s tools/verify_navigation_replay.py "$D/install/bin" "$D/nav-fixed" --ego-library "$D/ego-fixed/astar.so"
python3 -s tools/verify_tag_replay.py "$D/install/bin" "$D/tag-final" --images
```

| 检查 | 实测结果 | 批次内证据 |
| --- | --- | --- |
| x86_64 Release | ROS 2 58/58，无 ROS 57/57 | `ros-fixed-test.log`、`noros-fixed-test.log` |
| 非法机号 | `0`、`01`、`2`、`999`、`4294967297` 均在 CMake 配置期被拒绝 | `invalid-*.log` |
| 三项 Tag 仿真和回放 | 起降 15.50 s / 618 条，前移 20.42 s / 864 条，转向返航 30.82 s / 1386 条。落点 x 约 0、0.999、0 m，无碰撞，全部落地上锁 | `nav-fixed.log`、`nav-fixed/tag_*/` |
| 图像管道 | 480 张合成 PNG，480 次有效定位。另测错 ID、无测距、迟到、重复、丢失和退出 Offboard | `tag-final.log`、`tag-final/` |
| 恢复控制 | 失锁与冲击两组在 6.6 s 注入，分别在 24.34 s 和 24.72 s 结束。仿真与回放的决策、计数和速度指令一致 | `nav-fixed/{vioLost,impact}-control*/` |
| EGO 绕行与故障 | 1 条水平绕行路径，经过 2 个中间点，1996 条指令。持续受阻重试 3 次后闭锁。遥测断流和退出 Offboard 分别为 `telemetry_timeout`、`offboard_lost` | `nav-fixed.log` |
| 旧 flat 评价记录 | 14 份共 3620 帧，4 项误差指标与独立 NumPy 计算一致，XY P95 为 0.030 至 5.225 m。`flat-01`、`flat-observe` 分别约 5.225、3.833 m | `positions-check.py`、`positions.json` |
| 两种 ARM64 配置 | `rk3576` 和 `raspberry_pi5` 的 QEMU 前移任务仿真与回放各 864 条，冲击恢复回放各 1190 条 | `qemu-*/`、`*-build-final.log` |

`--tag-camera` 的动力学仿真投影角点，图像管道按输入位姿推进，两项分开验证。恢复的重定位状态由样本注入。TMF 断流回放制动后，原录制飞机继续运动并上锁，最终原因为 `unexpected_disarm`。旧 flat 同名 `frames.jsonl` 只有位置评价所需数据，没有估计航向，不能作为传感器输入。ARM 配置使用同一 [Ubuntu ARM64 sysroot](../config/platform/README.md#6-rk3576-交叉构建)，未编译 ARM 版 ROS 2、视觉或 EGO，未验证 Pi 系统镜像及板端性能。

### EGO 节点池

首次 ASan/UBSan 回归中，`blocked_waypoint-replay` 应返回 3，却因进程退出时泄漏返回 1。`repro-block.log` 报 41,209 次分配共 1,313,816 字节。旧析构遗漏了指针数组，旧测试手动释放这些数组。[子模块修复](../../docs/EGO_FORK_PATCHES.md)后，`verified-block.log` 返回 3，任务仍为 `avoidance_return_requested`。安装版修复前后 29 份指令共 26,048 行逐字节一致，见 `compare-ego.log`。

- 非 ROS Debug 加 `BB_ENABLE_ASAN=ON`、`BB_ENABLE_UBSAN=ON`、`CMAKE_CXX_FLAGS_DEBUG="-O0 -g0"`，`ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`。`ctest -j2 -R '(NavigationReplay|TagReplay|FlightRuntimeBehaviorTest|OfflineNavigationTest|OdometryAdapterTest)$'` 通过 5/5，导航回放用时 197 s。只调整插桩构建的 CTest 上限，业务时限不变。`astar.so` 为普通 Clang 构建，泄漏由宿主进程的分配器检查。
- `BB_EGO_ASTAR="$D/ego-fixed/astar.so" python3 -m pytest -q -p no:cacheprovider companion/ros2_ws/flight/planning/ego/test_astar.py` 通过 6 项。单独用 colcon 构建 `plan_env`、`path_searching`，传 `-DBB_BUILD_OCCUPANCY_TESTS=ON -DBUILD_TESTING=OFF`，直接运行 `bb_occupancy_regression` 通过 187 项。旧 ROS 消息 `ConstPtr` 弃用及有符号比较警告仍存在，PCL 未启用 pcap。见 `ego-py.log`、`ego-colcon.log` 和 `ego-regression.log`。

### PX4 与传感器世界

使用[本地回环脚本](../../tools/README.md#本机-px4-回环)从安装树启动。SIH 为 `sihsim_quadx`，Gazebo 默认为 `gz_x500`。导航使用 MAVROS 本地位置和速度，前向 TMF 固定 2000 mm，测试驾驶员切模式、解锁，在接地并进入 `WAIT_DISARM` 后请求上锁。两组均为 `mavros_test_only`、`outputFaults=0`、`signal=0`、`exitReason=session_complete`。

| 证据 | 悬停目标 / 落地参考 | 峰值高度 | 核心发送 / 监视器收到 |
| --- | --- | --- | --- |
| `sih7/` | 0.65 / −0.30 m | 0.637 m | 2048 / 2032 |
| `gz6/` | 0.65 / −0.30 m | 0.627 m | 1880 / 1880 |

监视器晚于 MAVROS 订阅，计数差不能推断丢包。`px4_sim_contact.yaml` 在 `tests/fixtures/missions/`，不安装。原测试参考 −0.175 m 在 `gz4` 完成，`gz5` 仍停在 LANDING，85 s 后超时。`sih4` 启动时没有发现订阅者，已在仿真会话开始前增加等待。`sih5` 有一次 `command_stale`，保留原阈值，未确认调度延迟根因。`hover.yaml` 的默认降落问题仍未关闭。

175 g 平地世界单独执行[传感器检查](../../tools/README.md#gazebo-传感器)。原 `world.sdf` 的 SHA-256 为 `39e49c5e242f7c1333f517480d2feab60c00544282077be907623f6637050a27`。系统及 ROS 环境均复现退出时 SIGSEGV。`sensor-smoke/gdb2.log` 记录出错地址落在曾加载的 `libboost_thread.so.1.83.0` 范围内。仅给服务器预加载该库后 350 和 850 步检查均正常退出。`sensors1` 监视器收到图像但视觉进程处理 0 帧，改为等视觉订阅出现后再采集。`sensors2`、`sensors3` 分别处理 530、350 帧。

`sensors4` 同时运行未解锁的 PX4 SITL、MAVROS、Gazebo、图像桥与 `bb_vision`。监视器收到 10 次已连接状态、300 帧位姿、2807 帧 IMU 和 340 条下视扫描线。视觉进程处理前视 197 帧、下视 228 帧。启动日志有航向未就绪和未连接地面站提示。前视仅计数，扫描线每条 5 个值，未验证 5×5 全阵列、前向 TMF、OpenVINS 或该机体起降。

## 2026-12-30 分目录构建与回归

`main@7c8caf6` 加未提交修改。批次 `D=~/workspace/Boom_Birds-local/bb_build/offline-20261229-KjSF57M9`。`layout-moves.json` 记录原路径、新路径和移动前散列。移动 174 个 `.cpp`、148 个 `.hpp` 和 20 份模块文档，调整构建和测试前逐个校验。旧样本、YAML 及 Gazebo 资源未移动。

从仓库根执行，下例 `D` 指空的绝对路径。实际参数见批次内 `layout/build.sh`。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=171
bash companion/ros2_ws/flight/planning/ego/build.sh "$D/ego"
for v in ros noros; do
  ros=OFF
  if [ "$v" = ros ]; then ros=ON; fi
  cmake -S onboard -B "$D/layout/$v" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$D/layout/$v-install" -DBB_BUILD_TESTS=ON \
    -DBB_BUILD_VISION=ON -DBB_BUILD_ROS2="$ros" -DBB_EGO_TEST_LIBRARY="$D/ego/astar.so"
  cmake --build "$D/layout/$v" -j5 && cmake --install "$D/layout/$v"
  ctest --test-dir "$D/layout/$v" -j1 --output-on-failure
done
bin="$D/layout/ros-install/bin"
python3 tools/verify_navigation_replay.py "$bin" "$D/layout/nav" --ego-library "$D/ego/astar.so"
python3 -s tools/verify_tag_replay.py "$bin" "$D/layout/tag" --images
```

| Release 配置 | 通过的 CTest 目标 | GTest 按配置跳过 |
| --- | --- | --- |
| ROS 2 Jazzy，视觉开启 | 57/57 | 3 个仅适用于非 ROS 构建的用例 |
| 非 ROS，视觉开启 | 56/56 | 1 个 ROS 图像环回用例 |

安装版在源码树外用 `bb_replay --config …/share/boom_birds_onboard/config/runtime/replay.yaml --speed 0 --output-dir …` 运行。默认数据交付 1504/1504 个事件，生成 603 条指令。`gazebo_validate.sh` 和 `px4_sitl_common.py --check` 为离线预检，未启动模拟器。

### 导航与恢复

`layout/nav.log` 和 `layout/nav/` 保存新结果。仿真和回放只忽略 `sink`，逐条比较指令与全部运行计数。另将 5 对 `commands.jsonl` 分别与移动前的 `nav-final/` 用 `cmp` 对照，10 个文件逐字节一致。全部仿真场景的碰撞采样数为 0。

| 场景 | 事件 | 指令 | 终态 |
| --- | ---: | ---: | --- |
| hover | 1504 | 603 | COMPLETE |
| obstacle | 1480 | 593 | COMPLETE |
| route_hover（旧 JSON） | 2387 | 987 | COMPLETE |
| detour | 4705 | 1995 | COMPLETE，规划 1 次，经过 2 个中间点 |
| blocked_waypoint | 768 | 333 | 3 次请求均无路径，`avoidance_return_requested`。仿真退出 1，回放最后一批故障退出 3 |

从绕行第 7 秒分别中断遥测、取消 Offboard、停止 TMF。前两组分别以 `telemetry_timeout` 和 `offboard_lost` 结束。TMF 过期后没有经过新中间点，录包中的导航和飞控仍按原轨迹变化，最后触发 `unexpected_disarm`。这是固定输入回放，不能据此判断扰动后的真实轨迹。

5 组 `--recovery-file` 均未改变悬停回放的指令。冲击后经过稳定、制动和等待，失锁后经过制动和等待。辅助证据耗尽均报告 `flow_or_range_lost`。冲击后中断 IMU 触发 `shock_aiding_timeout`，不提供 IMU 则不报冲击。注入重锁证据后由 `probe` 进入 `back_entry`，随后录包解除武装触发 `control_lost`。未验证完整返航。

### 下视图像

`layout/tag.log` 和 `layout/tag/` 保存 703 个周期的正常用例及 6 组异常。480 张合成 PNG 经 OpenCV 逐帧识别，管道产生 480 个有效落点，正常任务以 `landed_disarmed` 完成。错误 ID、缺测距、过期和重复目标均达到阶段超时。下降中丢标为 `task_tag_lost`，失去 Offboard 为 `manual_mode`。使用理想参考跟随与合成飞控状态，未调用 PX4。详见[输入与配对](../src/mission/tasks/README.md)。

### RK3576

按[平台说明](../config/platform/README.md)以 Clang 18、LLD 和 SDK 的 Ubuntu sysroot 交叉编译。`layout/arm-install/bin/` 的 8 个文件均为 AArch64 ELF。`layout/qemu-check.sh` 用 `qemu-aarch64-static -L "$AARCH64_SYSROOT"` 分别启动安装版 `bb_core_sim`、`bb_core`、`bb_tag_replay`。本机仿真与回放的 603 条指令匹配。另读 x86_64 悬停录包，1504 个事件全部交付，603 条指令与 x86_64 回放逐条相同。Tag 任务 703 个周期完成，与调整目录前的 ARM 结果一致。

早期 `qemu-probe/` 未加载 ARM 版 EGO 库，长距离用例触发 `velocity_command_limits`。本次未验证 ARM 上的绕行、视觉、ROS 2、RKNN/RGA 或实板行为。

## 2026-12-29 PX4 隔离仿真

目录调整前在 WSL 跑过，使用当时构建的 `bb_onboard`。批次根的 `simMonitor.py` 分别取 `sih sih9` 和 `sitl gz4`，使用不同 ROS 域、回环地址和独立工作目录。程序参数为 `--environment sih`（附本次仿真 PID）或 `--environment sitl`，另设 `--exit-after-session` 和 `--mission …/sim_touch.yaml`。PX4 `15bc57098c`，SIH `sihsim_quadx`，Gazebo 8.15.0 默认世界 `gz_x500`。

- 导航输入取仿真 MAVROS 本地位姿和速度。前向 TMF 采用 32 × 32、2000 mm 合成帧，时间戳取上一帧位姿。没有运行 OpenVINS 或比赛场地传感器世界。
- 脚本模拟驾驶员进入 Offboard、解锁，并在模拟器报告接地且任务处于等待解除武装阶段后普通上锁。`sih9` 和 `gz4` 的 `app.log` 分别记录 1429、1739 条 `mavros_test_only` 指令，输出故障均为 0，`output/logs/onboard.jsonl` 均以 `landed_disarmed` 完成。Gazebo 期间速度差达到 0.306208 m/s，超过 0.30 m/s 时保持指令，随后恢复。
- `sih6` 原悬停任务到期仍处于 LANDING，由脚本停止。`sih7` 仅调低仿真地面仍未完成。ULog 的 `LNDMC_Z_VEL_MAX` 为 0.25 m/s，PX4 `MulticopterLandDetector.cpp` 的下降判据为其 1.1 倍。任务下降限速 0.25 m/s 低于 0.275 m/s，可能影响接地判定。
- 两次成功运行都只在批次任务中使用 `home_position_enu_m.z=-0.175`、`landing_speed_mps=0.30`。`sih8` 等待自动上锁期间先触发 `offboard_lost`。未改工程默认值、飞控参数或会话终止条件。未通过默认任务自主起降、标准 launch、实机或实飞验收。

## 2026-12-29 集成验证

WSL x86_64，`main@7c8caf6` 加未提交修改。证据目录 `D=~/workspace/Boom_Birds-local/bb_build/integration-20261229-AvRmiqFx`。
以下为目录调整和离线管道接入之前的验证快照。

| 构建 | CTest 目标 | 配置相关跳过项 |
| --- | --- | --- |
| Debug，ROS 2 Jazzy | 54/54 | 3 个仅非 ROS 用例，覆盖无 ROS 时的入口和相机标定行为 |
| Release，关闭 ROS 2 | 53/53 | 1 个 ROS 图像环回用例 |

两种构建都打开视觉和测试。Release 源码输入仅取 `git ls-files --cached --others --exclude-standard` 可见的 `onboard/`、
旧 `boom_birds_bringup/config/flight_tasks` 和 `boom_birds_sim/assets/rmuc2027/models`。落盘前后校验 507 个文件。
旧任务 3 个 YAML 供任务迁移对照，82 个模型文件供 Gazebo 场地配置检查。未启动 Gazebo。
`old_replay_frames.jsonl` 测试样本已加精确 Git 例外，旧行为对照 15 项均运行。

```sh
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=171
cmake -S onboard -B "$D/b" -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_ROS2=ON -DBB_BUILD_TESTS=ON -DBB_BUILD_VISION=ON -DCMAKE_INSTALL_PREFIX="$D/install"
cmake --build "$D/b" -j5
cmake --install "$D/b"
ctest --test-dir "$D/b" --output-on-failure -j1
cmake -S "$D/visible/onboard" -B "$D/release" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBB_BUILD_ROS2=OFF -DBB_BUILD_TESTS=ON -DBB_BUILD_VISION=ON -DCMAKE_INSTALL_PREFIX="$D/rel-install"
cmake --build "$D/release" -j3
cmake --install "$D/release"
ctest --test-dir "$D/release" --output-on-failure -j1
```

两套安装树分别运行 `bb_simulation --config … --mission … --scenario … --output-dir …`，再用 `bb_replay --config … --mission … --replay-file … --output-dir …` 回放。
逐条解析 `commands.jsonl`，只忽略 `sink`，另比对全部运行计数和会话状态迁移时间。各组均无碰撞。默认独立回放交付 1504/1504 个事件、603 条指令。

| 场景 / 任务 | 事件 | 指令 | 仿真 / 回放退出码 | 结果 |
| --- | ---: | ---: | --- | --- |
| hover / hover | 1504 | 603 | 0 / 0 | COMPLETE |
| obstacle / hover | 1480 | 593 | 0 / 0 | 目标段外障碍，COMPLETE |
| route_hover / legacy_route_hover.json | 2387 | 987 | 0 / 0 | 旧路线，COMPLETE |
| blocked_waypoint / waypoint | 768 | 333 | 1 / 3 | FAULT_LATCHED，avoidance_return_requested |

受阻回放修复前发出 340 条指令，原因变成 `telemetry_timeout`。修复后与仿真相同，故障发生于最后一批输入，
`fault.observedDuringTail=false`，按原输入耗尽契约退出 3。截断用例另测等待阶段超时。
导航位姿配对覆盖 100 ms 边界、跨 ±π、时钟和坐标系重置、迟到和过期。悬停 655 个采样时刻中有 654 帧可对照，
最后一帧仍在延迟队列。只评价仿真传感器，与真实 VIO 精度无关。

`test-final.log`、`rel-final-test.log`、`installed-check.json`、`check-install/`、`check-rel-install/` 为本次证据。
未跑本版全量消毒器、Gazebo/PX4 SITL/SIH、交叉编译、实板或实飞。

## 1. 环境

| 项 | 值 |
| --- | --- |
| 系统 | Ubuntu 24.04.5 LTS（WSL2 x86_64） |
| 编译器/构建 | g++ 13.3.0、CMake 3.28.3、Ninja |
| 依赖 | Eigen 3.4、yaml-cpp 0.8、OpenCV 4.6（含 aruco）、GTest 1.14、ROS 2 Jazzy |
| 构建配置 | Debug（默认）、ASan+UBSan、ROS 2、安装树；Release 见 §9 |
| 源码基线 | `main @ 7c8caf6f530adee27be643fa080ab6ce27f690de` + 未提交 `onboard/` 与文档修改 |
| 验证时间 | 2026-12-29 01:00–02:2x（Asia/Shanghai），期间并行修复 foundation review P0/P1 |

## 2. 构建与静态检查

```bash
cd /home/waterc/workspace/Boom_Birds/onboard
cmake -S . -B $BE/build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON
cmake --build $BE/build -j2
```

- 结果：成功（启用 -Wall -Wextra -Wpedantic -Wshadow；OpenCV 头以 SYSTEM 引入；构建目标含 bb_core/bb_core_sim/bb_vision/bb_onboard/bb_simulation/bb_replay 与 bb_app_core/bb_sim_app/bb_sim_core）。
- `BB_BUILD_VISION=OFF`：子 Agent 独立构建 `vision-build-novision` 成功（unit/integration 构建、vision 用例 skip、bb_vision 目标不生成）；本轮最终修复后未重跑 novision 全量 ctest。
- **目标级真值隔离（第十二轮）**：`bb_app_core` 不链接 `bb_sim_core`；`SimulationDriver` 仅在 `bb_sim_app` → `bb_core_sim`；`nm` 符号检查：`bb_core`/`bb_vision`/`bb_replay`/`bb_onboard`/`bb_simulation` 的 `SimulationWorld`/`SimulationEvaluator`/`runSimulation` 均为 0，`bb_core_sim` 为 16/6/41；`bb_core --mode simulation` 返回 2 并提示 `bb_simulation`，`bb_core_sim --mode replay` 返回 2；证据 `evidence/sim-isolation.txt`。
- 构建期元数据：`BB_GIT_BASELINE=7c8caf6f...`、`BB_GIT_DIRTY=dirty`、`BB_SUBMODULE_STATUS`（两子模块短哈希/分支）、`BB_BUILD_TYPE=Debug` 已注入并写入回放 metadata。
- 编译期 ID 拒绝（`evidence/vehicle-id/vehicle-id-check.log`）：
  - `BB_VEHICLE_ID=0` → `VehicleConfig.hpp:23 #error "Invalid BB_VEHICLE_ID..."`，exit 2；
  - `BB_VEHICLE_ID=2` → `VehicleConfig.hpp:21 #error "BB_VEHICLE_ID=2 has no measured vehicle parameters..."`，exit 2；
  - `BB_VEHICLE_ID=1` → exit 0。
- 平台条件构建（`evidence/vehicle-id/platform-*`）：`BB_PLATFORM=raspberry_pi5` 与 `rk3576` 分别 configure=0、构建 `bb_hal`+`unit_PlatformTest`=0、运行 unit_PlatformTest=0（x86 host 上 `LinuxX86BuildSelectsLinuxBackend` SKIP 属预期）。**未交叉编译、未上板**。

## 3. 单元/集成测试

### 3.1 Debug，无 ROS（最终）

```bash
cd $BE/build
ctest --output-on-failure -j2        # 日志: evidence/ctest-debug-final.log
```

- **29/29 通过**，总耗时 **12.26 s**（第十四轮 G-04/FIFO 注入后最终运行；evidence/ctest-debug-final.log）。
- 组成：**23 个单测 + 6 个集成**：`ApplicationSmokeTest`（13 用例，含仿真/回放/进程监督/授权/线程）、`DefaultReplayEntryTest`（默认 replay.yaml + fixture）、
  `FlightRuntimeBehaviorTest`（**13**：预流无导航、hover 飞行指令、远目标 fail-closed、TMF 重复/旧 epoch、stop→start 拒绝、telemetryStall 可配置、real_hardware 需 CLI 授权、PX4/VIO 速度不一致 600 ms 恢复、非有限 PX4 速度 fail-closed、real_hardware 缺失速度估计短时保持/恢复、real_hardware 缺失速度估计超时闭锁、G-04 控制断档 fail-closed、G-04 默认 0.5s 断档对照 telemetry_stall）、
  `ThreadedRuntimeShutdownTest`（阻塞 sink 下控制推进 + stop 在回调释放后返回）、`VisionSelfTest`（合成 ID7）、`WaypointMissionTest`（3：航点位置门、waypoint 仿真 COMPLETE、obstacle 混合回波场景 COMPLETE/Clear）。
- 二轮审查后新增/修改的回归：`unit_ForwardGuardTest` **23 项**（coverage 边界、走廊未知阻塞、G-02 斜射线绕过 `AngledUnknownZoneCrossingNearCorridorIsBlocked`、G-06 计数不一致 `InconsistentZoneCountsAreRejected`）、
  `unit_SimulationSensorTest` **15 项**（G-01 混合回波 `MixedEchoWithoutDropoutConfirmsZeroZonesForCoverage`；F-04 仿真 PX4 速度向量 `px4VelocityNedMps`）、`unit_ConfigLoaderTest`（G-03/G-09 与第三轮 F-12：real_hardware 关闭 guard、低 coverage、放大超时/运动门、kp=0、alignment_samples=1、min_prestream 不一致、telemetry_timeout>gate age 均拒绝）、`unit_LoggerTest`（第三轮新增 `RuntimeWriteFailureIsCountedAndReported`：/dev/full 故障注入）、`unit_ReplayFormatTest`（第四轮新增 `LegacyTelemetryWithoutPx4VelocityVectorDisablesGate`，共 6 项）、`WaypointMissionTest` 第 3 用例。
- 第六轮新增/更新：unit_SchedulerTest **24 项**（+4：MeasuresActualFrequencySeparatelyFromTargetPeriod、EpochJumpReanchorsWithoutMassMisses、SchedulerEpochRaceTest.JumpBetweenNowAndEpochReadsDoesNotCountMassMisses、MeasuredFrequencyWindowRestartsAfterStopStart）；unit_OutputGateTest 新增 testDiscardPendingPrestream（自定义 main，PASS）；unit_ConfigLoaderTest 20 项（+guard_braking_exceeds_controller）；unit_ForwardGuardTest 23 项（停机距离/走廊速度期望随 F-17 更新）；unit_SimulationSensorTest 15 项；FlightRuntimeBehaviorTest 仍 9 项。
- 第七轮（round4 条件接受项）：unit_OutputGateTest 增 testCancelDuringBlockingSend 的 sendInFlight() 断言与 testDiscardPendingPrestream 的 prestream_missing 残余/独立计数断言（PASS）；unit_ForwardGuardTest 的 2 m/s 用例改用加宽走廊隔离验证 7.0 m→Obstacle、7.35 m→Clear（lanePointCount=1）；ConfigLoaderTest 20 项、FlightRuntimeBehaviorTest 9 项、SchedulerTest 24 项不变。
- 第八轮（F-04 ROS 路径）：FlightRuntimeBehaviorTest 增至 **10** 项（+RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable：real_hardware sink 能力/Mavros、缺失估计保持、恢复后发送）；ROS smoke 新增 velocity_local ENU→NED/NaN/超时断言；Debug/ASan/Release 均 29/29、ROS 30/30。第九轮按 round5 建议强化 smoke：NaN 相位须在 350 ms 内（<500 ms 缓存超时）失效，并新增 4 项 start() 选项负向校验；ROS ctest 30/30（11.23 s，smoke 4.67 s）。
- 第十轮（R5-01 + TSan）：FlightRuntimeBehaviorTest 增至 **11** 项（+RealHardwareVelocityEstimateUnavailableTimesOut：180 ms 缺失保持→恢复发送→500 ms 缺失闭锁；ConfigLoaderTest 新增 velocity_feedback_timeout_zero 负向）；ProcessSupervisor 信号转发标记改为 std::atomic<int>（compare_exchange）；TSan 全量 29/29（83.41 s，build-tsan，setarch x86_64 -R 禁 ASLR，suppressions 仅外部 OpenCV/TBB）。
- 第十一轮（round6 P3）：rotateSessionForMission 重置 velocityUnavailableSince_（新任务不继承旧计时）；FRB 超时用例增加“恢复后再次缺失 160 ms 不闭锁”断言（真实验证 reset，counter=18）；归档无抑制 TSan 原始日志 evidence/tsan-unsuppressed.log（27/29、100 条外部 OpenCV/TBB warning，2 个视觉测试因外部库失败；supervisor 竞争修复后无 warning）；文档修正 R6-01/R6-03/R6-04。
- 第十二轮（目标级真值隔离）：新增 bb_sim_app（SimulationDriver）与内部 helper bb_core_sim；bb_simulation 监督 bb_core_sim；bb_core 仅 onboard/replay；ApplicationSmokeTest 的 simulation supervisor 用例改用 bb_core_sim 脚本；Debug ctest 29/29（FRB 11）；nm 符号检查见 evidence/sim-isolation.txt。
- 第十三轮（round7 P3）：OnboardDriver ROS-OFF 提示修正（--mode replay；simulation 走 bb_simulation/bb_core_sim）；supervisor usage 按 coreName；coreUsageText(programName) 使 bb_core_sim --help 显示自身用法；文案/计数/兼容性说明同步；Debug ctest 29/29。
- 第十四轮（G-04/Logger 故障注入）：FlightRuntimeBehaviorTest 增至 **13** 项（+OutputGapFailsClosedAndStopsCommands：max_step_gap_s=30ms、控制 2 周期 60ms 未执行 → velocity_output_gap_or_reset → FaultLatched/gate cancel/无新指令；+LongControlGapFailsViaTelemetryStallByDefault：默认 0.5s/150ms 下 600ms 断档 → FaultLatched(telemetry_stall)、未进 compute）；LoggerTest 增至 **13** 项（+FifoClosedReaderIsCountedAsWriteFailure：FIFO 关闭读端 EPIPE → writeErrors/flush/healthStatus/stop；SIGPIPE RAII）；Debug ctest 29/29。
- 第十五轮（round8 P3）：修正 G-04 测试注释（60 ms/30 ms）；新增默认配置 600 ms 断档对照测试（telemetry_stall 先闭锁，FRB 13）；FIFO 测试 SIGPIPE 改 RAII guard；文档计数 11→13、默认时序边界说明；Debug ctest 29/29。
- 验证期间失败并修复：`ApplicationSmokeTest` metadata 断言（Git 宏注入）、`unit_ReplayFormatTest`/默认回放 fixture（真实 hover 录制 + 合成篡改 fixture）、`unit_ForwardGuardTest`（helper/coverage/docking/G-02/G-06）、`unit_MissionLoaderTest`（新航点）、`unit_ConfigLoaderTest`（G-09 新增用例）、`unit_ForwardGuardTest.CoveragePolicyAllowsMinimumBoundaryAndRejectsBelow`（状态/计数同步）；最终全部通过。
- 单独计数：`unit_ForwardGuardTest` 23 项、`unit_TmfTest` 14 项（`evidence/forward-guard-test-count.txt`、`tmf-test-count.txt`）；`unit_SimulationSensorTest` 15 项。

### 3.2 ASan + UBSan（最终）

```bash
cmake -S . -B $BE/build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON \
  -DBB_ENABLE_ASAN=ON -DBB_ENABLE_UBSAN=ON
cmake --build $BE/build-asan -j2
cd $BE/build-asan
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 ctest --output-on-failure -j1
```

- **29/29 通过**，**53.47 s**（evidence/asan-configure.log、asan-build.log、asan-ctest.log；第十轮重跑）。
- 期间发现并修复：`Tmf8829SensorModel` 持有 `const SimulationConfig&` 造成 stack-use-after-scope（改为按值保存），
  修复后 `unit_SimulationSensorTest` 与全量 29 项 ASan 均通过。

### 3.3 线程/并发专项

- `integration_ThreadedRuntimeShutdownTest`（Debug 与 ASan 均通过）：阻塞 sink 发送期间控制周期继续推进（`controlCycles` 增长），
  `stop()` 不提前返回（等待在途回调），释放 sink 后 6 s 内返回；无 UAF/死锁。
- `integration_ApplicationSmokeTest` 覆盖 SIGINT/SIGTERM、进程监督、拒绝错误授权、默认入口、线程模式等 13 项。
- **TSan 全量构建/ctest（第十轮 DONE；第十一轮补原始日志）**：`build-tsan`（Debug + `-DBB_ENABLE_TSAN=ON`，ROS OFF，vision ON）构建成功；Linux 高熵 ASLR 与 GCC 13 TSan 冲突（`unexpected memory mapping`），用 `setarch x86_64 -R` 禁用 ASLR 运行；`TSAN_OPTIONS="halt_on_error=0:second_deadlock_stack=1:suppressions=$BE/evidence/tsan-suppressions.txt"` 下 ctest **29/29、0 warning**（独立复验 77.35 s；实现者最终 83.41 s 与矩阵并发）。
  - 发现并修复 1 处真实代码数据竞争：`src/application/ProcessSupervisor.cpp` 信号转发标记 `volatile sig_atomic_t` 改为 `std::atomic<int>`（`compare_exchange_strong`）；信号由任意线程投递时与主线程 reset/load 构成 data race（TSan 报于 `ApplicationSmokeTest.SupervisorForwardsSigtermToBothChildren`）；修复后该用例无抑制也 0 warning。
  - 抑制（外部库，非本工程代码）：`libopencv_aruco.so.406`/`libopencv_core.so.406`/`libopencv_imgproc.so.406` + `libtbb.so.12` 在 `cv::aruco::detectMarkers` 内部的 data race；**无抑制原始日志** `evidence/tsan-unsuppressed.log`：27/29、99 条 warning（此前 100 条，随 OpenCV/TBB 并行时序波动；栈全在 OpenCV/TBB；2 个视觉测试因外部库失败），supervisor 用例无抑制 PASS、0 warning；修复信号竞争并仅抑制外部库后 29/29 零 warning。
  - 限定：`called_from_lib` 可能遮蔽“我方数据被 OpenCV/TBB 线程访问”的竞争（当前检测路径仅本地 Mat，未见此类栈）；外部库内部竞争未修复；`halt_on_error=0` 需查 warning 计数；仅 x86_64 离线非 ROS，ROS 构建/真实设备未在 TSan 下运行；**不可宣称“零竞争/全平台通过”**。详见交付 §7-23。
  - 发现并修复 1 处真实代码数据竞争：`src/application/ProcessSupervisor.cpp` 信号转发标记 `volatile sig_atomic_t` 改为 `std::atomic<int>`（`compare_exchange_strong`）；信号由任意线程投递时与主线程 reset/load 构成 data race（TSan 报于 `ApplicationSmokeTest.SupervisorForwardsSigtermToBothChildren`）；修复后通过。
  - 抑制（外部库，非本工程代码）：`libopencv_aruco.so.406`/`libopencv_core.so.406`/`libopencv_imgproc.so.406` + `libtbb.so.12` 在 `cv::aruco::detectMarkers` 内部的 data race；不抑制时 TSan 报告 101 条 warning（仅 1 条为 ProcessSupervisor，其余栈均在 OpenCV/TBB），2 个视觉测试因外部库报告失败；修复信号竞争并仅抑制外部库后 29/29 零 warning。OpenCV/TBB 未修改；限制记入 §10 与交付 §7-23。TSan 仅 x86_64 离线非 ROS，未覆盖 ROS 构建/真实设备。

### 3.4 旧 Python 基线（只读执行，见 audit）

- `test_portable.sh` 94 passed；TMF input 16、TMF model 40、FlightSession 49、FlightCore 3、onboard 17、frames 6、PX4 frames 纯子集 238、
  velocity guidance 纯子集 28、control/MAVROS 纯子集 78、truth 相关 146、sim 纯逻辑 16 通过；裸 venv 30 个 rclpy 失败 + 1 `sensor_msgs_py` 缺失；
  全量 `test.sh`/CTest/ROS/Gazebo 未跑。证据：`audit/test_baseline_audit.md`、`evidence/test_baseline.txt`。

## 4. 仿真（自研确定性仿真，非 Gazebo/SITL/SIH）

| 运行 | 命令要点 | 结果 | 证据 |
| --- | --- | --- | --- |
| hover 默认 | bb_simulation --config onboard/config/runtime/simulation.yaml --output-dir $BE/evidence/sim-run-08（监督 bb_core_sim） | **exit 0**；COMPLETE / mission completed；13.08 s、655 ticks、603 指令全部接受（gateAccepted=gateSent=sinkSent=603）；TMF 实测 14.98 Hz；velocityFeedbackMismatches=0；criteria 全 ok | evidence/sim-run-08/ |
| waypoint | 临时 config 指向 `config/missions/waypoint.yaml`，相同 scenario | **exit 0**；COMPLETE；18.32 s、916/917 ticks、865 指令；mission completed；criteria 全 ok | `evidence/sim-waypoint/`、`integration_WaypointMissionTest`（3/3） |
| obstacle（G-01 后） | `--scenario config/scenarios/obstacle.yaml --duration-s 30` | **exit 0**；COMPLETE；12.88 s、645 ticks、593 指令；`guard.status=clear`、`nearestLaneDistanceM=1.767`、`lanePointCount=7`（2 m 盒体在 hover 0.8 m 目标航段 0.94 m 外 → Clear）；`invalidVelocityCommands=0`；无碰撞。**不演示“障碍→Obstacle→停”** | `evidence/sim-obstacle-03/`、`integration_WaypointMissionTest.ObstacleScenarioKeepsMixedEchoFramesValidAndCompletes` |
| obstacle（G-01 修复前，历史） | 同上 | **exit 1**（fail-closed）：`guard=invalid_data/insufficient_valid_zone_coverage`，混合帧 96/1024 命中、coverage=0.09375 → 保持地面 → 1 s 后 Plant 自动上锁 → `FAULT_LATCHED`（3.04 s，未碰撞） | `evidence/sim-obstacle-02/`（历史对照） |

说明：G-01 修复后仿真 `noReturnConfirmed = !anyDropout`（无丢区时未命中 0 区为确认无回波），混合命中帧 coverage=1.0；
obstacle 场景 2 m 盒体在目标航段外，Guard 按走廊得到 Clear（`lanePointCount=7`，与早期 `sim-obstacle-01` 行为一致），
该场景用于证明混合帧可解码/通过覆盖门，**不证明**“检测障碍→Obstacle→停车”；目标航段内障碍会判 `Obstacle` 并保持（仿真地面保持 1 s 后
auto-disarm → 失败，属 fail-closed，未作为通过用例）。真实 ROS 桥仍固定 `noReturnConfirmed=false`，混合帧会 fail-closed（真实 TMF 路径 BLOCKED，见交付 §7-0）。

## 5. 回放

| 运行 | 结果 | 证据 |
| --- | --- | --- |
| 默认入口：bb_replay --config onboard/config/runtime/replay.yaml（fixture 为 hover 真实录制 1504 事件、1.5 MB；监督 bb_core --mode replay） | **exit 0**；COMPLETE / mission completed；eventsDelivered=1504/1504；655 ticks；603 指令；initial_time=0、earliest_event_available=20 ms、initial_phase_offset=20 ms；session 过渡与仿真逐项一致 | evidence/replay-default-07/、integration_DefaultReplayEntryTest；fixture 已由新仿真重生成并含 px4VelocityNedMps |
| 回放仿真录制 `evidence/sim-run-02/replay.jsonl`（更早一次） | exit 0；1504/1504；603 指令；transitions 与 sim-run-02 一致 | `evidence/replay-default-01/` |
| 格式/篡改/IO 负向 | `unit_ReplayFormatTest` 通过（合成 fixture `fixture_replay_v1.jsonl` 5 行/16×16/4 事件；未知键/重复键/非单调/坏 metadata/IO 失败） | 单测 |
| epoch>1 录制 | **NOT SUPPORTED / NOT RUN**：`ReplayClock` 仅 epoch=1；见交付 §7 | 无 |

## 6. 安装树与入口

```bash
cmake --install $BE/build --prefix $BE/install-test
$BE/install-test/bin/bb_simulation --config $BE/install-test/share/boom_birds_onboard/config/runtime/simulation.yaml \
  --output-dir $BE/evidence/install-sim-06/out --duration-s 30
```

- install exit 0；安装树含 6 个可执行文件 `bin/{bb_core,bb_core_sim,bb_onboard,bb_replay,bb_simulation,bb_vision}`（5 个对外入口 + 内部 helper `bb_core_sim`）与 `share/boom_birds_onboard/{config,docs}`（config 含 calibration/missions/scenarios/runtime）。
- 真实入口链：`bb_simulation` 监督 `bb_core_sim --mode simulation`、`bb_replay` 监督 `bb_core --mode replay`、`bb_onboard` 监督 `bb_core --mode onboard + bb_vision`；`bb_core --mode simulation` 被拒绝并提示（`evidence/sim-isolation.txt`）。
- 安装后 `bb_simulation`：**exit 0**，COMPLETE，13.08 s，655 ticks，603 指令，criteria 全 ok（30 s 预算，未触达预算）。
- 安装后 `bb_replay --help` exit 0；`bb_vision --self-test` exit 0 且 `ok:true`（合成 tag36h11 ID7）。
- 证据：`evidence/install-sim-06/`（install.log、stdout.log、out/）；更早 install-sim-02/03/04/05 保留。
- 安装后的 `bb_replay` 默认 `replay_file` 指向源树 `tests/fixtures/...`，安装树不含 tests；需显式 `--replay-file`（未作为安装后默认回放验证）。

## 7. 视觉

- `bb_vision --self-test`（Debug/安装树）：`{"selfTest":"vision","ok":true,"detector":"april_tag",...tagId:7...}`，exit 0。
- `integration_VisionSelfTest` 通过（合成 ID7 检测）；`unit_AprilTagDetectorTest` 11 项通过（OpenCV 合成图；非真实相机/实体板）。
- 非 ROS 构建 + enabled 配置启动 `bb_vision` 明确报 ROS 错误 exit 2；禁用配置时打印 `vision disabled by config` exit 0。
- 双进程 `bb_onboard`（ROS）：见 §8。
- 未验证：真实相机/内参/畸变/运动模糊、前视检测（未迁移，只统计/健康）、PnP、YOLO/RKNN、观测话题被 bb_core 消费（当前不消费）。

## 8. ROS 2 / MAVROS 适配

- 构建：`source /opt/ros/jazzy/setup.bash` 后 configure `-DBB_BUILD_ROS2=ON -DBB_BUILD_VISION=ON` 成功（`evidence/ros-configure.log`、`ros-build.log`、`ros-build-02.log`）。
- ctest：**30/30 通过**，11.95 s（evidence/ros-ctest.log；含 integration_ros2_bridge_smoke，5.68 s）。首次运行 smoke 失败 2 项：Ros2MavrosBridge 仅接受 type_mask=2503，而带非零加速度前馈的命令由 mapper 生成 2055 → ros2_type_mask_invalid；已修复桥为接受 2503/2055 并原样发布、smoke 期望改为 2055，重跑 30/30 通过。**F-04 说明（第八/九/十轮）**：bridge 订阅 <mavrosNamespace>/local_position/velocity_local（TwistStamped；MAVROS 2.15.1 线速度为 local ENU），转 NED (E.y,E.x,-E.z)，按 mavrosVelocityTimeout（默认 150 ms）判时效，非有限/过期/无数据 → estimateValid=false＋零向量；real_hardware 下缺失估计时短时保持不发指令（velocityFeedbackUnavailable，不闭锁），连续缺失达到 velocity_feedback_timeout_ms（默认 3000 ms）→ fail-closed 闭锁（第十轮 R5-01）；环回 smoke 覆盖 ENU→NED/NaN 立即失效（<500 ms 缓存超时）/超时与 4 项 start() 选项负向校验（空/绝对 topic、负/零 timeout）；**真实 MAVROS/PX4 端到端未验证**。
- `integration_ros2_bridge_smoke` 验证：遥测/导航/TMF 输入映射（含无效/未来时间戳/格式丢弃计数）、无订阅者拒发、额外 local 发布者拒发、`close()` 后拒发、外部 `rclcpp::init` 所有权/关闭、type_mask=2055 与速度/加速度/yaw 字段、yaw_rate=0。**均为本机 DDS 环回 + 假对端，不是真实 MAVROS/PX4**。
- `bb_onboard` 双进程冒烟（ROS 构建，`ROS_DOMAIN_ID=173`/LOCALHOST，cameras.enabled=true，无相机发布者）：启动 bb_core + bb_vision，6 s 后 SIGINT，supervisor 转发；两进程均 exit 0、无残留；`detections.jsonl` 0 字节、`vision_summary.json` 记录 front detector not configured / frames 0 / consumedByCore=false；core 日志记录 dry_run、recording sink、无真实输出。证据 `evidence/onboard-ros-03/`。
- 未验证：真实 MAVROS/PX4、真实相机/图像回调、观测话题消费、前视检测、桥在实机时序/丢包/重启 epoch 下的行为。

## 9. Release 构建

- Release（`build-release`，`-DCMAKE_BUILD_TYPE=Release -DBB_BUILD_TESTS=ON -DBB_BUILD_ROS2=OFF -DBB_BUILD_VISION=ON`，`-j2`）：
  configure=0、build=0；ctest **29/29 通过**，6.85 s（evidence/release-configure.log、release-build.log、release-ctest.log）。
- 仅 x86_64 离线验证；Release 未做 ROS/安装后/实板验证。
- 记录：一次并行编辑期间 Release 的 `ConfigLoader.cpp.o` 早于 G-09 源码落盘，导致 `unit_ConfigLoaderTest` 2 项失败；强制重编 `ConfigLoader.cpp`（touch 后重建）后 29/29 通过，最终库已核实含 G-09 上限检查（以最终 `release-ctest.log` 为准）。

## 10. 未运行 / 未完成 / 明确不宣称通过

| 项 | 状态 | 说明 |
| --- | --- | --- |
| 全量 TSan 构建与 ctest | **DONE（29/29，0 warning；独立复验 77.35 s）** | build-tsan（x86_64，非 ROS）；setarch x86_64 -R 禁 ASLR；suppressions 仅外部 OpenCV/TBB；无抑制原始日志 evidence/tsan-unsuppressed.log（27/29、99 条外部 warning，此前 100 条）；发现并修复 ProcessSupervisor 信号竞争；called_from_lib 遮蔽/ROS/实机未验证为残余（§3.3、交付 §7-23） |
| `BB_BUILD_VISION=OFF` 最终全量 ctest | **NOT RUN（最终）** | 早期独立构建通过；最终修复后仅平台构建使用 vision OFF |
| 目标级真值隔离（bb_app_core→bb_sim_core） | **DONE（第十二轮）** | bb_app_core 不链接 bb_sim_core；SimulationDriver 仅进 bb_sim_app→bb_core_sim；正式可执行 0 个 SimulationWorld/SimulationEvaluator/runSimulation 符号；见 §2/§6、evidence/sim-isolation.txt |
| Gazebo / PX4 SITL / SIH | **NOT RUN** | 无启动 |
| 真实 MAVROS/PX4 端到端、真实 TMF/相机、真实输出 | **NOT RUN / BLOCKED** | 无设备连接/实测标定；真实输出默认关闭；real_hardware 配置需 measured 标定 |
| RPi5 / RK3576 实板、交叉编译、RKNN/RGA | **NOT RUN / NOT BUILT** | 仅 x86 host 条件构建 + 探针测试 |
| 旧 Python 全量测试/ROS 旧栈/Gazebo 旧栈 | **NOT RUN** | 仅只读基线子集 |
| Logger 写失败注入 | **DONE（/dev/full + FIFO 关闭读端）** | 第三轮修复 flush 失败却计 written 的缺陷并新增 RuntimeWriteFailureIsCountedAndReported；第十四轮新增 FifoClosedReaderIsCountedAsWriteFailure（读端关闭 → EPIPE → flush 失败/writeErrors≥1/written 不增/healthStatus 报错/stop 可退出）；磁盘满中途恢复等其它故障未测 |
| F-04 真实 ROS 路径（MAVROS velocity_local） | **PARTIAL（软件链路 + 环回验证；真实 MAVROS/PX4 NOT VERIFIED）** | 仿真/回放一致性门 + R3-01/R3-02 已修；第八轮桥订阅 local_position/velocity_local（ENU→NED、mavrosVelocityTimeout=150 ms、非有限/过期 → estimateValid=false/零向量）；real_hardware 下缺失估计时短时保持（计数 velocityFeedbackUnavailable、不闭锁），连续缺失达到 velocity_feedback_timeout_ms（默认 3000 ms）→ fail("px4_velocity_estimate_unavailable_timeout") 闭锁（第十轮 R5-01；新任务重置计时 R6-02；≥阈值不可恢复、无关闭开关、需台架标定 R6-04）；环回 smoke 覆盖 ENU→NED/NaN 立即失效(<timeout)/超时与 4 项选项负向校验，FRB 新增 RealHardwareHoldsCommandsUntilPx4VelocityEstimateAvailable、RealHardwareVelocityEstimateUnavailableTimesOut、OutputGapFailsClosedAndStopsCommands、LongControlGapFailsViaTelemetryStallByDefault（13 用例）；**R5-04**：topic/timeout 为代码选项未接 YAML，0/负 timeout 与空/绝对 leaf 被拒；**R5-06**：非法 stamp 的 NaN 帧先丢弃，旧值最多保留 150 ms；真实 MAVROS/PX4 未验证 |
| 回放旧录制无 `px4VelocityNedMps` | **HANDLED（门禁用）** | 读取为 `estimateValid=false`（不伪造零速度）；`LegacyTelemetryWithoutPx4VelocityVectorDisablesGate` 覆盖 |
| 真实 TMF 混合回波 / ROS 桥覆盖 | **BLOCKED（真实路径）** | 仿真混合帧已修（obstacle exit 0/Clear，coverage=1.0）；ROS 桥仍清空 mask/固定 noReturn=false → 实机混合帧 fail-closed；无真实驱动/协议/标定；见交付 §7-0 |
| 障碍→Obstacle→停车端到端 | **NOT VERIFIED** | obstacle 场景 Clear（2 m 障碍在 0.8 m 目标段外）；目标段内障碍会 Obstacle+保持，但仿真地面保持 1 s 自动上锁 → FAULT，未作为通过用例 |
| G-04 控制断档闭锁注入 | **DONE（第十四轮）** | 新测试 OutputGapFailsClosedAndStopsCommands：max_step_gap_s=30ms，输入每 20ms 持续到达但控制 2 周期（60ms）未执行 → 恢复首帧 velocity_output_gap_or_reset → invalidVelocityCommands++/FaultLatched/gate cancel/无新指令；默认 0.5s 阈值下会先被 telemetry_stall(150ms)/vio_gap_reference_invalid(400ms) 捕获（纵深防御） |
| F-12 保留键 `startup_timeout_ms`/`shutdown_timeout_ms` | **RESERVED（无消费者）** | 其余 F-12 项已修（kp/alignment/重复 prestream/超时交叉校验/telemetryStall 接线）；保留键在 config README 注明 |
| 线程模式预流交接/快照新鲜度边界注入 | **NOT RUN** | round3 独立复验确认 session 同源主窗口关闭；第六轮 pending prestream 丢弃已单测（第七轮补 prestream_missing 残余断言）；同 session 旧快照 + 边界 freshness 与线程 handover 注入测试仍缺 |
| 真实输出/实机授权 Gate 层校验（P1-8） | **PARTIAL（driver+runtime 双层）** | OnboardDriver 入口 + FlightRuntime::initialize 均强制 `allowRealOutput`（第三轮，测试覆盖）；OutputGate 本身不持有授权位（绕过 FlightRuntime 的新入口仍无） |
| F-16 调度器实测频率/epoch 重锚 | **IMPLEMENTED + 单测；线程模式注入 NOT RUN** | TaskMetrics.measuredFrequencyHz（连续运行段窗口，start()/epoch 重置）、firstExecutionTime；poll/worker/start 以 epoch→now→epoch 一致采样，epoch 变化重锚定不计 miss；epoch 后首个周期只重锚不执行；SchedulerTest 24 项（含 epoch 竞态、stop/start 窗口）；**仍一任务一线程**、无窗口化频率/抖动分布，线程模式 epoch 重锚/实测频率日志无注入测试 |
| F-17 Guard 制动一致性 | **FIXED（配置/校验）；实机物理与高速 NOT VERIFIED** | 默认 0.3 与控制器 max_acceleration_mps2=0.3 一致；3 个 runtime YAML 同步；ConfigLoader 校验 guard.braking <= velocity.max_acceleration；2 m/s 边界用加宽走廊隔离验证 7.0 m→Obstacle / 7.35 m→Clear（lanePointCount=1）。**仅 ≤0.3 m/s 场景回归；≥1 m/s 高速未验证**（默认 16 分区 `4.6 m 外超出 0.165 m 垂直走廊、量程 5 m）；真实物理减速度/制动距离未实测 |
| F-13 取消提交点 | **PARTIAL（提交点已定义；在途不可撤回）** | sendInFlight_ 与最终 stopped 检查同临界区：cancel() 返回后不再产生新的发送提交；已提交（可能尚未进入 sink）的发送仍会执行一次且不可撤回（可能 latched）；sendInFlight() 可观测，testCancelDuringBlockingSend 断言阻塞期间/取消后 true、返回后 false；无 commit→send 确定性注入测试；cancel 不等待在途发送（P0-4） |
| F-07 pending prestream | **PARTIAL（正常交接已修；残余 prestream_missing）** | OutputGate::discardPendingPrestream() 仅丢 Prestream、计入独立 prestreamDiscardedCount()（不混入 overwrittenCount()）、不闭锁；outputStep 在 session active 时调用；OutputGateTest.testDiscardPendingPrestream 覆盖正常路径，并验证“从未成功发送 prestream 即 active → 首个 Flight 仍以 prestream_missing fail-closed、0 发送”；同 session 旧快照 freshness 边界与 FlightRuntime 级/线程 handover 注入仍缺 |
| 真实 PX4 restart/frame epochs、odom 帧契约、observe 可恢复错误、回放 metadata 交叉校验 | **NOT VERIFIED** | 见交付 §7 第 10–13 项 |
| ReplayClock epoch>1、旧回放格式 | **NOT SUPPORTED / NOT RUN** | 兼容限制 |
| 实飞、台架、部署、烧写、解锁 | **NOT DONE（禁止）** | 用户边界；未连接/修改设备 |

## 11. 复现入口与证据索引

- 证据目录：$BE/evidence/（ctest-debug-final.log、asan-*、ros-*、install-sim-06/、sim-run-08/、sim-waypoint/、sim-obstacle-02/、sim-obstacle-03/、replay-default-07/、vehicle-id/）。
- 独立审查复现：review/foundation/repro/、review/architecture-gap/evidence/、review/round2-*/evidence/、review/round3-architecture/、review/round4-architecture/（含 sched_epoch_race/sched_restart 探针）、review/round5-architecture/（快照 0315/0328、r5_options_probe、独立 ROS smoke；报告 §8 增量复验）、review/round6-architecture/（快照 0347、独立 TSan 构建/运行与无抑制复现；报告 126 行）、review/round7-architecture/（快照 0410 176 文件、vision OFF 独立构建、入口/安装/TSan 复核；报告 118 行）、review/round8-architecture/（快照 0431、G-04/FIFO 测试独立复跑与稳定性 repeat；报告 97 行）；F-04 ROS 环回日志 evidence/ros-smoke-velocity.log（velocity=6 (invalid=2)，PASS）；TSan 证据 evidence/tsan-{configure,build,ctest}.log、tsan-unsuppressed.log、tsan-suppressions.txt；目标隔离证据 evidence/sim-isolation.txt。
- 构建/测试通用命令见 [onboard/README.md](../README.md) 与 [交付说明](../../docs/REFACTOR_DELIVERY.md#8-独立审查--codex-入口与命令)。

## 2026-12-29 纠偏后集成验证（L3）

纠偏后停止重复审查与全量矩阵，按 L1/L2 开发、阶段 L3 集成；本节记录最新 L3（非 L4；ASan/UBSan/TSan/Release 全量待最终阶段重跑，历史结果见上文仅覆盖纠偏前 29 项）。

| 验证 | 结果 | 证据 |
| --- | --- | --- |
| Debug 构建 + 全量 ctest（无 ROS，vision ON） | **49/49 通过**（39 单测 + 10 集成），16.06 s | `$BE/evidence/l3-navigation/debug-build.log`、`debug-ctest.log` |
| ROS 2 构建 + 全量 ctest | **50/50 通过**（49 + integration_ros2_bridge_smoke），17.57 s | `$BE/evidence/l3-navigation/ros-build.log`、`ros-ctest.log` |
| 导航运行时避障（TMF→EchoProjector→ObstacleMap→AvoidanceSupervisor） | `algorithm.avoidance.enabled`（`simulation.yaml` 开启、`onboard.yaml` 默认关闭）：清晰 TMF 保持飞行并更新回波图；0.6 m 全视场障碍 → Guard Obstacle + Avoidance Stop/保持 → 无 Detour 规划器时重试耗尽 fail-closed（`avoidance_return_requested`）；障碍清除后恢复；默认关闭时既有 Guard 行为不变 | `integration_NavigationRuntimeTest`（4/4）、`evidence/l3-navigation/obstacle-sim.log` |
| 旧 27UC 路线任务（`--mission mission.json`） | `bb_simulation --scenario route_hover --mission tests/fixtures/missions/legacy_route_hover.json` → exit 0、COMPLETE、20.76 s、987 指令、0 碰撞、landed/disarmed；阶段 takeoff→out→hold→out(return)→land→cut→complete | `integration_RouteMissionEntryTest`（2/2）、`unit_RouteMissionDispatchTest`（5/5） |
| 安装树 | `cmake --install` exit 0；**8 bin**（bb_core、bb_core_sim[内部]、bb_onboard、bb_replay、bb_replay_convert、bb_simulation、bb_station、bb_vision）+ config/docs/launch/simulation gazebo 资产/replay fixtures | `$BE/evidence/l3/install.log` |
| 隔离安装树入口 | 复制到 `/tmp` 后：`bb_simulation` exit 0/COMPLETE/13.08 s/603 指令；`bb_replay` exit 0/1504/1504/603 指令；`bb_replay_convert --help`、`bb_station --help` exit 0 | `$BE/evidence/l3/installed-*`、`evidence/install-replay-01/` |
| 新增模块 L1 | NavTrajectory 26、NavMapping 26、NavPlanning 17、RouteMissionDispatch 5、RouteMissionEntry 2、MigrationParity 15、SitlEntry 14、SitlGuard 31、TagFlightTask 25、TmfContract 11、Camera 23、FrontVision 10、Gazebo 26、ReplayCompat 19、PlatformProfile 21、Station 22、MissionTaskConfig 10、SupervisorShutdown 7 全部通过 | 各 `$BE/evidence/dev-*/`、`$BE/evidence/l3/` |
| 证据边界 | 以上为 x86_64 软件/离线/仿真/回放/安装验证；**不证明**真实 MAVROS/PX4、真实 TMF/相机/实板、Gazebo/SITL 实跑、RPi5/RK3576、全部历史数据兼容或实飞就绪 | 见功能迁移矩阵 BLOCKED 表 |

说明：`integration_RouteMissionEntryTest` 的路线任务使用仿真场景 `config/scenarios/route_hover.yaml`（地面高度=27UC HOME z）与短路线夹具 `tests/fixtures/missions/legacy_route_hover.json`；路线参考经 `MissionManager` 的 0.55 m lookahead 适配 `VelocityController.max_position_error_m=1.0`，到达判定仍基于真实航点/进近点。