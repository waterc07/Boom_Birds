# 上位机离线回归

从仓库根运行，`BIN` 指向本次安装的 `bin/`，`D` 是绝对路径。工具要求输出子目录尚不存在。`--images` 使用系统 OpenCV，`-s` 排除用户目录中的 Python 包。

```bash
bash companion/ros2_ws/flight/planning/ego/build.sh "$D/ego"
python3 tools/verify_navigation_replay.py "$BIN" "$D/nav" --ego-library "$D/ego/astar.so"
python3 -s tools/verify_tag_replay.py "$BIN" "$D/tag" --images
```

不指定 `--ego-library` 时跳过绕行和绕行中断流用例。不指定 `--images` 时只跑检测记录回放。输入格式见[绕行与恢复](../onboard/src/navigation/planning/README.md)和[下视回放](../onboard/src/mission/tasks/README.md)。

## 本机 PX4 回环

需要 WSL 同级 `../PX4-Autopilot/build/px4_sitl_default`、Jazzy、MAVROS、pymavlink 和带 ROS 2、视觉的 CMake 安装树。两个用例串行执行。`PREFIX` 是安装根，`D` 是本轮输出目录。

```bash
source /opt/ros/jazzy/setup.bash
source ../PX4-Autopilot/build/px4_sitl_default/gz_env.sh
export PATH="/usr/bin:/bin:$PATH" GZ_CONFIG_PATH=/usr/share/gz
python3 -u tools/verify_px4_loopback.py sih "$PREFIX" "$D/sih"
python3 -u tools/verify_px4_loopback.py sitl "$PREFIX" "$D/sitl"
```

脚本占用 `px4-sim` 锁、域 184 和本机 UDP 端口。它检查本次 PX4 进程的路径、工作目录和仿真环境，模拟地面站心跳，切 Offboard、解锁，接地且进入 `WAIT_DISARM` 后请求上锁。导航取 MAVROS 的本地位置和速度，TMF 固定为 2000 mm。`--contact` 选择[接地测试任务](../onboard/tests/fixtures/missions/px4_sim_contact.yaml)，省略时使用安装目录的 `hover.yaml`。输出 `launch.log`、`logs/onboard.jsonl`、`descent.csv`，成功后写 `result.json`。这些用例不验证相机、OpenVINS 或真实测距。

`--auto-disarm` 跳过模拟驾驶员的上锁请求，等待 PX4 自行上锁。SIH 此项[未通过](../onboard/docs/VERIFICATION.md#2026-12-30-默认悬停与仿真测距)。

## Gazebo 传感器

沿用上面的 ROS 2 / PX4 环境。使用已生成的 175 g 平地世界和安装版 `bb_vision`。`--px4` 同时启动本地 PX4 SITL 和 MAVROS，只订阅已连接、未解锁的状态和本地位姿。不提供速度或模式命令。

```bash
WORLD="$HOME/workspace/Boom_Birds-local/bb_data/rmuc2027-radar-20261221-01/flat-world/trial1/world.sdf"
python3 -su tools/verify_gazebo_sensors.py "$PREFIX" "$WORLD" "$D/sensors"
python3 -su tools/verify_gazebo_sensors.py "$PREFIX" "$WORLD" "$D/sensors-px4" --px4
```

工具使用域 185、独立 Gazebo partition 和 `keep_boost_thread:=true`。它检查时钟、三路图像、IMU、下视扫描线和视觉进程的处理计数。结果见 `result.json`、`vision_summary.json`。各订阅者的接入时间不同，计数不能相减作为丢帧数。前视只做帧统计，下视运行 AprilTag 检测，场景不保证有可见标签。

# ULog 离线分析

依赖见根目录 `requirements.txt`（pyulog 固定为本次核验的 1.2.4）。请使用独立 Python 环境，不要将 pip OpenCV 装入 ROS 环境。显式指定日志和新输出目录：

```bash
python3 tools/analyze_height_logs.py /absolute/path/log_27.ulg --out /absolute/path/new-analysis
python3 tools/height_timeline.py /absolute/path/log_27.ulg
```

`analyze_height_logs.py` 输出 `metrics.json` 与 `log_summary.json`；`height_timeline.py` 打印秒级时间线。数据集字段须符合脚本读取的 PX4 日志版本，结果不代替原始日志复核。

相机预览、标定及回放见 [ROS 开发工具](../companion/ros2_ws/tools/README.md)。旧的显示旋转截图脚本及 `camera_orientation.json` 已移除；算法方向由标定的 `imageOrientation` 定义。
