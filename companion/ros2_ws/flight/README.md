# 27UC、空地与机载离线入口

从仓库根目录执行 `bash companion/ros2_ws/flight/rmuc2027_station/station.sh check` 检查网页服务。启动和复飞命令见[上位机说明](rmuc2027_station/README.md)。

| 环节 | 文件 |
| --- | --- |
| 网页与任务包 | [网页](rmuc2027_station/public/)、[服务端](rmuc2027_station/server.py)、[航线格式](mission/rmuc2027_route.py) |
| 27UC 仿真 | [任务入口](scripts/rmuc2027_braking.py)、[Gazebo](simulation/rmuc2027_gz_hover.py)、[仿真传感器与机体](simulation/) |
| 空地仿真 | [任务入口](rmuc2027_station/flat_flight.py)、[场地](rmuc2027_station/flat_world.py)、[飞行器](rmuc2027_station/flat_vehicle.py) |
| 机载离线 | [输入与候选指令](onboard/rmuc2027_onboard.py)、[测距帧](onboard/rmuc2027_tof_input.py) |
| 感知、导航与任务 | [感知](perception/)、[27UC 导航](navigation/rmuc2027_navigation.py)、[空地导航](navigation/rmuc2027_flat_navigation.py)、[航点](mission/rmuc2027_waypoints.py) |
| 控制和 PX4 转换 | [FlightCore 与 px4Target](control/rmuc2027_flight_core.py) |
| 回归 | [test/](test/) |

脚本以本目录为 Python 导入根。外部调用示例为 `from onboard.rmuc2027_onboard import offlineNavigation`。机载离线入口只返回候选指令。部署与验收见[状态表](../../../docs/STATUS.md#实现默认入口部署与验收)。

[scripts](scripts/) 放运行和构建入口，[evaluation](evaluation/) 放评估、回放和评分，[native](native/) 放 C++ 源码，[assets](assets/) 放停机板和雷达配置。使用 WSL 原生 Git 检出，保留符号链接。仿真复用 [tools](../tools/) 的通用脚本。旧的 `tools/rmuc2027_station` 链接兼容 Windows 快捷方式，`tools/rmuc2027_return.py` 为旧的净空审计提供 Terrain。

从仓库根目录检查入口，以下命令不启动飞行。

```bash
F=companion/ros2_ws/flight
export PYTHONPATH="$PWD/$F:$PWD/companion/ros2_ws/.venv/lib/python3.12/site-packages"
python3 -Bs -m scripts.rmuc2027_braking --help
python3 -Bs -c 'from onboard.rmuc2027_onboard import offlineNavigation'
```

旧版 `Boom_Birds-local` 批次升级时，先运行 `python3 "$F/scripts/relocate_checksums.py"` 检查旧路径。加 `--apply` 备份并更新清单。两份历史 Python 依赖指向同哈希的 fast_source 快照，ray.so 的源码指向 native。校验值不匹配时停止。新检出仍需本机的场地、VIO、PX4 和 Gazebo 构建产物。

完整回归需本地 ROS 2 Jazzy、OpenVINS 构建和一架 175 g 航次的配置。用实际航次的绝对路径替换 `$run`。

```bash
BB_SEED_CONFIG="$run/WP/config/estimator_config.yaml" bash companion/ros2_ws/flight/scripts/test.sh
```

脚本同时运行 flight/test 和 tools/test，缺少 VIO 输入时直接报错。可用 BB_LIVE_VIO_EXE、BB_SEED_EXE 和 BB_LIVE_VIO_CONFIG 指定其他构建或配置。
