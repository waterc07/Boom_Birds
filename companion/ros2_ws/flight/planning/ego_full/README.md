# 27UC 本机 EGO 规划进程

[飞行台](../../rmuc2027_station/README.md)调用 [Planner](./__init__.py)，通过本机 socketpair 传输航段和占据点。[桥接程序](./bridge.cpp)直接链接当前 fork 的 [EGOPlannerManager](../../../src/ego-planner-swarm/src/planner/plan_manage/src/planner_manager.cpp)。进程用 Jazzy 的 rclcpp 初始化管理器，关闭 DDS 发现，不运行 ROS executor。控制器负责任务状态、异步调度、轨迹切换、避碰兜底和 PX4 接口。这里不启动 ego_replan_fsm 和 traj_server。

## 构建与核验

WSL 主工程根目录执行。需要 clang++ 以及已构建的 `bb_build/runtime`，包括 Jazzy 的 EGO 安装树、CMake 编译参数和 `planner_manager.cpp.o`。子模块修改后先重建该运行时。下面使用独立目录，`build.sh` 遇到已有的 `ego_bridge` 会退出。

```bash
here="$PWD/companion/ros2_ws/flight/planning/ego_full"
out=$(mktemp -d "$HOME/workspace/Boom_Birds-local/bb_build/ego-test-XXXXXXXX")
bash "$here/build.sh" "$out"
sha256sum --quiet -c "$out/runtime.sha256"
BB_EGO_BUILD="$out" python3 -Bs -m pytest -q -p no:cacheprovider "$here/test_bridge.py"
sha256sum "$out/ego_bridge" "$here/bridge.cpp" "$here/__init__.py" "$here/build.sh" > "$out/ready"
```

`BB_EGO_BUILD` 仅用于测试。业务代码显式传 `Planner(build=out, log=logFile)`，两者为文件系统路径。启动前用 `sha256sum --quiet -c "$out/ready"` 核对本批版本，部署和验收记录见 [STATUS](../../../../../docs/STATUS.md)。

## 调用约定

- `warmup()` 等待子进程就绪，最长等待握手 6 s。飞行前调用一次。支持 `with Planner(...) as planner:`，退出调用 `close()`。
- `plan(start, velocity, goal, obstacles, vmax, amax)` 同步串行计算，放在线程池或专用工作线程。位置和速度为 ENU 三维向量，单位 m、m/s。每次以传入位置、速度、零初加速度和零末速度重新初始化。返回的初速度允许在时间重分配后偏离 0.20 m/s，末位置误差限 0.08 m。
- `obstacles` 为 N×3 米制点，最多 65536 点。每次调用替换整幅占据图，调用方合并当前高度的已知障碍、传感器观测和运动预测。清除地面和无效采样后再传入。栅格间距 0.06 m，X、Y、Z 范围分别为 [−15,15)、[−9,9)、[1.56,3.00)。每个点沿 XY 膨胀到半径 `radius`（默认 0.21 m），整列占据。用于水平绕行，不能从障碍上方或下方通过。未输入的区域按空闲处理。
- `reboundReplan` 使用原 A*、B 样条优化、时间调整和全轨迹碰撞检查，先试 0.24 m 控制点间距。失败时更换间距，最多 8 次共用 55 ms 规划预算。管理器速度和加速度限幅取 `vmax` 和 `amax`，优化器软约束为 2.56 m/s 和 3.6 m/s²。
- 成功返回 `t`、`p`、`v`、`a`、`id`、`solve_s`、`wall_s`。时间序列从零开始，每 0.04 s 采样，最后一项为终点时刻。控制器需依据发起请求时的状态和当前环境复核时效与安全间距。
- 无解、占据起终点、过近和通信异常时返回 `None`，查看 `planner.reason` 和追加写入的日志。通信超时默认 0.15 s，丢弃该连接，下一请求再启动。输入格式错误会抛 `ValueError`，子进程初始化失败会抛异常。
