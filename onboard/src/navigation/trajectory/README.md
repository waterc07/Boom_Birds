# 导航 A1：任务规划 / 航点路线 / 轨迹重定时 / 制导

本目录是旧 `companion/ros2_ws/flight/` 中任务规划与轨迹逻辑的可移植 C++20 实现。
所有位置为场地 ENU 米（x 东、y 北、z 上）；时间秒；速度 m/s；加速度 m/s²；yaw 弧度（ENU 航向，从东向北为正）。
纯 Eigen，无 scipy/cv2/yaml-cpp 依赖；由 `bb_navigation` 自动 glob 编译。

## 文件与入口

| 文件 | 内容 |
| --- | --- |
| `PathTiming.hpp/.cpp` | 轨迹采样、限速、转向/降落/中段重定时、沿轨时钟、侧向补点、阴影补点、方向突变；纯函数、无全局状态 |
| `RoutePlan.hpp/.cpp` | 旧 `mission.json` / `boom-birds.route.v1` 严格 JSON 解析与校验、`RoutePlan` DTO、返航段、`MissionDefinition` 互转 |
| `Guidance.hpp/.cpp` | `makePathMissionReference`（路径采样 → `MissionReference`）与 `TrajectoryReferencePlayer`（航点/返航每 tick 参考 + 阶段推进） |
| `onboard/src/tests/unit/NavTrajectoryTest.cpp` | 26 个 GTest：旧 Python 金样数值、边界/非法输入、路线/返航、player 生命周期 |

### PathTiming API（`namespace boomBirds::navigation`）

- `samplePath(path, t, field)` → 水平 `Vec2`；`samplePathVector(path, t, field)` → 完整 `Vec3`。
  线性插值；时间早于起点/晚于终点夹到端点；`PathSamples` 必须非空、四组等长、全部有限、时间严格递增。
- `cruiseLimit(maxRangeM=2.30)`、`modeLimit(tmfZonesPerSide=32)`、`obstacleSpeed(tmfZonesPerSide, customBoxes)`。
  `a=3.6 m/s², delay=0.25 s, reserve=0.75 m`；16 区预算 3 m、32 区 2.3 m；自定义箱体再压到 2.295 m/s。
- `retimeTurn(path)`：只延长时间，`p` 不变；`v*=scale`、`a*=scale²`，使 `|.94a+1.2v|_xy <= 3.50`；已满足原样返回，不可行返回 `nullopt`。
- `retimeDock(path)`：末速 >0.18 m/s 时在末段至多 1.1 s 内用三次平滑速率把末速降到 ≤0.18 m/s，再做 `retimeTurn`；末速已 ≤0.18 时等价于 `retimeTurn`。
- `cruiseMiddle(path, vmaxMps)`：时长 ≥5 s 时依次尝试 factor 0.90/0.60/0.30 的正弦速率曲线；满足 `|v|_xy<=vmax`、`|a|_xy<=3.50`、`|.94a+1.2v|_xy<=3.50` 且起止 v/a 不变、p 不变才接受；否则原样返回。
- `legClock(path, ageS, dtS, positionEnuM)`：刹车后落后时最多回退 `0.9*dt` 的沿轨时间；`dt<=0` 或空路径返回 `age`（旧语义）。
- `lateralClearance(cloud, start, goal)`：手动航段中部（along∈(0.60, length-0.65)、|side|<0.60 m）按 6 个偏移补点；长度 <1.4 m 或云为空原样返回。
- `shadowVolume(cloud, origin, unit, lengthM, options)`：沿航段补盲区（旧 `shadowVolume`）。`previousPath` 给出旧样条水平位置，`sweep` 给出灯靶扫掠点；保持原云顺序，再网格点，再换轨外扩点。
- `abruptTurn(path, previous, ageS, elapsedS)`：0.28/0.55 s 前瞻速度方向，`||v||*||old||>0.08` 且 `old·v<.76*scale` 判为突变。

错误契约：非法/非有限/非单调时间/空路径/尺寸不一致/非单位 `unit`/非正 `length` 抛 `TrajectoryError`（`: std::invalid_argument`），不静默修正；`retimeTurn` 的物理不可行仍返回 `nullopt`。

### RoutePlan API

- `WaypointPlan`：旧 27UC `mission.json` 的可移植子集：`name`、`points[{x,y,h,speed,hold,yaw?}]`、`fault`、`gap`、可选 `team/tmf_size/radar_board/obstacle`。
  `x/y` 为 27UC 场地**绝对 ENU 水平坐标**（旧 `normalizedWaypoint` 以 `HOME[:2]` 为首点间距基准，`checkedRoute` 直接以 `wp.x/wp.y` 作绝对目标），`h` 相对起飞静置点高度（z=`HOME[2]+h`）；yaw 为度（旧值归一化到 [-180,180)）。
- `parseWaypointPlanJson` / `loadWaypointPlanFile`；`parseRoutePackageJson` / `loadRoutePackageFile`。
  `RouteTask` 支持 `schema=boom-birds.route.v1`、`terrain=27uc`、guidance=waypoints/moving/crossing/manual；`radar_board` 强制 true（旧 `readRoute` 语义）。
- 校验（旧 `_normalize` 纯可移植部分）：name 1..32 个可见 Unicode 码点且 ≤32；1..12 航点；x∈[-13.9,13.9]、y∈[-7.4,7.4]；首点 h∈[0.20,0.85]，后续 h∈[MIN_HEIGHT,0.85]；speed∈[0.5,3.375]；hold∈[0,5]；yaw∈[-360,360]；水平间距≥0.25 m；fault 0..N；故障段距离≥2.5 m 且速度≥0.85 m/s；gap∈[0.25,6]；`obstacle` 与 fault=1 互斥；未知/重复键、缺键、类型错误显式报错。
- `routePlanFromMissionDefinition(MissionDefinition)`：统一 transitSpeed、保留 yaw/hold、直接回 home。
- `routePlanFromWaypointPlan(WaypointPlan, options)`：位置为 (x, y, home.z+h)（旧 plan 已是绝对水平坐标，不叠加 home.x/y）；`takeoffSpeed=首点速度`；逆序返航 + 进近点（`home + approachDistance*[cos(homeYaw),sin(homeYaw)]`，高度=首航点高度）；`returnSpeed` 上限 1.52、进近 0.46。旧 plan 不含的 `landingSpeedMps/positionTolerance/speedTolerance/yawTolerance/returnSpeed/approachDistance` 由 `WaypointPlanRouteOptions` 显式给出。
- `buildReturnLegs(plan)`：DirectToHome 返回空；ReverseWaypoints 依次为 `wp[n-2]..wp[0]`（目标 j 速度=min(returnSpeed, wp[j+1].speed)），再进近点（若设置）。
- `toMissionDefinition(plan, reason)`：仅当可无损表达（所有航点有 yaw、速度一致、直接回 home、无进近点）时返回值；否则返回 `nullopt` 并在 `reason` 说明（不静默丢 per-leg speed / 逆序返航）。
- `validateRoutePlan`：有限性、1..12 航点、正速度/容差、非负 hold、approach 有限；构造 player 时自动校验。

### TrajectoryReferencePlayer

```cpp
TrajectoryReferencePlayer player(routePlan);   // 构造时校验 RoutePlan，非法抛 RouteError
player.begin(now);                             // Active/Takeoff，建立时钟基线，referenceSequence=0
MissionReference ref = player.update(now, navigation, telemetry, sessionActive, guardBlocked);
player.requestLand();                          // 外部 Land：Active 且非降落 -> 立即 Landing(home)
player.fail("reason");                         // 终态 Failed；终态不覆盖
player.reset();                                // 回 Idle，清零参考序号/基线；不重建路线
```

- 阶段：`Idle -> Takeoff -> Transit/Hold -> [Return ->] Landing -> WaitDisarm -> Completed`；失败 `Failed`。
  `Return` 是旧式逆序返航；映射到 `MissionPhase` 时建议 `Return->Transit`（`returning()` 为 true）或 lead 扩展显示阶段。
- 到达：3D 位置范数 ≤ `positionToleranceM` 且速度范数 ≤ `speedToleranceMps`；航点定义了 yaw 时额外要求 `|wrap(yaw-nav.yaw)| <= yawToleranceRad`（默认 6°，旧 `ARRIVAL_YAW`）。Return/进近/landing 不做 yaw 到达检查。
- 航向参考：航点有 yaw 用定义值；无 yaw 用指向目标的方向（保持旧“航向随航迹”）；Return 航点用指向目标方向；进近点与 Landing/WaitDisarm 用 `homeYawEnuRad`。
- `maxCommandSpeedMps`：Takeoff=plan.takeoff；Transit/Hold=当前航点 speed；Return=返航段速度；Landing/WaitDisarm=plan.landing。
- `docking`：仅 `Landing/WaitDisarm` 且目标为 home 时为 true；Return/进近为 false。
- Hold 需连续满足 `holdTimeS`；`guardBlocked`（非降落阶段）与 `sessionActive=false` 清空 Hold 起点。`guardBlocked` 仅 Takeoff/Transit/Hold/Return 生效：参考位置=当前 nav 位置（非有限回退阶段目标），yaw/限速保持阶段；Landing/WaitDisarm 忽略 guard。
- `sessionActive=false`：Active 仍输出当前阶段有效参考，但所有阶段推进、Hold 计时、Landing/WaitDisarm 转换与 `unexpected_disarm` 监视冻结。
- 失败语义：Active 期间 `now` 回退 -> `Failed("clock_non_monotonic")`；Landing/WaitDisarm 且 sessionActive 时 `armed=false` 且未确认 `landedKnown&&landed` -> `Failed("unexpected_disarm")`；WaitDisarm 接地上锁 -> `Completed`；`fail()`/`requestLand()` 不改写终态。终态/Idle 的 update 返回 `header.valid=false`。
- 参考 header：`sampleTime=receiveTime=publishTime=now`、`sequence=++referenceSequence_`、`valid=true`；速度/加速度为零、`yawRate=0`、`yawRequired=true`；非 Active 时无效且字段有限。
- 所有权/线程：player 拷贝 `RoutePlan` 与返航段，不持有外部引用、不加锁、不创建线程；只能在单一控制线程串行调用。`PathTiming`/`RoutePlan` 纯函数线程安全（无全局可变状态）。

`makePathMissionReference(path, ageS, now, sequence, options)`：用于 EGO/重定时样条每 tick 生成 `MissionReference`；位置/速度/加速度取 `samplePathVector`，yaw 为显式值或速度切线（静止且无显式 yaw 时 `yawRequired=false`）；`maxCommandSpeedMps`/`docking` 原样写入；非法路径/非有限 age/负限速抛 `TrajectoryError`。

## 旧 Python 金样对照（已写入 GTest）

金样由实际旧 `navigation/rmuc2027_path_timing.py` 运行得到（仅用 numpy；scipy.cKDTree 用等价的暴力最近点替代；`modeLimit` 为旧 `avoid.py` 同式）。

| 项目 | 旧 Python / 新 C++（一致） |
| --- | --- |
| `modeLimit(32)` / `modeLimit(16)` | 2.5597687784012386 / 3.224318125460256 |
| `samplePath` t=1.25 `p` / `v` | [1.0, 0.25] / [0.75, 0.25]（越界夹端点） |
| `retimeTurn` t / v[0].x / a[1] | [0, 0.624390243902439, 1.248780487804878] / 0.6005859375 / [1.282501220703125, 1.6672515869140625] |
| `retimeDock` t_end / v_end.x / a[25].x | 3.701333988106467 / 0.18000000000000002 / -0.45070183866093233 |
| `cruiseMiddle(1.1)` t_end / v[1].x / max vx | 4.74341649025257 / 0.6001578905822055 / 0.96 |
| `legClock` (age=1, pos=.3) dt=.04 / .1 | 0.964 / 0.91 |
| `lateralClearance` extra x | [0.79, 0.86, 0.93, 1.07, 1.14, 1.21] |
| `shadowVolume` no-sweep size/x/y | 446 / x∈[1,2.75] / y∈[-0.485,0.635] |
| `shadowVolume` previous-only y | [-0.635, 0.48500000000000004] |
| `shadowVolume` previous+sweep size / local y | 481 / [-0.635, 0.625] |
| `shadowVolume` sweep-only size / world y | 576 / [-0.53, 0.94] |
| `abruptTurn` [.8,.1]/[.02,.01]/[.1,.8]/[-1,0] | false/false/true/true |

## 与旧实现的语义差异（明确列出）

1. **绝对时间起点**：`retimeTurn` 用 `t0+(t-t0)/scale`，`retimeDock`/`cruiseMiddle` 用 `t0+cumsum(step)`，保留输入起始时刻；旧实现假设 `t0=0`（`t/lo`、`[0,cumsum]`）。t0=0 时与金样逐值一致。
2. **非法输入更严格**：旧 `samplePath` 对 NaN/重复时间会传播 NaN；旧 `retimeDock`/`retimeTurn` 对非单调/过短返回 `None`；旧 `cruiseMiddle` 对非单调返回原路径。新实现统一校验并抛 `TrajectoryError`；`retimeTurn` 的物理不可行仍为 `nullopt`；`cruiseMiddle` 时长不足/限速过紧仍原样返回（旧语义）。
3. **cruiseMiddle 时长口径**：用 `t.back()-t.front()` 判定 ≥5 s（t0=0 时等价旧 `t[-1]>=5`）。
4. **shadowVolume**：用纯 Eigen 暴力最近点替代 scipy `cKDTree`（阈值 0.275 m、网格公式与输出顺序一致，金样已核对 4 种分支）；大点云下为 O(查询点×扫掠点)，旧实现为 KDTree。
5. **player 到达/航向**：旧 WaypointMission 用水平 0.10 m + 垂直 0.06 m + 速度 0.16 m/s + 航向 6° + yawRate 0.35；新 player 用 3D `positionToleranceM`（默认 0.10 m）、`speedToleranceMps`（默认 0.15 m/s）、航向 6°（有 yaw 时），无 yawRate（`NavigationState` 无该字段）。
6. **player 航向参考**：有定义 yaw 时 Takeoff/Transit 全程先给定义 yaw（MissionManager 风格）；旧任务在移动段先随 course、近点再转 yaw。无 yaw 时新 player 随指向目标的方向（旧风格）。
7. **返航**：新 `buildReturnLegs` 只做几何/速度规划（逆序航点不 Hold、进近点高度=首航点高度、进近限速 0.46、最后 Landing 到 home 地面且 docking=true）；旧 ReturnPath 的 CAD 净空 `planApproach`、低空 `dockHeight`/`surveyThrough`、`scanReturn`、`clearReturn`、动态 `dockSpeed`、`dockTurn` 未迁移。
8. **RoutePlan 校验更严格**：旧 `loadPlan` 对普通 plan 仅校验点字段，name/间距/fault/gap 等由 `validate_plan` 另行校验；新解析器直接做 27UC 结构/包络校验并拒绝未知键。旧要求绝对路径且 ≤64 KiB；新允许任意路径、≤1 MiB。旧 `loadPlan` 对普通 plan 的未知根键不报错，新实现报错。
9. **旧任务 YAML**：旧 `tag_*` 任务 YAML 不属于航点路线；新栈任务 YAML 由 E1 的 `mission/MissionLoader` 读取为 `MissionDefinition`，再用 `routePlanFromMissionDefinition` 接入 player。旧 waypoint/route 文件是 JSON，由本模块读取。
10. **RoutePackage**：只支持 `terrain=27uc`；`flat` 观测路线、`observe/observe_side/attack/editable`、`moving/crossing/manual` 布障配置显式拒绝；guidance 枚举保留；`radar_board` 强制 true；旧 `readRoute` 对 points/name 不校验，新实现按 27UC 规则校验。

## 未迁移 / 明确边界（A1 范围之外或依赖 CAD/EGO/感知）

- `plan.py`：`check_lines/_checkRoute`（CAD 逐段净空）、`_dock_clear`、`_approaches`、`_offsets`、`_detour`、`resolve_plan`（自动绕行插点）、`range_samples`/`terrain_warnings`、`sim_boxes`、`movers.checkSweep`（移动箱扫掠）、observe/attack 固定观测路线。
- `return_path.py`：CAD 净空 `planApproach`、`scanReturn`、`startReturn` 运行时状态（依赖 terrain/CAD 与导航状态）；仅迁出离线可移植的逆序航点 + 进近点几何/速度。
- `flat_plan.py`：整个空地观测任务（板架可见性 `preview`、`generate`、雷达/目标遮挡、板面相交）；`terrain=flat` 显式拒绝。
- `waypoints.py` / `guidance.py` / `leg.py`：完整 Mission 状态机与控制器（EGO 在线轨迹、VIO 丢失/重锁 `beginLoss/relock/retryScan`、冲击 `beginShock`、扫描选对、survey gap/vio restart、attack/armor、moving/crossing 布障、`dockTurn/clearReturn`、`slewYaw` 角速率限制、`AttitudeMission`/`FlightCore` 控制）。本模块只迁出航点/返航阶段推进与参考生成；`TrajectoryReferencePlayer` 不替代 EGO/VIO/感知/飞控。
- `armor.py`：前视装甲板几何/机载粗定位/ArmorTracker（属 B3 感知范围，未迁）。
- `flight_samples.py`：合成 IMU/相机真值回放数据生成器（仿真工具，未迁）。
- `survey_gap.py`：VIO 断流/重锁实验状态机（依赖导航/回波/融合，属 A2/A3，未迁）。
- 旧 `rmuc2027_dynamic.py` 的 EGO 适配/在线重规划/回波地图属于 A2/A3；本模块提供其纯函数部分（重定时、阴影、侧向补点、abruptTurn、legClock）。

## 接入建议（lead 集成；本轮未改 runtime / MissionManager / FlightRuntime）

### 1) 轨迹参考（EGO/重定时样条）——最小改动，无需公共接口变更

在 `FlightRuntime::controlStep` 中，现有 `const MissionReference reference = missionManager_->update(...)` 之后、`effectiveReference` 使用之前：

- 规划/EGO 产物为 `PathSamples` 时，先 `retimeTurn`/`retimeDock`/`cruiseMiddle`，以 `obstacleSpeed(plan.tmfSize, customBoxes)` 作为 `PathReferenceOptions.maxCommandSpeedMps`；
- 每 tick 用 `age = (now - begin).seconds()` 调 `makePathMissionReference(path, age, now, ++sequence, {maxSpeed, docking, yaw})` 得到参考；`docking=true` 仅在最终 home 进近/降落段；
- 退出路径跟踪时恢复 `MissionManager` 参考。

说明：路径参考只负责轨迹采样；`guardBlocked`/`sessionActive`/`unexpected_disarm`/`FlightSession` 仍由现有 MissionManager/FlightRuntime 逻辑处理。当前 `bb_flight_runtime` 未链接 `bb_navigation`；lead 需在 `onboard/CMakeLists.txt` 给对应目标补 `bb_navigation`（一行）或由 `bb_app_core` 传递。`PathTiming` 的 `legClock`/`abruptTurn`/`lateralClearance`/`shadowVolume` 分别用于跟踪滞后补偿、重规划接受判断、手动箱体回波与横穿阴影。

### 2) 航点/返航路线 player——需要 lead 在 MissionManager 或 FlightRuntime 接管阶段/参考

当前 `MissionManager` 是 phase/reference 的唯一权威（`FlightRuntime` 的 guard、`FlightSession::trackPhase`、`allowCommand`、missionId 都依赖它）。要使用每航点速度/可选 yaw/逆序返航，建议最小公共接口扩展（由 lead 决定与实施）：

```cpp
// inc/mission/MissionTypes.hpp（示意）
namespace navigation { struct RoutePlan; }
struct MissionCommand {
    Type type{Type::Start};
    MissionDefinition definition;
    std::shared_ptr<const navigation::RoutePlan> route;  // Start 可选；设置时优先于 definition
    std::string reason;
};
```

- `MissionManager` 在 Start 时若 `route` 非空，构造 `TrajectoryReferencePlayer`；后续 `update()` 委托它产生参考/阶段，`Land`→`requestLand()`、`Cancel/fail`→`fail()`；把 `TrajectoryPhase` 映射到现有 `MissionPhase`（`Return` 建议映射为 `Transit`，或用 `MissionPhase::Transit` + 额外 `returning` 标志）。
- `MissionManager` 保留任务来源、`missionId`、规则/替换/终止语义；`FlightRuntime` 无需改 phase/guard/session 判定；只需给 `bb_mission` 增加 `bb_navigation` 链接（CMake 一行）。
- 若不想改 MissionManager：可在 FlightRuntime 增加 route 模式，用 player 的 state/phase 替代 missionManager 的 phase/reference 判定，但会触碰 guard/session/allowCommand 多处，风险更高，不推荐首选。
- 旧任务 JSON 入口：`RoutePlan p = routePlanFromWaypointPlan(loadWaypointPlanFile(path), {homeForTeam(team), homeYaw, ...})`；新任务 YAML：`routePlanFromMissionDefinition(loadMissionDefinition(path))`。

### 3) 网页/台站复用

`RoutePlan.hpp` 可直接被 `bb_station_core` 包含（web-core 已确认 `bb_station_core` 链接 `bb_navigation`）：`parseWaypointPlanJson`/`parseRoutePackageJson`/`load*File`/`validateRoutePlan` 与旧 `_normalize` 纯结构部分对应；CAD 净空仍由台站/后续模块按 `clearance_checked:false`/BLOCKED 显式标注。

## 测试

```bash
flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build --target unit_NavTrajectoryTest -j2
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build/tests/unit_NavTrajectoryTest --gtest_color=no
# 或 ctest -R "^unit_NavTrajectoryTest$" --output-on-failure
```

结果：26/26 通过（2026-12-29，共享 Debug 构建；`ctest` 注册通过）。覆盖：旧金样（采样/限速/转向/降落/中段/legClock/侧向/阴影/abruptTurn）、非法输入拒绝、旧 plan/route 解析与拒绝、RoutePlan/MissionDefinition 互转与返航、路径参考、player 生命周期/取消落点/guard/session/landAtEnd=false/意外上锁/逆序返航/时钟回退/NaN 防护。
