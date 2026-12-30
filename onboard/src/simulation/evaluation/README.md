# onboard/src/simulation/evaluation — 旧评估/比赛评分纯逻辑迁移

更新：2026-12-29（批次 `refactor-20261229-01`）。命名空间 `boomBirds::evaluation`。
本目录只链接到 `bb_sim_core`。`SimulationEvaluator` 调用 `compareTrack` 和 `computeTrackStats`，
在 `simulation-summary.json` 的 `navigationTrack` 中报告定位误差。其余评分函数仍为离线接口。`bb_core` 不链接真值或评分模块。

基线：旧 `companion/ros2_ws/flight/evaluation/`（约 2,958 LOC），旧测试只读对照：
`test_rmuc2027_{plan,observation,moving_score,return,active_eval,global,overlays,attack,track}.py` 等。
旧金样由旧 venv 只读运行旧函数生成后固化进测试（脚本在 `/tmp`，不落生产，新栈不依赖 Python/scipy/OpenCV 做评分）。

## flat 历史轨迹

`bb_track_score /绝对路径/frames.jsonl` 读取旧 flat 评价记录，每行需要递增的 `t`、真值 `x/y/z` 和三维 `estimate`。输出 `xy95M`、`z95M`、`rmse3dM`、`finalXyM` 和帧数。没有估计航向，`yaw95Deg` 为 null，不计算姿态通过率。输入缺失、不完整或不单调返回 2。此类文件和 `bb_replay_convert` 要求的传感器录包同名，禁止将真值回填给导航。

## 1. 旧文件 → C++ 组件与迁移状态

| 旧模块 / 函数 | C++ 文件 | 公开 API（下划线转 lowerCamelCase） | 状态与边界 |
| --- | --- | --- | --- |
| `rmuc2027_verdict.classify` | `MissionVerdict.hpp/.cpp` | `classifyMission` | **已迁**：提前回库/迟到 RTL/无故障/故障注入/障碍/移动布障/三箱穿越 strict_30/manual null；输入为已归一化计划摘要。 |
| `rmuc2027_verdict.recorded_screens` | `ScreenReview.hpp/.cpp` | `buildScreenEvidence` | **部分**：帧唯一校验、`round(t,6)` 周期表、returned→cutoff 已迁；读取 `loop.csv`/`plates.jsonl` 归适配器（未迁）。 |
| `rmuc2027_verdict.screen_result` | `ScreenReview.hpp/.cpp` | `evaluateScreenSample` | **部分**：帧/曝光戳、单调时钟顺序、cutoff、150 ms、框范围/类别/阵营/分数、延迟与最佳分已迁；图像文件读取、符号链接/常规文件校验与 SHA-256 计算由适配器完成并传入摘要（未迁）。 |
| `rmuc2027_verdict.assess_observation` | `ObservationReview.hpp/.cpp` | `evaluateObservation`、`isNormalizedObservationPlan` | **部分**：固定观测模板校验（红/蓝镜像、base/outpost）、停留窗口每 5 帧去重、3/5 票 + 0.30 s 跨度、返航/上锁/墙钟/clock_ok 门已迁；图像分类、实时屏幕读取归适配器（未迁）；`editable=true` 观测计划**未迁**（返回 `invalid_plan`）。 |
| `rmuc2027_verdict.assess_attack` | `AttackReview.hpp/.cpp` | `evaluateAttackTruth` | **部分**：真值板心几何（基地/前哨旋转，标签与旧逐字节一致）、0.15 m 命中、前序真值撞击速度、3 m/s 门、`attack.json` 原值/展示精度、COMPLETE+landed_disarmed 会话门已迁；`field.json`/`session.jsonl`/`track.csv` 读取与真实图像检测未迁。 |
| `rmuc2027_verdict.survey_gate` | `SurveyGate.hpp/.cpp` | `evaluateSurveyGate` | **部分**：停留 5 s（仿真+墙钟）、hold5、survey_gap 整段时序/epoch/streak/延迟门、range/box50 与 success 耦合已迁；`auditRange`（CAD/遮挡/图像/曝光框，依赖旧场景网格与 ray.so）**BLOCKED**，其结果由调用方传入，不能伪造。 |
| `rmuc2027_visits.audit_points` | `VisitAudit.hpp/.cpp` | `auditPoints` | **已迁**：真实/估计保持窗口（估计 0.10 m/0.06 m、vxy 0.16、vz 0.12；真值 0.20 m/0.12 m）、连续遥测、每点顺序到达、显式 yaw 跨 ±180°、wall 保持时长。 |
| `rmuc2027_visits.return_window` | `VisitAudit.hpp/.cpp` | `returnWindow`、`PhaseTimes` | **已迁**：`wp_dock` 下 out/vio_map→wp_reached；否则 wp_return→align；保留键存在性（`hasVioOff`/`hasWpDock`）。 |
| `rmuc2027_visits.window_stats` | `VisitAudit.hpp/.cpp` | `windowStats` | **已迁**：返航时间加权可用率、bad/max_bad、xy P95、VIO Hz、故障桥接 flow/range 统计、恢复位置/航向/耦合更新、`back_entry` 不可冒充重锁。 |
| `rmuc2027_visits.course_and_clearance` | `VisitAudit.hpp/.cpp` | `courseAndClearance` | **已迁**：速度/航向差、20 Hz 插值转向率 ≥30°/s、绕障/制动事件计数、首段盒体采样线段净空（AABB 距离 − 半段位移 − 0.11 m 包络）。**盒体几何由调用方提供**（旧 `sim_boxes`/计划反演未迁）。 |
| `rmuc2027_track_score.compare/stat` | `TrackScore.hpp/.cpp` | `compareTrack`、`computeTrackStats` | **已迁**：时间<1e-6 s、valid/有限性自洽、XY/Z/yaw 误差、0.5 m/5° good、覆盖率、pass_rate、linear P95、RMSE、最长连续无效帧/15、终点误差。 |
| `rmuc2027_recovery_score.score` | `RecoveryScore.hpp/.cpp` | `evaluateRecoveryScore` | **部分**：全部纯聚合（离地误差分位、故障/刹车/停滞/悬停/返航/恢复、搜索/三图、landing、`px4_ok`/`relocked`/`success`/`full_vio`）已迁；JSON/CSV/ULog/CAD 解码与文件缺失语义归适配器（未迁；缺文件/损坏/ULog 依赖 **BLOCKED**）。 |
| `rmuc2027_return.wrap/homeScore/follow/frozenFrame/ReturnGate` | `ReturnGate.hpp/.cpp` | `wrapHeadingDeg`、`homeScore`、`followReturnRoute`、`frozenFrame`、`ReturnGate` | **已迁**：换代/断流废止授权、3 帧/0.12 s 确认、0.20 s 时龄、8 s 停顿过期、跳变门限、锚点与原点约束、路径/轨迹；HOME 改显式输入。 |
| `rmuc2027_return.Terrain/replay/evaluate` | — | — | **BLOCKED / 未迁**：依赖 34 个碰撞 STL、scipy cKDTree、每 4 cm 圆柱扫掠、旧 `ROUTES`/真值 `poses.csv`；`replay` 的故障窗口/路由生成与 `evaluate` 文件链未迁。 |
| `rmuc2027_moving.crossingTimes` | `MovingCrossing.hpp/.cpp` | `crossingTimes` | **已迁**：P01→W1 线段/窗口过滤、三箱插值过线、最近三元组极差 ≤0.050001 s、不硬配最近时间；过线不在首段/超线段返回空。 |
| `rmuc2027_moving.moving_stats/detectionStats` | — | — | **未迁（BLOCKED）**：依赖旧 `simulation/worlds/rmuc2027_movers` 参数/预设校验、`pose.csv`/`movers.csv`/`ego.jsonl`/`movers.json`/`tmf8829.json` 文件契约、SciPy Rotation 投影与 ToF 关联；纯几何部分可继续拆（margin/span/motion_ok/crossing sync），本轮未落。`classifyMission` 已能消费其产出的字段。 |
| `rmuc2027_active_eval.angleBetween/previousPair/choose/evaluate/summarize` | `LocalizationReview.hpp/.cpp` | `angleBetween`、`previousPairPolicy`、`chooseViews`、`evaluateActiveView`、`summarizeActive` | **部分**：顺序/计时/转向表、固定门限（0.18 m/0.18 m/0.126 rad）、策略只依赖已消费帧、拒绝帧 pose 置空、配对/X 侧/out 方向/镜像/拒识统计已迁；旧 `vote/score` 文件回放与 `active_scan.selectPair` 策略未迁（可由新 `ActiveScan` 或外部策略注入 `chooseViews`）。 |
| `rmuc2027_global_eval.classify/summarize` | `LocalizationReview.hpp/.cpp` | `classifyGlobalPose`、`summarizeGlobal`、`mirrorPose`、`poseDistance` | **部分**：correct/mirror/other/none、0.20 m/5° 门、镜像、错误/拒识不隐藏统计、accepted 与 correct 分列、strict10cm/wrongSide 已迁；`infer/score` 依赖图像/EdgeMap/检索索引/ray assets **BLOCKED**（未迁）。 |
| `rmuc2027_overlays.FrontTracks.update` | `OverlayTrackHistory.hpp/.cpp` | `OverlayTrackHistory::update/paths/record` | **部分**：epoch/0.25 s 断流清空、seed/imu_only 不生成路径、stale 丢弃、5 元组 prev 点续线、最近 6+1 点；`save/writeOverlay/save_tags/save_vectors/recordFrame` 的 OpenCV 叠图与 JSON 落盘未迁（纯状态可继续接）。 |
| `score_plan.main` 等编排 | — | — | **BLOCKED / 未迁**：依赖 `grade`/`deck_audit`/`gradeDeck`、旧 plan/真值轨迹/inputs/PX4-Gazebo 事件文件、CAD 地形与旧评分输出格式；其纯规则叶子已拆到本目录，待新仿真/回放产出统一 DTO 后再接编排。 |

未列出的旧评估文件（`inspection_audit`、`panel_view`、`live_review`、`rmuc2027_replay_mono`、`rmuc2027_sih_audit`、
`rmuc2027_global_scenes`、`deck_audit`、`scene_review`、`live_review` 等）仍属图像/CAD/旧回放/旧场景侧，未在本轮范围。

## 2. 输入/输出、单位与失败语义

- **单位统一**：时间 s（除屏幕时钟 ns）、位置/净空 m、速度 m/s、角度：航点/回库 DTO 用度，航迹/观测/诊断内部 rad 字段显式带 `Rad`/`Deg` 后缀；比例 %；屏幕坐标像素 640×480。
- **真值隔离**：所有 `*TrackSample` 的 `truth*`、`AttackTrackSample`、`RecoveryAudit`、`HomePose` 仅评价/回放侧使用；不得进入 `FlightRuntime`/`MissionManager`/正式控制。
- **无文件 I/O**：本目录不读文件、不联网、不做 SHA-256、不加载图像/mesh。文件解析、图像分类、CAD/ULog/审计摘要由适配器提供。
- **失败语义**：
  - 航点到点复核 `auditPoints` 不抛异常，非法输入/顺序错误返回 `ok=false` 并保留已核实前缀（输入越界/序号非规范整数即失败，旧 `int()` 宽松转换如 `"01"` 不再接受）。
  - `windowStats`、`courseAndClearance`、`computeTrackStats`、`evaluateRecoveryScore`、`crossingTimes`、`followReturnRoute` 等对空输入/时间回退/非有限值/缺参数抛 `std::invalid_argument`（旧多为 ValueError/ZeroDivisionError/NaN 传播，见 §3）。
  - `compareTrack` 长度不一致抛 `std::runtime_error("incomplete track")`；时间/valid 自洽失败抛 `std::invalid_argument`。
  - `evaluateScreenSample` 任一门不满足返回 `std::nullopt`（旧 `None`）；缺周期键旧为 KeyError，本实现按证据不可用返回 `nullopt`。
  - `buildScreenEvidence` 重复帧或无 returned 周期抛 `std::invalid_argument`。
  - `ReturnGate::update` 状态字与旧完全一致，不抛异常；超时/失效清空授权并返回原因。
  - `chooseViews` 非法帧索引抛 `std::out_of_range`（旧 IndexError），策略返回非法配对抛 `std::invalid_argument("pair must use accepted frames including latest")`。
- **有界容器**：输入`std::vector` 由调用方/文件行数约束；`OverlayTrackHistory` 路径固定上限 7 点；`chooseViews` 仅消费传入顺序；无无界缓存/递归（除 `angleBetween` 单层反向调用）。

## 3. 与旧实现差异（显式，不当“等价迁移”）

1. **计划归一化不在本目录**：旧 `classify`/`audit_points` 直接吃 `plan` dict；C++ 使用 `MissionPlanSummary` / `WaypointSpec` 等已归一化 DTO。计划字段/默认值/地形校验仍归新任务/计划侧；观测固定模板校验已在 `isNormalizedObservationPlan` 内按旧常量复核，但 `editable=true` 观测计划未迁。
2. **文件名/语义**：`screen_result` 的 `recorded_screens` 切分为「数据构建（`buildScreenEvidence`）」+「图像摘要外部验证」；C++ 不计算 SHA-256，适配器必须先确认路径为常规非符号链接文件再算摘要，不能直接拿不可信摘要冒充已验证。实时屏幕 → 观测的适配边界有组合测试。
3. **攻击**：板心/标签移植自旧 `mission.rmuc2027_armor.plates`，只保留评分所需 center/label；`motion` 与 `fieldAvailable` 由适配器给出；`session` 终态由适配器按旧规则读到首个 `FAULT_LATCHED`/`COMPLETE` 传入。展示精度用 nearbyint（round-half-even，接近 Python round）；`attack.json` 原始值在 `speedRawMps/minRawM`。
4. **观测**：`evaluateObservation` 只做曝光筛选/投票/门控；图像分类、缩略图检查、实时屏幕 `screen_result` 与文件读取由适配器喂入 `ObservationClassification`；适配器读 rgb/屏幕失败时置 `evidenceReadable=false` 复现 `camera_log`。固定模板的 red 镜像值来自旧 `_normalize`（base stop yaw −10°、outpost 53°）。
5. **survey gate**：`auditRange` 完全未迁，`rangeOk`/`box50Ok`/`box50Frames` 必须由真实遮挡/图像适配器提供；缺失 case/事件保持未通过（不抛异常，旧捕获异常语义）。
6. **window/course 更严格**：旧只检查控制时间，其他列为 NaN 时统计会传播；C++ 在 `windowStats`/`courseAndClearance` 额外拒绝非有限值（并注明）。`courseAndClearance` 的障碍盒由调用方传入；空/不足 2 点障碍净空抛错。
7. **turn/percentile**：与 numpy 默认 linear 一致；实现位于 `EvaluationMath.hpp`（与既有 Gazebo 评价的 percentile 语义一致）。`summarize*` 的分位/均值按旧 `round(...,6)` 截到 6 位。
8. **回归/移动**：`ReturnGate` 使用显式 `HomePose`，不再读模块级 HOME；epoch 解析只接受 ASCII 十进制，超出 uint64 记 invalid（旧 Python 大整数）；路径/轨迹数值语义保持。`crossingTimes` 要求真值时间严格递增（旧未显式校验）且输入有限。
9. **active/global**：旧 `vote/score/infer` 文件链未迁；`chooseViews` 将策略参数化为 `PairPolicy`，`previousPairPolicy` 与旧门限一致；旧 `active_scan.selectPair` 与旧图像检索未接入。`summarizeGlobal` 的 pair 用字符串（旧可任意 hashable），`correctPerPair` 对每个出现 pair 计正确数（含 0）；`summarizeActive` 保留 byFrame/错误/接受统计与旧百分比口径。
10. **overlays**：仅迁移 `FrontTracks.update` 的纯状态；图像叠图、标签/向量保存、JSON 记录文件、`recordFrame` 未迁；`OverlayTrackState`/`OverlayTrackRecord` 是旧字典的强类型投影，不含 id。
11. **恢复评分**：`RecoveryTrackSample` 明确携带所有旧 track 列；旧 `'vio_ok' in rows[0]` 由 `hasVioOkColumn` 表达；`fixes.json` 只取 `stage=="search" && reason=="ok"` 首条；所有聚合与门限一致（金样全字段核对）；文件解析、丢失文件捕获、ULog/CAD 语义未迁。
12. **容错差异**：旧 `MovingObstacle/crossing` 的 `moving_stats`、`score_plan` 的 `grade` 级错误聚合、`ReturnGate.replay` 的 `case/ROUTES` 逻辑未迁；接入时不要将空/失败证据默认为成功（所有结果字段以 optional/nullopt 和显式 false 表达）。

## 4. 接入建议：新仿真/回放输出如何形成输入

当前新栈 `bb.replay.v1` 只承载遥测/导航/TMF（**不含真值**，真值在录制时丢弃），因此：
- **自研确定性仿真（`bb_simulation`/`bb_sim_app`）**：在仿真循环/结束后由评价侧同时读取 `TruthState` 与送入运行时的 `VehicleTelemetry`/`NavigationState`，逐 tick 生成 `VisitTrackSample`/`WindowTrackSample`/`CourseTrackSample`；从 `FlightSession`/`MissionManager` 事件（起飞、取到点、返航请求、VIO 断流/恢复、降落上锁）形成 `PhaseTimes`/`EvaluationEvent`；真值只留在 `bb_sim_app`，不要写入正式遥测或 `bb_app_core`。
- **回放（`bb_replay`）**：无真值/图像，仅能评价「有记录的可观测统计」；真值依赖项（auditPoints 的真值误差、attack truth、recovery contact/CAD、观测图像投票）需要未来单独的**评价侧 truth sidecar/图像回放**，当前不能从 `bb.replay.v1` 推导，缺失时返回未通过/空值，禁止补零伪造。已有 `ReplayFormat` 的遥测/导航可用于填 `WindowTrackSample` 的估计列与时间。
- **计划侧**：`MissionLoader`/`MissionTaskPack` 提供 route/fault/gap/points/obstacle/moving/crossing/manual；观测任务需按旧固定模板常量生成 `ObservationPlanView`（base/outpost 两套坐标/朝向），攻击需带 `observeKind+attack+team`。若旧 JSON 仍可用，适配器应先在任务侧归一化并拒绝未知字段，再在 `ObservationPlanView.hasUnknownFields=true` 显式拒绝混入。
- **图像/实时屏幕**：需要未来保存 `rgb.csv` 同序曝光、`plates.jsonl`、`loop.csv` 与原图/叠图；适配器解析 JSON/CSV、校验文件为常规非符号链接、计算 SHA-256 后调用 `buildScreenEvidence`/`evaluateScreenSample`，把结果作为 `ObservationClassification` 喂入 `evaluateObservation`。当前无该图像流时不要声称 live 观测通过。
- **评分编排**：等新模拟/回放能提供上述 DTO 后，再按旧 `score_plan` 顺序组合：`auditPoints → windowStats → courseAndClearance → moving crossing/geometry → classifyMission → attack/observation/surveyGate → recovery`；`grade/deck_audit` 的 PX4/Gazebo/ULog/CAD 审计仍由外部证据提供，不要用 `pass=true` 占位。
- **建议的下一步接线顺序**：1) 仿真评价侧 `SimulationTruthEvaluation` 适配器（truth+events→Visit/Window/Recovery DTO）；2) 旧任务 plan→summary；3) 图像/屏幕文件适配器（SHA 用 OpenSSL/项目现有哈希或外部工具）；4) `moving_stats` 纯几何拆分与 `Terrain` 网格 C++ 化；5) 最后接 `score_plan` 编排与结果 JSON/CSV。

## 5. 测试与真实结果

- 旧 pytest 基线（只读旧实现；9 个评估相关旧测试文件）：
  ```bash
  cd /home/waterc/workspace/Boom_Birds/companion/ros2_ws/flight
  PYTHONPATH=$PWD:/home/waterc/workspace/Boom_Birds/companion/ros2_ws/.venv/lib/python3.12/site-packages \
  PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
  /home/waterc/workspace/Boom_Birds/companion/ros2_ws/.venv/bin/python -Bs -m pytest -p no:cacheprovider -q \
  test/test_rmuc2027_plan.py test/test_rmuc2027_observation.py test/test_rmuc2027_moving_score.py \
  test/test_rmuc2027_return.py test/test_rmuc2027_active_eval.py test/test_rmuc2027_global.py \
  test/test_rmuc2027_overlays.py test/test_rmuc2027_attack.py test/test_rmuc2027_track.py
  # 结果：261 passed in 2.45s
  ```
- 新 C++ 模块测试（`onboard/src/tests/unit/EvaluationScoringTest.cpp`，GTest 自动 glob）：**22 tests / 22 passed**。
  ```bash
  BE=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01
  flock /tmp/bb-build.lock cmake --build "$BE/build" --target unit_EvaluationScoringTest -j2
  "$BE/build/tests/unit_EvaluationScoringTest" --gtest_color=no
  # 结果：22 tests from 1 test suite ran; PASSED 22（编译无警告）
  ```
- 金样来源（均旧 venv 实际调用旧函数生成，再固化期望值；脚本在临时目录，不落生产）：
  - `score_plan.audit_points/window_stats/course_and_clearance` → 航点保持/返航覆盖率/恢复/净空/转向金样；
  - `rmuc2027_verdict.classify` → 部分 RTL/迟到 RTL/早回/失败/移动 pass/brake/stall/穿越 strict/manual 金样（移动输入来自旧 `moving_stats` 实跑生成）；
  - `assess_observation`（monkeypatch 旧 `scene_review.classify`）、`assess_attack`（基地快/慢/无撞击/未开始/COMPLETE/前哨旋转）、`survey_gate`（停留/gap/range/box50 矩阵）、`recorded_screens+screen_result`（真实 SHA-256 摘要与失败矩阵）以及 live 屏幕→观测组合；
  - `recovery_score.score` → 合成但真实写入 case/audit/clearance/events/track/fixes 后旧函数实跑，逐字段比对；
  - `track_score.stat/compare`、`rmuc2027_return`（初始化/换代/跳变/坏输入/重捕获/停顿时效/follow/frozenFrame/homeScore/wrap）、`moving.crossingTimes`；
  - `active_eval`（顺序/时钟/门限/seen-only/无效配对/镜像拒识与统计）、`global_eval`（镜像/阈值/拒识/统计不隐藏错误）、`overlays.FrontTracks`（epoch/断流/stale/ghost/prev 续线）。
- 不执行：旧全量 pytest、全量构建矩阵、ctest 全量、硬件/ULog/CAD 实跑（按纠偏范围；不声称）。

## 6. 未完成与阻塞（缺什么 / 已完成 / 可继续）

| 项 | 缺什么 | 已完成 | 可继续 |
| --- | --- | --- | --- |
| 旧 terrain/CAD/mesh 净空 | 34 个碰撞 STL、scipy cKDTree、旧 `ray.so`/场景文件、遮挡与曝光框审计资产 | 纯统计/门控与接口；`auditRange` 结果作为输入显式传入 | 用新栈 C++ 网格/射线实现替换 `Terrain` 与遮挡；或先接外部审计产物 |
| `score_plan`/`grade`/`deck_audit` 编排与 PX4/Gazebo 文件 | 旧 plan/events/inputs/loop/truth/PX4-Gazebo 文件格式与任务运行 | 所有已列纯规则叶子 | 定义统一评价 DTO/JSONL 适配器后组合；先接自研仿真 |
| 图像分类/实时屏幕文件链 | 保存的 rgb/plates/loop/原图、分类模型/旧场景审查 | `buildScreenEvidence`/`evaluateScreenSample`/`evaluateObservation` 纯规则与 live 组合测试 | 加文件适配器：CSV/JSONL 解析、常规文件校验、SHA-256，再接图像分类 |
| 旧 `moving_stats`/`detectionStats` | 旧 mover 参数/规则版本、`movers.json/csv`、`ego.jsonl`、TMF 时延/跟踪 CSV、SciPy Rotation/ToF 关联 | `crossingTimes` 与 `classifyMission` 移动分支及金样 | 把 margin/span/motion_ok/crossing/ego 连续性拆为纯 DTO；ToF 检测关联单列 |
| `recovery_score` 文件/ULog/CAD 解码 | ULog 独立解码、audit/CAD 产物、旧目录约定 | `evaluateRecoveryScore` 全聚合与全字段金样 | 先接新审计/净空产物；无产物时保持未通过/缺字段 |
| `active_eval.vote/score`、`active_scan.selectPair` | 旧盲解文件、实测转角表、图像/特征；新 `ActiveScan` 尚未接选择策略 | `chooseViews` 策略接口、`previousPairPolicy`、评估/统计 | 用新 `ActiveScan` 适配 `PairPolicy`；文件回放接 JSONL |
| `global_eval.infer/score` | 旧图像/EdgeMap/检索索引/ray 库 | `classifyGlobalPose`/`summarizeGlobal` 纯判定统计 | 有图像/索引后接检索；先离线评分已封存 pose |
| `overlays` 视觉输出 | OpenCV 叠图/标签/向量保存与图像流 | `OverlayTrackHistory` 纯状态 | 在评价侧用新图像流实现渲染；不要回写估计器 |
| 旧 `recorded_screens`/`replay` 文件读取 | 旧 JSONL/CSV 解析与故障窗口/ROUTES | 数据构建/状态机/纯统计 | 为新评价记录定义 schema 后写解析层 |
| `editable` 观测计划 | 旧可编辑模板与 `_normalize` 全约束 | 固定模板严格校验 | 若仍需可编辑任务，迁旧 `_normalize`+固定末点约束并加金样；当前明确拒绝而非误判 |

`simulation/evaluation/*.cpp` 由 CMake 收入 `bb_sim_core`。测试见 `unit_EvaluationScoringTest`、`unit_SimulationCoreTest`。
