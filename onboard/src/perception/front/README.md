# onboard/src/perception/front：前视传统视觉、雷达七点与板阵几何

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程。批次：`refactor-20261229-01`。
本目录是 **B3 前视感知离线可完成部分**：只迁移可从旧源码/数值向量验证的几何、投影、PnP、雷达七点检测与外观描述子核心；**不包含 YOLO/RKNN 推理、不包含实拍/实飞验收、不包含任何伪造标定或伪检测**。

## 1. 审计：旧前视链路（只读事实）

### 1.1 旧运行链与输入/输出

旧前视相关实现位于 `companion/ros2_ws/flight/`：

| 旧文件 | 实际输入 | 输出/消费 | 依赖资产/状态 |
| --- | --- | --- | --- |
| `perception/rmuc2027_edge_fit.py` | 640×480 去畸变前视灰度（`register` 检查 shape）；VIO 先验 `[x,y,z,yaw,pitch,roll]`；`EdgeMap` 线段 NPZ；`mesh.trace` 可见性 | `project`：像素、边缘法向、4 列约束 Jacobian、原始 depth、切线长度；`tiltJacobian` 6 列；`Fix` | 固定 `FOCAL=365.323744`、`CENTER=(325.498234,243.068563)`、`LEVER=(0.071,0,0.0144)`；无畸变模型（图像须已校正） |
| `perception/rmuc2027_radar.py` | 640×480 去畸变前视灰度 + 曝光 `pitch/roll`；`radar_board.DOTS/PANELS/SIZE`；显式 `lever` 与测绘 `Board` | `detect`→`Observation(pixels[7,2],contrast,span)`；`project/residual`；`position3d`→`xyz/rms`；`position`→水平 `xy/rms`；`RadarAid.fuse` 输出 `confirm/consistent/applied/stale/absent/guard` 与修正量 | 固定 `camera.CENTER/FOCAL`；`radar_board.loadBoard(requireSurvey=True)` 只接受 `surveyed`；`RadarAid` 依赖导航 `locked/stage/lastFlow/lastAlt/lastTag/lastFix/shift` |
| `perception/rmuc2027_radar_board.py` | `rmuc2027_radar_sim.json`（或测绘同名结构） | `Board(team,center,right,normal,deckZ,source)`；板尺寸/七点常量 | 旧资产 `flight/assets/rmuc2027_radar_sim.json` 的 `blue/red.source` 都是 `simulation`，不能直接用于真实控制（旧 `requireSurvey=True` 会拒绝） |
| `perception/rmuc2027_plates.py` | 无图像输入（几何层）；`assets/rmuc2027_plates.json` 的 32 个码（id/x/y/size/rows）；机位 `1..4` | `layout`（P01..P04 板顶 ENU 中心/偏航）；`boardIds`；`tagCorners`；`SURFACE/covers`；`solve`→`tv/usedIds[/R]`；`texture/atlas/render`（仿真） | 蓝方 `BLUE_ORIGIN=(1.03237595,1.03237595,1.812)`、`BLUE_BASIS`；全局 `ORIGIN/BASIS/TEAM` 可由 `setTeam` 修改；仿真纹理 1660×1880 |
| `mission/rmuc2027_armor.py`（前视装甲板几何/粗定位） | 检测框 `box/kind/side/score`、曝光位姿 `[x,y,z,yaw,pitch,roll]`、安装 `lever`；离线 `plates(kind,side,motion,t)` | `localizeArmor`→`label/center/range/score/box/stamp`；`ArmorTracker` 锁定；`plates`→基地/前哨板中心/法向/半尺寸 | 固定 `FRONT_FOCAL=365.323744`、`FRONT_CENTER`；`ARMOR_HEIGHT` 0.125/0.123 m；运行时只用检测框，不使用 `field.json.motion` 真值（见 `docs/DECISIONS.md` D-104） |
| `evaluation/panel_view.py` | 640×480 BGR 前视 + 队伍；参考图片 `assets/{inspection_cards,red_cards,scene_cards,panel_cards}` | `detect`→`[{kind,side,box,score}]`；`inspectionView` 整景描述子初筛 + 多尺度 `matchTemplate` + 色彩发光条复核 | 依赖约 100+ PNG 参考图（仿真左目导出）；`scene_review._descriptor` 为 432 维；`panel_view` 是仿真巡检外观比对，不是通用前视检测器/模型 |
| `native/rmuc2027_fast_front.cpp`、`rmuc2027_front_render.cpp` | 仿真 STL/场景、位姿、运动箱体 | CPU 前视渲染灰度/RGB | 仅仿真渲染对照（旧 `test_rmuc2027_fast_front.py`）；不属于机载感知，不迁移 |

**旧主线实际输入链（只读核对）**：机载 `flight/onboard/rmuc2027_ros.py:140` 订阅 `/boom_birds/front_rect` 并转为 `RGB8`；`flight/navigation/rmuc2027_navigation.py:88-110` 在 `processImage` 中把 RGB 转灰度后送 `edge_fit`/`radar.detect`。前视必须已按旧 `FOCAL/CENTER` 模型校正（`flight/onboard/rmuc2027_profile.py:62-66` 校验 `survey_npz.front_k` 完全等于边线模型 K）；安装杠杆由 `airframe.front` 在 `onboardNavigation` 中写入 `camera.LEVER/relock.LEVER`（`flight/onboard/rmuc2027_onboard.py:96-108`）。队伍来自任务 `plan.team`；雷达板来自显式 `radar_survey` JSON（`onboardNavigation` 要求 `source=surveyed`，`radar_board.loadBoard(requireSurvey=True)` 拒绝 `simulation`）。旧 `RadarAid` 只在导航阶段/锁定/flow/alt/tag/fix 时效满足时应用雷达修正；`panel_view` 是另一条仿真巡检外观链（读取 `assets/*_cards` 参考 PNG，输入 BGR 640×480）。

### 1.2 旧测试基线（本轮只读运行，venv）

在 `companion/ros2_ws/flight` 下使用 `../.venv/bin/python -m pytest -p no:cacheprovider`：

- `test_rmuc2027_plates.py` → **14 passed**。
- `test_rmuc2027_radar.py` + `test_rmuc2027_radar_scene.py` → **16 passed**。
- `test_rmuc2027_attack.py` + `test_rmuc2027_live_review.py` → **53 passed**（含 `localizeArmor/ArmorTracker`、`panel_view` 实际卡片正反例、空图/随机图拒绝）。
- `test_rmuc2027_fast_front.py` → **4 passed**（仿真渲染器；非本模块迁移范围）。

合计所选旧测试 **87 passed**（不是完整回归，仅前视/雷达/装甲板相关）。旧代码基线：HEAD `7c8caf6f530adee27be643fa080ab6ce27f690de`；未构建正式工程、未连接设备、未修改既有文件。

### 1.3 可离线迁移 vs 必须真实标定/模型/硬件

| 可离线迁移（本目录已做或明确记录） | 必须实测/真实资产/后续验证 |
| --- | --- |
| A12 板阵布局/板尺寸/板内角点/队伍镜像/`covers`；基地/前哨板几何；前视 `edge_fit` 投影公式/约束 Jacobian/`tiltJacobian`；雷达板几何/七点版式/`survey` 校验；雷达七点检测与匹配（合成图验证）；`position3d/position` 最小二乘；A12 PnP（显式内参、合成向量验证）；装甲板框→粗定位公式（显式相机/杠杆）；432 维外观描述子/余弦匹配核心 | 真实前视相机内参/畸变/图像方向/安装杠杆（旧 `FOCAL/CENTER/LEVER` 是项目常量与开发假设，不是实测）；真实雷达板测绘（旧资产 `simulation`，须 `surveyed`）；真实 A12 印刷/板位/装配；真实图像曝光/运动模糊/光照/遮挡；`panel_view` 完整参考图库与纹理模板；YOLO/RKNN 模型与训练/验收数据；机体 `T_I_B`（仍为 null）；实飞/安全验收 |

**本目录明确不做且不得伪造**：

- 不提供任何推理模型/YOLO/RKNN 检测；`IInferenceEngine` 仍只是接口。
- 不把 `panel_view/scene_review` 的仿真卡片分类当作真实前视装甲板检测；完整 `panel_view.detect` 需要 PNG 资产（`bb_vision_core` 未链接 `imgcodecs`，也没有把资产装入安装包），因此 **BLOCKED**，仅迁移可离线验证的描述子/参考库匹配核心。
- 不迁移 `plates.texture/atlas/render` 与 A12 码 `rows` 位图（仿真纹理，需要图片/场景资产；本模块只保存几何表）。
- 不迁移 `RadarAid.fuse`（依赖导航阶段/时效/地图修正状态，应在导航 C++ 融合层接入）、`EdgeMap.register`（依赖线段 NPZ、网格 `trace`、cKDTree 与图像预处理，本轮只迁投影/几何公式）和 `fast_front`（仿真渲染）。
- 不宣称任何真实检测率、角点精度、PnP 米制精度或飞行可用性。

## 2. 迁移的文件与 API

所有文件均在 `onboard/src/perception/front/`，自动编入 `bb_vision_core`（CMake glob `perception/front/*.cpp`；本模块未改 CMake）。依赖：C++20、Eigen 3.4、OpenCV core/imgproc/calib3d；**不依赖 yaml-cpp、ROS 2、imgcodecs、第三方 JSON 库**。

| 文件 | 内容/API |
| --- | --- |
| `FrontTeam.hpp/.cpp` | `Team{Blue,Red}`；`toString`；`teamFromString`（仅 blue/red）。无全局可变队伍。 |
| `FrontGeometry.hpp/.cpp` | `FrontCameraModel{fx,fy,cx,cy,width,height}`（显式、无默认内参，`validate()` 非法抛 `std::invalid_argument`）；`RigidPose{positionM,yawRad,pitchRad,rollRad}`（ZYX，`R=Rz*Ry*Rx`）；`projectWorldPoint`、`projectEdgeSample`、`tiltJacobian`、`projectBodyPoint`、`bodyRayFromPixel`（像素→单位视线反投影，支持旧 radar 半像素偏移参数）。 |
| `ArmorGeometry.hpp/.cpp` | A12：`boardIds`、`layout(team)`、`tagsForStation`、`tagSpec`、`tagCorners`、`surfaceCorners`、`worldTagCorners`、`coversBoard`、`armorOrigin/armorBasis`；基地/前哨：`armorPlates(kind,team,outpostPhaseRad)`、`armorLabel`、`armorHeightM`；前视框粗定位：`ArmorDetection`→`localizeArmor(..., expectedKind, expectedSide, stamp, camera)`→`ArmorFix`。 |
| `BoardPnp.hpp/.cpp` | `TagCornerDetection{id,cornersPx}`；`solveBoardPose(station, detections, camera)`→`BoardPoseSolution{translationM,rotation,usedIds,maxReprojectionErrorPx}`；`cv::SOLVEPNP_ITERATIVE` + 旧全部门限。 |
| `RadarBoardGeometry.hpp/.cpp` | 常量 `kRadarBoardDesign/kRadarPanelSizeUM/kRadarPanelSizeVM/kRadarCornerM/kRadarDotRadiusM/kRadarDots`；`RadarBoardSurvey`、`RadarBoard`、`makeRadarBoard`、`loadRadarBoardFromJson`、`loadRadarBoardFromFile`；旧 `design/team/source/platform_center_m/face_center_m/inward_deg` schema 的纯 C++ JSON 解析与旧范围校验。 |
| `RadarTypes.hpp` | `RadarObservation{pixels[7],contrast,span}`。 |
| `RadarDetector.hpp/.cpp` | `RadarDetector(FrontCameraModel)`；`detect(ImageFrame,pitchRad,rollRad)`→`std::optional<RadarObservation>`；移植旧 `detect/_patch`：阈值三档、轮廓/`minAreaRect` 候选、双板配对、105×29 采样网格、对比度、白边/核心/墨迹掩膜、候选一致性。 |
| `RadarPose.hpp/.cpp` | `projectRadarDots`、`radarResidual`、`radarPosition3d`、`radarPosition`；保留旧 `CENTER-0.5` 半像素约定、span≥55、法矩阵最小特征值≥0.012、视向余弦≥0.58、RMS<0.95 px。 |
| `PanelAppearance.hpp/.cpp` | 432 维 `AppearanceDescriptor`（旧 `scene_review._descriptor` 的 4 组 12×9 归一化块）；`computeAppearanceDescriptor(ImageFrame)`；`appearanceScore` 余弦裁剪；`AppearanceReference`/`bestAppearanceMatch`（旧 0.75 整景初筛阈值）。 |
| `FrontImageInternal.hpp` | 内部 helper：`ImageFrame`（Mono8/Rgb8/Bgr8，含 stride/长度校验）复制为独立 `CV_8UC1`，不改共享缓冲。 |
| `FrontVision.hpp` | 公共聚合头。 |

### 2.1 保留的旧语义/明确的语义差异

1. **投影约定**：`RigidPose` 与旧 `Rotation.from_euler("ZYX",[yaw,pitch,roll])` 一致（Rz·Ry·Rx）；`projectEdgeSample` 保留旧 `depth=max(body.x,.05)`、法向归一化下限 1e-6、`rawDepth=body.x` 返回、法向约束 Jacobian 的 yaw 列。测试用旧 Python 输出逐项对照。
2. **相机内参**：旧 `edge_fit/radar/armor` 共用单 `FOCAL` 与固定 `CENTER`；本模块改为显式 `fx/fy/cx/cy`，投影分别使用 fx/fy。旧数值测试用相等 fx=fy，结果精确一致；真实相机必须显式传入标定，不能依赖旧常量。
3. **雷达半像素**：旧 `radar.project/position3d` 用 `CENTER-0.5`，而 `_patch` 用完整 `CENTER`；本模块保留该历史差异（`projectRadarDots/radarPosition3d` 内 `kRadarHalfPixel=0.5`，`RadarDetector::_patch` 用完整 cx/cy）。若未来统一标定口径，必须重新评估该 0.5 偏移，不能静默修改。
4. **PnP**：与旧 `plates.solve` 同用 OpenCV `SOLVEPNP_ITERATIVE`、零畸变、`R(2,2)<0`、`min(obj@R.row2+tz)>0`、最大重投影≤1.5 px、最小码边≥14 px、唯一 ID 配对、`tv.z∈[0.05,15]`。未加入镜头畸变；输入须为已校正图。`solveBoardPose` 对非法站位/相机抛错，对图像观测不足/不合格返回 `nullopt`。
5. **板阵**：旧 `layout(team)` 通过全局 `TEAM/ORIGIN/BASIS` 修改；C++ 改为纯函数 `layout(Team)`，无全局可变状态；`tagSpec/tagsForStation` 的 x/y/size 来自旧 `assets/rmuc2027_plates.json`（四个机位共用同一相对表，ID 为 `100+10*(station-1)+index`）。旧 `setTeam/checkTeam/orientWorld` 的 SDF 改写不迁移。
6. **装甲板粗定位**：`localizeArmor` 使用 `camera.fy*heightM/heightPx` 求距离、`fx/fy` 求视线；旧代码单 `FOCAL`，相等时一致。`ArmorTracker`、`choosePlate` 与 `plates(kind,side,motion,t)` 的 `motion` 相位计算未迁移；基地/前哨几何保留 `outpostPhaseRad` 显式参数供离线几何使用。
7. **雷达检测输入**：旧 `detect` 仅接收 `uint8` 640×480 灰度；本模块接收 `ImageFrame`（Mono8 直接复制；Rgb8 按旧 `processImage` 的 RGB2GRAY；Bgr8 用 BGR2GRAY；要求有效 header/stride/长度）。pitch/roll 仍由调用方显式传入。
8. **雷达板 JSON**：只支持旧 schema 的 JSON 子集（对象/数组/字符串/数字，拒绝重复键/尾随字符/未知类型）；`design`、队伍键、`source` 取值、3 元数组、有限数、旧侧别/朝向/占地/高度范围均校验；`requireSurvey=true` 仅接受 `surveyed`。未知字段被忽略（与旧 Python 读取行为一致）。
9. **外观描述子**：完整迁移旧 `_descriptor`：64×48 灰度→12×9 池化均值/局部对比度/|Sobel dx|/|Sobel dy|，权重 `.35/.25/.20/.20`，每块去均值并按 `sqrt(weight)/max(norm,1e-5)` 归一化，拼接 432 维。**未迁**：`inspectionCards` 的 PNG 读取、`rotorContrast`、多尺度 `matchTemplate`、24 px 边框/发光条颜色复核、`panel_view.detect` 的全部阈值与输出；`classify` 的 `.78/margin` 也未作为本核心默认。

## 3. 测试（FrontVisionTest.cpp）

`onboard/src/tests/unit/FrontVisionTest.cpp`，GTest；CMake 自动发现为 `unit_FrontVisionTest`（无需改 CMake）。`BB_BUILD_VISION=OFF` 时只有 `VisionNotBuilt` 跳过用例，不引用 OpenCV/`bb_vision_core`。

本机验证（WSL，g++ 13.3.0，OpenCV 4.6.0，GTest 1.14.0）：

```bash
cmake -S onboard -B /tmp/bb-front-vision-build-b3 -G Ninja -DBB_BUILD_ROS2=OFF -DBB_BUILD_TESTS=ON -DBB_BUILD_VISION=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build /tmp/bb-front-vision-build-b3 --target unit_FrontVisionTest -j2
ctest --test-dir /tmp/bb-front-vision-build-b3 -R unit_FrontVisionTest --output-on-failure
```

- 结果：**`unit_FrontVisionTest` 10/10 PASS**（CTest 1/1 PASS；`bb_vision_core` 已随目标链接，`perception/front/*.cpp` 全部编入）。
- 另以 g++ 直接编译（不经过 CMake）同样 10/10 PASS；`-DBB_BUILD_VISION=0` 时 1 个 skip、0 failed（编译通过，无 OpenCV 依赖）。
- 10 个用例：ArmorArrayIdsAndTeamLayoutMatchLegacy；ArmorTagCornersSurfaceAndCoversMatchLegacy；ArmorPlateGeometryAndLocalizeMatchLegacy；EdgeProjectionAndTiltJacobianMatchLegacyVectors；RadarBoardConstantsAndSurveyValidationMatchLegacy；RadarSevenDotDetectorMatchesLegacySyntheticScenes；RadarDetectionRejectsMissingOccludedInvalidAndBadCalibration；RadarCoplanarPoseMatchesLegacyVector；BoardPnpMatchesLegacySingleTagVectors；PanelAppearanceDescriptorMatchesLegacyValuesAndRejectsMismatch。

覆盖：旧布局/ID/角点/红蓝镜像精确数值；旧 PnP 单码合成向量、重复/错位/错机位/极小码；旧边缘投影/法向/Jacobian/tilt；雷达板七点/双板/JSON/`requireSurvey`/旧非法修改；红蓝合成图七点检测、遮挡/缺失/空白/错尺寸/无效帧/俯仰横滚越界/RGB 输入/非法相机；错误队伍板/镜像位姿/反向点序拒绝；共面位姿精确恢复/高度先验错误/错配 fy 拒绝；装甲板粗定位数值与错队伍/类别/零框/超范围/非法标定；432 维描述子旧值/自相似/平移相似度/匹配阈值/空白/无效帧。

### 3.1 旧/新数值对照（实测）

| 项 | 旧 Python 值 | C++ 值/偏差 |
| --- | --- | --- |
| 雷达七点像素 | red 首点 `(261.0737942147, 240.3536295394)` | 7 点最大绝对偏差 **8.21e-7 px**；C++ `span=127.788`（旧 127.788231）、`contrast=125` |
| 边缘投影 3 点 | 旧 `uv/jac/depth/norm` 见测试与旧脚本 | 像素/法向/Jacobian/depth/tilt 在 1e-12～1e-8 容差内通过 |
| 共面雷达位姿 | 旧 `position3d` 回位姿、加高 0.2 m 返回 None | 回位姿误差 <1e-8 m、rms <1e-8 px；加高拒绝 |
| 装甲板粗定位 | 旧中心 `(-11.46024,0.00005,1.07081)`、range `0.9250501467` | 中心误差 <1e-6 m、range 误差 <1e-9 m；标签一致 |
| A12 布局/角点 | 旧蓝/红 `layout/tagCorners/setTeam('red')` | 全部与旧输出在 1e-12 内一致 |
| 外观描述子 | 旧首项 `-0.107754647731781`、`d107=0.02087393030524254`、`d431=-0.03547593951225281`；norm `0.9999998212` | 首 8 项最大偏差 **6.07e-9**；指定索引/范数/自相似在 2e-5 容差内通过 |

> 以上是**离线合成图/数值向量**验证；不等于真实相机/雷达板/装甲板的检测率、角点精度或米制定位验收，也不等于 OpenVINS/EGO/飞控闭环通过。

## 4. 给 lead 的接入建议（只读分析，未改 application/hal）

### 4.1 当前 VisionApplication/ROS 图像桥的限制

- `onboard/src/application/VisionApplication.cpp` 的 `DetectionThread`（`frontLoop`）当前只做 `frontQueue` 统计/时间单调性；`frontDetectorNotConfigured=true`，不写前视检测记录、不发布前视观测。
- `onboard/hal/ros2/Ros2ImageBridge` 仅提供 `ImageFrame`（像素+采样时间），**不携带曝光时刻的 pitch/roll、姿态、队伍、雷达测绘、相机标定/杠杆**；`RadarDetector::detect` 必须显式得到 pitch/roll 与 `FrontCameraModel`；`solveBoardPose/localizeArmor` 需要相机内参/杠杆；雷达板需要 `RadarBoard` 测绘。
- 因此**不建议把雷达/装甲板检测直接塞进 `DetectionThread`**：仅凭 `front_rect` 像素无法完成雷达/装甲板几何定位，强行把旧常量当实测会违反本轮“显式标定/不伪造”的边界。

### 4.2 推荐接入方式

1. **检测与飞行隔离**：保留 `bb_vision` 独立进程；不要在 `bb_core`/飞控进程内运行传统视觉或推理模型；检测/观测不应直接成为控制输入，需经导航侧状态机/守卫（旧 `RadarAid.fuse`、会话/时效门控）消费。
2. **在具备姿态与标定的线程/进程调用**：若在 `bb_core` 做前视观测，由已有 `FrontInput`/VIO/PX4 姿态提供曝光时刻 pitch/roll 和相机标定，直接调用 `front::RadarDetector::detect(frame, pitch, roll)`、`radarPosition3d/radarPosition`；用 `FrontCameraModel` 显式传入已校准内参，用 `RadarBoard` 显式传入 `surveyed` 测绘。若坚持在 `bb_vision` 做检测，需要给 `Ros2ImageBridge/VisionApplication` 增加“前视上下文”输入（姿态/标定/队伍/板位），并把 `FrontObservation`（7 点像素/板位姿/置信/采样时间/标定版本）作为**独立 schema/话题**输出，不能复用 AprilTag 的 `tagId/corners` 记录；该改动超出本任务写入范围，需 lead 决策。
3. **配置**：在 `onboard/config/calibration/` 增加真实前视相机标定（fx/fy/cx/cy、畸变、方向、`T_I_C0`/安装杠杆、provenance）和真实 `surveyed` 雷达板测绘；当前仓库仅有 `tof_cad_reference.yaml`，没有前视相机/雷达板实测标定。真实路径要求 `surveyed/measured`；`source=simulation` 只能离线/仿真。
4. **结果消费**：`RadarDetector` 只输出七点像素，不输出队伍/板位/机体位姿；调用方需按新 C++ 导航接口做 `position3d/position`、两帧一致性、限幅、阶段/时效守卫。`localizeArmor` 只输出粗定位（不锁定、不滤波）；`ArmorTracker`/攻击状态机不在本模块。
5. **不要使用旧 `radar_sim.json`/仿真常数上机**：旧 `simulation` 资产和旧 `FOCAL/CENTER/LEVER` 只作为历史数值规格；真实相机内参、前视安装杠杆、雷达板现场测绘、A12 板印刷尺寸/坐标必须重新测量并带 provenance。
6. **不要用 `panel_view` 当真实前视装甲板检测**：它是仿真参考卡片匹配；真实前视装甲板/YOLO/RKNN 尚无模型、训练集、阈值与实拍验证，应作为独立后续任务（`IInferenceEngine` 接口保留，但无实现）。

### 4.3 仍未迁移/建议后续任务

| 项 | 原因/下一步 |
| --- | --- |
| `EdgeMap.register`（局部配准/重定位） | 依赖线段 NPZ、CAD mesh `trace`、cKDTree/图像预处理及阈值；本目录只迁投影/`tiltJacobian` 规格。需接入线段地图与图像预处理并做旧/新配准回放对照 |
| `RadarAid.fuse` | 依赖导航阶段/锁定/flow/alt/tag/fix 时效与地图修正状态；应在 C++ 导航融合层实现并用旧 `test_filter`/回放对照 |
| 完整 `panel_view/scene_review` | 需 PNG 参考资产、`imgcodecs`/资产装入、模板匹配与发光条复核；当前仅描述子/参考库匹配核心 |
| A12 纹理/渲染/场景改写 | 仿真专用（纹理位图/源资产），不影响运行几何 |
| 真实前视相机标定/雷达板测绘/A12 板位实测 | 硬件/测绘任务；旧数据与仿真资产不得冒充实测 |
| YOLO/RKNN 前视装甲板推理 | 无模型/参数/验收数据；`IInferenceEngine` 仅接口，本任务不伪造 |
| `ArmorTracker`/攻击状态机 | 任务/安全逻辑，待导航/任务 C++ 层接入；本目录只有粗定位公式 |
| `fast_front/front_render/mechanism` | 仿真渲染/机构，不属于机载感知迁移 |

## 5. 验证边界与未验证项

- **已验证（离线）**：`bb_vision_core` 编入与 `unit_FrontVisionTest` 10/10；旧相关 pytest 87 passed；C++ 数值与旧 Python 向量在声明容差内一致。
- **未验证**：真实前视相机/YOLO/RKNN/雷达板/A12 实体图像；光照、运动模糊、镜头畸变、曝光时延、角点亚像素精度、PnP 平面歧义、真实安装外参/杠杆、`T_I_B`、真实雷达板测绘；未跑真实飞行/SIH/ROS 节点；未改 `application/hal/config/CMake`。
- **构建边界**：本模块只用 OpenCV core/imgproc/calib3d、Eigen 与标准库；不引 yaml-cpp、不引 imgcodecs、不引 nlohmann/json。若未来在 `bb_vision_core` 增加真实前视检测，需要重新评估 OpenCV 组件与资产加载方式。

---

（本文件为模块 README + B3 审计记录；所有旧测试结果仅对应当前 WSL 环境与旧 HEAD；C++ 结果仅为合成图/数值向量，不代表实机验收。）
