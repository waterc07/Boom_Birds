# onboard/src/perception/camera：相机标定、几何、时间戳与图像帧契约

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程；功能矩阵行 B2“相机标定/几何/时间戳/图像接口（OpenVINS 输入）”。
本模块为 bb_perception 的纯 C++ 库（Eigen + yaml-cpp，无 ROS/OpenCV 依赖），只提供可独立验证的标定/几何/时间/图像契约与逻辑。
**尚未接入运行入口**：`Ros2ImageBridge`/`VisionApplication` 仍使用原有 `ImageFrame` 与时间映射；接入建议见“实际入口”。

## 文件与职责

| 文件 | 职责 |
| --- | --- |
| `CameraCalibration.hpp/.cpp` | 标定 DTO、严格 YAML 加载/校验（provenance、缺键/未知键/重复键、数值/尺寸/校正矩阵校验） |
| `CameraGeometry.hpp/.cpp` | 内参缩放（全幅/ROI）、`rawCameraInfo`、`P` 严格校验、`projectPoint`/`unprojectPixel`（radtan/plumb_bob）、`makeRectTransform` |
| `CameraTimestamp.hpp/.cpp` | 采集时域判定/换算、`RosTimeBase`（offset/不确定度/跳变/稳定性）、`StereoFrameClock`（单调/回退/未来戳/共享双目时间戳） |
| `CameraFrame.hpp/.cpp` | `CameraFrame` 契约、`ImageFrame` 双向转换、OpenVINS 图像契约与有状态门 |
| `PoseDepthPairer.hpp/.cpp` | 按观测/采集时间配对位姿与深度（插值/最近邻/容差/等待超时/数据过旧/未来戳） |
| `onboard/src/tests/unit/CameraTest.cpp` | 23 项 GTest（数值/拒绝语义/配对/帧契约），无 ROS、无设备、无 OpenCV 依赖 |

## 旧实现 → 新实现映射

| 旧实现 | 新实现 | 本轮覆盖 |
| --- | --- | --- |
| `stereo_source.rawCameraInfo`、`stereo_depth.orientation.scaleMatrix/cameraMatrix` | `makeRawCameraInfo`、`scaleCameraMatrix`、`scaleIntrinsics` | 数值/基线/scale=1 拒绝/offset=1 主点修正/right `P[0][3]` 一次缩放 |
| `camera_geometry.stereoBaselineTerm`、`validateProjectionMatrix` | 同名 C++ 函数 | 12 项/主点/倾斜/齐次项/左右目基线项严格校验 |
| `camera_geometry.scaledRawSize`、ROI（旧无独立 ROI 函数） | `mapIntrinsicsToRoi`、`scaleIntrinsics` | 全幅缩放 + 新增 ROI 映射（公式见下） |
| `rmuc2027_live_vio.encodePacket` 的图像/时间约束 | `OpenVinsImageContract`、`validateOpenVinsImage`、`OpenVinsImageGate` | 640×480 Mono8、cam0_rect、正整数且严格递增时间戳；IMU 批次/管道不在本轮 |
| `timebase.RosTimeBase/TimeBaseSample/msgFromRosSeconds` | `RosTimeBase`、`TimeBaseSample`、`TimeBaseStability` | 采样中点/offset/不确定度/跳变计数/稳定性；纳秒整数；离线 `fromOffset` |
| `camera_timestamp.timestampSourceFromFlags`、`toMonotonic` | `captureClockSourceFromV4l2Flags`、`captureTimestampToMonotonic` | V4L2 flags 判定、MONOTONIC/REALTIME/UNKNOWN 规则；V4L2 ioctl/ABI/解码不在本轮 |
| `camera_timestamp.StereoFrameClock` | `StereoFrameClock`、`StereoFrameStamp` | 单帧单时间戳左右共享、驱动/ ROS 双域严格递增、回退/不可核实/未来戳拒绝、epoch 恢复 |
| `pose_adapter.PoseAdapter` 配对部分（`onOdom/onDepth/_pairPending`） | `PoseDepthPairer`、`PoseDepthPairingConfig`、`PairedCameraPose` | A/B/C/future 判据、SLERP/线性插值、等待超时/过旧/容量/回归；不含 ROS 发布与坐标变换 |
| `stereo_capture`、`stereo_capture.ReplayFrameSource`、V4L2 采集 | 未迁移（硬件 I/O/JPEG 解码） | 仅迁移时间逻辑；采集驱动/录制回放留待后续 |
| `config_io.loadExtrinsics`（T_I_C0/T_I_B）、`pose_adapter` 坐标变换/里程计发布 | 未迁移 | 属下一阶段（外参 YAML + 坐标链）；本轮标定仅内参/畸变/基线/校正矩阵 |
| `mavros_clock.ImuGate`（TIMESYNC/IMU 门控） | 未迁移 | IMU/MAVROS 输入链路，非相机模块；见“未完成/下一步” |
| `test_rect_chain` 的 OpenCV `map_a` 拟合 | `makeRectTransform` + 标定 `rectification` 校验 | 只迁移 `R1^T` 刚体变换与 P/R 校验；未实现校正图像/映射表 |

## 标定 YAML（新 schema，旧 NPZ 需人工转换）

旧标定为 `stereo.npz`（`K1/K2/D1/D2/T/R1/R2/P1/P2/image_size/intrinsics_scale_offset`）；新栈统一 YAML，**不内置任何默认标定，也不随仓库附带伪标定**。字段映射：`K1/K2 → left/right.intrinsics [fx,fy,cx,cy]`、`D1/D2 → distortion_coeffs`、`||T|| → stereo.baseline_m`、`R1/R2/P1/P2 → rectification`（可选）、`intrinsics_scale_offset →` 同名可选键。`schema` 与 `version`/`provenance` 为新增必填。

```yaml
# 示例仅说明结构；数值为测试用合成标定，provenance=simulation_configured，不是实测标定。
schema: 1
camera_calibration:
  version: synthetic-example-v1
  provenance: simulation_configured   # measured | cad_derived_unverified | simulation_configured
  image_size: [1280, 960]             # 标定原图尺寸；两个目标目共用
  intrinsics_scale_offset: 0.0        # 可选；旧 scaleMatrix 的 offset，只允许 0 或 1（默认 0）
  left:
    frame_id: cam0                    # 光学帧名；非空且左右不同
    intrinsics: [900.0, 900.0, 640.0, 480.0]   # [fx, fy, cx, cy] 像素；fx/fy>0；主点在图像内
    distortion_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]  # radtan/plumb_bob: [k1,k2,p1,p2(,k3)]，4 或 5 项
  right:
    frame_id: cam1
    intrinsics: [900.0, 900.0, 640.0, 480.0]
    distortion_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]
  stereo:
    baseline_m: 0.067672             # 米制物理基线；必填、有限、非负；不随分辨率缩放
  # rectification:                    # 可选；一旦给出 R1/R2/P1/P2 四项必填
  #   R1: 3x3 旋转（正交、det=+1）
  #   R2: 3x3 旋转
  #   P1: 3x4 左目投影（P[0][3]=0，validateProjectionMatrix 规则）
  #   P2: 3x4 右目投影（P[0][3]=-fx*baseline_m，validateProjectionMatrix 规则）
```

### 加载与拒绝规则（`loadCameraCalibration` / `parseCameraCalibration`）

- 错误类型 `CameraCalibrationError`；消息固定 `camera calibration error [file=<source>] [key=<key>]: <detail>`。
- 严格键检查：根只允许 `schema`、`camera_calibration`；后者允许 `version/provenance/image_size/intrinsics_scale_offset/left/right/stereo/rectification`；嵌套 map 只允许列出的键。未知键、重复键、非标量键、缺键全部拒绝。
- `schema` 必须为 1；`version` 非空去空白；`provenance` 只允许三枚举值；`provenance=measured` 是真实硬件门槛，`CameraCalibrationRequirements{requireMeasuredProvenance=true}` 时其他来源拒绝（默认 false 表示 dry-run/仿真/回放/单测可用，**不代表可上机**）。
- `image_size` 为 `[width,height]` 整数且 `[1,8192]`；`intrinsics` 恰 4 项有限，`fx/fy>0`，`0<=cx<width`、`0<=cy<height`；畸变 4/5 项有限；`baseline_m` 有限且非负；`intrinsics_scale_offset` 只能是 0 或 1；左右 `frame_id` 非空且不同。
- `rectification`：`R1/R2` 必须正交且 `det=+1`（容差 1e-6）；`P1/P2` 按 `validateProjectionMatrix`（左目无基线项、右目 `P[0][3]=-fx*B` 容差 1e-3）严格校验。
- 缺失文件/非普通文件、YAML 语法错误均明确报错；**任何字段都不使用静默默认值**（`intrinsics_scale_offset` 是唯一可选键，默认 0 与旧 `calibration.get(...,0.)` 一致并在 schema 说明）。

## 几何 API 与口径

- `makeRawCameraInfo(calibration, side, frameId, width, height, explicitScale = nullopt)`（旧 `rawCameraInfo`）：
  - `explicitScale=nullopt`（auto）：`scale = width / imageWidth`，高度比例必须在 1e-9 内一致，否则拒绝；
  - `explicitScale=1.0`：目标尺寸必须与 `image_size` 完全一致，否则拒绝（不跨分辨率复用原始内参）；
  - 其他显式 scale：必须与 `width/imageWidth` 差 ≤1e-6；
  - `K` 的 `fx/fy/cx/cy` 按 `scaleCameraMatrix` 缩放（`cx = cx*sx + (sx-1)*offset`，`offset=intrinsics_scale_offset`；`fx` 等按比例）；畸变 `D` 不缩放；`R=I`；`P` 为 `[fx,0,cx,tx; 0,fy,cy,0; 0,0,1,0]`，`tx=0`（左）或 `-fx*B`（右）；`baselineM` 始终为物理值；返回 `CameraInfo`（字段名与 ROS CameraInfo 对齐，`distortion_model="plumb_bob"`）。
- `stereoBaselineTerm(fx, baselineM) = -fx * baselineM`：`fx` 为当前分辨率像素量、`baselineM` 为米制；基线不随分辨率缩放，右目 `P[0][3]` 随 `fx` 只变一次。
- `validateProjectionMatrix(P,width,height,side,baselineM,tolerancePx)`：12 项有限；`fx/fy>0`；`P(0,1)=P(1,0)=P(1,3)=P(2,3)=0`、`P(2,2)=1`；主点在图像内；左目 `P(0,3)==0`；右目必须给有限 `baselineM` 且 `|P(0,3)-(-fx*B)| <= tolerancePx`。失败抛 `CameraGeometryError`；`projectionMatrixValid` 为 noexcept 布尔包装。
- `scaleCameraMatrix`：宽高比必须一致（绝对差 ≤1e-9），`offset` 仅 0/1；`scaleIntrinsics` 等价作用于四元组。
- `mapIntrinsicsToRoi(intrinsics, sourceW, sourceH, roiX, roiY, roiW, roiH, outputScale=1)`：要求 ROI 在原图内、`outputScale>0`、缩放后宽高为整数像素且与 `outputScale` 一致；`fx'=fx*sx`、`fy'=fy*sy`、`cx'=(cx-roiX)*sx`、`cy'=(cy-roiY)*sy`（`sx=round(roiW*scale)/roiW` 等）；畸变不变（由 `CameraDistortion` 独立持有）；不要求主点仍落在 ROI 内（允许偏置 ROI）。
- `projectPoint(cameraModel, pointCamera)`：针孔 + radtan（`k1,k2,p1,p2[,k3]`，与 OpenCV `projectPoints`/`plumb_bob` 同公式）：`r²=x²+y²`，`radial=1+k1r²+k2r⁴+k3r⁶`，`xd=x·radial+2p1xy+p2(r²+2x²)`，`yd=y·radial+p1(r²+2y²)+2p2xy`，`u=fx·xd+cx`、`v=fy·yd+cy`。仅接受 `Z>0`（相机系前方）、有限点/合法模型；否则返回 `nullopt`（不抛异常、不返回伪造像素）。
- `unprojectPixel(cameraModel, pixel, maxIterations=20, epsilon=1e-12)`：像素减主点除焦距后迭代反解 radtan 畸变，返回归一化无畸变 `(x/z,y/z)`；不收敛/残差 >1e-6/非有限返回 `nullopt`。测试与 OpenCV 4.6 `projectPoints`/`undistortPoints` 离线向量对照：投影误差 <1e-9 px，反投影归一化误差 <1e-9，往返 <1e-7 px。
- `makeRectTransform(calibration)`：`T_C0_Crect`，`T[:3,:3]=R1ᵀ`、平移 0、刚体（与旧 `makeRectTransform` 方向一致；测试断言 `R1ᵀ` 正确、未转置 `R1` 明显更差、`T·Tᵀ=I`）。无 `rectification` 时抛 `CameraGeometryError`，**不伪造校正**。

## 时间戳/时域

所有时间量为**整数纳秒**（`std::int64_t`），不读取真实时钟；采集/时间基采样由调用方传入读数，离线/回放/单测用固定偏移。

- `CaptureClockSource`：`captureClockSourceFromV4l2Flags(flags)` 仅当 `(flags & 0xE000) == 0x2000`（`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC`）返回 `Monotonic`；COPY/UNKNOWN/其他值返回 `Unknown`。
- `captureTimestampToMonotonic(raw, policy, realtimeOffset, output)`（旧 `toMonotonic`）：
  - `Monotonic`：驱动时间戳必须 >0，直接作为 Companion 单调时间，不确定度 0；
  - `Realtime`：默认拒绝（`allowRealtime=false`）；显式允许且 `realtimeOffset.uncertaintyNs <= policy.realtimeUncertaintyLimitNs`（默认 2 ms）时才 `mono = driver + offset`，返回该不确定度；超限拒绝并提示“不可核实”；
  - `Unknown`：拒绝（“时域不可核实”），**绝不回退到收帧时刻**；任何时域下 `driverTimestampNs<=0` 均视为未打戳拒绝。
- `mapCameraStampToRuntime(captureRosNs, rosNowNs, runtimeNowNs, futureToleranceNs, sampleTime)`：把采集/ROS 时间戳映射到 RealClock 业务时域（与 `Ros2ImageBridge` 的 ROS Image 映射同公式）：`sampleTime = runtimeNow - (rosNow - captureRos)`；`captureRos<=0` 或超前 > `futureToleranceNs` 拒绝；只使用时间戳差值，不以接收时间伪造采集时刻。`StereoFrameStamp.captureRosNs` → `CameraFrame.header.sampleTime` 即用此函数。
- `RosTimeBase`（旧 `timebase.RosTimeBase`）：
  - `sample(monoBeforeNs, rosNs, monoAfterNs, output)`：要求 `monoAfter>=monoBefore`；`mid=(monoBefore+monoAfter)/2`（整数）、`bracket=after-before`、`offset=ros-mid`、`uncertainty=max(bracket/2, |offset-lastOffset|/2)`；`|offset-lastOffset| > jumpThresholdNs`（默认 100 ms）时 `offsetJumpCount++`；记录 `maxBracketNs`。`monoAfter==monoBefore` 允许（bracket=0）。区间非法/溢出返回错误且不改变状态。
  - `toRosNs(monoNs, rosNs, uncertaintyNs)`：`mono + last.offset`（溢出拒绝）；未采样返回错误（不抛异常）。
  - `stability(nowMonoNs, staleNs)`：`age = now - last.mono`，`stale = age > staleNs`；固定偏移模式（`fromOffset`）用样本自身 mono 作为 now（确定性，同旧行为）。
  - `fromOffset(offsetNs, monoNs, uncertaintyNs=0)`：离线/回放固定映射；`sample(...)` 返回该样本。
- `StereoFrameClock(futureToleranceNs=50ms, recoverRosClock=false)`（旧 `StereoFrameClock` 的时间逻辑，不含设备/JPEG）：
  - 输入 `RawCaptureTimestamp` + `CaptureTimestampPolicy` + `RealtimeOffsetSample` + 采样得到的 `TimeBaseSample` + `offsetJumpCount`；输出 `StereoFrameStamp`（`sequence/captureMonoNs/captureRosNs/captureUncertaintyNs/clockSource/driverSequence/clockEpoch`）。**一次底层拼接取帧只产生一个时间戳，左右目共享（没有每目时间字段）**。
  - 驱动单调：`captureMonoNs <= lastMono` 拒绝并 `backwards++`，状态不推进；ROS 映射后单调：`captureRosNs <= lastRos` 拒绝并 `backwards++`（提示检查 ROS 时钟步进）；时域不可核实/非正/溢出/未来超前 > `futureToleranceNs` 拒绝并 `timestampErrors++`；`realtimeMapped` 计数仅成功的 REALTIME 映射。失败不推进 `last/frames/sequence`，不写 output。
  - 映射与不确定度：`captureRos = captureMono + sample.offset`；`extra = max(sample.uncertainty, |captureMono-sample.mono|/10000)`（同旧 `*1e-4`）；总不确定度饱和加法；`clockEpoch = recoverRosClock ? offsetJumpCount : 0`；恢复模式下 epoch 变化重置 ROS 单调基准，`captureMono <= clockChangedAt` 时不确定度饱和为 `INT64_MAX`（对应旧 infinity 语义）。
  - 未来容差为新加（旧 `StereoFrameClock` 无；旧 `pose_adapter` 有 50 ms）；默认 50 ms，可构造参数调整。

## 位姿-深度按观测时间配对（`PoseDepthPairer`）

移植 `pose_adapter` 的配对模型（纯逻辑；无 ROS、无坐标变换、无发布）。三个时间量互不替代：`toleranceNs`（采集时间差，默认 30 ms）< `depthMaxAgeNs`（到达至今数据年龄，默认 0.5 s）；`poseWaitNs`（pending 等待，默认 0.5 s）；`futureToleranceNs`（未来戳容忍，默认 50 ms）；`interpolationMaxGapNs`（位姿插值上限，默认 200 ms = 旧 `pose_timeout_s`）；`poseQueueCapacity`（默认 200）。构造时校验：非负、`depthMaxAgeNs>0`、容量>0，且 `toleranceNs < depthMaxAgeNs`（旧实现仅记录错误日志，这里配置期拒绝）。

- `addPose(pose, nowMonoNs)`：拒绝非有限/非单位四元数（`invalidPoseCount`）、非正戳、未来戳 `stamp > now + futureTol`（`gatedPoseCount`）、相对上一接受位姿倒退（`timeRegressionCount`）；接受后按时间升序追加，超容量丢最旧并计 `poseDropCount`。
- `submitDepth(captureStampNs, nowMonoNs)`：拒绝非正戳（`invalidDepthCount`）、未来戳（`gatedDepthCount`）；只保留一个 pending；已有 pending 被替换时旧观测计 `waitTimeoutCount`。
- `tryPair(nowMonoNs)`：
  1. pending 等待 `> poseWaitNs` → 淘汰并 `waitTimeoutCount++`，提示“等待超时”，之后迟到位姿不会重新激活（判据 C）；
  2. 找夹住 `capture` 的 before/after 位姿；两者间隔 ≤ `interpolationMaxGapNs` 时插值（位置/速度线性、姿态短弧 SLERP；`timeGap = min(到两端距离)`，判据 A）；否则取最近位姿（`timeGap = |Δt|`）；
  3. `timeGap > toleranceNs` → 拒绝并 `pairRejectCount++`（提示“超出容差”；判据 B）；恰好 30 ms 接受（`>` 才拒绝）；
  4. `now - received > depthMaxAgeNs` → 拒绝并 `staleDepthCount++`（提示“数据已太旧”）；
  5. 成功返回 `PairedCameraPose.observationStampNs = 深度采集时刻`（不是位姿戳/到达时刻），清理过旧位姿；`lastPairGapNs`/计数更新。
- 计数器：`pairCount/interpolatedCount/nearestCount/pairRejectCount/waitTimeoutCount/staleDepthCount/gatedPoseCount/gatedDepthCount/timeRegressionCount/poseDropCount/invalidPoseCount/invalidDepthCount`；`lastNote()` 保留最近拒绝/超时原因（中文片段与旧日志一致，便于对照）。

## 图像帧契约与 OpenVINS 输入

- `ImageFrame`（既有）只有 `header/width/height/stride/encoding/data`；新 `CameraFrame` 增加 `cameraId`（`Front/Down/Left/Right`）、`frameId`（光学帧名，如 `cam0_rect`/`front_rect`）与可选 `sourceStampNs`（原始采集/ROS stamp，仅溯源，不替代 `header.sampleTime`）。
- 所有权/线程：`data` 为 `shared_ptr<const vector<uint8_t>>`；转换与共享**不复制像素**；发布后只读、可多线程并发读取；生产者写完再发布，不得再改像素；`header.sampleTime` 必须为采集/曝光时域。`CameraFrame`/`ImageFrame` 为值类型，无内部锁；单帧对象可自由拷贝（共享像素）。
- 失败语义：`makeCameraFrame` 校验 `cameraId`、非空白 `frameId`、`header.valid`、尺寸/`stride`/编码/数据长度（64 位防溢出）；失败返回 `Status` 错误且**不修改输出**。`makeImageFrame` 校验 `CameraFrame::isValid()`；失败不修改输出。转换不抛异常。
- `OpenVinsImageContract`（默认 `640x480`、`Mono8`、`frameId="cam0_rect"`、`cameraId=Left`、`requirePositiveTimestamp=true`），对应旧 `live_vio.encodePacket` 的相机约束；`validateOpenVinsImage` 失败给出明确原因（尺寸/编码/帧名/相机 ID/非正时间）。
- `OpenVinsImageGate::accept(frame)`：在契约校验外强制 `sampleTime` 严格大于上次接受值（`<=` 拒绝，对应旧 `t <= lastTime`）；失败不推进 `lastAccepted`；`reset()` 可重新开始。旧 `encodePacket` 的 IMU 批次检查（N×7、末尾等于相机时间、严格递增）与 OpenVINS 子进程管道未迁移，留待 OpenVINS 桥接阶段。

## 实际入口与接入建议（本轮未改 ROS 桥/VisionApplication）

本模块编译进 `bb_perception`，无新增 CMake 修改（lead 已配置 `perception/camera/*.cpp` 自动 glob 与 yaml-cpp 链接）。建议接入点：

1. **配置（E1/lead）**：在 `sensor.cameras` 增加如 `calibration_file`（及 `front_frame_id`/`down_frame_id`，或由 ROS `header.frame_id` 提供）；启动期 `loadCameraCalibration(path, {requireMeasuredProvenance = (mode==Onboard && output.authorization==RealHardware)})`。缺失/非法/来源不满足即失败关闭，禁止默认标定。
2. **Ros2ImageBridge**：当前回调构造 `ImageFrame` 并把 ROS stamp 映射为 `sampleTime`（该映射已存在且与旧 `pose_adapter` 的未来/零戳规则一致）。最小改动建议：在回调里对校验通过的帧调用 `makeCameraFrame(image, source == Front ? CameraId::Front : CameraId::Down, msg->header.frame_id, cameraFrame, stampNs)`（保留 ROS frame_id 与原始 stamp），把 `CameraFrame` 传给上层；或保持 `ImageFrame` 不变，在需要处转换。注意 `msg->header.frame_id` 需非空，否则 `makeCameraFrame` 拒绝——接入前应确认发布端 frame_id。
3. **VisionApplication**：无需改动下视 AprilTag 路径；若未来发布 CameraInfo/OpenVINS 输入，可在启动时加载标定并用 `makeRawCameraInfo(calibration, side, frameId, width, height)` 生成 CameraInfo；前视/下视不是旧双目 `cam0_rect`，不要直接喂 `OpenVinsImageGate`。
4. **OpenVINS 输入（下一阶段）**：左目 `CameraFrame` 由采集/回放提供 `cam0_rect`、640×480 Mono8、业务 `sampleTime`；经 `OpenVinsImageGate` 接受后，再与 IMU 批次（旧 `encodePacket` 约束）一起送入 OpenVINS 管道。`makeRectTransform` + 外参 `T_I_C0`（尚未迁移）用于相机位姿。
5. **原始采集/回放**：V4L2/录制帧源调用 `captureTimestampToMonotonic` + `StereoFrameClock`（用 `RosTimeBase` 采样样本）得到左右共享的 `captureRosNs`，再映射到 `RuntimeTime`/`CameraFrame.header.sampleTime`；`StereoFrameClock` 不负责 JPEG 解码/切分（旧 `decodeStitched` 未迁）。
6. **位姿-深度融合入口（后续 A 组/导航）**：`addPose` 接受 OpenVINS 位姿（world/IMU 系与旧一致），`submitDepth` 接受图像/深度采集时刻，`tryPair` 返回观测时刻位姿；坐标链 `T_W_I * T_I_C0 * T_C0_Crect`、里程计发布与 reset/rearm 闭锁尚未迁移。

## 测试与结果

环境：WSL Ubuntu-24.04，g++ 13.3.0，Eigen 3.4.0，yaml-cpp 0.8.0，GTest 1.14.0；日期 2026-12-29。

共享 Debug 构建（模块级，不另建构建树；-j2）：

```bash
flock /tmp/bb-build.lock cmake --build /home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build --target unit_CameraTest -j2
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build/tests/unit_CameraTest --gtest_color=no
```

- 结果：**23/23 PASS**（`CameraCalibrationTest` 4、`CameraGeometryTest` 5、`CameraTimestampTest` 4、`PoseDepthPairerTest` 6、`CameraFrameTest` 4）；本模块无编译 warning（`-Wall -Wextra -Wpedantic -Wshadow`）。
- `bb_perception` 单独构建通过；`unit_CameraTest` 构建/运行退出码均为 0。
- 首次重试时共享构建被他人 WIP（`src/navigation/trajectory/RoutePlan.cpp:894` 的 `JsonValue operator*` 编译错误）阻断，未修改他人文件；随后重试构建与测试均通过。
- 独立 g++（临时目录，不落盘构建树）同样 23/23 PASS；无设备/ROS/OpenCV 依赖。

### 覆盖的旧测试判据

- `test_camera_info_scaling.py`：物理基线不缩放；右目 `P[0][3]` 只随 scale 一次方；左目无基线项；K 缩放；D 不缩放；`scale=1.0` 尺寸不符拒绝；`P` 严格校验（含旧“基线再乘 0.5”错误矩阵拒绝）；右目恒等式 1.0/0.75/0.5。
- `test_camera_timestamp.py`（纯逻辑部分）：V4L2 flags 映射；MONOTONIC 直接使用/非正拒绝；UNKNOWN 拒绝；REALTIME 需显式允许且不确定度 ≤2 ms；驱动域回退拒绝；ROS 域回退拒绝；不可核实域不发布；连续帧 ROS 间隔与驱动间隔一致；单次取帧一个共享时间戳；未来 >50 ms 拒绝（新增规则）；epoch 恢复。
- `test_pairing_and_frames.py`：A 位姿夹住观测时刻插值且输出时间戳=观测时刻；B 40 ms > 30 ms 拒绝（提示“超出容差”）；C 等待 0.2 s 超时淘汰后不因迟到匹配位姿重新混入；future 位姿（+30 s）拒绝。
- OpenCV 离线数值向量：5 项 radtan（K=900/880/640/480，D=0.12,-0.05,0.002,-0.001,0.003）3 点投影 + 反投影；4 项真实标定 D1/K1 向量 2 点投影 + 反投影；容差见共享测试。
- 标定拒绝：缺文件/坏 YAML/空文档；缺 schema/version/stereo/baseline；未知键；重复键；非法 provenance；requireMeasured 拒绝仿真标定；image_size/内参/畸变/主点/基线/offset/帧名重复/rectification（缺 R2、非正交 R1、P2 基线不符）全部拒绝。

## 与旧实现的语义差异

1. **标定格式**：旧为 NPZ（numpy），新为严格 YAML + provenance/version；无 NPZ 自动读取/转换，需人工或后续脚本转换；未提供任何实测相机标定文件（不伪造）。
2. **投影/反投影**：旧直接调用 OpenCV `projectPoints`/`undistortPoints`；新为 Eigen 纯实现，模型相同；数值已用 OpenCV 4.6 离线向量锁定；不提供镜头去畸变图像（`remap`/校正图）与立体校正映射表，仅 `makeRectTransform` 旋转/校验。
3. **ROI 映射**：旧仅有整幅缩放与 `intrinsics_scale_offset`；新 `mapIntrinsicsToRoi` 为新增扩展（公式/约束见上）；整幅 `scaleCameraMatrix` 与旧逐公式一致。
4. **配对配置**：新构造时拒绝 `toleranceNs >= depthMaxAgeNs` 与负值（旧仅日志错误但继续）；位姿倒退判定在纳秒级严格 `<`（旧 `-1e-9 s` 容差），其余 A/B/C/future 行为一致。
5. **StereoFrameClock**：延迟/未来容差为新增（50 ms 可配；旧该类未检查，旧 pose_adapter 有 50 ms）；`timestampErrors` 计数启用（旧字段未用）；`monotonic` 非正/溢出更严格；其余驱动/ROS 双域递增、共享时间戳、epoch 语义同旧。
6. **时间基**：整数纳秒与显式采样输入（不读真实时钟），`sample`/`toRosNs` 用 `Status` 返回错误而非抛异常；固定偏移 `stability` 同旧以样本时刻为 now；旧 `msgFromRosSeconds`（写 ROS 消息）未迁移（无 ROS 依赖）。
7. **图像帧**：旧 `ImageFrame` 字段不变；新 `CameraFrame` 增加相机身份/光学帧/可选源时间戳；`OpenVINS` 门仅校验图像契约与严格递增时间，不含 IMU 批次/子进程/权重；`CameraInfo` 为无 ROS DTO。

## 未完成 / 阻塞 / 下一步

- **未接入运行入口**：`Ros2ImageBridge` 仍只产出 `ImageFrame`（无 frame_id/cameraId；未修改以免与 B1/其他组写入范围冲突），`VisionApplication` 仍只用 `ImageFrame`；`ConfigLoader` 无相机标定路径/字段（E1/lead 添加）。因此 B2 行状态应为 **IMPLEMENTED（模块+单测）而非 VERIFIED**；端到端/实机未验证。
- **未迁移的旧部分**：V4L2 ioctl/ABI 取帧、录制帧发现/JPEG 解码/切分（`camera_timestamp`、`stereo_capture` 硬件/图像部分）；`camera_geometry` 的 ROS `CameraInfo` 订阅、深度输出几何（`scaledCameraInfo`/`expectedDepthGeometry`/`depthGeometryMismatch`/`calibrationIdentity`）与 OpenCV 校正映射拟合（`test_rect_chain` 的 map_a 部分）；`pose_adapter` 的坐标变换/里程计发布/reset-rearm/外参 `loadExtrinsics`；`mavros_clock.ImuGate`（TIMESYNC/IMU 门控）与 OpenVINS IMU 批次打包；`rmuc2027_live_vio` 子进程管道。
- **未验证**：真实相机标定文件、真实图像/里程计回放、OpenVINS 管道端到端、ROS 输入输出、V4L2 设备、实机；ROI 映射目前仅有合成数值测试；标定 YAML 尚无随仓库实测实例。
- **下一步**：(a) 将旧 `hardware/calibration/vio/current-vio/stereo.npz` 转换为本 YAML（保留真实 provenance/版本，人工核对）；(b) E1/lead 增加配置字段并在 `VisionApplication`/`Ros2ImageBridge` 接线 CameraFrame/标定；(c) 若需真实采集，再迁移 V4L2/录制源与 JPEG 切分；(d) 外参/坐标链与 OpenVINS 桥接（B2 之后）。