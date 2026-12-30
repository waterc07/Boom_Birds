# onboard/src/perception/vision：AprilTag 检测、图像接口与 bb_vision 进程

`bb_vision --replay-down` 读取图像路径和时间戳，检测记录可交给 `bb_core --mode replay` 或 `bb_tag_replay`。机载进程间未接入此通道。见[下视图像回放](../../mission/tasks/README.md#下视图像回放)。

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程。本目录定义视觉输入/检测接口、`AprilTagDetector` 实现、`bb_vision` 应用与 ROS 2 图像桥的说明。
本轮只实现下视 tag36h11 AprilTag 检测与视觉进程骨架；**前视装甲板/雷达七点检测未迁移**（见“前视检测缺口”），不返回假检测。

## 文件清单

| 文件 | 用途 |
| --- | --- |
| `onboard/inc/perception/vision/ImageFrame.hpp`、`IDetector.hpp`、`IInferenceEngine.hpp` | 既有公共接口（本轮未改） |
| `onboard/inc/perception/april_tag/AprilTagDetector.hpp` | 既有检测器接口（本轮未改） |
| `onboard/src/perception/april_tag/AprilTagDetector.cpp` | OpenCV 4.6 `cv::aruco` tag36h11 检测实现 |
| `onboard/inc/application/VisionApplication.hpp`、`onboard/src/application/VisionApplication.cpp` | 视觉进程应用层：自检、双有界队列、TagThread/DetectionThread、输出与统计、正常停止 |
| `onboard/src/application/bb_vision_main.cpp` | `bb_vision` CLI 入口与 SIGINT/SIGTERM 处理 |
| `onboard/inc/hal/ros2/Ros2ImageBridge.hpp`、`onboard/src/hal/ros2/Ros2ImageBridge.cpp` | 新增 ROS 2 图像输入桥：sensor_msgs/Image 订阅、时间映射、ImageFrame 构造、可选 std_msgs/String 观测发布 |
| `onboard/src/tests/unit/AprilTagDetectorTest.cpp` | 无 ROS GTest：ID7/其他 ID、过滤、无码/无效帧、RGB/BGR、stride、字典错误、图像时间戳映射 |
| `onboard/src/tests/integration/VisionSelfTest.cpp` | 无 GTest 的 `VisionSelfTest` 可执行，复用 `runVisionSelfTest()` |
| `onboard/tests/CMakeLists.txt` 自动发现的 `unit_AprilTagDetectorTest`、`integration_VisionSelfTest` | CTest 目标名 |

## 接口与语义

### ImageFrame（只读输入）

- `ImageFrame` 支持 `Mono8`（1 B/px）、`Rgb8`、`Bgr8`（3 B/px）；`stride` 为每行字节数，可大于 `width * bytesPerPixel`（行填充）。
- `header.sampleTime` 表示采样/曝光时域时间，不是检测完成时刻；检测器只读 `header.valid`、尺寸、stride、编码和 `data`，不改写任何字段或共享像素缓冲。
- `ImageFrame::isValid()` 原有检查之外，`AprilTagDetector` 用 64 位算术复核 `width/height/stride/data.size()`，防止尺寸乘法溢出。`header.valid=false`、空数据、尺寸/stride/数据长度不符、未知编码一律视为无效帧。

### AprilTagDetector

- 后端：OpenCV 4.6 `cv::aruco`，字典固定为 `DICT_APRILTAG_36h11`（`tag36h11`）。构建时只识别 `AprilTagDetectorConfig::dictionary == "tag36h11"`；其他字符串在**构造时**抛 `std::invalid_argument`（消息包含传入名称与 `supported dictionaries: tag36h11`）。这是一次性配置错误，不会在检测热路径中静默降级。
- `detect(const ImageFrame&)` **不向调用方抛异常**：参数校验失败、无码、OpenCV/内存异常均返回空 `std::vector<Detection>`；调用方不会收到半成品或伪造结果。
- 输入处理：
  - `Mono8`：按 `stride` 逐行 `memcpy` 到检测器独有的 `cv::Mat(CV_8UC1)`；不直接包裹共享缓冲，保证原数据只读。
  - `Rgb8` / `Bgr8`：按 `stride` 逐行复制到 `CV_8UC3`，再分别用 `cv::COLOR_RGB2GRAY` / `cv::COLOR_BGR2GRAY` 转灰度。
  - 检测参数：`cv::aruco::DetectorParameters::create()`，`cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX`（与旧下视 `TagDecoder` 一致），其余为 OpenCV 4.6 默认值。
- 输出 `Detection`：
  - `tagId`：ArUco 解码 ID。
  - `cornersPx`：4 个图像像素角点，**OpenCV/ArUco 顺序：左上 → 右上 → 右下 → 左下（沿图像坐标顺时针）**；坐标为浮点像素，亚像素细化后可能略偏离整数。
  - `label = "tag36h11"`；`confidence = 0.0f`：ArUco 不提供检测置信度，按接口约定 0 表示“未提供”，**不伪造**。
  - 默认按 `tagId` 升序稳定输出（多个码或重复调用顺序可复现）；`acceptedIds` 非空时仅保留指定 ID，空表示不过滤；重复 ID 无额外语义。
- 其余：`name()` 返回 `"april_tag"`。**不输出**位姿/PnP、不校正镜头畸变、不判断板平面歧义、不计算米制距离；这些需要相机内参、板尺寸/安装外参与几何校验，留给后续上层。
- 线程安全：**每个 `AprilTagDetector` 实例只允许单线程使用**（OpenCV 检测器/参数对象非并发安全）。多线程场景每线程创建独立实例；`VisionApplication` 仅 TagThread 持有并调用一个实例，DetectionThread 不共享它。

### IInferenceEngine（仅接口）

- `IInferenceEngine.hpp` 保持不变，仅作为未来 YOLO/RKNN 等推理后端的替换边界。
- 本轮**没有**任何 YOLO/RKNN 实现、模型文件、参数或推理结果；仓库当前没有正式模型与验收数据，因此不提供虚假推理。`bb_vision` 不实例化 `IInferenceEngine`。

## bb_vision CLI

入口：`onboard/src/application/bb_vision_main.cpp`（CMake 目标 `bb_vision`，由 `application/*_main.cpp` 自动生成）。

```text
Usage: bb_vision [OPTIONS]
  --help                 打印帮助并退出 0
  --config <yaml>        正常模式加载的 onboard YAML（必填）
  --self-test            生成 640x480 灰度 tag36h11 ID7 测试图并检测，打印 JSON；不依赖 ROS
  --output-dir <dir>     detections.jsonl 与 vision_summary.json 输出目录
  --ros-args ...         其余参数原样透传给 rclcpp::init（正常模式，需放在最后）
```

- 正常模式：`loadApplicationConfig(configPath, config::ApplicationMode::Onboard)`；配置错误打印 `config error [...]` 到 stderr，退出 **2**。
- `--self-test`：不读配置、不初始化 rclcpp、不写输出文件；`runVisionSelfTest()` 用 OpenCV `cv::aruco::drawMarker` 生成 ID7 标记（240 px，居中于 640×480 白底 Mono8 画布），经 `AprilTagDetector` 检出，打印单行 JSON。成功检查“恰好 1 个检测、tagId=7、label=tag36h11、confidence=0、角点有限”，exit **0**；生成/检测/校验失败 exit **1**。
- `--output-dir` 省略时取 `config.logging.directory`（按配置模块约定相对**进程工作目录**解释，不按配置文件目录）；给出时以 CLI 为准。程序在启动时创建目录（`create_directories`），截断并写入 `<output-dir>/detections.jsonl`；停止时写 `<output-dir>/vision_summary.json`。
- **cameras.enabled=false**：正常模式在加载配置后直接向 stdout 打印 `vision disabled by config` 并 exit **0**；不初始化 ROS、不创建输出目录/文件。这适用于 ROS 与非 ROS 构建，便于 `bb_onboard` 监督把 vision 视为正常退出。当前仓库 `onboard/config/runtime/onboard.yaml` 的 `cameras.enabled` 已由 lead 切为 `true`（默认机载启动订阅）；需要 disabled 行为时使用临时配置将其置为 `false`。
- **未启用 ROS 构建**（`BB_BUILD_ROS2=OFF`）：`--self-test` 仍可用；正常模式且 `cameras.enabled=true` 时输出 error、exit **2**（仅 `--help`/`--self-test`/disabled 可用）。
- 其它：缺 `--config`、未知参数、空值、配置加载失败均 exit **2**；正常启动失败（输出目录不可用、rclcpp/节点启动失败）exit **2**；正常运行收到 SIGINT/SIGTERM 清理后 exit **0**。
- 脚本/监督调用示例：`bb_vision --config onboard/config/runtime/onboard.yaml --output-dir /tmp/vision-out`。`bb_onboard` 的进程监督由应用层实现，`VisionApplication` 不重复 fork/监督。

### --self-test 输出（实测）

```json
{"selfTest":"vision","ok":true,"detector":"april_tag","image":{"width":640,"height":480,"encoding":"Mono8","dictionary":"tag36h11","tagId":7,"markerSidePx":240},"detections":[{"tagId":7,"label":"tag36h11","confidence":0,"corners":[[199.557739,119.557724],[439.442291,119.557724],[439.442291,359.442291],[199.557739,359.442261]]}],"error":null}
```

失败时同样打印单行 JSON：`{"selfTest":"vision","ok":false,...,"error":"..."}`，exit 1。

## 正常模式（ROS 2）设计

仅当 `BB_BUILD_ROS2=ON` 且 `cameras.enabled=true` 时进入正常模式（`VisionApplication::start()` 在非 ROS 构建直接返回错误）。

```text
ROS 2 executor thread (Ros2ImageBridge)
  /boom_birds/front_rect  --SensorDataQoS--> timestamp/encoding/size 校验 --> frontQueue (cap 8, DropOldest)
  /boom_birds/down_rect   --SensorDataQoS--> timestamp/encoding/size 校验 --> downQueue  (cap 8, DropOldest)
                                                                                    |
  frontQueue --> DetectionThread: 仅帧统计/健康（"front detector not configured"），不产生检测
  downQueue  --> TagThread: AprilTagDetector(tag36h11) --> detections.jsonl + 可选 /boom_birds/vision/observations
```

### 组件与线程

- **Ros2ImageBridge**（`onboard/inc/hal/ros2/Ros2ImageBridge.hpp`、`onboard/src/hal/ros2/Ros2ImageBridge.cpp`，新文件，未改 `Ros2MavrosBridge*`）：
  - 创建 `rclcpp::Node("bb_vision")`，按 `rclcpp::SensorDataQoS()` 订阅 `cameras.front_topic` 与 `cameras.down_topic`，单线程 `SingleThreadedExecutor` 在独立线程 `spin()`。
  - 回调在 executor 线程同步执行：读取 ROS node clock 与注入的 `RealClock`，做时间映射/编码/尺寸校验，复制像素到 `ImageFrame`（ROS 消息生命周期短，必须复制），再调用 handler 入队。handler 只做有界队列入队，快速、线程安全。
  - 两个队列容量各为 **8**（`kImageQueueCapacity`，固定值，无配置项），满时 **DropOldest**：丢弃最旧帧并累计 `queueOverflow`，新帧保留。
  - 可选观测发布：`std_msgs/msg/String` 到 `/boom_birds/vision/observations`；`Ros2ImageBridgeOptions::observationsTopic` 为空串可关闭（当前应用默认开启）。每个 Detection 发布一条与 jsonl 相同的 JSON；无命中不发布。**当前 `bb_core` 不订阅/不消费该话题，它也不是控制/安全输入**（见下）。
  - `rclcpp` 所有权：仅当 `!rclcpp::ok()` 时本对象调用 `rclcpp::init`，并记录 `ownsRclcpp`；`stop()` 仅在拥有所有权时 `rclcpp::shutdown()`；若进程已有外部 rclcpp 上下文则复用且不关闭。`bb_vision` 独立进程由本桥拥有；当前不与 `Ros2MavrosBridge` 同进程。
  - 本桥不安装信号处理器：`rclcpp::init(..., rclcpp::SignalHandlerOptions::None)`，SIGINT/SIGTERM 由 `bb_vision_main` 安装。
- **TagThread**：消费 `downQueue`，独占一个 `AprilTagDetector`（默认 `tag36h11`，`acceptedIds` 为空=不过滤；当前 `ApplicationConfig` 无 acceptedIds 字段，应用层输出全部 tag36h11 ID，下游按 `tagId` 选择）。每帧处理完计数；有命中时生成 JSON 记录、写 `detections.jsonl`（每行 flush）、可选发布 ROS 观测；无命中不写记录也不发布。
- **DetectionThread**：消费 `frontQueue`，只维护帧处理计数与 sample 时间单调性（`nonMonotonicSampleTimestamps`），启动时记录 `front detector not configured`；**不产生任何前视检测、不写 detections.jsonl、不发布观测**。
- 每个线程有明确停止条件：队列 `requestStop()` + `condition_variable` 唤醒；消费线程处理完当前帧后在下一次 `pop` 返回 false 退出；`stop()` 逐一 `join`。

### 图像时间映射（不伪造采样时间）

在 `Ros2ImageBridge` 接收回调中：

```text
rosNowNs   = node->now().nanoseconds()          // ROS node clock（默认系统时间；use_sim_time 时随节点时钟）
receiveTime = RealClock::now()                  // 业务时域
sampleTimeNs = receiveTime.nanoseconds() - (rosNowNs - stampNs)
```

- `rosNowNs - stampNs` 为接收时相对采样时刻的滞后/超前差；映射只使用该差值，**接收时间绝不直接充当 sampleTime**。
- 丢弃并计数（不会伪造时间）：
  - `stamp.sec == 0 && stamp.nanosec == 0` → `zeroTimestamp`；
  - `stamp.sec < 0`、`nanosec >= 1e9`、映射溢出或时钟读数为负 → `invalidTimestamp`；
  - `stamp` 超前 ROS node clock **超过 100 ms**（`kMaxImageStampFutureNs = 100_000_000 ns`）→ `futureTimestamp`；恰好 100 ms 允许；未来 ≤100 ms 时按公式得到略超前的 `sampleTime`。
- 旧帧没有额外最大年龄门限（本任务只要求 stamp 0/未来 >100 ms 丢弃）；下游若需时效门控应按 `sampleTime` 自行判断。
- 合法映射允许 `sampleTimeNs` 为负（早于 `RealClock` 构造锚点的相对时间）；同 epoch 内可比较。`ImageFrame.header`：`sampleTime` 为映射值、`receiveTime`/`publishTime` 为接收时业务时间、`epoch=RealClock::epoch()`（1）、`valid=true`；ROS 2 Image 无生产者序号，`sequence=0`、`sourceId=0`、`sessionId=0`（当前无 sourceId 注册表），不伪造。
- `image` 编码仅接受 `mono8`、`rgb8`、`bgr8`（小写精确匹配）；其他编码 `unsupportedEncoding`。几何不一致（宽高为 0、`step < width*bpp`、`data.size() < step*height`、尺寸超过 int 上限）计入 `invalidFrame`。
- 回调内分配/复制/处理器异常不会穿过 ROS 回调，计入 `handlerError`（按丢弃计）。

### 停止与信号（正常退出）

- `bb_vision_main` 用 `sigaction` 安装 SIGINT/SIGTERM handler（只置 `volatile sig_atomic_t` 标志）；主线程 100 ms 轮询，收到后调用 `application.stop()`，正常返回 0。
- `VisionApplication::stop()` 顺序：
  1. `frontQueue/downQueue.requestStop()` → 消费线程处理完当前帧即退出；`join` TagThread、DetectionThread（**不持锁 join**）。
  2. 停止 `Ros2ImageBridge`：`executor->cancel()` → 在**不持有任何锁**的情况下 `join` executor 自旋线程 → 释放订阅/发布器/节点 → 仅当本桥拥有 rclcpp 所有权时 `rclcpp::shutdown()`。`executor stop 不持锁 join` 满足；回调在 join 返回后不可能再运行。
  3. 生产者已停止后，丢弃两队列剩余帧，计入 `shutdownDiscard`。
  4. 关闭 `detections.jsonl`，写 `vision_summary.json`，并向 stdout 打印一行 `[bb_vision] summary {json}`。
- 停止顺序先消费者后桥，是因为 TagThread 可能调用 `publishObservation`，必须保证桥和发布器在消费者退出前仍有效；桥停止后不会再有回调入队，因此剩余队列帧可在无并发生产者时准确计数。
- `VisionApplication` 生命周期：构造 → `start()`（一次；运行中重复调用幂等返回 ok）→ `stop()`（幂等；析构自动调用）。启动失败后状态为 Stopped、资源清理，不重试；需重启进程。`start()/stop()` 仅由主控线程顺序调用，不作并发声明。
- 不包含进程监督：`bb_onboard` 若以子进程方式运行 `bb_vision --config ... [--output-dir ...]`，由其转发 SIGINT/SIGTERM 并等待；`cameras.enabled=false` 时 vision 立即 exit 0。

### 日志边界

- stdout/stderr 仅输出元数据、统计、错误与 summary JSON；**不输出图像像素、像素缓冲或原始字节**（detections.jsonl 与观测话题仅含检测元数据与角点坐标）。
- 启动日志包含 config 路径、topics、队列容量/策略、检测器/字典、输出路径、观测话题（`consumedByCore=false`）与 `front detector not configured`。
- 正常模式无逐帧日志（避免高频刷屏）；统计以 summary 为准。

### 前视检测缺口（明确不伪造）

`DetectionThread` 当前**只做帧统计/健康**，并在启动日志记录：

```text
[bb_vision] front detector not configured; front view thread runs frame statistics/health only; no front detections are written or published
```

未迁移原因与依据（旧源码 `companion/ros2_ws/flight/`）：

- 前视“雷达七点/装甲板”检测（`perception/rmuc2027_radar.py`）依赖固定 640×480 去畸变图、相机 `FOCAL/CENTER`、曝光时 pitch/roll、`radar_board` 的实测测绘板几何（`loadBoard(requireSurvey=True)`）、七点圆斑采样与双板配对、对比度门限，以及 `RadarAid.fuse` 的导航/阶段/高度/Tag 时效守卫。当前 C++ 配置尚无这些标定/测绘输入，直接照搬阈值不可靠。
- 下视四板 PnP（`perception/rmuc2027_plates.py`、`rmuc2027_downward.TagDecoder`）依赖实测相机内参、板布局、安装外参与 PnP 平面歧义校验；`evaluation/panel_view.py` 是仿真参考卡片模板匹配（依赖仿真资产），不是通用前视检测器。
- 因此本轮**不用 AprilTag 冒充前视装甲板检测，也不返回任何前视伪检测**；`detections.jsonl` 当前只会有 `source="down"` 的记录。后续若接入前视传统检测或 `IInferenceEngine` 后端，应补充标定/模型与独立验收，再在 `DetectionThread` 中启用。

## 输出格式

### `<output-dir>/detections.jsonl`

- 文件在 `start()` 时创建/截断；每条 Detection 一行 JSON，`flush` 后继续；无命中不写任何行（空文件表示无命中，不是假记录）。文件只含检测元数据/统计，不含图像像素。
- 字段（camelCase，与 `runtime/logger` JSON 风格一致）：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `wallTimestampNs` | int64 | 生成该记录时的系统墙钟（`system_clock`，Unix epoch 纳秒） |
| `runtimeTimestampNs` | int64 | 生成该记录时的 `RealClock::now()`（业务时域纳秒；检测完成/记录时刻，**不是** sample 时刻） |
| `sampleTimestampNs` | int64 | 该帧采样/曝光时域时间，由 `sampleTime = runtimeNow - (rosNow - stamp)` 映射；可与前两者不同 |
| `source` | string | 图像来源：`"down"` 或 `"front"`；当前只有 `"down"` 记录 |
| `detector` | string | `"april_tag"`（`IDetector::name()`） |
| `tagId` | int | AprilTag ID（tag36h11） |
| `label` | string | `"tag36h11"` |
| `confidence` | number | 固定 `0`（未提供，不伪造） |
| `corners` | array[4][2] | 图像像素角点 `[[x,y],...]`，顺序左上→右上→右下→左下（OpenCV 顺序） |

示例（时间戳数值为说明用，角点来自合成 ID7 图像）：

```json
{"wallTimestampNs":1767024000123456789,"runtimeTimestampNs":456789000,"sampleTimestampNs":456700000,"source":"down","detector":"april_tag","tagId":7,"label":"tag36h11","confidence":0,"corners":[[199.557739,119.557724],[439.442291,119.557724],[439.442291,359.442291],[199.557739,359.442261]]}
```

- 同一帧多个检测共享该帧的 `wallTimestampNs`/`runtimeTimestampNs`/`sampleTimestampNs`；每条记录独立计数。

### `<output-dir>/vision_summary.json` 与 summary 日志

- 仅在正常模式成功启动并经过 `stop()` 时写入（截断覆盖）；同时向 stdout 打印 `[bb_vision] summary <单行 JSON>`。
- 顶层核心计数（均非负整数）：

| 字段 | 含义 |
| --- | --- |
| `framesReceived` | 两个 topic 的 ROS Image 回调总数（front+down；在时间/编码/几何校验前计数） |
| `framesDropped` | 未进入处理的帧总数：`dropReasons` 各项之和（含队列溢出与停止丢弃） |
| `framesProcessed` | 被消费线程取出的帧数（down：进入检测尝试；front：进入统计） |
| `detections` | 下视产生的 Detection 记录数（按 tag 计数；一帧 2 个码计 2） |
| `framesWithDetections` | 至少产生 1 个 Detection 的下视帧数 |
| `processingErrors` | 检测器异常或非有限检测字段导致的处理错误数 |
| `writeErrors` | `detections.jsonl` 写入失败次数 |
| `observationsPublished` | `publishObservation` 返回成功的次数（进入 ROS publisher，不保证对端收到） |

- 停止后对账关系：**`framesReceived == framesDropped + framesProcessed`**（逐 source 与总计；`framesDropped` 已包含校验拒绝、回调异常、队列 DropOldest 覆盖与停止时未消费丢弃）。
- `dropReasons`：`zeroTimestamp`、`futureTimestamp`、`invalidTimestamp`、`unsupportedEncoding`、`invalidFrame`、`handlerError`、`queueOverflow`、`shutdownDiscard`；`sources.front`/`sources.down` 下各有同样细分。
- `sources.front`：`detector="not_configured"`、`status="statistics_only"`、`message="front detector not configured"`、`detections=0`；含 `framesReceived/Dropped/Processed`、`dropReasons`、`nonMonotonicSampleTimestamps`（sample 时间倒退计数，仅健康信号，不丢弃）。
- `sources.down`：`detector="april_tag"`、`label="tag36h11"`，含 `framesReceived/Dropped/Processed`、`detections`、`framesWithDetections`、`dropReasons`、`nonMonotonicSampleTimestamps`。
- 其它：`schema="bb.vision.summary.v1"`、`configPath`、`outputDirectory`、`detectionsFile`、`summaryFile`、`camerasEnabled`、`frontDetectorNotConfigured=true`、`queueCapacity=8`、`queuePolicy="drop_oldest"`、`startedWallTimestampNs`/`startedRuntimeTimestampNs`/`finishedWallTimestampNs`/`finishedRuntimeTimestampNs`、`observations:{topic,type,consumedByCore:false,enabled}`。
- 示例结构（零计数时实测通过 JSON 解析；正常模式运行时字段相同、数值随实际帧变化）：

```json
{"schema":"bb.vision.summary.v1","configPath":"/path/onboard.yaml","outputDirectory":"logs","detectionsFile":"logs/detections.jsonl","summaryFile":"logs/vision_summary.json","camerasEnabled":true,"frontDetectorNotConfigured":true,"queueCapacity":8,"queuePolicy":"drop_oldest","startedWallTimestampNs":0,"startedRuntimeTimestampNs":0,"finishedWallTimestampNs":0,"finishedRuntimeTimestampNs":0,"framesReceived":0,"framesDropped":0,"framesProcessed":0,"detections":0,"framesWithDetections":0,"processingErrors":0,"writeErrors":0,"observationsPublished":0,"dropReasons":{"zeroTimestamp":0,"futureTimestamp":0,"invalidTimestamp":0,"unsupportedEncoding":0,"invalidFrame":0,"handlerError":0,"queueOverflow":0,"shutdownDiscard":0},"sources":{"front":{"detector":"not_configured","status":"statistics_only","message":"front detector not configured","framesReceived":0,"framesDropped":0,"framesProcessed":0,"detections":0,"dropReasons":{"zeroTimestamp":0,"futureTimestamp":0,"invalidTimestamp":0,"unsupportedEncoding":0,"invalidFrame":0,"handlerError":0,"queueOverflow":0,"shutdownDiscard":0},"nonMonotonicSampleTimestamps":0},"down":{"detector":"april_tag","label":"tag36h11","framesReceived":0,"framesDropped":0,"framesProcessed":0,"detections":0,"framesWithDetections":0,"dropReasons":{"zeroTimestamp":0,"futureTimestamp":0,"invalidTimestamp":0,"unsupportedEncoding":0,"invalidFrame":0,"handlerError":0,"queueOverflow":0,"shutdownDiscard":0},"nonMonotonicSampleTimestamps":0}},"observations":{"topic":"/boom_birds/vision/observations","type":"std_msgs/msg/String","consumedByCore":false,"enabled":true}}
```

### 可选 ROS 观测话题：`/boom_birds/vision/observations`

- **新增接口（非原有 `bb_core` 接口）**：`std_msgs/msg/String`，发布者 `bb_vision`，可靠 QoS `KeepLast(10)`（默认 reliable/volatile）；默认开启。
- 发布内容：每个 Detection 一条 JSON，与 `detections.jsonl` 对应行相同；无命中不发布；`observationsPublished` 计数。
- **当前 `bb_core` 不订阅、不消费该话题**；它只是可选观测出口，不是控制/安全闭环输入，也不改变任何状态机。需要关闭时在桥选项中把 `observationsTopic` 置空（当前 `bb_vision` 应用默认非空；如需 CLI 开关可在后续加入，本次未加）。
- 订阅端若需要帧级聚合/过滤，请按 `tagId`、`sampleTimestampNs`、`source` 自行校验；本桥不做位姿/坐标变换。

## Ros2ImageBridge API（给集成方）

```cpp
struct Ros2ImageBridgeOptions {
    int argc; const char* const* argv;   // 仅本桥首次 init rclcpp 时使用
    std::string nodeName{"bb_vision"};
    std::string frontTopic{"/boom_birds/front_rect"};
    std::string downTopic{"/boom_birds/down_rect"};
    std::string observationsTopic{"/boom_birds/vision/observations"};  // 空串关闭
    std::shared_ptr<RealClock> clock;    // 必填
};
using ImageHandler = std::function<void(ImageFrame)>;
Ros2ImageBridge(options, frontHandler, downHandler);
Status start(); void stop(); bool isRunning() const;
bool publishObservation(const std::string& json);
Ros2ImageBridgeStats stats() const;
```

- handler 在 executor 回调线程同步调用：必须快速、线程安全、不抛异常；桥捕获异常并计入 `handlerError`。不要从 handler 内调用 `stop()`。
- `start()` 幂等；`stop()` 幂等；不可与 `start()/stop()` 并发调用。`stop()` 不持锁 join executor 自旋线程。
- 统计字段（front/down 各一份）：`received`、`delivered`、`droppedZeroTimestamp`、`droppedFutureTimestamp`、`droppedInvalidTimestamp`、`droppedUnsupportedEncoding`、`droppedInvalidFrame`、`handlerErrors`。
- 头文件内联的纯函数 `mapImageTimestamp(stampSec, stampNanosec, rosNowNs, runtimeNowNs)` 不依赖 ROS 类型，供 `AprilTagDetectorTest` 直接验证 0/负/未来 >100 ms 等边界。

## 构建与验证

环境：WSL Ubuntu-24.04，g++ 13.3.0，CMake 3.28.3，OpenCV 4.6.0，yaml-cpp 0.8.0，GTest 1.14.0，ROS 2 Jazzy。日期：2026-12-29。

### 1) 独立单元测试（无 ROS / 无 CMake）

`onboard/src/tests/unit/AprilTagDetectorTest.cpp` 与 `VisionApplication.cpp`、`AprilTagDetector.cpp`、`RealClock.cpp` 用 g++ 直接编译运行（不 source ROS，`-DBB_BUILD_ROS2=0 -DBB_VEHICLE_ID=1 -DBB_PLATFORM_ID=1`，OpenCV 由 `pkg-config` 提供）：

- 结果：**11/11 PASS**（8 项 `AprilTagDetectorTest` + 3 项 `ImageTimestampMappingTest`）。覆盖：ID7 与 ID23 检测/角点顺序/只读像素、tagId 排序、acceptedIds 过滤（单/多/空/不匹配）、白/黑/纯方块无码返回空、RGB8/BGR8、行 stride+padding、无效/空帧（默认帧、header.valid=false、null data、0 宽高、stride/数据长度不足、uint32 溢出尺寸、未知编码、空数据、RGB 数据短 1 字节）、未知字典构造抛 `std::invalid_argument`、时间映射差值公式/未来 50 ms/100 ms 边界/100 ms+1 ns/0/负/非法 nanosec/旧帧负 sample。

### 2) CMake ROS 2 构建（独立 `vision-build`）

```bash
source /opt/ros/jazzy/setup.bash
cmake -S onboard -B ../Boom_Birds-local/refactor-20261229-01/vision-build -G Ninja -DBB_BUILD_ROS2=ON -DBB_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build ../Boom_Birds-local/refactor-20261229-01/vision-build --target bb_vision_core bb_hal_ros2 unit_AprilTagDetectorTest integration_VisionSelfTest bb_vision -j2
source /opt/ros/jazzy/setup.bash
ctest --test-dir ../Boom_Birds-local/refactor-20261229-01/vision-build -R "unit_AprilTagDetectorTest|integration_VisionSelfTest" --output-on-failure
```

- 构建结果：`bb_vision_core`、`bb_hal_ros2`（含 `Ros2ImageBridge.cpp`）、`unit_AprilTagDetectorTest`、`integration_VisionSelfTest`、`bb_vision` 均构建成功；OpenCV 头文件按 `SYSTEM` 引入后本模块无自产 warning（仅第三方头不再刷屏）。
- CTest：**2/2 PASS**（`unit_AprilTagDetectorTest`、`integration_VisionSelfTest`）。
- 运行 ROS 构建的测试可执行需先 `source /opt/ros/jazzy/setup.bash`（测试链接了 `bb_hal_ros2`/rclcpp 动态库）；未启动任何 ROS 节点或 DDS 对端。
- `bb_vision` CLI 实测：
  - `bb_vision --self-test` → exit 0，JSON 见上（检出 ID7）；
  - `bb_vision --help` → exit 0；
  - 临时配置 `cameras.enabled=false` → stdout `vision disabled by config`，exit 0（未初始化 rclcpp，pgrep 无残留）；当前 `onboard/config/runtime/onboard.yaml` 为 `cameras.enabled=true`，直接传它会正常启动订阅而非 disabled 退出；
  - 无 `--config`、未知参数、坏配置路径 → exit 2，stderr 有明确错误。

### 3) CMake 非 ROS 构建（独立 `vision-build-noros`）

```bash
cmake -S onboard -B ../Boom_Birds-local/refactor-20261229-01/vision-build-noros -G Ninja -DBB_BUILD_ROS2=OFF -DBB_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build ../Boom_Birds-local/refactor-20261229-01/vision-build-noros --target bb_vision_core unit_AprilTagDetectorTest integration_VisionSelfTest bb_vision -j2
../Boom_Birds-local/refactor-20261229-01/vision-build-noros/bb_vision --self-test
```

- 结果：构建成功；`bb_vision --self-test` 在**不 source ROS** 下 exit 0，检出 ID7；`unit_AprilTagDetectorTest` 11/11 PASS；`integration_VisionSelfTest` exit 0。
- 临时配置 `cameras.enabled=false` → `vision disabled by config`，exit 0；当前 `onboard.yaml`（`cameras.enabled=true`）→ stderr `vision normal mode requires ROS 2 (BB_BUILD_ROS2=ON); only --self-test is available in this build`，**exit 2**。

### 4) `BB_BUILD_VISION=OFF` 守卫（独立 `vision-build-novision`）

- `onboard/CMakeLists.txt`（lead 维护）在 `BB_BUILD_VISION=OFF` 时已排除 `VisionApplication.cpp`/`bb_vision_main.cpp` 且不添加 OpenCV include 路径；`bb_vision` 目标不生成。
- 本轮防线：`VisionApplication.cpp`、`AprilTagDetectorTest.cpp`、`VisionSelfTest.cpp` 用 `#if defined(BB_BUILD_VISION) && BB_BUILD_VISION` 守卫；lead 已在 `onboard/CMakeLists.txt` 的 `bb_build_options` 定义 `BB_BUILD_VISION=1/0`，因此按宏生效；未定义该宏的环境再用 `__has_include(<opencv2/aruco.hpp>)` 兜底。
- 实测 `-DBB_BUILD_VISION=OFF -DBB_BUILD_ROS2=OFF -DBB_BUILD_TESTS=ON`：`unit_AprilTagDetectorTest` 与 `integration_VisionSelfTest` 可构建；vision 用例被 `GTEST_SKIP`/skip 分支跳过，时间映射 3 项 PASS；`integration_VisionSelfTest` 打印 `skipped:true` 并 exit 0。

### 5) 已做的非节点校验

- `VisionApplication::summaryJson()` 未启动快照测试：JSON 解析通过；包含 `framesReceived/framesDropped/framesProcessed/detections/sources/dropReasons`；零计数对账 `0 == 0 + 0`；非 ROS 构建中 `observations.enabled=false`。
- `mapImageTimestamp` 边界由 `ImageTimestampMappingTest` 覆盖（见上）。

### 6) 隔离环回生命周期短跑（无发布者；lead 授权）

按 lead 授权，在私有域且无任何发布者的条件下短跑正常模式，仅验证启动/信号停止/落盘；未连接真实设备：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=87
# 临时配置由 onboard.yaml 派生：cameras.enabled=true，calibration/mission 改为绝对路径
/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/vision-build/bb_vision --config <tmp-enabled.yaml> --output-dir <tmpdir> &
sleep 2; kill -TERM <pid>; wait <pid>; echo $?
```

- 结果（2026-12-29，分别以 SIGTERM 与 SIGINT 各跑一次）：进程 2 s 后仍在运行；收到信号后 **exit=0**，从发信号到退出约 **200 ms**（轮询粒度 100 ms，5 s 上限内），`pgrep -af "vision-build/bb_vision"` 无残留。
- 落盘：`<tmpdir>/detections.jsonl` 被创建且为 **0 字节**（无帧、无假记录）；`<tmpdir>/vision_summary.json` 为合法 JSON，`schema=bb.vision.summary.v1`，`framesReceived=framesDropped=framesProcessed=detections=0`，`queueCapacity=8`、`queuePolicy=drop_oldest`，`sources.front.detector=not_configured` 且 `message=front detector not configured`，`sources.down.detector=april_tag`，`observations.enabled=true`、`consumedByCore=false`，`startedRuntimeTimestampNs>0` 且 `finishedRuntimeTimestampNs>=startedRuntimeTimestampNs`，`framesReceived == framesDropped + framesProcessed`。
- 启动日志含 `front detector not configured`、topics、队列容量/策略、输出路径与 `observations ... consumedByCore=false`；日志无图像像素。
- Jazzy 对 `ROS_LOCALHOST_ONLY` 打印 deprecated 警告但本环境仍生效；这是 rcl 的环境告警，不是 bb_vision 错误。
- 该短跑**没有发布者**，因此未覆盖：ROS 图像回调、时间映射实际取值、队列 DropOldest 计数、TagThread/DetectionThread 在真实帧上的处理、`detections.jsonl` 命中写入与观测发布。

### 未执行/未验证（明确列出）

- 隔离环回短跑已验证空载正常模式的启动、SIGINT/SIGTERM 停止与 JSON 落盘（见上）；**未验证有图像帧进入时的端到端运行时行为**：ROS 回调接收、`sampleTime` 实际映射、双队列 DropOldest 计数、TagThread 检测/记录写入、DetectionThread 前视统计、观测发布。
- 未做 `bb_onboard` 进程监督与 `bb_vision` 的联动实测（本任务范围外；`bb_vision` 在空载下 SIGINT/SIGTERM exit 0 已测）。

- 未连接真实相机、未启动 PX4/MAVROS/相机驱动、未发布/订阅真实 `/boom_birds/front_rect`、`/boom_birds/down_rect`、`/boom_birds/vision/observations` 流量。
- 未用真实下视相机图像/实体 tag 板验证检测率、角点精度、曝光/运动模糊、镜头畸变与光照；仅 OpenCV 合成图（640×480、ID7/ID23）。未做 PnP/测距/位姿精度验收。
- 前视装甲板/雷达七点检测未迁移（见“前视检测缺口”）；`IInferenceEngine` 仅有接口，无模型/推理。
- 未接入 `bb_core` 消费观测话题；`/boom_birds/vision/observations` 目前无下游消费者。
- `--self-test` 的失败分支（生成/检测失败 → exit 1）未人为触发，仅代码路径审查；成功分支 exit 0 已实测。
- `acceptedIds` 过滤仅由 `AprilTagDetectorConfig` API 提供；`ApplicationConfig` 尚无该字段，`bb_vision` 正常模式不过滤 ID（全部输出）。
- 应用未校验 `capture_width/capture_height/capture_rate_hz` 与实际图像一致；仅做帧内几何校验。

## 已知限制（实现范围）

- 字典仅 `tag36h11`；其他 AprilTag 家族需扩展配置与 OpenCV 字典映射。
- 检测置信度固定 0（未提供）；无检测分数排序，仅按 tagId 稳定排序。
- 单实例单线程；不要跨线程共享 `AprilTagDetector`。
- 应用队列容量固定 8、DropOldest，无配置项；去重/乱序/最大年龄门控不在本层。
- 观测发布为逐 Detection 的 JSON 字符串；无帧级批消息；`bb_core` 不消费。
- 正常模式无 graceful “flush 后重启”语义；`stop()` 后不可再次 `start()`（需重启进程）。
- `vision_summary.json`/summary 日志只在干净停止时产生；崩溃或 SIGKILL 不保证 summary。
- `ImageFrame.header.sequence/sourceId/sessionId` 置 0（ROS 2 Image 无生产者序号，当前无注册表）；下游不要依赖其区分帧。