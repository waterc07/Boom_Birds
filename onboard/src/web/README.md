# Web 台站核心（E2｜旧 27UC station 只读迁移）

更新：2026-12-29（批次 `refactor-20261229-01`）。目标：`bb_station_core`（静态库）+ `bb_station`（可执行）。
旧实现基线：`companion/ros2_ws/flight/rmuc2027_station/{server,jobs,records,mission_plan,flat_jobs,flat_plan,score_plan,flat_flight}.py`、
`companion/ros2_ws/flight/mission/rmuc2027_{route,plan}.py` 与 `public/` 前端资源。

> 状态：**只读台站核心 + 计划结构/几何校验 + 路线包导出已实现并验证；旧仿真/复飞/回空/空地执行与 27UC 地形净空明确 BLOCKED**。
> 不启动任何子进程、不调用 Python/shell、不写记录、不发送控制；不绑定非回环地址。

## 文件

| 文件 | 内容 |
| --- | --- |
| `Json.hpp/.cpp` | 有界 JSON 解析/序列化（nlohmann 不可用；无第三方依赖）。保留对象键顺序、整数/浮点字面量区别；拒绝 NaN/Infinity、尾逗号、注释、非法 UTF-8、孤立代理项、超过深度/节点/字符串/字节上限；浮点输出对齐 Python repr。 |
| `PlanCore.hpp/.cpp` | 旧 `mission_plan._normalize` 完整纯逻辑（阵营、雷达双板、观测模板/可编辑观测、航点越界/间距、故障注入约束、`tmf_size`、`moving`/`crossing` 约束、旧 `movers.checkSweep` 扫掠碰撞、首段障碍重叠）+ `survey_plan`、`crossingPreset`、`routePackage`、`readRoute`、`waypointOptions`、`offlineRoute`、`validatePlanForStation`。 |
| `Records.hpp/.cpp` | 旧 `records.py` 全部只读语义（`scalar`、`read_rows`、`score`、`track_sample`、`overlay_labels`、`plate_boxes`、`events`）与旧 `jobs.Station` 的记录部分（`active` flock 检测、`info`/`runs`/`run`、`image`、`/api/flat/<id>` 只读记录）。 |
| `Http.hpp/.cpp` | 请求行/头解析与限制、响应序列化、最小 POSIX TCP HTTP/1.0 服务器（回环绑定、工作线程池、有界队列、超时、RAII fd、`MSG_NOSIGNAL`）。 |
| `StationRouter.hpp/.cpp` | 旧 `server.py` 路由/同源/令牌/路径/JSON 错误语义、静态文件、`/api/health`、`/api/plans`；不依赖 socket，可单测。 |
| `bb_station_main.cpp` | `bb_station` 入口：参数解析、默认路径、`/dev/urandom` 令牌、SIGINT/SIGTERM 优雅停止、SIGPIPE 忽略。 |
| `../tests/unit/StationTest.cpp` | 22 个 GTest：JSON 畸形/上限/格式化；计划有效/非法/越界/观测/移动/三箱/障碍；路线包与导引选项；records 解析/汇总/事件/叠图框；HTTP 解析/路由/静态/鉴权/遍历/超限/未知方法；`127.0.0.1:0` 真实 socket 端到端；生产源码无进程创建/Python 调用扫描。 |

## 启动

```bash
cd /home/waterc/workspace/Boom_Birds
BB=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/build

# 只读复用旧前端与旧数据（不复制大资源；旧 public 25 KiB 级源码 + batch/station-assets 约 8.6 MiB + heading replay.html 约 40 MB）
$BB/bb_station \
  --batch /home/waterc/workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01 \
  --web-root /home/waterc/workspace/Boom_Birds/companion/ros2_ws/flight/rmuc2027_station/public \
  --port 8765
# stdout 打印 http://127.0.0.1:8765/ ；stderr 打印只读/阻塞能力摘要；Ctrl-C/SIGTERM 退出码 0。
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `--batch DIR` | `$BB_STATION_BATCH` 或 `$HOME/workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01` | 旧航次批次（`high/`、`release/`、`high_scores/`、`base_scores/`、`station-api/`、`rerun-web-*/`、`flat-runs/`）。必须存在且为目录，规范化为绝对路径。 |
| `--web-root DIR` | `$BB_STATION_WEB_ROOT`；否则自动查找 cwd 下 `companion/ros2_ws/flight/rmuc2027_station/public` 或源码相对路径 | 旧前端 public；必须是本地路径（拒绝符号链接组件）；不存在时静态请求 404，不阻止启动。 |
| `--assets-root DIR` | `<batch>/station-assets` | `/assets/` 映射目录；默认复用旧批次资产，不复制。 |
| `--speed-html FILE` | `<batch 根>/rmuc2027-heading-20261220-01/replay.html`（旧 `resource('heading', dataRoot=batch.parent)`） | `/speed.html` 目标；缺失返回 404。 |
| `--port N` | `8765` | 仅绑定 `127.0.0.1`；`0` 为临时端口（stdout 输出实际端口）；无对外监听开关。 |
| `--threads N` | `2` | 工作线程 1..8。 |
| `--help` | — | 用法与安全边界。 |

前端资产复用：浏览器打开 `http://127.0.0.1:<port>/`，`/assets/*` 读 `--batch/station-assets`，`/speed.html` 读 `--speed-html`；
`/api/image/<航次>/<文件>` 读记录目录内图像（拒绝符号链接/非图像名）。未复制任何前端或资产文件。

## 旧端点 → 新端点映射

请求需 `Host: 127.0.0.1:<实际端口>` 或 `localhost:<实际端口>`；带 `Origin` 时必须为 `http://<Host>`，否则 403 `仅允许本站请求`。
POST 还需 `Origin` 存在、`X-BB-Token` 等于 `GET /api/runs` 返回的 48 位十六进制令牌（常量时间比较）、`Content-Type: application/json`（允许参数），
请求体 1 字节..16 KiB 的 JSON 对象；否则按旧顺序 403 `请从本站刷新后重试` / 415 `需要 JSON` / 413 `请求不能超过 16 KiB` / 400 `请求参数错误`。

| 旧端点 | 新行为 | 状态 |
| --- | --- | --- |
| `GET/HEAD /` 及任意非 `/api/` 路径 | `--web-root` 下普通文件（`/`→`index.html`）；隐藏段、`..`、符号链接、目录遍历 → 404 | VERIFIED |
| `GET /assets/<file>` | `--assets-root` 下普通文件；与旧 TYPES 一致 Content-Type；JSON 也 `no-store` | VERIFIED |
| `GET /speed.html` | `--speed-html`；旧 heading 资源路径默认兼容 | VERIFIED（真实 40 MB replay.html 200） |
| `GET /api/runs` | `{runs, active, token}`：F1–F6、E1–E6、`live-*` 历史（降序）；状态推断、`plan.csv` 的 speed/gap/trigger、WP mission/speed/gap/trigger、summary、return_requested | VERIFIED（真实批次 156 航次） |
| `GET /api/run/<id>?after=N` | `offset/next/rows/images/events/message/log`，增量读取完整行、忽略未换行尾记录；`after` 仅空或 `[0-9]{1,9}`；其余 400 | VERIFIED（真实 F1：903 行、177 前视/下视/光流图像） |
| `GET /api/image/<id>/<file>` | 仅 `(front|down|tracks|tags|plates)_NNNN.jpg`、`(flow|vectors|tof)_NNNN.png`；`private, max-age=86400, immutable`；符号链接/非图像/未知航次 404 | VERIFIED |
| `GET/HEAD /api/flat/<24hex>/(world.sdf|front.jpg)` | 只读 `--batch/flat-runs/<id>` 普通文件；`plan.json` 不存在 → 404；`no-cache` | VERIFIED |
| `GET /api/flat/<24hex>/live` | 只读 `live.json` + 完整换行 `frames.jsonl` + `exit` 推断 failed + `front` 存在位；无仿真进程 | VERIFIED（测试夹具） |
| `POST /api/validate` | 结构/几何校验（`_normalize`）+ 强制 `radar_board=true`；返回 `{mission, warnings, inserted:[], clearance_checked:false, blocked:[terrain_clearance, detour_insertion, terrain_warnings]}`，`warnings` 明确写“场地净空与测距地形复核未执行…” | IMPLEMENTED（结构部分经 96 例旧 Python 对照 0 差异；地形部分 BLOCKED） |
| `POST /api/offline` | `terrain=27uc`：结构校验 + `routePackage` + `requirements`（末尾显式附地形未复核说明）；`attack` 拒绝导出；`flat` → 501 BLOCKED；未知场地/字段 → 400 | IMPLEMENTED（27UC 经旧 Python 对照；flat BLOCKED） |
| `POST /api/start` | 固定预设/WP 任务：结构校验失败 → 400；校验通过 → **501 BLOCKED**（不写任务文件、不启动 reproduce.sh/fly_plan.sh/子进程） | BLOCKED（显式 501） |
| `POST /api/return` | 非活动 WP 航次 → 409（同旧）；活动 WP 航次 → **501 BLOCKED**（不写 `return.request`、不发送控制） | BLOCKED（显式 501） |
| `POST /api/flat`、`/api/flat/start`、`/api/flat/return` | 鉴权/JSON 校验后统一 **501 BLOCKED**（缺 flat_plan/flat_world/Gazebo/PX4/flat_flight 运行时；不写场景/计划/return.request） | BLOCKED（显式 501） |
| `GET /api/health`（新增） | `{status:"ok", service, batch, web_root, assets_root, active, capabilities:{...false...}, blocked:[...]}`；不含令牌 | VERIFIED |
| `GET /api/plans`（新增扩展） | F1–F6/E1–E6 只读清单及所在组 `plan.csv` 是否存在 | VERIFIED |
| `GET /api/unknown`、`GET /api/start`、`GET /api/validate` 等 | 404 `航次或文件不存在`（旧行为） | VERIFIED |

HTTP 方法：`GET/HEAD/POST` 之外 → **405** + `Allow: GET, HEAD, POST`（旧 `BaseHTTPRequestHandler` 为 501）；
POST 到非 POST 端点（如 `/api/runs`、`/api/image/...`）→ **405** + `Allow: GET, HEAD`（旧会落入 GET 路由；收紧为方法限制）。

## 状态与 BLOCKED

已迁移并验证：
- **记录/方案/静态只读服务**：`records.py` 全部函数语义、`jobs.py` 的 `active/item/info/runs/run` 只读路径、`/api/image`、`/api/flat/<id>` 只读、静态资源与 `/speed.html`、健康检查、同源/令牌/路径/上限安全边界。22/22 GTest；真实旧批次只读实测通过。
- **计划结构/几何校验**（旧 `_normalize` 全部纯逻辑 + `movers.checkSweep` 2D 扫掠分离轴检查 + `obstacle` 重叠检查）：有效/非法/越界/观测模板/可编辑观测/移动/三箱/手动布障/障碍全部实现。
- **路线包与导引选项**：`routePackage`、`readRoute`（27UC）、`waypointOptions`、`surveyPlan`、`crossingPreset`、`offlineRoute`。
- 与旧 Python 逐例对照（只读、venv 运行旧代码）：`_normalize` **96/96**（含错误文案逐字一致）、`routePackage` 22/22、`readRoute` 22/22、`waypointOptions` 22/22、`crossingPreset` 6/6，均 0 差异。

明确 BLOCKED（未伪造）：
1. **任务执行/复飞**：旧 `reproduce.sh`、`fly_plan.sh`、`jobs.start`/`request_return`、`flat_flight` 子进程与 Gazebo/PX4 SITL 运行时未迁移 → `/api/start`、`/api/return`（活动 WP）、`/api/flat*` 返回 501，不创建任务文件、不写 `return.request`、不启动进程。
2. **27UC 地形净空/绕行/测距地形提示**：旧 `_checkRoute`、`_detour`、`resolve_plan` 绕行插入、`terrain_warnings` 依赖 34 个 STL（约 206 MB）+ scipy KD-tree + `_raymap.so` + 场地 CAD/A1 迁移；E2 不重复造地形模型：
   - `/api/validate` 恒返回 `clearance_checked:false`、`blocked:[terrain_clearance, detour_insertion, terrain_warnings]`、`inserted:[]`，并在 `warnings` 首条写明未执行；**不得视为完整净空校验通过**，也不会插入绕行点。
   - `/api/offline` 仍在 `requirements` 末尾写入同一说明（不增加顶层字段，保持旧 `route_mode.js` 白名单兼容）。
   - 旧前端可导入/导出结构校验通过的包，但 27UC 场地净空/绕行需在启动前按旧流程或待 A1 地形接口接入后复核。
3. **空地预演/执行**：`rmuc2027_flat_plan`、`flat_world`、`flat_jobs` 运行时未迁；`/api/offline` `terrain=flat` 与 `/api/flat*` 501；`/api/flat/<id>/live|world.sdf|front.jpg` 只读记录已迁。
4. **`tags_*.jpg` 下视板面叠图**：旧 `deck_overlay`/`down_view.deck_flow` 图像配准未迁；`images.tags` 仅返回 `[帧号, URL]`（旧实现无配准结果/异常时同样不附加）；`plates_*` 的 `plate_boxes` 已迁。

## HTTP 服务器语义

- **线程模型**：1 个 accept 线程 + N 个工作线程（默认 2，1..8）+ 有界待处理队列（32）。单连接单请求 HTTP/1.0，响应后 `Connection: close` 并关闭。路由/解析与 socket 解耦（`parseHttpRequest`、`StationRouter::handle` 可单测）。
- **背压**：队列满时 accept 线程直接关闭新连接并计入 `rejectedConnections()`，不阻塞 accept；慢/半开连接最多占用工作线程至 ioTimeout。
- **超时**：单连接读头+读体共享 5 s 截止时间（`HttpLimits::ioTimeoutMs`）；写响应 5 s；未在截止前完成返回 408 或直接关闭；空闲/慢客户端不会无限占线程。超限请求行 414、头部 431、请求体 413（>16 KiB，发送后短暂 drain 未读体以避免 RST 覆盖响应）。
- **关闭语义**：`stop()` 置 acceptStop → join accept 线程 → 关闭队列中未处理连接 → 唤醒并 join 工作线程（在途请求受写/读超时约束）→ 关闭监听 fd；幂等；`bb_station` 的 SIGINT/SIGTERM 处理器只置原子标志，主线程调用 `stop()` 后退出 0。
- **RAII / SIGPIPE**：监听/客户端 fd 由 `UniqueFd` 或作用域关闭管理；`bb_station` 安装 `SIGPIPE=SIG_IGN`，发送统一使用 `MSG_NOSIGNAL`；库本身不修改进程信号处理器。
- **请求限制**：请求行 8 KiB、头部 32 KiB、头数 100、体 16 KiB、方法 token 校验、HTTP/1.0|1.1；拒绝重复 `Host/Origin/Content-Length/Content-Type/X-BB-Token/Transfer-Encoding`、任何 `Transfer-Encoding`、GET/HEAD 非零 Content-Length 或多余 body、POST 缺 Content-Length/0 长度/截断体、obs-fold、头部控制字符、请求目标 `//host`/绝对 URL/反斜杠/NUL/控制字符（400）。仅绑定 `127.0.0.1` 且再次校验对端为回环地址。
- **JSON 错误**：请求体严格解析（深度 >64、节点 >100000、字符串 >256 KiB、总字节 >1 MiB、非法 UTF-8、NaN/Infinity、孤立代理项、尾逗号/注释/前导零 → 400 `请求参数错误`）；响应序列化拒绝非有限值。
- **缓存头**：JSON 响应与 JSON 静态文件 `no-store`；其他静态 `no-cache`；`/api/image/` 图像 `private, max-age=86400, immutable`；均带 `X-Content-Type-Options: nosniff`、`Cross-Origin-Resource-Policy: same-origin`、`X-Frame-Options: DENY`。

## 与旧实现语义差异（除 BLOCKED 外）

1. **校验完整性**：`/api/validate`、`/api/offline` 只做结构/几何校验；不检查 CAD 净空、不插入绕行点、不产出测距地形提示。响应显式字段与 warnings/requirements 文案标注，旧前端忽略额外字段或展示 warnings。
2. **`/api/validate` 新增字段**：`clearance_checked`、`blocked`（旧响应只有 mission/warnings/inserted）；`inserted` 恒空。
3. **事件文件容错**：`events.json` 非数组/解析失败回退 `flight.log`；列表中的畸形条目被跳过（旧原样返回，畸形条目可能在后续索引/格式化时抛异常）；支持 2..4 元素条目，`t` 必须有限数值、`event` 必须字符串。
4. **记录读取上限**：单记录文件 64 MiB、静态文件 64 MiB；超限 500 或响应错误（旧无上限/流式）；静态文件整块读入内存（`/speed.html` 约 40 MB 实测可用）。
5. **`active` 锁**：只读 flock 检测旧运行时持有的 `station-api/active`；新服务从不创建/写入该文件，也不创建 `station-api` 目录（旧 `Station.__init__` 会 mkdir）。
6. **符号链接**：`active`、记录、图像、静态、`flat-runs/plan.json` 等均拒绝符号链接（`regular(path)` 语义）；`flat/live` 的 `front` 存在位也按普通文件判断（旧 `is_file` 可跟随符号链接）。
7. **方法/头部收紧**：见上（405、重复单例头 400、GET body 400、POST 到只读端点 405）。
8. **`/api/run` 缺失字段**：与旧一致，固定复飞/历史记录在 `run` 内不追加 `speed/gap/trigger`（仅 `runs` 追加）；WP 在 `info` 中追加。
9. **时间/数字格式**：JSON 浮点按 Python repr 输出（`2.0`、`1e-05`、`1e+16`）；整数字面量保持整数；`events.json` 的日志格式化 `t` 用 `%.3f`。
10. **错误文案**：校验失败沿用旧中文文案（96 例对照一致）；HTTP 层新增 405/408/414/431/501 文案；未知预设 400 文案为 `未知的预设任务`（旧为空串）。
11. **`/api/health`、`/api/plans`**：新增只读端点，旧前端未调用。

## 与 A1（impl-mission）重复与合并建议

A1 已落盘 `onboard/{src,inc}/navigation/trajectory/{PathTiming,RoutePlan,Guidance}.*`。其 `RoutePlan` 覆盖 waypoint/route 严格解析、结构/包络校验、轨迹输入；
明确**不接受** `observe/observe_side/attack/editable/moving/crossing/manual/flat`，也不迁 `checkSweep`、obstacle 重叠与 CAD 净空。
E2 的 `PlanCore` 为网页校验/离线导出自包含实现，覆盖旧 `_normalize` 全部分支（含上述字段）与 `routePackage/readRoute/waypointOptions/crossingPreset`，本轮已用 96 例与旧 Python 逐例对齐。
重复范围：27UC 航点 bounds/间距/故障注入/包络/名称规则、`boom-birds.route.v1` 的 27UC 子集（A1 `parseRoutePackageJson` 与 E2 `readRoute`）。
建议（需 lead 决定，本轮未改 A1 文件/CMake）：
- 短期：网页 `/api/validate`、`/api/offline` 以 `PlanCore` 为唯一规则源（覆盖更全）；A1 `RoutePlan` 继续服务轨迹/制导输入，避免 A1 反向拒绝网页已接受的 observe/moving 计划。
- 中期：将 `PlanCore` 的公共部分（航点/交叉/路线包）抽到共享模块，或让 `RoutePlan` 直接消费 E2 规范化结果；届时可删除 `PlanCore` 重复实现，并保持 96 例对照为回归门槛。
- 地形净空：待 A1/地形负责人提供 C++ 净空/绕行/测距接口后，在 `validatePlanForStation`/`offlineRoute` 接入并替换 `clearance_checked:false` 与 warnings/requirements 说明；当前不得把结构校验当完整净空校验。

## 测试

```bash
BE=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01
flock /tmp/bb-build.lock cmake --build $BE/build --target unit_StationTest bb_station -j2
$BE/build/tests/unit_StationTest                                            # 22/22 passed
$BE/build/tests/unit_StationTest --gtest_filter=StationPlanTest.*:StationRecords*  # 13/13
$BE/build/tests/unit_StationTest --gtest_filter=StationServerTest.*:StationRouterTest.*  # 3/3（含真实 127.0.0.1:0 socket、403/405/413/431、并发、优雅停止）
```

实测（2026-12-29，共享 Debug 构建，无 ROS）：
- `unit_StationTest`：**22/22 passed**（约 1.3 s；端到端用例占约 1.2 s）。
- 旧 Python 对照（venv）：`_normalize` 96/96、`routePackage` 22/22、`readRoute` 22/22、`waypointOptions` 22/22、`crossingPreset` 6/6，0 差异。
- 真实旧批次只读（`rmuc2027-vision-v1-20261220-01` + 旧 `public`）：`/api/runs` 返回 156 航次、48 位令牌；`/api/run/F1` 903 行、177 前视/177 光流/33 下视图像；`/api/image/...` 200 + immutable；`/` 25540 B；`/assets/arena.bin` 3,997,818 B；`/speed.html` 40,074,315 B；`/api/validate` 200 且 `clearance_checked:false`；`/api/offline` 200 且 requirements 末尾含未复核说明；`/api/start`、`/api/flat` 501 BLOCKED；错误 Host 403；HEAD `/` 无 body 且 Content-Length 正确；SIGTERM 退出码 0、端口关闭。
- 生产源码扫描：`onboard/{src,inc}/web/*.{cpp,hpp}` 无 `popen/fork/exec*/posix_spawn/system/subprocess/rclpy/python3//bin/sh//bin/bash`。
