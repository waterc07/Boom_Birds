# onboard/config/platform：平台与运行 profile（F 组迁移）

更新：2026-12-29（批次 `refactor-20261229-01`）。本目录保存从旧 Python 迁移的 5 类 profile：
平台（platform）、机体（airframe）、仿真传感器误差（sensor）、场地（environment）、算力（compute），
以及实机启动准入（hardware admission）规则。加载/校验代码在
`onboard/inc/hal/raspberry_pi/PlatformProfile.hpp`、`onboard/src/hal/raspberry_pi/PlatformProfile.cpp`（F 组平台目录；随 `hal/raspberry_pi/*.cpp` 自动编入 `bb_hal`，未改 CMake）。

本模块只做**配置选择、解析、校验与探针合并**：不打开设备、不加载库、不写 PX4 参数、不授予真实输出；
平台硬件是否可用由 `hal/interface/IPlatform` 的只读探针给出，profile 自身不声明“硬件可用”。

## 1. 文件与旧实现映射

| 新文件 | 内容 | 旧实现来源 |
| --- | --- | --- |
| `platforms/linux_x86_64.yaml`、`platforms/raspberry_pi5.yaml`、`platforms/rk3576.yaml` | 平台角色、目标架构、后端声明、所需/可选能力、部署包清单 | `hardware_profile.py` 的实机假设、`compute_profile.py` 的固定算力假设、`docs/STATUS.md`/`companion/ros2_ws/README.md` 的 Pi 5/RK3576 事实、`tools/build/*` 的构建依赖 |
| `airframes/index.yaml`、`airframes/175g.yaml`、`airframes/340g.yaml` | `BB_VEHICLE_ID` → 机体映射；175 g 当前基线 / 340 g 旧仿真机体 | `flight/config/airframes/{175g,340g}.json`、`flight/config/runtime.py` 的 `loadPaths()`、`rmuc2027_airframe{175,340}.py` |
| `sensors/simulation.yaml` | 仿真传感器误差档（baseline/nominal/stress、seed、因子与噪声参数） | `flight/config/sensors/simulation.json`、`flight/simulation/sensors/rmuc2027_sensor_errors.py`（`SensorErrors.configured()` 的环境变量覆盖） |
| `environments/27uc.yaml`、`environments/flat.yaml` | 27UC 场地 home/min_agl；空地范围/速度/高度/悬停/航向边界 | `flight/config/environments/{27uc,flat}.json`、`rmuc2027_clearance.py`、`rmuc2027_flat_plan.py` |
| `compute/profiles.yaml` | vision 档（`mono_budget`/`calibrated`）与 tag 档（`configured`/`balanced`/`basic`）的旧 OpenVINS/视觉/深度覆盖值 | `boom_birds_bringup/compute_profile.py`（`VIO_BUDGET`、`openvinsParameters`）、`tag_task_launch.py`（`tagComputeProfile`）、`attitude_hardware.launch.py` 的 `compute_profile` |
| `hardware/admission.yaml` | 实机准入：实际 `fcu_url`、文件存在/非合成、外参 `T_I_B` 与实测来源、`hardware_verified`+evidence、`px4_velocity` 试飞授权与 live 门控 | `boom_birds_bringup/hardware_profile.py::validateProfile` 的平台级准入子集 |
| `toolchains/aarch64-linux-gnu.cmake` | aarch64 Linux 交叉编译工具链配置（交付文件，本机未具备工具链/未用于产物） | 旧 `tools/build/*` 的原生 ARM 构建经验（新栈交叉工具链配置） |
| `onboard/inc/hal/raspberry_pi/PlatformProfile.hpp`、`onboard/src/hal/raspberry_pi/PlatformProfile.cpp` | 全部 profile 结构、严格 YAML 加载、选择/默认值、校验、探针合并与硬件准入校验 | 上述旧模块共享的 `readYaml`/`profile`/校验逻辑 |

未在本目录迁移的旧文件（读取并核对后明确不在 F 组 profile 范围）：
- `runtime_network.py`：DDS 套接字缓冲临时提至 4 MiB 并恢复、CycloneDDS + loopback MTU 65528 的 fast-start 前置；属 ROS/运行环境部署项，见第 6 节部署建议，未在 C++ 中重写。
- `compute_supervisor.py`：自有子进程与计算释放监督；新栈对应 `application/ProcessSupervisor`（非本组）。
- `sih_params.py` / `runtime_config.py`：旧导航的兼容转发；SIH 参数属 C1（SITL/SIH），运行阈值属控制模块。
- `tools/build/*`：colcon 构建脚本保留在旧栈；新栈构建为 plain CMake，本组交付依赖清单与 toolchain 文件。

## 2. 选择、默认值与校验语义

所有加载失败抛 `PlatformProfileError`，消息格式 `platform profile error [file=<文件>] [key=<键路径>]: <原因>`；
缺文件、非法平台枚举、声明与请求不匹配、未知键、重复键、缺失必填键、类型/范围错误均明确拒绝，不回退默认值。

| profile | 选择/默认 | 关键校验（与旧值对齐） |
| --- | --- | --- |
| platform | 编译期 `config::kPlatform`（`BB_PLATFORM`）→ `platforms/<name>.yaml`；`resolveCurrentPlatformProfile()` 使用工厂探针 | 非法枚举/缺文件拒绝；`platform` 字段必须等于请求；`role`∈{development_simulation,onboard_target}；`target_arch` x86_64→x86/aarch64；后端声明固定（x86: unavailable/none；Pi5: v4l2/none；RK3576: unavailable/rknn_unavailable）；`required_for_hardware` 仅可含 `camera` 且要求相机后端非 unavailable；`optional_unverified` 仅可含 `rknn_sdk`/`rga` 且仅 RK3576；部署包列表非空（runtime_packages 可空） |
| airframe | `config::kVehicleId`（`BB_VEHICLE_ID`）→ `airframes/index.yaml` 的 `vehicles` 映射；1 号机 → `175g`；2 号机无映射明确拒绝；`340g` 仅可按名称显式加载（旧 `--airframe 340g` 复跑） | `sih_cad` 必须有 `model`+`sih_clearance_m`∈[0,0.05] m，且 status=current；`legacy_sih_linear` 必须有 `mass_kg`>0、`thrust_n`>0、`torque_ratio`≥0，悬停油门比例 `m*g/(4T)<0.78`（旧 SIH 姿态设定值上限），status=legacy_simulation_only；`assets` 只校验非空，不解析/不打开 |
| sensor | 显式参数 > 环境变量 `BB_SENSOR_PROFILE`/`BB_SENSOR_SEED` > YAML 默认；默认 `nominal`、seed `27` | `factors` 必须恰为 baseline/nominal/stress；baseline=0.0、nominal>0；`default_profile` 必须在 factors；scale/flow/IMU 偏置与漂移有限且≥0；`correlation_s`>0；`BB_SENSOR_SEED` 非法或 >2^32-1 明确报错（旧 `int()` 语义更严格）；未知档位报错（消息列出 baseline/nominal/stress） |
| environment | 必须显式传 `27uc` 或 `flat`（旧实现无默认场地）；缺文件/未知名称/改名不匹配拒绝 | `arena`：`home_enu_m` 3 个有限值、`min_agl_m`>0；`flat`：`x_m`/`y_m`/`height_m`/`speed_mps`/`hold_s`/`yaw_deg` 闭区间且 min≤max，height min≥0、speed min>0、hold min≥0、yaw 在 [-360,360]；未知 kind 拒绝 |
| compute | `vision` 默认 `mono_budget`，仅 `mono_budget`/`calibrated`；`tag` 默认 `basic`，仅 `configured`/`balanced`/`basic`；name 为空取默认，未知档位拒绝 | 文件必须完整包含 5 个档位与 defaults；vision 仅 `require_mono_config`+`source_rate_limited_track_frequency`+`vio`；tag 仅 4 个覆盖段；每段按旧参数表校验键名与类型（bool/int/number）及下限（如 `num_pts`≥1、`rate_hz`>0、`init_window_time`>0）；值逐项来自旧实现 |
| hardware | `loadHardwareAdmissionProfile()`；`validateHardwareAdmission(profile, request)` | 见第 3 节；默认档位/值来自旧 `hardware_profile.py` 与旧 launch 默认 |

说明：`compute/profiles.yaml` 的 `source_rate_limited_track_frequency: 0.0` 对应旧 `openvinsParameters(..., sourceRateLimited=True)` 将 `track_frequency` 置 0 交由图像源限频；
`mono_budget` 的 15 个 VIO 覆盖键与旧 `VIO_BUDGET` + 多线程开关一致；tag 三档值与旧 `tagComputeProfile` 一致。
`compute/profiles.yaml` 尚未用于启动 OpenVINS 或限频。里程计输入见[ROS 2 桥](../../src/hal/ros2/README.md)。

## 3. 平台探针合并不伪造硬件能力

`resolveCurrentPlatformProfile(dir)` / `resolvePlatformProfile(dir, targetPlatform, probe, runtimeStatus)` 返回 `PlatformResolution`：
- `profile`：静态目标声明；`probe`：`IPlatform::info()` 的只读结果；`runtimeStatus`：`validateRuntime()` 结果；
- `runtimeReady`：仅当平台身份校验通过 **且** `required_for_hardware` 均被探针证实；不授予真实输出权限；
- `diagnostics`：运行时校验失败原因、声明后端与探针差异、缺失的 required 能力、缺失的 optional 能力（RKNN/RGA），绝不改写探针布尔值。

2026-12-29 x86_64 host 上的实际行为：
- `linux_x86_64`：profile unavailable/none，probe 一致，`runtimeReady=true`，无 diagnostics。
- `raspberry_pi5`：Pi profile 声明 `camera_backend: v4l2`、`required_for_hardware: [camera]`；x86 构建构造的 Pi 探针给出 `cameraBackend=unavailable`、`cameraCapabilityAvailable=false`、`validateRuntime()` 报错；diagnostics 明确列出 “runtime validation failed / declared camera_backend differs / required capability camera unavailable”。不声称相机可用。
- `rk3576`：RK profile 声明 `inference_backend: rknn_unavailable`、`optional_unverified: [rknn_sdk, rga]`；探针 `rknnSdkAvailable=false`、`rgaAvailable=false`、`inferenceCapabilityAvailable=false`、`validateRuntime()` 报错；diagnostics 明确报告 “optional capability rknn_sdk (RKNN SDK) not detected”、“optional capability rga (RGA) not detected”，`runtimeReady=false`。不声称 RKNN/RGA 可用。
- 单元测试另用**合成的满足条件探针**验证 `runtimeReady=true` 分支（仅测试判定逻辑，不代表本机能力）。

## 4. 实机准入（hardware admission）语义与边界

`validateHardwareAdmission` 迁移旧 `hardware_profile.validateProfile` 的平台级门控：
1. `fcu_url` 为空（`allow_empty=false`）或以 `udp://127.0.0.1` 开头 → 拒绝，消息 `实机入口必须提供实际 fcu_url；SIH 使用单独入口`；
2. 每个 `HardwareFileDescriptor`：不存在 → `<label> 不存在`；路径含 `boombirds_synthetic`/`boom_birds_synth` → `<label> 是合成配置`；
3. 外参来源为空、含 `TEST-ONLY`/`未注明来源`，或 `has_extrinsics_origin=false` → 拒绝，消息 `实机外参必须给出 T_I_B 和实测 source`；
4. `hardware_verified` 仅当请求 `hardwareVerified=true` **且** `verificationEvidence` 去空白后非空才为 true（旧 `hardware_verified and evidence`）；
5. `flight_trial_authorized` 仅按配置 `allow_flight_trial_for: [px4_velocity]` 且请求 `flightTrialAuthorized=true` 生效；
6. `live=true` 时仅 `(hardwareVerified || flightTrialAuthorized)` 放行；否则按 `control_mode` 报 `姿态控制参数尚未实测确认；只允许 dry-run` 或 `速度导引参数尚未实测确认；只允许 dry-run`；`dry_run`（`live=false`）可审查未验证 profile。

**未迁移（属 B2/新配置门控，不在此重复实现，也不声称已覆盖）**：
- 相机标定 NPZ 与 OpenVINS YAML 的内参/外参/基线/时间偏移/图像方向数值一致性校验；
- 旧返回的每文件 SHA-256 清单与 `hardware_verified` 证据文件内容校验（新栈由 `ConfigLoader`/标定来源另行校验）；
- 旧 `flightTrialApproved(profile)` 的完整判定；本接口由调用方提供 `flightTrialAuthorized`。
新栈 `ConfigLoader` 的 `real_hardware` 门槛（`output.hardware_verified`、标定 provenance=measured、预流/回读、`allowRealOutput`）保持不变；本校验不是真实输出授权。

## 5. 平台与机号

`BB_PLATFORM` 和 `BB_VEHICLE_ID` 是两个独立的 CMake 参数。机号集中在 [VehicleConfig.hpp](../../inc/config/VehicleConfig.hpp)，当前只有 `1`。CMake 检查正整数格式并试编译选中的配置。增加机号时同时更新 `airframes/index.yaml`，无需复制任务或平台目录。

`platformFingerprint` 按运行配置的相邻目录 `../platform/` 加载目标平台和当前机体，记录架构、机体与声明的相机和推理后端。独立配置没有该目录时记录 `platform_profile=not_supplied`。这里不探测设备，也不授予输出权限。算力档位、仿真误差和硬件准入另有 API，未自动应用到任务。

## 6. RK3576 交叉构建

WSL Ubuntu 24.04 使用 Clang 18、LLD 和 SDK 中带 libstdc++ 13 的 Ubuntu 根文件系统。`D` 取新的绝对路径，事先放入 [yaml-cpp 0.8.0](https://github.com/jbeder/yaml-cpp/releases/tag/0.8.0) 源码包 `yaml.tar.gz`。散列取自 SDK 的 `buildroot/package/yaml-cpp/yaml-cpp.hash`。Eigen 仅用开发机头文件，yaml-cpp 编译为 AArch64 静态库。以下命令从仓库根运行。

```bash
set -e
export AARCH64_SYSROOT="$HOME/workspace/rk3576/HZ-RK3576B38-CM_LINUX_SDK_V1.1.0/ubuntu/binary"
echo "fbe74bbdcee21d656715688706da3c8becfd946d92cd44705cc6098bb23b3a16  $D/yaml.tar.gz" | sha256sum -c -
tar -C "$D" -xzf "$D/yaml.tar.gz"
common=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/clang++
  -DCMAKE_CXX_COMPILER_TARGET=aarch64-linux-gnu
  -DCMAKE_CXX_COMPILER_EXTERNAL_TOOLCHAIN="$AARCH64_SYSROOT/usr"
  -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_AR=/usr/bin/ar -DCMAKE_RANLIB=/usr/bin/ranlib)
cmake -S "$D/yaml-cpp-0.8.0" -B "$D/armlib2" "${common[@]}" \
  -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=aarch64 -DCMAKE_SYSROOT="$AARCH64_SYSROOT" \
  -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER -DCMAKE_CXX_FLAGS=-fPIC \
  -DYAML_CPP_BUILD_TESTS=OFF -DYAML_CPP_BUILD_TOOLS=OFF -DYAML_BUILD_SHARED_LIBS=OFF \
  -DCMAKE_INSTALL_PREFIX="$D/armdep"
cmake --build "$D/armlib2" -j5 && cmake --install "$D/armlib2"
mkdir -p "$D/armdep/share"
ln -s /usr/include/eigen3 "$D/armdep/include/eigen3"
cp -a /usr/share/eigen3 "$D/armdep/share/"
cmake -S onboard -B "$D/layout/arm" "${common[@]}" \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/onboard/config/platform/toolchains/aarch64-linux-gnu.cmake" \
  -DCMAKE_FIND_ROOT_PATH="$D/armdep" -DCMAKE_PREFIX_PATH=/ -DBB_PLATFORM=rk3576 \
  -DCMAKE_INSTALL_PREFIX="$D/layout/arm-install" -DBB_BUILD_ROS2=OFF \
  -DBB_BUILD_TESTS=OFF -DBB_BUILD_VISION=OFF
cmake --build "$D/layout/arm" -j5 && cmake --install "$D/layout/arm"
bin="$D/layout/arm-install/bin"
qemu-aarch64-static -L "$AARCH64_SYSROOT" "$bin/bb_core_sim" --mode simulation \
  --config onboard/config/runtime/simulation.yaml --scenario onboard/config/scenarios/hover.yaml \
  --mission onboard/config/missions/hover.yaml --output-dir "$D/qemu-sim"
qemu-aarch64-static -L "$AARCH64_SYSROOT" "$bin/bb_core" --mode replay \
  --config onboard/config/runtime/replay.yaml --speed 0 --replay-file "$D/qemu-sim/replay.jsonl" \
  --output-dir "$D/qemu-replay"
```

初次使用默认 GNU 工具链时未找到 `aarch64-linux-gnu-g++`。单设 Clang target 也缺少标准库头文件。上述构建依赖 SDK sysroot，QEMU 用 `-L` 指定同一套动态库。没有编译 ARM 版 ROS 2、视觉或 EGO 动态库。结果见[验证记录](../../docs/VERIFICATION.md)。

RPi5 / RK3576 部署建议（`platforms/*.yaml` 的 `deployment` 为机器可读版本；未在目标板逐项安装核验）：
- **Raspberry Pi 5（Ubuntu Server 24.04 aarch64，当前实机目标）**：`build-essential cmake ninja-build libeigen3-dev libyaml-cpp-dev libopencv-dev libgtest-dev`；ROS 2 Jazzy arm64 的 `ros-jazzy-ament-cmake`、`rclcpp`、`sensor-msgs`、`nav-msgs`、`geometry-msgs`、`mavros-msgs`（构建期）与 `ros-jazzy-mavros`、`libmavconn`、`mavlink`（运行期，版本需配套）；
- **RK3576（后续目标，板卡/系统/工具链 TBD）**：先确定板端 OS/glibc/ABI 与 sysroot，再按同清单提供 aarch64 依赖；RKNN/RGA SDK 与推理/RGA 后端**未接入**，探针仅报告是否发现 `/dev/rknpu*`、`/dev/rga`、`librknnrt.so`/`librknn_api.so`、`librga.so`，`inferenceCapabilityAvailable` 恒 false；
- 运行期 ROS/网络：若使用旧 fast-start 路径，需 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、loopback MTU ≥65528、`net.core.rmem_max/wmem_max ≥ 4194304`（旧 `runtime_network.py` 语义，未在 C++ 重写）；
- Pi 5 尚未用其目标 sysroot 验证。本次未连接两种实板。

## 7. 安装布局

`bin/` 内含核心、仿真、回放、转换、Tag 回放和台站程序。启用视觉时额外安装 `bb_vision`。`share/boom_birds_onboard/` 安装 `config/`、`docs/`、`launch/`、Gazebo 配置与世界、默认回放样本。ROS 2、网页静态资源、模型和动态库需由运行环境提供。

## 8. 验证命令与结果（2026-12-29，x86_64）

```bash
BE=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01
cd /home/waterc/workspace/Boom_Birds/onboard
# 共享 Debug 构建，flock 串行，仅模块级目标
flock /tmp/bb-build.lock cmake --build "$BE/build" --target unit_PlatformProfileTest -j 2
"$BE/build/tests/unit_PlatformProfileTest" --gtest_color=no
# → 21 tests from 1 test suite，[  PASSED  ] 21 tests（约 111 ms）
"$BE/build/tests/unit_PlatformTest" --gtest_color=no  # 回归 → 7 tests passed
```

- 构建：`unit_PlatformProfileTest` 目标构建成功；`libbb_hal.a` 含 `PlatformProfile.cpp.o`；测试日志在 `$BE/evidence/dev-platform/logs/`。
- `PlatformProfileTest` 覆盖：当前平台解析、平台/部署包字段、非法平台/缺文件、声明错配/未知键/缺字段、Pi 与 RK 探针缺失能力诊断、合成探针就绪逻辑、机体 175g/340g 映射与拒绝、传感器默认/显式/环境覆盖与非法值、27uc/flat 值域与拒绝、vision/tag compute 全部旧值、未知档位/非法值拒绝、硬件准入 dry-run/live/试运行授权/evidence/非法 fcu/合成路径/缺文件/来源拒绝。

## 9. 未验证 / 未完成

- 未在 Pi 5 / RK3576 实板构建或运行；平台识别成功分支（真实 device-tree、`/dev/video*`、`/dev/rknpu`、`/dev/rga`、`librknnrt/librga`）只在合成探针单元测试中覆盖判定逻辑，未在真实板验证。
- `compute/profiles.yaml` 当前无 C++ 消费者；旧 OpenVINS/深度/下视节点的实际算力效果、参数兼容性未验证。
- `airframes/*.yaml` 的 `assets` 仅保存旧路径字符串；旧 `runtime.resource()`（`BB_BUILD_ROOT`/`BB_DATA_ROOT` 或 `BB_FLIGHT_PATHS` 覆盖）未迁移，路径存在性未检查；C1/C2 接入时需解析或显式传入。
- 硬件准入未覆盖相机标定/OpenVINS 数值一致性（B2）、每文件 SHA-256、真实 PX4/MAVROS 台架。
- 旧 `runtime_network` 的 DDS 缓冲/MTU 机制、`compute_supervisor`、`sih_params`、`runtime_config` 未迁入本模块（见第 1 节与部署建议）。
- `launch/` 和 `bb_station` 已安装，台站网页静态文件需单独提供。
- x86_64 构建与 ARM64 仿真范围见[验证记录](../../docs/VERIFICATION.md)。
