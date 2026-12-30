# onboard/hal：平台抽象与只读能力探测

更新：2026-12-29。适用工程：`onboard/` 新 C++ 工程；编译期平台定义见 `onboard/inc/config/ProjectConfig.hpp`（`Platform`、`kPlatform`）。
本模块只做平台身份与能力/环境的**只读探测**：不打开设备、不加载动态库、不修改系统，也不证明相机/推理/加速硬件可用。

## 文件清单

| 路径 | 职责 |
| --- | --- |
| `onboard/inc/hal/interface/IPlatform.hpp` | `PlatformInfo` 数据结构与 `IPlatform` 纯虚接口（`info()`、`validateRuntime()`） |
| `onboard/inc/hal/interface/PlatformFactory.hpp` | `PlatformFactory::createPlatform()` 按 `config::kPlatform` 在编译期选择后端；`PlatformFactory::currentPlatformInfo()` 与自由函数 `currentPlatformInfo()` |
| `onboard/inc/hal/common/linux/LinuxPlatform.hpp`、`onboard/src/hal/common/linux/LinuxPlatform.cpp` | Linux x86_64 开发/仿真平台后端 |
| `onboard/inc/hal/raspberry_pi/RaspberryPiPlatform.hpp`、`onboard/src/hal/raspberry_pi/RaspberryPiPlatform.cpp` | Raspberry Pi 5 平台后端 |
| `onboard/inc/hal/rk3576/Rk3576Platform.hpp`、`onboard/src/hal/rk3576/Rk3576Platform.cpp` | RK3576 平台后端 |
| `onboard/src/tests/unit/PlatformTest.cpp` | GTest 单元测试（7 项），由 `onboard/tests/CMakeLists.txt` 自动注册为 `unit_PlatformTest` |

`onboard/CMakeLists.txt` 的 `BB_HAL_SOURCES` 包含 `hal/common/linux/*.cpp`、`hal/raspberry_pi/*.cpp`、`hal/rk3576/*.cpp`，三个后端都编入 `bb_hal`。
运行时实现由 `BB_PLATFORM` 在工厂中经 `if constexpr` 选择；未选中的后端源码仍参与编译，业务代码不按平台宏分支。

## 接口与字段语义

```cpp
namespace boomBirds {

struct PlatformInfo {
    config::Platform compiledPlatform;      // 编译期目标（config::kPlatform，由 -DBB_PLATFORM 决定）
    std::string name;                       // 后端目标平台名：linux_x86_64 / raspberry_pi5 / rk3576
    std::string detectedModel;              // device-tree model，去 NUL；不可用时为空串
    std::string cameraBackend;              // "v4l2" 或 "unavailable"
    std::string inferenceBackend;           // "none" 或 "rknn_unavailable"
    bool cameraCapabilityAvailable;
    bool inferenceCapabilityAvailable;
    bool rknnSdkAvailable;
    bool rgaAvailable;
    std::vector<std::string> notes;         // 探测依据、未集成/未验证项与限制说明
};

class IPlatform {
public:
    virtual ~IPlatform() = default;
    [[nodiscard]] virtual PlatformInfo info() const = 0;
    [[nodiscard]] virtual Status validateRuntime() const = 0;
};

class PlatformFactory {
public:
    [[nodiscard]] static std::unique_ptr<IPlatform> createPlatform();
    [[nodiscard]] static PlatformInfo currentPlatformInfo();
};
[[nodiscard]] inline PlatformInfo currentPlatformInfo();  // 等价便捷入口

}  // namespace boomBirds
```

| 字段 / 方法 | 语义与判定规则 |
| --- | --- |
| `compiledPlatform` | 编译期目标 `config::kPlatform`，由 CMake `-DBB_PLATFORM` 决定。 |
| `name` | 后端目标平台名（`config::platformName()` 的取值）。工厂按编译平台选择后端，因此正常构建中 `name == config::platformName(compiledPlatform)`。在 x86 构建中直接构造 Pi/RK 后端对象做拒绝路径测试时，`name` 仍为后端目标名而 `compiledPlatform` 为 `linux_x86_64`，`validateRuntime()` 返回错误、`notes` 说明编译目标不匹配。 |
| `detectedModel` | 依次只读 `/proc/device-tree/model`、`/sys/firmware/devicetree/base/model`，去除 NUL 和尾部空白；均不可用时为空串。x86 WSL 无这两个文件，为空串。 |
| `cameraBackend` | 仅当按 `raspberry_pi5` 编译且 device-tree model 识别为 Raspberry Pi 5 时为 `"v4l2"`；x86、RK3576、非目标 host，以及 x86 构建中直接构造的 Pi 后端，均为 `"unavailable"`。 |
| `inferenceBackend` | `linux_x86_64` / `raspberry_pi5` 为 `"none"`；`rk3576` 为 `"rknn_unavailable"`（本版本无 RKNN 推理后端）。 |
| `cameraCapabilityAvailable` | 仅 Pi 后端启用时按 `/dev/video*` glob 匹配数 > 0 为 true；x86/RK 恒 false。只匹配路径，不打开节点，不代表取流或驱动已验证。 |
| `inferenceCapabilityAvailable` | 本版本恒为 false：没有集成并验证的推理后端。 |
| `rknnSdkAvailable` | 仅 RK3576 后端启用（按 `rk3576` 编译且 host 识别为 RK3576）时，在已知路径发现 `librknnrt.so` 或 `librknn_api.so` 为 true；只说明文件存在，不代表 SDK 可用或推理已集成。 |
| `rgaAvailable` | 仅 RK3576 后端启用时，`/dev/rga` 存在且发现 `librga.so` 为 true；只说明探测到文件/节点，不代表已集成 RGA 加速或验证可用。 |
| `notes` | 面向人工诊断的探测依据、未集成/未验证项与限制说明；不是机器判定契约，测试只检查关键限制文字，不逐字匹配全部文案。 |
| `validateRuntime()` | 校验“当前二进制与当前运行环境是否匹配后端目标平台”。`Ok` 只表示平台身份匹配，**不表示**相机、推理或 RGA 已可用/已验收；不匹配时返回 `Status::error`（不崩溃、不抛异常）。 |

## 平台能力矩阵

| 编译目标（`BB_PLATFORM`） | 工厂返回 | `cameraBackend` | `inferenceBackend` | 能力字段 | `validateRuntime()` |
| --- | --- | --- | --- | --- | --- |
| `linux_x86_64`（默认） | `LinuxPlatform` | `unavailable` | `none` | 全部 false | 只要编译平台是 x86 即 `Ok`（不检查 host 架构；用于开发/仿真，包括 WSL） |
| `raspberry_pi5` | `RaspberryPiPlatform` | 编译与 host 均为 Pi 5 时 `v4l2`，否则 `unavailable` | `none` | `cameraCapabilityAvailable` = Pi 5 且 `/dev/video*` glob 命中 > 0；其余 false | 编译目标为 Pi 5 且 device-tree model 识别为 Pi 5 才 `Ok`，否则 error |
| `rk3576` | `Rk3576Platform` | `unavailable` | `rknn_unavailable` | camera/inference 恒 false；`rknnSdkAvailable`、`rgaAvailable` 按已知路径只读探测（未检测到或未启用后端时 false） | 编译目标为 RK3576 且 device-tree model 或 compatible 标识 RK3576 才 `Ok`，否则 error |

Pi 5 识别规则：device-tree model 包含 `Raspberry Pi 5` 或 `Compute Module 5`（大小写不敏感）；仅其他 Raspberry Pi 型号（如 Pi 4）会得到 `unavailable` 且 `validateRuntime()` 报“不是 Raspberry Pi 5”。
RK3576 识别规则：model 或 compatible 包含 `rk3576`（大小写不敏感）；`detectedModel` 只保存 model，不含 compatible。

## 探测方式与只读边界

- device-tree：`std::ifstream` 只读 `/proc/device-tree/model`、`/sys/firmware/devicetree/base/model`（RK 另读 `/proc/device-tree/compatible`、`/sys/firmware/devicetree/base/compatible`）。不去写、不触发 uevent，不依赖 sysfs 写入。
- Pi 相机：仅调用 POSIX `glob("/dev/video*")` 统计匹配路径；不 `open`、不 `ioctl`、不查询驱动能力、不取流。
- RK3576：只调用 `std::filesystem::exists`（失败走 `error_code`，不抛异常）检查设备节点与固定库路径；不打开设备节点、不 `dlopen`、不读取 ELF、不执行 `ldconfig`。
- RKNN 已知库路径：`/usr/lib/librknnrt.so`、`/usr/lib/aarch64-linux-gnu/librknnrt.so`、`/usr/local/lib/librknnrt.so`、`/usr/lib/librknn_api.so`、`/usr/lib/aarch64-linux-gnu/librknn_api.so`、`/usr/local/lib/librknn_api.so`；RGA 已知库路径：`/usr/lib/librga.so`、`/usr/lib/aarch64-linux-gnu/librga.so`、`/usr/local/lib/librga.so`。设备节点：`/dev/rknpu`、`/dev/rknpu0`、`/dev/rga`。非上述路径的安装不会被识别，不做全盘搜索。
- 不打开相机、NPU 或 RGA 设备，不加载任何动态库，不修改系统设置，不联网，不安装 SDK。
- 探测目标不存在或不可读时退化为空串/false；构造不主动抛异常（`Status` 返回校验错误，不使用异常做流程控制）。
- 探测结果只读一次并保存在对象内；`info()` 返回保存的快照。`validateRuntime()` 只使用该快照与编译期平台判断，不重复访问文件系统。

## 使用约定

- 业务模块只依赖 `inc/hal/interface/IPlatform.hpp` 或 `inc/hal/interface/PlatformFactory.hpp`，不得散落 `BB_PLATFORM_ID` / `config::kPlatform` 分支；平台选择在工厂与后端内部完成。
- 切换平台通过 CMake `-DBB_PLATFORM=linux_x86_64|raspberry_pi5|rk3576`；非法值由 `ProjectConfig.hpp` 的 `static_assert` 与 CMake 配置共同拦截。
- `validateRuntime()` 返回 `Ok` 不授予真实输出权限，也不能替代 dry-run/硬件准入门控；真实控制仍由应用层 `dry_run`、`hardware_verified` 与输出门控决定。

```cpp
#include "hal/interface/PlatformFactory.hpp"

const auto platform = boomBirds::PlatformFactory::createPlatform();
const boomBirds::PlatformInfo info = platform->info();
const boomBirds::Status runtime = platform->validateRuntime();
if (!runtime.isOk()) {
    // 平台不匹配：记录 runtime.message()，不要据此启动真实硬件路径。
}
```

## 验证记录（2026-12-29，x86_64 host / WSL Ubuntu-24.04）

以下验证均在 **x86_64 host** 上执行；Raspberry Pi 5 / RK3576 仅做**条件编译**与 x86 上的拒绝路径探针，**不是**目标平台运行或实板验证。

验证批次目录：`/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/impl-platform-20261229-01`。本轮构建树在验证后已清理（可按下列命令重建）；构建日志、探针输出与探针源码保留在 `logs/` 与 `factory_probe.cpp`。

### 构建命令与结果

```bash
BB_OUT=/home/waterc/workspace/Boom_Birds-local/refactor-20261229-01/impl-platform-20261229-01

# 1) x86 默认平台：bb_hal
cmake -S /home/waterc/workspace/Boom_Birds/onboard -B "$BB_OUT/build-x86" -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DBB_PLATFORM=linux_x86_64
cmake --build "$BB_OUT/build-x86" --target bb_hal -j 4
# 结果：成功；libbb_hal.a 编译了三个平台 .cpp
ar t "$BB_OUT/build-x86/libbb_hal.a" | grep -i platform
# → LinuxPlatform.cpp.o / RaspberryPiPlatform.cpp.o / Rk3576Platform.cpp.o

# 2) raspberry_pi5 条件编译：仅构建 bb_hal（x86 编译器，BB_PLATFORM_ID=2）
cmake -S /home/waterc/workspace/Boom_Birds/onboard -B "$BB_OUT/build-raspberry_pi5" -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DBB_PLATFORM=raspberry_pi5 -DBB_BUILD_TESTS=OFF -DBB_BUILD_VISION=OFF
cmake --build "$BB_OUT/build-raspberry_pi5" --target bb_hal -j 2
# 结果：成功；compile_commands.json 中平台源码带 -DBB_PLATFORM_ID=2

# 3) rk3576 条件编译：仅构建 bb_hal（x86 编译器，BB_PLATFORM_ID=3）
cmake -S /home/waterc/workspace/Boom_Birds/onboard -B "$BB_OUT/build-rk3576" -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug -DBB_PLATFORM=rk3576 -DBB_BUILD_TESTS=OFF -DBB_BUILD_VISION=OFF
cmake --build "$BB_OUT/build-rk3576" --target bb_hal -j 2
# 结果：成功；compile_commands.json 中平台源码带 -DBB_PLATFORM_ID=3
```

两个目标平台构建的 `libbb_hal.a` 均含 `LinuxPlatform.cpp.o`、`RaspberryPiPlatform.cpp.o`、`Rk3576Platform.cpp.o`。
这是 x86 上对条件编译路径的源码验证，未生成或运行 aarch64 目标二进制。

### 工厂选择与 host 不匹配探针（x86 host 运行）

分别用 `-DBB_PLATFORM_ID=2` / `-DBB_PLATFORM_ID=3` 编译只调用 `PlatformFactory::createPlatform()` 的探针（源码保留在 `$BB_OUT/factory_probe.cpp`），链接对应 `libbb_hal.a`，在 x86 host 上运行：

```text
# BB_PLATFORM_ID=2（raspberry_pi5 条件编译）
compiledPlatform=raspberry_pi5 name=raspberry_pi5 detectedModel="" cameraBackend=unavailable inferenceBackend=none
cameraCapabilityAvailable=0 inferenceCapabilityAvailable=0 rknnSdkAvailable=0 rgaAvailable=0
validateRuntime=ERROR message="RaspberryPiPlatform runtime validation failed: no Raspberry Pi 5 device-tree model found (host is not a Raspberry Pi 5)"

# BB_PLATFORM_ID=3（rk3576 条件编译）
compiledPlatform=rk3576 name=rk3576 detectedModel="" cameraBackend=unavailable inferenceBackend=rknn_unavailable
cameraCapabilityAvailable=0 inferenceCapabilityAvailable=0 rknnSdkAvailable=0 rgaAvailable=0
validateRuntime=ERROR message="Rk3576Platform runtime validation failed: no RK3576 device-tree model or compatible string found (host is not an RK3576)"
```

结果说明：条件编译下工厂选中的后端正确；host 非 Pi 5 / 非 RK3576 时 `validateRuntime()` 返回错误且未声称任何硬件能力可用。探针日志在 `$BB_OUT/logs/probe-*`。

### PlatformTest

`onboard/src/tests/unit/PlatformTest.cpp` 的 7 项 GTest：

1. `PlatformInfoDefaultsAreUnavailable`：默认值（`unavailable` / `none` / 全部 false）。
2. `FactorySelectsCompiledPlatform`：工厂返回的 `compiledPlatform`、`name` 与当前编译平台一致，基础字段非空。
3. `CurrentPlatformInfoMatchesFactory`：`PlatformFactory::currentPlatformInfo()` 与自由函数 `currentPlatformInfo()` 和工厂结果一致。
4. `LinuxX86BuildSelectsLinuxBackend`（x86 构建下运行）：`compiledPlatform == LinuxX86_64`、`name == linux_x86_64`、`cameraBackend == unavailable`、`inferenceBackend == none`、能力全 false、`validateRuntime() == Ok`；`/dev/video*` 未使用，无 device-tree 时 `detectedModel` 为空。
5. `LinuxBackendValidatesOnlyForLinuxX86Build`：直接构造 Linux 后端，仅 x86 构建下校验通过。
6. `RaspberryPiBackendDoesNotClaimUnavailableHardware`：x86 构建中直接构造 Pi 后端，`cameraBackend == unavailable`、能力全 false、`validateRuntime()` 报错并说明不是 Raspberry Pi 5；notes 含编译目标不匹配与未验证说明。
7. `Rk3576BackendDoesNotClaimUnavailableHardware`：x86 构建中直接构造 RK 后端，`inferenceBackend == rknn_unavailable`、能力全 false、`validateRuntime()` 报错；notes 说明不是 RK3576、RKNN/RGA 未检测/未验证。

执行结果（完整 `onboard` 工程 `build-x86`，`BB_PLATFORM=linux_x86_64`，`BB_BUILD_TESTS=ON`、`BB_BUILD_VISION=ON`）：

```bash
cmake --build "$BB_OUT/build-x86" --target unit_PlatformTest -j 2
ctest --test-dir "$BB_OUT/build-x86" -R '^unit_PlatformTest$' --output-on-failure
# 1/1 Test #13: unit_PlatformTest ... Passed; 100% tests passed, 0 tests failed out of 1
"$BB_OUT/build-x86/tests/unit_PlatformTest"
# [  PASSED  ] 7 tests.
```

完整工程目标构建成功；直接运行二进制时 7 项全部通过（0 ms）。

## 未验证项与限制

- **无 Raspberry Pi 5 / RK3576 实板运行**：未在目标硬件上启动、未读取真实 `/proc/device-tree/model`、未检查真实 `/dev/video*`、`/dev/rknpu`、`/dev/rga`、`librknnrt.so`、`librga.so` 的存在分支。
- x86 host 上只验证了 device-tree 缺失、`/dev/video*` 缺失、RKNN/RGA 文件缺失的退化路径与 `validateRuntime()` 拒绝路径；Pi 5 / RK3576 的识别成功分支、`cameraBackend == v4l2` 路径未在本轮执行。
- 相机仅做 glob 计数；未打开设备、未验证 V4L2 驱动/节点对应关系、未取流、未验证相机能力。
- RKNN/RGA 仅做固定路径存在性检查；未加载库、未验证版本/ABI、未运行推理或 RGA，`inferenceCapabilityAvailable` 恒为 false。
- 未做 aarch64 交叉编译、未运行目标架构二进制、未在目标板运行 PlatformTest 或应用入口；本轮目标平台仅完成 x86 上的条件编译与拒绝路径探针。
- 未修改系统、未连接设备；真实相机/推理/控制硬件授权仍由应用层 dry-run 与输出门控决定，本模块不授予。
- 本轮完整工程验证仅构建并运行本模块的 `unit_PlatformTest`；未运行完整工程全部测试或其他模块的测试。
