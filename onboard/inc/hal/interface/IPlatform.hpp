#pragma once

#include <string>
#include <vector>

#include "common/types/Status.hpp"
#include "config/ProjectConfig.hpp"

namespace boomBirds {

/// 平台能力与运行环境的只读快照。
/// 各平台后端在构造时探测并填充；探测只读文件/节点元数据，不打开设备、不加载动态库、不修改系统。
struct PlatformInfo {
    /// 编译期目标平台（由 BB_PLATFORM 决定）。
    config::Platform compiledPlatform{config::Platform::LinuxX86_64};
    /// 后端目标平台名：linux_x86_64 / raspberry_pi5 / rk3576，与 config::platformName() 一致。
    std::string name;
    /// /proc/device-tree/model 或 /sys/firmware/devicetree/base/model 的内容（去除 NUL）；不可用时为空串。
    std::string detectedModel;
    /// 相机后端标识："v4l2"（仅按 raspberry_pi5 编译且检测到 Raspberry Pi 5 时）或 "unavailable"。
    std::string cameraBackend{"unavailable"};
    /// 推理后端标识："none"（linux_x86_64 / raspberry_pi5）或 "rknn_unavailable"（rk3576）。
    std::string inferenceBackend{"none"};
    /// 是否有可供后端使用的相机设备节点（当前仅 Pi 的 /dev/video* glob 结果）；不代表采集已验证。
    bool cameraCapabilityAvailable{false};
    /// 当前构建是否已集成并验证推理后端；本版本所有平台均为 false。
    bool inferenceCapabilityAvailable{false};
    /// 是否只读探测到 RKNN SDK 库文件；不代表已集成或验证推理能力。
    bool rknnSdkAvailable{false};
    /// 是否只读探测到 RGA 设备节点与库文件；不代表已集成或验证 RGA 加速。
    bool rgaAvailable{false};
    /// 探测依据、未集成/未验证项与限制说明；用于人工诊断，不作为机器判定接口。
    std::vector<std::string> notes;
};

/// 平台抽象接口。业务模块只依赖本接口（及 PlatformFactory），不得散落平台宏。
/// 实现只做能力/环境探测：不打开设备、不加载库、不修改系统；validateRuntime 以 Status 报告不匹配而非崩溃。
class IPlatform {
public:
    virtual ~IPlatform() = default;

    [[nodiscard]] virtual PlatformInfo info() const = 0;

    /// 校验当前二进制与运行环境是否匹配后端目标平台。
    /// 返回 Ok 仅表示平台身份匹配，不代表相机/推理/RGA 能力已可用或已验收。
    [[nodiscard]] virtual Status validateRuntime() const = 0;
};

}  // namespace boomBirds
