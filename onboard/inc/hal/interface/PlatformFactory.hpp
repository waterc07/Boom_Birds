#pragma once

#include <memory>

#include "config/ProjectConfig.hpp"
#include "hal/common/linux/LinuxPlatform.hpp"
#include "hal/interface/IPlatform.hpp"
#include "hal/raspberry_pi/RaspberryPiPlatform.hpp"
#include "hal/rk3576/Rk3576Platform.hpp"

namespace boomBirds {

/// 平台后端工厂：在编译期由 config::kPlatform（BB_PLATFORM）选择实现，业务模块只依赖 IPlatform。
/// 返回的对象只做只读能力/环境探测，不打开设备、不加载库、不修改系统。
class PlatformFactory {
public:
    PlatformFactory() = delete;

    /// 由编译期平台选择具体实现；调用方无需包含各平台后端头文件。
    [[nodiscard]] static std::unique_ptr<IPlatform> createPlatform() {
        if constexpr (config::kPlatform == config::Platform::RaspberryPi5) {
            return std::make_unique<RaspberryPiPlatform>();
        } else if constexpr (config::kPlatform == config::Platform::Rk3576) {
            return std::make_unique<Rk3576Platform>();
        } else {
            return std::make_unique<LinuxPlatform>();
        }
    }

    /// 构造当前平台后端并返回一次只读探测快照。
    [[nodiscard]] static PlatformInfo currentPlatformInfo() { return createPlatform()->info(); }
};

/// 便捷入口：等价于 PlatformFactory::currentPlatformInfo()。
[[nodiscard]] inline PlatformInfo currentPlatformInfo() { return PlatformFactory::currentPlatformInfo(); }

}  // namespace boomBirds
