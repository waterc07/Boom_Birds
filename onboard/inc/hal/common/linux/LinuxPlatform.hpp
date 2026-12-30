#pragma once

#include "hal/interface/IPlatform.hpp"

namespace boomBirds {

/// Linux x86_64 开发/仿真平台后端。
/// 不提供相机或推理硬件能力：cameraBackend 固定为 "unavailable"，inferenceBackend 固定为 "none"。
class LinuxPlatform final : public IPlatform {
public:
    LinuxPlatform();

    [[nodiscard]] PlatformInfo info() const override;
    [[nodiscard]] Status validateRuntime() const override;

private:
    PlatformInfo info_;
};

}  // namespace boomBirds
