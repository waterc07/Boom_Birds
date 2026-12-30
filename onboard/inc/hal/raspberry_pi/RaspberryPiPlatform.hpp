#pragma once

#include "hal/interface/IPlatform.hpp"

namespace boomBirds {

/// Raspberry Pi 5 平台后端（编译期目标：config::Platform::RaspberryPi5）。
/// 只读探测 device-tree model 与 /dev/video* 节点是否存在：
/// - 仅当本二进制按 raspberry_pi5 编译且检测到 Raspberry Pi 5 时，cameraBackend 才为 "v4l2"；
/// - 相机能力以 /dev/video* glob 计数为据，不打开设备、不验证取流；
/// - 推理后端固定 "none"（不集成任何推理引擎）。
class RaspberryPiPlatform final : public IPlatform {
public:
    RaspberryPiPlatform();

    [[nodiscard]] PlatformInfo info() const override;
    [[nodiscard]] Status validateRuntime() const override;

private:
    PlatformInfo info_;
    bool hostIsRaspberryPi5_{false};
};

}  // namespace boomBirds
