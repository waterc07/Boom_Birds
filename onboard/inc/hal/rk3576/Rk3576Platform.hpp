#pragma once

#include "hal/interface/IPlatform.hpp"

namespace boomBirds {

/// RK3576 平台后端（编译期目标：config::Platform::Rk3576）。
/// 只读探测 device-tree model/compatible、/dev/rknpu*、/dev/rga 与若干已知库路径的存在性：
/// - 不假设 RKNN/RGA 已安装；未检测到或未集成时能力为 false 且 notes 明确说明；
/// - 本版本未集成 RKNN 推理或 RGA 加速后端，inferenceCapabilityAvailable 恒为 false；
/// - 不打开设备、不加载动态库、不修改系统。
class Rk3576Platform final : public IPlatform {
public:
    Rk3576Platform();

    [[nodiscard]] PlatformInfo info() const override;
    [[nodiscard]] Status validateRuntime() const override;

private:
    PlatformInfo info_;
    bool hostIsRk3576_{false};
};

}  // namespace boomBirds
