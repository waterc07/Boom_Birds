#pragma once

#include <cstdint>

namespace boomBirds {

/// 可选模块的运行状态。故障不得在运行期被隐式解释为“测试关闭”。
enum class ModuleState : std::uint8_t {
    DisabledByConfig = 0,  ///< 仅在配置中显式关闭。
    NotInitialized = 1,
    Ok = 2,
    Fault = 3,
    Stale = 4,
};

[[nodiscard]] inline const char* toString(ModuleState state) {
    switch (state) {
        case ModuleState::DisabledByConfig: return "disabled_by_config";
        case ModuleState::NotInitialized: return "not_initialized";
        case ModuleState::Ok: return "ok";
        case ModuleState::Fault: return "fault";
        case ModuleState::Stale: return "stale";
    }
    return "unknown";
}

}  // namespace boomBirds
