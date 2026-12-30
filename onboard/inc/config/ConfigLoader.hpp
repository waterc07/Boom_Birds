#pragma once

#include <filesystem>
#include <stdexcept>
#include <string>

#include "config/ApplicationConfig.hpp"

namespace boomBirds::config {

/// 配置加载/校验错误。message 必须包含出错参数键与来源文件，不得回退为静默默认值。
class ConfigError : public std::runtime_error {
public:
    explicit ConfigError(const std::string& message) : std::runtime_error(message) {}
};

/// 解析应用配置并绑定 CLI 所在应用的运行模式。
/// 校验范围：模式与输出授权一致、真实输出硬件准入门槛、必填标定与来源、
/// 时间阈值/队列容量/控制参数合法性；错误包含键路径和文件路径。
/// missionOverride 非空时相对当前工作目录解析，只作用于本次加载。
ApplicationConfig loadApplicationConfig(const std::filesystem::path& path, ApplicationMode expectedMode,
                                        const std::filesystem::path& missionOverride = {});

/// 解析独立标定文件并填充 sensor.tofMount。要求 offset 有限、版本非空、provenance 合法。
void loadCalibration(ApplicationConfig& config, const std::filesystem::path& path);

/// 仅用于显式 --environment sitl|sih 的 test-only MAVROS 输出校验（OnboardDriver 在把 authorization
/// 设为 TestOnlySitl/TestOnlySih 后调用）。要求 mode=onboard、hardware_verified=false、
/// allowRealOutput=false、标定 provenance != measured，并保留与 real_hardware 相同的预流/回读/
/// Guard/时间窗口/速度安全门；违反任一项抛 ConfigError（fail-closed）。
void validateTestOnlyMavrosConfig(const ApplicationConfig& config);

}  // namespace boomBirds::config
