#pragma once

#include <filesystem>
#include <stdexcept>

#include "mission/MissionTypes.hpp"

namespace boomBirds {

class MissionConfigError : public std::runtime_error {
public:
    explicit MissionConfigError(const std::string& message) : std::runtime_error(message) {}
};

/// 读取任务 YAML（schema=1）；校验航点数量、有限值、容差/速度/保持时间范围、至少一个航点。
/// 不填充未提供的物理参数；错误包含文件与键路径。
MissionDefinition loadMissionDefinition(const std::filesystem::path& path);

}  // namespace boomBirds
