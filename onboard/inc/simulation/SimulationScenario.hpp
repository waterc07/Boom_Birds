#pragma once

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "simulation/SimulationTypes.hpp"

namespace boomBirds {

/// 仿真场景 YAML 加载/校验错误。message 包含来源文件与出错键路径。
class SimulationScenarioError : public std::runtime_error {
public:
    explicit SimulationScenarioError(const std::string& message) : std::runtime_error(message) {}
};

/// 仿真场景：SimulationConfig 的可覆盖项 + 世界轴对齐盒体（地面高度已写入 simulation.groundHeightM）。
/// 仅用于仿真入口；正式业务模块不得依赖本类型。
struct SimulationScenario {
    SimulationConfig simulation;
    std::vector<AxisAlignedBox> boxes;
    std::optional<Vec3> groundTagEnuM;
};

/// 读取仿真场景 YAML（schema=1）。未给出的字段沿用 SimulationConfig 默认值；
/// world 缺省为地面 0、无盒体。校验有限值、盒体尺寸 >0、非负时长/噪声参数、丢包概率 [0,1]；
/// 拒绝重复键、未知键与类型错误。
[[nodiscard]] SimulationScenario loadSimulationScenario(const std::filesystem::path& path);

}  // namespace boomBirds
