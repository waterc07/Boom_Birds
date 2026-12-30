#pragma once

#include <cstdint>
#include <string_view>

namespace boomBirds::front {

/// 27UC 队伍/阵营。几何镜像只由显式 Team 参数决定，不使用全局可变 TEAM。
enum class Team : std::uint8_t { Blue = 0, Red = 1 };

[[nodiscard]] const char* toString(Team team) noexcept;
/// 只接受精确的 "blue"/"red"；其他字符串抛 std::invalid_argument。
[[nodiscard]] Team teamFromString(std::string_view text);

}  // namespace boomBirds::front
