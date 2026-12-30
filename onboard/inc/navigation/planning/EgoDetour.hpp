#pragma once

#include "navigation/planning/AvoidanceSupervisor.hpp"

namespace boomBirds::navigation {

// 加载本地受信任的 ego/astar.so。同步调用只用于手动时钟的仿真和回放。
DetourPlanner loadEgoDetourPlanner(const std::string& libraryPath);

}  // namespace boomBirds::navigation
