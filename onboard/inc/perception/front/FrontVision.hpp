#pragma once

// 前视传统视觉/几何公共入口（仅 bb_vision_core；不依赖 yaml-cpp 或 ROS）。
// 迁移范围与硬件/模型边界见同目录 README.md。
#include "perception/front/ArmorGeometry.hpp"
#include "perception/front/BoardPnp.hpp"
#include "perception/front/FrontGeometry.hpp"
#include "perception/front/FrontTeam.hpp"
#include "perception/front/PanelAppearance.hpp"
#include "perception/front/RadarBoardGeometry.hpp"
#include "perception/front/RadarDetector.hpp"
#include "perception/front/RadarPose.hpp"
#include "perception/front/RadarTypes.hpp"
