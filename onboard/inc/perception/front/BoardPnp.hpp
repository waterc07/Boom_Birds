#pragma once

#include <array>
#include <optional>
#include <vector>

#include "perception/front/ArmorGeometry.hpp"
#include "perception/front/FrontGeometry.hpp"

namespace boomBirds::front {

/// 单个 A12 码的像素角点（左上、右上、右下、左下，与旧 TagDecoder/plates.tagCorners 同序）。
struct TagCornerDetection {
    int id{-1};
    std::array<Vec2, 4> cornersPx{};
};

struct BoardPoseSolution {
    Vec3 translationM{Vec3::Zero()};  ///< 板阵坐标 -> 相机光学坐标的平移（旧 plates.solve 的 tv）
    Matrix3 rotation{Matrix3::Identity()};  ///< 板阵坐标 -> 相机光学坐标的旋转
    std::vector<int> usedIds;
    double maxReprojectionErrorPx{0.0};
};

/// 旧 flight/perception/rmuc2027_plates.solve 的 C++ 端口：按机位 ID 白名单收集唯一出现的码，
/// 以显式相机内参 + 板内角点做 cv::solvePnP(SOLVEPNP_ITERATIVE)，并复核：
/// 每码最小边 >=14 px、tv.z ∈ [0.05,15] m、R(2,2)<0、全部码角点位于相机前方、最大重投影误差 <=1.5 px。
/// 相机/站位非法抛 std::invalid_argument；图像观测不足/重复/几何不合格返回 nullopt（不伪造位姿）。
/// 未建模镜头畸变：输入图像必须已按同一内参模型校正（与旧实现一致）；真实相机需另行验证畸变/标定。
[[nodiscard]] std::optional<BoardPoseSolution> solveBoardPose(int station,
                                                              const std::vector<TagCornerDetection>& detections,
                                                              const FrontCameraModel& camera);

}  // namespace boomBirds::front
