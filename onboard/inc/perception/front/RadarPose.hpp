#pragma once

#include <optional>

#include "perception/front/FrontGeometry.hpp"
#include "perception/front/RadarBoardGeometry.hpp"
#include "perception/front/RadarTypes.hpp"

namespace boomBirds::front {

struct RadarPoseEstimate {
    Vec3 bodyPositionM{Vec3::Zero()};
    double rmsPx{0.0};
};

struct RadarHorizontalEstimate {
    Vec2 bodyXyM{Vec2::Zero()};
    double rmsPx{0.0};
};

/// 旧 radar.project：把七点从板面模型投影到 640x480 前视像素。
/// 保留旧实现的半像素约定：u = (cx - 0.5) - fx*body.y/body.x，v = (cy - 0.5) - fy*body.z/body.x。
/// 条件：相机位于板前（(eye-center)·normal > 0）、所有点 body.x >= 0.3；否则 nullopt。
[[nodiscard]] std::optional<std::array<Vec2, 7>> projectRadarDots(const RadarBoard& board, const RigidPose& pose,
                                                                  const Vec3& leverM, const FrontCameraModel& camera);

/// 旧 radar.residual：七点重投影 RMS（像素）；投影失败返回 +inf。
[[nodiscard]] double radarResidual(const RadarBoard& board, const RadarObservation& observation, const RigidPose& pose,
                                   const Vec3& leverM, const FrontCameraModel& camera);

/// 旧 radar.position3d：给定曝光姿态、杠杆和七点像素，不用位置先验，最小二乘求机体 XYZ。
/// 输入 span>=55 px、姿态/杠杆有限、相机显式；视线法平面法矩阵最小特征值须 >= .012；
/// 要求相机在板前 0.58 倍视距以上且重投影 RMS < .95 px；否则 nullopt。
[[nodiscard]] std::optional<RadarPoseEstimate> radarPosition3d(const RadarBoard& board,
                                                               const RadarObservation& observation,
                                                               double yawRad, double pitchRad, double rollRad,
                                                               const Vec3& leverM,
                                                               const FrontCameraModel& camera);

/// 旧 radar.position：保留水平定位接口；高度用 priorPose.z，重投影 must < .95 px。
[[nodiscard]] std::optional<RadarHorizontalEstimate> radarPosition(const RadarBoard& board,
                                                                   const RadarObservation& observation,
                                                                   const RigidPose& priorPose, const Vec3& leverM,
                                                                   const FrontCameraModel& camera);

}  // namespace boomBirds::front
