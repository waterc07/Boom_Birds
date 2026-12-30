#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string_view>

#include "common/types/Geometry.hpp"

namespace boomBirds::front {

/// 前视/下视独立针孔相机模型。所有字段必须由调用方显式提供；本模块没有默认内参。
/// 旧实现中的 FOCAL=365.323744、CENTER=(325.498234,243.068563) 等是项目历史常量/开发假设，
/// 不是实测标定；接入真实相机时必须从标定文件读取并记录 provenance。
struct FrontCameraModel {
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    std::uint32_t width{0};
    std::uint32_t height{0};

    /// fx/fy>0、主点在图像内、宽高>0 且全部有限；否则抛 std::invalid_argument。
    void validate() const;
    [[nodiscard]] bool isValid() const noexcept;
};

/// 名义 ZYX 欧拉角（yaw 绕 Z、pitch 绕 Y、roll 绕 X），与旧脚本 Rotation.from_euler("ZYX", [yaw,pitch,roll]) 相同：
/// R = Rz(yaw) * Ry(pitch) * Rx(roll)。位置单位米。
struct RigidPose {
    Vec3 positionM{Vec3::Zero()};
    double yawRad{0.0};
    double pitchRad{0.0};
    double rollRad{0.0};

    [[nodiscard]] Matrix3 rotation() const noexcept;
    [[nodiscard]] bool isFinite() const noexcept;
};

[[nodiscard]] Matrix3 rotationFromYawPitchRoll(double yawRad, double pitchRad, double rollRad) noexcept;

/// 体 FLU 坐标 -> 世界 ENU：world = R * body + position。
[[nodiscard]] Vec3 bodyToWorld(const RigidPose& pose, const Vec3& bodyM) noexcept;
/// 世界 ENU -> 体 FLU：body = R^T * (world - position)。
[[nodiscard]] Vec3 worldToBody(const RigidPose& pose, const Vec3& worldM) noexcept;

struct FrontPointProjection {
    Vec2 pixel{};       ///< 连续像素坐标（像素中心在整数坐标；不额外加 0.5）
    Vec3 bodyM{};       ///< 相对机体的体 FLU（已减 lever）
    double depthM{0.0}; ///< 体前向 x（米），仅当 >0 时有效
};

/// 世界点 -> 前视像素。点必须在相机前方（body.x>0）；非有限/非法相机/背向返回 nullopt。
/// 公式与旧 edge_fit.project 的像素部分一致：u = cx - fx*body.y/body.x, v = cy - fy*body.z/body.x。
[[nodiscard]] std::optional<FrontPointProjection> projectWorldPoint(const FrontCameraModel& camera, const RigidPose& pose,
                                                                    const Vec3& worldM, const Vec3& leverM);

/// 世界点 -> 体坐标，不做前向拒绝（用于边缘投影中的 max(depth, .05) 语义）。
[[nodiscard]] Vec3 worldToBodyWithLever(const RigidPose& pose, const Vec3& worldM, const Vec3& leverM) noexcept;

struct FrontEdgeProjection {
    Vec2 pixel{};                       ///< 线段采样点像素
    Vec2 normal{};                      ///< 图像边缘法向（由投影切线旋转 90 度并归一并）
    Eigen::Matrix<double, 1, 4> jacobian{};  ///< 沿法向的约束 Jacobian：d(normal·pixel)/d(x,y,z,yaw)
    double depthM{0.0};                 ///< 旧 project 返回的原始 body.x（不截断；用于可见性 z 检查）
    double clampedDepthM{0.0};          ///< 实际用于投影的 max(body.x, .05)
    double tangentNorm{0.0};            ///< 投影切线的未归一化长度（旧 norm）
};

/// 旧 edge_fit.project 的单采样点 C++ 规格：以显式相机与柱状杠杆计算像素、边缘法向、约束 Jacobian。
/// 保留旧实现的 body.x 下限 .05、normal 归一化下限 1e-6 与原始 depth 返回值。
[[nodiscard]] FrontEdgeProjection projectEdgeSample(const FrontCameraModel& camera, const RigidPose& pose,
                                                    const Vec3& worldM, const Vec3& worldDirection,
                                                    const Vec3& leverM, double minimumDepthM = 0.05);

/// 旧 edge_fit.tiltJacobian 的单采样点版本：在 4 列 Jacobian 后追加 pitch/roll 两列（共 6 列）。
[[nodiscard]] Eigen::Matrix<double, 1, 6> tiltJacobian(const Vec3& worldM,
                                                       const Eigen::Matrix<double, 1, 4>& jacobian,
                                                       const RigidPose& pose);

/// 体 FLU 射线 -> 像素（不检查前向）；u=cx-fx*y/x, v=cy-fy*z/x。
[[nodiscard]] std::optional<Vec2> projectBodyPoint(const FrontCameraModel& camera, const Vec3& bodyM);

/// 像素 -> 体 FLU 单位视线（反投影）：x=1, y=((cx-offset)-u)/fx, z=((cy-offset)-v)/fy 后归一化。
/// principalOffsetPx 为旧像素中心偏移（0 为常规；旧 radar 半像素约定传 0.5）；不检查像素是否在图像内。
[[nodiscard]] Vec3 bodyRayFromPixel(const FrontCameraModel& camera, const Vec2& pixel, double principalOffsetPx = 0.0);

}  // namespace boomBirds::front
