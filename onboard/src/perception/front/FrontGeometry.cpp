#include "perception/front/FrontGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace boomBirds::front {

namespace {
constexpr double kMinEdgeDepthM = 0.05;
constexpr double kMinNormalNorm = 1.0e-6;
}  // namespace

void FrontCameraModel::validate() const {
    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy)) {
        throw std::invalid_argument("front camera intrinsics must be finite");
    }
    if (!(fx > 0.0) || !(fy > 0.0)) {
        throw std::invalid_argument("front camera fx/fy must be positive");
    }
    if (width == 0 || height == 0) {
        throw std::invalid_argument("front camera width/height must be positive");
    }
    if (!(cx >= 0.0 && cx < static_cast<double>(width) && cy >= 0.0 && cy < static_cast<double>(height))) {
        throw std::invalid_argument("front camera principal point must lie inside the image");
    }
}

bool FrontCameraModel::isValid() const noexcept {
    try {
        validate();
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool RigidPose::isFinite() const noexcept {
    return positionM.allFinite() && std::isfinite(yawRad) && std::isfinite(pitchRad) && std::isfinite(rollRad);
}

Matrix3 rotationFromYawPitchRoll(double yawRad, double pitchRad, double rollRad) noexcept {
    const Eigen::AngleAxisd yaw{yawRad, Vec3::UnitZ()};
    const Eigen::AngleAxisd pitch{pitchRad, Vec3::UnitY()};
    const Eigen::AngleAxisd roll{rollRad, Vec3::UnitX()};
    return (yaw * pitch * roll).toRotationMatrix();
}

Matrix3 RigidPose::rotation() const noexcept {
    return rotationFromYawPitchRoll(yawRad, pitchRad, rollRad);
}

Vec3 bodyToWorld(const RigidPose& pose, const Vec3& bodyM) noexcept {
    return pose.rotation() * bodyM + pose.positionM;
}

Vec3 worldToBody(const RigidPose& pose, const Vec3& worldM) noexcept {
    return pose.rotation().transpose() * (worldM - pose.positionM);
}

Vec3 worldToBodyWithLever(const RigidPose& pose, const Vec3& worldM, const Vec3& leverM) noexcept {
    return worldToBody(pose, worldM) - leverM;
}

Vec3 bodyRayFromPixel(const FrontCameraModel& camera, const Vec2& pixel, double principalOffsetPx) {
    camera.validate();
    if (!pixel.allFinite() || !std::isfinite(principalOffsetPx)) {
        throw std::invalid_argument("pixelToRay inputs must be finite");
    }
    const Vec3 ray{1.0, (camera.cx - principalOffsetPx - pixel.x()) / camera.fx,
                   (camera.cy - principalOffsetPx - pixel.y()) / camera.fy};
    return ray.normalized();
}

std::optional<Vec2> projectBodyPoint(const FrontCameraModel& camera, const Vec3& bodyM) {
    camera.validate();
    if (!bodyM.allFinite() || !(bodyM.x() > 0.0)) {
        return std::nullopt;
    }
    return Vec2{camera.cx - camera.fx * bodyM.y() / bodyM.x(),
                camera.cy - camera.fy * bodyM.z() / bodyM.x()};
}

std::optional<FrontPointProjection> projectWorldPoint(const FrontCameraModel& camera, const RigidPose& pose,
                                                      const Vec3& worldM, const Vec3& leverM) {
    camera.validate();
    if (!pose.isFinite() || !worldM.allFinite() || !leverM.allFinite()) {
        return std::nullopt;
    }
    const Vec3 body = worldToBodyWithLever(pose, worldM, leverM);
    if (!(body.x() > 0.0)) {
        return std::nullopt;
    }
    const Vec2 pixel{camera.cx - camera.fx * body.y() / body.x(),
                     camera.cy - camera.fy * body.z() / body.x()};
    return FrontPointProjection{pixel, body, body.x()};
}

FrontEdgeProjection projectEdgeSample(const FrontCameraModel& camera, const RigidPose& pose,
                                      const Vec3& worldM, const Vec3& worldDirection,
                                      const Vec3& leverM, double minimumDepthM) {
    camera.validate();
    if (!pose.isFinite() || !worldM.allFinite() || !worldDirection.allFinite() || !leverM.allFinite() ||
        !std::isfinite(minimumDepthM)) {
        throw std::invalid_argument("front edge projection inputs must be finite");
    }
    const Matrix3 rotation = pose.rotation();
    const Vec3 delta = worldM - pose.positionM;
    const Vec3 body = rotation.transpose() * delta - leverM;
    const double rawDepth = body.x();
    const double depth = std::max(rawDepth, minimumDepthM > 0.0 ? minimumDepthM : kMinEdgeDepthM);
    const Eigen::Vector2d slope{body.y() / depth, body.z() / depth};
    const Vec2 pixel{camera.cx - camera.fx * slope.x(), camera.cy - camera.fy * slope.y()};

    Eigen::Matrix<double, 2, 3> pixelJacobian;
    pixelJacobian.row(0) = (camera.fx / depth) *
        (rotation.col(1).transpose() - slope.x() * rotation.col(0).transpose());
    pixelJacobian.row(1) = (camera.fy / depth) *
        (rotation.col(2).transpose() - slope.y() * rotation.col(0).transpose());

    const Vec2 tangent = -(pixelJacobian * worldDirection);
    const double tangentNorm = tangent.norm();
    const Vec2 rawNormal{-tangent.y(), tangent.x()};
    const double normalNorm = std::max(tangentNorm, kMinNormalNorm);
    const Vec2 normal = rawNormal / normalNorm;

    const Eigen::Matrix<double, 1, 3> positionJacobian = normal.transpose() * pixelJacobian;
    const double yawJacobian = positionJacobian.y() * delta.x() - positionJacobian.x() * delta.y();
    Eigen::Matrix<double, 1, 4> jacobian;
    jacobian << positionJacobian, yawJacobian;
    return FrontEdgeProjection{pixel, normal, jacobian, rawDepth, depth, tangentNorm};
}

Eigen::Matrix<double, 1, 6> tiltJacobian(const Vec3& worldM,
                                         const Eigen::Matrix<double, 1, 4>& jacobian,
                                         const RigidPose& pose) {
    if (!worldM.allFinite() || !jacobian.allFinite() || !pose.isFinite()) {
        throw std::invalid_argument("tiltJacobian inputs must be finite");
    }
    const Vec3 tangent = (worldM - pose.positionM).cross(jacobian.head<3>().transpose());
    const double pitch = tangent.dot(Vec3{-std::sin(pose.yawRad), std::cos(pose.yawRad), 0.0});
    const Matrix3 rotation = pose.rotation();
    const double roll = tangent.dot(rotation.col(0));
    Eigen::Matrix<double, 1, 6> result;
    result.head<4>() = jacobian;
    result(0, 4) = pitch;
    result(0, 5) = roll;
    return result;
}

}  // namespace boomBirds::front
