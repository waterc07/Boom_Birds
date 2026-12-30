#include "perception/front/RadarPose.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include <Eigen/Eigenvalues>

namespace boomBirds::front {

namespace {
constexpr double kRadarMinRangeM = 0.3;
constexpr double kRadarMinSpanPx = 55.0;
constexpr double kRadarMinNormalEigenvalue = 0.012;
constexpr double kRadarViewCosine = 0.58;
constexpr double kRadarMaxRmsPx = 0.95;
constexpr double kRadarHalfPixel = 0.5;
}  // namespace

std::optional<std::array<Vec2, 7>> projectRadarDots(const RadarBoard& board, const RigidPose& pose,
                                                    const Vec3& leverM, const FrontCameraModel& camera) {
    camera.validate();
    if (!pose.isFinite() || !leverM.allFinite()) {
        return std::nullopt;
    }
    const Matrix3 rotation = pose.rotation();
    const Vec3 eye = pose.positionM + rotation * leverM;
    if ((eye - board.centerM).dot(board.normal) <= 0.0) {
        return std::nullopt;
    }
    const auto world = board.worldDots();
    std::array<Vec2, 7> pixels{};
    double minimumDepth = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < world.size(); ++index) {
        const Vec3 body = rotation.transpose() * (world[index] - eye);
        minimumDepth = std::min(minimumDepth, body.x());
        if (!(body.x() > 0.0)) {
            return std::nullopt;
        }
        pixels[index] = Vec2{camera.cx - kRadarHalfPixel - camera.fx * body.y() / body.x(),
                             camera.cy - kRadarHalfPixel - camera.fy * body.z() / body.x()};
    }
    if (!(minimumDepth >= kRadarMinRangeM)) {
        return std::nullopt;
    }
    return pixels;
}

double radarResidual(const RadarBoard& board, const RadarObservation& observation, const RigidPose& pose,
                     const Vec3& leverM, const FrontCameraModel& camera) {
    camera.validate();
    const auto projected = projectRadarDots(board, pose, leverM, camera);
    if (!projected.has_value()) {
        return std::numeric_limits<double>::infinity();
    }
    double sumSquared = 0.0;
    for (std::size_t index = 0; index < observation.pixels.size(); ++index) {
        sumSquared += (projected->at(index) - observation.pixels[index]).squaredNorm();
    }
    return std::sqrt(sumSquared / static_cast<double>(observation.pixels.size()));
}

std::optional<RadarPoseEstimate> radarPosition3d(const RadarBoard& board, const RadarObservation& observation,
                                                 double yawRad, double pitchRad, double rollRad,
                                                 const Vec3& leverM, const FrontCameraModel& camera) {
    camera.validate();
    if (!(observation.span >= kRadarMinSpanPx) || !std::isfinite(yawRad) || !std::isfinite(pitchRad) ||
        !std::isfinite(rollRad) || !leverM.allFinite()) {
        return std::nullopt;
    }
    for (const Vec2& pixel : observation.pixels) {
        if (!pixel.allFinite()) {
            return std::nullopt;
        }
    }
    const Matrix3 rotation = rotationFromYawPitchRoll(yawRad, pitchRad, rollRad);
    const auto world = board.worldDots();
    Matrix3 normal = Matrix3::Zero();
    Eigen::Vector3d rightHandSide = Eigen::Vector3d::Zero();
    for (std::size_t index = 0; index < world.size(); ++index) {
        const Vec3 bodyRay{camera.fx, camera.cx - kRadarHalfPixel - observation.pixels[index].x(),
                           camera.cy - kRadarHalfPixel - observation.pixels[index].y()};
        const Vec3 ray = (rotation * bodyRay.normalized()).normalized();
        const Matrix3 plane = Matrix3::Identity() - ray * ray.transpose();
        normal += plane;
        rightHandSide += plane * world[index];
    }
    const Eigen::SelfAdjointEigenSolver<Matrix3> solver(normal);
    if (!(solver.info() == Eigen::Success) || !(solver.eigenvalues()(0) >= kRadarMinNormalEigenvalue)) {
        return std::nullopt;
    }
    const Vec3 eye = normal.ldlt().solve(rightHandSide);
    if (!eye.allFinite()) {
        return std::nullopt;
    }
    const Vec3 view = eye - board.centerM;
    if (!(view.dot(board.normal) >= kRadarViewCosine * view.norm())) {
        return std::nullopt;
    }
    const Vec3 xyz = eye - rotation * leverM;
    const RigidPose pose{xyz, yawRad, pitchRad, rollRad};
    const double rms = radarResidual(board, observation, pose, leverM, camera);
    if (!(rms < kRadarMaxRmsPx)) {
        return std::nullopt;
    }
    return RadarPoseEstimate{xyz, rms};
}

std::optional<RadarHorizontalEstimate> radarPosition(const RadarBoard& board, const RadarObservation& observation,
                                                     const RigidPose& priorPose, const Vec3& leverM,
                                                     const FrontCameraModel& camera) {
    if (!priorPose.isFinite() || !leverM.allFinite()) {
        return std::nullopt;
    }
    const auto solution = radarPosition3d(board, observation, priorPose.yawRad, priorPose.pitchRad, priorPose.rollRad,
                                          leverM, camera);
    if (!solution.has_value()) {
        return std::nullopt;
    }
    const RigidPose horizontalPose{Vec3{solution->bodyPositionM.x(), solution->bodyPositionM.y(), priorPose.positionM.z()},
                                   priorPose.yawRad, priorPose.pitchRad, priorPose.rollRad};
    const double rms = radarResidual(board, observation, horizontalPose, leverM, camera);
    if (!(rms < kRadarMaxRmsPx)) {
        return std::nullopt;
    }
    return RadarHorizontalEstimate{Vec2{solution->bodyPositionM.x(), solution->bodyPositionM.y()}, rms};
}

}  // namespace boomBirds::front
