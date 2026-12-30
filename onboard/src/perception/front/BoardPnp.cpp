#include "perception/front/BoardPnp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace boomBirds::front {

namespace {
constexpr double kMinimumTagEdgePx = 14.0;
constexpr double kMinimumDepthM = 0.05;
constexpr double kMaximumDepthM = 15.0;
constexpr double kMaximumReprojectionErrorPx = 1.5;
}  // namespace

std::optional<BoardPoseSolution> solveBoardPose(int station,
                                                const std::vector<TagCornerDetection>& detections,
                                                const FrontCameraModel& camera) {
    camera.validate();
    const auto ids = boardIds(station);
    std::vector<cv::Point3d> objectPoints;
    std::vector<cv::Point2d> imagePoints;
    std::vector<int> usedIds;
    for (const int id : ids) {
        const TagCornerDetection* selected = nullptr;
        int matches = 0;
        for (const TagCornerDetection& detection : detections) {
            if (detection.id == id) {
                selected = &detection;
                ++matches;
            }
        }
        if (matches != 1 || selected == nullptr) {
            continue;
        }
        for (const Vec2& corner : selected->cornersPx) {
            if (!corner.allFinite()) {
                return std::nullopt;
            }
        }
        double minimumEdge = std::numeric_limits<double>::infinity();
        for (std::size_t index = 0; index < 4; ++index) {
            minimumEdge = std::min(minimumEdge,
                                   (selected->cornersPx[(index + 1U) % 4U] - selected->cornersPx[index]).norm());
        }
        if (!(minimumEdge >= kMinimumTagEdgePx)) {
            continue;
        }
        const std::optional<ArmorTagSpec> spec = tagSpec(id);
        if (!spec.has_value()) {
            continue;
        }
        const auto corners = tagCorners(*spec);
        for (const Vec3& corner : corners) {
            objectPoints.emplace_back(corner.x(), corner.y(), corner.z());
        }
        for (const Vec2& corner : selected->cornersPx) {
            imagePoints.emplace_back(corner.x(), corner.y());
        }
        usedIds.push_back(id);
    }
    if (usedIds.empty()) {
        return std::nullopt;
    }
    cv::Mat intrinsic = cv::Mat::eye(3, 3, CV_64F);
    intrinsic.at<double>(0, 0) = camera.fx;
    intrinsic.at<double>(1, 1) = camera.fy;
    intrinsic.at<double>(0, 2) = camera.cx;
    intrinsic.at<double>(1, 2) = camera.cy;
    cv::Mat rotationVector;
    cv::Mat translationVector;
    bool ok = false;
    try {
        ok = cv::solvePnP(objectPoints, imagePoints, intrinsic, cv::Mat(), rotationVector, translationVector, false,
                          cv::SOLVEPNP_ITERATIVE);
    } catch (const cv::Exception&) {
        return std::nullopt;
    }
    if (!ok || translationVector.rows != 3 || translationVector.cols != 1 ||
        translationVector.type() != CV_64F || !cv::checkRange(translationVector) ||
        rotationVector.rows != 3 || rotationVector.cols != 1 || rotationVector.type() != CV_64F ||
        !cv::checkRange(rotationVector)) {
        return std::nullopt;
    }
    const double translationZ = translationVector.at<double>(2, 0);
    if (!(translationZ >= kMinimumDepthM && translationZ <= kMaximumDepthM)) {
        return std::nullopt;
    }
    cv::Mat rotationMatrix;
    cv::Rodrigues(rotationVector, rotationMatrix);
    if (rotationMatrix.rows != 3 || rotationMatrix.cols != 3 || rotationMatrix.type() != CV_64F ||
        rotationMatrix.at<double>(2, 2) >= 0.0) {
        return std::nullopt;
    }
    double minimumObjectDepth = std::numeric_limits<double>::infinity();
    for (const cv::Point3d& point : objectPoints) {
        minimumObjectDepth = std::min(minimumObjectDepth,
                                      rotationMatrix.at<double>(2, 0) * point.x +
                                          rotationMatrix.at<double>(2, 1) * point.y +
                                          rotationMatrix.at<double>(2, 2) * point.z + translationZ);
    }
    if (!(minimumObjectDepth > 0.0)) {
        return std::nullopt;
    }
    std::vector<cv::Point2d> projected;
    try {
        cv::projectPoints(objectPoints, rotationVector, translationVector, intrinsic, cv::Mat(), projected);
    } catch (const cv::Exception&) {
        return std::nullopt;
    }
    if (projected.size() != imagePoints.size()) {
        return std::nullopt;
    }
    double maximumError = 0.0;
    for (std::size_t index = 0; index < projected.size(); ++index) {
        maximumError = std::max(maximumError,
                                std::hypot(projected[index].x - imagePoints[index].x,
                                           projected[index].y - imagePoints[index].y));
    }
    if (!(maximumError <= kMaximumReprojectionErrorPx)) {
        return std::nullopt;
    }
    Matrix3 rotation;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            rotation(row, column) = rotationMatrix.at<double>(row, column);
        }
    }
    const Vec3 translation{translationVector.at<double>(0, 0), translationVector.at<double>(1, 0), translationZ};
    return BoardPoseSolution{translation, rotation, usedIds, maximumError};
}

}  // namespace boomBirds::front
