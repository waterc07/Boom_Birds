#include "mission/tasks/TagObservation.hpp"

#include <cmath>
#include <stdexcept>

namespace boomBirds {

void NadirCamera::validate() const {
    if (width <= 0 || height <= 0 || !std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0 ||
        !(cx >= 0 && cx < width && cy >= 0 && cy < height) || tagId < 0 || tagId >= 587 ||
        !std::isfinite(tagSideM) || !(maxSideErrorM > 0 && maxSideErrorM < tagSideM)) {
        throw std::invalid_argument("invalid rectified nadir camera or tag36h11 geometry");
    }
}

std::optional<TagLandingFixInput> projectNadirTag(const NadirCamera& camera, const TagObservation& observation,
                                                const CapturePose& pose, RuntimeTime now, Duration maxAge) {
    camera.validate();
    if (observation.source != "down" || observation.detector != "april_tag" ||
        observation.family != "tag36h11" || observation.tagId != camera.tagId ||
        observation.stamp.nanoseconds() < 0 || observation.stamp > now || now - observation.stamp > maxAge ||
        pose.stamp != observation.stamp || pose.rangeStamp != observation.stamp ||
        !pose.rangeM || !std::isfinite(*pose.rangeM) || *pose.rangeM <= 0 ||
        !pose.positionEnuM.allFinite() || !std::isfinite(pose.yawEnuRad)) {
        return std::nullopt;
    }
    std::array<Vec2, 4> points;
    Vec2 center = Vec2::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& pixel = observation.corners[i];
        if (!(pixel.x() >= 0 && pixel.x() < camera.width && pixel.y() >= 0 && pixel.y() < camera.height)) {
            return std::nullopt;
        }
        points[i] = *pose.rangeM * Vec2((camera.cy - pixel.y()) / camera.fy, (camera.cx - pixel.x()) / camera.fx);
        center += points[i] / 4;
    }
    // 四角按检测器的图像顺时针顺序。边长与对角线还要和独立测距相符。
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec2 edge = points[(i + 1) % 4] - points[i];
        const Vec2 diagonal = points[(i + 2) % 4] - points[i];
        if (!(edge.x() * diagonal.y() - edge.y() * diagonal.x() < 0) ||
            std::abs(edge.norm() - camera.tagSideM) > camera.maxSideErrorM ||
            std::abs(diagonal.norm() / std::sqrt(2.0) - camera.tagSideM) > camera.maxSideErrorM) {
            return std::nullopt;
        }
    }
    TagLandingFixInput fix;
    fix.stamp = observation.stamp;
    fix.heightM = *pose.rangeM;
    fix.targetEnuM = pose.positionEnuM;
    fix.targetEnuM.head<2>() += Eigen::Rotation2Dd(pose.yawEnuRad) * center;
    fix.targetEnuM.z() -= fix.heightM;
    fix.boardIdentity = observation.family + ":" + std::to_string(camera.tagId);
    if (!fix.targetEnuM.allFinite()) {
        return std::nullopt;
    }
    return fix;
}

}  // namespace boomBirds
