#include "navigation/mapping/MappingTypes.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace boomBirds::navigation {

const char* toString(MappingError error) {
    switch (error) {
        case MappingError::None: return "none";
        case MappingError::NonFiniteTime: return "non_finite_time";
        case MappingError::NonMonotonicTime: return "non_monotonic_time";
        case MappingError::NonFinitePosition: return "non_finite_position";
        case MappingError::NonFiniteYaw: return "non_finite_yaw";
        case MappingError::NonFiniteCloudPoint: return "non_finite_cloud_point";
        case MappingError::NonFiniteMotion: return "non_finite_motion";
        case MappingError::CoordinateOutOfRange: return "coordinate_out_of_range";
        case MappingError::BoundarySizeMismatch: return "boundary_size_mismatch";
        case MappingError::CapacityExceeded: return "capacity_exceeded";
        case MappingError::InvalidConfiguration: return "invalid_configuration";
        case MappingError::InvalidRotation: return "invalid_rotation";
        case MappingError::InvalidDepthFrame: return "invalid_depth_frame";
        case MappingError::InvalidZoneMask: return "invalid_zone_mask";
        case MappingError::UnsupportedEncoding: return "unsupported_encoding";
        case MappingError::NoValidMeasurement: return "no_valid_measurement";
    }
    return "unknown";
}

double distanceToSegment(const Vec2& pointEnuM, const Vec2& segmentStartEnuM,
                         const Vec2& segmentEndEnuM) {
    if (!pointEnuM.allFinite() || !segmentStartEnuM.allFinite() || !segmentEndEnuM.allFinite()) {
        throw std::invalid_argument("distanceToSegment: coordinates must be finite");
    }
    const Vec2 delta = segmentEndEnuM - segmentStartEnuM;
    // 与旧 nearestPoint 一致：零长线段用 1e-8 防止除零，投影参数夹到 [0,1]。
    const double denominator = std::max(1.0e-8, delta.squaredNorm());
    const double scale = std::clamp((pointEnuM - segmentStartEnuM).dot(delta) / denominator, 0.0, 1.0);
    const Vec2 closest = segmentStartEnuM + scale * delta;
    return (pointEnuM - closest).norm();
}

std::vector<double> nearestPointDistances(const std::vector<Vec2>& pointsEnuM,
                                          const Vec2& segmentStartEnuM,
                                          const Vec2& segmentEndEnuM) {
    if (!segmentStartEnuM.allFinite() || !segmentEndEnuM.allFinite()) {
        throw std::invalid_argument("nearestPointDistances: segment endpoints must be finite");
    }
    const Vec2 delta = segmentEndEnuM - segmentStartEnuM;
    const double denominator = std::max(1.0e-8, delta.squaredNorm());
    std::vector<double> distances;
    distances.reserve(pointsEnuM.size());
    for (const Vec2& point : pointsEnuM) {
        if (!point.allFinite()) {
            throw std::invalid_argument("nearestPointDistances: points must be finite");
        }
        const double scale = std::clamp((point - segmentStartEnuM).dot(delta) / denominator, 0.0, 1.0);
        const Vec2 closest = segmentStartEnuM + scale * delta;
        distances.push_back((point - closest).norm());
    }
    return distances;
}

}  // namespace boomBirds::navigation
