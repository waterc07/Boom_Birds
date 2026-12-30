#include "navigation/mapping/TofEchoProjection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds::navigation {
namespace {

constexpr double kMinRayLengthM = 1.0 - 1.0e-6;
constexpr double kHeightBandHalfThicknessM = 0.165;
constexpr double kHeadingLaneHalfWidthM = 0.14;
constexpr double kDockingLaneHalfWidthM = 0.116;
constexpr double kDockingSpeedThresholdMps = 0.8;
constexpr double kLaneWidthBaseM = 0.14;
constexpr double kLaneWidthExtraM = 0.05;
constexpr double kLaneWidthSpeedSpanMps = 1.4;
constexpr double kMinTargetLengthM = 0.01;
constexpr double kMinVelocityForPathMps = 0.35;
constexpr double kVelocityStopSpanGainS = 0.25;
constexpr double kBrakeDecelerationMps2 = 7.2;
constexpr double kVelocityStopMarginM = 0.28;
constexpr double kInactiveDepthThreshold = 65535.0;
constexpr double kRotationTolerance = 1.0e-5;

bool rotationUsable(const Matrix3& rotation) {
    if (!rotation.allFinite()) {
        return false;
    }
    const Matrix3 identity = Matrix3::Identity();
    const Matrix3 product = rotation.transpose() * rotation;
    if ((product - identity).cwiseAbs().maxCoeff() > kRotationTolerance) {
        return false;
    }
    return std::abs(rotation.determinant() - 1.0) <= kRotationTolerance;
}

}  // namespace

const char* toString(EchoDepthEncoding encoding) {
    switch (encoding) {
        case EchoDepthEncoding::SlantMillimeters: return "slant_mm";
        case EchoDepthEncoding::AxialMillimeters: return "axial_mm";
        case EchoDepthEncoding::AxialMeters: return "axial_m";
    }
    return "unknown";
}

EchoProjector::EchoProjector(std::vector<Vec3> raysBodyFlu, const Vec3& opticalOffsetBodyFluM)
    : offset_(opticalOffsetBodyFluM) {
    if (raysBodyFlu.size() != 16U * 16U && raysBodyFlu.size() != 32U * 32U) {
        throw std::invalid_argument("EchoProjector: expected 16x16 or 32x32 ray vectors");
    }
    zonesPerSide_ = raysBodyFlu.size() == 16U * 16U ? 16 : 32;
    if (!offset_.allFinite()) {
        throw std::invalid_argument("EchoProjector: optical offset must be finite");
    }
    rays_.reserve(raysBodyFlu.size());
    axialFactor_.reserve(raysBodyFlu.size());
    for (const Vec3& ray : raysBodyFlu) {
        if (!ray.allFinite()) {
            throw std::invalid_argument("EchoProjector: rays must be finite");
        }
        const double length = ray.norm();
        if (length < kMinRayLengthM) {
            throw std::invalid_argument("EchoProjector: expected rays scaled to one metre of axial depth");
        }
        rays_.push_back(ray);
        axialFactor_.push_back(1.0 / length);
    }
}

EchoDepthResult EchoProjector::decodeDepth(const EchoDepthFrame& frame) const {
    EchoDepthResult result;
    auto fail = [&result](MappingError errorCode, std::string why) {
        result.status = MappingStatus::failure(errorCode, std::move(why));
        return result;
    };
    if (!std::isfinite(frame.stampSeconds)) {
        return fail(MappingError::NonFiniteTime, "depth frame stampSeconds must be finite");
    }
    const std::size_t zoneCount = axialFactor_.size();
    if (frame.values.size() != zoneCount) {
        return fail(MappingError::InvalidDepthFrame,
                    "depth frame values size " + std::to_string(frame.values.size()) +
                        " does not match " + std::to_string(zoneCount) + " zones");
    }
    if (frame.encoding != EchoDepthEncoding::SlantMillimeters &&
        frame.encoding != EchoDepthEncoding::AxialMillimeters &&
        frame.encoding != EchoDepthEncoding::AxialMeters) {
        return fail(MappingError::UnsupportedEncoding, "unknown depth encoding");
    }
    if (!frame.validMask.empty()) {
        if (frame.validMask.size() != zoneCount) {
            return fail(MappingError::InvalidZoneMask, "validMask size does not match zone count");
        }
        const bool anyValid = std::any_of(frame.validMask.begin(), frame.validMask.end(),
                                          [](std::uint8_t value) { return value != 0; });
        if (!anyValid) {
            return fail(MappingError::InvalidZoneMask, "validMask has no valid zone");
        }
    }
    const bool millimeterEncoding = frame.encoding != EchoDepthEncoding::AxialMeters;
    const bool slantEncoding = frame.encoding == EchoDepthEncoding::SlantMillimeters;

    result.axialDepthM.assign(zoneCount, std::numeric_limits<double>::infinity());
    result.stampSeconds = frame.stampSeconds;
    for (std::size_t i = 0; i < zoneCount; ++i) {
        const double raw = frame.values[i];
        bool valid = std::isfinite(raw) && raw > 0.0;
        if (!frame.validMask.empty() && frame.validMask[i] == 0) {
            valid = false;
        }
        if (millimeterEncoding && !(raw < kInactiveDepthThreshold)) {
            valid = false;
        }
        if (!valid) {
            continue;
        }
        double depth = millimeterEncoding ? raw * 0.001 : raw;
        if (slantEncoding) {
            depth *= axialFactor_[i];
        }
        if (!std::isfinite(depth) || !(depth > 0.0)) {
            continue;
        }
        result.axialDepthM[i] = depth;
        ++result.validZoneCount;
    }
    if (result.validZoneCount == 0 && !frame.noReturnConfirmed) {
        return fail(MappingError::NoValidMeasurement,
                    "no valid measurement and noReturnConfirmed is false");
    }
    result.status = MappingStatus::success();
    return result;
}

EchoProjectionResult EchoProjector::project(const EchoProjectionInput& input) const {
    EchoProjectionResult result;
    auto fail = [&result](MappingError errorCode, std::string why) {
        result.status = MappingStatus::failure(errorCode, std::move(why));
        return result;
    };
    const std::size_t zoneCount = axialFactor_.size();
    if (input.axialDepthM.size() != zoneCount) {
        return fail(MappingError::InvalidDepthFrame, "axialDepthM size does not match zone count");
    }
    if (!input.sensorPositionEnuM.allFinite()) {
        return fail(MappingError::NonFinitePosition, "sensor position must be finite");
    }
    if (!std::isfinite(input.yawEnuRad)) {
        return fail(MappingError::NonFiniteYaw, "yaw must be finite");
    }
    if (!rotationUsable(input.bodyFluToWorldEnu)) {
        return fail(MappingError::InvalidRotation,
                    "bodyFluToWorldEnu must be finite, orthonormal and right-handed");
    }
    if (input.velocityEnuMps.has_value() != input.targetEnuM.has_value()) {
        return fail(MappingError::InvalidConfiguration,
                    "velocityEnuMps and targetEnuM must be provided together");
    }
    if (input.velocityEnuMps && !input.velocityEnuMps->allFinite()) {
        return fail(MappingError::NonFiniteMotion, "velocity must be finite");
    }
    if (input.targetEnuM && !input.targetEnuM->allFinite()) {
        return fail(MappingError::NonFiniteMotion, "target must be finite");
    }

    struct ClosePoint {
        Vec2 xyEnuM{Vec2::Zero()};
        double zEnuM{0.0};
        std::size_t column{0};
    };
    std::vector<ClosePoint> closePoints;
    closePoints.reserve(zoneCount);
    for (std::size_t row = 0; row < zonesPerSide_; ++row) {
        for (std::size_t column = 0; column < zonesPerSide_; ++column) {
            const std::size_t index = row * static_cast<std::size_t>(zonesPerSide_) + column;
            const double depth = input.axialDepthM[index];
            if (!std::isfinite(depth) || !(depth > 0.0)) {
                continue;
            }
            const Vec3 local = rays_[index] * depth + offset_;
            const Vec3 delta = input.bodyFluToWorldEnu * local;
            if (!delta.allFinite()) {
                return fail(MappingError::NonFiniteCloudPoint, "projected echo is not finite");
            }
            if (!(std::abs(delta.z()) < kHeightBandHalfThicknessM)) {
                continue;
            }
            ClosePoint point;
            point.xyEnuM = Vec2(delta.x(), delta.y());
            point.zEnuM = delta.z();
            point.column = column;
            closePoints.push_back(point);
        }
    }

    const double cosYaw = std::cos(input.yawEnuRad);
    const double sinYaw = std::sin(input.yawEnuRad);
    const Vec2 forward(cosYaw, sinYaw);
    const Vec2 left(-sinYaw, cosYaw);
    std::vector<std::uint8_t> lane(closePoints.size(), 0);
    std::vector<double> laneAxisValue(closePoints.size(), 0.0);
    // 旧 project 先计算航向走廊（x = 前向距离、横向限宽 0.14 m），再在目标/速度同时有效时覆盖。
    for (std::size_t i = 0; i < closePoints.size(); ++i) {
        const double x = closePoints[i].xyEnuM.dot(forward);
        const double lateral = closePoints[i].xyEnuM.dot(left);
        laneAxisValue[i] = x;
        lane[i] = (x > 0.0) &&
                  (std::hypot(lateral, closePoints[i].zEnuM) < kHeadingLaneHalfWidthM) ? 1U : 0U;
    }

    if (input.velocityEnuMps && input.targetEnuM) {
        const Vec2 goal = *input.targetEnuM - input.sensorPositionEnuM;
        const double goalLength = std::hypot(goal.x(), goal.y());
        if (!std::isfinite(goalLength)) {
            return fail(MappingError::NonFiniteMotion, "target distance is not finite");
        }
        if (goalLength > kMinTargetLengthM) {
            const Vec2 velocity = *input.velocityEnuMps;
            const double speed = std::hypot(velocity.x(), velocity.y());
            if (!std::isfinite(speed)) {
                return fail(MappingError::NonFiniteMotion, "velocity magnitude is not finite");
            }
            const double width =
                (input.docking && speed < kDockingSpeedThresholdMps)
                    ? kDockingLaneHalfWidthM
                    : kLaneWidthBaseM +
                          kLaneWidthExtraM *
                              std::clamp((speed - kDockingSpeedThresholdMps) / kLaneWidthSpeedSpanMps,
                                         0.0, 1.0);

            struct Corridor {
                Vec2 axis{Vec2::Zero()};
                double spanM{0.0};
            };
            std::vector<Corridor> corridors;
            corridors.push_back(Corridor{goal / goalLength, goalLength});
            if (speed > kMinVelocityForPathMps) {
                const double stopSpan = kVelocityStopSpanGainS * speed +
                                        speed * speed / kBrakeDecelerationMps2 +
                                        kVelocityStopMarginM;
                corridors.push_back(Corridor{velocity / speed, std::min(goalLength, stopSpan)});
            }
            std::fill(lane.begin(), lane.end(), 0U);
            for (std::size_t i = 0; i < closePoints.size(); ++i) {
                const Vec2 point = closePoints[i].xyEnuM;
                laneAxisValue[i] = std::hypot(point.x(), point.y());
                bool inLane = false;
                for (const Corridor& corridor : corridors) {
                    const double along = point.dot(corridor.axis);
                    const double clamped = std::clamp(along, 0.0, corridor.spanM);
                    const Vec2 crossVector = point - clamped * corridor.axis;
                    const double cross = std::hypot(crossVector.x(), crossVector.y());
                    if (along > 0.0 &&
                        std::hypot(cross, closePoints[i].zEnuM) < width) {
                        inLane = true;
                    }
                }
                lane[i] = inLane ? 1U : 0U;
            }
        }
    }

    result.projection.cloudEnuM.reserve(closePoints.size());
    if (input.includeBoundary) {
        result.projection.boundary.reserve(closePoints.size());
    }
    for (std::size_t i = 0; i < closePoints.size(); ++i) {
        result.projection.cloudEnuM.push_back(closePoints[i].xyEnuM + input.sensorPositionEnuM);
        if (input.includeBoundary) {
            const bool edge = closePoints[i].column == 0 ||
                              closePoints[i].column == static_cast<std::size_t>(zonesPerSide_) - 1;
            result.projection.boundary.push_back(edge ? 1U : 0U);
        }
        if (lane[i] != 0U) {
            result.projection.laneDistancesM.push_back(laneAxisValue[i]);
        }
    }
    result.status = MappingStatus::success();
    return result;
}

}  // namespace boomBirds::navigation
