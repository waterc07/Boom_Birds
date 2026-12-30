#include "flight/LandingEkfHeight.hpp"

#include <cmath>
#include <stdexcept>

namespace boomBirds::legacy {

LandingEkfHeight::LandingEkfHeight(double maxAgeS, double maxPairSkewS, double maxAccuracyM,
                                   double maxDurationS, double maxSpeedMps, double maxHeightM)
    : maxAge_(maxAgeS),
      maxPairSkew_(maxPairSkewS),
      maxAccuracy_(maxAccuracyM),
      maxDuration_(maxDurationS),
      maxSpeed_(maxSpeedMps),
      maxHeight_(maxHeightM) {
    const double values[] = {maxAgeS, maxPairSkewS, maxAccuracyM, maxDurationS, maxSpeedMps, maxHeightM};
    for (const double value : values) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("height_reference_limits");
        }
    }
    reset();
}

void LandingEkfHeight::reset() {
    anchor_.reset();
    previous_.reset();
    mode_ = "range";
    reason_ = "unseeded";
}

std::optional<double> LandingEkfHeight::step(double now,
                                             const std::optional<EkfReferenceSample>& sample,
                                             const std::optional<double>& rangeStamp,
                                             const std::optional<double>& rangeHeight) {
    if (mode_ == "failed") {
        return std::nullopt;
    }
    const bool valid = sample.has_value() && sample->verticalPositionValid &&
                       std::isfinite(now) && std::isfinite(sample->stamp) &&
                       sample->positionNedZ.has_value() && std::isfinite(*sample->positionNedZ) &&
                       sample->velocityNedZ.has_value() && std::isfinite(*sample->velocityNedZ) &&
                       sample->verticalAccuracyM.has_value() &&
                       std::isfinite(*sample->verticalAccuracyM) && now - sample->stamp >= 0.0 &&
                       now - sample->stamp <= maxAge_ && *sample->verticalAccuracyM > 0.0 &&
                       *sample->verticalAccuracyM <= maxAccuracy_ &&
                       std::fabs(*sample->velocityNedZ) <= maxSpeed_;
    if (!valid) {
        mode_ = "failed";
        reason_ = "ekf_vertical_invalid";
        anchor_.reset();
        return std::nullopt;
    }
    const EkfReferenceSample& s = *sample;
    if (anchor_.has_value()) {
        const Anchor& a = *anchor_;
        if (s.epoch != a.epoch || s.resetCounter != a.resetCounter ||
            (previous_.has_value() && s.stamp < previous_->stamp)) {
            mode_ = "failed";
            reason_ = "ekf_vertical_reset";
            anchor_.reset();
            return std::nullopt;
        }
        if (previous_.has_value()) {
            const double dt = s.stamp - previous_->stamp;
            const double dz = std::fabs(*s.positionNedZ - *previous_->positionNedZ);
            if ((dt == 0.0 && dz > 0.0) || (dt > 0.0 && dz / dt > maxSpeed_)) {
                mode_ = "failed";
                reason_ = "ekf_vertical_jump";
                anchor_.reset();
                return std::nullopt;
            }
        }
    }
    if (mode_ == "range" && rangeHeight.has_value()) {
        const bool validRange = std::isfinite(*rangeHeight) && *rangeHeight > 0.0 &&
                                *rangeHeight <= maxHeight_ && rangeStamp.has_value() &&
                                std::isfinite(*rangeStamp) && now - *rangeStamp >= 0.0 &&
                                now - *rangeStamp <= maxAge_ &&
                                std::fabs(*rangeStamp - s.stamp) <= maxPairSkew_;
        if (validRange) {
            anchor_ = Anchor{s.stamp, *s.positionNedZ, *rangeHeight, s.epoch, s.resetCounter};
            previous_ = s;
            reason_ = "range";
            return *rangeHeight;
        }
        // 非法配对不建立新锚点；沿用已有锚点走 EKF（如有）。
    }
    if (mode_ == "range") {
        mode_ = "ekf";
    }
    if (!anchor_.has_value()) {
        mode_ = "failed";
        reason_ = "height_anchor_missing";
        return std::nullopt;
    }
    const Anchor a = *anchor_;
    if (now - a.stamp > maxDuration_) {
        mode_ = "failed";
        reason_ = "height_anchor_expired";
        anchor_.reset();
        return std::nullopt;
    }
    const double height = a.height - (*s.positionNedZ - a.z);
    if (!(height > 0.0 && height <= maxHeight_)) {
        mode_ = "failed";
        reason_ = "height_out_of_bounds";
        anchor_.reset();
        return std::nullopt;
    }
    previous_ = s;
    reason_ = "ekf";
    return height;
}

}  // namespace boomBirds::legacy
