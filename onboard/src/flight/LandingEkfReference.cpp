#include "flight/LandingEkfReference.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace boomBirds::legacy {
namespace {

void requirePositiveLimits(double maxAgeS, double maxPairSkewS, double maxAccuracyM,
                           double maxDurationS, double maxDisplacementM, double maxSpeedMps) {
    const double values[] = {maxAgeS, maxPairSkewS, maxAccuracyM, maxDurationS, maxDisplacementM,
                             maxSpeedMps};
    for (const double value : values) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("reference_limits");
        }
    }
}

}  // namespace

LandingEkfReference::LandingEkfReference(double maxAgeS, double maxPairSkewS, double maxAccuracyM,
                                         double maxDurationS, double maxDisplacementM,
                                         double maxSpeedMps)
    : maxAge_(maxAgeS),
      maxPairSkew_(maxPairSkewS),
      maxAccuracy_(maxAccuracyM),
      maxDuration_(maxDurationS),
      maxDisplacement_(maxDisplacementM),
      maxSpeed_(maxSpeedMps) {
    requirePositiveLimits(maxAgeS, maxPairSkewS, maxAccuracyM, maxDurationS, maxDisplacementM,
                          maxSpeedMps);
}

void LandingEkfReference::reset() {
    anchor_.reset();
    previous_.reset();
    reason_ = "unseeded";
}

std::string LandingEkfReference::check(double now, const std::optional<EkfReferenceSample>& sample) const {
    if (!std::isfinite(now) || !sample.has_value()) {
        return "sample_missing";
    }
    const EkfReferenceSample& s = *sample;
    if (!s.horizontalPositionValid || s.constantPositionMode || s.epoch < 0 || s.resetCounter < 0) {
        return "estimator_unavailable";
    }
    if (!std::isfinite(s.stamp) || !std::isfinite(s.positionAccuracyM) ||
        !s.positionNedXy.allFinite()) {
        return "sample_invalid";
    }
    const double age = now - s.stamp;
    if (!(age >= 0.0 && age <= maxAge_)) {
        return "position_stale";
    }
    if (!(s.positionAccuracyM > 0.0 && s.positionAccuracyM <= maxAccuracy_)) {
        return "position_accuracy";
    }
    return "ok";
}

bool LandingEkfReference::visualValid(double now, const std::optional<VisualReference>& visual) const {
    if (!visual.has_value() || !std::isfinite(now)) {
        return false;
    }
    const VisualReference& v = *visual;
    if (!std::isfinite(v.stamp) || !v.errorNedXy.allFinite()) {
        return false;
    }
    const double age = now - v.stamp;
    return age >= 0.0 && age <= maxAge_;
}

bool LandingEkfReference::seed(double now, const std::optional<VisualReference>& visual,
                               const std::optional<EkfReferenceSample>& sample) {
    reset();
    const std::string reason = check(now, sample);
    if (reason != "ok") {
        reason_ = reason;
        return false;
    }
    if (!visualValid(now, visual)) {
        reason_ = "visual_pair_invalid";
        return false;
    }
    const EkfReferenceSample& s = *sample;
    const VisualReference& v = *visual;
    if (std::fabs(v.stamp - s.stamp) > maxPairSkew_) {
        reason_ = "visual_pair_invalid";
        return false;
    }
    Anchor anchor;
    anchor.stamp = s.stamp;
    anchor.originNedXy = s.positionNedXy;
    anchor.errorNedXy = v.errorNedXy;
    anchor.epoch = s.epoch;
    anchor.resetCounter = s.resetCounter;
    anchor_ = anchor;
    previous_ = s;
    reason_ = "anchored";
    return true;
}

std::optional<Vec2> LandingEkfReference::update(double now,
                                               const std::optional<EkfReferenceSample>& sample) {
    if (!anchor_.has_value()) {
        return std::nullopt;
    }
    std::string reason = check(now, sample);
    if (reason == "ok") {
        const Anchor anchor = *anchor_;
        const EkfReferenceSample& s = *sample;
        if (s.epoch != anchor.epoch || s.resetCounter != anchor.resetCounter) {
            reason = "estimator_reset";
        } else if (previous_.has_value() && s.stamp < previous_->stamp) {
            reason = "sample_reordered";
        } else if (now - anchor.stamp > maxDuration_) {
            reason = "reference_expired";
        } else {
            const double dt = previous_.has_value() ? s.stamp - previous_->stamp : 0.0;
            const double movement =
                previous_.has_value() ? (s.positionNedXy - previous_->positionNedXy).norm() : 0.0;
            if ((s.positionNedXy - anchor.originNedXy).norm() > maxDisplacement_ ||
                (dt == 0.0 && movement > 0.0) || (dt > 0.0 && movement / dt > maxSpeed_)) {
                reason = "position_jump";
            } else {
                previous_ = s;
                reason_ = "ekf";
                return Vec2{anchor.errorNedXy.x() - (s.positionNedXy.x() - anchor.originNedXy.x()),
                            anchor.errorNedXy.y() - (s.positionNedXy.y() - anchor.originNedXy.y())};
            }
        }
    }
    anchor_.reset();
    reason_ = reason;
    return std::nullopt;
}

LandingReferenceSelector::LandingReferenceSelector(LandingEkfReference reference)
    : reference_(std::move(reference)) {
    reset();
}

void LandingReferenceSelector::reset() {
    reference_.reset();
    mode_ = "visual";
    reason_ = "waiting_for_visual";
}

std::optional<Vec2> LandingReferenceSelector::step(double now,
                                                  const std::optional<VisualReference>& visual,
                                                  const std::optional<EkfReferenceSample>& sample) {
    if (mode_ == "failed") {
        return std::nullopt;
    }
    if (mode_ == "visual" && visual.has_value()) {
        if (reference_.visualValid(now, visual)) {
            (void)reference_.seed(now, visual, sample);
            reason_ = "visual";
            return visual->errorNedXy;
        }
    }
    if (mode_ == "visual") {
        mode_ = "ekf";
    }
    std::optional<Vec2> result = reference_.update(now, sample);
    reason_ = reference_.reason();
    if (!result.has_value()) {
        mode_ = "failed";
    }
    return result;
}

}  // namespace boomBirds::legacy
