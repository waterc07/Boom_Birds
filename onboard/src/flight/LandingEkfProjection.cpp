#include "flight/LandingEkfProjection.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace boomBirds::legacy {

EkfLandingProjection::EkfLandingProjection(LandingEkfReference reference)
    : selector_(std::move(reference)) {}

void EkfLandingProjection::reset() {
    selector_.reset();
    anchor_.reset();
    reason_ = "unseeded";
}

std::optional<LandingWorldFeedback> EkfLandingProjection::step(
    double now, const std::optional<FeatureWorldSample>& feature,
    const std::optional<EkfReferenceSample>& ekf, const Vec2& velocityNedXy,
    const std::optional<EkfReferenceSample>& anchorEkf) {
    std::optional<std::string> failure;
    auto fail = [&failure](std::string value) {
        if (!failure.has_value()) {
            failure = std::move(value);
        }
    };
    std::optional<LandingWorldFeedback> feedback;

    if (!ekf.has_value()) {
        fail("ekf_sample_missing");
    } else if (!velocityNedXy.allFinite()) {
        fail("invalid_vector");
    } else if (velocityNedXy.norm() > selector_.reference().maxSpeedMps()) {
        fail("ekf_velocity_limit");
    } else if (selector_.mode() == "visual" && feature.has_value()) {
        const FeatureWorldSample& f = *feature;
        if (!f.targetWorldXy.allFinite() || !f.vehicleWorldXy.allFinite()) {
            fail("invalid_vector");
        } else {
            const LandingEkfReference& limits = selector_.reference();
            const bool finite = std::isfinite(now) && std::isfinite(f.stamp) &&
                                std::isfinite(f.vehicleStamp) &&
                                std::isfinite(f.worldToEnuYawRad);
            const bool pairedFresh = finite && now - f.stamp >= 0.0 &&
                                     now - f.stamp <= limits.maxAgeS() &&
                                     now - f.vehicleStamp >= 0.0 &&
                                     now - f.vehicleStamp <= limits.maxAgeS() &&
                                     std::fabs(f.stamp - f.vehicleStamp) <= limits.maxPairSkewS();
            if (!pairedFresh) {
                fail("feature_pose_pair_invalid");
            } else {
                const double angle = f.worldToEnuYawRad;
                const double c = std::cos(angle);
                const double s = std::sin(angle);
                Eigen::Matrix2d nedToWorld;
                nedToWorld << s, c, c, -s;
                const Vec2 worldError = f.targetWorldXy - f.vehicleWorldXy;
                // 旧实现：rotate(nedToWorld^T, worldError)；矩阵对称，等价于 nedToWorld*worldError。
                const Vec2 nedError = nedToWorld.transpose() * worldError;
                const VisualReference visual{f.stamp, nedError};
                const EkfReferenceSample& paired = anchorEkf.has_value() ? *anchorEkf : *ekf;
                (void)selector_.step(now, visual, paired);
                if (!selector_.reference().hasAnchor()) {
                    fail(selector_.reference().reason());
                } else {
                    anchor_ = Anchor{f.vehicleWorldXy, paired.positionNedXy, nedToWorld};
                    const std::optional<Vec2> error = selector_.reference().update(now, *ekf);
                    if (!error.has_value()) {
                        fail(selector_.reference().reason());
                    } else {
                        const Anchor& anchor = *anchor_;
                        const Vec2 position =
                            anchor.originWorldXy +
                            anchor.nedToWorld * (ekf->positionNedXy - anchor.originNedXy);
                        const Vec2 delta = anchor.nedToWorld * (*error);
                        LandingWorldFeedback result;
                        result.stamp = ekf->stamp;
                        result.positionWorldXy = position;
                        result.targetWorldXy = position + delta;
                        result.velocityWorldXy = anchor.nedToWorld * velocityNedXy;
                        result.source = selector_.mode();
                        reason_ = selector_.mode();
                        feedback = result;
                    }
                }
            }
        }
    } else {
        const std::optional<Vec2> error = selector_.step(now, std::nullopt, ekf);
        if (!error.has_value() || !anchor_.has_value()) {
            fail(selector_.reason());
        } else {
            const Anchor& anchor = *anchor_;
            const Vec2 position = anchor.originWorldXy +
                                  anchor.nedToWorld * (ekf->positionNedXy - anchor.originNedXy);
            const Vec2 delta = anchor.nedToWorld * (*error);
            LandingWorldFeedback result;
            result.stamp = ekf->stamp;
            result.positionWorldXy = position;
            result.targetWorldXy = position + delta;
            result.velocityWorldXy = anchor.nedToWorld * velocityNedXy;
            result.source = selector_.mode();
            reason_ = selector_.mode();
            feedback = result;
        }
    }

    if (failure.has_value()) {
        // 旧异常路径：直接置 selector.mode=failed 并 reset reference/anchor。
        selector_.markFailed();
        selector_.reference().reset();
        anchor_.reset();
        reason_ = *failure;
        return std::nullopt;
    }
    return feedback;
}

}  // namespace boomBirds::legacy
