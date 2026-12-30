#pragma once

#include <optional>
#include <string>

#include "common/types/Geometry.hpp"
#include "flight/LandingEkfReference.hpp"

namespace boomBirds::legacy {

/// 旧 landing_ekf_projection.FeatureWorldSample。
/// worldToEnuYawRad 是冻结的 AttitudeController 偏置：VIO world -> PX4 ENU。
struct FeatureWorldSample {
    double stamp{0.0};
    double vehicleStamp{0.0};
    Vec2 targetWorldXy{Vec2::Zero()};
    Vec2 vehicleWorldXy{Vec2::Zero()};
    double worldToEnuYawRad{0.0};
};

/// 旧 landing_ekf_projection.LandingWorldFeedback（目标/位置/速度均为 VIO world XY）。
struct LandingWorldFeedback {
    double stamp{0.0};
    Vec2 positionWorldXy{Vec2::Zero()};
    Vec2 velocityWorldXy{Vec2::Zero()};
    Vec2 targetWorldXy{Vec2::Zero()};
    std::string source;  ///< visual / ekf
};

/// 旧 EkfLandingProjection：将 PX4 NED XY 投影到冻结的 VIO world 系（不要求原点相同）。
/// 视觉有效时锚定；视觉丢失后 position/velocity 仅由 EKF 推出；目标保持冻结。
/// TEST-ONLY：无 ROS/控制输出。失败后 selector/reference 与 anchor 全部撤销并保持 failed 直到 reset()。
class EkfLandingProjection {
public:
    explicit EkfLandingProjection(LandingEkfReference reference);

    void reset();
    /// 旧 step(now, feature, ekf, velocity_ned_xy, *, anchor_ekf=None)。
    [[nodiscard]] std::optional<LandingWorldFeedback> step(
        double now, const std::optional<FeatureWorldSample>& feature,
        const std::optional<EkfReferenceSample>& ekf, const Vec2& velocityNedXy,
        const std::optional<EkfReferenceSample>& anchorEkf = std::nullopt);

    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] const std::string& mode() const { return selector_.mode(); }
    [[nodiscard]] LandingReferenceSelector& selector() { return selector_; }
    [[nodiscard]] const LandingReferenceSelector& selector() const { return selector_; }

private:
    struct Anchor {
        Vec2 originWorldXy{Vec2::Zero()};
        Vec2 originNedXy{Vec2::Zero()};
        Eigen::Matrix2d nedToWorld{Eigen::Matrix2d::Identity()};
    };

    LandingReferenceSelector selector_;
    std::optional<Anchor> anchor_;
    std::string reason_{"unseeded"};
};

}  // namespace boomBirds::legacy
