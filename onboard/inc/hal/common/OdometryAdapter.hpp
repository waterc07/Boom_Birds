#pragma once

#include <string_view>

#include "common/types/DomainTypes.hpp"
#include "config/SensorConfig.hpp"

namespace boomBirds {

struct OdometrySample {
    std::string_view worldFrame;
    std::string_view childFrame;
    Vec3 position{Vec3::Zero()};
    Quaternion orientation{Quaternion::Identity()};
    Vec3 linear{Vec3::Zero()};
    Vec3 angular{Vec3::Zero()};
};

// 只转换本帧。消息时钟、生产者代次和新鲜度由输入桥处理。
[[nodiscard]] std::optional<NavigationState> adaptOdometry(const config::OdometryConfig& input,
                                                           const OdometrySample& sample);

}  // namespace boomBirds
