#pragma once

#include <array>

#include "mission/tasks/TagFlightTask.hpp"

namespace boomBirds {

// 离线模型限定为已去畸变、相机中心与导航原点重合的垂直下视。图像上方为机头。
struct NadirCamera {
    int width{0};
    int height{0};
    double fx{0};
    double fy{0};
    double cx{0};
    double cy{0};
    int tagId{-1};
    double tagSideM{0};
    double maxSideErrorM{0};
    void validate() const;
};

struct TagObservation {
    RuntimeTime stamp{};
    std::string source;
    std::string detector;
    std::string family;
    int tagId{-1};
    std::array<Vec2, 4> corners{};
};

struct CapturePose {
    RuntimeTime stamp{};
    Vec3 positionEnuM{Vec3::Zero()};
    double yawEnuRad{0};
    std::optional<double> rangeM;
    std::optional<RuntimeTime> rangeStamp;
};

std::optional<TagLandingFixInput> projectNadirTag(const NadirCamera& camera, const TagObservation& observation,
                                                const CapturePose& pose, RuntimeTime now, Duration maxAge);

}  // namespace boomBirds
