#pragma once

#include <cstdint>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"

namespace boomBirds {

/// SET_POSITION_TARGET_LOCAL_NED type_mask：忽略位置三轴、加速度三轴与 yaw_rate，保留速度与 yaw。
inline constexpr std::uint16_t kVelocityYawTypeMask = 2503;  ///< 忽略位置/加速度/yaw_rate，保留速度+yaw。
inline constexpr std::uint16_t kVelocityAccelerationYawTypeMask = 2055;  ///< 忽略位置/yaw_rate，保留速度+加速度+yaw。

struct MavrosVelocitySetpoint {
    Vec3 velocityNedMps{Vec3::Zero()};
    Vec3 accelerationNedMps2{Vec3::Zero()};
    double yawNedRad{0.0};
    double yawRateNedRadps{0.0};
    std::uint16_t typeMask{kVelocityYawTypeMask};
    std::uint64_t sequence{0};
    std::uint64_t sessionId{0};
};

/// 把 VIO 世界系（ENU）速度参考按冻结的 yawOffset 转换到 PX4 局部 NED。
/// 仅做轴向与水平旋转，不转换位置原点；输出仍必须经过 OutputGate 授权。
[[nodiscard]] MavrosVelocitySetpoint velocityCommandToMavrosSetpoint(
    const VelocityCommand& command, double yawOffsetRad);

}  // namespace boomBirds
