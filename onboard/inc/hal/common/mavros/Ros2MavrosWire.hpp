#pragma once

#include <cstdint>

#include "common/types/DomainTypes.hpp"

namespace boomBirds {

/// MAVROS ROS 侧 PositionTarget 字段（ENU）。type_mask 使用 2503（忽略位置/加速度/yaw_rate? 见下）。
/// 实际 mask 2503：忽略 position xyz、acceleration xyz、yaw_rate，保留 velocity xyz 与 yaw。
struct Ros2VelocityWireMessage {
    double velocityEnuX{0.0};
    double velocityEnuY{0.0};
    double velocityEnuZ{0.0};
    double accelerationEnuX{0.0};
    double accelerationEnuY{0.0};
    double accelerationEnuZ{0.0};
    double yawEnuRad{0.0};
    double yawRateNedRadps{0.0};
    std::uint16_t typeMask{2503};
    std::uint64_t sequence{0};
};

/// 输入为经过 OutputGate 的 VelocityCommand 与冻结 yawOffset；输出为 MAVROS ROS 侧 ENU 字段。
/// MAVROS ROS 输入字段使用 ENU；插件内部用 ENU->NED 重标记 (y,x,-z) 再转 PX4 NED。
/// 因此 wire 的 ENU 分量必须为 (ned.y, ned.x, -ned.z)、yaw=wrap(pi/2-yawNed)、yaw_rate=-yawRateNed；
/// 掩码原样转发，必须为 2503。这使得 offset=0 时命令 ENU 往返恒等。
[[nodiscard]] Ros2VelocityWireMessage makeRos2VelocityWireMessage(const VelocityCommand& command,
                                                                 double yawOffsetRad);

}  // namespace boomBirds
