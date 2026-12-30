#include "hal/common/mavros/Ros2MavrosWire.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include "common/types/Geometry.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"

namespace boomBirds {
namespace {

void requireFinite(double value, const char* field) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string("makeRos2VelocityWireMessage: non-finite ") + field);
    }
}

void requireFinite(const Vec3& value, const char* field) {
    if (!value.allFinite()) {
        throw std::invalid_argument(std::string("makeRos2VelocityWireMessage: non-finite ") + field);
    }
}

}  // namespace

Ros2VelocityWireMessage makeRos2VelocityWireMessage(const VelocityCommand& command,
                                                    double yawOffsetRad) {
    // 失败即抛出，绝不返回可被误认为有效零速指令的报文：
    // OutputGate 之后的正常路径不会触发；sink 捕获后返回 Status::error 并拒绝发送。
    if (!command.header.valid) {
        throw std::invalid_argument("makeRos2VelocityWireMessage: command.header.valid is false");
    }
    requireFinite(command.velocityEnuMps, "velocityEnuMps");
    requireFinite(command.accelerationEnuMps2, "accelerationEnuMps2");
    requireFinite(command.yawEnuRad, "yawEnuRad");
    requireFinite(command.yawRateRadps, "yawRateRadps");
    requireFinite(yawOffsetRad, "yawOffsetRad");

    // 复用已锁定的旧数学：ENU 命令按冻结 yawOffset 旋转后，经 ENU<->NED 重标记得到局部 NED。
    const MavrosVelocitySetpoint setpoint = velocityCommandToMavrosSetpoint(command, yawOffsetRad);
    if (setpoint.typeMask != kVelocityYawTypeMask &&
        setpoint.typeMask != kVelocityAccelerationYawTypeMask) {
        throw std::logic_error("makeRos2VelocityWireMessage: unexpected mapper type_mask");
    }

    Ros2VelocityWireMessage wire;
    wire.sequence = setpoint.sequence;
    wire.typeMask = setpoint.typeMask;
    wire.yawRateNedRadps = setpoint.yawRateNedRadps;

    // MAVROS ROS 侧 PositionTarget 输入为 ENU；插件内部用 (y,x,-z) 重标记到 NED。
    // 因此 ROS 字段必须是 NED -> ENU 的同一重标记：offset=0 时命令 ENU 往返恒等。
    const Vec3 velocityEnu = nedToEnuVector(setpoint.velocityNedMps);
    wire.velocityEnuX = velocityEnu.x();
    wire.velocityEnuY = velocityEnu.y();
    wire.velocityEnuZ = velocityEnu.z();
    const Vec3 accelerationEnu = nedToEnuVector(setpoint.accelerationNedMps2);
    wire.accelerationEnuX = accelerationEnu.x();
    wire.accelerationEnuY = accelerationEnu.y();
    wire.accelerationEnuZ = accelerationEnu.z();

    // MAVROS 将 ROS 侧 ENU yaw 再转回 NED：psi = pi/2 - theta；这里做旧 sendSetpoint 的逆变换。
    wire.yawEnuRad = wrapAngleRad(kPi * 0.5 - setpoint.yawNedRad);
    return wire;
}

}  // namespace boomBirds
