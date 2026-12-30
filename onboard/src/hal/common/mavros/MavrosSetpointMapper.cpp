#include "hal/common/mavros/MavrosSetpointMapper.hpp"

#include <cmath>

#include "common/types/Geometry.hpp"

namespace boomBirds {

MavrosVelocitySetpoint velocityCommandToMavrosSetpoint(const VelocityCommand& command,
                                                      double yawOffsetRad) {
    MavrosVelocitySetpoint setpoint;
    setpoint.sequence = command.header.sequence;
    setpoint.sessionId = command.header.sessionId;
    setpoint.typeMask = isFinite(command.accelerationEnuMps2) && command.accelerationEnuMps2.norm() > 0.0
                            ? kVelocityAccelerationYawTypeMask
                            : kVelocityYawTypeMask;
    setpoint.yawRateNedRadps = 0.0;

    if (!std::isfinite(yawOffsetRad)) {
        // 无异常的错误通道：无效参考不产生任何非零/NaN 指令。
        return setpoint;
    }

    // NED_TO_ENU = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]，与旧 velocityToNed 相同：
    // transform = NED_TO_ENU * Rz(yawOffset)。
    const double c = std::cos(yawOffsetRad);
    const double s = std::sin(yawOffsetRad);
    const Matrix3 nedToEnu = (Matrix3() << 0.0, 1.0, 0.0,
                                               1.0, 0.0, 0.0,
                                               0.0, 0.0, -1.0)
                                  .finished();
    const Matrix3 yawRotation = (Matrix3() << c, -s, 0.0,
                                               s, c, 0.0,
                                               0.0, 0.0, 1.0)
                                     .finished();
    const Matrix3 transform = nedToEnu * yawRotation;

    if (isFinite(command.velocityEnuMps)) {
        setpoint.velocityNedMps = transform * command.velocityEnuMps;
    }
    if (isFinite(command.accelerationEnuMps2)) {
        setpoint.accelerationNedMps2 = transform * command.accelerationEnuMps2;
    }
    if (std::isfinite(command.yawEnuRad)) {
        setpoint.yawNedRad = enuYawToNed(command.yawEnuRad, yawOffsetRad);
    }
    return setpoint;
}

}  // namespace boomBirds
