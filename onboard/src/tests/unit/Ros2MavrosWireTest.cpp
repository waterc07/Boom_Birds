#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"
#include "hal/common/mavros/Ros2MavrosWire.hpp"

namespace boomBirds {
namespace {

constexpr double kTolerance = 1.0e-12;

VelocityCommand makeCommand(const Vec3& velocity, const Vec3& acceleration, double yawRad,
                            double yawRateRadps = 0.0, std::uint64_t sequence = 7,
                            double yawOffsetRad = 0.0) {
    VelocityCommand command;
    command.header.valid = true;
    command.header.sequence = sequence;
    command.header.sessionId = 11;
    command.velocityEnuMps = velocity;
    command.accelerationEnuMps2 = acceleration;
    command.yawEnuRad = yawRad;
    command.yawRateRadps = yawRateRadps;
    command.vioToPx4YawOffsetRad = yawOffsetRad;
    return command;
}

Vec3 rotateZ(const Vec3& value, double angleRad) {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    return Vec3{c * value.x() - s * value.y(), s * value.x() + c * value.y(), value.z()};
}

void expectVecNear(const Vec3& actual, const Vec3& expected, double tolerance = kTolerance) {
    EXPECT_NEAR(actual.x(), expected.x(), tolerance);
    EXPECT_NEAR(actual.y(), expected.y(), tolerance);
    EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

TEST(Ros2MavrosWireTest, MaskIsVelocityYawOnlyAndSequencePassesThrough) {
    const VelocityCommand command = makeCommand(Vec3{0.1, 0.0, 0.2}, Vec3::Zero(), 0.0, 0.9, 42);
    const Ros2VelocityWireMessage wire = makeRos2VelocityWireMessage(command, 0.0);

    EXPECT_EQ(wire.typeMask, 2503u);
    ASSERT_EQ(wire.typeMask, kVelocityYawTypeMask);
    // MAVLink SET_POSITION_TARGET_LOCAL_NED type_mask：
    // 忽略位置(0-2)、加速度(6-8)、yaw_rate(11)；使用速度(3-5)与 yaw(10)。
    EXPECT_EQ(wire.typeMask & 0x007u, 0x007u);
    EXPECT_EQ(wire.typeMask & 0x038u, 0x000u);
    EXPECT_EQ(wire.typeMask & 0x1C0u, 0x1C0u);
    EXPECT_EQ(wire.typeMask & 0x400u, 0x000u);
    EXPECT_EQ(wire.typeMask & 0x800u, 0x800u);
    EXPECT_EQ(wire.sequence, 42u);
    // 现行语义：velocityCommandToMavrosSetpoint 固定 yaw_rate=0；wire 透传该 NED 值。
    EXPECT_DOUBLE_EQ(wire.yawRateNedRadps, 0.0);
}

TEST(Ros2MavrosWireTest, OffsetZeroRoundTripsCommandEnuAndYaw) {
    const Vec3 velocity{0.31, -0.17, 0.42};
    const Vec3 acceleration{0.05, 0.02, -0.03};
    const VelocityCommand command = makeCommand(velocity, acceleration, 0.61);
    const Ros2VelocityWireMessage wire = makeRos2VelocityWireMessage(command, 0.0);

    expectVecNear(Vec3{wire.velocityEnuX, wire.velocityEnuY, wire.velocityEnuZ}, velocity);
    expectVecNear(Vec3{wire.accelerationEnuX, wire.accelerationEnuY, wire.accelerationEnuZ},
                  acceleration);
    EXPECT_NEAR(wire.yawEnuRad, wrapAngleRad(0.61), kTolerance);
    EXPECT_EQ(wire.sequence, command.header.sequence);
}

TEST(Ros2MavrosWireTest, OffsetCasesApplyOnlyFrozenYawRotationToEnuFields) {
    const Vec3 velocity{0.1, 0.0, 0.2};
    const VelocityCommand command = makeCommand(velocity, Vec3::Zero(), 0.0);
    struct Case {
        double offset;
        double vx;
        double vy;
        double vz;
        double yaw;
    };
    const Case cases[] = {
        {0.0, 0.1, 0.0, 0.2, 0.0},
        {kPi * 0.5, 0.0, 0.1, 0.2, kPi * 0.5},
        {kPi, -0.1, 0.0, 0.2, kPi},
        {-kPi * 0.5, 0.0, -0.1, 0.2, -kPi * 0.5},
    };
    for (const Case& item : cases) {
        const Ros2VelocityWireMessage wire = makeRos2VelocityWireMessage(command, item.offset);
        EXPECT_NEAR(wire.velocityEnuX, item.vx, kTolerance) << "offset=" << item.offset;
        EXPECT_NEAR(wire.velocityEnuY, item.vy, kTolerance) << "offset=" << item.offset;
        EXPECT_NEAR(wire.velocityEnuZ, item.vz, kTolerance) << "offset=" << item.offset;
        EXPECT_NEAR(wire.yawEnuRad, wrapAngleRad(item.yaw), kTolerance) << "offset=" << item.offset;
        EXPECT_EQ(wire.typeMask, 2503u);
        EXPECT_EQ(wire.sequence, command.header.sequence);
    }
}

TEST(Ros2MavrosWireTest, ArbitraryOffsetMatchesMapperAndOldSendSetpointMath) {
    const Vec3 velocity{0.31, -0.17, 0.42};
    const Vec3 acceleration{0.05, 0.02, -0.03};
    const double offset = 0.37;
    const double yawEnu = 0.61;
    const VelocityCommand command =
        makeCommand(velocity, acceleration, yawEnu, 0.9, 99, offset);
    const Ros2VelocityWireMessage wire =
        makeRos2VelocityWireMessage(command, command.vioToPx4YawOffsetRad);

    // 旧链：ENU 命令经冻结 offset 旋转后转 NED；wire 再把 NED 用 (y,x,-z) 还原为 ROS ENU。
    // 两次 (y,x,-z) 重标记互为逆，因此 ROS ENU 字段恰为 Rz(offset) 后的 ENU 命令。
    expectVecNear(Vec3{wire.velocityEnuX, wire.velocityEnuY, wire.velocityEnuZ},
                  rotateZ(velocity, offset));
    expectVecNear(Vec3{wire.accelerationEnuX, wire.accelerationEnuY, wire.accelerationEnuZ},
                  rotateZ(acceleration, offset));

    // 对照已锁定的 mapper：yawNed = wrap(pi/2 - yawEnu - offset)，wire yaw = wrap(pi/2 - yawNed)。
    const MavrosVelocitySetpoint setpoint = velocityCommandToMavrosSetpoint(command, offset);
    EXPECT_NEAR(wire.yawEnuRad, wrapAngleRad(kPi * 0.5 - setpoint.yawNedRad), kTolerance);
    EXPECT_NEAR(wire.yawEnuRad, wrapAngleRad(yawEnu + offset), kTolerance);
    EXPECT_NEAR(wire.yawRateNedRadps, setpoint.yawRateNedRadps, 0.0);
    EXPECT_DOUBLE_EQ(wire.yawRateNedRadps, 0.0);
    EXPECT_EQ(wire.sequence, 99u);
    // 非零加速度前馈必须使用 2055（保留加速度）而不是 2503（忽略加速度），否则前馈被 MAVROS 静默忽略。
    EXPECT_EQ(wire.typeMask, 2055u);
    EXPECT_EQ(wire.typeMask & 0x1C0u, 0x000u);
    EXPECT_EQ(wire.typeMask & 0x038u, 0x000u);
}

TEST(Ros2MavrosWireTest, YawStaysWrappedForBoundaryInputs) {
    for (double yaw : {0.0, 0.7, -0.7, 3.0, -3.0, kPi, -kPi, 7.5, -7.5}) {
        for (double offset : {0.0, 0.4, -2.1, kPi, -kPi, 2.5}) {
            const VelocityCommand command = makeCommand(Vec3::Zero(), Vec3::Zero(), yaw, 0.0, 1, offset);
            const Ros2VelocityWireMessage wire = makeRos2VelocityWireMessage(command, offset);
            ASSERT_TRUE(std::isfinite(wire.yawEnuRad)) << "yaw=" << yaw << " offset=" << offset;
            EXPECT_LE(std::abs(wire.yawEnuRad), kPi + kTolerance);
            // +pi 与 -pi 是同一角度：先求差再 wrap，不能在 ±pi 分支上做数值近邻比较。
            const double expectedYaw = wrapAngleRad(yaw + offset);
            EXPECT_NEAR(wrapAngleRad(wire.yawEnuRad - expectedYaw), 0.0, 1.0e-12)
                << "yaw=" << yaw << " offset=" << offset;
            // 零速预发送也必须保持 yaw 通道可用。
            EXPECT_DOUBLE_EQ(wire.velocityEnuX, 0.0);
            EXPECT_DOUBLE_EQ(wire.velocityEnuY, 0.0);
            EXPECT_DOUBLE_EQ(wire.velocityEnuZ, 0.0);
        }
    }
}

TEST(Ros2MavrosWireTest, YawRateIsCurrentZeroSemanticsRegardlessOfCommandYawRate) {
    for (double yawRate : {-2.0, -0.4, 0.0, 0.9, 3.5}) {
        const VelocityCommand command = makeCommand(Vec3{0.0, 0.0, 0.0}, Vec3::Zero(), 0.2, yawRate, 5, 0.7);
        const Ros2VelocityWireMessage wire = makeRos2VelocityWireMessage(command, 0.7);
        EXPECT_DOUBLE_EQ(wire.yawRateNedRadps, 0.0);
        EXPECT_EQ(wire.typeMask, 2503u);
    }
}

TEST(Ros2MavrosWireTest, RejectsInvalidHeaderAndNonFiniteInputs) {
    const VelocityCommand valid = makeCommand(Vec3{0.1, 0.0, 0.2}, Vec3::Zero(), 0.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    {
        VelocityCommand command = valid;
        command.header.valid = false;
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    {
        VelocityCommand command = valid;
        command.velocityEnuMps = Vec3{nan, 0.0, 0.0};
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    {
        VelocityCommand command = valid;
        command.velocityEnuMps = Vec3{0.0, inf, 0.0};
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    {
        VelocityCommand command = valid;
        command.accelerationEnuMps2 = Vec3{0.0, 0.0, -inf};
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    {
        VelocityCommand command = valid;
        command.yawEnuRad = nan;
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    {
        VelocityCommand command = valid;
        command.yawRateRadps = nan;
        EXPECT_THROW((void)makeRos2VelocityWireMessage(command, 0.0), std::invalid_argument);
    }
    EXPECT_THROW((void)makeRos2VelocityWireMessage(valid, nan), std::invalid_argument);
    EXPECT_THROW((void)makeRos2VelocityWireMessage(valid, inf), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds
