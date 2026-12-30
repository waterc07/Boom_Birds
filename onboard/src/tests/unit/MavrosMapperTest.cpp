#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"

using namespace boomBirds;

namespace {
int failures = 0;

#define CHECK(condition)                                                                     \
    do {                                                                                     \
        if (!(condition)) {                                                                  \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK failed: " #condition "\n";   \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                             \
    do {                                                                                     \
        const double a_ = static_cast<double>(actual);                                        \
        const double e_ = static_cast<double>(expected);                                      \
        if (!(std::abs(a_ - e_) <= (tolerance))) {                                            \
            std::cerr << __FILE__ << ":" << __LINE__ << " CHECK_NEAR failed: " #actual       \
                      << "=" << a_ << " expected " << e_ << "\n";                            \
            ++failures;                                                                      \
        }                                                                                    \
    } while (false)

VelocityCommand makeCommand(const Vec3& velocity, const Vec3& acceleration, double yaw,
                            double yawRate = 0.0, std::uint64_t sequence = 7,
                            std::uint64_t sessionId = 11) {
    VelocityCommand command;
    command.header.valid = true;
    command.header.sequence = sequence;
    command.header.sessionId = sessionId;
    command.velocityEnuMps = velocity;
    command.accelerationEnuMps2 = acceleration;
    command.yawEnuRad = yaw;
    command.yawRateRadps = yawRate;
    return command;
}

void testMaskBits() {
    CHECK(kVelocityYawTypeMask == 2503);
    const std::uint16_t mask = kVelocityYawTypeMask;
    // MAVLink SET_POSITION_TARGET_LOCAL_NED type_mask 位：
    // 0-2 ignore x/y/z, 3-5 ignore vx/vy/vz, 6-8 ignore afx/afy/afz,
    // 9 ignore force, 10 ignore yaw, 11 ignore yaw_rate。
    CHECK((mask & 0x007) == 0x007);  // position ignored
    CHECK((mask & 0x038) == 0x000);  // velocity used
    CHECK((mask & 0x1C0) == 0x1C0);  // acceleration ignored
    CHECK((mask & 0x200) == 0x000);  // force not ignored (not set)
    CHECK((mask & 0x400) == 0x000);  // yaw used
    CHECK((mask & 0x800) == 0x800);  // yaw_rate ignored
    CHECK(mask == (0x007 | 0x1C0 | 0x800));
}

void testOldExpectedVectorsAndYaw() {
    struct Case {
        double offset;
        double vx;
        double vy;
        double vz;
        double yaw;
    };
    const Case cases[] = {
        {0.0, 0.0, 0.1, -0.2, kPi * 0.5},
        {kPi * 0.5, 0.1, 0.0, -0.2, 0.0},
        {kPi, 0.0, -0.1, -0.2, -kPi * 0.5},
    };
    const VelocityCommand command = makeCommand(Vec3{0.1, 0.0, 0.2}, Vec3::Zero(), 0.0);
    for (const Case& item : cases) {
        const MavrosVelocitySetpoint wire = velocityCommandToMavrosSetpoint(command, item.offset);
        CHECK_NEAR(wire.velocityNedMps.x(), item.vx, 1e-9);
        CHECK_NEAR(wire.velocityNedMps.y(), item.vy, 1e-9);
        CHECK_NEAR(wire.velocityNedMps.z(), item.vz, 1e-9);
        CHECK_NEAR(wire.yawNedRad, item.yaw, 1e-9);
        CHECK(wire.typeMask == 2503);
        CHECK(wire.sequence == command.header.sequence);
        CHECK(wire.sessionId == command.header.sessionId);
        CHECK_NEAR(wire.yawRateNedRadps, 0.0, 0.0);
        CHECK(wire.accelerationNedMps2.isZero(1e-12));
    }
}

void testArbitraryRotationAndAcceleration() {
    const double offset = 0.37;
    const Vec3 v{0.31, -0.17, 0.42};
    const Vec3 a{0.05, 0.02, -0.03};
    const VelocityCommand command = makeCommand(v, a, 0.61, 0.9, 42, 99);
    const MavrosVelocitySetpoint wire = velocityCommandToMavrosSetpoint(command, offset);
    // transform = NED_TO_ENU * Rz(offset)
    const double c = std::cos(offset);
    const double s = std::sin(offset);
    const Vec3 rotated{c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z()};
    const Vec3 expected{rotated.y(), rotated.x(), -rotated.z()};
    CHECK((wire.velocityNedMps - expected).norm() <= 1e-12);
    const Vec3 rotatedA{c * a.x() - s * a.y(), s * a.x() + c * a.y(), a.z()};
    const Vec3 expectedA{rotatedA.y(), rotatedA.x(), -rotatedA.z()};
    CHECK((wire.accelerationNedMps2 - expectedA).norm() <= 1e-12);
    const double expectedYaw = wrapAngleRad(kPi * 0.5 - 0.61 - offset);
    CHECK_NEAR(wire.yawNedRad, expectedYaw, 1e-12);
    CHECK_NEAR(wire.yawRateNedRadps, 0.0, 0.0);
    CHECK(wire.sequence == 42);
    CHECK(wire.sessionId == 99);
    CHECK(wire.typeMask == 2055);
    CHECK((wire.typeMask & 0x007u) == 0x007u);
    CHECK((wire.typeMask & 0x038u) == 0x000u);
    CHECK((wire.typeMask & 0x1C0u) == 0x000u);
    CHECK((wire.typeMask & 0x800u) == 0x800u);
}

void testYawWrapAndMapping() {
    const VelocityCommand command = makeCommand(Vec3::Zero(), Vec3::Zero(), 1.25, -0.4);
    for (double offset : {0.0, 0.4, -2.1, kPi, -kPi}) {
        const MavrosVelocitySetpoint wire = velocityCommandToMavrosSetpoint(command, offset);
        const double expected = wrapAngleRad(kPi * 0.5 - 1.25 - offset);
        CHECK_NEAR(wire.yawNedRad, expected, 1e-12);
        CHECK(std::abs(wire.yawNedRad) <= kPi + 1e-12);
        CHECK_NEAR(wire.yawRateNedRadps, 0.0, 0.0);
    }
}

void testNonFiniteInputsAreSanitized() {
    const VelocityCommand badVelocity =
        makeCommand(Vec3{std::nan(""), 0.0, 0.0}, Vec3::Zero(), 0.0);
    MavrosVelocitySetpoint wire = velocityCommandToMavrosSetpoint(badVelocity, 0.0);
    CHECK(wire.velocityNedMps.isZero(0.0));
    CHECK(wire.velocityNedMps.allFinite());
    CHECK(wire.typeMask == 2503);

    const VelocityCommand good = makeCommand(Vec3{0.1, 0.0, 0.2}, Vec3::Zero(), 0.0);
    wire = velocityCommandToMavrosSetpoint(good, std::nan(""));
    CHECK(wire.velocityNedMps.isZero(0.0));
    CHECK_NEAR(wire.yawNedRad, 0.0, 0.0);
    CHECK(wire.sequence == good.header.sequence);
    CHECK(wire.sessionId == good.header.sessionId);
    CHECK(wire.typeMask == 2503);

    wire = velocityCommandToMavrosSetpoint(good, std::numeric_limits<double>::infinity());
    CHECK(wire.velocityNedMps.isZero(0.0));
    CHECK(wire.typeMask == 2503);
}

}  // namespace

int main() {
    testMaskBits();
    testOldExpectedVectorsAndYaw();
    testArbitraryRotationAndAcceleration();
    testYawWrapAndMapping();
    testNonFiniteInputsAreSanitized();
    if (failures != 0) {
        std::cerr << "MavrosMapperTest FAILED: " << failures << " checks\n";
        return 1;
    }
    std::cout << "MavrosMapperTest PASS\n";
    return 0;
}
