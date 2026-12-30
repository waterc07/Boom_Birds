#include <gtest/gtest.h>

#include <limits>
#include <numbers>

#include "hal/common/OdometryAdapter.hpp"

namespace boomBirds {
namespace {

TEST(OdometryAdapter, WorldVelocityIsNotRotatedTwice) {
    config::OdometryConfig config;
    OdometrySample sample{"odom", "base_link", Vec3::Zero(), rotationFromYaw(std::numbers::pi / 2), Vec3::UnitX()};
    const auto ego = adaptOdometry(config, sample);
    ASSERT_TRUE(ego);
    EXPECT_TRUE(ego->velocityEnuMps.isApprox(Vec3::UnitX()));
    config.source = config::OdometrySource::BodyFlu;
    auto body = adaptOdometry(config, sample);
    ASSERT_TRUE(body);
    EXPECT_TRUE(body->velocityEnuMps.isApprox(Vec3::UnitY()));
}

TEST(OdometryAdapter, RotatesImuOriginAndAppliesLeverArmOnce) {
    config::OdometryConfig config;
    config.source = config::OdometrySource::OpenVinsImu;
    config.worldFrame = "world";
    config.childFrame = "imu";
    OdometrySample sample{"world", "imu", Vec3(1, 2, 3), rotationFromYaw(std::numbers::pi / 2),
                          Vec3::UnitX(), Vec3(0, 0, 2)};
    EXPECT_FALSE(adaptOdometry(config, sample));
    config.bodyToImu = rotationFromYaw(-std::numbers::pi / 2);
    config.bodyOriginInImuM = Vec3(0.1, 0, 0);
    const auto result = adaptOdometry(config, sample);
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->positionEnuM.isApprox(Vec3(1, 2.1, 3)));
    EXPECT_TRUE(result->velocityEnuMps.isApprox(Vec3(-0.2, 1, 0)));
    EXPECT_NEAR(result->yawEnuRad, 0.0, 1e-12);
    sample.childFrame = "camera";
    EXPECT_FALSE(adaptOdometry(config, sample));
    sample.childFrame = "imu";
    sample.angular.z() = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(adaptOdometry(config, sample));
}

}  // namespace
}  // namespace boomBirds
