#include <gtest/gtest.h>

#include <array>
#include <limits>

#include "perception/tof/TmfCapturePose.hpp"

namespace {
using namespace boomBirds;

DataHeader headerAt(int ms) {
    DataHeader header;
    header.sampleTime = RuntimeTime{milliseconds(ms)};
    header.valid = true;
    return header;
}

Sample<NavigationState> poseAt(int ms, double yawDeg = 0.0) {
    auto header = headerAt(ms);
    NavigationState nav;
    nav.header = header;
    nav.positionEnuM.x() = ms * 0.001;
    nav.velocityEnuMps.y() = ms * 0.01;
    nav.yawEnuRad = yawDeg * kPi / 180.0;
    nav.attitudeBodyFluToWorldEnu = rotationFromYaw(nav.yawEnuRad);
    return {header, nav};
}

TEST(TmfCapturePoseTest, InterpolatesPositionVelocityAndShortestRotationAtSampleTime) {
    const std::array history{poseAt(0, 170), poseAt(100, -170), poseAt(120, -160)};
    auto frame = headerAt(25);
    frame.receiveTime = RuntimeTime{milliseconds(119)};
    const auto capture = tmfCapturePose(history, frame);
    ASSERT_TRUE(capture);
    EXPECT_EQ(capture->header.sampleTime, frame.sampleTime);
    EXPECT_NEAR(capture->positionEnuM.x(), 0.025, 1e-10);
    EXPECT_NEAR(capture->velocityEnuMps.y(), 0.25, 1e-10);
    EXPECT_NEAR(capture->yawEnuRad, 175.0 * kPi / 180.0, 1e-10);
    EXPECT_NEAR(yawFromRotation(capture->attitudeBodyFluToWorldEnu), capture->yawEnuRad, 1e-10);
}

TEST(TmfCapturePoseTest, AcceptsExactSamplesButRejectsExtrapolationAndLongGap) {
    const std::array history{poseAt(10), poseAt(111)};
    EXPECT_TRUE(tmfCapturePose(history, headerAt(10)));
    EXPECT_TRUE(tmfCapturePose(history, headerAt(111)));
    EXPECT_FALSE(tmfCapturePose(history, headerAt(9)));
    EXPECT_FALSE(tmfCapturePose(history, headerAt(112)));
    EXPECT_FALSE(tmfCapturePose(history, headerAt(40)));
    EXPECT_FALSE(tmfCapturePose({}, headerAt(10)));
}

TEST(TmfCapturePoseTest, RejectsBothExactAndInterpolatedPosesBeforeResetOrDataLoss) {
    const auto rejects = [](Sample<NavigationState> middle) {
        const std::array history{poseAt(10), middle, poseAt(80)};
        EXPECT_FALSE(tmfCapturePose(history, headerAt(10)));
        EXPECT_FALSE(tmfCapturePose(history, headerAt(20)));
        EXPECT_FALSE(tmfCapturePose(history, headerAt(60)));
        EXPECT_TRUE(tmfCapturePose(history, headerAt(80)));
    };
    auto middle = poseAt(40);
    middle.header.epoch = 1;
    rejects(middle);
    middle = poseAt(40);
    middle.value.frameResetEpoch = 1;
    rejects(middle);
    middle = poseAt(40);
    middle.header.sourceId = 2;
    rejects(middle);
    middle = poseAt(40);
    middle.header.valid = false;
    rejects(middle);
    middle = poseAt(40);
    middle.value.attitudeBodyFluToWorldEnu.w() = std::numeric_limits<double>::quiet_NaN();
    rejects(middle);
}

}  // namespace
