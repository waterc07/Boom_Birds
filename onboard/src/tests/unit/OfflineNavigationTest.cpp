#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "application/CommandLine.hpp"
#include "mission/tasks/TagObservation.hpp"
#include "navigation/planning/EgoDetour.hpp"

namespace boomBirds {
namespace {

TEST(OfflineOptions, RejectsOnboardPlannerAndRecoveryInputs) {
    for (const auto& name : {"--ego-library", "--recovery-file", "--tag-camera", "--tag-frames"}) {
        const auto result = app::parseCoreCommandLine({"--mode", "onboard", "--config", "onboard.yaml", name, "a"});
        EXPECT_FALSE(result.ok);
        EXPECT_NE(result.error.find(name), std::string::npos);
    }
    const auto replay = app::parseCoreCommandLine({"--mode", "replay", "--config", "replay.yaml",
                                                   "--ego-library", "a.so", "--recovery-file", "trace.yaml"});
    ASSERT_TRUE(replay.ok) << replay.error;
    EXPECT_TRUE(std::filesystem::path(replay.options.egoLibrary).is_absolute());
    EXPECT_FALSE(app::parseCoreCommandLine(
        {"--mode", "simulation", "--config", "sim.yaml", "--recovery-file", "trace.yaml"}).ok);
    EXPECT_FALSE(app::parseCoreCommandLine(
        {"--mode", "onboard", "--config", "real.yaml", "--apply-recovery", "--recovery-file", "in"}).ok);
    EXPECT_FALSE(app::parseCoreCommandLine(
        {"--mode", "simulation", "--config", "sim.yaml", "--apply-recovery"}).ok);
    EXPECT_FALSE(app::parseCoreCommandLine(
        {"--mode", "replay", "--config", "dry.yaml", "--mission", "tag.yaml", "--tag-camera", "cam",
         "--replay-file", "data.jsonl"}).ok);
    EXPECT_THROW(navigation::loadEgoDetourPlanner("relative.so"), std::invalid_argument);
    EXPECT_THROW(navigation::loadEgoDetourPlanner("/missing/boom_birds/astar.so"), std::runtime_error);
}

struct NadirTest : testing::Test {
    RuntimeTime stamp = RuntimeTime::fromSeconds(1.0);
    NadirCamera camera{640, 480, 400, 400, 320, 240, 7, 0.12, 0.008};
    CapturePose pose{stamp, Vec3(2., 3., 0.8), 0., 0.8, stamp};
    TagObservation detection{stamp, "down", "april_tag", "tag36h11", 7,
                             {Vec2(310., 180.), Vec2(370., 180.), Vec2(370., 240.), Vec2(310., 240.)}};

    std::optional<TagLandingFixInput> fix() const {
        return projectNadirTag(camera, detection, pose, stamp + milliseconds(150), milliseconds(150));
    }
};

TEST_F(NadirTest, ImageTopIsForwardRightIsNegativeLeft) {
    auto result = fix();
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->targetEnuM.isApprox(Vec3(2.06, 2.96, 0.)));
    EXPECT_EQ(result->boardIdentity, "tag36h11:7");
    pose.yawEnuRad = std::acos(-1.) / 2;
    result = fix();
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->targetEnuM.isApprox(Vec3(2.04, 3.06, 0.)));
}

TEST_F(NadirTest, RejectsMissingEvidenceAndMixedClocks) {
    EXPECT_FALSE(projectNadirTag(camera, detection, pose, stamp + milliseconds(151), milliseconds(150)));
    EXPECT_FALSE(projectNadirTag(camera, detection, pose, stamp - milliseconds(1), milliseconds(150)));
    pose.rangeM.reset();
    EXPECT_FALSE(fix());
    pose.rangeM = 0.8;
    pose.rangeStamp = stamp - milliseconds(1);
    EXPECT_FALSE(fix());
    pose.rangeStamp = stamp;
    pose.stamp = stamp - milliseconds(1);
    EXPECT_FALSE(fix());
}

TEST_F(NadirTest, RejectsWrongIdentityAndGeometry) {
    detection.tagId = 8;
    EXPECT_FALSE(fix());
    detection.tagId = 7;
    detection.source = "front";
    EXPECT_FALSE(fix());
    detection.source = "down";
    detection.family = "tag16h5";
    EXPECT_FALSE(fix());
    detection.family = "tag36h11";
    pose.rangeM = 1.2;
    EXPECT_FALSE(fix());
    pose.rangeM = 0.8;
    std::swap(detection.corners[1], detection.corners[2]);
    EXPECT_FALSE(fix());
    detection.corners[0].x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(fix());
    camera.fx = 0;
    EXPECT_THROW(fix(), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds
