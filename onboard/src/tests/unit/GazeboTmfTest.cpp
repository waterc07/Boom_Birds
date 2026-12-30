#include <gtest/gtest.h>

#include <cstring>
#include <limits>

#include "perception/tof/TmfInputContract.hpp"
#include "simulation/gazebo/GazeboTmf.hpp"

namespace boomBirds {
namespace {

TEST(GazeboTmfTest, SlantMatchesProjectionForBothGridsAndPaddedRows) {
    for (int zones : {16, 32}) {
        config::TmfConfig config;
        config.zonesPerSide = zones;
        const Tmf8829Geometry geometry(config);
        const GazeboTmf sensor(config);
        std::vector<float> image(132 * 96, 1.0F);
        const auto bytes = sensor.packet({reinterpret_cast<const std::uint8_t*>(image.data()), image.size() * 4},
                                         128, 96, 132 * 4, 42);
        const auto result = decodeTmfImageV1(bytes.data(), bytes.size(), zones, zones, 0, 0,
                                             "tmf8829_v1", {}, config);
        ASSERT_TRUE(result.accepted) << result.reason;
        EXPECT_EQ(result.frame.header.sequence, 42U);
        EXPECT_FALSE(result.frame.noReturnConfirmed);
        for (std::size_t i = 0; i < geometry.zoneCount(); ++i) {
            EXPECT_NEAR(result.frame.encodedValues[i] * geometry.axialFactor()[i], 1000.0, 0.501);
            EXPECT_TRUE(result.frame.zoneValidMask[i]);
        }
    }
}

TEST(GazeboTmfTest, OnlyConfirmedFarClippingOrOutOfRangeIsClear) {
    const GazeboTmf sensor(config::TmfConfig{});
    std::vector<float> image(128 * 96, std::numeric_limits<float>::infinity());
    const auto pixels = std::span(reinterpret_cast<const std::uint8_t*>(image.data()), image.size() * 4);
    auto read = [&]() {
        auto bytes = sensor.packet(pixels, 128, 96, 512, 1);
        auto result = decodeTmfImageV1(bytes.data(), bytes.size(), 32, 32, 0, 0, "tmf8829_v1", {}, {});
        EXPECT_TRUE(result.accepted) << result.reason;
        return result.frame;
    };
    image[130] = 2.31F;
    EXPECT_TRUE(read().noReturnConfirmed);
    image[130] = std::numeric_limits<float>::quiet_NaN();
    image[134] = 0;
    image[138] = -std::numeric_limits<float>::infinity();
    const auto frame = read();
    ASSERT_EQ(frame.zoneValidMask.size(), 1024U);
    EXPECT_FALSE(frame.noReturnConfirmed);
    EXPECT_EQ(frame.zoneValidMask[0] + frame.zoneValidMask[1] + frame.zoneValidMask[2], 0);
    EXPECT_TRUE(frame.zoneValidMask[3]);
    EXPECT_THROW((void)sensor.packet(pixels, 128, 96, 512, 0), std::invalid_argument);
    EXPECT_THROW((void)sensor.packet(pixels, 128, 96, 508, 2), std::invalid_argument);
    EXPECT_THROW((void)sensor.packet(pixels.first(4), 128, 96, 512, 2), std::invalid_argument);
    EXPECT_THROW((void)sensor.packet(pixels, 32, 96, 512, 2), std::invalid_argument);
}

}  // namespace
}  // namespace boomBirds
