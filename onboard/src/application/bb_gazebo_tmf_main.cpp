#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "simulation/gazebo/GazeboTmf.hpp"

int main(int argc, char** argv) {
    using Image = sensor_msgs::msg::Image;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("bb_gazebo_tmf");
    const auto zones = node->declare_parameter<int>("zones_per_side", 32);
    if (zones != 16 && zones != 32) {
        RCLCPP_ERROR(node->get_logger(), "zones_per_side must be 16 or 32");
        rclcpp::shutdown();
        return 2;
    }
    boomBirds::config::TmfConfig config;
    config.zonesPerSide = static_cast<std::uint8_t>(zones);
    const boomBirds::GazeboTmf sensor(config);
    const rclcpp::SensorDataQoS qos;
    auto publisher = node->create_publisher<Image>("/boom_birds/tmf_raw", qos);
    std::uint64_t sequence = 0;
    auto subscription = node->create_subscription<Image>(
        "/boom_birds/sim/tmf_axial", qos, [&](Image::ConstSharedPtr depth) {
            try {
                if (depth->encoding != "32FC1" || depth->is_bigendian) {
                    throw std::invalid_argument("expected little-endian 32FC1");
                }
                Image message;
                message.header = depth->header;
                message.encoding = "tmf8829_v1";
                message.height = message.width = zones;
                message.data = sensor.packet(depth->data, depth->width, depth->height, depth->step, ++sequence);
                publisher->publish(message);
            } catch (const std::invalid_argument& error) {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "%s", error.what());
            }
        });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
