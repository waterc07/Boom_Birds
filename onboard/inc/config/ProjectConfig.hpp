#pragma once

#include <cstdint>

namespace boomBirds::config {

inline constexpr std::uint32_t kConfigSchemaVersion = 1;

#ifndef BB_VEHICLE_ID
#error "BB_VEHICLE_ID must be defined by the build system (for example -DBB_VEHICLE_ID=1)"
#endif

#ifndef BB_PLATFORM_ID
#define BB_PLATFORM_ID 1
#endif

/// 飞机编号只选择单机参数；平台与运行环境独立选择，不得用飞机编号推断计算平台。
inline constexpr std::uint32_t kVehicleId = static_cast<std::uint32_t>(BB_VEHICLE_ID);

enum class Platform : std::uint8_t {
    LinuxX86_64 = 1,
    RaspberryPi5 = 2,
    Rk3576 = 3,
};

inline constexpr std::uint32_t kPlatformId = static_cast<std::uint32_t>(BB_PLATFORM_ID);
inline constexpr Platform kPlatform =
    kPlatformId == 1 ? Platform::LinuxX86_64
    : kPlatformId == 2 ? Platform::RaspberryPi5
    : kPlatformId == 3 ? Platform::Rk3576
    : static_cast<Platform>(0);

static_assert(kPlatformId >= 1 && kPlatformId <= 3,
              "BB_PLATFORM_ID must be 1 (linux_x86_64), 2 (raspberry_pi5) or 3 (rk3576)");

[[nodiscard]] constexpr const char* platformName(Platform platform) {
    switch (platform) {
        case Platform::LinuxX86_64: return "linux_x86_64";
        case Platform::RaspberryPi5: return "raspberry_pi5";
        case Platform::Rk3576: return "rk3576";
    }
    return "unknown";
}

[[nodiscard]] constexpr const char* platformName() { return platformName(kPlatform); }

enum class ApplicationMode : std::uint8_t {
    Onboard = 0,
    Simulation = 1,
    Replay = 2,
};

[[nodiscard]] constexpr const char* toString(ApplicationMode mode) {
    switch (mode) {
        case ApplicationMode::Onboard: return "onboard";
        case ApplicationMode::Simulation: return "simulation";
        case ApplicationMode::Replay: return "replay";
    }
    return "unknown";
}

/// 当前版本仅在硬件相机/RKNN 等后端可选构建时用于编译期能力声明；
/// 业务模块不得用这些宏分支选择行为。
#ifndef BB_BUILD_ROS2
#define BB_BUILD_ROS2 0
#endif
inline constexpr bool kBuildRos2 = BB_BUILD_ROS2 != 0;

}  // namespace boomBirds::config
