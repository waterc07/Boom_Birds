#pragma once

#include <cstdint>
#include <string>

#include "config/AlgorithmConfig.hpp"
#include "config/OutputConfig.hpp"
#include "config/ProjectConfig.hpp"
#include "config/SensorConfig.hpp"

namespace boomBirds::config {

struct LoggingConfig {
    std::string directory{"logs"};
    std::uint32_t queueCapacity{4096};
    std::string level{"info"};
    bool console{false};
    Duration flushTimeout{seconds(2.0)};
};

enum class MissionSourceKind : std::uint8_t {
    Config = 0,
    Simulation = 1,
    Dock = 2,
};

struct ApplicationConfig {
    ApplicationMode mode{ApplicationMode::Onboard};
    LoggingConfig logging;
    SensorConfig sensor;
    AlgorithmConfig algorithm;
    OutputGateConfig output;
    std::string calibrationFile;
    MissionSourceKind missionSource{MissionSourceKind::Config};
    std::string missionFile;
    std::string mavrosNamespace{"/mavros"};
    std::string replayFile;
    std::string replayOutputDirectory;
    bool allowRealOutput{false};  ///< 仅命令行显式授权；仍须配置与硬件门槛同时满足。
    std::string configPath;
};

}  // namespace boomBirds::config
