#pragma once

#include <cstdint>

#include "common/types/Time.hpp"

namespace boomBirds::config {

enum class OutputAuthorization : std::uint8_t {
    DryRun = 0,          ///< 只接收并记录，绝不写入任何真实链路。
    SimulationOnly = 1,  ///< 只允许仿真内 sink。
    RealHardware = 2,    ///< 必须同时满足显式配置与硬件准入门槛。
    // 以下两项仅由 OnboardDriver 在显式 --environment sitl|sih 时设置，不能从 YAML 解析；
    // 强制 hardware_verified=false / allow_real_output=false，且只接受 TestOnlyMavros sink。
    TestOnlySitl = 3,    ///< 显式 SITL 环境的 test-only 本地 MAVROS 输出。
    TestOnlySih = 4,     ///< 显式 SIH 环境的 test-only 本地 MAVROS 输出。
};

[[nodiscard]] inline bool isTestOnlyAuthorization(OutputAuthorization authorization) {
    return authorization == OutputAuthorization::TestOnlySitl ||
           authorization == OutputAuthorization::TestOnlySih;
}

[[nodiscard]] inline const char* toString(OutputAuthorization authorization) {
    switch (authorization) {
        case OutputAuthorization::DryRun: return "dry_run";
        case OutputAuthorization::SimulationOnly: return "simulation_only";
        case OutputAuthorization::RealHardware: return "real_hardware";
        case OutputAuthorization::TestOnlySitl: return "test_only_sitl";
        case OutputAuthorization::TestOnlySih: return "test_only_sih";
    }
    return "unknown";
}

struct OutputGateConfig {
    OutputAuthorization authorization{OutputAuthorization::DryRun};
    bool hardwareVerified{false};  ///< 仅当真实链路经过台架/实机验收后才可配置为 true。
    Duration maxCommandAge{milliseconds(60)};
    Duration futureTolerance{milliseconds(30)};
    Duration maxTelemetryAge{milliseconds(150)};
    Duration maxNavigationAge{milliseconds(150)};
    Duration minPrestream{seconds(2.0)};
    bool requirePrestream{true};
    bool requireOffboardReadback{true};
    std::uint32_t expectedProducerId{1};
};

}  // namespace boomBirds::config
