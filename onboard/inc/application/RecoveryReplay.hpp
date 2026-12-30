#pragma once

#include <yaml-cpp/yaml.h>

#include <string>
#include <vector>

#include "navigation/planning/RecoverySupervisor.hpp"
#include "navigation/planning/ShockDetector.hpp"
#include "runtime/FlightRuntime/StateSnapshot.hpp"

namespace boomBirds::app {

// 默认只记录决策。仅手动仿真或回放可显式接入任务层。
class RecoveryReplay {
public:
    RecoveryReplay(const std::string& file, std::uint64_t epoch, bool simulation = false);
    [[nodiscard]] bool needsRange() const { return simulatedRange_; }
    void supplyRange(RuntimeTime now, double rangeM);
    [[nodiscard]] std::string recordedInputs() const;
    navigation::RecoveryDecision observe(const StateSnapshot& snapshot, Duration navigationTimeout, Duration telemetryTimeout);
    [[nodiscard]] const std::string& trace() const { return trace_; }
    [[nodiscard]] std::size_t consumed() const { return next_; }

private:
    struct Sample {
        RuntimeTime time;
        std::optional<navigation::ImuSample> imu;
        std::optional<double> rangeM;
        bool flow{false};
        bool vioLost{false};
        bool probeReady{false};
        bool relockReady{false};
        bool vioRecovered{false};
        bool fix{false};
        bool tag{false};
        bool coupled{false};
    };

    std::vector<Sample> samples_;
    bool simulatedRange_{false};
    YAML::Node recording_;
    std::size_t next_{0};
    std::uint64_t epoch_;
    std::uint64_t lastCycle_{0};
    std::optional<std::uint64_t> frame_;
    std::optional<std::uint64_t> boot_;
    navigation::RecoveryInput input_;
    navigation::ShockDetector shock_;
    navigation::RecoverySupervisor supervisor_;
    std::string trace_;
};

}  // namespace boomBirds::app
