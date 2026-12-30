#pragma once

#include <optional>
#include <string>

#include "common/types/DataHeader.hpp"
#include "mission/ModuleState.hpp"

namespace boomBirds {

struct EnergyConfig {
    bool enabled{false};
};

struct EnergySample {
    DataHeader header;
    double remainingEnergyJ{0.0};
    bool valid{false};
};

struct EnergyStatus {
    ModuleState state{ModuleState::DisabledByConfig};
    std::optional<double> remainingEnergyJ;
    std::string reason;
};

/// 机载能源状态约束。前期可显式禁用；启用后运行期故障保持 Fault，不允许自动降级为 DisabledByConfig。
class EnergyManager {
public:
    explicit EnergyManager(EnergyConfig config = {});

    void initialize();
    void update(const EnergySample& sample, RuntimeTime now, Duration staleAfter);
    void reportFault(const std::string& reason);
    [[nodiscard]] EnergyStatus status() const;
    [[nodiscard]] bool enabledByConfig() const { return config_.enabled; }

private:
    EnergyConfig config_;
    ModuleState state_{ModuleState::DisabledByConfig};
    std::optional<double> remainingEnergyJ_;
    std::string reason_;
};

}  // namespace boomBirds
