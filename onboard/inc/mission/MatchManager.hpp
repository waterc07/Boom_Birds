#pragma once

#include <optional>
#include <string>

#include "common/types/DataHeader.hpp"
#include "mission/ModuleState.hpp"

namespace boomBirds {

struct MatchConfig {
    bool enabled{false};
};

enum class MatchPhase { Unknown = 0, Idle = 1, Running = 2, Finished = 3 };

struct MatchSample {
    DataHeader header;
    MatchPhase phase{MatchPhase::Unknown};
    double remainingTimeS{0.0};
    bool valid{false};
};

struct MatchStatus {
    ModuleState state{ModuleState::DisabledByConfig};
    MatchPhase phase{MatchPhase::Unknown};
    std::optional<double> remainingTimeS;
    std::string reason;
};

/// 比赛状态与约束来源。与 EnergyManager 相同：运行期故障不自动转为测试关闭。
class MatchManager {
public:
    explicit MatchManager(MatchConfig config = {});

    void initialize();
    void update(const MatchSample& sample, RuntimeTime now, Duration staleAfter);
    void reportFault(const std::string& reason);
    [[nodiscard]] MatchStatus status() const;
    [[nodiscard]] bool enabledByConfig() const { return config_.enabled; }

private:
    MatchConfig config_;
    ModuleState state_{ModuleState::DisabledByConfig};
    MatchPhase phase_{MatchPhase::Unknown};
    std::optional<double> remainingTimeS_;
    std::string reason_;
};

}  // namespace boomBirds
