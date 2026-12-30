#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "perception/tof/ForwardGuard.hpp"

namespace boomBirds {

/// 控制周期开始时获取的一次性一致只读视图。业务计算只读取该快照，不再回查可能已被其他线程更新的总线。
struct StateSnapshot {
    RuntimeTime cycleTime{};
    std::uint64_t cycleIndex{0};

    bool hasTelemetry{false};
    bool hasNavigation{false};
    VehicleTelemetry telemetry;
    NavigationState navigation;
    TmfObservation tmf;
    std::optional<NavigationState> tmfCapture;  ///< 本帧采样时刻的导航位姿，Guard 与回波图共用。
    bool hasTmf{false};
    bool tmfIsNew{false};
    TmfInputState tmfInputState{TmfInputState::Stale};

    MissionReference missionReference;
    ForwardGuardResult guard;
    bool guardBlocked{false};
    /// 导航避障监督（algorithm.avoidance.enabled）本周期结果；未启用时保持默认。
    bool avoidanceActive{false};
    std::string avoidanceMode;      ///< 旧 AvoidanceMode 名称（clear/slow/stop/retreat/detour/retry/latched）。
    std::string avoidanceReason;
    std::size_t obstacleCloudSize{0};  ///< 本周期 TMF 回波投影点云点数（不含静态表面过滤）。
    std::uint64_t missionId{0};
    std::uint64_t sessionId{0};  ///< 生成该快照时的当前会话；输出线程用于拒绝旧快照+新会话组合。

    std::vector<std::string> issues;
};

}  // namespace boomBirds
