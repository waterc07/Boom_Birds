#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "mission/IMissionSource.hpp"
#include "mission/MissionTypes.hpp"
#include "mission/tasks/TagFlightTask.hpp"

namespace boomBirds {

namespace navigation {
class TrajectoryReferencePlayer;
struct RecoveryDecision;
}

/// 本机任务生命周期与参考生成。不负责架次分配、机库机械/充电调度或其他飞机。
/// 只输出 MissionReference；不直接修改 Navigation/FlightSession 内部状态。
class MissionManager {
public:
    explicit MissionManager(std::unique_ptr<IMissionSource> source);
    ~MissionManager();

    MissionManager(const MissionManager&) = delete;
    MissionManager& operator=(const MissionManager&) = delete;

    /// 外部注入的取消/降落命令；Start 通过来源或 submit 进入。
    /// 活动任务期间收到新 Start 时保留当前任务并拒绝替换，原因保存在 lastCommandReason()。
    void submit(MissionCommand command);

    /// 每个控制周期调用一次。轮询来源、推进任务阶段并生成参考；未活动时 header.valid=false。
    /// sessionActive 为 false（Wait 预发送）时不推进航点/保持计时。
    /// guardBlocked 仅在非降落阶段生效：保留当前位置目标并冻结任务进度。
    MissionReference update(RuntimeTime now, const NavigationState& navigation,
                            const VehicleTelemetry& telemetry, bool sessionActive,
                            bool guardBlocked, const TagTaskInput* tagInput = nullptr,
                            const navigation::RecoveryDecision* recovery = nullptr);
    void configureTagReplay(TagTaskRuntimeConfig config);
    [[nodiscard]] const std::optional<TagTaskOutput>& tagDecision() const { return tagDecision_; }

    void fail(const std::string& reason);
    void reset();

    [[nodiscard]] MissionStatus status() const;
    [[nodiscard]] MissionState state() const { return state_; }
    [[nodiscard]] MissionPhase phase() const { return phase_; }
    [[nodiscard]] std::uint64_t missionId() const { return missionId_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] const MissionDefinition& definition() const { return definition_; }
    [[nodiscard]] std::string sourceName() const;
    /// 路线任务当前是否处于旧式逆序返航阶段（非路线任务恒 false）；供避障 leg 元数据使用。
    [[nodiscard]] bool returning() const;
    /// 当前航点索引（路线任务为 outbound 索引；普通任务为内部 waypointIndex_）。
    [[nodiscard]] std::size_t waypointIndex() const { return waypointIndex_; }
    [[nodiscard]] MissionSourceState sourceState() const;
    [[nodiscard]] std::string sourceReason() const;
    [[nodiscard]] const std::string& lastCommandReason() const { return lastCommandReason_; }

private:
    void startMission(const MissionDefinition& definition, std::uint64_t nowMs);
    void transition(MissionPhase phase, const std::string& reason = "");
    void setFailed(const std::string& reason);
    void advanceWaypoint(RuntimeTime now);

    std::unique_ptr<IMissionSource> source_;
    MissionDefinition definition_;
    MissionState state_{MissionState::Idle};
    MissionPhase phase_{MissionPhase::Idle};
    std::uint64_t missionId_{0};
    std::string reason_;
    std::string lastCommandReason_;
    std::vector<Waypoint>::size_type waypointIndex_{0};
    std::optional<RuntimeTime> holdSince_;
    std::optional<RuntimeTime> lastUpdate_;
    std::uint64_t referenceSequence_{0};
    /// 旧路线任务：definition.route 非空时委托 TrajectoryReferencePlayer 推进阶段/参考；
    /// 普通 waypoint/task 任务保持既有实现。仅在控制线程访问。
    std::unique_ptr<navigation::TrajectoryReferencePlayer> routePlayer_;
    bool routeStarted_{false};
    std::optional<TagTaskRuntimeConfig> tagConfig_;
    std::unique_ptr<TagFlightTask> tagTask_;
    std::optional<TagTaskOutput> tagDecision_;
    MissionReference updateRecovery(RuntimeTime now, const NavigationState& navigation,
                                    const VehicleTelemetry& telemetry, const navigation::RecoveryDecision& recovery);
    MissionReference updateTag(const TagTaskInput& input);
};

}  // namespace boomBirds
