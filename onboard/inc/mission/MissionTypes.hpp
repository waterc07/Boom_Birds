#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"

namespace boomBirds {

namespace navigation {
struct RoutePlan;
}

enum class MissionState : std::uint8_t {
    Idle = 0,
    Active = 1,
    Completed = 2,
    Failed = 3,
    Cancelled = 4,
};

enum class MissionPhase : std::uint8_t {
    Idle = 0,
    Takeoff = 1,
    Transit = 2,
    Hold = 3,
    Landing = 4,
    WaitDisarm = 5,
    Completed = 6,
    Cancelled = 7,
    Failed = 8,
};

[[nodiscard]] inline const char* toString(MissionState state) {
    switch (state) {
        case MissionState::Idle: return "idle";
        case MissionState::Active: return "active";
        case MissionState::Completed: return "completed";
        case MissionState::Failed: return "failed";
        case MissionState::Cancelled: return "cancelled";
    }
    return "unknown";
}

[[nodiscard]] inline const char* toString(MissionPhase phase) {
    switch (phase) {
        case MissionPhase::Idle: return "idle";
        case MissionPhase::Takeoff: return "takeoff";
        case MissionPhase::Transit: return "transit";
        case MissionPhase::Hold: return "hold";
        case MissionPhase::Landing: return "landing";
        case MissionPhase::WaitDisarm: return "wait_disarm";
        case MissionPhase::Completed: return "completed";
        case MissionPhase::Cancelled: return "cancelled";
        case MissionPhase::Failed: return "failed";
    }
    return "unknown";
}

struct Waypoint {
    Vec3 positionEnuM{Vec3::Zero()};
    double yawEnuRad{0.0};
    double holdTimeS{0.0};
};

/// 旧 flight_tasks 任务包步骤动作（takeoff 参考系）。仅当 mission YAML 含 task 段时存在；
/// 当前 MissionManager 只消费由这些步骤映射出的 waypoints，不执行 Tag 对准/末段 Tag 降落。
enum class MissionStepAction : std::uint8_t {
    Hold = 0,
    Move = 1,
    Turn = 2,
    Waypoint = 3,
    Land = 4,
};

[[nodiscard]] inline const char* toString(MissionStepAction action) {
    switch (action) {
        case MissionStepAction::Hold: return "hold";
        case MissionStepAction::Move: return "move";
        case MissionStepAction::Turn: return "turn";
        case MissionStepAction::Waypoint: return "waypoint";
        case MissionStepAction::Land: return "land";
    }
    return "unknown";
}

/// 任务包单步。字段只在对应 action 下有效，其余保持 0/false（MissionLoader 严格校验字段集合）：
/// - Hold: durationS (s, >=0) + requireTag；
/// - Move: forwardM（相对起飞原点向前 +x，米）；
/// - Turn: yawDeg（相对当前航向的偏航角，度）；
/// - Waypoint: forwardM/leftM（相对起飞原点向前 +x、向左 +y，米）；
/// - Land: 仅允许作为最后一步，旧任务包要求恰好 {"action": "land"}。
struct MissionStep {
    MissionStepAction action{MissionStepAction::Land};
    double durationS{0.0};
    bool requireTag{false};
    double forwardM{0.0};
    double leftM{0.0};
    double yawDeg{0.0};
};

/// 旧任务包飞行包线（旧字段名见注释）。当前新栈只校验/保留；除由顶层字段映射的限速/容差外，
/// 这些逐任务包参数尚无运行时消费者（加速度/偏航速率仍用 ApplicationConfig.algorithm.velocity）。
struct TaskLimits {
    double maxAccelerationMps2{0.0};        ///< max_accel_m_s2
    double maxYawRateRadps{0.0};            ///< max_yaw_rate_rad_s
    double maxYawAccelerationRadps2{0.0};   ///< max_yaw_accel_rad_s2
    double yawToleranceRad{0.0};            ///< yaw_tolerance_rad
    double settleS{0.0};                    ///< settle_s
    double stageTimeoutS{0.0};              ///< stage_timeout_s
    double maxRadiusM{0.0};                 ///< max_radius_m
    double ceilingMarginM{0.0};             ///< ceiling_margin_m
    bool continuousFinalDescent{false};     ///< continuous_final_descent（旧可选字段，缺省 false）
};

/// 旧任务包下视 Tag 末段对准/降落参数。Tag 检测与 TagLandingFix 状态机尚未迁移到新栈，
/// 本块只做迁移保真与严格校验，不得据此声称 Tag 降落能力已实现。
struct TagLandingParameters {
    double timeoutS{0.0};          ///< tag_timeout_s
    double acquireTimeoutS{0.0};   ///< tag_acquire_timeout_s
    double lossTimeoutS{0.0};      ///< tag_loss_timeout_s
    double alignM{0.0};            ///< tag_align_m
    double alignS{0.0};            ///< tag_align_s
    double maxCorrectionM{0.0};    ///< max_tag_correction_m
    double maxGroundErrorM{0.0};   ///< max_tag_ground_error_m
};

/// 旧任务包末段降落剖面（旧字段名见注释）。当前未迁移到新 Landing 控制器，仅保留/校验。
struct TaskLandingParameters {
    double maxXySpeedMps{0.0};       ///< max_landing_xy_m_s
    double flareHeightM{0.0};        ///< flare_height_m
    double flareSpeedMps{0.0};       ///< flare_speed_m_s
    double finalLandHeightM{0.0};    ///< final_land_height_m
    double finalLandConfirmS{0.0};   ///< final_land_confirm_s
    double finalLandTimeoutS{0.0};   ///< final_land_timeout_s
};

/// 旧 flight_tasks/*.yaml 任务包的迁移表示（仅在 mission YAML 含可选 task 段时存在）。
/// 映射（loadMissionDefinition 交叉校验）：
/// - height_m -> 首航点相对 home 的 z（任务包航点必须在同一高度层）；
/// - max_speed_m_s -> takeoff_speed_mps/transit_speed_mps；stable_speed_m_s -> speed_tolerance_mps；
/// - position_tolerance_m / landing_speed_m_s / land_at_end -> 同名顶层字段；
/// - steps -> waypoints 的静态映射规则见 onboard/config/missions/README.md。
/// 显式下视回放使用 tag/landing 参数，普通航点和路线入口不执行 Tag 降落。
struct MissionTaskPack {
    std::string kind;                    ///< 当前仅支持 "tag_landing"
    std::string source;                  ///< 迁移来源（旧任务包相对路径），仅用于溯源/审计
    TaskLimits limits;
    TagLandingParameters tag;
    TaskLandingParameters landing;
    std::vector<MissionStep> steps;
};

/// 任务定义。hover 是单航点特例；所有位置为场地 ENU 米，yaw 为 ENU 航向弧度。
/// task 为空表示纯航点任务（hover/waypoint）；非空表示由旧任务包迁移、带飞行包线与步骤声明。
struct MissionDefinition {
    std::string name;
    Vec3 homePositionEnuM{Vec3::Zero()};  ///< 起飞/返航落地点（地面高度）。
    double homeYawEnuRad{0.0};
    std::vector<Waypoint> waypoints;
    double positionToleranceM{0.10};
    double speedToleranceMps{0.15};
    double takeoffSpeedMps{0.30};
    double transitSpeedMps{0.30};
    double landingSpeedMps{0.25};
    std::optional<double> px4SimLandingSpeedMps;
    bool landAtEnd{true};
    std::optional<MissionTaskPack> task;  ///< 旧任务包迁移载荷；无 task 段时为空。
    /// 可选旧路线计划（mission.json / boom-birds.route.v1）：非空时 MissionManager 委托
    /// TrajectoryReferencePlayer 执行每航点速度/可选 yaw/逆序返航/进近；definition 的
    /// waypoints 仍填充用于状态/校验与兼容。保持共享只读所有权，可跨命令复制。
    std::shared_ptr<const navigation::RoutePlan> route;
};

struct MissionCommand {
    enum class Type : std::uint8_t { Start = 0, Cancel = 1, Land = 2 };
    Type type{Type::Start};
    MissionDefinition definition;
    std::string reason;
};

struct MissionStatus {
    MissionState state{MissionState::Idle};
    MissionPhase phase{MissionPhase::Idle};
    std::uint64_t missionId{0};
    std::string reason;
};

}  // namespace boomBirds
