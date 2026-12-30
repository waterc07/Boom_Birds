#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds::navigation {

/// 旧任务 JSON / 航点路线校验错误。输入非法显式失败，不做静默修正。
class RouteError : public std::invalid_argument {
public:
    explicit RouteError(const std::string& message) : std::invalid_argument(message) {}
};

// 27UC 场地常量（旧 config/environments/27uc.json 与 maps/rmuc2027_clearance.py）。
// 位置为场地 ENU 米，高度零点为蓝方 P01 静置质心。
inline constexpr double kHomeEnuXM = 0.898025661574556;
inline constexpr double kHomeEnuYM = 1.0253048821881345;
inline constexpr double kHomeEnuZM = 1.8418814352245665;
inline constexpr double kMinAglM = 0.20;
inline constexpr double kMinHeightM = kMinAglM - kHomeEnuZM;  // 相对 P01 的最低高度（旧 MIN_HEIGHT）
inline constexpr double kMaxWaypointSpeedMps = 3.375;
inline constexpr double kMinWaypointSpeedMps = 0.50;
inline constexpr double kMaxWaypointHoldS = 5.0;
inline constexpr double kMinHorizontalSpacingM = 0.25;
inline constexpr double kMinFaultLegDistanceM = 2.5;
inline constexpr double kMinFaultLegSpeedMps = 0.85;
inline constexpr double kMinGapS = 0.25;
inline constexpr double kMaxGapS = 6.0;
inline constexpr double kPlanMinXM = -13.9;
inline constexpr double kPlanMaxXM = 13.9;
inline constexpr double kPlanMinYM = -7.4;
inline constexpr double kPlanMaxYM = 7.4;
inline constexpr double kPlanMaxHeightM = 0.85;
inline constexpr std::size_t kMaxPlanPoints = 12;
inline constexpr std::size_t kMaxPlanNameCodePoints = 32;
inline constexpr double kYawArrivalToleranceRad = 6.0 * 3.14159265358979323846 / 180.0;
inline constexpr double kReturnApproachSpeedMps = 0.46;  // 旧 home/finalLeg 上限
inline constexpr double kReturnWaypointSpeedCapMps = 1.52;

/// 阵营对应的 P01 坐标：红方为蓝方 P01 关于原点的中心对称点。
[[nodiscard]] Vec3 homeForTeam(std::string_view team);

enum class RouteGuidanceMode : std::uint8_t { Waypoints = 0, Moving = 1, Crossing = 2, Manual = 3 };
[[nodiscard]] const char* toString(RouteGuidanceMode mode);

/// 旧航点文件（mission.json）中的单个航点：x/y 为 27UC 场地绝对 ENU 水平坐标（x 东、y 北，米），
/// heightM 为相对起飞静置点（HOME[2]）的相对高度；yawDeg 可选（旧 yaw 为度，归一化到 [-180,180)）。
struct WaypointPlanPoint {
    double xM{0.0};
    double yM{0.0};
    double heightM{0.0};
    double speedMps{0.0};
    double holdTimeS{0.0};
    std::optional<double> yawDeg{};
};

/// 旧 27UC waypoint mission JSON 的离线可移植子集。
/// 不含 simulation-only 的 moving/crossing/manual 布障、observe/attack 固定观测与 CAD 净空。
struct WaypointPlan {
    std::string name;
    std::vector<WaypointPlanPoint> points;
    int faultIndex{0};  ///< 0 或 1-based 航点序号
    double gapS{0.0};
    std::string team{"blue"};
    bool radarBoard{false};
    std::optional<int> tmfSize{};
    bool obstacle{false};
};

/// 旧 `boom-birds.route.v1` 的 27UC 路线任务（routePackage/readRoute 的导航子集）。
struct RouteTask {
    std::string terrain{"27uc"};  ///< 仅支持 27uc；flat 观测路线显式未迁移
    std::string name;
    std::vector<WaypointPlanPoint> points;
    std::string team{"blue"};
    int tmfSize{32};
    bool radarBoard{true};
    RouteGuidanceMode guidance{RouteGuidanceMode::Waypoints};
};

/// 供轨迹层执行的路点：绝对场地 ENU 位置；yawEnuRad 为空沿用旧“航向随航迹”语义。
struct RouteWaypoint {
    Vec3 positionEnuM{Vec3::Zero()};
    std::optional<double> yawEnuRad{};
    double speedMps{0.0};
    double holdTimeS{0.0};
};

/// 到达航点后的行为：直接回 home 降落（新 MissionDefinition 语义），
/// 或按旧 ReturnPath 逆序经过前序航点与进近点再回 home（旧 waypoint 任务）。
enum class ReturnMode : std::uint8_t { DirectToHome = 0, ReverseWaypoints = 1 };

/// 轨迹播放器的路线定义。homePositionEnuM 为地面点，所有位置均为场地 ENU 米。
struct RoutePlan {
    std::string name;
    Vec3 homePositionEnuM{Vec3::Zero()};
    double homeYawEnuRad{0.0};
    std::vector<RouteWaypoint> waypoints;
    double positionToleranceM{0.10};
    double speedToleranceMps{0.15};
    double takeoffSpeedMps{0.30};
    double landingSpeedMps{0.25};
    double returnSpeedMps{0.30};
    double yawToleranceRad{kYawArrivalToleranceRad};
    bool landAtEnd{true};
    ReturnMode returnMode{ReturnMode::DirectToHome};
    std::optional<Vec2> approachPointEnuM{};  ///< 旧返航进近点（水平 ENU）；为空不插入
};

/// 返航路径中的一段：目标位置、速度上限，以及是否为进近点（进近点用 homeYaw）。
struct ReturnLeg {
    Vec3 targetPositionEnuM{Vec3::Zero()};
    double speedMps{0.0};
    bool approach{false};
};

/// 校验 RoutePlan 的有限性/范围/正速度；不校验 name 非空（MissionDefinition 允许空名）。
void validateRoutePlan(const RoutePlan& plan);

/// 生成旧式返航段：逆序经过前序航点，再进近点（若有）。DirectToHome 返回空。
/// 逆序目标 j 的速度 = min(returnSpeedMps, waypoints[j+1].speedMps)（旧返回航段口径）。
[[nodiscard]] std::vector<ReturnLeg> buildReturnLegs(const RoutePlan& plan);

/// 从现有 mission/MissionDefinition 构造 RoutePlan：统一 transitSpeed，按定义 yaw，直接回 home。
[[nodiscard]] RoutePlan routePlanFromMissionDefinition(const MissionDefinition& definition);

/// 仅当 RoutePlan 能无损表达为 MissionDefinition 时返回（所有航点 yaw 已定义且速度一致、
/// 直接回 home、无进近点）；否则返回 nullopt 并在 reason 中说明原因。
[[nodiscard]] std::optional<MissionDefinition> toMissionDefinition(const RoutePlan& plan,
                                                                   std::string& reason);

/// 旧 waypoint mission JSON 文本/文件 → 校验后的 WaypointPlan。
/// 校验：name 1..32 个可见 Unicode 码点、1..12 航点、x/y 边界、height 边界、speed、hold、可选 yaw、
/// 水平间距 >=0.25 m、fault 0..N、故障段 >=2.5 m 且速度 >=0.85 m/s、gap 0.25..6 s。
/// 不迁 CAD 净空/布障扫掠/固定观测；遇到 moving/crossing/manual/observe/attack 等显式报错。
[[nodiscard]] WaypointPlan parseWaypointPlanJson(std::string_view json);
[[nodiscard]] WaypointPlan loadWaypointPlanFile(const std::filesystem::path& path);

/// 旧 `boom-birds.route.v1` JSON 文本/文件 → RouteTask。仅支持 terrain=27uc 的 waypoint 路线；
/// flat 观测路线与 observe/attack/editable 字段显式报错（未迁移）。
[[nodiscard]] RouteTask parseRoutePackageJson(std::string_view json);
[[nodiscard]] RouteTask loadRoutePackageFile(const std::filesystem::path& path);

/// 旧 WaypointPlan → 可执行 RoutePlan 所需的新栈参数（旧 plan 不含这些物理参数，必须显式给出）。
/// homePositionEnuM 的 z 作为航点高度基准（x/y 仅用于返航/进近几何与 home）；旧 plan 的 x/y 已是
/// 场地绝对水平坐标，转换时不叠加 home.x/home.y。
struct WaypointPlanRouteOptions {
    Vec3 homePositionEnuM{Vec3::Zero()};
    double homeYawEnuRad{0.0};
    double landingSpeedMps{0.25};
    double positionToleranceM{0.10};
    double speedToleranceMps{0.15};
    double yawToleranceRad{kYawArrivalToleranceRad};
    double returnSpeedMps{kReturnWaypointSpeedCapMps};
    double approachDistanceM{1.25};
};

/// 旧 WaypointPlan → RoutePlan：位置为 (x, y, home.z + h)，返回航点逆序 + 进近点。
/// takeoffSpeed = 首航点速度（旧 WaypointMission 以 points[0].speed 起步）。
[[nodiscard]] RoutePlan routePlanFromWaypointPlan(const WaypointPlan& plan,
                                                  const WaypointPlanRouteOptions& options);

}  // namespace boomBirds::navigation
