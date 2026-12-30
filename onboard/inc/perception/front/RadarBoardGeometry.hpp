#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

#include "common/types/Geometry.hpp"
#include "perception/front/FrontTeam.hpp"

namespace boomBirds::front {

/// 27UC 雷达防护板几何，与旧 flight/perception/rmuc2027_radar_board.py 同源。
/// 板面正对场内；板内坐标 +U 水平向右、+V 竖直向上（m）；两块板中心在 U=-1/+1，共面。
inline constexpr const char* kRadarBoardDesign = "BB-R7-1120-v1";
inline constexpr double kRadarPanelSizeUM = 1.120;
inline constexpr double kRadarPanelSizeVM = 0.320;
inline constexpr double kRadarCornerM = 0.012;
inline constexpr double kRadarDotRadiusM = 0.090;
inline constexpr double kRadarPanelCenterU = 1.0;
/// 七点 (U,V) 米，来自旧 DOTS：左四右三；点间纵向 ±0.05 m，横向跨度 2.8 m。
inline constexpr std::array<std::array<double, 2>, 7> kRadarDots = {{
    {{-1.400, 0.05}}, {{-1.135, -0.05}}, {{-0.865, 0.05}}, {{-0.600, 0.05}},
    {{0.600, -0.05}}, {{0.935, 0.05}}, {{1.400, -0.05}}}};

enum class RadarSurveySource : std::uint8_t { Simulation = 0, Surveyed = 1 };
[[nodiscard]] const char* toString(RadarSurveySource source) noexcept;

/// 板面测绘记录。旧 JSON 键：design、{blue|red}.source/platform_center_m/face_center_m/inward_deg。
/// center 为两板印刷面中心连线的中点；inward_deg 为场内法向相对 +X 的方位角（逆时针为正）。
struct RadarBoardSurvey {
    Team team{Team::Blue};
    Vec3 platformCenterM{Vec3::Zero()};
    Vec3 faceCenterM{Vec3::Zero()};
    double inwardDeg{0.0};
    RadarSurveySource source{RadarSurveySource::Simulation};
};

struct RadarBoard {
    Team team{Team::Blue};
    Vec3 centerM{Vec3::Zero()};
    Vec3 right{Vec3::UnitY()};   ///< 世界系水平向右轴（由 normal 与 UP 叉积）
    Vec3 normal{Vec3::UnitX()};  ///< 场内法向（水平）
    double deckZM{0.0};          ///< 平台面中心高度（m）
    RadarSurveySource source{RadarSurveySource::Simulation};

    /// 板内 (U,V) 米 -> 世界 ENU 米：center + U*right + V*UP。
    [[nodiscard]] Vec3 worldPoint(double uM, double vM) const noexcept;
    [[nodiscard]] std::array<Vec3, 7> worldDots() const noexcept;
};

/// 校验并构造 Board（旧 loadBoard 的几何与安全范围检查）。requireSurvey=false 仅供 UI/仿真/离线；
/// 真实控制必须 requireSurvey=true 且 source==surveyed。非法抛 std::invalid_argument。
[[nodiscard]] RadarBoard makeRadarBoard(const RadarBoardSurvey& survey, bool requireSurvey = false);

/// 解析旧 rmuc2027_radar_sim.json 结构（仅该 schema 的 Object/Array/Number/String）。
/// 不接受注释/尾随逗号/未知根类型；design 必须为 BB-R7-1120-v1；team 必须为 blue 或 red。
[[nodiscard]] RadarBoard loadRadarBoardFromJson(std::string_view json, Team team, bool requireSurvey = false);
[[nodiscard]] RadarBoard loadRadarBoardFromFile(const std::filesystem::path& path, Team team, bool requireSurvey = false);

}  // namespace boomBirds::front
