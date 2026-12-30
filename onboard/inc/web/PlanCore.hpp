#pragma once

#include <string>
#include <vector>

#include "web/Json.hpp"

namespace boomBirds::web {

/// 27UC 场地常量，与 companion/ros2_ws/flight/config/environments/27uc.json 一致：
/// 高度零点为蓝方 P01 静置时机体质心；home_enu_m 与 min_agl_m 原值。
struct FieldProfile {
    double homeX{0.898025661574556};
    double homeY{1.0253048821881345};
    double homeZ{1.8418814352245665};
    double minAgl{0.2};
};

const FieldProfile& defaultUcField();

/// 旧 validate_plan/_normalize 抛出的 ValueError 语义（HTTP 400，message 为中文校验原因）。
class PlanValidationError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// 依赖尚未迁移的旧运行时/地形模型（HTTP 501，message 以 "BLOCKED:" 开头并说明缺什么）。
class PlanBlockedError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// 旧 mission/rmuc2027_plan.py::validate_plan 的纯函数部分（对应 _normalize）：
/// 阵营、雷达双板、观测模板/可编辑观测、航点范围与间距、故障注入约束、TMF 尺寸、
/// 移动/三箱预设约束与扫掠碰撞（旧 movers.checkSweep）、首段固定障碍重叠检查。
/// 不包含地形 CAD 净空（旧 _checkRoute/_detour）与测距地形提示（旧 terrain_warnings）；
/// 这两部分依赖 34 个 STL 场地网格（约 206 MB）、scipy KD-tree 与 _raymap 原生库，尚未迁移，
/// 由 validatePlanForStation/offlineRouteForStation 显式标注 blocked，不能当作已通过。
Json normalizePlan(const Json& plan, const FieldProfile& field = defaultUcField());

/// 旧 survey_plan(kind, team)：固定非接触观测模板（outpost/base），返回未校验任务对象。
Json surveyPlan(const std::string& kind, const std::string& team = "blue");

/// 旧 simulation.worlds.rmuc2027_movers.crossingPreset/crossingFor：三箱同步预设。
/// 返回按场地/阵营旋转后的箱体规格数组；variant 仅 1..3。
Json crossingPreset(int variant, const std::string& team = "blue");

/// 旧 mission/rmuc2027_route.py::routePackage：由已校验任务生成 boom-birds.route.v1（仅导出任务参数/导引方式）。
Json routePackage(const std::string& terrain, const Json& plan, const FieldProfile& field = defaultUcField());

struct RouteReadResult {
    std::string terrain;
    Json mission;
    std::string guidance;
};

/// 旧 readRoute 的 27UC 分支：严格校验 boom-birds.route.v1 包并还原 mission/guidance。
/// flat 分支依赖未迁移的 rmuc2027_flat_plan，抛 PlanBlockedError。
RouteReadResult readRoute(const Json& package, const FieldProfile& field = defaultUcField());

/// 旧 waypointOptions(plan, experiment=None)：两端从同一导引方式还原状态机参数。
/// experiment 非空时必须为含 fault/gap 的对象（仅仿真进程提供）。
Json waypointOptions(const Json& plan, const Json* experiment = nullptr);

/// 旧 station/server.py::offline_route（POST /api/offline）：
/// 27UC 走结构校验 + routePackage + requirements（末尾显式附地形未复核说明）；
/// flat 依赖未迁移的 rmuc2027_flat_plan，抛 PlanBlockedError。
Json offlineRoute(const Json& request, const FieldProfile& field = defaultUcField());

/// 未迁移地形净空/绕行/地形提示的阻塞原因常量（响应 blocked 数组与 warnings/requirements 说明使用）。
inline constexpr const char* kBlockedTerrainClearance = "terrain_clearance";
inline constexpr const char* kBlockedDetourInsertion = "detour_insertion";
inline constexpr const char* kBlockedTerrainWarnings = "terrain_warnings";
inline constexpr const char* kTerrainBlockedMessage =
    "场地净空与测距地形复核未执行：新栈尚未迁移 27UC 地形模型"
    "（旧 _checkRoute/_detour/terrain_warnings 依赖 34 个 STL、KD-tree 与 raymap）。";

struct PlanValidationOutcome {
    Json mission;
    std::vector<std::string> warnings;
    std::vector<std::string> blocked;
    bool clearanceChecked{false};
};

/// POST /api/validate 的校验结果：旧 resolve_plan 的结构部分 + radar_board=true；
/// warnings 显式含地形未复核说明，inserted 恒为空（未做绕行插入），clearanceChecked=false。
PlanValidationOutcome validatePlanForStation(const Json& mission, const FieldProfile& field = defaultUcField());

/// POST /api/offline 的完整响应包（与 offlineRoute 相同；保留独立命名供 HTTP 层表达旧端点语义）。
Json offlineRouteForStation(const Json& request, const FieldProfile& field = defaultUcField());

}  // namespace boomBirds::web
