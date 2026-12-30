#include "web/PlanCore.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::web {
namespace {

constexpr double kMaxSpeed = 3.375;
constexpr double kSurveyHold = 5.1;
constexpr double kPi = 3.14159265358979323846;
constexpr const char* kRouteSchema = "boom-birds.route.v1";

[[noreturn]] void fail(const std::string& message) { throw PlanValidationError(message); }

bool isTruthy(const Json& value) {
    if (value.isNull()) return false;
    if (value.isBool()) return value.boolValue();
    if (value.isInteger()) return value.integerValue() != 0;
    if (value.isFloat()) return value.numberValue() != 0.0;
    if (value.isString()) return !value.stringValue().empty();
    if (value.isArray()) return !value.arrayItems().empty();
    if (value.isObject()) return !value.members().empty();
    return false;
}

bool truthyMember(const Json& object, const char* key) {
    const Json* value = object.find(key);
    return value != nullptr && isTruthy(*value);
}

double pythonMod(double value, double modulus) {
    double remainder = std::fmod(value, modulus);
    if (remainder < 0.0) {
        remainder += modulus;
    }
    return remainder;
}

std::size_t utf8SequenceLength(unsigned char lead) {
    if (lead < 0x80U) return 1;
    if (lead >= 0xC2U && lead <= 0xDFU) return 2;
    if (lead >= 0xE0U && lead <= 0xEFU) return 3;
    if (lead >= 0xF0U && lead <= 0xF4U) return 4;
    return 1;
}

std::vector<std::uint32_t> decodeCodePoints(const std::string& text) {
    std::vector<std::uint32_t> result;
    result.reserve(text.size());
    std::size_t index = 0;
    while (index < text.size()) {
        const unsigned char lead = static_cast<unsigned char>(text[index]);
        std::size_t length = utf8SequenceLength(lead);
        if (index + length > text.size()) {
            length = 1;
        }
        std::uint32_t codePoint = 0;
        if (length == 1) {
            codePoint = lead;
        } else if (length == 2) {
            codePoint = ((lead & 0x1FU) << 6U) | (static_cast<unsigned char>(text[index + 1]) & 0x3FU);
        } else if (length == 3) {
            codePoint = ((lead & 0x0FU) << 12U) |
                        ((static_cast<unsigned char>(text[index + 1]) & 0x3FU) << 6U) |
                        (static_cast<unsigned char>(text[index + 2]) & 0x3FU);
        } else {
            codePoint = ((lead & 0x07U) << 18U) |
                        ((static_cast<unsigned char>(text[index + 1]) & 0x3FU) << 12U) |
                        ((static_cast<unsigned char>(text[index + 2]) & 0x3FU) << 6U) |
                        (static_cast<unsigned char>(text[index + 3]) & 0x3FU);
        }
        result.push_back(codePoint);
        index += length;
    }
    return result;
}

void appendCodePoint(std::string& out, std::uint32_t codePoint) {
    if (codePoint <= 0x7FU) {
        out.push_back(static_cast<char>(codePoint));
    } else if (codePoint <= 0x7FFU) {
        out.push_back(static_cast<char>(0xC0U | (codePoint >> 6U)));
        out.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    } else if (codePoint <= 0xFFFFU) {
        out.push_back(static_cast<char>(0xE0U | (codePoint >> 12U)));
        out.push_back(static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    } else {
        out.push_back(static_cast<char>(0xF0U | (codePoint >> 18U)));
        out.push_back(static_cast<char>(0x80U | ((codePoint >> 12U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    }
}

/// 近似 Python str.isspace：ASCII 空白 + 常见 Unicode 空白（U+0085/00A0/1680/2000-200A/2028/2029/202F/205F/3000）。
bool isPythonSpace(std::uint32_t codePoint) {
    if (codePoint == 0x20U || (codePoint >= 0x09U && codePoint <= 0x0DU) || codePoint == 0x1CU ||
        codePoint == 0x1DU || codePoint == 0x1EU || codePoint == 0x1FU) {
        return true;
    }
    if (codePoint == 0x85U || codePoint == 0xA0U || codePoint == 0x1680U) return true;
    if (codePoint >= 0x2000U && codePoint <= 0x200AU) return true;
    if (codePoint == 0x2028U || codePoint == 0x2029U || codePoint == 0x202FU || codePoint == 0x205FU ||
        codePoint == 0x3000U) {
        return true;
    }
    return false;
}

/// 近似 Python str.isprintable：拒绝控制字符、代理项、常见格式字符与除 U+0020 外的空白分隔符。
/// 不追求完整 Unicode 类别表；对任务名可打印性判定足够严格（宁拒绝不误放）。
bool isPrintableCodePoint(std::uint32_t codePoint) {
    if (codePoint == 0x20U) return true;
    if (codePoint < 0x20U || (codePoint >= 0x7FU && codePoint <= 0x9FU)) return false;
    if (codePoint >= 0xD800U && codePoint <= 0xDFFFU) return false;
    if (isPythonSpace(codePoint)) return false;
    if (codePoint == 0xADU || codePoint == 0x61CU || codePoint == 0x180EU) return false;
    if (codePoint >= 0x200BU && codePoint <= 0x200FU) return false;
    if (codePoint >= 0x202AU && codePoint <= 0x202EU) return false;
    if (codePoint >= 0x2060U && codePoint <= 0x206FU) return false;
    if (codePoint == 0xFEFFU) return false;
    return true;
}

struct TrimmedName {
    bool printable{true};
    std::string value;
    std::size_t codePointCount{0};
};

TrimmedName inspectName(const std::string& name) {
    TrimmedName result;
    const std::vector<std::uint32_t> points = decodeCodePoints(name);
    for (const std::uint32_t point : points) {
        if (!isPrintableCodePoint(point)) {
            result.printable = false;
        }
    }
    std::size_t begin = 0;
    std::size_t end = points.size();
    while (begin < end && isPythonSpace(points[begin])) ++begin;
    while (end > begin && isPythonSpace(points[end - 1])) --end;
    for (std::size_t index = begin; index < end; ++index) {
        appendCodePoint(result.value, points[index]);
    }
    result.codePointCount = end - begin;
    return result;
}

double requireNumber(const Json& value, double low, double high, const std::string& name,
                     const std::string& lowText, const std::string& highText) {
    if (!value.isNumber() || !std::isfinite(value.numberValue())) {
        fail(name + "须在 " + lowText + " 到 " + highText + " 之间");
    }
    const double number = value.numberValue();
    if (!(low <= number && number <= high)) {
        fail(name + "须在 " + lowText + " 到 " + highText + " 之间");
    }
    return number;
}

std::string formatPyNumber(double value) { return formatJsonFloat(value); }

struct Home {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

Home homeForTeam(const std::string& team, const FieldProfile& field) {
    if (team == "red") {
        return Home{-field.homeX, -field.homeY, field.homeZ};
    }
    return Home{field.homeX, field.homeY, field.homeZ};
}

Json normalizeWaypoint(const Json& point, int index, double previousX, double previousY, double minimumHeight,
                       double maxHold, const std::string& maxHoldText) {
    const std::string prefix = "航点 " + std::to_string(index) + " 的 ";
    if (!point.isObject()) {
        fail("航点 " + std::to_string(index) + " 参数不完整");
    }
    for (const Json::Member& member : point.members()) {
        const bool allowed = member.first == "x" || member.first == "y" || member.first == "h" ||
                             member.first == "speed" || member.first == "hold" || member.first == "yaw";
        if (!allowed) {
            fail("航点 " + std::to_string(index) + " 参数不完整");
        }
    }
    for (const char* required : {"x", "y", "h", "speed", "hold"}) {
        if (!point.contains(required)) {
            fail("航点 " + std::to_string(index) + " 参数不完整");
        }
    }
    const double x = requireNumber(point.at("x"), -13.9, 13.9, prefix + "x ", "-13.9", "13.9");
    const double y = requireNumber(point.at("y"), -7.4, 7.4, prefix + "y ", "-7.4", "7.4");
    const std::string heightLowText = index == 1 ? "0.2" : formatPyNumber(minimumHeight);
    const double height = requireNumber(point.at("h"), index == 1 ? 0.2 : minimumHeight, 0.85,
                                        prefix + "h ", heightLowText, "0.85");
    const double speed = requireNumber(point.at("speed"), 0.5, kMaxSpeed, prefix + "speed ", "0.5", "3.375");
    const double hold = requireNumber(point.at("hold"), 0.0, maxHold, prefix + "hold ", "0", maxHoldText);
    Json waypoint = Json::object({
        {"x", Json(x)}, {"y", Json(y)}, {"h", Json(height)}, {"speed", Json(speed)}, {"hold", Json(hold)},
    });
    if (std::hypot(x - previousX, y - previousY) < 0.25) {
        fail("第 " + std::to_string(index) + " 段太短，水平间距至少 0.25 m");
    }
    const Json* yawValue = point.find("yaw");
    if (yawValue != nullptr && !yawValue->isNull()) {
        const double yaw = requireNumber(*yawValue, -360.0, 360.0, prefix + "yaw ", "-360.0", "360.0");
        waypoint.set("yaw", Json(pythonMod(yaw + 180.0, 360.0) - 180.0));
    }
    return waypoint;
}

struct CrossingBox {
    double x{0.0};
    double y{0.0};
    double axisDeg{0.0};
    double amplitude{0.0};
    double period{0.0};
    double phase{0.0};
    double sizeX{0.0};
    double sizeY{0.0};
};

/// 旧 simulation/worlds/rmuc2027_movers.py::checkSweep 的 2D 扫掠区碰撞检查。
/// points 首项为起降点（阈值 0.42 m），其余为航点（阈值 0.18 m）；全部单位米/度。
void checkSweep(const std::vector<CrossingBox>& crossing, const std::vector<std::array<double, 2>>& points) {
    const std::size_t count = crossing.size();
    std::vector<std::array<double, 2>> axes(count);
    std::vector<std::array<double, 2>> centers(count);
    std::vector<std::array<double, 2>> half(count);
    std::vector<std::array<double, 2>> vectors(count);
    for (std::size_t index = 0; index < count; ++index) {
        const double angle = crossing[index].axisDeg * kPi / 180.0;
        axes[index] = {std::cos(angle), std::sin(angle)};
        centers[index] = {crossing[index].x, crossing[index].y};
        half[index] = {crossing[index].sizeX * 0.5, crossing[index].sizeY * 0.5};
        vectors[index] = {axes[index][0] * crossing[index].amplitude,
                          axes[index][1] * crossing[index].amplitude};
        const double extentX = std::abs(centers[index][0]) + std::abs(vectors[index][0]) + half[index][0];
        const double extentY = std::abs(centers[index][1]) + std::abs(vectors[index][1]) + half[index][1];
        if (extentX > 13.9 || extentY > 7.4) {
            fail("箱体全行程须在场内");
        }
    }
    for (std::size_t index = 0; index < count; ++index) {
        const double halfDiagonal = std::hypot(half[index][0], half[index][1]);
        for (std::size_t pointIndex = 0; pointIndex < points.size(); ++pointIndex) {
            const double dx = points[pointIndex][0] - centers[index][0];
            const double dy = points[pointIndex][1] - centers[index][1];
            const double projection = dx * axes[index][0] + dy * axes[index][1];
            const double clipped = std::clamp(projection, -crossing[index].amplitude, crossing[index].amplitude);
            const double nearestX = centers[index][0] + clipped * axes[index][0];
            const double nearestY = centers[index][1] + clipped * axes[index][1];
            const double distance = std::hypot(points[pointIndex][0] - nearestX, points[pointIndex][1] - nearestY);
            const double limit = halfDiagonal + (pointIndex == 0 ? 0.42 : 0.18);
            if (distance <= limit) {
                fail("箱 " + std::to_string(index + 1) + " 的行程过于接近起降点或航点");
            }
        }
        for (std::size_t other = 0; other < index; ++other) {
            std::vector<std::array<double, 2>> normals = {
                {1.0, 0.0}, {0.0, 1.0},
                {axes[index][1], -axes[index][0]},
                {axes[other][1], -axes[other][0]},
            };
            std::vector<std::array<double, 2>> motion = {vectors[index], vectors[other]};
            if (crossing[index].period == crossing[other].period) {
                const double sign = crossing[index].phase == crossing[other].phase ? 1.0 : -1.0;
                const std::array<double, 2> relative = {
                    vectors[index][0] - sign * vectors[other][0],
                    vectors[index][1] - sign * vectors[other][1],
                };
                motion = {relative};
                normals.push_back({relative[1], -relative[0]});
            }
            const double deltaX = centers[index][0] - centers[other][0];
            const double deltaY = centers[index][1] - centers[other][1];
            bool separated = false;
            for (const std::array<double, 2>& normal : normals) {
                double extent = std::abs(normal[0]) * (half[index][0] + half[other][0] + 0.02) +
                                std::abs(normal[1]) * (half[index][1] + half[other][1] + 0.02);
                for (const std::array<double, 2>& move : motion) {
                    extent += std::abs(normal[0] * move[0] + normal[1] * move[1]);
                }
                if (std::abs(normal[0] * deltaX + normal[1] * deltaY) > extent) {
                    separated = true;
                    break;
                }
            }
            if (!separated) {
                fail("箱 " + std::to_string(other + 1) + " 和箱 " + std::to_string(index + 1) + " 的行程可能相撞");
            }
        }
    }
}

Json surveyPlanInternal(const std::string& kind, const std::string& team) {
    std::string name;
    Json via;
    Json stop;
    if (kind == "outpost") {
        name = "红方前哨站 · 非接触观测";
        via = Json::object({{"x", Json(-0.70)}, {"y", Json(2.65)}, {"h", Json(0.32)}, {"speed", Json(1.6)},
                            {"hold", Json(0.0)}});
        stop = Json::object({{"x", Json(-2.46)}, {"y", Json(-3.10)}, {"h", Json(-0.26)}, {"speed", Json(1.6)},
                             {"hold", Json(kSurveyHold)}, {"yaw", Json(-127.0)}});
    } else if (kind == "base") {
        name = "红方基地 · 非接触观测";
        via = Json::object({{"x", Json(-0.70)}, {"y", Json(2.65)}, {"h", Json(0.32)}, {"speed", Json(1.6)},
                            {"hold", Json(0.0)}});
        stop = Json::object({{"x", Json(-10.56)}, {"y", Json(-0.15)}, {"h", Json(-0.45)}, {"speed", Json(2.3)},
                             {"hold", Json(kSurveyHold)}, {"yaw", Json(170.0)}});
    } else {
        fail("未知的观测场景");
    }
    if (team == "red") {
        const std::string marker = "红方";
        const std::size_t position = name.find(marker);
        if (position != std::string::npos) {
            name.replace(position, marker.size(), "蓝方");
        }
        for (Json* point : {&via, &stop}) {
            point->set("x", Json(-point->at("x").numberValue()));
            point->set("y", Json(-point->at("y").numberValue()));
        }
        stop.set("yaw", Json(pythonMod(stop.at("yaw").numberValue(), 360.0) - 180.0));
    }
    return Json::object({
        {"name", Json(name)},
        {"points", Json::array({via, stop})},
        {"fault", Json(0)},
        {"gap", Json(2.2)},
    });
}

Json normalizeInternal(const Json& planInput, const FieldProfile& field, double maxHold, const std::string& maxHoldText) {
    if (!planInput.isObject()) {
        fail("任务必须为对象");
    }
    std::string team = "blue";
    if (const Json* teamValue = planInput.find("team")) {
        if (!teamValue->isString()) {
            fail("己方阵营仅支持 blue 或 red");
        }
        team = teamValue->stringValue();
        if (team != "blue" && team != "red") {
            fail("己方阵营仅支持 blue 或 red");
        }
    }
    if (const Json* radarValue = planInput.find("radar_board")) {
        if (!radarValue->isBool()) {
            fail("己方雷达双板辅助定位必须为布尔值");
        }
    }
    bool attack = false;
    if (const Json* attackValue = planInput.find("attack")) {
        if (!attackValue->isBool()) {
            fail("装甲板攻击模式必须为布尔值");
        }
        attack = attackValue->boolValue();
    }
    if (attack && !planInput.contains("observe")) {
        fail("装甲板攻击需先选择对方观测目标");
    }

    Json plan = planInput;
    Json options = Json::makeObject();
    if (planInput.contains("team")) {
        options.set("team", Json(team));
    }
    if (planInput.contains("radar_board")) {
        options.set("radar_board", Json(true));
        plan.set("radar_board", Json(true));
    }

    if (const Json* observeValue = plan.find("observe")) {
        if (!observeValue->isString()) {
            fail("未知的观测场景");
        }
        const std::string kind = observeValue->stringValue();
        const std::string side = team == "blue" ? "red" : "blue";
        if (attack && truthyMember(plan, "editable")) {
            fail("装甲板攻击使用固定观测航线，不能编辑航点或障碍");
        }
        Json fixed = normalizeInternal(surveyPlanInternal(kind, team), field, kSurveyHold, "5.1");
        for (const Json::Member& option : options.members()) {
            fixed.set(option.first, option.second);
        }
        bool simpleSurvey = true;
        for (const Json::Member& member : plan.members()) {
            if (member.first == "observe" || member.first == "attack" || options.contains(member.first)) {
                continue;
            }
            simpleSurvey = false;
            break;
        }
        if (simpleSurvey) {
            Json result = fixed;
            result.set("observe", Json(kind));
            result.set("observe_side", Json(side));
            if (attack) {
                result.set("attack", Json(true));
            }
            return result;
        }
        const Json* observeSide = plan.find("observe_side");
        if (observeSide == nullptr || !observeSide->isString() || observeSide->stringValue() != side) {
            fail("观测目标与当前阵营不匹配，请重新选择对方的观测任务");
        }
        Json submitted = Json::makeObject();
        for (const Json::Member& member : plan.members()) {
            if (member.first == "observe" || member.first == "observe_side" || member.first == "editable" ||
                member.first == "attack") {
                continue;
            }
            submitted.set(member.first, member.second);
        }
        Json checked = normalizeInternal(submitted, field, kSurveyHold, "5.1");
        const bool editablePresent = plan.contains("editable");
        if (!editablePresent) {
            if (!(checked == fixed) || !(submitted == fixed)) {
                fail("请先选择编辑航线及障碍，再修改观测任务");
            }
            Json result = fixed;
            result.set("observe", Json(kind));
            result.set("observe_side", Json(side));
            if (attack) {
                result.set("attack", Json(true));
            }
            return result;
        }
        const Json& editableValue = plan.at("editable");
        const bool editableTrue = editableValue.isBool() && editableValue.boolValue();
        const bool hasFault = truthyMember(checked, "fault");
        const double checkedGap = checked.at("gap").numberValue();
        const double fixedGap = fixed.at("gap").numberValue();
        if (!editableTrue || hasFault || checkedGap != fixedGap) {
            fail("自定观测任务沿用观测返航故障设置");
        }
        const Json& checkedPoints = checked.at("points");
        const Json& fixedPoints = fixed.at("points");
        if (checkedPoints.arrayItems().size() < 2 ||
            !(checkedPoints.arrayItems().back() == fixedPoints.arrayItems().back())) {
            fail("保留至少一个途经点，观测末点的位置、朝向、速度和停留时间固定");
        }
        const auto& points = checkedPoints.arrayItems();
        for (std::size_t index = 0; index + 1 < points.size(); ++index) {
            if (points[index].at("hold").numberValue() > 5.0) {
                fail("途经点停留不能超过 5 秒");
            }
        }
        Json result = checked;
        result.set("observe", Json(kind));
        result.set("observe_side", Json(side));
        result.set("editable", Json(true));
        return result;
    }

    for (const Json::Member& member : plan.members()) {
        const bool baseKey = member.first == "name" || member.first == "points" || member.first == "fault" ||
                             member.first == "gap";
        const bool extraKey = member.first == "obstacle" || member.first == "moving" || member.first == "crossing" ||
                              member.first == "manual" || member.first == "tmf_size";
        if (!baseKey && !extraKey && !options.contains(member.first)) {
            fail("需要任务名称、航点和故障设置");
        }
    }
    for (const char* required : {"name", "points", "fault", "gap"}) {
        if (!plan.contains(required)) {
            fail("需要任务名称、航点和故障设置");
        }
    }

    const Json& nameValue = plan.at("name");
    if (!nameValue.isString()) {
        fail("任务名需要 1 至 32 个可见字符");
    }
    const TrimmedName name = inspectName(nameValue.stringValue());
    if (!name.printable || name.codePointCount < 1 || name.codePointCount > 32) {
        fail("任务名需要 1 至 32 个可见字符");
    }

    const Json& rawPoints = plan.at("points");
    if (!rawPoints.isArray() || rawPoints.arrayItems().empty() || rawPoints.arrayItems().size() > 12) {
        fail("请在地图上标出 1 至 12 个航点");
    }
    const Json& faultValue = plan.at("fault");
    if (!faultValue.isInteger() || faultValue.integerValue() < 0 ||
        faultValue.integerValue() > static_cast<std::int64_t>(rawPoints.arrayItems().size())) {
        fail("故障段必须在当前航线内");
    }
    const std::int64_t fault = faultValue.integerValue();
    const double gap = requireNumber(plan.at("gap"), 0.25, 6.0, "断流时长", "0.25", "6");

    const Home home = homeForTeam(team, field);
    const double minimumHeight = field.minAgl - field.homeZ;
    double previousX = home.x;
    double previousY = home.y;
    Json points = Json::makeArray();
    for (std::size_t index = 0; index < rawPoints.arrayItems().size(); ++index) {
        const int waypointIndex = static_cast<int>(index) + 1;
        Json waypoint = normalizeWaypoint(rawPoints.arrayItems()[index], waypointIndex, previousX, previousY,
                                          minimumHeight, maxHold, maxHoldText);
        const double x = waypoint.at("x").numberValue();
        const double y = waypoint.at("y").numberValue();
        if (fault == waypointIndex && (std::hypot(x - previousX, y - previousY) < 2.5 ||
                                       waypoint.at("speed").numberValue() < 0.85)) {
            fail("故障段 " + std::to_string(waypointIndex) +
                 " 需要运动中注入，请设置至少 2.5 m 和 0.85 m/s，或关闭注入");
        }
        previousX = x;
        previousY = y;
        points.push(std::move(waypoint));
    }

    Json result = Json::makeObject();
    result.set("name", Json(name.value));
    result.set("points", points);
    result.set("fault", Json(fault));
    result.set("gap", Json(gap));
    for (const Json::Member& option : options.members()) {
        result.set(option.first, option.second);
    }

    if (const Json* tmfValue = plan.find("tmf_size")) {
        if (!tmfValue->isInteger() || (tmfValue->integerValue() != 16 && tmfValue->integerValue() != 32)) {
            fail("TMF8829 分区边长仅支持 16 或 32");
        }
        result.set("tmf_size", Json(tmfValue->integerValue()));
    }

    bool obstacle = false;
    if (const Json* obstacleValue = plan.find("obstacle")) {
        if (!obstacleValue->isBool()) {
            fail("首段模拟障碍必须是开关");
        }
        obstacle = obstacleValue->boolValue();
    }
    bool manual = false;
    if (const Json* manualValue = plan.find("manual")) {
        if (!manualValue->isBool()) {
            fail("手动布障需要箱体坐标和场景编号");
        }
        manual = manualValue->boolValue();
    }
    if (manual && !(plan.contains("moving") && plan.contains("crossing"))) {
        fail("手动布障需要箱体坐标和场景编号");
    }
    if (manual) {
        result.set("manual", Json(true));
    }

    if (const Json* movingValue = plan.find("moving")) {
        if (!movingValue->isInteger() || movingValue->integerValue() < 1 || movingValue->integerValue() > 3 ||
            obstacle) {
            fail("移动场景仅支持 1–3，不能同时启用首段固定障碍");
        }
        const int variant = static_cast<int>(movingValue->integerValue());
        if (team == "red" && !plan.contains("crossing")) {
            fail("旧版单箱只支持蓝方，请使用三箱或手动布障");
        }
        const double sign = team == "red" ? -1.0 : 1.0;
        if (!manual) {
            const bool validFault = plan.contains("crossing") ? (fault == 1 || fault == 2) : (fault == 2);
            bool pointsOk = points.arrayItems().size() == 2 && validFault;
            if (pointsOk) {
                const std::array<double, 2> expectedX = {-1.4, 1.6};
                for (std::size_t index = 0; index < 2; ++index) {
                    const Json& point = points.arrayItems()[index];
                    const double expectedXValue = sign * expectedX[index];
                    const double expectedYValue = sign * 4.0;
                    const bool yawAbsent = !point.contains("yaw");
                    if (point.at("x").numberValue() != expectedXValue ||
                        point.at("y").numberValue() != expectedYValue ||
                        point.at("h").numberValue() != 0.58 || point.at("hold").numberValue() != 0.0 || !yawAbsent) {
                        pointsOk = false;
                        break;
                    }
                }
            }
            if (!pointsOk) {
                fail("移动场景需东线双点，三箱可选绕行中或第 2 段断流");
            }
        }
        result.set("moving", Json(variant));
    }

    if (plan.contains("crossing")) {
        const Json& specs = plan.at("crossing");
        const std::size_t minimumCount = manual ? 1U : 3U;
        if (!result.contains("moving") || !specs.isArray() || specs.arrayItems().size() < minimumCount ||
            specs.arrayItems().size() > 3U) {
            fail("东线预设需 3 个箱体，手动航线可放 1–3 个");
        }
        struct Bound {
            const char* key;
            double low;
            double high;
            const char* lowText;
            const char* highText;
        };
        const std::array<Bound, 10> allBounds = {{
            {"x", -13.9, 13.9, "-13.9", "13.9"},
            {"y", -7.4, 7.4, "-7.4", "7.4"},
            {"axis", -360.0, 360.0, "-360.0", "360.0"},
            {"amp", 0.0, 1.5, "0.0", "1.5"},
            {"period", 2.0, 12.0, "2.0", "12.0"},
            {"phase", 0.0, 180.0, "0.0", "180.0"},
            {"sx", 0.12, 1.0, "0.12", "1.0"},
            {"sy", 0.12, 1.0, "0.12", "1.0"},
            {"sz", 0.20, 1.5, "0.2", "1.5"},
            {"z", 0.1, 4.0, "0.1", "4.0"},
        }};
        Json cleanCrossing = Json::makeArray();
        for (std::size_t index = 0; index < specs.arrayItems().size(); ++index) {
            const int boxIndex = static_cast<int>(index) + 1;
            const std::string boxPrefix = "箱 " + std::to_string(boxIndex) + " 的 ";
            const Json& spec = specs.arrayItems()[index];
            if (!spec.isObject()) {
                fail("箱 " + std::to_string(boxIndex) + " 参数不完整");
            }
            const bool withZ = manual && spec.contains("z");
            const std::size_t boundCount = withZ ? 10U : 9U;
            if (spec.members().size() != boundCount) {
                fail("箱 " + std::to_string(boxIndex) + " 参数不完整");
            }
            for (const Json::Member& member : spec.members()) {
                bool found = false;
                for (std::size_t boundIndex = 0; boundIndex < boundCount; ++boundIndex) {
                    if (member.first == allBounds[boundIndex].key) {
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    fail("箱 " + std::to_string(boxIndex) + " 参数不完整");
                }
            }
            Json clean = Json::makeObject();
            for (std::size_t boundIndex = 0; boundIndex < boundCount; ++boundIndex) {
                const Bound& bound = allBounds[boundIndex];
                const Json* value = spec.find(bound.key);
                if (value == nullptr) {
                    fail("箱 " + std::to_string(boxIndex) + " 参数不完整");
                }
                const double number = requireNumber(*value, bound.low, bound.high, boxPrefix + bound.key + " ",
                                                    bound.lowText, bound.highText);
                clean.set(bound.key, Json(number));
            }
            if (manual && !withZ) {
                clean.set("z", Json(2.422));
            }
            const double phase = clean.at("phase").numberValue();
            if (phase != 0.0 && phase != 180.0) {
                fail("箱 " + std::to_string(boxIndex) + " 的初相位须为 0° 或 180°");
            }
            cleanCrossing.push(std::move(clean));
        }
        result.set("crossing", cleanCrossing);

        std::vector<CrossingBox> boxes;
        boxes.reserve(cleanCrossing.arrayItems().size());
        for (const Json& item : cleanCrossing.arrayItems()) {
            CrossingBox box;
            box.x = item.at("x").numberValue();
            box.y = item.at("y").numberValue();
            box.axisDeg = item.at("axis").numberValue();
            box.amplitude = item.at("amp").numberValue();
            box.period = item.at("period").numberValue();
            box.phase = item.at("phase").numberValue();
            box.sizeX = item.at("sx").numberValue();
            box.sizeY = item.at("sy").numberValue();
            boxes.push_back(box);
        }
        std::vector<std::array<double, 2>> sweepPoints;
        sweepPoints.push_back({home.x, home.y});
        for (const Json& point : points.arrayItems()) {
            sweepPoints.push_back({point.at("x").numberValue(), point.at("y").numberValue()});
        }
        checkSweep(boxes, sweepPoints);
    }

    if (obstacle) {
        if (fault == 1) {
            fail("首段固定障碍与首段断流互斥，请改用手动布障或改选断流段");
        }
        result.set("obstacle", Json(true));
        const Json& firstPoint = points.arrayItems().front();
        const double centerX = (home.x + firstPoint.at("x").numberValue()) * 0.5;
        const double centerY = (home.y + firstPoint.at("y").numberValue()) * 0.5;
        const double halfX = 0.38 * 0.5;
        const double halfY = 0.38 * 0.5;
        std::vector<std::array<double, 2>> checkPoints;
        checkPoints.push_back({home.x, home.y});
        for (const Json& point : points.arrayItems()) {
            checkPoints.push_back({point.at("x").numberValue(), point.at("y").numberValue()});
        }
        for (const std::array<double, 2>& point : checkPoints) {
            const double dx = std::max(std::abs(centerX - point[0]) - halfX, 0.0);
            const double dy = std::max(std::abs(centerY - point[1]) - halfY, 0.0);
            if (std::hypot(dx, dy) <= 0.11) {
                fail("首段中点障碍与起降点或航点重叠，请移动航点或改用手动布障");
            }
        }
    }
    return result;
}

std::string guidanceModeForPlan(const Json& plan) {
    if (truthyMember(plan, "manual")) return "manual";
    if (truthyMember(plan, "crossing")) return "crossing";
    if (truthyMember(plan, "moving")) return "moving";
    return "waypoints";
}

bool isValidGuidanceMode(const std::string& mode) {
    return mode == "waypoints" || mode == "moving" || mode == "crossing" || mode == "manual";
}

constexpr std::array<const char*, 9> kUcFields = {
    "name", "points", "team", "tmf_size", "radar_board", "observe", "observe_side", "attack", "editable",
};

}  // namespace

const FieldProfile& defaultUcField() {
    static const FieldProfile profile{};
    return profile;
}

Json normalizePlan(const Json& plan, const FieldProfile& field) {
    return normalizeInternal(plan, field, 5.0, "5.0");
}

Json surveyPlan(const std::string& kind, const std::string& team) {
    return surveyPlanInternal(kind, team);
}

Json crossingPreset(int variant, const std::string& team) {
    if (variant < 1 || variant > 3) {
        fail("三箱同步预设仅支持 1–3");
    }
    static const std::array<std::array<double, 2>, 3> centers = {{
        {0.1216, 2.0303}, {-0.2513, 2.5131}, {-0.6242, 2.9958},
    }};
    static const std::array<double, 3> periods = {4.4, 5.0, 6.0};
    static const std::array<double, 3> amplitudes = {0.26, 0.32, 0.38};
    // 旧 crossingPreset：三箱共用同一个 amp/period（由 variant 选择），不是逐箱递增。
    const double amplitude = amplitudes[static_cast<std::size_t>(variant - 1)];
    const double period = periods[static_cast<std::size_t>(variant - 1)];
    Json result = Json::makeArray();
    for (std::size_t index = 0; index < centers.size(); ++index) {
        const double sign = team == "red" ? -1.0 : 1.0;
        const double axis = team == "red" ? 37.68 - 180.0 : 37.68;
        result.push(Json::object({
            {"x", Json(sign * centers[index][0])},
            {"y", Json(sign * centers[index][1])},
            {"axis", Json(axis)},
            {"amp", Json(amplitude)},
            {"period", Json(period)},
            {"phase", Json(0.0)},
            {"sx", Json(0.30)},
            {"sy", Json(0.30)},
            {"sz", Json(0.74)},
        }));
    }
    return result;
}

Json routePackage(const std::string& terrain, const Json& plan, const FieldProfile& field) {
    (void)field;
    if (terrain == "flat") {
        return Json::object({{"schema", Json(kRouteSchema)}, {"terrain", Json("flat")}, {"mission", plan}});
    }
    if (terrain != "27uc") {
        fail("unknown terrain");
    }
    Json route = Json::makeObject();
    for (const char* key : kUcFields) {
        if (const Json* value = plan.find(key)) {
            route.set(key, *value);
        }
    }
    route.set("radar_board", Json(true));
    if (!route.contains("team")) {
        route.set("team", Json("blue"));
    }
    if (!route.contains("tmf_size")) {
        route.set("tmf_size", Json(32));
    }
    return Json::object({
        {"schema", Json(kRouteSchema)},
        {"terrain", Json(terrain)},
        {"mission", route},
        {"guidance", Json(guidanceModeForPlan(plan))},
    });
}

RouteReadResult readRoute(const Json& package, const FieldProfile& field) {
    (void)field;
    if (!package.isObject() || !package.contains("schema") || !package.at("schema").isString() ||
        package.at("schema").stringValue() != kRouteSchema) {
        fail("unknown route schema");
    }
    const Json* terrainValue = package.find("terrain");
    const Json* missionValue = package.find("mission");
    if (missionValue == nullptr || !missionValue->isObject()) {
        fail("invalid route package");
    }
    for (const Json::Member& member : package.members()) {
        const bool allowed = member.first == "terrain" || member.first == "mission" ||
                             member.first == "requirements" || member.first == "schema" ||
                             member.first == "guidance";
        if (!allowed) {
            fail("invalid route package");
        }
    }
    const std::string terrain = terrainValue != nullptr && terrainValue->isString()
                                    ? terrainValue->stringValue()
                                    : std::string();
    if (terrain == "flat") {
        throw PlanBlockedError(
            "BLOCKED: flat 航线包校验依赖未迁移的 rmuc2027_flat_plan（板架可见性/预演校验），"
            "新栈暂不支持 flat readRoute");
    }
    if (terrain != "27uc") {
        fail("invalid UC route");
    }
    for (const Json::Member& member : missionValue->members()) {
        bool allowed = false;
        for (const char* key : kUcFields) {
            if (member.first == key) {
                allowed = true;
                break;
            }
        }
        if (!allowed) {
            fail("invalid UC route");
        }
    }
    const Json* tmfSize = missionValue->find("tmf_size");
    const bool tmfValid = tmfSize != nullptr && tmfSize->isInteger();
    const Json* radarValue = missionValue->find("radar_board");
    const bool radarValid = radarValue == nullptr || radarValue->isBool();
    const Json* attackValue = missionValue->find("attack");
    const bool attackValid = attackValue == nullptr || attackValue->isBool();
    if (!tmfValid || !radarValid || !attackValid) {
        fail("invalid UC options");
    }
    std::string mode = "waypoints";
    if (const Json* guidance = package.find("guidance")) {
        if (!guidance->isString()) {
            fail("invalid UC guidance");
        }
        mode = guidance->stringValue();
    }
    const Json* teamValue = missionValue->find("team");
    const bool teamValid = teamValue != nullptr && teamValue->isString() &&
                           (teamValue->stringValue() == "blue" || teamValue->stringValue() == "red");
    const std::int64_t tmf = tmfSize->integerValue();
    if (!isValidGuidanceMode(mode) || !teamValid || (tmf != 16 && tmf != 32)) {
        fail("invalid UC guidance");
    }
    Json mission = *missionValue;
    mission.set("guidance", Json(mode));
    mission.set("radar_board", Json(true));
    return RouteReadResult{"27uc", std::move(mission), mode};
}

Json waypointOptions(const Json& plan, const Json* experiment) {
    if (!plan.isObject()) {
        fail("invalid UC guidance");
    }
    std::string mode = "waypoints";
    if (const Json* guidance = plan.find("guidance")) {
        if (!guidance->isString()) {
            fail("invalid UC guidance");
        }
        mode = guidance->stringValue();
    }
    if (!isValidGuidanceMode(mode)) {
        fail("invalid UC guidance");
    }
    bool attack = false;
    if (const Json* attackValue = plan.find("attack")) {
        if (!attackValue->isBool()) {
            fail("attack requires the simulator");
        }
        attack = attackValue->boolValue();
    }
    if (attack && experiment == nullptr) {
        fail("attack requires the simulator");
    }
    if (const Json* observe = plan.find("observe")) {
        const std::string team = plan.contains("team") && plan.at("team").isString()
                                     ? plan.at("team").stringValue()
                                     : std::string("blue");
        const std::string side = team == "blue" ? "red" : "blue";
        const bool kindValid = observe->isString() &&
                               (observe->stringValue() == "base" || observe->stringValue() == "outpost");
        std::string observeSide = side;
        if (const Json* sideValue = plan.find("observe_side")) {
            if (!sideValue->isString()) {
                fail("invalid observation site");
            }
            observeSide = sideValue->stringValue();
        }
        if (!kindValid || observeSide != side) {
            fail("invalid observation site");
        }
    }
    Json route = Json::makeObject();
    for (const char* key : kUcFields) {
        if (const Json* value = plan.find(key)) {
            route.set(key, *value);
        }
    }
    route.set("moving", Json(mode != "waypoints"));
    route.set("crossing", Json(mode == "crossing" || mode == "manual"));
    route.set("manual", Json(mode == "manual"));
    route.set("fault", Json(0));
    route.set("gap", Json(0.0));
    if (experiment != nullptr) {
        if (!experiment->isObject() || !experiment->contains("fault") || !experiment->contains("gap")) {
            fail("invalid experiment");
        }
        route.set("fault", experiment->at("fault"));
        route.set("gap", experiment->at("gap"));
    }
    return route;
}

Json offlineRoute(const Json& request, const FieldProfile& field) {
    if (!request.isObject()) {
        fail("请核对空地任务字段");
    }
    for (const Json::Member& member : request.members()) {
        if (member.first != "mission" && member.first != "terrain") {
            fail("请核对空地任务字段");
        }
    }
    if (!request.contains("mission") || !request.contains("terrain")) {
        fail("请核对空地任务字段");
    }
    const Json& terrainValue = request.at("terrain");
    std::vector<std::string> requirements;
    requirements.emplace_back("须复核实测起飞点、机体标定和航线净空。");
    if (terrainValue.isString() && terrainValue.stringValue() == "flat") {
        throw PlanBlockedError(
            "BLOCKED: 空地离线航线包依赖未迁移的 rmuc2027_flat_plan（预演/板架可见性校验）与 flat_world，"
            "新栈暂不支持 flat 场地导出");
    }
    if (!terrainValue.isString() || terrainValue.stringValue() != "27uc") {
        fail("未知场地");
    }
    Json plan = normalizePlan(request.at("mission"), field);
    plan.set("radar_board", Json(true));
    if (truthyMember(plan, "attack")) {
        fail("撞击任务仅限仿真，不能导出为机载航线");
    }
    requirements.emplace_back("27UC 坐标系，航点高度相对 P01。");
    if (truthyMember(plan, "fault") || truthyMember(plan, "moving") || truthyMember(plan, "obstacle")) {
        requirements.emplace_back("已排除仿真故障注入和模拟障碍物。");
    }
    if (truthyMember(plan, "radar_board")) {
        requirements.emplace_back("己方雷达双板必需，须提供实测安装位姿。");
    }
    // 地形净空/绕行/测距提示未迁移：不得隐式通过，必须在旧前端兼容的 requirements 字段中显式说明。
    requirements.emplace_back(kTerrainBlockedMessage);
    Json result = routePackage("27uc", plan, field);
    Json requirementArray = Json::makeArray();
    for (const std::string& line : requirements) {
        requirementArray.push(Json(line));
    }
    result.set("requirements", requirementArray);
    return result;
}

PlanValidationOutcome validatePlanForStation(const Json& mission, const FieldProfile& field) {
    PlanValidationOutcome outcome;
    outcome.mission = normalizePlan(mission, field);
    outcome.mission.set("radar_board", Json(true));
    outcome.clearanceChecked = false;
    outcome.warnings.emplace_back(kTerrainBlockedMessage);
    outcome.blocked = {kBlockedTerrainClearance, kBlockedDetourInsertion, kBlockedTerrainWarnings};
    return outcome;
}

Json offlineRouteForStation(const Json& request, const FieldProfile& field) {
    return offlineRoute(request, field);
}

}  // namespace boomBirds::web
