#include "navigation/trajectory/RoutePlan.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace boomBirds::navigation {
namespace {

// ---------------------------------------------------------------------------
// 严格 JSON 解析（旧 plan/route 文件为 JSON；不引入外部 JSON 依赖）。
// ---------------------------------------------------------------------------

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type{Type::Null};
    bool boolean{false};
    bool integerLiteral{false};
    double number{0.0};
    std::string string;
    std::vector<JsonValue> array;
    std::map<std::string, JsonValue, std::less<>> object;

    [[nodiscard]] const JsonValue* find(std::string_view key) const {
        if (type != Type::Object) {
            return nullptr;
        }
        const auto member = object.find(key);
        return member == object.end() ? nullptr : &member->second;
    }
};

void appendUtf8(std::string& output, std::uint32_t codePoint) {
    if (codePoint <= 0x7FU) {
        output.push_back(static_cast<char>(codePoint));
    } else if (codePoint <= 0x7FFU) {
        output.push_back(static_cast<char>(0xC0U | (codePoint >> 6U)));
        output.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    } else if (codePoint <= 0xFFFFU) {
        output.push_back(static_cast<char>(0xE0U | (codePoint >> 12U)));
        output.push_back(static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU)));
        output.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    } else {
        output.push_back(static_cast<char>(0xF0U | (codePoint >> 18U)));
        output.push_back(static_cast<char>(0x80U | ((codePoint >> 12U) & 0x3FU)));
        output.push_back(static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU)));
        output.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
    }
}

class JsonParser {
public:
    explicit JsonParser(std::string_view text) : text_(text) {}

    [[nodiscard]] JsonValue parseDocument() {
        skipWhitespace();
        JsonValue value = parseValue(0);
        skipWhitespace();
        if (position_ != text_.size()) {
            fail("unexpected trailing data");
        }
        return value;
    }

private:
    [[noreturn]] void fail(const std::string& message) const {
        throw RouteError("invalid JSON at byte " + std::to_string(position_) + ": " + message);
    }

    [[nodiscard]] char peek() const {
        return position_ < text_.size() ? text_[position_] : '\0';
    }

    void skipWhitespace() {
        while (position_ < text_.size()) {
            const char value = text_[position_];
            if (value == ' ' || value == '\t' || value == '\n' || value == '\r') {
                ++position_;
            } else {
                break;
            }
        }
    }

    [[nodiscard]] bool consumeLiteral(std::string_view literal) {
        if (text_.substr(position_, literal.size()) != literal) {
            return false;
        }
        position_ += literal.size();
        return true;
    }

    [[nodiscard]] JsonValue parseValue(int depth) {
        if (depth > 64) {
            fail("JSON nesting is too deep");
        }
        skipWhitespace();
        if (position_ >= text_.size()) {
            fail("unexpected end of input");
        }
        const char current = text_[position_];
        if (current == '{') {
            return parseObject(depth);
        }
        if (current == '[') {
            return parseArray(depth);
        }
        if (current == '"') {
            JsonValue value;
            value.type = JsonValue::Type::String;
            value.string = parseString();
            return value;
        }
        if (current == 't' || current == 'f' || current == 'n') {
            JsonValue value;
            if (consumeLiteral("true")) {
                value.type = JsonValue::Type::Bool;
                value.boolean = true;
                return value;
            }
            if (consumeLiteral("false")) {
                value.type = JsonValue::Type::Bool;
                value.boolean = false;
                return value;
            }
            if (consumeLiteral("null")) {
                return value;
            }
            fail("invalid literal");
        }
        if (current == '-' || (current >= '0' && current <= '9')) {
            return parseNumber();
        }
        fail("unexpected character");
    }

    [[nodiscard]] JsonValue parseObject(int depth) {
        ++position_;
        JsonValue value;
        value.type = JsonValue::Type::Object;
        skipWhitespace();
        if (peek() == '}') {
            ++position_;
            return value;
        }
        while (true) {
            skipWhitespace();
            if (peek() != '"') {
                fail("expected object key string");
            }
            std::string key = parseString();
            if (value.find(key) != nullptr) {
                fail("duplicate object key '" + key + "'");
            }
            skipWhitespace();
            if (peek() != ':') {
                fail("expected ':' after object key");
            }
            ++position_;
            value.object.emplace(std::move(key), parseValue(depth + 1));
            if (value.object.size() > 256) {
                fail("JSON object has too many keys");
            }
            skipWhitespace();
            if (peek() == ',') {
                ++position_;
                continue;
            }
            if (peek() == '}') {
                ++position_;
                break;
            }
            fail("expected ',' or '}'");
        }
        return value;
    }

    [[nodiscard]] JsonValue parseArray(int depth) {
        ++position_;
        JsonValue value;
        value.type = JsonValue::Type::Array;
        skipWhitespace();
        if (peek() == ']') {
            ++position_;
            return value;
        }
        while (true) {
            value.array.push_back(parseValue(depth + 1));
            if (value.array.size() > 1024) {
                fail("JSON array has too many entries");
            }
            skipWhitespace();
            if (peek() == ',') {
                ++position_;
                continue;
            }
            if (peek() == ']') {
                ++position_;
                break;
            }
            fail("expected ',' or ']'");
        }
        return value;
    }

    [[nodiscard]] std::uint32_t parseHex4() {
        if (position_ + 4 > text_.size()) {
            fail("truncated \\u escape");
        }
        std::uint32_t value = 0;
        for (int i = 0; i < 4; ++i) {
            const char digit = text_[position_++];
            value <<= 4U;
            if (digit >= '0' && digit <= '9') {
                value |= static_cast<std::uint32_t>(digit - '0');
            } else if (digit >= 'a' && digit <= 'f') {
                value |= static_cast<std::uint32_t>(digit - 'a' + 10);
            } else if (digit >= 'A' && digit <= 'F') {
                value |= static_cast<std::uint32_t>(digit - 'A' + 10);
            } else {
                fail("invalid hex digit in \\u escape");
            }
        }
        return value;
    }

    [[nodiscard]] std::string parseString() {
        ++position_;
        std::string output;
        while (true) {
            if (position_ >= text_.size()) {
                fail("unterminated string");
            }
            const char current = text_[position_++];
            if (current == '"') {
                return output;
            }
            if (static_cast<unsigned char>(current) < 0x20U) {
                fail("control character in string");
            }
            if (current != '\\') {
                output.push_back(current);
                continue;
            }
            if (position_ >= text_.size()) {
                fail("unterminated escape");
            }
            const char escaped = text_[position_++];
            switch (escaped) {
                case '"': output.push_back('"'); break;
                case '\\': output.push_back('\\'); break;
                case '/': output.push_back('/'); break;
                case 'b': output.push_back('\b'); break;
                case 'f': output.push_back('\f'); break;
                case 'n': output.push_back('\n'); break;
                case 'r': output.push_back('\r'); break;
                case 't': output.push_back('\t'); break;
                case 'u': {
                    std::uint32_t codePoint = parseHex4();
                    if (codePoint >= 0xD800U && codePoint <= 0xDBFFU) {
                        if (position_ + 2 > text_.size() || text_[position_] != '\\' ||
                            text_[position_ + 1] != 'u') {
                            fail("unpaired high surrogate");
                        }
                        position_ += 2;
                        const std::uint32_t low = parseHex4();
                        if (low < 0xDC00U || low > 0xDFFFU) {
                            fail("invalid low surrogate");
                        }
                        codePoint = 0x10000U + ((codePoint - 0xD800U) << 10U) + (low - 0xDC00U);
                    } else if (codePoint >= 0xDC00U && codePoint <= 0xDFFFU) {
                        fail("unpaired low surrogate");
                    }
                    appendUtf8(output, codePoint);
                    break;
                }
                default: fail("invalid escape sequence");
            }
        }
    }

    [[nodiscard]] JsonValue parseNumber() {
        const std::size_t start = position_;
        bool integerLiteral = true;
        if (peek() == '-') {
            ++position_;
        }
        if (peek() == '0') {
            ++position_;
        } else if (peek() >= '1' && peek() <= '9') {
            while (peek() >= '0' && peek() <= '9') {
                ++position_;
            }
        } else {
            fail("invalid number");
        }
        if (peek() == '.') {
            integerLiteral = false;
            ++position_;
            if (!(peek() >= '0' && peek() <= '9')) {
                fail("invalid number fraction");
            }
            while (peek() >= '0' && peek() <= '9') {
                ++position_;
            }
        }
        if (peek() == 'e' || peek() == 'E') {
            integerLiteral = false;
            ++position_;
            if (peek() == '+' || peek() == '-') {
                ++position_;
            }
            if (!(peek() >= '0' && peek() <= '9')) {
                fail("invalid number exponent");
            }
            while (peek() >= '0' && peek() <= '9') {
                ++position_;
            }
        }
        const std::string_view token = text_.substr(start, position_ - start);
        double number = 0.0;
        const auto result = std::from_chars(token.data(), token.data() + token.size(), number);
        if (result.ec != std::errc{} || result.ptr != token.data() + token.size()) {
            fail("number is out of range or malformed");
        }
        if (!std::isfinite(number)) {
            fail("number must be finite");
        }
        JsonValue value;
        value.type = JsonValue::Type::Number;
        value.number = number;
        value.integerLiteral = integerLiteral;
        return value;
    }

    std::string_view text_;
    std::size_t position_{0};
};

// ---------------------------------------------------------------------------
// JSON 字段读取辅助：错误路径包含键名/数组下标。
// ---------------------------------------------------------------------------

[[nodiscard]] const JsonValue& requireField(const JsonValue& object, const std::string& key,
                                            const std::string& path) {
    if (object.type != JsonValue::Type::Object) {
        throw RouteError(path + ": expected JSON object");
    }
    const JsonValue* value = object.find(key);
    if (value == nullptr) {
        throw RouteError(path + "." + key + ": missing required key");
    }
    return *value;
}

void requireObjectType(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::Object) {
        throw RouteError(path + ": expected JSON object");
    }
}

void requireArrayType(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::Array) {
        throw RouteError(path + ": expected JSON array");
    }
}

[[nodiscard]] std::string requireString(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::String) {
        throw RouteError(path + ": expected string");
    }
    return value.string;
}

[[nodiscard]] double requireNumber(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::Number || !std::isfinite(value.number)) {
        throw RouteError(path + ": expected finite number");
    }
    return value.number;
}

[[nodiscard]] bool requireBool(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::Bool) {
        throw RouteError(path + ": expected boolean");
    }
    return value.boolean;
}

[[nodiscard]] int requireInteger(const JsonValue& value, const std::string& path) {
    if (value.type != JsonValue::Type::Number || !value.integerLiteral ||
        !std::isfinite(value.number) || value.number < static_cast<double>(std::numeric_limits<int>::min()) ||
        value.number > static_cast<double>(std::numeric_limits<int>::max())) {
        throw RouteError(path + ": expected integer");
    }
    return static_cast<int>(value.number);
}

// ---------------------------------------------------------------------------
// 名称/UTF-8 与通用校验辅助。
// ---------------------------------------------------------------------------

[[nodiscard]] std::string trimAscii(std::string value) {
    const auto isSpace = [](unsigned char character) {
        return character == ' ' || character == '\t' || character == '\n' ||
               character == '\r' || character == '\v' || character == '\f';
    };
    value.erase(value.begin(), std::find_if_not(value.begin(), value.end(), isSpace));
    value.erase(std::find_if_not(value.rbegin(), value.rend(), isSpace).base(), value.end());
    return value;
}

/// 统计 UTF-8 码点并校验基本编码合法性（拒绝孤立续字节/截断/过长编码）。
[[nodiscard]] std::size_t utf8CodePointCount(const std::string& value) {
    std::size_t count = 0;
    std::size_t index = 0;
    while (index < value.size()) {
        const unsigned char first = static_cast<unsigned char>(value[index]);
        std::size_t extra = 0;
        std::uint32_t codePoint = 0;
        if (first < 0x80U) {
            extra = 0;
            codePoint = first;
        } else if ((first & 0xE0U) == 0xC0U) {
            extra = 1;
            codePoint = first & 0x1FU;
            if (codePoint < 2U) {
                throw RouteError("name contains an overlong UTF-8 sequence");
            }
        } else if ((first & 0xF0U) == 0xE0U) {
            extra = 2;
            codePoint = first & 0x0FU;
        } else if ((first & 0xF8U) == 0xF0U) {
            extra = 3;
            codePoint = first & 0x07U;
        } else {
            throw RouteError("name contains an invalid UTF-8 byte");
        }
        if (index + extra >= value.size()) {
            throw RouteError("name contains a truncated UTF-8 sequence");
        }
        for (std::size_t offset = 1; offset <= extra; ++offset) {
            const unsigned char next = static_cast<unsigned char>(value[index + offset]);
            if ((next & 0xC0U) != 0x80U) {
                throw RouteError("name contains an invalid UTF-8 continuation byte");
            }
            codePoint = (codePoint << 6U) | (next & 0x3FU);
        }
        if ((extra == 2 && codePoint < 0x800U) || (extra == 3 && codePoint < 0x10000U) ||
            codePoint > 0x10FFFFU || (codePoint >= 0xD800U && codePoint <= 0xDFFFU)) {
            throw RouteError("name contains an invalid UTF-8 code point");
        }
        ++count;
        index += extra + 1;
    }
    return count;
}

void validatePlanName(const std::string& name, const std::string& path) {
    const std::string trimmed = trimAscii(name);
    if (trimmed.empty()) {
        throw RouteError(path + ": mission name must not be empty");
    }
    const std::size_t codePoints = utf8CodePointCount(trimmed);
    if (codePoints > kMaxPlanNameCodePoints) {
        throw RouteError(path + ": mission name must be at most 32 Unicode code points");
    }
    for (const unsigned char character : trimmed) {
        if (character < 0x20U || character == 0x7FU) {
            throw RouteError(path + ": mission name contains a control character");
        }
    }
}

[[nodiscard]] double wrapYawDegrees(double degrees) {
    // 与旧 (yaw+180)%360-180 一致：结果落在 [-180, 180)。
    const double shifted = std::fmod(degrees + 180.0, 360.0);
    return (shifted < 0.0 ? shifted + 360.0 : shifted) - 180.0;
}

void validateTeam(const std::string& team, const std::string& path) {
    if (team != "blue" && team != "red") {
        throw RouteError(path + ": team must be 'blue' or 'red'");
    }
}

void validatePointList(const std::vector<WaypointPlanPoint>& points, const std::string& team,
                       int faultIndex, const std::string& path) {
    if (points.empty() || points.size() > kMaxPlanPoints) {
        throw RouteError(path + ": expected 1 to 12 waypoints");
    }
    const Vec3 home = homeForTeam(team);
    double previousX = home.x();
    double previousY = home.y();
    for (std::size_t index = 0; index < points.size(); ++index) {
        const WaypointPlanPoint& point = points[index];
        const std::string prefix = path + "[" + std::to_string(index) + "]";
        const auto finite = [&prefix](double value, const char* field) {
            if (!std::isfinite(value)) {
                throw RouteError(prefix + "." + field + " must be finite");
            }
        };
        finite(point.xM, "x");
        finite(point.yM, "y");
        finite(point.heightM, "h");
        finite(point.speedMps, "speed");
        finite(point.holdTimeS, "hold");
        if (point.xM < kPlanMinXM || point.xM > kPlanMaxXM) {
            throw RouteError(prefix + ".x must be in [-13.9, 13.9]");
        }
        if (point.yM < kPlanMinYM || point.yM > kPlanMaxYM) {
            throw RouteError(prefix + ".y must be in [-7.4, 7.4]");
        }
        const double minHeight = index == 0 ? kMinAglM : kMinHeightM;
        if (point.heightM < minHeight || point.heightM > kPlanMaxHeightM) {
            throw RouteError(prefix + ".h is outside the allowed height range");
        }
        if (point.speedMps < kMinWaypointSpeedMps || point.speedMps > kMaxWaypointSpeedMps) {
            throw RouteError(prefix + ".speed must be in [0.5, 3.375]");
        }
        if (point.holdTimeS < 0.0 || point.holdTimeS > kMaxWaypointHoldS) {
            throw RouteError(prefix + ".hold must be in [0, 5]");
        }
        if (point.yawDeg.has_value()) {
            if (!std::isfinite(*point.yawDeg)) {
                throw RouteError(prefix + ".yaw must be finite");
            }
            if (*point.yawDeg < -360.0 || *point.yawDeg > 360.0) {
                throw RouteError(prefix + ".yaw must be in [-360, 360]");
            }
        }
        const double spacing = std::hypot(point.xM - previousX, point.yM - previousY);
        if (spacing < kMinHorizontalSpacingM) {
            throw RouteError(prefix + ": horizontal spacing from previous point must be at least 0.25 m");
        }
        if (faultIndex == static_cast<int>(index) + 1 &&
            (spacing < kMinFaultLegDistanceM || point.speedMps < kMinFaultLegSpeedMps)) {
            throw RouteError(prefix + ": fault-injection leg requires at least 2.5 m and 0.85 m/s");
        }
        previousX = point.xM;
        previousY = point.yM;
    }
}

void validateWaypointPlan(const WaypointPlan& plan) {
    validatePlanName(plan.name, "mission plan.name");
    validateTeam(plan.team, "mission plan.team");
    if (plan.tmfSize.has_value() && *plan.tmfSize != 16 && *plan.tmfSize != 32) {
        throw RouteError("mission plan.tmf_size must be 16 or 32");
    }
    if (plan.faultIndex < 0 || plan.faultIndex > static_cast<int>(plan.points.size())) {
        throw RouteError("mission plan.fault must be 0 or a 1-based waypoint index");
    }
    if (!std::isfinite(plan.gapS) || plan.gapS < kMinGapS || plan.gapS > kMaxGapS) {
        throw RouteError("mission plan.gap must be in [0.25, 6]");
    }
    validatePointList(plan.points, plan.team, plan.faultIndex, "mission plan.points");
    if (plan.obstacle && plan.faultIndex == 1) {
        throw RouteError("mission plan.obstacle and fault segment 1 are mutually exclusive");
    }
}

// ---------------------------------------------------------------------------
// JSON → DTO
// ---------------------------------------------------------------------------

void rejectUnsupportedKey(const std::string& key, const std::string& path) {
    if (key == "observe" || key == "observe_side" || key == "attack" || key == "editable" ||
        key == "moving" || key == "crossing" || key == "manual") {
        throw RouteError(path + "." + key + ": not migrated offline (simulation/observation/attack-only field)");
    }
    throw RouteError(path + "." + key + ": unknown key");
}

[[nodiscard]] WaypointPlanPoint parsePlanPoint(const JsonValue& node, const std::string& path) {
    requireObjectType(node, path);
    static const std::string kAllowed[] = {"x", "y", "h", "speed", "hold", "yaw"};
    for (const auto& entry : node.object) {
        if (std::find(std::begin(kAllowed), std::end(kAllowed), entry.first) == std::end(kAllowed)) {
            throw RouteError(path + "." + entry.first + ": unknown key");
        }
    }
    WaypointPlanPoint point;
    point.xM = requireNumber(requireField(node, "x", path), path + ".x");
    point.yM = requireNumber(requireField(node, "y", path), path + ".y");
    point.heightM = requireNumber(requireField(node, "h", path), path + ".h");
    point.speedMps = requireNumber(requireField(node, "speed", path), path + ".speed");
    point.holdTimeS = requireNumber(requireField(node, "hold", path), path + ".hold");
    const JsonValue* yaw = node.find("yaw");
    if (yaw != nullptr && yaw->type != JsonValue::Type::Null) {
        const double degrees = requireNumber(*yaw, path + ".yaw");
        if (degrees < -360.0 || degrees > 360.0) {
            throw RouteError(path + ".yaw must be in [-360, 360]");
        }
        point.yawDeg = wrapYawDegrees(degrees);
    }
    return point;
}

[[nodiscard]] std::vector<WaypointPlanPoint> parsePointArray(const JsonValue& node,
                                                            const std::string& path) {
    requireArrayType(node, path);
    if (node.array.empty() || node.array.size() > kMaxPlanPoints) {
        throw RouteError(path + ": expected 1 to 12 waypoints");
    }
    std::vector<WaypointPlanPoint> points;
    points.reserve(node.array.size());
    for (std::size_t index = 0; index < node.array.size(); ++index) {
        points.push_back(parsePlanPoint(node.array[index], path + "[" + std::to_string(index) + "]"));
    }
    return points;
}

[[nodiscard]] std::string readJsonFile(const std::filesystem::path& path, const char* label) {
    std::error_code error;
    if (!std::filesystem::exists(path, error) || error) {
        throw RouteError(std::string(label) + ": file not found: " + path.string());
    }
    if (!std::filesystem::is_regular_file(path, error) || error) {
        throw RouteError(std::string(label) + ": not a regular file: " + path.string());
    }
    constexpr std::uintmax_t kMaxBytes = 1024U * 1024U;
    const std::uintmax_t size = std::filesystem::file_size(path, error);
    if (error || size > kMaxBytes) {
        throw RouteError(std::string(label) + ": file is unreadable or larger than 1 MiB: " + path.string());
    }
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw RouteError(std::string(label) + ": cannot open file: " + path.string());
    }
    std::string text(size, '\0');
    if (size > 0) {
        input.read(text.data(), static_cast<std::streamsize>(size));
        if (!input) {
            throw RouteError(std::string(label) + ": failed to read file: " + path.string());
        }
    }
    return text;
}

}  // namespace

Vec3 homeForTeam(std::string_view team) {
    if (team == "blue") {
        return Vec3{kHomeEnuXM, kHomeEnuYM, kHomeEnuZM};
    }
    if (team == "red") {
        return Vec3{-kHomeEnuXM, -kHomeEnuYM, kHomeEnuZM};
    }
    throw RouteError("team must be 'blue' or 'red'");
}

const char* toString(RouteGuidanceMode mode) {
    switch (mode) {
        case RouteGuidanceMode::Waypoints: return "waypoints";
        case RouteGuidanceMode::Moving: return "moving";
        case RouteGuidanceMode::Crossing: return "crossing";
        case RouteGuidanceMode::Manual: return "manual";
    }
    return "unknown";
}

void validateRoutePlan(const RoutePlan& plan) {
    const auto finitePositive = [](double value, const char* field) {
        if (!(std::isfinite(value) && value > 0.0)) {
            throw RouteError(std::string("route.") + field + " must be finite and > 0");
        }
    };
    if (!plan.homePositionEnuM.allFinite()) {
        throw RouteError("route.homePositionEnuM must be finite");
    }
    if (!std::isfinite(plan.homeYawEnuRad)) {
        throw RouteError("route.homeYawEnuRad must be finite");
    }
    if (plan.waypoints.empty()) {
        throw RouteError("route must contain at least one waypoint");
    }
    if (plan.waypoints.size() > kMaxPlanPoints) {
        throw RouteError("route must contain at most 12 waypoints");
    }
    for (std::size_t index = 0; index < plan.waypoints.size(); ++index) {
        const RouteWaypoint& waypoint = plan.waypoints[index];
        const std::string prefix = "route.waypoints[" + std::to_string(index) + "]";
        if (!waypoint.positionEnuM.allFinite()) {
            throw RouteError(prefix + ".positionEnuM must be finite");
        }
        if (waypoint.yawEnuRad.has_value() && !std::isfinite(*waypoint.yawEnuRad)) {
            throw RouteError(prefix + ".yawEnuRad must be finite");
        }
        if (!(std::isfinite(waypoint.speedMps) && waypoint.speedMps > 0.0)) {
            throw RouteError(prefix + ".speedMps must be finite and > 0");
        }
        if (!(std::isfinite(waypoint.holdTimeS) && waypoint.holdTimeS >= 0.0)) {
            throw RouteError(prefix + ".holdTimeS must be finite and >= 0");
        }
    }
    finitePositive(plan.positionToleranceM, "positionToleranceM");
    finitePositive(plan.speedToleranceMps, "speedToleranceMps");
    finitePositive(plan.takeoffSpeedMps, "takeoffSpeedMps");
    finitePositive(plan.landingSpeedMps, "landingSpeedMps");
    finitePositive(plan.returnSpeedMps, "returnSpeedMps");
    finitePositive(plan.yawToleranceRad, "yawToleranceRad");
    if (plan.approachPointEnuM.has_value() && !plan.approachPointEnuM->allFinite()) {
        throw RouteError("route.approachPointEnuM must be finite");
    }
}

std::vector<ReturnLeg> buildReturnLegs(const RoutePlan& plan) {
    validateRoutePlan(plan);
    std::vector<ReturnLeg> legs;
    if (plan.returnMode != ReturnMode::ReverseWaypoints) {
        return legs;
    }
    const std::size_t count = plan.waypoints.size();
    if (count >= 2) {
        // 目标 j 从倒数第二个航点反向到 wp[0]；旧返回段速度取离开点 j+1 的速度并受 1.52 上限。
        for (std::size_t j = count - 1; j-- > 0;) {
            const double speed = std::min(plan.returnSpeedMps, plan.waypoints[j + 1].speedMps);
            legs.push_back(ReturnLeg{plan.waypoints[j].positionEnuM, speed, false});
        }
    }
    if (plan.approachPointEnuM.has_value()) {
        const Vec2& approach = *plan.approachPointEnuM;
        // 旧 ReturnPath.planApproach 的进近点与首航点同高（base+h），随后才进入 home/降落段。
        const double approachHeightM = plan.waypoints.front().positionEnuM.z();
        legs.push_back(ReturnLeg{
            Vec3{approach.x(), approach.y(), approachHeightM},
            std::min(plan.returnSpeedMps, kReturnApproachSpeedMps), true});
    }
    return legs;
}

RoutePlan routePlanFromMissionDefinition(const MissionDefinition& definition) {
    if (!definition.homePositionEnuM.allFinite()) {
        throw RouteError("mission.homePositionEnuM must be finite");
    }
    if (!std::isfinite(definition.homeYawEnuRad)) {
        throw RouteError("mission.homeYawEnuRad must be finite");
    }
    if (definition.waypoints.empty() || definition.waypoints.size() > kMaxPlanPoints) {
        throw RouteError("mission must contain 1 to 12 waypoints");
    }
    const auto positive = [](double value, const char* field) {
        if (!(std::isfinite(value) && value > 0.0)) {
            throw RouteError(std::string("mission.") + field + " must be finite and > 0");
        }
    };
    positive(definition.positionToleranceM, "positionToleranceM");
    positive(definition.speedToleranceMps, "speedToleranceMps");
    positive(definition.takeoffSpeedMps, "takeoffSpeedMps");
    positive(definition.transitSpeedMps, "transitSpeedMps");
    positive(definition.landingSpeedMps, "landingSpeedMps");
    RoutePlan plan;
    plan.name = definition.name;
    plan.homePositionEnuM = definition.homePositionEnuM;
    plan.homeYawEnuRad = definition.homeYawEnuRad;
    plan.positionToleranceM = definition.positionToleranceM;
    plan.speedToleranceMps = definition.speedToleranceMps;
    plan.takeoffSpeedMps = definition.takeoffSpeedMps;
    plan.landingSpeedMps = definition.landingSpeedMps;
    plan.returnSpeedMps = definition.transitSpeedMps;
    plan.yawToleranceRad = kYawArrivalToleranceRad;
    plan.landAtEnd = definition.landAtEnd;
    plan.returnMode = ReturnMode::DirectToHome;
    plan.approachPointEnuM.reset();
    plan.waypoints.reserve(definition.waypoints.size());
    for (const Waypoint& waypoint : definition.waypoints) {
        if (!waypoint.positionEnuM.allFinite() || !std::isfinite(waypoint.yawEnuRad) ||
            !(std::isfinite(waypoint.holdTimeS) && waypoint.holdTimeS >= 0.0)) {
            throw RouteError("mission waypoint has non-finite position/yaw or invalid hold time");
        }
        RouteWaypoint converted;
        converted.positionEnuM = waypoint.positionEnuM;
        converted.yawEnuRad = waypoint.yawEnuRad;
        converted.speedMps = definition.transitSpeedMps;
        converted.holdTimeS = waypoint.holdTimeS;
        plan.waypoints.push_back(converted);
    }
    validateRoutePlan(plan);
    return plan;
}

std::optional<MissionDefinition> toMissionDefinition(const RoutePlan& plan, std::string& reason) {
    reason.clear();
    validateRoutePlan(plan);
    if (plan.returnMode != ReturnMode::DirectToHome) {
        reason = "reverse-waypoint return route is not representable in MissionDefinition";
        return std::nullopt;
    }
    if (plan.approachPointEnuM.has_value()) {
        reason = "approach point is not representable in MissionDefinition";
        return std::nullopt;
    }
    const double transitSpeed = plan.waypoints.front().speedMps;
    for (std::size_t index = 0; index < plan.waypoints.size(); ++index) {
        const RouteWaypoint& waypoint = plan.waypoints[index];
        if (!waypoint.yawEnuRad.has_value()) {
            reason = "waypoint " + std::to_string(index + 1) + " has no yaw, which MissionDefinition requires";
            return std::nullopt;
        }
        if (std::abs(waypoint.speedMps - transitSpeed) > 1.0e-9) {
            reason = "per-waypoint speeds differ, which MissionDefinition cannot represent";
            return std::nullopt;
        }
    }
    MissionDefinition definition;
    definition.name = plan.name;
    definition.homePositionEnuM = plan.homePositionEnuM;
    definition.homeYawEnuRad = plan.homeYawEnuRad;
    definition.positionToleranceM = plan.positionToleranceM;
    definition.speedToleranceMps = plan.speedToleranceMps;
    definition.takeoffSpeedMps = plan.takeoffSpeedMps;
    definition.transitSpeedMps = transitSpeed;
    definition.landingSpeedMps = plan.landingSpeedMps;
    definition.landAtEnd = plan.landAtEnd;
    definition.waypoints.reserve(plan.waypoints.size());
    for (const RouteWaypoint& waypoint : plan.waypoints) {
        Waypoint converted;
        converted.positionEnuM = waypoint.positionEnuM;
        converted.yawEnuRad = *waypoint.yawEnuRad;
        converted.holdTimeS = waypoint.holdTimeS;
        definition.waypoints.push_back(converted);
    }
    return definition;
}

WaypointPlan parseWaypointPlanJson(std::string_view json) {
    const JsonValue root = JsonParser(json).parseDocument();
    requireObjectType(root, "mission plan");
    static const std::string kAllowed[] = {"name", "points", "fault", "gap", "team",
                                           "tmf_size", "radar_board", "obstacle"};
    for (const auto& entry : root.object) {
        if (std::find(std::begin(kAllowed), std::end(kAllowed), entry.first) == std::end(kAllowed)) {
            rejectUnsupportedKey(entry.first, "mission plan");
        }
    }
    WaypointPlan plan;
    plan.name = requireString(requireField(root, "name", "mission plan"), "mission plan.name");
    plan.points = parsePointArray(requireField(root, "points", "mission plan"), "mission plan.points");
    plan.faultIndex = requireInteger(requireField(root, "fault", "mission plan"), "mission plan.fault");
    plan.gapS = requireNumber(requireField(root, "gap", "mission plan"), "mission plan.gap");
    if (const JsonValue* team = root.find("team"); team != nullptr) {
        plan.team = requireString(*team, "mission plan.team");
    }
    if (const JsonValue* tmf = root.find("tmf_size"); tmf != nullptr) {
        plan.tmfSize = requireInteger(*tmf, "mission plan.tmf_size");
    }
    if (const JsonValue* radar = root.find("radar_board"); radar != nullptr) {
        plan.radarBoard = requireBool(*radar, "mission plan.radar_board");
    }
    if (const JsonValue* obstacle = root.find("obstacle"); obstacle != nullptr) {
        plan.obstacle = requireBool(*obstacle, "mission plan.obstacle");
    }
    validateWaypointPlan(plan);
    return plan;
}

RouteTask parseRoutePackageJson(std::string_view json) {
    const JsonValue root = JsonParser(json).parseDocument();
    requireObjectType(root, "route package");
    static const std::string kAllowedRoot[] = {"schema", "terrain", "mission", "requirements", "guidance"};
    for (const auto& entry : root.object) {
        if (std::find(std::begin(kAllowedRoot), std::end(kAllowedRoot), entry.first) ==
            std::end(kAllowedRoot)) {
            throw RouteError("route package." + entry.first + ": unknown key");
        }
    }
    const std::string schema =
        requireString(requireField(root, "schema", "route package"), "route package.schema");
    if (schema != "boom-birds.route.v1") {
        throw RouteError("route package.schema: expected 'boom-birds.route.v1'");
    }
    const std::string terrain =
        requireString(requireField(root, "terrain", "route package"), "route package.terrain");
    if (terrain == "flat") {
        throw RouteError("route package.terrain: flat observation routes are not migrated offline");
    }
    if (terrain != "27uc") {
        throw RouteError("route package.terrain: unknown terrain '" + terrain + "'");
    }
    const JsonValue mission = requireField(root, "mission", "route package");
    requireObjectType(mission, "route package.mission");
    static const std::string kAllowedMission[] = {"name", "points", "team", "tmf_size", "radar_board",
                                                  "observe", "observe_side", "attack", "editable"};
    for (const auto& entry : mission.object) {
        if (std::find(std::begin(kAllowedMission), std::end(kAllowedMission), entry.first) ==
            std::end(kAllowedMission)) {
            throw RouteError("route package.mission." + entry.first + ": unknown key");
        }
        if (entry.first == "observe" || entry.first == "observe_side" || entry.first == "attack" ||
            entry.first == "editable") {
            throw RouteError("route package.mission." + entry.first +
                             ": not migrated offline (observation/attack/editable route)");
        }
    }
    RouteTask task;
    task.terrain = "27uc";
    task.name = requireString(requireField(mission, "name", "route package.mission"),
                              "route package.mission.name");
    task.points = parsePointArray(requireField(mission, "points", "route package.mission"),
                                  "route package.mission.points");
    task.team = requireString(requireField(mission, "team", "route package.mission"),
                              "route package.mission.team");
    task.tmfSize = requireInteger(requireField(mission, "tmf_size", "route package.mission"),
                                  "route package.mission.tmf_size");
    if (task.tmfSize != 16 && task.tmfSize != 32) {
        throw RouteError("route package.mission.tmf_size must be 16 or 32");
    }
    if (const JsonValue* radar = mission.find("radar_board"); radar != nullptr) {
        (void)requireBool(*radar, "route package.mission.radar_board");
    }
    task.radarBoard = true;  // 旧 readRoute 强制己方雷达双板辅助定位。
    task.guidance = RouteGuidanceMode::Waypoints;
    if (const JsonValue* guidance = root.find("guidance"); guidance != nullptr) {
        const std::string mode = requireString(*guidance, "route package.guidance");
        if (mode == "waypoints") {
            task.guidance = RouteGuidanceMode::Waypoints;
        } else if (mode == "moving") {
            task.guidance = RouteGuidanceMode::Moving;
        } else if (mode == "crossing") {
            task.guidance = RouteGuidanceMode::Crossing;
        } else if (mode == "manual") {
            task.guidance = RouteGuidanceMode::Manual;
        } else {
            throw RouteError("route package.guidance: expected waypoints/moving/crossing/manual");
        }
    }
    validatePlanName(task.name, "route package.mission.name");
    validateTeam(task.team, "route package.mission.team");
    validatePointList(task.points, task.team, 0, "route package.mission.points");
    return task;
}

WaypointPlan loadWaypointPlanFile(const std::filesystem::path& path) {
    const std::string text = readJsonFile(path, "mission plan");
    try {
        return parseWaypointPlanJson(text);
    } catch (const RouteError& error) {
        throw RouteError(path.string() + ": " + error.what());
    }
}

RouteTask loadRoutePackageFile(const std::filesystem::path& path) {
    const std::string text = readJsonFile(path, "route package");
    try {
        return parseRoutePackageJson(text);
    } catch (const RouteError& error) {
        throw RouteError(path.string() + ": " + error.what());
    }
}

RoutePlan routePlanFromWaypointPlan(const WaypointPlan& plan, const WaypointPlanRouteOptions& options) {
    validateWaypointPlan(plan);
    if (!options.homePositionEnuM.allFinite() || !std::isfinite(options.homeYawEnuRad)) {
        throw RouteError("route options home position/yaw must be finite");
    }
    const auto positive = [](double value, const char* field) {
        if (!(std::isfinite(value) && value > 0.0)) {
            throw RouteError(std::string("route options.") + field + " must be finite and > 0");
        }
    };
    positive(options.landingSpeedMps, "landingSpeedMps");
    positive(options.positionToleranceM, "positionToleranceM");
    positive(options.speedToleranceMps, "speedToleranceMps");
    positive(options.yawToleranceRad, "yawToleranceRad");
    positive(options.returnSpeedMps, "returnSpeedMps");
    positive(options.approachDistanceM, "approachDistanceM");
    constexpr double kPi = 3.14159265358979323846;
    RoutePlan route;
    route.name = plan.name;
    route.homePositionEnuM = options.homePositionEnuM;
    route.homeYawEnuRad = options.homeYawEnuRad;
    route.positionToleranceM = options.positionToleranceM;
    route.speedToleranceMps = options.speedToleranceMps;
    route.takeoffSpeedMps = plan.points.front().speedMps;
    route.landingSpeedMps = options.landingSpeedMps;
    route.returnSpeedMps = options.returnSpeedMps;
    route.yawToleranceRad = options.yawToleranceRad;
    route.landAtEnd = true;
    route.returnMode = ReturnMode::ReverseWaypoints;
    const Vec3& home = options.homePositionEnuM;
    route.waypoints.reserve(plan.points.size());
    for (const WaypointPlanPoint& point : plan.points) {
        RouteWaypoint waypoint;
        // 旧 mission.json 的 x/y 是 27UC 场地绝对 ENU 水平坐标（旧 normalizedWaypoint 以 HOME[:2]
        // 作为首点间距基准，checkedRoute 直接以 wp.x/wp.y 作为绝对目标）；h 相对起飞点 HOME[2]。
        waypoint.positionEnuM = Vec3{point.xM, point.yM, home.z() + point.heightM};
        if (point.yawDeg.has_value()) {
            waypoint.yawEnuRad = (*point.yawDeg) * kPi / 180.0;
        }
        waypoint.speedMps = point.speedMps;
        waypoint.holdTimeS = point.holdTimeS;
        route.waypoints.push_back(waypoint);
    }
    route.approachPointEnuM = Vec2{home.x() + options.approachDistanceM * std::cos(options.homeYawEnuRad),
                                   home.y() + options.approachDistanceM * std::sin(options.homeYawEnuRad)};
    validateRoutePlan(route);
    return route;
}

}  // namespace boomBirds::navigation
