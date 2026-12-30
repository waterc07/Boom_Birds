#include "perception/front/RadarBoardGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace boomBirds::front {

namespace {
constexpr double kPi = 3.14159265358979323846;
const Vec3 kUp{0.0, 0.0, 1.0};
constexpr double kMaxPanelCenter = 1.0;  // max(abs(PANELS))

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type{Type::Null};
    bool boolean{false};
    double number{0.0};
    std::string string;
    std::vector<JsonValue> array;
    std::map<std::string, JsonValue> object;

    [[nodiscard]] const JsonValue* find(std::string_view key) const {
        if (type != Type::Object) {
            return nullptr;
        }
        const auto it = object.find(std::string(key));
        return it == object.end() ? nullptr : &it->second;
    }
};

class JsonParser {
public:
    explicit JsonParser(std::string_view text) : text_(text) {}

    JsonValue parse() {
        skipWhitespace();
        JsonValue value = parseValue();
        skipWhitespace();
        if (position_ != text_.size()) {
            fail("trailing characters after JSON value");
        }
        return value;
    }

private:
    [[noreturn]] void fail(const std::string& message) const {
        throw std::invalid_argument("radar board JSON error at byte " + std::to_string(position_) + ": " + message);
    }

    void skipWhitespace() {
        while (position_ < text_.size()) {
            const char current = text_[position_];
            if (current == ' ' || current == '\t' || current == '\n' || current == '\r') {
                ++position_;
            } else {
                break;
            }
        }
    }

    char peek() const {
        if (position_ >= text_.size()) {
            fail("unexpected end of input");
        }
        return text_[position_];
    }

    bool consume(char expected) {
        if (position_ < text_.size() && text_[position_] == expected) {
            ++position_;
            return true;
        }
        return false;
    }

    void expect(char expected) {
        if (!consume(expected)) {
            fail(std::string("expected '") + expected + "'");
        }
    }

    static void appendUtf8(std::string& output, unsigned int codePoint) {
        if (codePoint <= 0x7FU) {
            output.push_back(static_cast<char>(codePoint));
        } else if (codePoint <= 0x7FFU) {
            output.push_back(static_cast<char>(0xC0U | (codePoint >> 6U)));
            output.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
        } else {
            output.push_back(static_cast<char>(0xE0U | (codePoint >> 12U)));
            output.push_back(static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU)));
            output.push_back(static_cast<char>(0x80U | (codePoint & 0x3FU)));
        }
    }

    std::string parseString() {
        expect('"');
        std::string output;
        while (position_ < text_.size()) {
            const char current = text_[position_++];
            if (current == '"') {
                return output;
            }
            if (static_cast<unsigned char>(current) < 0x20U) {
                fail("unescaped control character in string");
            }
            if (current != '\\') {
                output.push_back(current);
                continue;
            }
            if (position_ >= text_.size()) {
                fail("unfinished escape sequence");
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
                    if (position_ + 4 > text_.size()) {
                        fail("short unicode escape");
                    }
                    unsigned int codePoint = 0;
                    for (int digit = 0; digit < 4; ++digit) {
                        const char hex = text_[position_++];
                        codePoint <<= 4U;
                        if (hex >= '0' && hex <= '9') {
                            codePoint |= static_cast<unsigned int>(hex - '0');
                        } else if (hex >= 'a' && hex <= 'f') {
                            codePoint |= static_cast<unsigned int>(hex - 'a' + 10);
                        } else if (hex >= 'A' && hex <= 'F') {
                            codePoint |= static_cast<unsigned int>(hex - 'A' + 10);
                        } else {
                            fail("invalid unicode escape digit");
                        }
                    }
                    appendUtf8(output, codePoint);
                    break;
                }
                default: fail("unsupported escape sequence");
            }
        }
        fail("unterminated string");
    }

    JsonValue parseNumber() {
        const std::size_t start = position_;
        while (position_ < text_.size()) {
            const char current = text_[position_];
            if ((current >= '0' && current <= '9') || current == '-' || current == '+' || current == '.' ||
                current == 'e' || current == 'E') {
                ++position_;
            } else {
                break;
            }
        }
        const std::string token(text_.substr(start, position_ - start));
        char* end = nullptr;
        const double value = std::strtod(token.c_str(), &end);
        if (token.empty() || end == nullptr || *end != '\0' || !std::isfinite(value)) {
            fail("invalid number");
        }
        JsonValue result;
        result.type = JsonValue::Type::Number;
        result.number = value;
        return result;
    }

    JsonValue parseArray() {
        expect('[');
        JsonValue result;
        result.type = JsonValue::Type::Array;
        skipWhitespace();
        if (consume(']')) {
            return result;
        }
        while (true) {
            skipWhitespace();
            result.array.push_back(parseValue());
            skipWhitespace();
            if (consume(']')) {
                return result;
            }
            expect(',');
        }
    }

    JsonValue parseObject() {
        expect('{');
        JsonValue result;
        result.type = JsonValue::Type::Object;
        skipWhitespace();
        if (consume('}')) {
            return result;
        }
        while (true) {
            skipWhitespace();
            std::string key = parseString();
            skipWhitespace();
            expect(':');
            skipWhitespace();
            if (result.object.find(key) != result.object.end()) {
                fail("duplicate object key '" + key + "'");
            }
            result.object.emplace(std::move(key), parseValue());
            skipWhitespace();
            if (consume('}')) {
                return result;
            }
            expect(',');
        }
    }

    JsonValue parseValue() {
        skipWhitespace();
        if (position_ >= text_.size()) {
            fail("unexpected end of input");
        }
        const char current = peek();
        if (current == '{') {
            return parseObject();
        }
        if (current == '[') {
            return parseArray();
        }
        if (current == '"') {
            JsonValue result;
            result.type = JsonValue::Type::String;
            result.string = parseString();
            return result;
        }
        if (text_.substr(position_, 4) == "true") {
            position_ += 4;
            JsonValue result;
            result.type = JsonValue::Type::Bool;
            result.boolean = true;
            return result;
        }
        if (text_.substr(position_, 5) == "false") {
            position_ += 5;
            JsonValue result;
            result.type = JsonValue::Type::Bool;
            result.boolean = false;
            return result;
        }
        if (text_.substr(position_, 4) == "null") {
            position_ += 4;
            return JsonValue{};
        }
        return parseNumber();
    }

    std::string_view text_;
    std::size_t position_{0};
};

const JsonValue& requireObject(const JsonValue& value, const std::string& label) {
    if (value.type != JsonValue::Type::Object) {
        throw std::invalid_argument("radar board JSON: expected object at " + label);
    }
    return value;
}

const JsonValue& requireField(const JsonValue& object, std::string_view key, const std::string& label) {
    const JsonValue* field = object.find(key);
    if (field == nullptr) {
        throw std::invalid_argument("radar board JSON: missing field '" + std::string(key) + "' at " + label);
    }
    return *field;
}

std::string requireString(const JsonValue& object, std::string_view key, const std::string& label) {
    const JsonValue& field = requireField(object, key, label);
    if (field.type != JsonValue::Type::String) {
        throw std::invalid_argument("radar board JSON: field '" + std::string(key) + "' must be a string");
    }
    return field.string;
}

double requireNumber(const JsonValue& object, std::string_view key, const std::string& label) {
    const JsonValue& field = requireField(object, key, label);
    if (field.type != JsonValue::Type::Number || !std::isfinite(field.number)) {
        throw std::invalid_argument("radar board JSON: field '" + std::string(key) + "' must be a finite number");
    }
    return field.number;
}

Vec3 requireVec3(const JsonValue& object, std::string_view key, const std::string& label) {
    const JsonValue& field = requireField(object, key, label);
    if (field.type != JsonValue::Type::Array || field.array.size() != 3) {
        throw std::invalid_argument("radar board JSON: field '" + std::string(key) + "' must be a 3-element array");
    }
    Vec3 value{};
    for (std::size_t index = 0; index < 3; ++index) {
        if (field.array[index].type != JsonValue::Type::Number || !std::isfinite(field.array[index].number)) {
            throw std::invalid_argument("radar board JSON: non-finite array element in '" + std::string(key) + "'");
        }
        value[static_cast<Eigen::Index>(index)] = field.array[index].number;
    }
    return value;
}

}  // namespace

const char* toString(RadarSurveySource source) noexcept {
    return source == RadarSurveySource::Surveyed ? "surveyed" : "simulation";
}

Vec3 RadarBoard::worldPoint(double uM, double vM) const noexcept {
    return centerM + uM * right + vM * kUp;
}

std::array<Vec3, 7> RadarBoard::worldDots() const noexcept {
    std::array<Vec3, 7> dots{};
    for (std::size_t index = 0; index < dots.size(); ++index) {
        dots[index] = worldPoint(kRadarDots[index][0], kRadarDots[index][1]);
    }
    return dots;
}

RadarBoard makeRadarBoard(const RadarBoardSurvey& survey, bool requireSurvey) {
    if (survey.source != RadarSurveySource::Surveyed && requireSurvey) {
        throw std::invalid_argument("survey the installed radar panels first");
    }
    if (!survey.faceCenterM.allFinite() || !survey.platformCenterM.allFinite() || !std::isfinite(survey.inwardDeg)) {
        throw std::invalid_argument("invalid radar survey");
    }
    const double yaw = survey.inwardDeg * kPi / 180.0;
    const Vec3 normal{std::cos(yaw), std::sin(yaw), 0.0};
    const Vec3 right = kUp.cross(normal);
    const Vec3 offset = survey.faceCenterM - survey.platformCenterM;
    const double sideSign = survey.team == Team::Blue ? 1.0 : -1.0;
    const bool wrongSide = sideSign * survey.faceCenterM.x() < 14.0;
    const bool notFacingArena = normal.dot(-survey.faceCenterM) < 12.0;
    const bool footprintTooWide =
        std::abs(offset.dot(right)) + kMaxPanelCenter + kRadarPanelSizeUM * 0.5 > 1.70;
    const bool tooDeep = std::abs(offset.dot(normal)) + 0.003 > 0.58;
    const bool tooHigh = offset.z() + kRadarPanelSizeVM * 0.5 > 1.50;
    const bool tooLow = offset.z() - kRadarPanelSizeVM * 0.5 <= 1.10;
    if (wrongSide || notFacingArena || footprintTooWide || tooDeep || tooHigh || tooLow) {
        throw std::invalid_argument("wrong side, orientation, platform footprint or panel height");
    }
    return RadarBoard{survey.team, survey.faceCenterM, right, normal, survey.platformCenterM.z(), survey.source};
}

RadarBoard loadRadarBoardFromJson(std::string_view json, Team team, bool requireSurvey) {
    const JsonValue root = JsonParser(json).parse();
    requireObject(root, "root");
    const std::string design = requireString(root, "design", "root");
    if (design != kRadarBoardDesign) {
        throw std::invalid_argument("radar board design or team mismatch");
    }
    const std::string teamKey = toString(team);
    const JsonValue* row = root.find(teamKey);
    if (row == nullptr) {
        throw std::invalid_argument("radar board design or team mismatch");
    }
    requireObject(*row, teamKey);
    const std::string sourceText = requireString(*row, "source", teamKey);
    RadarSurveySource source{};
    if (sourceText == "simulation") {
        source = RadarSurveySource::Simulation;
    } else if (sourceText == "surveyed") {
        source = RadarSurveySource::Surveyed;
    } else {
        throw std::invalid_argument("radar board JSON: source must be simulation or surveyed");
    }
    RadarBoardSurvey survey;
    survey.team = team;
    survey.source = source;
    survey.faceCenterM = requireVec3(*row, "face_center_m", teamKey);
    survey.platformCenterM = requireVec3(*row, "platform_center_m", teamKey);
    survey.inwardDeg = requireNumber(*row, "inward_deg", teamKey);
    return makeRadarBoard(survey, requireSurvey);
}

RadarBoard loadRadarBoardFromFile(const std::filesystem::path& path, Team team, bool requireSurvey) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        throw std::invalid_argument("cannot open radar board config '" + path.string() + "'");
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    if (input.bad()) {
        throw std::invalid_argument("cannot read radar board config '" + path.string() + "'");
    }
    return loadRadarBoardFromJson(buffer.str(), team, requireSurvey);
}

}  // namespace boomBirds::front
