#include "web/Json.hpp"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

namespace boomBirds::web {
namespace {

[[noreturn]] void fail(const std::string& message) {
    throw JsonError(message);
}

int hexValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

class Parser {
public:
    Parser(std::string_view text, JsonLimits limits) : text_(text), limits_(limits) {}

    Json parse() {
        if (text_.size() > limits_.maxBytes) {
            fail("json input exceeds byte limit");
        }
        skipWhitespace();
        Json value = parseValue(0);
        skipWhitespace();
        if (position_ != text_.size()) {
            fail("unexpected trailing characters");
        }
        return value;
    }

private:
    char peek() const { return position_ < text_.size() ? text_[position_] : '\0'; }

    void skipWhitespace() {
        while (position_ < text_.size()) {
            const char c = text_[position_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                ++position_;
            } else {
                break;
            }
        }
    }

    void countNode() {
        ++nodeCount_;
        if (nodeCount_ > limits_.maxNodes) {
            fail("json node limit exceeded");
        }
    }

    [[noreturn]] void failAt(const std::string& message) const {
        throw JsonError("json parse error at byte " + std::to_string(position_) + ": " + message);
    }

    void expect(char expected) {
        if (position_ >= text_.size() || text_[position_] != expected) {
            failAt(std::string("expected '") + expected + "'");
        }
        ++position_;
    }

    void appendChecked(std::string& out, std::size_t start, const char* data, std::size_t length) {
        if (out.size() - start + length > limits_.maxStringBytes) {
            failAt("json string exceeds length limit");
        }
        out.append(data, length);
    }

    void appendCheckedChar(std::string& out, std::size_t start, char c) {
        if (out.size() - start + 1 > limits_.maxStringBytes) {
            failAt("json string exceeds length limit");
        }
        out.push_back(c);
    }

    void parseHexEscape(std::uint32_t& codePoint) {
        if (position_ + 4 > text_.size()) {
            failAt("truncated unicode escape");
        }
        codePoint = 0;
        for (int index = 0; index < 4; ++index) {
            const int digit = hexValue(text_[position_ + static_cast<std::size_t>(index)]);
            if (digit < 0) {
                failAt("invalid unicode escape");
            }
            codePoint = (codePoint << 4U) | static_cast<std::uint32_t>(digit);
        }
        position_ += 4;
    }

    void parseStringInto(std::string& out) {
        const std::size_t start = out.size();
        expect('"');
        while (position_ < text_.size()) {
            const unsigned char c = static_cast<unsigned char>(text_[position_]);
            if (c == '"') {
                ++position_;
                return;
            }
            if (c < 0x20U) {
                failAt("unescaped control character in string");
            }
            if (c == '\\') {
                ++position_;
                if (position_ >= text_.size()) {
                    failAt("truncated escape sequence");
                }
                const char escape = text_[position_++];
                switch (escape) {
                    case '"': appendCheckedChar(out, start, '"'); break;
                    case '\\': appendCheckedChar(out, start, '\\'); break;
                    case '/': appendCheckedChar(out, start, '/'); break;
                    case 'b': appendCheckedChar(out, start, '\b'); break;
                    case 'f': appendCheckedChar(out, start, '\f'); break;
                    case 'n': appendCheckedChar(out, start, '\n'); break;
                    case 'r': appendCheckedChar(out, start, '\r'); break;
                    case 't': appendCheckedChar(out, start, '\t'); break;
                    case 'u': {
                        std::uint32_t codePoint = 0;
                        parseHexEscape(codePoint);
                        if (codePoint >= 0xD800U && codePoint <= 0xDBFFU) {
                            if (position_ + 2 > text_.size() || text_[position_] != '\\' ||
                                text_[position_ + 1] != 'u') {
                                failAt("lone high surrogate");
                            }
                            position_ += 2;
                            std::uint32_t low = 0;
                            parseHexEscape(low);
                            if (low < 0xDC00U || low > 0xDFFFU) {
                                failAt("invalid low surrogate");
                            }
                            codePoint = 0x10000U + ((codePoint - 0xD800U) << 10U) + (low - 0xDC00U);
                        } else if (codePoint >= 0xDC00U && codePoint <= 0xDFFFU) {
                            failAt("lone low surrogate");
                        }
                        char buffer[4];
                        std::size_t length = 0;
                        if (codePoint <= 0x7FU) {
                            buffer[0] = static_cast<char>(codePoint);
                            length = 1;
                        } else if (codePoint <= 0x7FFU) {
                            buffer[0] = static_cast<char>(0xC0U | (codePoint >> 6U));
                            buffer[1] = static_cast<char>(0x80U | (codePoint & 0x3FU));
                            length = 2;
                        } else if (codePoint <= 0xFFFFU) {
                            buffer[0] = static_cast<char>(0xE0U | (codePoint >> 12U));
                            buffer[1] = static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU));
                            buffer[2] = static_cast<char>(0x80U | (codePoint & 0x3FU));
                            length = 3;
                        } else {
                            buffer[0] = static_cast<char>(0xF0U | (codePoint >> 18U));
                            buffer[1] = static_cast<char>(0x80U | ((codePoint >> 12U) & 0x3FU));
                            buffer[2] = static_cast<char>(0x80U | ((codePoint >> 6U) & 0x3FU));
                            buffer[3] = static_cast<char>(0x80U | (codePoint & 0x3FU));
                            length = 4;
                        }
                        appendChecked(out, start, buffer, length);
                        break;
                    }
                    default: failAt("invalid escape sequence");
                }
                continue;
            }
            if (c < 0x80U) {
                appendCheckedChar(out, start, static_cast<char>(c));
                ++position_;
                continue;
            }
            // 严格校验原始 UTF-8 多字节序列：拒绝过长编码、代理区与 U+10FFFF 以上码点。
            const std::size_t begin = position_;
            std::size_t length = 0;
            unsigned char secondMin = 0x80U;
            unsigned char secondMax = 0xBFU;
            if (c >= 0xC2U && c <= 0xDFU) {
                length = 2;
            } else if (c == 0xE0U) {
                length = 3;
                secondMin = 0xA0U;
            } else if (c >= 0xE1U && c <= 0xECU) {
                length = 3;
            } else if (c == 0xEDU) {
                length = 3;
                secondMax = 0x9FU;
            } else if (c >= 0xEEU && c <= 0xEFU) {
                length = 3;
            } else if (c == 0xF0U) {
                length = 4;
                secondMin = 0x90U;
            } else if (c >= 0xF1U && c <= 0xF3U) {
                length = 4;
            } else if (c == 0xF4U) {
                length = 4;
                secondMax = 0x8FU;
            } else {
                failAt("invalid UTF-8 lead byte");
            }
            if (position_ + length > text_.size()) {
                failAt("truncated UTF-8 sequence");
            }
            const unsigned char second = static_cast<unsigned char>(text_[position_ + 1]);
            if (second < secondMin || second > secondMax) {
                failAt("invalid UTF-8 continuation byte");
            }
            for (std::size_t index = 2; index < length; ++index) {
                const unsigned char continuation = static_cast<unsigned char>(text_[position_ + index]);
                if (continuation < 0x80U || continuation > 0xBFU) {
                    failAt("invalid UTF-8 continuation byte");
                }
            }
            appendChecked(out, start, text_.data() + begin, length);
            position_ += length;
        }
        failAt("unterminated string");
    }

    Json parseNumber() {
        const std::size_t start = position_;
        if (peek() == '-') {
            ++position_;
        }
        if (position_ >= text_.size()) {
            failAt("truncated number");
        }
        if (text_[position_] == '0') {
            ++position_;
            if (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
                failAt("leading zero in number");
            }
        } else if (text_[position_] >= '1' && text_[position_] <= '9') {
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
                ++position_;
            }
        } else {
            failAt("invalid number");
        }
        bool isFloat = false;
        if (position_ < text_.size() && text_[position_] == '.') {
            isFloat = true;
            ++position_;
            if (position_ >= text_.size() || text_[position_] < '0' || text_[position_] > '9') {
                failAt("missing fraction digits");
            }
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
                ++position_;
            }
        }
        if (position_ < text_.size() && (text_[position_] == 'e' || text_[position_] == 'E')) {
            isFloat = true;
            ++position_;
            if (position_ < text_.size() && (text_[position_] == '+' || text_[position_] == '-')) {
                ++position_;
            }
            if (position_ >= text_.size() || text_[position_] < '0' || text_[position_] > '9') {
                failAt("missing exponent digits");
            }
            while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
                ++position_;
            }
        }
        const std::string_view token = text_.substr(start, position_ - start);
        if (!isFloat) {
            std::int64_t integer = 0;
            const auto result = std::from_chars(token.data(), token.data() + token.size(), integer);
            if (result.ec == std::errc() && result.ptr == token.data() + token.size()) {
                return Json(integer);
            }
            // 超出 int64 的整数字面量按 double 保存（Python 为任意精度 int；边界在文档中说明）。
        }
        double number = 0.0;
        const auto result = std::from_chars(token.data(), token.data() + token.size(), number,
                                            std::chars_format::general);
        if (result.ec != std::errc() || result.ptr != token.data() + token.size() || !std::isfinite(number)) {
            failAt("number out of range");
        }
        return Json(number);
    }

    void parseLiteral(std::string_view literal) {
        if (text_.substr(position_, literal.size()) != literal) {
            failAt("invalid literal");
        }
        position_ += literal.size();
    }

    Json parseArray(std::size_t depth) {
        expect('[');
        Json array = Json::makeArray();
        skipWhitespace();
        if (peek() == ']') {
            ++position_;
            return array;
        }
        while (true) {
            skipWhitespace();
            array.push(parseValue(depth + 1));
            skipWhitespace();
            if (peek() == ',') {
                ++position_;
                skipWhitespace();
                if (peek() == ']') {
                    failAt("trailing comma in array");
                }
                continue;
            }
            if (peek() == ']') {
                ++position_;
                return array;
            }
            failAt("expected ',' or ']' in array");
        }
    }

    Json parseObject(std::size_t depth) {
        expect('{');
        Json object = Json::makeObject();
        skipWhitespace();
        if (peek() == '}') {
            ++position_;
            return object;
        }
        while (true) {
            skipWhitespace();
            if (peek() != '"') {
                failAt("expected string key in object");
            }
            std::string key;
            parseStringInto(key);
            skipWhitespace();
            expect(':');
            skipWhitespace();
            Json value = parseValue(depth + 1);
            object.set(std::move(key), std::move(value));
            skipWhitespace();
            if (peek() == ',') {
                ++position_;
                skipWhitespace();
                if (peek() == '}') {
                    failAt("trailing comma in object");
                }
                continue;
            }
            if (peek() == '}') {
                ++position_;
                return object;
            }
            failAt("expected ',' or '}' in object");
        }
    }

    Json parseValue(std::size_t depth) {
        if (depth > limits_.maxDepth) {
            fail("json nesting exceeds depth limit");
        }
        countNode();
        skipWhitespace();
        if (position_ >= text_.size()) {
            failAt("unexpected end of input");
        }
        const char c = text_[position_];
        switch (c) {
            case '{': return parseObject(depth);
            case '[': return parseArray(depth);
            case '"': {
                std::string value;
                parseStringInto(value);
                return Json(std::move(value));
            }
            case 't': parseLiteral("true"); return Json(true);
            case 'f': parseLiteral("false"); return Json(false);
            case 'n': parseLiteral("null"); return Json(nullptr);
            default:
                if (c == '-' || (c >= '0' && c <= '9')) {
                    return parseNumber();
                }
                failAt("unexpected character");
        }
    }

    std::string_view text_;
    JsonLimits limits_;
    std::size_t position_{0};
    std::size_t nodeCount_{0};
};

[[noreturn]] void serializationFail(const std::string& message) {
    throw JsonError("json serialization error: " + message);
}

void appendEscapedString(const std::string& value, std::string& out) {
    out.push_back('"');
    for (const char raw : value) {
        const unsigned char c = static_cast<unsigned char>(raw);
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20U) {
                    static constexpr char kHex[] = "0123456789abcdef";
                    out += "\\u00";
                    out.push_back(kHex[(c >> 4U) & 0x0FU]);
                    out.push_back(kHex[c & 0x0FU]);
                } else {
                    out.push_back(raw);
                }
                break;
        }
    }
    out.push_back('"');
}

void dumpValue(const Json& value, std::string& out) {
    if (value.isNull()) {
        out += "null";
    } else if (value.isBool()) {
        out += value.boolValue() ? "true" : "false";
    } else if (value.isInteger()) {
        out += std::to_string(value.integerValue());
    } else if (value.isFloat()) {
        out += formatJsonFloat(value.numberValue());
    } else if (value.isString()) {
        appendEscapedString(value.stringValue(), out);
    } else if (value.isArray()) {
        out.push_back('[');
        bool first = true;
        for (const Json& item : value.arrayItems()) {
            if (!first) {
                out.push_back(',');
            }
            first = false;
            dumpValue(item, out);
        }
        out.push_back(']');
    } else if (value.isObject()) {
        out.push_back('{');
        bool first = true;
        for (const Json::Member& member : value.members()) {
            if (!first) {
                out.push_back(',');
            }
            first = false;
            appendEscapedString(member.first, out);
            out.push_back(':');
            dumpValue(member.second, out);
        }
        out.push_back('}');
    } else {
        serializationFail("unsupported value type");
    }
}

}  // namespace

Json Json::makeArray() {
    Json result;
    result.value_ = Array{};
    return result;
}

Json Json::makeObject() {
    Json result;
    result.value_ = Object{};
    return result;
}

Json Json::array(std::initializer_list<Json> values) {
    Json result = makeArray();
    result.arrayItems().assign(values.begin(), values.end());
    return result;
}

Json Json::object(std::initializer_list<Member> members) {
    Json result = makeObject();
    for (const Member& member : members) {
        result.set(member.first, member.second);
    }
    return result;
}

bool Json::isNull() const { return std::holds_alternative<std::monostate>(value_); }
bool Json::isBool() const { return std::holds_alternative<bool>(value_); }
bool Json::isInteger() const { return std::holds_alternative<std::int64_t>(value_); }
bool Json::isFloat() const { return std::holds_alternative<double>(value_); }
bool Json::isNumber() const { return isInteger() || isFloat(); }
bool Json::isString() const { return std::holds_alternative<std::string>(value_); }
bool Json::isArray() const { return std::holds_alternative<Array>(value_); }
bool Json::isObject() const { return std::holds_alternative<Object>(value_); }

bool Json::boolValue() const {
    if (!isBool()) {
        throw JsonError("json value is not a boolean");
    }
    return std::get<bool>(value_);
}

std::int64_t Json::integerValue() const {
    if (!isInteger()) {
        throw JsonError("json value is not an integer");
    }
    return std::get<std::int64_t>(value_);
}

double Json::numberValue() const {
    if (isInteger()) {
        return static_cast<double>(std::get<std::int64_t>(value_));
    }
    if (isFloat()) {
        return std::get<double>(value_);
    }
    throw JsonError("json value is not a number");
}

const std::string& Json::stringValue() const {
    if (!isString()) {
        throw JsonError("json value is not a string");
    }
    return std::get<std::string>(value_);
}

const Json::Array& Json::arrayItems() const {
    if (!isArray()) {
        throw JsonError("json value is not an array");
    }
    return std::get<Array>(value_);
}

Json::Array& Json::arrayItems() {
    if (!isArray()) {
        throw JsonError("json value is not an array");
    }
    return std::get<Array>(value_);
}

const Json::Object& Json::members() const {
    if (!isObject()) {
        throw JsonError("json value is not an object");
    }
    return std::get<Object>(value_);
}

Json::Object& Json::members() {
    if (!isObject()) {
        throw JsonError("json value is not an object");
    }
    return std::get<Object>(value_);
}

std::size_t Json::size() const {
    if (isArray()) return std::get<Array>(value_).size();
    if (isObject()) return std::get<Object>(value_).size();
    return 0;
}

bool Json::contains(std::string_view key) const { return find(key) != nullptr; }

const Json* Json::find(std::string_view key) const {
    if (!isObject()) {
        return nullptr;
    }
    for (const Member& member : std::get<Object>(value_)) {
        if (member.first == key) {
            return &member.second;
        }
    }
    return nullptr;
}

Json* Json::find(std::string_view key) {
    if (!isObject()) {
        return nullptr;
    }
    for (Member& member : std::get<Object>(value_)) {
        if (member.first == key) {
            return &member.second;
        }
    }
    return nullptr;
}

const Json& Json::at(std::string_view key) const {
    const Json* value = find(key);
    if (value == nullptr) {
        throw JsonError("missing json key: " + std::string(key));
    }
    return *value;
}

void Json::push(Json value) {
    if (!isArray()) {
        throw JsonError("json value is not an array");
    }
    std::get<Array>(value_).push_back(std::move(value));
}

void Json::set(std::string key, Json value) {
    if (!isObject()) {
        throw JsonError("json value is not an object");
    }
    Object& object = std::get<Object>(value_);
    for (Member& member : object) {
        if (member.first == key) {
            member.second = std::move(value);
            return;
        }
    }
    object.emplace_back(std::move(key), std::move(value));
}

bool Json::operator==(const Json& other) const {
    if (isNumber() && other.isNumber()) {
        return numberValue() == other.numberValue();
    }
    if (isNull() || isBool() || isString()) {
        if (!(isNull() && other.isNull()) && !(isBool() && other.isBool()) &&
            !(isString() && other.isString())) {
            return false;
        }
        if (isBool()) return boolValue() == other.boolValue();
        if (isString()) return stringValue() == other.stringValue();
        return true;
    }
    if (isArray() && other.isArray()) {
        const Array& left = arrayItems();
        const Array& right = other.arrayItems();
        if (left.size() != right.size()) {
            return false;
        }
        for (std::size_t index = 0; index < left.size(); ++index) {
            if (left[index] != right[index]) {
                return false;
            }
        }
        return true;
    }
    if (isObject() && other.isObject()) {
        const Object& left = members();
        const Object& right = other.members();
        if (left.size() != right.size()) {
            return false;
        }
        for (const Member& member : left) {
            const Json* otherValue = other.find(member.first);
            if (otherValue == nullptr || member.second != *otherValue) {
                return false;
            }
        }
        return true;
    }
    return false;
}

std::string formatJsonFloat(double value) {
    if (!std::isfinite(value)) {
        throw JsonError("json serialization error: non-finite number");
    }
    if (value == 0.0) {
        return std::signbit(value) ? "-0.0" : "0.0";
    }
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value, std::chars_format::scientific);
    if (result.ec != std::errc()) {
        throw JsonError("json serialization error: number formatting failed");
    }
    const std::string_view scientific(buffer, static_cast<std::size_t>(result.ptr - buffer));
    const std::size_t exponentPosition = scientific.find('e');
    if (exponentPosition == std::string_view::npos) {
        throw JsonError("json serialization error: unexpected number format");
    }
    bool negative = false;
    std::string_view mantissa = scientific.substr(0, exponentPosition);
    if (!mantissa.empty() && mantissa.front() == '-') {
        negative = true;
        mantissa.remove_prefix(1);
    }
    std::string digits;
    digits.reserve(mantissa.size());
    for (const char c : mantissa) {
        if (c != '.') {
            digits.push_back(c);
        }
    }
    while (digits.size() > 1 && digits.back() == '0') {
        digits.pop_back();
    }
    int exponent = 0;
    {
        std::string_view exponentText = scientific.substr(exponentPosition + 1);
        if (!exponentText.empty() && exponentText.front() == '+') {
            exponentText.remove_prefix(1);
        }
        const auto parsed = std::from_chars(exponentText.data(), exponentText.data() + exponentText.size(), exponent);
        if (parsed.ec != std::errc() || parsed.ptr != exponentText.data() + exponentText.size()) {
            throw JsonError("json serialization error: invalid exponent");
        }
    }
    std::string out;
    if (negative) {
        out.push_back('-');
    }
    if (exponent >= -4 && exponent < 16) {
        if (exponent >= 0) {
            const std::size_t integerDigits = static_cast<std::size_t>(exponent) + 1;
            if (digits.size() > integerDigits) {
                out.append(digits, 0, integerDigits);
                out.push_back('.');
                out.append(digits, integerDigits, std::string::npos);
            } else {
                out.append(digits);
                out.append(integerDigits - digits.size(), '0');
                out += ".0";
            }
        } else {
            out += "0.";
            out.append(static_cast<std::size_t>(-exponent) - 1, '0');
            out.append(digits);
        }
    } else {
        out.push_back(digits[0]);
        if (digits.size() > 1) {
            out.push_back('.');
            out.append(digits, 1, std::string::npos);
        }
        out.push_back('e');
        out.push_back(exponent < 0 ? '-' : '+');
        const int magnitude = exponent < 0 ? -exponent : exponent;
        if (magnitude < 10) {
            out.push_back('0');
        }
        out += std::to_string(magnitude);
    }
    return out;
}

Json parseJson(std::string_view text, const JsonLimits& limits) {
    return Parser(text, limits).parse();
}

std::string dumpJson(const Json& value) {
    std::string out;
    dumpValue(value, out);
    return out;
}

}  // namespace boomBirds::web
