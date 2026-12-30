#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace boomBirds::web {

/// JSON 解析/序列化错误。调用方按 HTTP 400 处理（请求体非法）或 500（本机记录非法）。
class JsonError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// 有界解析限制。旧台站请求体上限 16 KiB；这里额外限制嵌套深度、节点数与单字符串长度，
/// 防止畸形/深嵌套 JSON 造成栈耗尽或内存放大。
struct JsonLimits {
    std::size_t maxBytes{1024 * 1024};
    std::size_t maxDepth{64};
    std::size_t maxNodes{100000};
    std::size_t maxStringBytes{256 * 1024};
};

/// 有界 JSON DOM。保留对象键插入顺序、整数/浮点字面量类型：
/// - 旧 Python 校验用 type(v) is int / float 区分 fault、tmf_size、moving 等字段；
/// - 旧 json.dumps 输出整数字面量不带小数点、浮点字面量带小数点（如 2.0）。
/// 数值有限性在序列化时强制校验（allow_nan=False 语义），NaN/Infinity 不写入响应。
class Json {
public:
    using Array = std::vector<Json>;
    using Member = std::pair<std::string, Json>;
    using Object = std::vector<Member>;

    Json() = default;
    Json(std::nullptr_t) {}
    Json(bool value) : value_(value) {}
    Json(int value) : value_(static_cast<std::int64_t>(value)) {}
    Json(std::int64_t value) : value_(value) {}
    Json(double value) : value_(value) {}
    Json(const char* value) : value_(std::string(value)) {}
    Json(std::string value) : value_(std::move(value)) {}
    Json(std::string_view value) : value_(std::string(value)) {}

    static Json makeArray();
    static Json makeObject();
    static Json array(std::initializer_list<Json> values);
    static Json object(std::initializer_list<Member> members);

    bool isNull() const;
    bool isBool() const;
    bool isInteger() const;
    bool isFloat() const;
    bool isNumber() const;
    bool isString() const;
    bool isArray() const;
    bool isObject() const;

    bool boolValue() const;
    std::int64_t integerValue() const;
    /// 数值统一转 double；整数按 double 返回（仅用于比较/距离，不用于位精确输出）。
    double numberValue() const;
    const std::string& stringValue() const;
    const Array& arrayItems() const;
    Array& arrayItems();
    const Object& members() const;
    Object& members();

    std::size_t size() const;
    bool contains(std::string_view key) const;
    const Json* find(std::string_view key) const;
    Json* find(std::string_view key);
    /// 取值；键不存在或类型不是对象时抛 JsonError。
    const Json& at(std::string_view key) const;

    void push(Json value);
    /// 对象赋值：已有键原地覆盖（保持旧键位置，符合 Python dict），新键追加。
    void set(std::string key, Json value);

    /// 数值宽容的深比较（2 与 2.0 相等，布尔只与布尔相等；对应旧 Python dict == 语义）。
    bool operator==(const Json& other) const;
    bool operator!=(const Json& other) const { return !(*this == other); }

private:
    using Storage = std::variant<std::monostate, bool, std::int64_t, double, std::string, Array, Object>;
    Storage value_;
};

/// 解析严格 JSON（RFC 8259 子集：拒绝注释、单引号、尾逗号、前导零、NaN/Infinity、非法 UTF-8、孤立代理项）。
/// 重复键按 Python dict 语义：后者覆盖前者，键位置保留首次出现处。
Json parseJson(std::string_view text, const JsonLimits& limits = {});
/// 紧凑序列化（等价旧 json.dumps(ensure_ascii=False, allow_nan=False, separators=(',', ':'))）。
/// 非有限浮点抛 JsonError。
std::string dumpJson(const Json& value);

/// 按 Python repr 规则格式化有限 double（2.0 -> "2.0"，1e-5 -> "1e-05"，1e16 -> "1e+16"）。
/// 非有限值抛 JsonError。
std::string formatJsonFloat(double value);

}  // namespace boomBirds::web
