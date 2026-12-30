#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <netinet/in.h>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include "web/Http.hpp"
#include "web/Json.hpp"
#include "web/PlanCore.hpp"
#include "web/Records.hpp"
#include "web/StationRouter.hpp"

namespace boomBirds::web {
namespace {

namespace fs = std::filesystem;

class TempDir {
public:
    TempDir() {
        static std::atomic<int> counter{0};
        const fs::path base = fs::temp_directory_path();
        for (int attempt = 0; attempt < 200; ++attempt) {
            const fs::path candidate =
                base / ("bb_station_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter.fetch_add(1)));
            std::error_code error;
            if (fs::create_directory(candidate, error) && !error) {
                path_ = candidate;
                break;
            }
        }
        if (path_.empty()) {
            throw std::runtime_error("cannot create temp directory");
        }
    }
    ~TempDir() {
        std::error_code error;
        fs::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;

    const fs::path& path() const { return path_; }

    fs::path write(const std::string& relative, const std::string& content) const {
        const fs::path target = path_ / relative;
        fs::create_directories(target.parent_path());
        std::ofstream output(target, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw std::runtime_error("cannot write " + target.string());
        }
        output << content;
        output.close();
        if (!output) {
            throw std::runtime_error("cannot finish writing " + target.string());
        }
        return target;
    }
    fs::path mkdir(const std::string& relative) const {
        const fs::path target = path_ / relative;
        fs::create_directories(target);
        return target;
    }
    void symlink(const std::string& relative, const fs::path& target) const {
        const fs::path link = path_ / relative;
        fs::create_directories(link.parent_path());
        fs::create_symlink(target, link);
    }

private:
    fs::path path_;
};

std::string lower(std::string value) {
    for (char& c : value) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return value;
}

bool contains(const std::string& text, const std::string& needle) {
    return text.find(needle) != std::string::npos;
}

Json withoutKey(const Json& object, const std::string& key) {
    Json result = Json::makeObject();
    for (const Json::Member& member : object.members()) {
        if (member.first != key) {
            result.set(member.first, member.second);
        }
    }
    return result;
}

::testing::AssertionResult planRejects(const Json& plan, const std::string& needle) {
    try {
        (void)normalizePlan(plan);
    } catch (const PlanValidationError& error) {
        if (contains(error.what(), needle)) {
            return ::testing::AssertionSuccess();
        }
        return ::testing::AssertionFailure() << "error '" << error.what() << "' does not contain '" << needle << "'";
    } catch (const std::exception& error) {
        return ::testing::AssertionFailure() << "wrong exception type: " << error.what();
    }
    return ::testing::AssertionFailure() << "expected PlanValidationError containing '" << needle << "'";
}

Json withKey(const Json& object, const std::string& key, Json value) {
    Json copy = object;
    copy.set(key, std::move(value));
    return copy;
}

void setTop(Json& plan, const std::string& key, Json value) {
    plan.set(key, std::move(value));
}

Json basePlan() {
    return parseJson(R"JSON({"name":"测试","points":[{"x":1.0,"y":2.0,"h":0.8,"speed":1.2,"hold":0.5}],"fault":0,"gap":2.2})JSON");
}

void setWaypoint(Json& plan, std::size_t index, const std::string& key, Json value) {
    Json* points = plan.find("points");
    ASSERT_NE(points, nullptr);
    points->arrayItems().at(index).set(key, std::move(value));
}

void removeWaypointKey(Json& plan, std::size_t index, const std::string& key) {
    Json* points = plan.find("points");
    ASSERT_NE(points, nullptr);
    points->arrayItems().at(index) = withoutKey(points->arrayItems().at(index), key);
}

// ---------------------------------------------------------------------------
// JSON
// ---------------------------------------------------------------------------

TEST(StationJsonTest, ParsesAndSerializesRoundTrip) {
    const Json parsed = parseJson(
        R"JSON({"name":"测试","int":7,"float":2.0,"frac":2.5,"neg":-0.25,"exp":1e3,"list":[true,false,null,"a\"b","中"],"nested":{"z":1,"a":2}})JSON");
    ASSERT_TRUE(parsed.isObject());
    EXPECT_EQ(parsed.at("name").stringValue(), "测试");
    EXPECT_TRUE(parsed.at("int").isInteger());
    EXPECT_EQ(parsed.at("int").integerValue(), 7);
    EXPECT_TRUE(parsed.at("float").isFloat());
    EXPECT_DOUBLE_EQ(parsed.at("float").numberValue(), 2.0);
    EXPECT_DOUBLE_EQ(parsed.at("frac").numberValue(), 2.5);
    EXPECT_DOUBLE_EQ(parsed.at("neg").numberValue(), -0.25);
    EXPECT_DOUBLE_EQ(parsed.at("exp").numberValue(), 1000.0);
    ASSERT_EQ(parsed.at("list").size(), 5U);
    EXPECT_TRUE(parsed.at("list").arrayItems()[0].boolValue());
    EXPECT_TRUE(parsed.at("list").arrayItems()[2].isNull());
    EXPECT_EQ(parsed.at("list").arrayItems()[3].stringValue(), "a\"b");
    EXPECT_EQ(parsed.at("list").arrayItems()[4].stringValue(), "中");
    const std::string dumped = dumpJson(parsed);
    EXPECT_EQ(dumped,
              R"JSON({"name":"测试","int":7,"float":2.0,"frac":2.5,"neg":-0.25,"exp":1000.0,"list":[true,false,null,"a\"b","中"],"nested":{"z":1,"a":2}})JSON");
    EXPECT_TRUE(parseJson(dumped) == parsed);

    const Json unicode = parseJson(R"JSON({"u":"\u4e2d\u6587","emoji":"\ud83d\ude00","slash":"a\/b"})JSON");
    EXPECT_EQ(unicode.at("u").stringValue(), "中文");
    EXPECT_EQ(unicode.at("emoji").stringValue(), "\xF0\x9F\x98\x80");
    EXPECT_EQ(unicode.at("slash").stringValue(), "a/b");

    // 重复键按 Python dict 语义：值取后者，键位置保留首次出现处。
    const Json duplicate = parseJson(R"JSON({"a":1,"b":2,"a":3})JSON");
    EXPECT_EQ(duplicate.size(), 2U);
    EXPECT_EQ(duplicate.members()[0].first, "a");
    EXPECT_EQ(duplicate.at("a").integerValue(), 3);
    EXPECT_EQ(dumpJson(duplicate), R"JSON({"a":3,"b":2})JSON");

    // 整数字面量溢出 int64 时退化为浮点（有限值），不崩溃。
    const Json big = parseJson("18446744073709551616");
    EXPECT_TRUE(big.isNumber());
    EXPECT_TRUE(std::isfinite(big.numberValue()));
}

TEST(StationJsonTest, RejectsMalformedAndDangerousInput) {
    const std::vector<std::string> invalid = {
        "",           "   ",        "nul",        "truex",       "01",         "-",          "1.",
        "1e",         "1e999",      "NaN",        "Infinity",    "-Infinity",  "[1,]",       "{\"a\":1,}",
        "{\"a\":1",  "[1 2]",      "{a:1}",      "{'a':1}",     "// c\n1",   "1 2",        "\"unterminated",
        "\"line\nbreak\"", "\"\x01\"", "\"\\x\"", "\"\\u12\"", "\"\\ud800\"",
        "\"\\udc00\"", "\"\\ud800\\u0041\"", "\"\xff\"", "\"\xc0\xaf\"", "\"\xed\xa0\x80\"",
    };
    for (const std::string& text : invalid) {
        EXPECT_THROW(parseJson(text), JsonError) << "input accepted: " << text;
    }
    // 合法边界：-0、0、空对象/数组、字符串尾部反斜杠转义、UTF-8 中文。
    EXPECT_NO_THROW(parseJson("-0"));
    EXPECT_NO_THROW(parseJson("{}"));
    EXPECT_NO_THROW(parseJson("[]"));
    EXPECT_NO_THROW(parseJson(R"JSON({"a":"中文"})JSON"));
}

TEST(StationJsonTest, EnforcesLimits) {
    JsonLimits limits;
    limits.maxDepth = 4;
    limits.maxNodes = 6;
    limits.maxStringBytes = 4;
    limits.maxBytes = 100;
    EXPECT_NO_THROW(parseJson("[[[[0]]]]", limits));  // 5 层值：depth 0..4
    EXPECT_THROW(parseJson("[[[[[0]]]]]", limits), JsonError);
    EXPECT_NO_THROW(parseJson("[1,2,3,4,5]", limits));
    EXPECT_THROW(parseJson("[1,2,3,4,5,6]", limits), JsonError);
    EXPECT_NO_THROW(parseJson("\"abcd\"", limits));
    EXPECT_THROW(parseJson("\"abcde\"", limits), JsonError);
    EXPECT_THROW(parseJson("\"\\\\u4e2d\"", limits), JsonError);  // 转义后 3 字节 UTF-8 > 4? 4 字节以内；改测超限
    EXPECT_THROW(parseJson(std::string(200, ' '), limits), JsonError);
}

TEST(StationJsonTest, FormatsFloatsLikePythonRepr) {
    EXPECT_EQ(formatJsonFloat(2.0), "2.0");
    EXPECT_EQ(formatJsonFloat(-0.0), "-0.0");
    EXPECT_EQ(formatJsonFloat(0.0), "0.0");
    EXPECT_EQ(formatJsonFloat(2.2), "2.2");
    EXPECT_EQ(formatJsonFloat(100000.0), "100000.0");
    EXPECT_EQ(formatJsonFloat(1e15), "1000000000000000.0");
    EXPECT_EQ(formatJsonFloat(1e16), "1e+16");
    EXPECT_EQ(formatJsonFloat(1e-4), "0.0001");
    EXPECT_EQ(formatJsonFloat(1e-5), "1e-05");
    EXPECT_EQ(formatJsonFloat(-25.0), "-25.0");
    EXPECT_EQ(formatJsonFloat(1.8418814352245665), "1.8418814352245665");
    EXPECT_EQ(formatJsonFloat(-1.6418814352245665), "-1.6418814352245665");
    EXPECT_THROW(formatJsonFloat(std::nan("")), JsonError);
    EXPECT_THROW(formatJsonFloat(INFINITY), JsonError);
    EXPECT_THROW(dumpJson(Json(std::nan(""))), JsonError);
    Json bad = Json::makeObject();
    bad.set("x", Json(INFINITY));
    EXPECT_THROW(dumpJson(bad), JsonError);
}

// ---------------------------------------------------------------------------
// 任务计划结构/几何校验（旧 _normalize）与路线包
// ---------------------------------------------------------------------------

TEST(StationPlanTest, NormalizesValidMission) {
    Json plan = parseJson(R"JSON({"name":" 测试航线 ","points":[{"x":1,"y":2,"h":0.8,"speed":1.25,"hold":0.5,"yaw":180},{"x":3,"y":4,"h":0.6,"speed":2,"hold":0}],"fault":0,"gap":2.3})JSON");
    const Json result = normalizePlan(plan);
    EXPECT_EQ(result.at("name").stringValue(), "测试航线");
    ASSERT_EQ(result.at("points").size(), 2U);
    EXPECT_TRUE(result.at("points").arrayItems()[0].at("x").isFloat());
    EXPECT_DOUBLE_EQ(result.at("points").arrayItems()[0].at("x").numberValue(), 1.0);
    EXPECT_DOUBLE_EQ(result.at("points").arrayItems()[0].at("y").numberValue(), 2.0);
    EXPECT_DOUBLE_EQ(result.at("points").arrayItems()[0].at("yaw").numberValue(), -180.0);
    EXPECT_FALSE(result.at("points").arrayItems()[1].contains("yaw"));
    EXPECT_TRUE(result.at("fault").isInteger());
    EXPECT_EQ(result.at("fault").integerValue(), 0);
    EXPECT_DOUBLE_EQ(result.at("gap").numberValue(), 2.3);
    EXPECT_FALSE(result.contains("team"));
    EXPECT_FALSE(result.contains("radar_board"));
    EXPECT_FALSE(result.contains("obstacle"));

    // 显式 team/radar_board：radar_board=false 仍按旧规则归一为 true；false 值被视为“缺少”而报错由校验分支决定。
    Json radar = parseJson(R"JSON({"name":"雷达","points":[{"x":1,"y":2,"h":0.8,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"team":"red","radar_board":false})JSON");
    const Json radarResult = normalizePlan(radar);
    EXPECT_TRUE(radarResult.at("radar_board").boolValue());
    EXPECT_EQ(radarResult.at("team").stringValue(), "red");

    // tmf_size / obstacle 布尔字段保留。
    Json options = parseJson(R"JSON({"name":"选项","points":[{"x":4,"y":4,"h":0.6,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"tmf_size":16,"obstacle":true})JSON");
    const Json optionsResult = normalizePlan(options);
    EXPECT_EQ(optionsResult.at("tmf_size").integerValue(), 16);
    EXPECT_TRUE(optionsResult.at("obstacle").boolValue());
}

TEST(StationPlanTest, YawNormalizationAndNumericBounds) {
    struct YawCase { double input; double expected; };
    for (const YawCase& item : std::vector<YawCase>{{360.0, 0.0}, {-360.0, 0.0}, {180.0, -180.0}, {-180.0, -180.0},
                                                    {190.0, -170.0}, {-190.0, 170.0}, {127.0, 127.0}, {-127.0, -127.0}}) {
        Json plan = basePlan();
        setWaypoint(plan, 0, "yaw", Json(item.input));
        const Json result = normalizePlan(plan);
        EXPECT_DOUBLE_EQ(result.at("points").arrayItems()[0].at("yaw").numberValue(), item.expected)
            << "yaw " << item.input;
    }
    // yaw: null 视为未指定（不输出 yaw）。
    {
        Json plan = basePlan();
        setWaypoint(plan, 0, "yaw", Json(nullptr));
        EXPECT_FALSE(normalizePlan(plan).at("points").arrayItems()[0].contains("yaw"));
    }
    // 边界接受值。
    {
        Json plan = basePlan();
        setWaypoint(plan, 0, "x", Json(-13.9));
        setWaypoint(plan, 0, "y", Json(-7.4));
        setWaypoint(plan, 0, "h", Json(0.2));
        setWaypoint(plan, 0, "speed", Json(0.5));
        setWaypoint(plan, 0, "hold", Json(0.0));
        setWaypoint(plan, 0, "yaw", Json(360.0));
        setTop(plan, "gap", Json(0.25));
        EXPECT_NO_THROW(normalizePlan(plan));
    }
    {
        Json plan = basePlan();
        setWaypoint(plan, 0, "x", Json(13.9));
        setWaypoint(plan, 0, "y", Json(7.4));
        setWaypoint(plan, 0, "h", Json(0.85));
        setWaypoint(plan, 0, "speed", Json(3.375));
        setWaypoint(plan, 0, "hold", Json(5.0));
        setWaypoint(plan, 0, "yaw", Json(-360.0));
        setTop(plan, "gap", Json(6.0));
        EXPECT_NO_THROW(normalizePlan(plan));
    }
    // 第二点允许最低相对高度 MIN_HEIGHT = MIN_AGL - HOME[2] = -1.6418814352245665。
    {
        Json plan = basePlan();
        Json points = Json::makeArray();
        points.push(parseJson(R"JSON({"x":1.0,"y":2.0,"h":0.8,"speed":1.2,"hold":0.0})JSON"));
        points.push(parseJson(R"JSON({"x":3.0,"y":2.0,"h":-1.6418814352245665,"speed":1.2,"hold":0.0})JSON"));
        plan.set("points", points);
        EXPECT_NO_THROW(normalizePlan(plan));
        plan.find("points")->arrayItems()[1].set("h", Json(-1.7));
        EXPECT_TRUE(planRejects(plan, "航点 2 的 h 须在"));
    }
    // 越界/类型错误。
    struct Reject { const char* key; Json value; const char* needle; };
    const std::vector<Reject> rejects = {
        {"x", Json(13.91), "航点 1 的 x 须在 -13.9 到 13.9 之间"},
        {"x", Json(-13.91), "航点 1 的 x 须在"},
        {"y", Json(7.41), "航点 1 的 y 须在 -7.4 到 7.4 之间"},
        {"h", Json(0.19), "航点 1 的 h 须在 0.2 到 0.85 之间"},
        {"h", Json(0.86), "航点 1 的 h 须在 0.2 到 0.85 之间"},
        {"speed", Json(0.49), "航点 1 的 speed 须在 0.5 到 3.375 之间"},
        {"speed", Json(3.376), "航点 1 的 speed 须在 0.5 到 3.375 之间"},
        {"hold", Json(-0.01), "航点 1 的 hold 须在 0 到 5.0 之间"},
        {"hold", Json(5.01), "航点 1 的 hold 须在 0 到 5.0 之间"},
        {"yaw", Json(360.1), "航点 1 的 yaw 须在 -360.0 到 360.0 之间"},
        {"x", Json("1"), "航点 1 的 x 须在"},
        {"x", Json(true), "航点 1 的 x 须在"},
        {"x", Json(nullptr), "航点 1 的 x 须在"},
        {"speed", Json("1.2"), "航点 1 的 speed 须在"},
    };
    for (const Reject& item : rejects) {
        Json plan = basePlan();
        setWaypoint(plan, 0, item.key, item.value);
        EXPECT_TRUE(planRejects(plan, item.needle)) << item.key;
    }
    {
        Json plan = basePlan();
        setTop(plan, "gap", Json(0.24));
        EXPECT_TRUE(planRejects(plan, "断流时长须在 0.25 到 6 之间"));
        plan.set("gap", Json(6.01));
        EXPECT_TRUE(planRejects(plan, "断流时长须在 0.25 到 6 之间"));
        plan.set("gap", Json("2.2"));
        EXPECT_TRUE(planRejects(plan, "断流时长须在 0.25 到 6 之间"));
        plan.set("gap", Json(true));
        EXPECT_TRUE(planRejects(plan, "断流时长须在 0.25 到 6 之间"));
    }
}

TEST(StationPlanTest, ValidatesNamePointsFaultAndOptions) {
    EXPECT_TRUE(planRejects(Json::makeArray(), "任务必须为对象"));
    {
        Json plan = basePlan();
        setTop(plan, "team", Json("green"));
        EXPECT_TRUE(planRejects(plan, "己方阵营仅支持 blue 或 red"));
        plan.set("team", Json(1));
        EXPECT_TRUE(planRejects(plan, "己方阵营仅支持 blue 或 red"));
    }
    {
        Json plan = basePlan();
        setTop(plan, "name", Json(""));
        EXPECT_TRUE(planRejects(plan, "任务名需要 1 至 32 个可见字符"));
        plan.set("name", Json("   "));
        EXPECT_TRUE(planRejects(plan, "任务名需要 1 至 32 个可见字符"));
        plan.set("name", Json(std::string(33, 'a')));
        EXPECT_TRUE(planRejects(plan, "任务名需要 1 至 32 个可见字符"));
        plan.set("name", Json("bad\nname"));
        EXPECT_TRUE(planRejects(plan, "任务名需要 1 至 32 个可见字符"));
        plan.set("name", Json(std::string(32, 'a')));
        EXPECT_NO_THROW(normalizePlan(plan));
        plan.set("name", Json("  trimmed  "));
        EXPECT_EQ(normalizePlan(plan).at("name").stringValue(), "trimmed");
        plan.set("name", Json(123));
        EXPECT_TRUE(planRejects(plan, "任务名需要 1 至 32 个可见字符"));
    }
    {
        Json plan = basePlan();
        plan.set("points", Json::makeArray());
        EXPECT_TRUE(planRejects(plan, "请在地图上标出 1 至 12 个航点"));
        Json many = Json::makeArray();
        for (int index = 0; index < 13; ++index) {
            many.push(parseJson(R"JSON({"x":-12.0,"y":-6.0,"h":0.6,"speed":1.0,"hold":0})JSON"));
            many.arrayItems().back().set("x", Json(-12.0 + 2.0 * index));
            many.arrayItems().back().set("y", Json(-6.0 + 0.5 * (index % 2)));
        }
        plan.set("points", many);
        EXPECT_TRUE(planRejects(plan, "请在地图上标出 1 至 12 个航点"));
        plan.set("points", Json("x"));
        EXPECT_TRUE(planRejects(plan, "请在地图上标出 1 至 12 个航点"));
    }
    {
        // 航点键集合：缺键/多键/非对象/间距过近。
        Json plan = basePlan();
        removeWaypointKey(plan, 0, "hold");
        EXPECT_TRUE(planRejects(plan, "航点 1 参数不完整"));
        plan = basePlan();
        setWaypoint(plan, 0, "extra", Json(1));
        EXPECT_TRUE(planRejects(plan, "航点 1 参数不完整"));
        plan = basePlan();
        plan.find("points")->arrayItems()[0] = Json(5);
        EXPECT_TRUE(planRejects(plan, "航点 1 参数不完整"));
        plan = basePlan();
        setWaypoint(plan, 0, "x", Json(0.898));
        setWaypoint(plan, 0, "y", Json(1.025));
        EXPECT_TRUE(planRejects(plan, "第 1 段太短，水平间距至少 0.25 m"));
        plan = basePlan();
        setWaypoint(plan, 0, "x", Json(1.0));
        setWaypoint(plan, 0, "y", Json(1.025));
        EXPECT_TRUE(planRejects(plan, "第 1 段太短，水平间距至少 0.25 m"));
    }
    {
        Json plan = basePlan();
        setTop(plan, "fault", Json(-1));
        EXPECT_TRUE(planRejects(plan, "故障段必须在当前航线内"));
        plan.set("fault", Json(2));
        EXPECT_TRUE(planRejects(plan, "故障段必须在当前航线内"));
        plan.set("fault", Json(1.0));
        EXPECT_TRUE(planRejects(plan, "故障段必须在当前航线内"));
        plan.set("fault", Json(true));
        EXPECT_TRUE(planRejects(plan, "故障段必须在当前航线内"));
        plan.set("fault", Json("0"));
        EXPECT_TRUE(planRejects(plan, "故障段必须在当前航线内"));
    }
    {
        // 故障段需运动中注入：距离 >= 2.5 m 且速度 >= 0.85 m/s。
        Json plan = basePlan();
        plan.set("fault", Json(1));
        setWaypoint(plan, 0, "x", Json(2.5));
        setWaypoint(plan, 0, "y", Json(1.025));
        setWaypoint(plan, 0, "speed", Json(0.85));
        const double dx = 2.5 - 0.898025661574556;
        EXPECT_GT(std::hypot(dx, 0.0), 1.6);
        EXPECT_TRUE(planRejects(plan, "故障段 1 需要运动中注入"));
        plan.set("fault", Json(0));
        EXPECT_NO_THROW(normalizePlan(plan));
        plan.set("fault", Json(1));
        setWaypoint(plan, 0, "x", Json(3.5));
        setWaypoint(plan, 0, "speed", Json(0.85));
        EXPECT_NO_THROW(normalizePlan(plan));
        setWaypoint(plan, 0, "speed", Json(0.84));
        EXPECT_TRUE(planRejects(plan, "故障段 1 需要运动中注入"));
    }
    {
        Json plan = basePlan();
        setTop(plan, "tmf_size", Json(16));
        EXPECT_NO_THROW(normalizePlan(plan));
        plan.set("tmf_size", Json(32));
        EXPECT_NO_THROW(normalizePlan(plan));
        for (const Json& bad : std::vector<Json>{Json(24), Json(16.0), Json("16"), Json(true), Json(nullptr)}) {
            plan.set("tmf_size", bad);
            EXPECT_TRUE(planRejects(plan, "TMF8829 分区边长仅支持 16 或 32"));
        }
    }
    {
        Json plan = basePlan();
        setTop(plan, "radar_board", Json(0));
        EXPECT_TRUE(planRejects(plan, "己方雷达双板辅助定位必须为布尔值"));
        plan.set("radar_board", Json("true"));
        EXPECT_TRUE(planRejects(plan, "己方雷达双板辅助定位必须为布尔值"));
        plan = basePlan();
        setTop(plan, "attack", Json(1));
        EXPECT_TRUE(planRejects(plan, "装甲板攻击模式必须为布尔值"));
        plan = basePlan();
        setTop(plan, "attack", Json(true));
        EXPECT_TRUE(planRejects(plan, "装甲板攻击需先选择对方观测目标"));
        plan = basePlan();
        setTop(plan, "radar_board_path", Json("config.json"));
        EXPECT_TRUE(planRejects(plan, "需要任务名称、航点和故障设置"));
        plan = basePlan();
        plan = withoutKey(plan, "gap");
        EXPECT_TRUE(planRejects(plan, "需要任务名称、航点和故障设置"));
    }
}

TEST(StationPlanTest, NormalizesSurveyTemplates) {
    struct Expect {
        const char* team;
        const char* kind;
        const char* name;
        double firstX;
        double firstY;
        double lastX;
        double lastY;
        double lastH;
        double lastSpeed;
        double lastYaw;
        const char* side;
    };
    const std::vector<Expect> cases = {
        {"blue", "outpost", "红方前哨站 · 非接触观测", -0.70, 2.65, -2.46, -3.10, -0.26, 1.6, -127.0, "red"},
        {"blue", "base", "红方基地 · 非接触观测", -0.70, 2.65, -10.56, -0.15, -0.45, 2.3, 170.0, "red"},
        {"red", "outpost", "蓝方前哨站 · 非接触观测", 0.70, -2.65, 2.46, 3.10, -0.26, 1.6, 53.0, "blue"},
        {"red", "base", "蓝方基地 · 非接触观测", 0.70, -2.65, 10.56, 0.15, -0.45, 2.3, -10.0, "blue"},
    };
    for (const Expect& item : cases) {
        const Json plan = parseJson(std::string(R"JSON({"team":")JSON") + item.team + R"JSON(","observe":")JSON" +
                                    item.kind + R"JSON("})JSON");
        const Json result = normalizePlan(plan);
        EXPECT_EQ(result.at("name").stringValue(), item.name);
        EXPECT_EQ(result.at("observe").stringValue(), item.kind);
        EXPECT_EQ(result.at("observe_side").stringValue(), item.side);
        EXPECT_EQ(result.at("fault").integerValue(), 0);
        EXPECT_DOUBLE_EQ(result.at("gap").numberValue(), 2.2);
        EXPECT_FALSE(result.contains("editable"));
        const auto& points = result.at("points").arrayItems();
        ASSERT_EQ(points.size(), 2U);
        EXPECT_DOUBLE_EQ(points[0].at("x").numberValue(), item.firstX);
        EXPECT_DOUBLE_EQ(points[0].at("y").numberValue(), item.firstY);
        EXPECT_DOUBLE_EQ(points[0].at("h").numberValue(), 0.32);
        EXPECT_DOUBLE_EQ(points[0].at("speed").numberValue(), 1.6);
        EXPECT_DOUBLE_EQ(points[0].at("hold").numberValue(), 0.0);
        EXPECT_FALSE(points[0].contains("yaw"));
        EXPECT_DOUBLE_EQ(points[1].at("x").numberValue(), item.lastX);
        EXPECT_DOUBLE_EQ(points[1].at("y").numberValue(), item.lastY);
        EXPECT_DOUBLE_EQ(points[1].at("h").numberValue(), item.lastH);
        EXPECT_DOUBLE_EQ(points[1].at("speed").numberValue(), item.lastSpeed);
        EXPECT_DOUBLE_EQ(points[1].at("hold").numberValue(), 5.1);
        EXPECT_DOUBLE_EQ(points[1].at("yaw").numberValue(), item.lastYaw);
    }
    EXPECT_TRUE(planRejects(parseJson(R"JSON({"team":"blue","observe":"unknown"})JSON"), "未知的观测场景"));
    EXPECT_TRUE(planRejects(parseJson(R"JSON({"team":"blue","observe":5})JSON"), "未知的观测场景"));
    EXPECT_TRUE(planRejects(parseJson(R"JSON({"team":"blue","observe":"outpost","attack":true,"editable":true})JSON"),
                            "装甲板攻击使用固定观测航线，不能编辑航点或障碍"));
    EXPECT_TRUE(planRejects(parseJson(R"JSON({"team":"blue","observe":"outpost","observe_side":"blue"})JSON"),
                            "观测目标与当前阵营不匹配"));
    {
        Json modified = normalizePlan(parseJson(R"JSON({"team":"blue","observe":"outpost"})JSON"));
        modified.set("name", Json("改"));
        EXPECT_TRUE(planRejects(modified, "请先选择编辑航线及障碍，再修改观测任务"));
    }
    {
        const Json attack = normalizePlan(parseJson(R"JSON({"team":"blue","observe":"outpost","attack":true})JSON"));
        EXPECT_TRUE(attack.at("attack").boolValue());
        EXPECT_EQ(attack.at("observe_side").stringValue(), "red");
    }
    {
        const Json withRadar = normalizePlan(parseJson(R"JSON({"team":"red","observe":"base","radar_board":false})JSON"));
        EXPECT_TRUE(withRadar.at("radar_board").boolValue());
        EXPECT_EQ(withRadar.at("team").stringValue(), "red");
    }
}

TEST(StationPlanTest, ValidatesEditableSurveyLikeOldStationTasks) {
    for (const std::string& team : {std::string("blue"), std::string("red")}) {
        const double sign = team == "blue" ? 1.0 : -1.0;
        Json task = normalizePlan(parseJson(std::string(R"JSON({"team":")JSON") + team +
                                             R"JSON(","observe":"outpost"})JSON"));
        task.set("editable", Json(true));
        task.set("tmf_size", Json(16));
        task.set("moving", Json(1));
        task.set("manual", Json(true));
        Json box = crossingPreset(1, team).arrayItems()[0];
        box.set("amp", Json(0.1));
        box.set("z", Json(2.12));
        task.set("crossing", Json::array({box}));
        Json first = task.at("points").arrayItems()[0];
        first.set("x", Json(first.at("x").numberValue() - 0.12 * sign));
        const Json last = task.at("points").arrayItems()[1];
        const Json intermediate = Json::object({{"x", Json(-3.5 * sign)}, {"y", Json(2.0 * sign)}, {"h", Json(0.2)},
                                               {"hold", Json(0.0)}, {"speed", Json(1.2)}});
        task.set("points", Json::array({first, intermediate, last}));

        const Json normalized = normalizePlan(task);
        EXPECT_TRUE(normalized == task) << "team " << team;
        EXPECT_TRUE(normalized.at("editable").boolValue());
        EXPECT_EQ(normalized.at("crossing").arrayItems()[0].at("z").numberValue(), 2.12);
        EXPECT_EQ(normalized.at("crossing").arrayItems()[0].at("amp").numberValue(), 0.1);
        EXPECT_EQ(normalized.at("moving").integerValue(), 1);

        EXPECT_TRUE(planRejects(withKey(task, "observe_side", Json(team)), "观测目标与当前阵营不匹配"));
        EXPECT_TRUE(planRejects(withKey(task, "team", Json("other")), "己方阵营仅支持 blue 或 red"));
        EXPECT_TRUE(planRejects(withKey(task, "editable", Json(1)), "自定观测任务沿用观测返航故障设置"));
        EXPECT_TRUE(planRejects(withKey(task, "fault", Json(2)), "自定观测任务沿用观测返航故障设置"));
        EXPECT_TRUE(planRejects(withKey(task, "gap", Json(2.3)), "自定观测任务沿用观测返航故障设置"));
        for (const char* key : {"x", "y", "h", "speed", "yaw", "hold"}) {
            Json changed = task;
            Json& lastPoint = changed.find("points")->arrayItems()[2];
            lastPoint.set(key, Json(lastPoint.at(key).numberValue() - 0.1));
            EXPECT_TRUE(planRejects(changed, "保留至少一个途经点，观测末点的位置、朝向、速度和停留时间固定")) << key;
        }
        {
            Json changed = task;
            changed.find("points")->arrayItems()[1].set("hold", Json(5.01));
            EXPECT_TRUE(planRejects(changed, "途经点停留不能超过 5 秒"));
        }
        {
            Json changed = task;
            changed.set("points", Json::array({last}));
            EXPECT_TRUE(planRejects(changed, "航点 1 的 h 须在"));
        }
        // editable 模板但未改动：等价固定模板 + editable。
        {
            Json templateTask = normalizePlan(parseJson(std::string(R"JSON({"team":")JSON") + team +
                                                         R"JSON(","observe":"outpost"})JSON"));
            templateTask.set("editable", Json(true));
            const Json checked = normalizePlan(templateTask);
            EXPECT_TRUE(checked.at("editable").boolValue());
            EXPECT_EQ(checked.at("observe_side").stringValue(), team == "blue" ? "red" : "blue");
        }
    }
}

TEST(StationPlanTest, NormalizesMovingAndCrossingSweeps) {
    for (int variant = 1; variant <= 3; ++variant) {
        const Json redCrossing = crossingPreset(variant, "red");
        Json plan = parseJson(R"JSON({"team":"red","name":"红方航线","points":[{"x":1.4,"y":-4.0,"h":0.58,"hold":0,"speed":2.2},{"x":-1.6,"y":-4.0,"h":0.58,"hold":0,"speed":2.2}],"fault":1,"gap":2.2})JSON");
        plan.set("moving", Json(variant));
        plan.set("crossing", redCrossing);
        const Json normalized = normalizePlan(plan);
        EXPECT_EQ(normalized.at("moving").integerValue(), variant);
        EXPECT_EQ(normalized.at("crossing"), redCrossing);
        EXPECT_EQ(normalized.at("team").stringValue(), "red");
        EXPECT_FALSE(normalized.at("crossing").arrayItems()[0].contains("z"));

        // 蓝方预设与红方镜像关系。
        // 旧 crossingPreset：三箱共用同一 amp/period，仅中心不同。
        ASSERT_EQ(redCrossing.size(), 3U);
        for (std::size_t index = 1; index < 3U; ++index) {
            EXPECT_DOUBLE_EQ(redCrossing.arrayItems()[index].at("amp").numberValue(),
                             redCrossing.arrayItems()[0].at("amp").numberValue());
            EXPECT_DOUBLE_EQ(redCrossing.arrayItems()[index].at("period").numberValue(),
                             redCrossing.arrayItems()[0].at("period").numberValue());
        }
        const Json blueCrossing = crossingPreset(variant, "blue");
        ASSERT_EQ(blueCrossing.size(), 3U);
        for (std::size_t index = 0; index < 3; ++index) {
            const Json& blueBox = blueCrossing.arrayItems()[index];
            const Json& redBox = redCrossing.arrayItems()[index];
            EXPECT_DOUBLE_EQ(redBox.at("x").numberValue(), -blueBox.at("x").numberValue());
            EXPECT_DOUBLE_EQ(redBox.at("y").numberValue(), -blueBox.at("y").numberValue());
            EXPECT_DOUBLE_EQ(redBox.at("axis").numberValue(), blueBox.at("axis").numberValue() - 180.0);
            EXPECT_DOUBLE_EQ(redBox.at("period").numberValue(), blueBox.at("period").numberValue());
        }
        Json bluePlan = parseJson(R"JSON({"team":"blue","name":"蓝方航线","points":[{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}],"fault":2,"gap":2.2})JSON");
        bluePlan.set("moving", Json(variant));
        bluePlan.set("crossing", blueCrossing);
        EXPECT_NO_THROW(normalizePlan(bluePlan));
    }
    EXPECT_THROW(crossingPreset(0), PlanValidationError);
    EXPECT_THROW(crossingPreset(4), PlanValidationError);
    // 旧版单箱仅蓝方。
    {
        Json plan = parseJson(R"JSON({"team":"red","name":"单箱","points":[{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}],"fault":2,"gap":2.2,"moving":1})JSON");
        EXPECT_TRUE(planRejects(plan, "旧版单箱只支持蓝方"));
    }
    // moving 约束与类型。
    {
        Json plan = basePlan();
        plan.set("moving", Json(4));
        EXPECT_TRUE(planRejects(plan, "移动场景仅支持 1–3"));
        plan.set("moving", Json(true));
        EXPECT_TRUE(planRejects(plan, "移动场景仅支持 1–3"));
        plan.set("moving", Json(1));
        plan.set("obstacle", Json(true));
        EXPECT_TRUE(planRejects(plan, "移动场景仅支持 1–3"));
        plan = basePlan();
        plan.set("moving", Json(1));
        plan.set("fault", Json(0));
        EXPECT_TRUE(planRejects(plan, "移动场景需东线双点"));
        plan = basePlan();
        plan.set("moving", Json(2));
        plan.set("fault", Json(2));
        plan.set("points", parseJson(R"JSON([{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}])JSON"));
        EXPECT_NO_THROW(normalizePlan(plan));
        plan.find("points")->arrayItems()[0].set("h", Json(0.59));
        EXPECT_TRUE(planRejects(plan, "移动场景需东线双点"));
        plan = parseJson(R"JSON({"team":"blue","name":"移动","points":[{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}],"fault":1,"gap":2.2,"moving":1})JSON");
        EXPECT_TRUE(planRejects(plan, "移动场景需东线双点"));  // 无 crossing 时仅第 2 段断流
    }
    // 手动布障：字段完整、z 默认/显式、数量 1..3、初相位、越界与扫掠碰撞。
    {
        Json plan = parseJson(R"JSON({"team":"blue","name":"手动","points":[{"x":1.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0},{"x":3.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0}],"fault":0,"gap":2.2})JSON");
        plan.set("moving", Json(2));
        plan.set("manual", Json(true));
        plan.set("crossing", Json::array({parseJson(R"JSON({"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74})JSON")}));
        const Json normalized = normalizePlan(plan);
        EXPECT_TRUE(normalized.at("manual").boolValue());
        EXPECT_DOUBLE_EQ(normalized.at("crossing").arrayItems()[0].at("z").numberValue(), 2.422);
        // 显式 z 保留。
        Json withZ = plan;
        withZ.find("crossing")->arrayItems()[0].set("z", Json(2.12));
        const Json normalizedZ = normalizePlan(withZ);
        EXPECT_DOUBLE_EQ(normalizedZ.at("crossing").arrayItems()[0].at("z").numberValue(), 2.12);
        // 缺 manual 且非东线双点：moving 校验先于 crossing（旧实现顺序）。
        Json noManual = plan;
        noManual = withoutKey(noManual, "manual");
        EXPECT_TRUE(planRejects(noManual, "移动场景需东线双点"));
        // 非 manual 东线预设：必须 3 箱；不允许 z 键。
        const Json eastBox = parseJson(R"JSON({"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74})JSON");
        Json east = parseJson(R"JSON({"team":"blue","name":"东线","points":[{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}],"fault":2,"gap":2.2,"moving":2})JSON");
        east.set("crossing", Json::array({eastBox}));
        EXPECT_TRUE(planRejects(east, "东线预设需 3 个箱体，手动航线可放 1–3 个"));
        Json three = Json::makeArray();
        for (int boxIndex = 0; boxIndex < 3; ++boxIndex) {
            Json item = eastBox;
            item.set("x", Json(-4.0 - 1.0 * boxIndex));
            three.push(item);
        }
        Json preset = east;
        Json firstWithZ = eastBox;
        firstWithZ.set("z", Json(2.12));
        three.arrayItems()[0] = firstWithZ;
        preset.set("crossing", three);
        EXPECT_TRUE(planRejects(preset, "箱 1 参数不完整"));
        // manual 但缺 moving/crossing。
        Json manualOnly = basePlan();
        manualOnly.set("manual", Json(true));
        EXPECT_TRUE(planRejects(manualOnly, "手动布障需要箱体坐标和场景编号"));
        manualOnly.set("manual", Json(1));
        EXPECT_TRUE(planRejects(manualOnly, "手动布障需要箱体坐标和场景编号"));
        // 相位非 0/180。
        Json badPhase = withZ;
        badPhase.find("crossing")->arrayItems()[0].set("phase", Json(90.0));
        EXPECT_TRUE(planRejects(badPhase, "箱 1 的初相位须为 0° 或 180°"));
        // 缺键/多键。
        Json missing = withZ;
        Json cleanBox = withoutKey(missing.at("crossing").arrayItems()[0], "sx");
        missing.set("crossing", Json::array({cleanBox}));
        EXPECT_TRUE(planRejects(missing, "箱 1 参数不完整"));
        Json extra = withZ;
        extra.find("crossing")->arrayItems()[0].set("extra", Json(1));
        EXPECT_TRUE(planRejects(extra, "箱 1 参数不完整"));
        // 越界：amp。
        Json outOfBounds = withZ;
        outOfBounds.find("crossing")->arrayItems()[0].set("amp", Json(1.6));
        EXPECT_TRUE(planRejects(outOfBounds, "箱 1 的 amp 须在 0.0 到 1.5 之间"));
        // 箱体全行程越界：中心 x + amp + half > 13.9。
        Json far = withZ;
        far.find("crossing")->arrayItems()[0].set("x", Json(13.8));
        far.find("crossing")->arrayItems()[0].set("amp", Json(0.5));
        EXPECT_TRUE(planRejects(far, "箱体全行程须在场内"));
        // 行程过于接近起降点/航点：起降点 (0.898, 1.025)。
        Json nearHome = withZ;
        nearHome.find("crossing")->arrayItems()[0].set("x", Json(1.0));
        nearHome.find("crossing")->arrayItems()[0].set("y", Json(1.2));
        EXPECT_TRUE(planRejects(nearHome, "箱 1 的行程过于接近起降点或航点"));
        Json nearWaypoint = withZ;
        nearWaypoint.find("crossing")->arrayItems()[0].set("x", Json(3.0));
        nearWaypoint.find("crossing")->arrayItems()[0].set("y", Json(2.0));
        nearWaypoint.find("crossing")->arrayItems()[0].set("amp", Json(0.1));
        EXPECT_TRUE(planRejects(nearWaypoint, "箱 1 的行程过于接近起降点或航点"));
        // 两箱行程可能相撞：同中心、不同周期。
        Json collide = withZ;
        Json second = withZ.at("crossing").arrayItems()[0];
        second.set("period", Json(5.0));
        second.set("x", Json(-4.0 + 0.05));
        collide.set("crossing", Json::array({withZ.at("crossing").arrayItems()[0], second}));
        EXPECT_TRUE(planRejects(collide, "箱 1 和箱 2 的行程可能相撞"));
        // 3 箱上限。
        Json four = withZ;
        Json crossingFour = Json::makeArray();
        for (int index = 0; index < 4; ++index) {
            Json b = parseJson(R"JSON({"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74})JSON");
            b.set("x", Json(-4.0 - 2.0 * index));
            crossingFour.push(b);
        }
        four.set("crossing", crossingFour);
        EXPECT_TRUE(planRejects(four, "手动航线可放 1–3 个"));
    }
    // 箱体缺少 moving/crossing 时 manual 合法性；phase/period 类型。
    {
        Json plan = parseJson(R"JSON({"team":"blue","name":"手动","points":[{"x":1.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0},{"x":3.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"manual":true})JSON");
        EXPECT_TRUE(planRejects(plan, "手动布障需要箱体坐标和场景编号"));
        plan.set("moving", Json(1));
        plan.set("crossing", Json::array({parseJson(R"JSON({"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74})JSON")}));
        EXPECT_NO_THROW(normalizePlan(plan));
    }
}

TEST(StationPlanTest, ValidatesObstacleOverlap) {
    Json plan = parseJson(R"JSON({"name":"障碍","points":[{"x":4.0,"y":4.0,"h":0.6,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"obstacle":true})JSON");
    const Json normalized = normalizePlan(plan);
    EXPECT_TRUE(normalized.at("obstacle").boolValue());
    {
        Json bad = basePlan();
        bad.set("obstacle", Json(1));
        EXPECT_TRUE(planRejects(bad, "首段模拟障碍必须是开关"));
        bad.set("obstacle", Json("true"));
        EXPECT_TRUE(planRejects(bad, "首段模拟障碍必须是开关"));
    }
    {
        Json bad = parseJson(R"JSON({"name":"障碍","points":[{"x":4.0,"y":4.0,"h":0.6,"speed":1.2,"hold":0}],"fault":1,"gap":2.2,"obstacle":true})JSON");
        EXPECT_TRUE(planRejects(bad, "首段固定障碍与首段断流互斥"));
    }
    {
        // 首段中点障碍与起点/航点重叠：中点距离 home 与首点都很近。
        Json bad = parseJson(R"JSON({"name":"障碍","points":[{"x":1.2,"y":1.2,"h":0.5,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"obstacle":true})JSON");
        EXPECT_TRUE(planRejects(bad, "首段中点障碍与起降点或航点重叠"));
    }
}

TEST(StationPlanTest, RoutePackageReadRouteAndWaypointOptions) {
    const Json plan = normalizePlan(parseJson(R"JSON({"name":"UC","points":[{"x":-3.0,"y":4.0,"h":0.58,"speed":1.2,"hold":0,"yaw":20.0}],"fault":1,"gap":2.2,"radar_board":true,"team":"red"})JSON"));
    const Json package = routePackage("27uc", plan);
    EXPECT_EQ(package.at("schema").stringValue(), "boom-birds.route.v1");
    EXPECT_EQ(package.at("terrain").stringValue(), "27uc");
    EXPECT_EQ(package.at("guidance").stringValue(), "waypoints");
    const Json& mission = package.at("mission");
    EXPECT_EQ(mission.at("name").stringValue(), "UC");
    EXPECT_EQ(mission.at("team").stringValue(), "red");
    EXPECT_TRUE(mission.at("radar_board").boolValue());
    EXPECT_EQ(mission.at("tmf_size").integerValue(), 32);
    EXPECT_FALSE(mission.contains("fault"));
    EXPECT_FALSE(mission.contains("gap"));
    EXPECT_FALSE(mission.contains("moving"));
    EXPECT_DOUBLE_EQ(mission.at("points").arrayItems()[0].at("yaw").numberValue(), 20.0);

    const RouteReadResult read = readRoute(package);
    EXPECT_EQ(read.terrain, "27uc");
    EXPECT_EQ(read.guidance, "waypoints");
    EXPECT_EQ(read.mission.at("guidance").stringValue(), "waypoints");
    EXPECT_TRUE(read.mission.at("radar_board").boolValue());
    EXPECT_EQ(read.mission.at("name").stringValue(), "UC");

    // 导引模式与字段裁剪：移动/三箱/手动。
    {
        Json manual = parseJson(R"JSON({"name":"手动","points":[{"x":1.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0},{"x":3.0,"y":2.0,"h":0.6,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"moving":2,"manual":true,"crossing":[{"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74}],"tmf_size":16})JSON");
        const Json normalized = normalizePlan(manual);
        const Json manualPackage = routePackage("27uc", normalized);
        EXPECT_EQ(manualPackage.at("guidance").stringValue(), "manual");
        const Json& m = manualPackage.at("mission");
        EXPECT_FALSE(m.contains("moving"));
        EXPECT_FALSE(m.contains("manual"));
        EXPECT_FALSE(m.contains("crossing"));
        EXPECT_EQ(m.at("tmf_size").integerValue(), 16);
        const Json readManual = readRoute(manualPackage).mission;
        EXPECT_EQ(readManual.at("guidance").stringValue(), "manual");

        Json moving = normalized;
        moving = withoutKey(moving, "manual");
        moving.set("crossing", Json::array({parseJson(R"JSON({"x":-4.0,"y":5.0,"axis":0.0,"amp":0.5,"period":4.0,"phase":0.0,"sx":0.3,"sy":0.3,"sz":0.74})JSON")}));
        EXPECT_EQ(routePackage("27uc", moving).at("guidance").stringValue(), "crossing");
        moving = withoutKey(moving, "crossing");
        moving.set("points", parseJson(R"JSON([{"x":-1.4,"y":4.0,"h":0.58,"hold":0,"speed":2.2},{"x":1.6,"y":4.0,"h":0.58,"hold":0,"speed":2.2}])JSON"));
        moving.set("fault", Json(2));
        EXPECT_EQ(routePackage("27uc", moving).at("guidance").stringValue(), "moving");
    }
    // 非法包。
    {
        Json bad = package;
        bad.set("schema", Json("bad"));
        EXPECT_TRUE([&] {
            try {
                (void)readRoute(bad);
            } catch (const PlanValidationError& error) {
                return std::string(error.what()) == "unknown route schema";
            }
            return false;
        }());
        bad = package;
        bad.set("extra", Json(1));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad = withoutKey(bad, "mission");
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.find("mission")->set("bad_field", Json(1));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.find("mission")->set("tmf_size", Json(16.0));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.find("mission")->set("radar_board", Json("true"));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.set("guidance", Json("bad"));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.find("mission")->set("team", Json("green"));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        bad = package;
        bad.set("terrain", Json("flat"));
        EXPECT_THROW(readRoute(bad), PlanBlockedError);
        bad = package;
        bad.set("terrain", Json("other"));
        EXPECT_THROW(readRoute(bad), PlanValidationError);
        EXPECT_THROW(routePackage("other", plan), PlanValidationError);
        const Json flat = routePackage("flat", plan);
        EXPECT_EQ(flat.at("terrain").stringValue(), "flat");
        EXPECT_EQ(flat.at("schema").stringValue(), "boom-birds.route.v1");
    }
    // waypointOptions。
    {
        EXPECT_EQ(waypointOptions(parseJson(R"JSON({"name":"x","team":"blue"})JSON")).at("moving").boolValue(), false);
        const Json options = waypointOptions(parseJson(R"JSON({"name":"x","team":"blue","guidance":"crossing"})JSON"));
        EXPECT_TRUE(options.at("moving").boolValue());
        EXPECT_TRUE(options.at("crossing").boolValue());
        EXPECT_FALSE(options.at("manual").boolValue());
        EXPECT_EQ(options.at("fault").integerValue(), 0);
        EXPECT_DOUBLE_EQ(options.at("gap").numberValue(), 0.0);
        const Json experiment = parseJson(R"JSON({"fault":2,"gap":1.5})JSON");
        const Json simulated = waypointOptions(parseJson(R"JSON({"name":"x","team":"red","guidance":"manual","attack":true})JSON"), &experiment);
        EXPECT_TRUE(simulated.at("manual").boolValue());
        EXPECT_EQ(simulated.at("fault").integerValue(), 2);
        EXPECT_DOUBLE_EQ(simulated.at("gap").numberValue(), 1.5);
        EXPECT_THROW(waypointOptions(parseJson(R"JSON({"name":"x","team":"blue","attack":true})JSON")), PlanValidationError);
        EXPECT_THROW(waypointOptions(parseJson(R"JSON({"name":"x","team":"blue","observe":"outpost","observe_side":"blue"})JSON")), PlanValidationError);
        EXPECT_THROW(waypointOptions(parseJson(R"JSON({"name":"x","team":"blue","guidance":"bad"})JSON")), PlanValidationError);
    }
}

TEST(StationPlanTest, OfflineRouteAndValidateOutcomeAreExplicitlyBlockedForTerrain) {
    const Json plan = parseJson(R"JSON({"name":"UC","points":[{"x":-3.0,"y":4.0,"h":0.58,"speed":1.2,"hold":0,"yaw":20.0}],"fault":1,"gap":2.2,"radar_board":true,"team":"red"})JSON");
    const Json package = offlineRouteForStation(parseJson(std::string(R"JSON({"terrain":"27uc","mission":)JSON") + dumpJson(plan) + "}"));
    EXPECT_EQ(package.at("schema").stringValue(), "boom-birds.route.v1");
    EXPECT_EQ(package.at("terrain").stringValue(), "27uc");
    EXPECT_EQ(package.at("guidance").stringValue(), "waypoints");
    const Json& mission = package.at("mission");
    EXPECT_EQ(mission.at("name").stringValue(), "UC");
    EXPECT_TRUE(mission.at("radar_board").boolValue());
    EXPECT_EQ(mission.at("team").stringValue(), "red");
    EXPECT_EQ(mission.at("tmf_size").integerValue(), 32);
    EXPECT_FALSE(mission.contains("fault"));
    EXPECT_FALSE(mission.contains("moving"));
    EXPECT_FALSE(mission.contains("obstacle"));
    EXPECT_TRUE(mission.at("points").arrayItems()[0].contains("yaw"));
    const auto& requirements = package.at("requirements").arrayItems();
    ASSERT_GE(requirements.size(), 5U);
    EXPECT_EQ(requirements[0].stringValue(), "须复核实测起飞点、机体标定和航线净空。");
    EXPECT_EQ(requirements[1].stringValue(), "27UC 坐标系，航点高度相对 P01。");
    EXPECT_EQ(requirements[2].stringValue(), "已排除仿真故障注入和模拟障碍物。");
    EXPECT_EQ(requirements[3].stringValue(), "己方雷达双板必需，须提供实测安装位姿。");
    EXPECT_NE(requirements.back().stringValue().find("未执行"), std::string::npos);
    EXPECT_NE(requirements.back().stringValue().find("27UC 地形模型"), std::string::npos);

    // 固定观测模板：不包含“已排除”；missions 包含 observe/observe_side；tmf_size 默认 32。
    {
        const Json survey = offlineRouteForStation(parseJson(R"JSON({"terrain":"27uc","mission":{"team":"blue","observe":"outpost"}})JSON"));
        const Json& m = survey.at("mission");
        EXPECT_EQ(m.at("observe").stringValue(), "outpost");
        EXPECT_EQ(m.at("observe_side").stringValue(), "red");
        EXPECT_EQ(m.at("tmf_size").integerValue(), 32);
        EXPECT_TRUE(m.at("radar_board").boolValue());
        for (const Json& line : survey.at("requirements").arrayItems()) {
            EXPECT_EQ(line.stringValue().find("已排除"), std::string::npos);
        }
    }
    // 攻击任务不允许导出。
    {
        Json attack = parseJson(R"JSON({"terrain":"27uc","mission":{"team":"blue","observe":"outpost","attack":true}})JSON");
        try {
            (void)offlineRouteForStation(attack);
            FAIL() << "expected PlanValidationError";
        } catch (const PlanValidationError& error) {
            EXPECT_EQ(std::string(error.what()), "撞击任务仅限仿真，不能导出为机载航线");
        }
    }
    // 未知场地/字段/请求结构。
    {
        EXPECT_THROW(offlineRouteForStation(parseJson(R"JSON({"terrain":"mars","mission":{"name":"x"}})JSON")), PlanValidationError);
        EXPECT_THROW(offlineRouteForStation(parseJson(R"JSON({"terrain":"27uc","mission":{},"id":"WP"})JSON")), PlanValidationError);
        EXPECT_THROW(offlineRouteForStation(parseJson(R"JSON({"terrain":"27uc"})JSON")), PlanValidationError);
        EXPECT_THROW(offlineRouteForStation(parseJson(R"JSON([])JSON")), PlanValidationError);
        try {
            (void)offlineRouteForStation(parseJson(R"JSON({"terrain":"flat","mission":{"name":"x"}})JSON"));
            FAIL() << "expected PlanBlockedError";
        } catch (const PlanBlockedError& error) {
            EXPECT_NE(std::string(error.what()).find("BLOCKED"), std::string::npos);
        }
    }
    // validatePlanForStation 显式字段。
    {
        const PlanValidationOutcome outcome = validatePlanForStation(plan);
        EXPECT_FALSE(outcome.clearanceChecked);
        EXPECT_TRUE(outcome.mission.at("radar_board").boolValue());
        ASSERT_FALSE(outcome.warnings.empty());
        EXPECT_NE(outcome.warnings.front().find("未执行"), std::string::npos);
        ASSERT_EQ(outcome.blocked.size(), 3U);
        EXPECT_EQ(outcome.blocked[0], kBlockedTerrainClearance);
        EXPECT_EQ(outcome.blocked[1], kBlockedDetourInsertion);
        EXPECT_EQ(outcome.blocked[2], kBlockedTerrainWarnings);
    }
    EXPECT_TRUE(planRejects(parseJson(R"JSON({"name":"x","points":[{"x":1.0,"y":2.0,"h":0.8,"speed":1.2,"hold":0}],"fault":0,"gap":2.2,"attack":true})JSON"), "装甲板攻击需先选择对方观测目标"));
}


// ---------------------------------------------------------------------------
// 记录读取/汇总（旧 records.py + jobs.py 只读部分）
// ---------------------------------------------------------------------------

TEST(StationRecordsTest, ScalarAndCsvRowsFollowOldSemantics) {
    TempDir temp;
    const fs::path track = temp.write(
        "track.csv",
        "t,stage,distance,tag_ids,visible_ids,movers,ego_path,run_path\n"
        "1.0,boot,-inf,,-inf,,[],/tmp/x\n"
        "1.1,entry,0.6,100,100 110,\"[1,2]\",,/tmp/x\n"
        "1.2,out,1.0,,,,,\n"
        "1.3,out,1.25\n"
        "1.4,out,1.5,,,,,\n"
        "1.5,out,1.6");
    const RowsResult first = readRows(track, 0);
    EXPECT_EQ(first.offset, 0U);
    ASSERT_EQ(first.rows.size(), 4U);
    const Json& row0 = first.rows[0];
    EXPECT_TRUE(row0.at("t").isInteger());
    EXPECT_EQ(row0.at("t").integerValue(), 1);
    EXPECT_EQ(row0.at("stage").stringValue(), "boot");
    EXPECT_TRUE(row0.at("distance").isNull());
    EXPECT_EQ(row0.at("tag_ids").stringValue(), "");
    EXPECT_EQ(row0.at("visible_ids").stringValue(), "-inf");
    EXPECT_TRUE(row0.at("movers").isArray());
    EXPECT_EQ(row0.at("movers").size(), 0U);
    EXPECT_TRUE(row0.at("ego_path").isArray());
    EXPECT_FALSE(row0.contains("run_path"));
    const Json& row1 = first.rows[1];
    EXPECT_DOUBLE_EQ(row1.at("t").numberValue(), 1.1);
    EXPECT_DOUBLE_EQ(row1.at("distance").numberValue(), 0.6);
    EXPECT_EQ(row1.at("tag_ids").stringValue(), "100");
    EXPECT_EQ(row1.at("visible_ids").stringValue(), "100 110");
    ASSERT_EQ(row1.at("movers").size(), 2U);
    EXPECT_EQ(row1.at("movers").arrayItems()[0].integerValue(), 1);
    const Json& row2 = first.rows[2];
    EXPECT_TRUE(row2.at("distance").isInteger());
    EXPECT_EQ(row2.at("distance").integerValue(), 1);
    EXPECT_EQ(row2.at("stage").stringValue(), "out");
    EXPECT_EQ(first.rows[3].at("stage").stringValue(), "out");
    EXPECT_DOUBLE_EQ(first.rows[3].at("t").numberValue(), 1.4);

    const RowsResult offsetRows = readRows(track, 2);
    EXPECT_EQ(offsetRows.offset, 2U);
    ASSERT_EQ(offsetRows.rows.size(), 2U);
    EXPECT_DOUBLE_EQ(offsetRows.rows[0].at("t").numberValue(), 1.2);
    EXPECT_DOUBLE_EQ(offsetRows.rows[1].at("t").numberValue(), 1.4);
    const RowsResult edge = readRows(track, 5);
    EXPECT_EQ(edge.offset, 5U);
    EXPECT_TRUE(edge.rows.empty());
    const RowsResult reset = readRows(track, 6);
    EXPECT_EQ(reset.offset, 0U);
    EXPECT_EQ(reset.rows.size(), 4U);
    // 补齐未换行的尾记录后追加新行：只返回 offset 之后的完整行。
    {
        std::ofstream append(track, std::ios::binary | std::ios::app);
        append << "\n1.6,out,1.7,,,,,\n";
    }
    const RowsResult updated = readRows(track, 5);
    EXPECT_EQ(updated.offset, 5U);
    ASSERT_EQ(updated.rows.size(), 1U);
    EXPECT_DOUBLE_EQ(updated.rows[0].at("t").numberValue(), 1.6);
    EXPECT_DOUBLE_EQ(updated.rows[0].at("distance").numberValue(), 1.7);

    // 空/缺失文件与非法 JSON 列。
    EXPECT_TRUE(readRows(temp.path() / "missing.csv").rows.empty());
    const fs::path bad = temp.write("bad.csv", "t,movers\n1.0,{bad\n");
    try {
        (void)readRows(bad, 0);
        FAIL() << "expected StationError";
    } catch (const StationError& error) {
        EXPECT_EQ(error.status(), 400);
    }

    // scalar 直接量。
    EXPECT_EQ(scalarValue("t", " 2.50 ").numberValue(), 2.5);
    EXPECT_TRUE(scalarValue("t", "3.0").isInteger());
    EXPECT_EQ(scalarValue("t", "3.0").integerValue(), 3);
    EXPECT_TRUE(scalarValue("t", "nan").isNull());
    EXPECT_TRUE(scalarValue("t", "inf").isNull());
    EXPECT_TRUE(scalarValue("t", "-inf").isNull());
    EXPECT_TRUE(scalarValue("t", "").isNull());
    EXPECT_TRUE(scalarValue("t", "1e3").isInteger());
    EXPECT_EQ(scalarValue("t", "1e3").integerValue(), 1000);
    EXPECT_EQ(scalarValue("t", "abc").stringValue(), "abc");
    EXPECT_EQ(scalarValue("stage", "").stringValue(), "");
    EXPECT_EQ(scalarValue("movers", "").size(), 0U);
    EXPECT_TRUE(scalarValue("movers", "[1,2]").isArray());
    EXPECT_EQ(scalarValue("tag_ids", "001").stringValue(), "001");
}

TEST(StationRecordsTest, ScoreEventsOverlayAndPlateBoxes) {
    TempDir temp;
    const fs::path summary = temp.write(
        "summary.csv",
        "id,success,success_30,grade_error,observation_mode\n"
        "F1,1,0,,live\n"
        "F2,0,0,boom,\n");
    const Json f1 = scoreRow(summary, "F1");
    EXPECT_EQ(f1.at("id").stringValue(), "F1");
    EXPECT_EQ(f1.at("success").integerValue(), 1);
    EXPECT_EQ(f1.at("observation_mode").stringValue(), "live");
    EXPECT_TRUE(f1.at("grade_error").isNull());
    const Json f2 = scoreRow(summary, "F2");
    EXPECT_EQ(f2.at("grade_error").stringValue(), "boom");
    EXPECT_TRUE(scoreRow(summary, "F3").members().empty());
    EXPECT_TRUE(scoreRow(temp.path() / "missing.csv", "F1").members().empty());

    // events.json 优先：合法数组条目保留，无法格式化/非数组条目跳过。
    const fs::path folder = temp.mkdir("run");
    temp.write("run/events.json",
               R"JSON([[1.1,"complete",""],[2.0,"foo","bar"],[3.0,"two"],[true,"x"],"str",[1]])JSON");
    const std::vector<Json> events = eventsFor(folder, "9.9 ignored ");
    ASSERT_EQ(events.size(), 3U);
    EXPECT_DOUBLE_EQ(events[0].arrayItems()[0].numberValue(), 1.1);
    EXPECT_EQ(events[0].arrayItems()[1].stringValue(), "complete");
    EXPECT_EQ(events[1].arrayItems()[2].stringValue(), "bar");
    EXPECT_EQ(events[2].arrayItems()[1].stringValue(), "two");

    // events.json 非法/非数组 -> 回退 flight.log 行解析。
    temp.write("run/events.json", "{broken");
    const std::string log =
        "1.1 entry \n"
        "1.2 out 5\n"
        "1.3 bad_detail \n"
        "1.4 Bad \n"
        "1.5 entry\n"
        "2.0 complete \n"
        "[junk]\n"
        "0.5 vio_off x_y\n";
    const std::vector<Json> fallback = eventsFor(folder, log);
    ASSERT_EQ(fallback.size(), 5U);
    EXPECT_DOUBLE_EQ(fallback[0].arrayItems()[0].numberValue(), 1.1);
    EXPECT_EQ(fallback[0].arrayItems()[1].stringValue(), "entry");
    EXPECT_EQ(fallback[0].arrayItems()[2].stringValue(), "");
    EXPECT_EQ(fallback[1].arrayItems()[2].stringValue(), "5");
    EXPECT_EQ(fallback[2].arrayItems()[1].stringValue(), "bad_detail");
    EXPECT_EQ(fallback[3].arrayItems()[1].stringValue(), "complete");
    EXPECT_EQ(fallback[4].arrayItems()[2].stringValue(), "x_y");
    EXPECT_TRUE(eventsFor(temp.path() / "none", "junk").empty());

    // plates.jsonl：半行/未知 kind/非法 frame 跳过。
    const fs::path plates = temp.write(
        "run/plates.jsonl",
        R"JSON({"frame":30,"stamp":15.25,"detections":[{"kind":"outpost","box":[70,110,24,32],"side":"red"},{"kind":"base","box":[0,0,10,10],"side":"other"}]}
{"frame":35
{"frame":0,"detections":[]}
{"frame":31,"detections":[{"kind":"other"}]}
{"frame":32,"detections":[]}
{"frame":true,"detections":[]}
)JSON");
    const PlateOverlay overlay = readPlateOverlay(plates);
    ASSERT_EQ(overlay.labels.size(), 2U);
    ASSERT_TRUE(overlay.labels.count(30) == 1U);
    EXPECT_EQ(overlay.labels.at(30), (std::vector<std::string>{"outpost", "base"}));
    EXPECT_TRUE(overlay.labels.count(32) == 1U);
    EXPECT_TRUE(overlay.labels.at(32).empty());
    ASSERT_EQ(overlay.records.size(), 2U);
    const Json& record = overlay.records.at(30);

    const Json trackTime = Json(15.25);
    const std::optional<Json> boxes = plateBoxes(record, &trackTime);
    ASSERT_TRUE(boxes.has_value());
    ASSERT_EQ(boxes->size(), 2U);
    const Json& firstBox = boxes->arrayItems()[0];
    ASSERT_EQ(firstBox.size(), 5U);
    EXPECT_EQ(firstBox.arrayItems()[0].integerValue(), 70);
    EXPECT_EQ(firstBox.arrayItems()[1].integerValue(), 110);
    EXPECT_EQ(firstBox.arrayItems()[2].integerValue(), 24);
    EXPECT_EQ(firstBox.arrayItems()[3].integerValue(), 32);
    EXPECT_EQ(firstBox.arrayItems()[4].stringValue(), "red");
    EXPECT_TRUE(boxes->arrayItems()[1].arrayItems()[4].isNull());

    const Json wrongTime = Json(15.26);
    EXPECT_FALSE(plateBoxes(record, &wrongTime).has_value());
    EXPECT_FALSE(plateBoxes(record, nullptr).has_value());
    const Json noStamp = parseJson(R"JSON({"detections":[]})JSON");
    EXPECT_FALSE(plateBoxes(noStamp, &trackTime).has_value());
    const Json badBoxes[] = {
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[1,1,-2,10]}]})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[640,400,6,4]}]})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[10,10,631,10]}]})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[1,1,10,"x"]}]})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[1,1,10]}]})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":"bad"})JSON"),
        parseJson(R"JSON({"stamp":15.25,"detections":[{"box":[1,1,10,10],"side":"green"}]})JSON"),
    };
    for (const Json& item : badBoxes) {
        const std::optional<Json> result = plateBoxes(item, &trackTime);
        if (item.at("detections").isArray() && item.at("detections").arrayItems()[0].contains("side")) {
            EXPECT_TRUE(result.has_value());
            EXPECT_TRUE(result->arrayItems()[0].arrayItems()[4].isNull());
        } else {
            EXPECT_FALSE(result.has_value());
        }
    }

    // track_sample：count 必须是非负整数（1.0、true、负数、缺失均非法），t 可选。
    const fs::path meta = temp.write("run/tracks_0030.json", R"JSON({"count":37,"t":15.25})JSON");
    const TrackSample sample = trackSample(meta);
    EXPECT_EQ(sample.count, 37);
    EXPECT_DOUBLE_EQ(sample.time.numberValue(), 15.25);
    EXPECT_EQ(trackSample(temp.write("run/tracks_0031.json", R"JSON({"count":0})JSON")).count, 0);
    EXPECT_TRUE(trackSample(temp.path() / "run/tracks_0031.json").time.isNull());
    const std::vector<std::string> badMetadata = {
        R"JSON({"count":-1})JSON", R"JSON({"count":1.0})JSON", R"JSON({"count":true})JSON",
        R"JSON({"count":"1"})JSON", R"JSON({})JSON", "{bad", "",
    };
    int index = 0;
    for (const std::string& text : badMetadata) {
        const fs::path file = temp.write("run/bad_" + std::to_string(index++) + ".json", text);
        EXPECT_THROW(trackSample(file), StationError) << text;
    }
}

// ---------------------------------------------------------------------------
// 台站记录夹具与只读 API
// ---------------------------------------------------------------------------

struct StationFixture {
    TempDir temp;
    fs::path batchDir;
    fs::path publicDir;
    std::string token{"0123456789abcdef0123456789abcdef0123456789abcdef"};
    int port{18123};
    std::string wpId{"live-20261221-192100-WP-a1b2c3d4"};
    std::string failedWpId{"live-20261221-192101-WP-b2c3d4e5"};
    std::string liveFixedId{"live-20261221-192102-F1-c3d4e5f6"};
    std::string flatId{"0123456789abcdef01234567"};

    StationFixture() {
        batchDir = temp.path() / "batch";
        publicDir = temp.path() / "public";
        temp.mkdir("batch");
        temp.mkdir("public");
        build();
    }

    std::string host() const { return "127.0.0.1:" + std::to_string(port); }

    std::unique_ptr<StationRouter> makeRouter(const fs::path& speedHtml = {}) {
        StationConfig config;
        config.batch = batchDir;
        config.webRoot = publicDir;
        config.assetsRoot = fs::path();
        config.speedHtml = speedHtml;
        config.token = token;
        config.port = port;
        auto router = std::make_unique<StationRouter>(config);
        router->setPort(port);
        return router;
    }

    void build() {
        temp.write("secret.json", "private");
        temp.write("public/index.html", "index");
        temp.write("public/style.css", "body{}");
        temp.write("public/data.json", "{}");
        temp.write("public/sub/page.html", "sub");
        temp.symlink("public/public.json", temp.path() / "secret.json");
        temp.write("batch/station-assets/arena.bin", "mesh");

        temp.write("batch/high/F1/track.csv",
                   "t,stage,distance,tag_ids,visible_ids,movers,ego_path,run_path\n"
                   "1.0,boot,-inf,,-inf,,[],/tmp/x\n"
                   "1.1,entry,0.6,100,100 110,\"[1,2]\",,/tmp/x\n"
                   "1.2,out,0.7,100,,,,\n"
                   "1.3,out,0.8,100,,,,\n"
                   "1.4,out_incomplete");
        temp.write("batch/high/F1/events.json", R"JSON([[1.1,"complete",""]])JSON");
        temp.write("batch/high_scores/summary.csv", "id,success,success_30,grade_error\nF1,1,0,\n");
        temp.write("batch/high/plan.csv", "id,speed,gap,trigger\nF1,3,2.2,1.9\n");
        temp.write("batch/release/plan.csv", "id,speed,gap,trigger\nE1,1,1.5,2.2\n");
        temp.write("batch/high/F1/flow_0005.png", "image");
        temp.symlink("batch/high/F1/flow_0010.png", temp.path() / "secret.json");
        temp.write("batch/high/F1/tracks_0100.jpg", "pixels");
        temp.write("batch/high/F1/tracks_0100.json", R"JSON({"count":37})JSON");
        temp.write("batch/high/F1/tracks_0200.jpg", "pixels");
        temp.write("batch/high/F1/tracks_0200.json", R"JSON({"count":-1})JSON");
        temp.write("batch/high/F1/tags_0100.jpg", "pixels");
        temp.write("batch/high/F1/vectors_0100.png", "pixels");
        temp.write("batch/high/F1/front_0001.jpg", "");

        // 活动/历史 WP 航次（含 plates 叠图所需记录）。
        const Json wpPlan = normalizePlan(parseJson(
            R"JSON({"name":"回放任务","points":[{"x":1.0,"y":2.0,"h":0.6,"speed":1.25,"hold":0},{"x":2.0,"y":3.0,"h":0.6,"speed":2.0,"hold":0}],"fault":0,"gap":2.2,"team":"blue"})JSON"));
        temp.write("batch/station-api/" + wpId + ".log", "");
        temp.write("batch/station-api/" + wpId + ".json", dumpJson(wpPlan));
        temp.write("batch/station-api/" + wpId + ".exit", "0");
        temp.write("batch/rerun-web-" + wpId + "/WP/track.csv", "t,stage,tx,ty\n1.0,out,1.0,2.0\n1.1,out,1.1,2.1\n");
        temp.write("batch/rerun-web-" + wpId + "/WP/events.json", R"JSON([[1.1,"complete",""]])JSON");
        temp.write("batch/rerun-web-" + wpId + "/WP/screen.mode", "1");
        temp.write("batch/rerun-web-" + wpId + "/WP/plates.jsonl",
                   R"JSON({"frame":30,"stamp":15.25,"detections":[{"kind":"outpost","box":[70,110,24,32],"side":"red"}]})JSON");
        temp.write("batch/rerun-web-" + wpId + "/WP/plates_0030.jpg", "pixels");
        temp.write("batch/rerun-web-" + wpId + "/WP/tracks_0030.jpg", "pixels");
        temp.write("batch/rerun-web-" + wpId + "/WP/tracks_0030.json", R"JSON({"count":5,"t":15.25})JSON");
        temp.write("batch/rerun-web-" + wpId + "/WP/tags_0030.jpg", "pixels");
        temp.write("batch/rerun-web-" + wpId + "/WP/vectors_0030.png", "pixels");
        temp.write("batch/rerun-web-" + wpId + "/WP/field.json", R"JSON({"motion":{}})JSON");
        temp.write("batch/rerun-web-" + wpId + "/WP/return.request", "");
        temp.write("batch/rerun-web-" + wpId + "/score/summary.csv", "id,success,success_30\nWP,1,1\n");

        // WP 计划损坏 -> 状态 failed 且 mission/speed/gap/trigger 为 null。
        temp.write("batch/station-api/" + failedWpId + ".log", "");
        temp.write("batch/station-api/" + failedWpId + ".json", "{");
        temp.write("batch/rerun-web-" + failedWpId + "/WP/track.csv", "t,stage\n1.0,out\n");

        // 固定复飞历史航次：source=F1，分数在 rerun-web-*/score/summary.csv。
        temp.write("batch/station-api/" + liveFixedId + ".log", "");
        temp.write("batch/rerun-web-" + liveFixedId + "/F1/track.csv", "t,stage\n1.0,complete\n");
        temp.write("batch/rerun-web-" + liveFixedId + "/score/summary.csv", "id,success,success_30\nF1,1,0\n");

        // 空地只读记录。
        temp.write("batch/flat-runs/" + flatId + "/plan.json", "{}");
        temp.write("batch/flat-runs/" + flatId + "/live.json",
                   R"JSON({"state":"running","observed_s":1.25,"frames":[{"t":0.5}]})JSON");
        temp.write("batch/flat-runs/" + flatId + "/frames.jsonl", R"JSON({"t":1})JSON" "\n" R"JSON({"t":2})JSON" "\n" R"JSON({"t":3)JSON");
        temp.write("batch/flat-runs/" + flatId + "/world.sdf", "sdf");
        temp.write("batch/flat-runs/" + flatId + "/front.jpg", "jpg");
    }
};


void temp_write_active(const StationFixture& fixture, const std::string& content) {
    std::ofstream output(fixture.batchDir / "station-api/active", std::ios::binary | std::ios::trunc);
    output << content;
}

const Json& findRun(const Json& runsResponse, const std::string& id) {
    for (const Json& item : runsResponse.at("runs").arrayItems()) {
        if (item.at("id").stringValue() == id) {
            return item;
        }
    }
    static const Json kEmpty = Json(nullptr);
    ADD_FAILURE() << "run not found: " << id;
    return kEmpty;
}

std::string rawRequest(const std::string& method, const std::string& target, const std::string& host,
                       const std::vector<std::pair<std::string, std::string>>& headers,
                       const std::string& body, bool addContentLength = true) {
    std::string raw = method + " " + target + " HTTP/1.1\r\n";
    if (!host.empty()) {
        raw += "Host: " + host + "\r\n";
    }
    bool hasLength = false;
    for (const auto& header : headers) {
        raw += header.first + ": " + header.second + "\r\n";
        if (lower(header.first) == "content-length") hasLength = true;
    }
    if (addContentLength && !hasLength && method == "POST") {
        raw += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    }
    raw += "\r\n";
    raw += body;
    return raw;
}

std::vector<std::pair<std::string, std::string>> authHeaders(const std::string& host, const std::string& token) {
    return {{"Origin", "http://" + host}, {"Content-Type", "application/json"}, {"X-BB-Token", token}};
}

HttpResponse callRouter(StationRouter& router, const std::string& method, const std::string& target,
                        const std::string& host,
                        const std::vector<std::pair<std::string, std::string>>& headers = {},
                        const std::string& body = {}) {
    return router.handle(parseHttpRequest(rawRequest(method, target, host, headers, body), HttpLimits{}));
}

TEST(StationRecordsStoreTest, RunsAndRunReadOnlyRecords) {
    StationFixture fixture;
    RecordStore store(fixture.batchDir);
    const Json runs = store.runs("token-123");
    EXPECT_EQ(runs.at("token").stringValue(), "token-123");
    EXPECT_TRUE(runs.at("active").isNull());
    ASSERT_EQ(runs.at("runs").size(), 15U);
    const Json& f1 = findRun(runs, "F1");
    EXPECT_EQ(f1.at("source").stringValue(), "F1");
    EXPECT_EQ(f1.at("state").stringValue(), "complete");
    EXPECT_EQ(f1.at("speed").integerValue(), 3);
    EXPECT_DOUBLE_EQ(f1.at("gap").numberValue(), 2.2);
    EXPECT_DOUBLE_EQ(f1.at("trigger").numberValue(), 1.9);
    EXPECT_EQ(f1.at("summary").at("success").integerValue(), 1);
    EXPECT_EQ(f1.at("summary").at("success_30").integerValue(), 0);
    EXPECT_TRUE(f1.at("mission").isNull());
    EXPECT_FALSE(f1.at("return_requested").boolValue());
    const Json& f2 = findRun(runs, "F2");
    EXPECT_EQ(f2.at("state").stringValue(), "failed");
    EXPECT_TRUE(f2.at("speed").isNull());
    EXPECT_TRUE(f2.at("gap").isNull());
    EXPECT_TRUE(f2.at("trigger").isNull());
    EXPECT_TRUE(f2.at("summary").members().empty());
    const Json& e1 = findRun(runs, "E1");
    EXPECT_EQ(e1.at("state").stringValue(), "failed");
    EXPECT_EQ(e1.at("speed").integerValue(), 1);
    EXPECT_DOUBLE_EQ(e1.at("gap").numberValue(), 1.5);
    EXPECT_DOUBLE_EQ(e1.at("trigger").numberValue(), 2.2);
    const Json& liveFixed = findRun(runs, fixture.liveFixedId);
    EXPECT_EQ(liveFixed.at("source").stringValue(), "F1");
    EXPECT_EQ(liveFixed.at("state").stringValue(), "complete");
    EXPECT_EQ(liveFixed.at("speed").integerValue(), 3);
    EXPECT_EQ(liveFixed.at("summary").at("success").integerValue(), 1);
    const Json& wp = findRun(runs, fixture.wpId);
    EXPECT_EQ(wp.at("source").stringValue(), "WP");
    EXPECT_EQ(wp.at("state").stringValue(), "complete");
    EXPECT_EQ(wp.at("mission").at("name").stringValue(), "回放任务");
    EXPECT_DOUBLE_EQ(wp.at("speed").numberValue(), 2.0);
    EXPECT_TRUE(wp.at("gap").isInteger());
    EXPECT_EQ(wp.at("gap").integerValue(), 0);
    EXPECT_TRUE(wp.at("trigger").isNull());
    EXPECT_TRUE(wp.at("return_requested").boolValue());
    EXPECT_EQ(wp.at("summary").at("success").integerValue(), 1);
    const Json& failed = findRun(runs, fixture.failedWpId);
    EXPECT_EQ(failed.at("state").stringValue(), "failed");
    EXPECT_TRUE(failed.at("mission").isNull());
    EXPECT_TRUE(failed.at("speed").isNull());
    EXPECT_TRUE(failed.at("gap").isNull());
    EXPECT_TRUE(failed.at("trigger").isNull());

    // GET /api/run/F1：增量、图像清单与计数。
    const Json flight = store.run("F1", 0);
    EXPECT_EQ(flight.at("offset").integerValue(), 0);
    EXPECT_EQ(flight.at("next").integerValue(), 4);
    ASSERT_EQ(flight.at("rows").size(), 4U);
    EXPECT_TRUE(flight.at("rows").arrayItems()[0].at("distance").isNull());
    EXPECT_EQ(flight.at("rows").arrayItems()[1].at("tag_ids").stringValue(), "100");
    EXPECT_EQ(flight.at("rows").arrayItems()[1].at("visible_ids").stringValue(), "100 110");
    const Json& images = flight.at("images");
    EXPECT_TRUE(images.at("front").arrayItems().empty());
    ASSERT_EQ(images.at("flow").size(), 1U);
    EXPECT_EQ(images.at("flow").arrayItems()[0].arrayItems()[0].integerValue(), 5);
    EXPECT_EQ(images.at("flow").arrayItems()[0].arrayItems()[1].stringValue(), "/api/image/F1/flow_0005.png");
    ASSERT_EQ(images.at("tracks").size(), 2U);
    EXPECT_EQ(images.at("tracks").arrayItems()[0].arrayItems()[0].integerValue(), 100);
    EXPECT_EQ(images.at("tracks").arrayItems()[0].arrayItems()[2].integerValue(), 37);
    EXPECT_EQ(images.at("tracks").arrayItems()[1].arrayItems()[0].integerValue(), 200);
    EXPECT_TRUE(images.at("tracks").arrayItems()[1].arrayItems()[2].isNull());
    ASSERT_EQ(images.at("tags").size(), 1U);
    EXPECT_EQ(images.at("tags").arrayItems()[0].arrayItems()[0].integerValue(), 100);
    ASSERT_EQ(images.at("vectors").size(), 1U);
    EXPECT_EQ(images.at("vectors").arrayItems()[0].arrayItems()[0].integerValue(), 100);
    EXPECT_FALSE(images.contains("plates"));
    EXPECT_FALSE(images.contains("tof"));
    EXPECT_EQ(flight.at("state").stringValue(), "complete");
    EXPECT_EQ(flight.at("message").stringValue(), "航次结束");
    ASSERT_EQ(flight.at("events").size(), 1U);
    EXPECT_EQ(flight.at("events").arrayItems()[0].arrayItems()[1].stringValue(), "complete");
    ASSERT_EQ(flight.at("log").size(), 1U);
    EXPECT_EQ(flight.at("log").arrayItems()[0].stringValue(), "1.100 complete");
    EXPECT_EQ(flight.at("summary").at("success_30").integerValue(), 0);

    const Json incremental = store.run("F1", 2);
    EXPECT_EQ(incremental.at("offset").integerValue(), 2);
    EXPECT_EQ(incremental.at("next").integerValue(), 4);
    ASSERT_EQ(incremental.at("rows").size(), 2U);
    EXPECT_EQ(incremental.at("rows").arrayItems()[0].at("stage").stringValue(), "out");
    {
        std::ofstream append(fixture.batchDir / "high/F1/track.csv", std::ios::binary | std::ios::app);
        append << "\n1.5,out,0.9,100,,,,\n";
    }
    const Json appended = store.run("F1", 4);
    EXPECT_EQ(appended.at("offset").integerValue(), 4);
    EXPECT_EQ(appended.at("next").integerValue(), 5);
    ASSERT_EQ(appended.at("rows").size(), 1U);
    EXPECT_DOUBLE_EQ(appended.at("rows").arrayItems()[0].at("t").numberValue(), 1.5);
    const Json resetOffset = store.run("F1", 999);
    EXPECT_EQ(resetOffset.at("offset").integerValue(), 0);
    EXPECT_EQ(resetOffset.at("next").integerValue(), 5);

    // WP 航次：标注重叠、帧计数与 field。
    const Json wpFlight = store.run(fixture.wpId, 0);
    EXPECT_EQ(wpFlight.at("source").stringValue(), "WP");
    EXPECT_TRUE(wpFlight.at("return_requested").boolValue());
    EXPECT_EQ(wpFlight.at("field").at("motion").isObject() ? 0 : 1, 0);
    ASSERT_EQ(wpFlight.at("images").at("plates").size(), 1U);
    const Json& plate = wpFlight.at("images").at("plates").arrayItems()[0];
    ASSERT_EQ(plate.size(), 4U);
    EXPECT_EQ(plate.arrayItems()[0].integerValue(), 30);
    EXPECT_EQ(plate.arrayItems()[1].stringValue(), "/api/image/" + fixture.wpId + "/plates_0030.jpg");
    ASSERT_EQ(plate.arrayItems()[2].size(), 1U);
    EXPECT_EQ(plate.arrayItems()[2].arrayItems()[0].stringValue(), "outpost");
    ASSERT_EQ(plate.arrayItems()[3].size(), 1U);
    EXPECT_EQ(plate.arrayItems()[3].arrayItems()[0].arrayItems()[4].stringValue(), "red");
    ASSERT_EQ(wpFlight.at("images").at("tracks").size(), 1U);
    EXPECT_EQ(wpFlight.at("images").at("tracks").arrayItems()[0].arrayItems()[2].integerValue(), 5);
    // tags 无 deck_overlay 附加字段（未迁移下视板面配准，旧实现在无结果时同样省略）。
    ASSERT_EQ(wpFlight.at("images").at("tags").size(), 1U);
    EXPECT_EQ(wpFlight.at("images").at("tags").arrayItems()[0].size(), 2U);
    EXPECT_EQ(wpFlight.at("state").stringValue(), "complete");

    // 失败/不存在/非法图像。
    const Json failedFlight = store.run(fixture.failedWpId, 0);
    EXPECT_EQ(failedFlight.at("state").stringValue(), "failed");
    EXPECT_TRUE(failedFlight.at("mission").isNull());
    EXPECT_THROW(store.run("F0", 0), StationError);
    EXPECT_THROW(store.run("not-a-run", 0), StationError);
    EXPECT_NO_THROW(store.imageFile("F1", "tracks_0100.jpg"));
    EXPECT_THROW(store.imageFile("F1", "flow_0010.png"), StationError);
    EXPECT_THROW(store.imageFile("F1", "track.csv"), StationError);
    EXPECT_THROW(store.imageFile("F0", "tracks_0100.jpg"), StationError);
    EXPECT_THROW(store.imageFile("F1", "../secret.json"), StationError);

    // 固定预设清单。
    const Json plans = store.fixedPlans();
    ASSERT_EQ(plans.at("plans").size(), 12U);
    EXPECT_EQ(plans.at("plans").arrayItems()[0].at("id").stringValue(), "F1");
    EXPECT_TRUE(plans.at("plans").arrayItems()[0].at("has_plan_csv").boolValue());
    EXPECT_TRUE(plans.at("plans").arrayItems()[1].at("has_plan_csv").boolValue());
    EXPECT_EQ(plans.at("plans").arrayItems()[6].at("id").stringValue(), "E1");
    EXPECT_EQ(plans.at("plans").arrayItems()[6].at("group").stringValue(), "release");
}

TEST(StationRecordsStoreTest, ActiveLockFlatRecordsAndPathRules) {
    StationFixture fixture;
    RecordStore store(fixture.batchDir);

    // 旧运行时持锁时只读检测：识别 active 中的 WP 航次 ID。
    const fs::path activePath = fixture.batchDir / "station-api/active";
    {
        std::ofstream create(activePath, std::ios::binary | std::ios::trunc);
        create << fixture.wpId << "\n";
    }
    const int lockFd = ::open(activePath.c_str(), O_RDWR | O_CLOEXEC);
    ASSERT_GE(lockFd, 0);
    ASSERT_EQ(::flock(lockFd, LOCK_EX | LOCK_NB), 0);
    ASSERT_EQ(store.active(), std::optional<std::string>(fixture.wpId));
    const Json lockedRuns = store.runs("t");
    EXPECT_EQ(lockedRuns.at("active").stringValue(), fixture.wpId);
    // active 且事件已 complete -> scoring。
    EXPECT_EQ(findRun(lockedRuns, fixture.wpId).at("state").stringValue(), "scoring");
    ::flock(lockFd, LOCK_UN);
    ::close(lockFd);
    EXPECT_FALSE(store.active().has_value());
    EXPECT_TRUE(store.runs("t").at("active").isNull());

    // active 内容非法/文件为符号链接时不得误报。
    temp_write_active(fixture, "not-a-live-id");
    EXPECT_FALSE(store.active().has_value());
    std::error_code error;
    fs::remove(activePath, error);
    fs::create_symlink(fixture.temp.path() / "secret.json", activePath);
    EXPECT_FALSE(store.active().has_value());
    fs::remove(activePath, error);

    // 空地只读 live/文件。
    Json flat = store.flatLive(fixture.flatId);
    EXPECT_EQ(flat.at("state").stringValue(), "running");
    EXPECT_DOUBLE_EQ(flat.at("observed_s").numberValue(), 1.25);
    EXPECT_EQ(flat.at("frames").size(), 2U);
    EXPECT_TRUE(flat.at("front").boolValue());
    EXPECT_EQ(flat.at("message").stringValue(), "准备启动仿真");
    fixture.temp.write("batch/flat-runs/" + fixture.flatId + "/exit", "1");
    flat = store.flatLive(fixture.flatId);
    EXPECT_EQ(flat.at("state").stringValue(), "failed");
    EXPECT_EQ(flat.at("message").stringValue(), "仿真进程退出，请检查 flight.log");
    fixture.temp.write("batch/flat-runs/" + fixture.flatId + "/live.json",
                       R"JSON({"state":"complete","message":"done","observed_s":3.0})JSON");
    flat = store.flatLive(fixture.flatId);
    EXPECT_EQ(flat.at("state").stringValue(), "complete");
    EXPECT_EQ(flat.at("message").stringValue(), "done");
    EXPECT_DOUBLE_EQ(flat.at("observed_s").numberValue(), 3.0);
    EXPECT_THROW(store.flatLive("bad-id"), StationError);
    EXPECT_THROW(store.flatLive("000000000000000000000000"), StationError);
    EXPECT_NO_THROW(store.flatFile(fixture.flatId, "world.sdf"));
    EXPECT_NO_THROW(store.flatFile(fixture.flatId, "front.jpg"));
    EXPECT_THROW(store.flatFile(fixture.flatId, "plan.json"), StationError);
    EXPECT_THROW(store.flatFile("000000000000000000000000", "world.sdf"), StationError);

    // live ID 严格格式。
    std::string source;
    EXPECT_TRUE(RecordStore::isLiveId("live-20261221-192100-WP-a1b2c3d4", &source));
    EXPECT_EQ(source, "WP");
    EXPECT_TRUE(RecordStore::isLiveId("live-20261221-192100-F1-a1b2c3d4", &source));
    EXPECT_EQ(source, "F1");
    EXPECT_TRUE(RecordStore::isLiveId("live-20261221-192100-E6-00000000", &source));
    EXPECT_EQ(source, "E6");
    EXPECT_FALSE(RecordStore::isLiveId("live-20261221-192100-F7-a1b2c3d4"));
    EXPECT_FALSE(RecordStore::isLiveId("live-20261221-192100-WP-A1B2C3D4"));
    EXPECT_FALSE(RecordStore::isLiveId("live-2026122-192100-WP-a1b2c3d4"));
    EXPECT_FALSE(RecordStore::isLiveId("live-20261221-192100-WP-a1b2c3d4-extra"));
    EXPECT_FALSE(RecordStore::isLiveId("live-20261221-192100-WPX-a1b2c3d4"));
    EXPECT_TRUE(RecordStore::isFixedPlanId("F1"));
    EXPECT_TRUE(RecordStore::isFixedPlanId("E6"));
    EXPECT_FALSE(RecordStore::isFixedPlanId("F7"));
    EXPECT_FALSE(RecordStore::isFixedPlanId("WP"));
    EXPECT_EQ(RecordStore::fixedPlanGroup("F1"), "high");
    EXPECT_EQ(RecordStore::fixedPlanGroup("E6"), "release");
}


// ---------------------------------------------------------------------------
// HTTP 解析、路由与端到端
// ---------------------------------------------------------------------------

void expectParseError(const std::string& raw, int expectedStatus, const std::string& label) {
    try {
        (void)parseHttpRequest(raw, HttpLimits{});
        ADD_FAILURE() << "expected HttpParseError " << expectedStatus << " for " << label;
    } catch (const HttpParseError& error) {
        EXPECT_EQ(error.status(), expectedStatus) << label << ": " << error.what();
    } catch (const std::exception& error) {
        ADD_FAILURE() << "wrong exception for " << label << ": " << error.what();
    }
}

TEST(StationHttpTest, ParsesRequestsAndRejectsMalformedOrOversized) {
    const HttpRequest get = parseHttpRequest(
        "GET /api/run/F1?after=2 HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nX-Test: a\r\n\r\n", HttpLimits{});
    EXPECT_EQ(get.method, "GET");
    EXPECT_EQ(get.target, "/api/run/F1?after=2");
    EXPECT_EQ(get.path, "/api/run/F1");
    EXPECT_EQ(get.query, "after=2");
    ASSERT_NE(get.header("x-test"), nullptr);
    EXPECT_EQ(*get.header("X-Test"), "a");
    EXPECT_TRUE(get.body.empty());

    const HttpRequest decoded = parseHttpRequest(
        "GET /a%20b/%2e%2e?x=1 HTTP/1.1\r\nHost: localhost:8765\r\n\r\n", HttpLimits{});
    EXPECT_EQ(decoded.path, "/a b/..");
    EXPECT_EQ(decoded.query, "x=1");

    const HttpRequest post = parseHttpRequest(
        "POST /api/validate HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nContent-Type: application/json; charset=utf-8\r\n"
        "Content-Length: 13\r\n\r\n{\"mission\":1}",
        HttpLimits{});
    EXPECT_EQ(post.method, "POST");
    EXPECT_EQ(post.body, "{\"mission\":1}");
    ASSERT_NE(post.header("content-type"), nullptr);
    EXPECT_EQ(*post.header("content-type"), "application/json; charset=utf-8");

    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\n\r\n", 400, "POST without Content-Length");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nContent-Length: 0\r\n\r\n", 400, "POST zero body");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nContent-Length: 17000\r\n\r\n", 413, "oversized body");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nContent-Length: 4\r\nContent-Length: 4\r\n\r\n{}", 400,
                     "duplicate content-length");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nTransfer-Encoding: chunked\r\nContent-Length: 2\r\n\r\n{}",
                     400, "transfer-encoding");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nContent-Length: 5\r\n\r\nab", 400, "truncated body");
    expectParseError("POST /api/validate HTTP/1.1\r\nHost: x\r\nContent-Length: +5\r\n\r\n12345", 400, "signed length");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\nContent-Length: 5\r\n\r\n12345", 400, "GET with body");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\n\r\njunk", 400, "extra bytes after GET");
    expectParseError("GET / HTTP/2.0\r\nHost: x\r\n\r\n", 505, "unsupported version");
    expectParseError("GARBAGE\r\n\r\n", 400, "bad request line");
    expectParseError("GET /\r\n\r\n", 400, "missing version");
    expectParseError("GET  / HTTP/1.1\r\nHost: x\r\n\r\n", 400, "double space");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\nBadHeader\r\n\r\n", 400, "header without colon");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\n folded\r\n\r\n", 400, "obs-fold");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\nHost: y\r\n\r\n", 400, "duplicate host");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\nX-A: a\x01b\r\n\r\n", 400, "control char in header");
    expectParseError("GET http://evil/ HTTP/1.1\r\nHost: x\r\n\r\n", 400, "absolute-form target");
    expectParseError("GET //evil/ HTTP/1.1\r\nHost: x\r\n\r\n", 400, "network-path target");
    expectParseError("GET /a\\b HTTP/1.1\r\nHost: x\r\n\r\n", 400, "raw backslash target");
    expectParseError("GET /a%5cb HTTP/1.1\r\nHost: x\r\n\r\n", 400, "encoded backslash target");
    expectParseError("GET /a%00b HTTP/1.1\r\nHost: x\r\n\r\n", 400, "encoded NUL target");
    expectParseError("GET / HTTP/1.1\r\nHost: x\r\n\r\n" + std::string(9000, 'a'), 400, "extra data");
    {
        std::string raw = "GET /" + std::string(9000, 'a') + " HTTP/1.1\r\nHost: x\r\n\r\n";
        expectParseError(raw, 414, "long request line");
    }
    {
        std::string raw = "GET / HTTP/1.1\r\nHost: x\r\n";
        for (int index = 0; index < 101; ++index) {
            raw += "X-N" + std::to_string(index) + ": v\r\n";
        }
        raw += "\r\n";
        expectParseError(raw, 431, "too many headers");
    }
    {
        std::string raw = "GET / HTTP/1.1\r\nHost: x\r\nX-Big: " + std::string(33000, 'a') + "\r\n\r\n";
        expectParseError(raw, 431, "oversized headers");
    }

    // 序列化语义：HEAD 省略 body 但保留 Content-Length；安全头齐备。
    HttpResponse response;
    response.status = 200;
    response.contentType = "text/plain";
    response.body = "hello";
    response.cacheControl = "no-cache";
    const std::string serialized = serializeHttpResponse(response, false);
    EXPECT_NE(serialized.find("HTTP/1.0 200 OK\r\n"), std::string::npos);
    EXPECT_NE(serialized.find("Content-Length: 5\r\n"), std::string::npos);
    EXPECT_NE(serialized.find("X-Content-Type-Options: nosniff\r\n"), std::string::npos);
    EXPECT_NE(serialized.find("Cross-Origin-Resource-Policy: same-origin\r\n"), std::string::npos);
    EXPECT_NE(serialized.find("X-Frame-Options: DENY\r\n"), std::string::npos);
    EXPECT_NE(serialized.find("Connection: close\r\n\r\nhello"), std::string::npos);
    const std::string headOnly = serializeHttpResponse(response, true);
    EXPECT_NE(headOnly.find("Content-Length: 5\r\n"), std::string::npos);
    EXPECT_EQ(headOnly.substr(headOnly.find("\r\n\r\n") + 4), "");
}

std::set<std::string> directoryNames(const fs::path& path) {
    std::set<std::string> names;
    std::error_code error;
    if (!fs::is_directory(path, error)) {
        return names;
    }
    for (const fs::directory_entry& entry : fs::directory_iterator(path, error)) {
        if (error) break;
        names.insert(entry.path().filename().string());
    }
    return names;
}

TEST(StationRouterTest, ServesStaticHealthAndEnforcesRequestBoundaries) {
    StationFixture fixture;
    const std::string host = fixture.host();
    auto router = fixture.makeRouter();

    const HttpResponse index = callRouter(*router, "GET", "/", host);
    EXPECT_EQ(index.status, 200);
    EXPECT_EQ(index.body, "index");
    EXPECT_EQ(index.contentType, "text/html; charset=utf-8");
    EXPECT_EQ(index.cacheControl, "no-cache");
    const HttpResponse css = callRouter(*router, "GET", "/style.css", host);
    EXPECT_EQ(css.status, 200);
    EXPECT_EQ(css.contentType, "text/css");
    const HttpResponse asset = callRouter(*router, "GET", "/assets/arena.bin", host);
    EXPECT_EQ(asset.status, 200);
    EXPECT_EQ(asset.body, "mesh");
    EXPECT_EQ(asset.contentType, "application/octet-stream");
    const HttpResponse staticJson = callRouter(*router, "GET", "/data.json", host);
    EXPECT_EQ(staticJson.status, 200);
    EXPECT_EQ(staticJson.contentType, "application/json");
    EXPECT_EQ(staticJson.cacheControl, "no-store");
    const HttpResponse sub = callRouter(*router, "GET", "/sub/page.html", host);
    EXPECT_EQ(sub.status, 200);
    EXPECT_EQ(sub.body, "sub");

    const HttpResponse health = callRouter(*router, "GET", "/api/health", host);
    EXPECT_EQ(health.status, 200);
    const Json healthJson = parseJson(health.body);
    EXPECT_EQ(healthJson.at("status").stringValue(), "ok");
    EXPECT_EQ(healthJson.at("service").stringValue(), "bb_station");
    EXPECT_FALSE(healthJson.contains("token"));
    EXPECT_FALSE(healthJson.at("capabilities").at("terrain_clearance").boolValue());
    EXPECT_FALSE(healthJson.at("capabilities").at("job_start").boolValue());
    EXPECT_FALSE(healthJson.at("capabilities").at("return_control").boolValue());
    EXPECT_TRUE(healthJson.at("capabilities").at("records").boolValue());
    EXPECT_NE(healthJson.at("blocked").arrayItems()[0].stringValue().find("terrain_clearance"), std::string::npos);
    EXPECT_EQ(healthJson.at("batch").stringValue(), fs::canonical(fixture.batchDir).string());

    const HttpResponse plans = callRouter(*router, "GET", "/api/plans", host);
    EXPECT_EQ(plans.status, 200);
    EXPECT_EQ(parseJson(plans.body).at("plans").size(), 12U);
    const HttpResponse runs = callRouter(*router, "GET", "/api/runs", host);
    EXPECT_EQ(runs.status, 200);
    EXPECT_EQ(parseJson(runs.body).at("token").stringValue(), fixture.token);
    const HttpResponse run = callRouter(*router, "GET", "/api/run/F1?after=1", host);
    EXPECT_EQ(run.status, 200);
    EXPECT_EQ(parseJson(run.body).at("offset").integerValue(), 1);
    EXPECT_EQ(parseJson(run.body).at("next").integerValue(), 4);
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?after=000000001", host).status, 200);
    EXPECT_EQ(parseJson(callRouter(*router, "GET", "/api/run/F1?after=000000001", host).body).at("offset").integerValue(), 1);

    // Host/Origin 校验。
    EXPECT_EQ(callRouter(*router, "GET", "/api/runs", "third-party.invalid").status, 403);
    EXPECT_EQ(callRouter(*router, "GET", "/api/runs", "127.0.0.1:1").status, 403);
    EXPECT_EQ(callRouter(*router, "GET", "/api/runs", "localhost:" + std::to_string(fixture.port)).status, 200);
    {
        const HttpResponse badOrigin = callRouter(*router, "GET", "/api/runs", host, {{"Origin", "https://127.0.0.1"}});
        EXPECT_EQ(badOrigin.status, 403);
        EXPECT_EQ(parseJson(badOrigin.body).at("error").stringValue(), "仅允许本站请求");
    }
    {
        const std::string raw = "GET /api/runs HTTP/1.1\r\n\r\n";
        EXPECT_EQ(router->handle(parseHttpRequest(raw, HttpLimits{})).status, 403);
    }

    // 路径遍历/符号链接/隐藏文件/非公开文件。
    for (const std::string& target : {std::string("/../secret.json"), std::string("/%2e%2e/secret.json"),
                                      std::string("/assets/%2e%2e/secret.json"), std::string("/assets//etc/passwd"),
                                      std::string("/public.json"), std::string("/reproduce.sh"),
                                      std::string("/sub/../index.html"), std::string("/%2e%2e%2fsecret.json"),
                                      std::string("/api/run/F0"), std::string("/api/unknown"),
                                      std::string("/api/start"), std::string("/api/validate"),
                                      std::string("/api/image/F1/track.csv"), std::string("/api/image/F1/flow_0010.png"),
                                      std::string("/api/image/F0/tracks_0100.jpg"),
                                      std::string("/api/flat/000000000000000000000000/world.sdf")}) {
        const HttpResponse response = callRouter(*router, "GET", target, host);
        EXPECT_EQ(response.status, 404) << target;
        EXPECT_EQ(parseJson(response.body).at("error").stringValue(), "航次或文件不存在") << target;
    }
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?after=-1", host).status, 400);
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?after=abc", host).status, 400);
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?after=", host).status, 400);
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?after=1234567890", host).status, 400);
    EXPECT_EQ(callRouter(*router, "GET", "/api/run/F1?other=1", host).status, 400);

    // 图像：合法请求带 immutable 缓存；flat 只读文件走 no-cache。
    const HttpResponse image = callRouter(*router, "GET", "/api/image/F1/tracks_0100.jpg", host);
    EXPECT_EQ(image.status, 200);
    EXPECT_EQ(image.body, "pixels");
    EXPECT_EQ(image.contentType, "image/jpeg");
    EXPECT_EQ(image.cacheControl, "private, max-age=86400, immutable");
    const HttpResponse flatLive = callRouter(*router, "GET", "/api/flat/" + fixture.flatId + "/live", host);
    EXPECT_EQ(flatLive.status, 200);
    EXPECT_EQ(parseJson(flatLive.body).at("state").stringValue(), "running");
    EXPECT_EQ(flatLive.cacheControl, "no-store");
    const HttpResponse flatSdf = callRouter(*router, "GET", "/api/flat/" + fixture.flatId + "/world.sdf", host);
    EXPECT_EQ(flatSdf.status, 200);
    EXPECT_EQ(flatSdf.body, "sdf");
    EXPECT_EQ(flatSdf.cacheControl, "no-cache");
    EXPECT_EQ(callRouter(*router, "GET", "/speed.html", host).status, 404);

    // 方法限制与 Allow。
    {
        const HttpResponse put = callRouter(*router, "PUT", "/api/runs", host);
        EXPECT_EQ(put.status, 405);
        ASSERT_FALSE(put.headers.empty());
        EXPECT_EQ(put.headers[0].first, "Allow");
        EXPECT_EQ(put.headers[0].second, "GET, HEAD, POST");
        const HttpResponse postGetOnly = callRouter(*router, "POST", "/api/runs", host, authHeaders(host, fixture.token), "{}");
        EXPECT_EQ(postGetOnly.status, 405);
        ASSERT_FALSE(postGetOnly.headers.empty());
        EXPECT_EQ(postGetOnly.headers[0].second, "GET, HEAD");
        const HttpResponse head = callRouter(*router, "HEAD", "/api/runs", host);
        EXPECT_EQ(head.status, 200);
        EXPECT_FALSE(head.body.empty());
    }
    // /speed.html 指向配置的旧 heading 资源。
    const fs::path replay = fixture.temp.write("replay.html", "<html>speed</html>");
    auto speedRouter = fixture.makeRouter(replay);
    const HttpResponse speed = callRouter(*speedRouter, "GET", "/speed.html", host);
    EXPECT_EQ(speed.status, 200);
    EXPECT_EQ(speed.contentType, "text/html; charset=utf-8");
    EXPECT_EQ(speed.body, "<html>speed</html>");
}

TEST(StationRouterTest, PostAuthPlanValidationOfflineAndBlockedJobs) {
    StationFixture fixture;
    const std::string host = fixture.host();
    auto router = fixture.makeRouter();
    const std::vector<std::pair<std::string, std::string>> auth = authHeaders(host, fixture.token);
    const std::string mission = R"JSON({"name":"校验任务","points":[{"x":1.0,"y":2.0,"h":0.8,"speed":1.2,"hold":0.5}],"fault":0,"gap":2.2})JSON";

    // 校验端点：返回结构校验结果并显式说明地形未复核。
    {
        const HttpResponse response = callRouter(*router, "POST", "/api/validate", host, auth,
                                                 R"JSON({"mission":)JSON" + mission + "}");
        EXPECT_EQ(response.status, 200) << response.body;
        const Json body = parseJson(response.body);
        EXPECT_EQ(body.at("mission").at("name").stringValue(), "校验任务");
        EXPECT_TRUE(body.at("mission").at("radar_board").boolValue());
        EXPECT_TRUE(body.at("inserted").isArray());
        EXPECT_EQ(body.at("inserted").size(), 0U);
        EXPECT_FALSE(body.at("clearance_checked").boolValue());
        ASSERT_EQ(body.at("blocked").size(), 3U);
        EXPECT_EQ(body.at("blocked").arrayItems()[0].stringValue(), "terrain_clearance");
        ASSERT_FALSE(body.at("warnings").arrayItems().empty());
        EXPECT_NE(body.at("warnings").arrayItems()[0].stringValue().find("未执行"), std::string::npos);
        EXPECT_EQ(response.cacheControl, "no-store");
    }
    {
        // JSON 媒体类型允许参数与大小写。
        auto headers = auth;
        headers[1].second = "Application/JSON; charset=utf-8";
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, headers, R"JSON({"mission":)JSON" + mission + "}").status, 200);
    }
    // 鉴权/同源/媒体类型/请求体错误。
    {
        auto bad = auth;
        bad[2].second = "";
        const HttpResponse response = callRouter(*router, "POST", "/api/validate", host, bad, R"JSON({"mission":{}})JSON");
        EXPECT_EQ(response.status, 403);
        EXPECT_EQ(parseJson(response.body).at("error").stringValue(), "请从本站刷新后重试");
    }
    {
        auto bad = auth;
        bad[2].second = "wrong";
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, bad, R"JSON({"mission":{}})JSON").status, 403);
    }
    {
        // 无 Origin 的 POST 即使令牌正确也拒绝。
        const std::vector<std::pair<std::string, std::string>> noOrigin = {
            {"Content-Type", "application/json"}, {"X-BB-Token", fixture.token}};
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, noOrigin, R"JSON({"mission":{}})JSON").status, 403);
    }
    {
        const std::vector<std::pair<std::string, std::string>> noType = {
            {"Origin", "http://" + host}, {"X-BB-Token", fixture.token}};
        const HttpResponse response = callRouter(*router, "POST", "/api/validate", host, noType, R"JSON({"mission":{}})JSON");
        EXPECT_EQ(response.status, 415);
        EXPECT_EQ(parseJson(response.body).at("error").stringValue(), "需要 JSON");
    }
    {
        auto plain = auth;
        plain[1].second = "text/plain";
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, plain, R"JSON({"mission":{}})JSON").status, 415);
    }
    {
        auto badOrigin = auth;
        badOrigin[0].second = "https://127.0.0.1";
        const HttpResponse response = callRouter(*router, "POST", "/api/validate", host, badOrigin, "{}");
        EXPECT_EQ(response.status, 403);
        EXPECT_EQ(parseJson(response.body).at("error").stringValue(), "仅允许本站请求");
    }
    {
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", "third-party.invalid", auth, "{}").status, 403);
    }
    {
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, auth, "{bad").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, auth, "[]").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/validate", host, auth, "null").status, 400);
        const HttpResponse missing = callRouter(*router, "POST", "/api/validate", host, auth, "{}");
        EXPECT_EQ(missing.status, 400);
        EXPECT_EQ(parseJson(missing.body).at("error").stringValue(), "需要完整的航点任务");
        const HttpResponse extra = callRouter(*router, "POST", "/api/validate", host, auth,
                                              R"JSON({"mission":)JSON" + mission + R"JSON(,"x":1})JSON");
        EXPECT_EQ(extra.status, 400);
        const HttpResponse badMission = callRouter(*router, "POST", "/api/validate", host, auth, R"JSON({"mission":{}})JSON");
        EXPECT_EQ(badMission.status, 400);
        EXPECT_EQ(parseJson(badMission.body).at("error").stringValue(), "需要任务名称、航点和故障设置");
    }
    // 路由层体积/空体限制（解析器之外再兜底）。
    {
        HttpRequest direct;
        direct.method = "POST";
        direct.target = "/api/validate";
        direct.path = "/api/validate";
        direct.headers = {{"host", host}, {"origin", "http://" + host}, {"content-type", "application/json"},
                          {"x-bb-token", fixture.token}};
        direct.body = std::string(17000, ' ');
        const HttpResponse big = router->handle(direct);
        EXPECT_EQ(big.status, 413);
        EXPECT_EQ(parseJson(big.body).at("error").stringValue(), "请求不能超过 16 KiB");
        direct.body.clear();
        EXPECT_EQ(router->handle(direct).status, 400);
    }
    // 带查询串的 POST 按旧行为 404。
    EXPECT_EQ(callRouter(*router, "POST", "/api/validate?x=1", host, auth, R"JSON({"mission":)JSON" + mission + "}").status, 404);

    // /api/offline：27UC 成功、flat/job 阻塞、校验错误。
    {
        const HttpResponse response = callRouter(*router, "POST", "/api/offline", host, auth,
                                                 R"JSON({"terrain":"27uc","mission":)JSON" + mission + "}");
        EXPECT_EQ(response.status, 200) << response.body;
        const Json package = parseJson(response.body);
        EXPECT_EQ(package.at("schema").stringValue(), "boom-birds.route.v1");
        EXPECT_EQ(package.at("terrain").stringValue(), "27uc");
        EXPECT_EQ(package.at("guidance").stringValue(), "waypoints");
        EXPECT_EQ(package.at("mission").at("name").stringValue(), "校验任务");
        ASSERT_FALSE(package.at("requirements").arrayItems().empty());
        EXPECT_NE(package.at("requirements").arrayItems().back().stringValue().find("未执行"), std::string::npos);
    }
    {
        const HttpResponse response = callRouter(*router, "POST", "/api/offline", host, auth,
                                                 R"JSON({"terrain":"flat","mission":{}})JSON");
        EXPECT_EQ(response.status, 501);
        EXPECT_NE(parseJson(response.body).at("error").stringValue().find("BLOCKED"), std::string::npos);
        EXPECT_NE(parseJson(response.body).at("error").stringValue().find("flat"), std::string::npos);
    }
    {
        EXPECT_EQ(callRouter(*router, "POST", "/api/offline", host, auth, R"JSON({"terrain":"mars","mission":{}})JSON").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/offline", host, auth,
                             R"JSON({"terrain":"27uc","mission":{"team":"blue","observe":"outpost","attack":true}})JSON").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/offline", host, auth,
                             R"JSON({"terrain":"27uc","mission":)JSON" + mission + R"JSON(,"id":"WP"})JSON").status, 400);
    }

    // /api/start、/api/return、/api/flat* 明确 BLOCKED，且不写任何文件、不启动进程。
    const std::set<std::string> before = directoryNames(fixture.batchDir / "station-api");
    {
        const HttpResponse start = callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"id":"F1"})JSON");
        EXPECT_EQ(start.status, 501);
        EXPECT_NE(parseJson(start.body).at("error").stringValue().find("BLOCKED"), std::string::npos);
        EXPECT_EQ(callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"id":"F0"})JSON").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"id":"WP"})JSON").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"id":"F1","mission":{}})JSON").status, 400);
        const HttpResponse wpStart = callRouter(*router, "POST", "/api/start", host, auth,
                                                R"JSON({"mission":)JSON" + mission + "}");
        EXPECT_EQ(wpStart.status, 501);
        EXPECT_NE(parseJson(wpStart.body).at("error").stringValue().find("BLOCKED"), std::string::npos);
        const HttpResponse invalidStart = callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"mission":{}})JSON");
        EXPECT_EQ(invalidStart.status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/start", host, auth, R"JSON({"id":"F1",} )JSON").status, 400);
        auto badToken = auth;
        badToken[2].second = "bad";
        EXPECT_EQ(callRouter(*router, "POST", "/api/start", host, badToken, R"JSON({"id":"F1"})JSON").status, 403);
    }
    {
        EXPECT_EQ(callRouter(*router, "POST", "/api/return", host, auth, R"JSON({"id":"F1"})JSON").status, 409);
        EXPECT_EQ(callRouter(*router, "POST", "/api/return", host, auth, "{\"id\":\"" + fixture.wpId + "\"}").status, 409);
        EXPECT_EQ(callRouter(*router, "POST", "/api/return", host, auth, R"JSON({"id":null})JSON").status, 400);
        EXPECT_EQ(callRouter(*router, "POST", "/api/return", host, auth, R"JSON({"id":"x","path":"y"})JSON").status, 400);
        // 旧运行时持锁且为当前 WP 航次：不写 return.request、不发送控制，显式 501。
        const fs::path activePath = fixture.batchDir / "station-api/active";
        fixture.temp.write("batch/station-api/active", fixture.wpId);
        const int lockFd = ::open(activePath.c_str(), O_RDWR | O_CLOEXEC);
        ASSERT_GE(lockFd, 0);
        ASSERT_EQ(::flock(lockFd, LOCK_EX | LOCK_NB), 0);
        const HttpResponse blocked = callRouter(*router, "POST", "/api/return", host, auth,
                                                "{\"id\":\"" + fixture.wpId + "\"}");
        EXPECT_EQ(blocked.status, 501);
        EXPECT_NE(parseJson(blocked.body).at("error").stringValue().find("BLOCKED"), std::string::npos);
        ::flock(lockFd, LOCK_UN);
        ::close(lockFd);
        std::error_code removeError;
        fs::remove(activePath, removeError);
    }
    for (const char* endpoint : {"/api/flat", "/api/flat/start", "/api/flat/return"}) {
        const HttpResponse response = callRouter(*router, "POST", endpoint, host, auth, "{}");
        EXPECT_EQ(response.status, 501) << endpoint;
        EXPECT_NE(parseJson(response.body).at("error").stringValue().find("BLOCKED"), std::string::npos) << endpoint;
        auto badToken = auth;
        badToken[2].second = "bad";
        EXPECT_EQ(callRouter(*router, "POST", endpoint, host, badToken, "{}").status, 403) << endpoint;
    }
    const std::set<std::string> after = directoryNames(fixture.batchDir / "station-api");
    EXPECT_EQ(before, after);
    EXPECT_FALSE(fs::exists(fixture.batchDir / "rerun-web-live-20261221-192103-WP-deadbeef"));
}

// ---------------------------------------------------------------------------
// 真实 loopback 临时端口端到端
// ---------------------------------------------------------------------------

struct RawReply {
    int status{0};
    std::map<std::string, std::string> headers;
    std::string body;
};

bool socketRequest(int port, const std::string& raw, RawReply& reply) {
    const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bool connected = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        if (::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0) {
            connected = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!connected) {
        ::close(fd);
        return false;
    }
    timeval timeout{5, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    std::size_t sent = 0;
    while (sent < raw.size()) {
        const ssize_t count = ::send(fd, raw.data() + sent, raw.size() - sent, MSG_NOSIGNAL);
        if (count <= 0) {
            ::close(fd);
            return false;
        }
        sent += static_cast<std::size_t>(count);
    }
    std::string response;
    char buffer[8192];
    while (true) {
        const ssize_t count = ::recv(fd, buffer, sizeof(buffer), 0);
        if (count > 0) {
            response.append(buffer, static_cast<std::size_t>(count));
            continue;
        }
        break;
    }
    ::close(fd);
    const std::size_t split = response.find("\r\n\r\n");
    if (split == std::string::npos) return false;
    const std::string head = response.substr(0, split);
    reply.body = response.substr(split + 4);
    const std::size_t firstLineEnd = head.find("\r\n");
    const std::string statusLine = firstLineEnd == std::string::npos ? head : head.substr(0, firstLineEnd);
    const std::size_t firstSpace = statusLine.find(' ');
    if (firstSpace == std::string::npos) return false;
    reply.status = std::atoi(statusLine.c_str() + firstSpace + 1);
    std::size_t position = firstLineEnd == std::string::npos ? std::string::npos : firstLineEnd + 2;
    while (position != std::string::npos && position < head.size()) {
        const std::size_t end = head.find("\r\n", position);
        const std::string line = end == std::string::npos ? head.substr(position) : head.substr(position, end - position);
        const std::size_t colon = line.find(':');
        if (colon != std::string::npos) {
            std::string name = lower(line.substr(0, colon));
            std::string value = line.substr(colon + 1);
            while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) value.erase(value.begin());
            while (!value.empty() && (value.back() == ' ' || value.back() == '\t')) value.pop_back();
            reply.headers[name] = value;
        }
        if (end == std::string::npos) break;
        position = end + 2;
    }
    return true;
}

TEST(StationServerTest, LoopbackEphemeralPortEndToEnd) {
    StationFixture fixture;
    auto router = fixture.makeRouter();
    auto server = std::make_unique<HttpServer>(
        [&router](const HttpRequest& request) { return router->handle(request); }, HttpLimits{}, 0, 2,
        [&router](int port) { router->setPort(port); });
    ASSERT_NO_THROW(server->start());
    const int port = server->port();
    ASSERT_GT(port, 0);
    ASSERT_EQ(router->port(), port);
    const std::string host = "127.0.0.1:" + std::to_string(port);
    auto send = [&](const std::string& raw) {
        RawReply reply;
        EXPECT_TRUE(socketRequest(port, raw, reply)) << "no reply for request";
        return reply;
    };
    auto auth = authHeaders(host, fixture.token);

    // GET /api/runs 端到端（HEAD 无 body 但保留 Content-Length）。
    {
        RawReply reply = send(rawRequest("GET", "/api/runs", host, {}, {}));
        ASSERT_EQ(reply.status, 200);
        EXPECT_EQ(reply.headers["content-type"], "application/json; charset=utf-8");
        EXPECT_EQ(reply.headers["cache-control"], "no-store");
        EXPECT_EQ(reply.headers["x-content-type-options"], "nosniff");
        EXPECT_EQ(reply.headers["cross-origin-resource-policy"], "same-origin");
        EXPECT_EQ(reply.headers["x-frame-options"], "DENY");
        EXPECT_EQ(reply.headers["connection"], "close");
        const Json body = parseJson(reply.body);
        EXPECT_EQ(body.at("token").stringValue(), fixture.token);
        EXPECT_EQ(body.at("runs").size(), 15U);
    }
    {
        RawReply reply = send("HEAD / HTTP/1.1\r\nHost: " + host + "\r\n\r\n");
        ASSERT_EQ(reply.status, 200);
        EXPECT_EQ(reply.headers["content-type"], "text/html; charset=utf-8");
        EXPECT_EQ(reply.headers["content-length"], "5");
        EXPECT_TRUE(reply.body.empty());
    }
    {
        RawReply reply = send(rawRequest("GET", "/", host, {}, {}));
        ASSERT_EQ(reply.status, 200);
        EXPECT_EQ(reply.body, "index");
        EXPECT_EQ(reply.headers["cache-control"], "no-cache");
    }
    // POST /api/validate 端到端。
    {
        const std::string mission = R"JSON({"name":"端到端","points":[{"x":1.0,"y":2.0,"h":0.8,"speed":1.2,"hold":0.5}],"fault":0,"gap":2.2})JSON";
        RawReply reply = send(rawRequest("POST", "/api/validate", host, auth,
                                               R"JSON({"mission":)JSON" + mission + "}"));
        ASSERT_EQ(reply.status, 200) << reply.body;
        const Json body = parseJson(reply.body);
        EXPECT_EQ(body.at("mission").at("name").stringValue(), "端到端");
        EXPECT_TRUE(body.at("mission").at("radar_board").boolValue());
        EXPECT_FALSE(body.at("clearance_checked").boolValue());
        EXPECT_NE(body.at("warnings").arrayItems()[0].stringValue().find("未执行"), std::string::npos);
    }
    {
        auto bad = auth;
        bad[2].second = "wrong";
        RawReply reply = send(rawRequest("POST", "/api/validate", host, bad, R"JSON({"mission":{}})JSON"));
        EXPECT_EQ(reply.status, 403);
    }
    {
        RawReply reply = send(rawRequest("GET", "/api/run/F1?after=1", host, {}, {}));
        ASSERT_EQ(reply.status, 200);
        EXPECT_EQ(parseJson(reply.body).at("offset").integerValue(), 1);
    }
    // 超限请求体：413；未知方法：405；错误 Host：403；畸形请求：400。
    {
        const std::string bigBody = "{\"pad\":\"" + std::string(17000, 'a') + "\"}";
        RawReply reply = send(rawRequest("POST", "/api/validate", host, auth, bigBody));
        EXPECT_EQ(reply.status, 413);
        EXPECT_EQ(parseJson(reply.body).at("error").stringValue(), "请求不能超过 16 KiB");
    }
    {
        RawReply reply = send(rawRequest("PUT", "/api/runs", host, {}, {}));
        EXPECT_EQ(reply.status, 405);
    }
    {
        RawReply reply = send(rawRequest("GET", "/api/runs", "third-party.invalid", {}, {}));
        EXPECT_EQ(reply.status, 403);
    }
    {
        RawReply reply = send("GARBAGE\r\n\r\n");
        EXPECT_EQ(reply.status, 400);
    }
    {
        RawReply reply = send("GET / HTTP/1.1\r\nHost: " + host + "\r\nX-Big: " + std::string(33000, 'a') +
                                    "\r\n\r\n");
        EXPECT_EQ(reply.status, 431);
    }
    // 并发请求（工作线程池 + 每连接一线程安全路由）。
    {
        std::atomic<int> failures{0};
        std::vector<std::thread> clients;
        for (int worker = 0; worker < 4; ++worker) {
            clients.emplace_back([&] {
                for (int iteration = 0; iteration < 5; ++iteration) {
                    RawReply reply;
                    if (!socketRequest(port, rawRequest("GET", "/api/runs", host, {}, {}), reply) || reply.status != 200 ||
                        parseJson(reply.body).at("token").stringValue() != fixture.token) {
                        failures.fetch_add(1);
                    }
                }
            });
        }
        for (std::thread& client : clients) client.join();
        EXPECT_EQ(failures.load(), 0);
    }
    EXPECT_GE(server->servedRequests(), 20U);
    // 优雅停止：监听关闭、连接被拒绝、线程 join 完成。
    EXPECT_NO_THROW(server->stop());
    EXPECT_FALSE(server->started());
    RawReply afterStop;
    EXPECT_FALSE(socketRequest(port, rawRequest("GET", "/api/runs", host, {}, {}), afterStop));
}

TEST(StationSourceTest, WebSourcesSpawnNoProcessesAndUseNoPython) {
    const fs::path onboardRoot = BB_ONBOARD_SOURCE_DIR;
    const std::vector<std::string> expected = {
        "Json.cpp", "Json.hpp", "PlanCore.cpp", "PlanCore.hpp", "Records.cpp", "Records.hpp",
        "Http.cpp", "Http.hpp", "StationRouter.cpp", "StationRouter.hpp", "bb_station_main.cpp",
    };
    const std::vector<std::string> forbidden = {
        "popen(", "fork(", "execv", "execl", "posix_spawn", "std::system(", "system(", "subprocess",
        "rclpy", "systemctl", "/bin/bash", "/bin/sh", "python3", "import json",
    };
    for (const std::string& name : expected) {
        SCOPED_TRACE(name);
        const char* tree = name.ends_with(".hpp") ? "inc" : "src";
        const fs::path file = onboardRoot / tree / "web" / name;
        ASSERT_TRUE(fs::is_regular_file(file)) << file.string();
        std::ifstream input(file, std::ios::binary);
        const std::string content((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        for (const std::string& token : forbidden) {
            EXPECT_EQ(content.find(token), std::string::npos) << name << " contains forbidden token '" << token << "'";
        }
    }
}

}  // namespace
}  // namespace boomBirds::web
