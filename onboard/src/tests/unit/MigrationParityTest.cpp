// 迁移对照测试：读取旧 Python 生成的金样，验证新 C++ 实现的数值/状态/拒绝原因。
//
// 金样由 companion/ros2_ws/tools/migration_parity/generate_parity_golden.py 从旧实现实际运行生成，
// 位于 onboard/tests/fixtures/parity/。本测试不修改金样，也不启动 ROS/Gazebo/设备。
//
// 容差说明：
// - 几何/四元数等 double 运算：1e-12（旧 NumPy 与新 Eigen 的三角函数末位差异）。
// - TMF 分区深度：轴向深度以 float 存储（5 m 处约 5e-7 m 舍入），且旧输入为 double、新 raw 编码为
//   float，故米制距离比较用 1e-6 m；stamp/状态/计数/原因码精确比较。
// - 速度控制：旧 NumPy 与新 Eigen 的 PD/限幅顺序一致，1e-9 足够覆盖末位误差；yaw 传递 1e-12。
// - 会话状态：状态/阶段/原因码精确一致；这是迁移的契约而非数值近似。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/AlgorithmConfig.hpp"
#include "config/SensorConfig.hpp"
#include "flight/FlightSession.hpp"
#include "flight/VelocityController.hpp"
#include "hal/common/mavros/MavrosSetpointMapper.hpp"
#include "hal/replay/OldReplayConverter.hpp"
#include "perception/tof/ForwardGuard.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"
#include "perception/tof/Tmf8829Processor.hpp"
#include "navigation/trajectory/PathTiming.hpp"
#include "navigation/trajectory/Guidance.hpp"
#include "navigation/trajectory/RoutePlan.hpp"

namespace {

using namespace boomBirds;
namespace fs = std::filesystem;

constexpr double kGeometryTolerance = 1.0e-12;
constexpr double kMetersTolerance = 1.0e-6;
constexpr double kControlTolerance = 1.0e-9;
constexpr double kYawTolerance = 1.0e-12;

fs::path parityDir() {
    return fs::path(BB_ONBOARD_SOURCE_DIR) / "tests" / "fixtures" / "parity";
}

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

std::string trim(const std::string& input) {
    const std::size_t begin = input.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return "";
    }
    const std::size_t end = input.find_last_not_of(" \t\r\n");
    return input.substr(begin, end - begin + 1);
}

std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> fields;
    std::string current;
    for (const char ch : line) {
        if (ch == ',') {
            fields.push_back(trim(current));
            current.clear();
        } else if (ch != '\r') {
            current.push_back(ch);
        }
    }
    fields.push_back(trim(current));
    return fields;
}

std::vector<std::string> splitWhitespace(const std::string& line) {
    std::istringstream stream(line);
    std::vector<std::string> tokens;
    std::string token;
    while (stream >> token) {
        tokens.push_back(token);
    }
    return tokens;
}

struct CsvTable {
    std::vector<std::string> header;
    std::vector<std::vector<std::string>> rows;
};

CsvTable readCsv(const std::string& fileName) {
    std::ifstream stream(parityDir() / fileName);
    if (!stream) {
        ADD_FAILURE() << "missing golden fixture: " << (parityDir() / fileName);
        return {};
    }
    CsvTable table;
    std::string line;
    bool first = true;
    while (std::getline(stream, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::vector<std::string> fields = splitCsv(line);
        if (first) {
            table.header = std::move(fields);
            first = false;
        } else {
            table.rows.push_back(std::move(fields));
        }
    }
    return table;
}

std::size_t columnIndex(const CsvTable& table, const std::string& name) {
    for (std::size_t i = 0; i < table.header.size(); ++i) {
        if (table.header[i] == name) {
            return i;
        }
    }
    ADD_FAILURE() << "missing column '" << name << "'";
    return 0;
}

std::string field(const std::vector<std::string>& row, std::size_t index) {
    return index < row.size() ? row[index] : "";
}

double numberField(const std::vector<std::string>& row, std::size_t index) {
    const std::string text = field(row, index);
    return text.empty() ? std::numeric_limits<double>::quiet_NaN() : std::stod(text);
}

bool bitField(const std::vector<std::string>& row, std::size_t index) {
    return field(row, index) == "1";
}

struct GeometryMeta {
    std::uint8_t zones{0};
    Vec3 offset{Vec3::Zero()};
    double tanHalfH{0.0};
    double tanHalfV{0.0};
    double maxRange{0.0};
    double sampleHz{0.0};
};

std::map<int, GeometryMeta> loadGeometryMeta() {
    std::map<int, GeometryMeta> result;
    const CsvTable table = readCsv("tmf_geometry_meta.csv");
    if (table.header.empty()) {
        return result;
    }
    const std::size_t zonesColumn = columnIndex(table, "zones");
    const std::size_t offsetX = columnIndex(table, "offset_x");
    const std::size_t offsetY = columnIndex(table, "offset_y");
    const std::size_t offsetZ = columnIndex(table, "offset_z");
    const std::size_t tanH = columnIndex(table, "tan_half_h");
    const std::size_t tanV = columnIndex(table, "tan_half_v");
    const std::size_t maxRange = columnIndex(table, "max_slant_range_m");
    const std::size_t sampleHz = columnIndex(table, "sample_hz");
    for (const auto& row : table.rows) {
        GeometryMeta meta;
        meta.zones = static_cast<std::uint8_t>(std::stoi(field(row, zonesColumn)));
        meta.offset = Vec3{numberField(row, offsetX), numberField(row, offsetY), numberField(row, offsetZ)};
        meta.tanHalfH = numberField(row, tanH);
        meta.tanHalfV = numberField(row, tanV);
        meta.maxRange = numberField(row, maxRange);
        meta.sampleHz = numberField(row, sampleHz);
        result[meta.zones] = meta;
    }
    return result;
}

TmfEncoding parseEncoding(const std::string& name) {
    if (name == "slant_mm") {
        return TmfEncoding::SlantMillimeters;
    }
    if (name == "axial_mm") {
        return TmfEncoding::AxialMillimeters;
    }
    if (name == "axial_m") {
        return TmfEncoding::AxialMeters;
    }
    ADD_FAILURE() << "unknown TMF encoding in golden: " << name;
    return TmfEncoding::SlantMillimeters;
}

config::TmfConfig makeTmfConfig(std::uint8_t zones) {
    config::TmfConfig config;
    config.zonesPerSide = zones;
    return config;
}

std::uint32_t countZoneState(const TmfObservation& observation, TmfZoneState state) {
    return static_cast<std::uint32_t>(
        std::count(observation.zoneStates.begin(), observation.zoneStates.end(), state));
}


navigation::PathSamples pathFromNode(const YAML::Node& node, bool validate = true) {
    navigation::PathSamples path;
    path.t = node["t"].as<std::vector<double>>();
    for (const auto& entry : node["p"]) {
        const std::vector<double> values = entry.as<std::vector<double>>();
        path.p.emplace_back(values.at(0), values.at(1), values.at(2));
    }
    for (const auto& entry : node["v"]) {
        const std::vector<double> values = entry.as<std::vector<double>>();
        path.v.emplace_back(values.at(0), values.at(1), values.at(2));
    }
    for (const auto& entry : node["a"]) {
        const std::vector<double> values = entry.as<std::vector<double>>();
        path.a.emplace_back(values.at(0), values.at(1), values.at(2));
    }
    if (validate) {
        path.validate();
    }
    return path;
}

void expectPathNear(const navigation::PathSamples& actual, const YAML::Node& expected, double tolerance,
                    const std::string& label) {
    const std::vector<double> expectedT = expected["t"].as<std::vector<double>>();
    const std::vector<std::vector<double>> expectedP = expected["p"].as<std::vector<std::vector<double>>>();
    const std::vector<std::vector<double>> expectedV = expected["v"].as<std::vector<std::vector<double>>>();
    const std::vector<std::vector<double>> expectedA = expected["a"].as<std::vector<std::vector<double>>>();
    ASSERT_EQ(actual.t.size(), expectedT.size()) << label;
    ASSERT_EQ(actual.p.size(), expectedT.size()) << label;
    ASSERT_EQ(actual.v.size(), expectedT.size()) << label;
    ASSERT_EQ(actual.a.size(), expectedT.size()) << label;
    for (std::size_t i = 0; i < expectedT.size(); ++i) {
        EXPECT_NEAR(actual.t[i], expectedT[i], tolerance) << label << " t[" << i << "]";
        EXPECT_NEAR(actual.p[i].x(), expectedP.at(i).at(0), tolerance) << label << " p.x[" << i << "]";
        EXPECT_NEAR(actual.p[i].y(), expectedP.at(i).at(1), tolerance) << label << " p.y[" << i << "]";
        EXPECT_NEAR(actual.p[i].z(), expectedP.at(i).at(2), tolerance) << label << " p.z[" << i << "]";
        EXPECT_NEAR(actual.v[i].x(), expectedV.at(i).at(0), tolerance) << label << " v.x[" << i << "]";
        EXPECT_NEAR(actual.v[i].y(), expectedV.at(i).at(1), tolerance) << label << " v.y[" << i << "]";
        EXPECT_NEAR(actual.v[i].z(), expectedV.at(i).at(2), tolerance) << label << " v.z[" << i << "]";
        EXPECT_NEAR(actual.a[i].x(), expectedA.at(i).at(0), tolerance) << label << " a.x[" << i << "]";
        EXPECT_NEAR(actual.a[i].y(), expectedA.at(i).at(1), tolerance) << label << " a.y[" << i << "]";
        EXPECT_NEAR(actual.a[i].z(), expectedA.at(i).at(2), tolerance) << label << " a.z[" << i << "]";
    }
}

std::string readTextFile(const std::string& name) {
    std::ifstream stream(parityDir() / name, std::ios::binary);
    if (!stream) {
        ADD_FAILURE() << "missing golden input: " << name;
        return "";
    }
    std::ostringstream content;
    content << stream.rdbuf();
    return content.str();
}

// ---------------------------------------------------------------------------
// TMF8829 geometry: 旧 Sensor(None, zones=16/32) 射线、单位向量、轴向因子、偏移。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, TmfGeometryMatchesOldSensorGolden) {
    const std::map<int, GeometryMeta> meta = loadGeometryMeta();
    ASSERT_EQ(meta.size(), 2u);
    for (const auto& [zones, expected] : meta) {
        const config::TmfConfig config = makeTmfConfig(static_cast<std::uint8_t>(zones));
        const Tmf8829Geometry geometry(config, expected.offset);
        EXPECT_NEAR(geometry.horizontalHalfAngleTan(), expected.tanHalfH, kGeometryTolerance);
        EXPECT_NEAR(geometry.verticalHalfAngleTan(), expected.tanHalfV, kGeometryTolerance);
        EXPECT_NEAR(geometry.maxSlantRangeM(), expected.maxRange, kGeometryTolerance);
        EXPECT_EQ(geometry.offsetBodyFluM(), expected.offset);

        const CsvTable table = readCsv("tmf_geometry_" + std::to_string(zones) + ".csv");
        ASSERT_FALSE(table.rows.empty());
        const std::size_t indexColumn = columnIndex(table, "index");
        const std::size_t rowColumn = columnIndex(table, "row");
        const std::size_t colColumn = columnIndex(table, "col");
        const std::size_t rayX = columnIndex(table, "ray_x");
        const std::size_t rayY = columnIndex(table, "ray_y");
        const std::size_t rayZ = columnIndex(table, "ray_z");
        const std::size_t unitX = columnIndex(table, "unit_x");
        const std::size_t unitY = columnIndex(table, "unit_y");
        const std::size_t unitZ = columnIndex(table, "unit_z");
        const std::size_t axial = columnIndex(table, "axial_factor");
        ASSERT_EQ(table.rows.size(), geometry.zoneCount());
        for (const auto& row : table.rows) {
            const std::size_t index = static_cast<std::size_t>(std::stoul(field(row, indexColumn)));
            const std::size_t rowIndex = static_cast<std::size_t>(std::stoul(field(row, rowColumn)));
            const std::size_t colIndex = static_cast<std::size_t>(std::stoul(field(row, colColumn)));
            ASSERT_EQ(index, geometry.index(rowIndex, colIndex));
            ASSERT_LT(index, geometry.rays().size());
            const Vec3& ray = geometry.rays()[index];
            const Vec3& unit = geometry.unitRays()[index];
            EXPECT_NEAR(ray.x(), numberField(row, rayX), kGeometryTolerance);
            EXPECT_NEAR(ray.y(), numberField(row, rayY), kGeometryTolerance);
            EXPECT_NEAR(ray.z(), numberField(row, rayZ), kGeometryTolerance);
            EXPECT_NEAR(unit.x(), numberField(row, unitX), kGeometryTolerance);
            EXPECT_NEAR(unit.y(), numberField(row, unitY), kGeometryTolerance);
            EXPECT_NEAR(unit.z(), numberField(row, unitZ), kGeometryTolerance);
            EXPECT_NEAR(geometry.axialFactor()[index], numberField(row, axial), kGeometryTolerance);
        }
    }
}

// ---------------------------------------------------------------------------
// TMF8829 decode: 旧 TofInput._depth 的 finite 分区/轴向深度对照新 Processor。
// 旧实现对 0 值不区分“确认无回波”和“无效”；含 noReturnConfirmed 的用例按迁移文档
// （MIGRATION.md G-01）验证新状态机，并在注释中标明该差异。
// ---------------------------------------------------------------------------
struct DecodeCase {
    std::string name;
    int zones{0};
    std::string encoding;
    bool noReturn{false};
    bool frameValid{true};
    std::vector<float> values;
    bool hasMask{false};
    std::vector<std::uint8_t> mask;
    std::vector<std::pair<std::size_t, double>> oldValid;
    std::string oldError;
};

std::vector<DecodeCase> loadDecodeCases() {
    std::ifstream stream(parityDir() / "tmf_decode_cases.txt");
    if (!stream) {
        ADD_FAILURE() << "missing golden fixture: tmf_decode_cases.txt";
        return {};
    }
    std::vector<DecodeCase> cases;
    DecodeCase current;
    bool active = false;
    std::string line;
    while (std::getline(stream, line)) {
        const std::string text = trim(line);
        if (text.empty() || text[0] == '#') {
            continue;
        }
        if (text.rfind("case ", 0) == 0) {
            if (active) {
                cases.push_back(std::move(current));
            }
            current = DecodeCase{};
            current.name = trim(text.substr(5));
            current.oldError = "";
            active = true;
            continue;
        }
        if (!active) {
            continue;
        }
        const std::size_t separator = text.find(' ');
        const std::string key = separator == std::string::npos ? text : text.substr(0, separator);
        const std::string rest = separator == std::string::npos ? "" : text.substr(separator + 1);
        if (key == "zones") {
            current.zones = std::stoi(rest);
        } else if (key == "encoding") {
            current.encoding = trim(rest);
        } else if (key == "no_return") {
            current.noReturn = trim(rest) == "1";
        } else if (key == "frame_valid") {
            current.frameValid = trim(rest) == "1";
        } else if (key == "values") {
            for (const std::string& token : splitWhitespace(rest)) {
                current.values.push_back(static_cast<float>(std::stod(token)));
            }
        } else if (key == "mask") {
            current.hasMask = true;
            for (const std::string& token : splitWhitespace(rest)) {
                current.mask.push_back(static_cast<std::uint8_t>(std::stoi(token)));
            }
        } else if (key == "old_valid") {
            const std::vector<std::string> tokens = splitWhitespace(rest);
            if (!tokens.empty()) {
                const std::size_t count = static_cast<std::size_t>(std::stoul(tokens[0]));
                for (std::size_t i = 0; i < count && i + 1 < tokens.size(); ++i) {
                    const std::string& pair = tokens[i + 1];
                    const std::size_t colon = pair.find(':');
                    if (colon == std::string::npos) {
                        ADD_FAILURE() << "bad old_valid pair: " << pair;
                        continue;
                    }
                    current.oldValid.emplace_back(
                        static_cast<std::size_t>(std::stoul(pair.substr(0, colon))),
                        std::stod(pair.substr(colon + 1)));
                }
            }
        } else if (key == "old_error") {
            const std::string value = trim(rest);
            current.oldError = value == "-" ? "" : value;
        }
    }
    if (active) {
        cases.push_back(std::move(current));
    }
    return cases;
}

TEST(MigrationParityTest, TmfDecodeMatchesOldDepthGolden) {
    const std::vector<DecodeCase> cases = loadDecodeCases();
    ASSERT_EQ(cases.size(), 9u);
    for (const DecodeCase& item : cases) {
        SCOPED_TRACE("decode case " + item.name);
        ASSERT_EQ(item.zones == 16 || item.zones == 32, true) << "bad zones " << item.zones;
        ASSERT_EQ(item.values.size(), static_cast<std::size_t>(item.zones) * item.zones);
        TmfRawFrame frame;
        frame.header.valid = item.frameValid;
        frame.header.sampleTime = at(1.0);
        frame.header.sequence = 1;
        frame.zonesPerSide = static_cast<std::uint8_t>(item.zones);
        frame.encoding = parseEncoding(item.encoding);
        frame.sourceKind = TmfSourceKind::Replay;
        frame.encodedValues = item.values;
        if (item.hasMask) {
            frame.zoneValidMask = item.mask;
        }
        frame.noReturnConfirmed = item.noReturn;
        frame.calibrationVersion = "parity-calib";

        const Tmf8829Processor processor(makeTmfConfig(static_cast<std::uint8_t>(item.zones)));
        const TmfObservation observation = processor.process(frame);

        ASSERT_EQ(observation.raw.encodedValues.size(), frame.encodedValues.size());
        for (std::size_t i = 0; i < frame.encodedValues.size(); ++i) {
            const float actual = observation.raw.encodedValues[i];
            const float expected = frame.encodedValues[i];
            if (std::isnan(actual) || std::isnan(expected)) {
                EXPECT_TRUE(std::isnan(actual) && std::isnan(expected)) << "index " << i;
            } else {
                EXPECT_EQ(actual, expected) << "index " << i;
            }
        }
        EXPECT_EQ(observation.raw.zoneValidMask, frame.zoneValidMask);
        EXPECT_EQ(observation.sourceEncoding, frame.encoding);
        EXPECT_EQ(observation.calibrationVersion, frame.calibrationVersion);

        std::set<std::size_t> oldIndices;
        for (const auto& [index, depth] : item.oldValid) {
            oldIndices.insert(index);
            ASSERT_LT(index, observation.zoneStates.size());
            EXPECT_EQ(observation.zoneStates[index], TmfZoneState::Target) << "index " << index;
            EXPECT_NEAR(observation.axialDepthM[index], depth, kMetersTolerance) << "index " << index;
        }
        for (std::size_t index = 0; index < observation.zoneStates.size(); ++index) {
            EXPECT_EQ(observation.zoneStates[index] == TmfZoneState::Target, oldIndices.count(index) == 1u)
                << "index " << index;
        }
        EXPECT_EQ(observation.validZoneCount, static_cast<std::uint32_t>(item.oldValid.size()));
        EXPECT_EQ(countZoneState(observation, TmfZoneState::Target), observation.validZoneCount);
        EXPECT_EQ(countZoneState(observation, TmfZoneState::ConfirmedNoTarget), observation.noTargetZoneCount);
        EXPECT_EQ(countZoneState(observation, TmfZoneState::Invalid), observation.invalidZoneCount);
        EXPECT_EQ(observation.validZoneCount + observation.noTargetZoneCount + observation.invalidZoneCount,
                  static_cast<std::uint32_t>(item.zones) * item.zones);

        if (!item.oldError.empty()) {
            // 旧 TofInput._depth 抛错：新 Processor 不抛，按分区状态/帧状态显式表达 InvalidMeasurement。
            EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(observation.validZoneCount, 0u);
        } else if (!item.oldValid.empty()) {
            // 有有效回波：新旧均为 ValidMeasurements；混合 noReturn 帧的零值区在旧实现被忽略，
            // 新实现标记为 ConfirmedNoTarget（迁移文档 G-01 的确认无回波语义）。
            EXPECT_EQ(observation.status, TmfFrameStatus::ValidMeasurements);
            if (frame.noReturnConfirmed) {
                EXPECT_GT(observation.noTargetZoneCount, 0u);
            }
        } else if (frame.noReturnConfirmed) {
            // 旧 _depth 只返回全 inf；新实现明确 ConfirmedNoTarget（这是新增的语义，不是旧输出）。
            EXPECT_EQ(observation.status, TmfFrameStatus::ConfirmedNoTarget);
            EXPECT_EQ(observation.noTargetZoneCount, static_cast<std::uint32_t>(item.zones) * item.zones);
        } else {
            // 旧 _depth 抛 no valid measurement；新状态机显式 InvalidMeasurement。
            EXPECT_EQ(observation.status, TmfFrameStatus::InvalidMeasurement);
            EXPECT_EQ(observation.invalidZoneCount, static_cast<std::uint32_t>(item.zones) * item.zones);
        }
    }
}

// 旧 TofInput._observe 仅接受 0 <= now - stamp <= 0.2；新 classifyTmfInput 的年龄边界与其一致，
// 且区分 NoNewData / Stale 的优先级（头文件注释与旧 use 场景）。
TEST(MigrationParityTest, TmfFreshnessMatchesOldObserveGolden) {
    const CsvTable table = readCsv("tmf_freshness_cases.csv");
    ASSERT_FALSE(table.rows.empty());
    const std::size_t ageColumn = columnIndex(table, "age");
    const std::size_t stampColumn = columnIndex(table, "stamp");
    const std::size_t nowColumn = columnIndex(table, "now");
    const std::size_t okColumn = columnIndex(table, "old_ok");
    for (const auto& row : table.rows) {
        SCOPED_TRACE("freshness age " + field(row, ageColumn));
        TmfRawFrame frame;
        frame.header.valid = true;
        frame.header.sampleTime = at(numberField(row, stampColumn));
        frame.zonesPerSide = 16;
        frame.encoding = TmfEncoding::SlantMillimeters;
        frame.encodedValues.assign(16 * 16, 0.0f);
        frame.noReturnConfirmed = true;
        const Tmf8829Processor processor(makeTmfConfig(16));
        const TmfObservation observation = processor.process(frame);
        ASSERT_EQ(observation.status, TmfFrameStatus::ConfirmedNoTarget);
        const TmfInputState state = classifyTmfInput(
            observation, true, at(numberField(row, nowColumn)), milliseconds(200));
        const bool oldAccepted = bitField(row, okColumn);
        EXPECT_EQ(state != TmfInputState::Stale, oldAccepted);
        if (oldAccepted) {
            EXPECT_EQ(state, TmfInputState::ConfirmedNoTarget);
        } else {
            EXPECT_EQ(state, TmfInputState::Stale);
        }
        // 年龄优先于 NoNewData：0.1 s 无新帧仍是 NoNewData，0.25 s 必须 Stale。
        const TmfInputState held = classifyTmfInput(
            observation, false, frame.header.sampleTime + milliseconds(100), milliseconds(200));
        EXPECT_EQ(held, TmfInputState::NoNewData);
        const TmfInputState heldStale = classifyTmfInput(
            observation, false, frame.header.sampleTime + milliseconds(250), milliseconds(200));
        EXPECT_EQ(heldStale, TmfInputState::Stale);
    }
}

// ---------------------------------------------------------------------------
// ForwardGuard: 与旧 project 的走廊最近距离/点数对照。
// 新配置使用旧制动模型参数（brakingDecelerationMps2=3.6）以便在共同语义上比较；
// 新默认 0.3 m/s^2 及 coverage/未知区 fail-closed 是文档记录的有意差异（MIGRATION.md G-01/F-17）。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, ForwardGuardProjectionMatchesOldGolden) {
    const std::map<int, GeometryMeta> meta = loadGeometryMeta();
    const CsvTable table = readCsv("guard_projection_cases.csv");
    ASSERT_FALSE(table.rows.empty());
    const std::size_t caseColumn = columnIndex(table, "case");
    const std::size_t zonesColumn = columnIndex(table, "zones");
    const std::size_t dockingColumn = columnIndex(table, "docking");
    const std::size_t targetSetColumn = columnIndex(table, "target_set");
    const std::size_t targetXColumn = columnIndex(table, "target_x");
    const std::size_t targetYColumn = columnIndex(table, "target_y");
    const std::size_t yawColumn = columnIndex(table, "yaw");
    const std::size_t posXColumn = columnIndex(table, "pos_x");
    const std::size_t posYColumn = columnIndex(table, "pos_y");
    const std::size_t speedColumn = columnIndex(table, "speed");
    const std::size_t rowColumn = columnIndex(table, "obs_row");
    const std::size_t colColumn = columnIndex(table, "obs_col");
    const std::size_t depthColumn = columnIndex(table, "obs_depth_m");
    const std::size_t noReturnColumn = columnIndex(table, "no_return");
    const std::size_t oldLaneColumn = columnIndex(table, "old_lane_count");
    const std::size_t oldNearestColumn = columnIndex(table, "old_nearest");
    const std::size_t oldDecisionColumn = columnIndex(table, "old_decision");
    const std::size_t newLaneColumn = columnIndex(table, "new_expect_lane_count");
    const std::size_t newNearestColumn = columnIndex(table, "new_expect_nearest");
    const std::size_t newStatusColumn = columnIndex(table, "new_expect_status");
    const std::size_t newReasonColumn = columnIndex(table, "new_expect_reason");
    const std::size_t classificationColumn = columnIndex(table, "classification");

    config::ForwardGuardConfig guardConfig;
    guardConfig.brakingDecelerationMps2 = 3.6;  // 旧 project/Avoidance 的速度路径假设
    for (const auto& row : table.rows) {
        SCOPED_TRACE("guard case " + field(row, caseColumn));
        const std::uint8_t zones = static_cast<std::uint8_t>(std::stoi(field(row, zonesColumn)));
        ASSERT_TRUE(meta.count(zones) == 1u);
        const config::TmfConfig tmfConfig = makeTmfConfig(zones);
        TmfRawFrame frame;
        frame.header.valid = true;
        frame.header.sampleTime = at(1.0);
        frame.zonesPerSide = zones;
        frame.encoding = TmfEncoding::AxialMeters;
        frame.sourceKind = TmfSourceKind::Replay;
        frame.encodedValues.assign(static_cast<std::size_t>(zones) * zones, 0.0f);
        const std::size_t obsRow = static_cast<std::size_t>(std::stoul(field(row, rowColumn)));
        const std::size_t obsCol = static_cast<std::size_t>(std::stoul(field(row, colColumn)));
        ASSERT_LT(obsRow * zones + obsCol, frame.encodedValues.size());
        frame.encodedValues[obsRow * zones + obsCol] = static_cast<float>(numberField(row, depthColumn));
        frame.zoneValidMask.assign(frame.encodedValues.size(), 1);
        frame.noReturnConfirmed = bitField(row, noReturnColumn);
        const Tmf8829Processor processor(tmfConfig);
        const TmfObservation observation = processor.process(frame);

        const Tmf8829Geometry geometry(tmfConfig, meta.at(zones).offset);
        const ForwardGuard guard(guardConfig, geometry, milliseconds(200));

        NavigationState navigation;
        navigation.header.valid = true;
        navigation.header.sampleTime = at(1.0);
        navigation.positionEnuM = Vec3{numberField(row, posXColumn), numberField(row, posYColumn), 0.5};
        navigation.velocityEnuMps = Vec3{numberField(row, speedColumn), 0.0, 0.0};
        navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
        navigation.yawEnuRad = numberField(row, yawColumn);
        VehicleTelemetry telemetry;
        telemetry.header.valid = false;
        telemetry.header.sampleTime = at(1.0);
        telemetry.attitudeBodyFluToWorldEnu = Quaternion::Identity();
        MissionReference reference;
        if (bitField(row, targetSetColumn)) {
            reference.header.valid = true;
            reference.header.sampleTime = at(1.0);
            reference.targetPositionEnuM =
                Vec3{numberField(row, targetXColumn), numberField(row, targetYColumn), 0.5};
        }
        reference.docking = bitField(row, dockingColumn);
        const ForwardGuardResult result = guard.evaluate(observation, navigation, telemetry, reference, at(1.0), true);

        const int expectedNewLane = std::stoi(field(row, newLaneColumn));
        EXPECT_EQ(result.lanePointCount, static_cast<std::size_t>(expectedNewLane));
        const std::string expectedNewNearest = field(row, newNearestColumn);
        if (expectedNewNearest.empty()) {
            EXPECT_FALSE(result.nearestLaneDistanceM.has_value());
        } else {
            ASSERT_TRUE(result.nearestLaneDistanceM.has_value());
            EXPECT_NEAR(*result.nearestLaneDistanceM, std::stod(expectedNewNearest), kMetersTolerance);
            if (field(row, classificationColumn) == "parity") {
                EXPECT_NEAR(numberField(row, oldNearestColumn), *result.nearestLaneDistanceM, kMetersTolerance);
            }
        }
        EXPECT_EQ(std::string(toString(result.status)), field(row, newStatusColumn));
        EXPECT_EQ(result.reason, field(row, newReasonColumn));

        if (field(row, classificationColumn) == "parity") {
            EXPECT_EQ(result.lanePointCount, static_cast<std::size_t>(std::stoi(field(row, oldLaneColumn))));
            const std::string oldDecision = field(row, oldDecisionColumn);
            const std::string expectedStatus = oldDecision == "obstacle" ? "obstacle" : "clear";
            EXPECT_EQ(std::string(toString(result.status)), expectedStatus);
        } else {
            // 预期差异（G-01）：旧 project 把未确认的 0 区忽略并给出 lane；新 Guard 在覆盖面不足时
            // 必须返回 InvalidData，不能给出 Clear/Obstacle。
            EXPECT_EQ(field(row, oldDecisionColumn), "obstacle");
            EXPECT_EQ(std::string(toString(result.status)), "invalid_data");
        }
    }
}

// ---------------------------------------------------------------------------
// VelocityGuidance -> VelocityController 对照：旧 observe 10 样本对齐 + calculate 100 步等。
// ---------------------------------------------------------------------------
struct VelocityScenario {
    double offsetRad{0.0};
    bool feedforward{false};
    double yawRad{0.0};
};

TEST(MigrationParityTest, VelocityControllerMatchesOldGolden) {
    const CsvTable scenarios = readCsv("velocity_scenarios.csv");
    const CsvTable steps = readCsv("velocity_steps.csv");
    ASSERT_FALSE(scenarios.rows.empty());
    ASSERT_FALSE(steps.rows.empty());
    const std::size_t scenarioNameColumn = columnIndex(scenarios, "scenario");
    const std::size_t offsetColumn = columnIndex(scenarios, "offset_rad");
    const std::size_t feedforwardColumn = columnIndex(scenarios, "acceleration_feedforward");
    const std::size_t yawColumn = columnIndex(scenarios, "yaw_rad");
    std::map<std::string, VelocityScenario> scenarioMap;
    std::vector<std::string> scenarioOrder;
    for (const auto& row : scenarios.rows) {
        VelocityScenario scenario;
        scenario.offsetRad = numberField(row, offsetColumn);
        scenario.feedforward = bitField(row, feedforwardColumn);
        scenario.yawRad = numberField(row, yawColumn);
        scenarioMap[field(row, scenarioNameColumn)] = scenario;
        scenarioOrder.push_back(field(row, scenarioNameColumn));
    }

    const std::size_t stepScenario = columnIndex(steps, "scenario");
    const std::size_t stepNow = columnIndex(steps, "now");
    const std::size_t dpX = columnIndex(steps, "dp_x");
    const std::size_t dpY = columnIndex(steps, "dp_y");
    const std::size_t dpZ = columnIndex(steps, "dp_z");
    const std::size_t dvX = columnIndex(steps, "dv_x");
    const std::size_t dvY = columnIndex(steps, "dv_y");
    const std::size_t dvZ = columnIndex(steps, "dv_z");
    const std::size_t daX = columnIndex(steps, "da_x");
    const std::size_t daY = columnIndex(steps, "da_y");
    const std::size_t daZ = columnIndex(steps, "da_z");
    const std::size_t posX = columnIndex(steps, "pos_x");
    const std::size_t posY = columnIndex(steps, "pos_y");
    const std::size_t posZ = columnIndex(steps, "pos_z");
    const std::size_t velX = columnIndex(steps, "vel_x");
    const std::size_t velY = columnIndex(steps, "vel_y");
    const std::size_t velZ = columnIndex(steps, "vel_z");
    const std::size_t qx = columnIndex(steps, "qx");
    const std::size_t qy = columnIndex(steps, "qy");
    const std::size_t qz = columnIndex(steps, "qz");
    const std::size_t qw = columnIndex(steps, "qw");
    const std::size_t validColumn = columnIndex(steps, "valid");
    const std::size_t reasonColumn = columnIndex(steps, "reason");
    const std::size_t outVx = columnIndex(steps, "vx");
    const std::size_t outVy = columnIndex(steps, "vy");
    const std::size_t outVz = columnIndex(steps, "vz");
    const std::size_t outAx = columnIndex(steps, "ax");
    const std::size_t outAy = columnIndex(steps, "ay");
    const std::size_t outAz = columnIndex(steps, "az");
    const std::size_t outYaw = columnIndex(steps, "yaw");

    std::map<std::string, VelocityController> controllers;
    std::set<std::string> aligned;
    for (const auto& row : steps.rows) {
        const std::string name = field(row, stepScenario);
        ASSERT_TRUE(scenarioMap.count(name) == 1u) << name;
        const VelocityScenario& scenario = scenarioMap.at(name);
        if (!controllers.count(name)) {
            config::VelocityControllerConfig config;
            config.accelerationFeedforward = scenario.feedforward;
            controllers.emplace(name, VelocityController(config));
        }
        VelocityController& controller = controllers.at(name);
        if (!aligned.count(name)) {
            for (int i = 0; i < 10; ++i) {
                const double stamp = 0.8 + 0.02 * i;
                NavigationState navigation;
                navigation.header.valid = true;
                navigation.header.sampleTime = at(stamp);
                navigation.positionEnuM = Vec3::Zero();
                navigation.velocityEnuMps = Vec3::Zero();
                navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
                VehicleTelemetry telemetry;
                telemetry.header.valid = true;
                telemetry.header.sampleTime = at(stamp);
                telemetry.attitudeBodyFluToWorldEnu = rotationFromYaw(scenario.offsetRad);
                telemetry.armed = false;
                telemetry.linkConnected = true;
                const Status status = controller.observe(navigation, telemetry, at(stamp));
                ASSERT_TRUE(status.isOk()) << name << " i=" << i << " " << status.message();
            }
            ASSERT_TRUE(controller.alignmentReady()) << name;
            ASSERT_TRUE(controller.alignmentOffsetRad().has_value()) << name;
            EXPECT_NEAR(*controller.alignmentOffsetRad(), scenario.offsetRad, kControlTolerance) << name;
            aligned.insert(name);
        }

        const double now = numberField(row, stepNow);
        MissionReference desired;
        desired.header.valid = true;
        desired.header.sampleTime = at(now);
        desired.targetPositionEnuM = Vec3{numberField(row, dpX), numberField(row, dpY), numberField(row, dpZ)};
        desired.targetVelocityEnuMps = Vec3{numberField(row, dvX), numberField(row, dvY), numberField(row, dvZ)};
        desired.targetAccelerationEnuMps2 = Vec3{numberField(row, daX), numberField(row, daY), numberField(row, daZ)};
        desired.yawEnuRad = scenario.yawRad;
        desired.yawRateRadps = 0.0;
        desired.yawRequired = true;
        desired.maxCommandSpeedMps = 0.0;
        desired.docking = false;
        NavigationState navigation;
        navigation.header.valid = true;
        navigation.header.sampleTime = at(now);
        navigation.positionEnuM = Vec3{numberField(row, posX), numberField(row, posY), numberField(row, posZ)};
        navigation.velocityEnuMps = Vec3{numberField(row, velX), numberField(row, velY), numberField(row, velZ)};
        navigation.attitudeBodyFluToWorldEnu =
            Quaternion{numberField(row, qw), numberField(row, qx), numberField(row, qy), numberField(row, qz)};
        navigation.attitudeBodyFluToWorldEnu.normalize();
        VehicleTelemetry telemetry;
        telemetry.header.valid = true;
        telemetry.header.sampleTime = at(now);
        telemetry.attitudeBodyFluToWorldEnu = rotationFromYaw(scenario.offsetRad);
        telemetry.linkConnected = true;

        const VelocityCommandResult result =
            controller.compute(desired, navigation, telemetry, at(now), 5, 7, seconds(0.1));
        const bool expectedValid = bitField(row, validColumn);
        SCOPED_TRACE(name + " step " + field(row, 1));
        EXPECT_EQ(result.valid, expectedValid);
        if (!expectedValid) {
            EXPECT_EQ(result.reason, field(row, reasonColumn));
            continue;
        }
        EXPECT_TRUE(result.reason.empty());
        EXPECT_NEAR(result.command.velocityEnuMps.x(), numberField(row, outVx), kControlTolerance);
        EXPECT_NEAR(result.command.velocityEnuMps.y(), numberField(row, outVy), kControlTolerance);
        EXPECT_NEAR(result.command.velocityEnuMps.z(), numberField(row, outVz), kControlTolerance);
        EXPECT_NEAR(result.command.accelerationEnuMps2.x(), numberField(row, outAx), kControlTolerance);
        EXPECT_NEAR(result.command.accelerationEnuMps2.y(), numberField(row, outAy), kControlTolerance);
        EXPECT_NEAR(result.command.accelerationEnuMps2.z(), numberField(row, outAz), kControlTolerance);
        EXPECT_NEAR(result.command.yawEnuRad, numberField(row, outYaw), kYawTolerance);
    }
}

TEST(MigrationParityTest, MavrosMapperMatchesOldVelocityToNedGolden) {
    const CsvTable table = readCsv("velocity_mapper_cases.csv");
    ASSERT_FALSE(table.rows.empty());
    const std::size_t caseColumn = columnIndex(table, "case");
    const std::size_t offsetColumn = columnIndex(table, "offset");
    const std::size_t vxColumn = columnIndex(table, "vx");
    const std::size_t vyColumn = columnIndex(table, "vy");
    const std::size_t vzColumn = columnIndex(table, "vz");
    const std::size_t axColumn = columnIndex(table, "ax");
    const std::size_t ayColumn = columnIndex(table, "ay");
    const std::size_t azColumn = columnIndex(table, "az");
    const std::size_t yawColumn = columnIndex(table, "yaw");
    const std::size_t sequenceColumn = columnIndex(table, "sequence");
    const std::size_t sessionColumn = columnIndex(table, "session");
    const std::size_t maskColumn = columnIndex(table, "mask");
    const std::size_t expVx = columnIndex(table, "exp_vx");
    const std::size_t expVy = columnIndex(table, "exp_vy");
    const std::size_t expVz = columnIndex(table, "exp_vz");
    const std::size_t expAx = columnIndex(table, "exp_ax");
    const std::size_t expAy = columnIndex(table, "exp_ay");
    const std::size_t expAz = columnIndex(table, "exp_az");
    const std::size_t expYaw = columnIndex(table, "exp_yaw");
    for (const auto& row : table.rows) {
        SCOPED_TRACE("mapper case " + field(row, caseColumn));
        VelocityCommand command;
        command.header.valid = true;
        command.header.sequence = static_cast<std::uint64_t>(std::stoull(field(row, sequenceColumn)));
        command.header.sessionId = static_cast<std::uint64_t>(std::stoull(field(row, sessionColumn)));
        command.velocityEnuMps = Vec3{numberField(row, vxColumn), numberField(row, vyColumn), numberField(row, vzColumn)};
        command.accelerationEnuMps2 = Vec3{numberField(row, axColumn), numberField(row, ayColumn), numberField(row, azColumn)};
        command.yawEnuRad = numberField(row, yawColumn);
        const MavrosVelocitySetpoint wire = velocityCommandToMavrosSetpoint(command, numberField(row, offsetColumn));
        EXPECT_NEAR(wire.velocityNedMps.x(), numberField(row, expVx), kControlTolerance);
        EXPECT_NEAR(wire.velocityNedMps.y(), numberField(row, expVy), kControlTolerance);
        EXPECT_NEAR(wire.velocityNedMps.z(), numberField(row, expVz), kControlTolerance);
        EXPECT_NEAR(wire.accelerationNedMps2.x(), numberField(row, expAx), kControlTolerance);
        EXPECT_NEAR(wire.accelerationNedMps2.y(), numberField(row, expAy), kControlTolerance);
        EXPECT_NEAR(wire.accelerationNedMps2.z(), numberField(row, expAz), kControlTolerance);
        EXPECT_NEAR(wire.yawNedRad, numberField(row, expYaw), kYawTolerance);
        EXPECT_EQ(wire.typeMask, static_cast<std::uint16_t>(std::stoi(field(row, maskColumn))));
        EXPECT_EQ(wire.sequence, command.header.sequence);
        EXPECT_EQ(wire.sessionId, command.header.sessionId);
        EXPECT_NEAR(wire.yawRateNedRadps, 0.0, 0.0);
    }
}

// ---------------------------------------------------------------------------
// FlightSession: 旧 rmuc2027_session.py 的公开状态机方法逐操作对照。
// 旧 begin 辅助等价于 _begin：checkStamp 后推进 lastStamp 再 observeControl。
// 新实现额外提供 header.valid/未来时间戳/epoch 校验；本组输入均为合法 header 且 epoch=0。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, FlightSessionMatchesOldSequenceGolden) {
    const CsvTable table = readCsv("session_sequences.csv");
    ASSERT_FALSE(table.rows.empty());
    const std::size_t scenarioColumn = columnIndex(table, "scenario");
    const std::size_t opColumn = columnIndex(table, "op");
    const std::size_t aColumn = columnIndex(table, "a");
    const std::size_t bColumn = columnIndex(table, "b");
    const std::size_t cColumn = columnIndex(table, "c");
    const std::size_t dColumn = columnIndex(table, "d");
    const std::size_t eColumn = columnIndex(table, "e");
    const std::size_t okColumn = columnIndex(table, "ok");
    const std::size_t stateColumn = columnIndex(table, "state");
    const std::size_t phaseColumn = columnIndex(table, "phase");
    const std::size_t reasonColumn = columnIndex(table, "reason");
    const std::size_t stoppedColumn = columnIndex(table, "stopped");
    const std::size_t activeColumn = columnIndex(table, "active");

    std::string currentScenario;
    FlightSession session;
    for (const auto& row : table.rows) {
        const std::string scenario = field(row, scenarioColumn);
        if (scenario != currentScenario) {
            currentScenario = scenario;
            session = FlightSession();
        }
        const std::string op = field(row, opColumn);
        SCOPED_TRACE(scenario + " step " + field(row, 1) + " op=" + op);
        const bool oldOk = bitField(row, okColumn);
        if (op == "begin") {
            VehicleTelemetry telemetry;
            telemetry.header.valid = true;
            telemetry.header.sampleTime = at(std::stod(field(row, aColumn)));
            telemetry.header.epoch = 0;
            telemetry.armed = std::stoi(field(row, bColumn)) != 0;
            telemetry.offboard = std::stoi(field(row, cColumn)) != 0;
            telemetry.landedKnown = std::stoi(field(row, dColumn)) != 0;
            telemetry.landed = std::stoi(field(row, eColumn)) != 0;
            telemetry.linkConnected = true;
            const bool accepted = session.begin(telemetry);
            if (!oldOk) {
                EXPECT_FALSE(accepted);
            }
        } else if (op == "control") {
            session.observeControl(
                std::stoi(field(row, aColumn)) != 0, std::stoi(field(row, bColumn)) != 0,
                std::stoi(field(row, cColumn)) != 0, std::stoi(field(row, dColumn)) != 0);
        } else if (op == "task") {
            session.taskPhase(
                field(row, aColumn), std::stoi(field(row, bColumn)) != 0,
                std::stoi(field(row, cColumn)) != 0);
        } else if (op == "track") {
            session.trackPhase(field(row, aColumn), field(row, bColumn));
        } else if (op == "fail") {
            session.fail(field(row, aColumn));
        } else if (op == "check") {
            const bool accepted = session.checkStamp(
                at(std::stod(field(row, aColumn))), static_cast<std::uint64_t>(std::stoull(field(row, bColumn))));
            EXPECT_EQ(accepted, oldOk);
        } else {
            FAIL() << "unknown op " << op;
        }
        EXPECT_EQ(std::string(toString(session.state())), field(row, stateColumn));
        EXPECT_EQ(session.phase(), field(row, phaseColumn));
        const std::string expectedReason = field(row, reasonColumn) == "-" ? "" : field(row, reasonColumn);
        EXPECT_EQ(session.reason(), expectedReason);
        EXPECT_EQ(session.stopped(), bitField(row, stoppedColumn));
        EXPECT_EQ(session.active(), bitField(row, activeColumn));
    }
}

// ---------------------------------------------------------------------------
// A1 PathTiming: A1 的 onboard/navigation/trajectory 在生成金样后出现，直接读取旧 path_timing 金样比较。
// 旧 retimeDock 对非递增时间返回 None；新 PathSamples::validate 将其视为非法输入并抛 TrajectoryError，
// 属更严格的输入契约（本测试显式验证该预期差异，不要求返回值相同）。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, PathTimingMatchesOldGolden) {
    YAML::Node root;
    ASSERT_NO_THROW(root = YAML::LoadFile((parityDir() / "path_timing_golden.json").string()));
    const YAML::Node& cases = root["cases"];
    ASSERT_TRUE(cases.IsMap());

    {
        const navigation::PathSamples input = pathFromNode(cases["retimeDock_high_speed"]["input"]);
        std::optional<navigation::PathSamples> output;
        ASSERT_NO_THROW(output = navigation::retimeDock(input));
        ASSERT_TRUE(output.has_value());
        expectPathNear(*output, cases["retimeDock_high_speed"]["output"], 1e-9, "retimeDock_high_speed");
    }
    {
        const navigation::PathSamples input = pathFromNode(cases["retimeDock_already_slow"]["input"]);
        std::optional<navigation::PathSamples> output;
        ASSERT_NO_THROW(output = navigation::retimeDock(input));
        ASSERT_TRUE(output.has_value());
        expectPathNear(*output, cases["retimeDock_already_slow"]["output"], 1e-9, "retimeDock_already_slow");
    }
    {
        const navigation::PathSamples input = pathFromNode(cases["retimeDock_bad_time"]["input"], false);
        EXPECT_THROW((void)navigation::retimeDock(input), navigation::TrajectoryError);
    }
    {
        const navigation::PathSamples input = pathFromNode(cases["retimeTurn_demand_above_3p5"]["input"]);
        std::optional<navigation::PathSamples> output;
        ASSERT_NO_THROW(output = navigation::retimeTurn(input));
        ASSERT_TRUE(output.has_value());
        expectPathNear(*output, cases["retimeTurn_demand_above_3p5"]["output"], 1e-9,
                       "retimeTurn_demand_above_3p5");
    }
    {
        const navigation::PathSamples input = pathFromNode(cases["retimeTurn_unchanged"]["input"]);
        std::optional<navigation::PathSamples> output;
        ASSERT_NO_THROW(output = navigation::retimeTurn(input));
        ASSERT_TRUE(output.has_value());
        expectPathNear(*output, cases["retimeTurn_unchanged"]["output"], 1e-9, "retimeTurn_unchanged");
    }
    {
        const YAML::Node& item = cases["cruiseMiddle_scaled"];
        const navigation::PathSamples input = pathFromNode(item["input"]);
        navigation::PathSamples output;
        ASSERT_NO_THROW(output = navigation::cruiseMiddle(input, item["input"]["vmax"].as<double>()));
        expectPathNear(output, item["output"], 1e-9, "cruiseMiddle_scaled");
    }
    {
        const YAML::Node& item = cases["cruiseMiddle_budget_blocks_all_factors"];
        const navigation::PathSamples input = pathFromNode(item["input"]);
        navigation::PathSamples output;
        ASSERT_NO_THROW(output = navigation::cruiseMiddle(input, item["input"]["vmax"].as<double>()));
        expectPathNear(output, item["output"], 1e-9, "cruiseMiddle_budget_blocks_all_factors");
    }
    {
        const YAML::Node& item = cases["legClock_lag"];
        const navigation::PathSamples input = pathFromNode(item["input"]["path"]);
        const std::vector<double> position = item["input"]["position"].as<std::vector<double>>();
        double output = 0.0;
        ASSERT_NO_THROW(output = navigation::legClock(
            input, item["input"]["age"].as<double>(), item["input"]["dt"].as<double>(),
            Vec2{position.at(0), position.at(1)}));
        EXPECT_NEAR(output, item["output"].as<double>(), 1e-9);
    }
    {
        const YAML::Node& item = cases["legClock_slow_returns_age"];
        const navigation::PathSamples input = pathFromNode(item["input"]["path"]);
        const std::vector<double> position = item["input"]["position"].as<std::vector<double>>();
        double output = 0.0;
        ASSERT_NO_THROW(output = navigation::legClock(
            input, item["input"]["age"].as<double>(), item["input"]["dt"].as<double>(),
            Vec2{position.at(0), position.at(1)}));
        EXPECT_NEAR(output, item["output"].as<double>(), 1e-9);
    }
    {
        const YAML::Node& item = cases["legClock_zero_dt_returns_age"];
        const navigation::PathSamples input = pathFromNode(item["input"]["path"]);
        const std::vector<double> position = item["input"]["position"].as<std::vector<double>>();
        double output = 0.0;
        ASSERT_NO_THROW(output = navigation::legClock(
            input, item["input"]["age"].as<double>(), item["input"]["dt"].as<double>(),
            Vec2{position.at(0), position.at(1)}));
        EXPECT_NEAR(output, item["output"].as<double>(), 1e-9);
    }
    {
        const YAML::Node& item = cases["abruptTurn_true"];
        EXPECT_EQ(navigation::abruptTurn(
            pathFromNode(item["input"]["current"]), pathFromNode(item["input"]["previous"]),
            item["input"]["age"].as<double>(), item["input"]["elapsed"].as<double>()),
            item["output"].as<bool>());
    }
    {
        const YAML::Node& item = cases["abruptTurn_false"];
        EXPECT_EQ(navigation::abruptTurn(
            pathFromNode(item["input"]["current"]), pathFromNode(item["input"]["previous"]),
            item["input"]["age"].as<double>(), item["input"]["elapsed"].as<double>()),
            item["output"].as<bool>());
    }
    {
        const YAML::Node& item = cases["obstacleSpeed"];
        EXPECT_NEAR(navigation::obstacleSpeed(item["input"]["tmfSize"].as<int>(), item["input"]["customBoxes"].as<bool>()),
                    item["value"].as<double>(), 1e-12);
    }
    {
        const YAML::Node& item = cases["obstacleSpeed_custom_capped"];
        EXPECT_NEAR(navigation::obstacleSpeed(item["input"]["tmfSize"].as<int>(), item["input"]["customBoxes"].as<bool>()),
                    item["value"].as<double>(), 1e-12);
    }
    {
        const YAML::Node& value = cases["modeLimit"]["value"];
        EXPECT_NEAR(navigation::modeLimit(16), value["16"].as<double>(), 1e-12);
        EXPECT_NEAR(navigation::modeLimit(32), value["32"].as<double>(), 1e-12);
    }
    {
        const YAML::Node& item = cases["samplePath"];
        const navigation::PathSamples input = pathFromNode(item["input"]["path"]);
        const Vec2 output = navigation::samplePath(input, item["input"]["t"].as<double>(), navigation::PathField::Position);
        const std::vector<double> expected = item["output"].as<std::vector<double>>();
        EXPECT_NEAR(output.x(), expected.at(0), 1e-12);
        EXPECT_NEAR(output.y(), expected.at(1), 1e-12);
    }
}

// ---------------------------------------------------------------------------
// A1 RoutePlan: 旧 loadPlan/readRoute 金样对照新解析 API。
// A1 只迁 27uc waypoint 子集；flat/observe/attack 等未迁字段由 A1 显式拒绝（文档记录）。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, RoutePlanParsingMatchesOldGolden) {
    YAML::Node root;
    ASSERT_NO_THROW(root = YAML::LoadFile((parityDir() / "route_waypoint_golden.json").string()));
    const YAML::Node& oldRead = root["readRoute_27uc"];
    ASSERT_EQ(oldRead.size(), 2u);
    const YAML::Node& mission = oldRead[1];
    navigation::RouteTask task;
    ASSERT_NO_THROW(task = navigation::parseRoutePackageJson(readTextFile("input_route_package_27uc.json")));
    EXPECT_EQ(task.terrain, oldRead[0].as<std::string>());
    EXPECT_EQ(task.name, mission["name"].as<std::string>());
    EXPECT_EQ(task.team, mission["team"].as<std::string>());
    EXPECT_EQ(static_cast<int>(task.tmfSize), mission["tmf_size"].as<int>());
    EXPECT_EQ(task.radarBoard, mission["radar_board"].as<bool>());
    EXPECT_EQ(std::string(navigation::toString(task.guidance)), mission["guidance"].as<std::string>());
    const YAML::Node& oldPoints = mission["points"];
    ASSERT_EQ(task.points.size(), oldPoints.size());
    for (std::size_t i = 0; i < task.points.size(); ++i) {
        EXPECT_NEAR(task.points[i].xM, oldPoints[i]["x"].as<double>(), kGeometryTolerance);
        EXPECT_NEAR(task.points[i].yM, oldPoints[i]["y"].as<double>(), kGeometryTolerance);
        EXPECT_NEAR(task.points[i].heightM, oldPoints[i]["h"].as<double>(), kGeometryTolerance);
        EXPECT_NEAR(task.points[i].speedMps, oldPoints[i]["speed"].as<double>(), kGeometryTolerance);
        EXPECT_NEAR(task.points[i].holdTimeS, oldPoints[i]["hold"].as<double>(), kGeometryTolerance);
        EXPECT_FALSE(task.points[i].yawDeg.has_value());
    }
    for (const std::string& name : {std::string("valid"), std::string("obstacle_flag")}) {
        SCOPED_TRACE("loadPlan " + name);
        const YAML::Node& oldResult = root["loadPlan"][name]["result"];
        navigation::WaypointPlan plan;
        ASSERT_NO_THROW(plan = navigation::parseWaypointPlanJson(readTextFile("input_loadPlan_" + name + ".json")));
        EXPECT_EQ(plan.name, oldResult["name"].as<std::string>());
        EXPECT_EQ(plan.faultIndex, oldResult["fault"].as<int>());
        EXPECT_NEAR(plan.gapS, oldResult["gap"].as<double>(), kGeometryTolerance);
        const YAML::Node& points = oldResult["points"];
        ASSERT_EQ(plan.points.size(), points.size());
        for (std::size_t i = 0; i < plan.points.size(); ++i) {
            EXPECT_NEAR(plan.points[i].xM, points[i]["x"].as<double>(), kGeometryTolerance);
            EXPECT_NEAR(plan.points[i].yM, points[i]["y"].as<double>(), kGeometryTolerance);
            EXPECT_NEAR(plan.points[i].heightM, points[i]["h"].as<double>(), kGeometryTolerance);
            EXPECT_NEAR(plan.points[i].speedMps, points[i]["speed"].as<double>(), kGeometryTolerance);
            EXPECT_NEAR(plan.points[i].holdTimeS, points[i]["hold"].as<double>(), kGeometryTolerance);
        }
        const YAML::Node obstacle = oldResult["obstacle"];
        const bool oldObstacle = obstacle && !obstacle.IsNull() ? obstacle.as<bool>() : false;
        EXPECT_EQ(plan.obstacle, oldObstacle);
    }
    // 旧 loadPlan 对 flat 任务不校验航点水平间距，故 flat_spacing_below_025 在旧金样中成功；
    // A1 parseWaypointPlanJson 统一应用完整校验（>=0.25 m），显式拒绝该输入。这是更严格的输入契约差异。
    for (const std::string& name : {std::string("missing_name"), std::string("bad_fault"),
                                    std::string("too_many_points"), std::string("flat_spacing_below_025")}) {
        SCOPED_TRACE("loadPlan error " + name);
        EXPECT_THROW((void)navigation::parseWaypointPlanJson(readTextFile("input_loadPlan_" + name + ".json")),
                     navigation::RouteError);
    }
}

// ---------------------------------------------------------------------------
// 旧 WaypointMission 核心状态机 → A1 TrajectoryReferencePlayer 映射对照。
//
// 可对照：目标位置/返航顺序/hold 时长/阶段顺序/状态/原因/docking/出航与返航限速。
// 不可直接对照（旧 guidance/leg 层，A1 README 已列为未迁）：
//  - 旧 slewYaw 角速率限制、turning 时 cap=0；新 player 直接给几何航向/阶段限速。
//  - 旧 home/align/descend/touch 的 cap 随 dockSpeed/阶段动态变化；新统一 landingSpeedMps。
//  - 旧 CAD 净空 planApproach/scanReturn/dockTurn/避障/重锁不在此层；本片用旧 golden 的进近点。
//  - 旧到达判据水平 .10/垂直 .06/速度 .16；新 3D .10/速度 .15，且无 yawRate。
//  - 旧 hold 嵌在 out；新显式 Hold 阶段。
// 坐标按旧语义：waypoint x/y 为 27UC 场地绝对 ENU，home 仅作为 home/landing 目标；
// 与 lead 修复后的 routePlanFromWaypointPlan(x,y,home.z+h) 一致。
// ---------------------------------------------------------------------------
struct LegacyWaypointLifecycle {
    navigation::RoutePlan route;
    Vec3 home{};
    Vec3 first{};
    Vec3 second{};
    Vec3 third{};
    Vec3 approach{};
    double homeYaw{0.0};
};

YAML::Node findGoldenSnapshot(const YAML::Node& root, const std::string& label) {
    for (const auto& snapshot : root["snapshots"]) {
        if (snapshot["label"].as<std::string>() == label) {
            return snapshot;
        }
    }
    ADD_FAILURE() << "missing golden snapshot: " << label;
    return YAML::Node();
}

Vec3 vec3AtZ(const YAML::Node& xyNode, double z) {
    const std::vector<double> xy = xyNode.as<std::vector<double>>();
    return Vec3{xy.at(0), xy.at(1), z};
}

LegacyWaypointLifecycle loadLegacyLifecycle() {
    YAML::Node root;
    try {
        root = YAML::LoadFile((parityDir() / "waypoint_mission_golden.json").string());
    } catch (const std::exception& error) {
        ADD_FAILURE() << "failed to load waypoint_mission_golden.json: " << error.what();
        return LegacyWaypointLifecycle{};
    }
    const YAML::Node takeoff = findGoldenSnapshot(root, "after_takeoff_tick_1.0");
    const YAML::Node homeSnapshot = findGoldenSnapshot(root, "after_waypoint_3_tick_10.0");
    const YAML::Node firstSnapshot = findGoldenSnapshot(root, "after_tick_3.5");
    const YAML::Node secondSnapshot = findGoldenSnapshot(root, "after_waypoint_1_tick_6.0");
    const YAML::Node thirdSnapshot = findGoldenSnapshot(root, "after_waypoint_2_tick_9.0");
    const YAML::Node approachSnapshot = findGoldenSnapshot(root, "back_entry_0_tick_13.0");
    const std::vector<double> homeXY = homeSnapshot["home"].as<std::vector<double>>();
    const double homeZ = takeoff["targetZ"].as<double>();
    LegacyWaypointLifecycle legacy;
    legacy.home = Vec3{homeXY.at(0), homeXY.at(1), homeZ};
    legacy.homeYaw = takeoff["reference"]["heading"].as<double>();
    legacy.first = vec3AtZ(firstSnapshot["goal"], firstSnapshot["targetZ"].as<double>());
    legacy.second = vec3AtZ(secondSnapshot["goal"], secondSnapshot["targetZ"].as<double>());
    legacy.third = vec3AtZ(thirdSnapshot["goal"], thirdSnapshot["targetZ"].as<double>());
    // 旧 golden 在 back_entry_0 时 reference.target 为进近点；进近高度在新 buildReturnLegs 取首航点高度。
    legacy.approach = vec3AtZ(approachSnapshot["reference"]["target"], legacy.first.z());

    const YAML::Node planPoints = root["plan"]["points"];
    legacy.route.name = root["plan"]["name"].as<std::string>();
    legacy.route.homePositionEnuM = legacy.home;
    legacy.route.homeYawEnuRad = legacy.homeYaw;
    legacy.route.positionToleranceM = 0.10;
    legacy.route.speedToleranceMps = 0.15;
    legacy.route.yawToleranceRad = 6.0 * kPi / 180.0;
    legacy.route.takeoffSpeedMps = planPoints[0]["speed"].as<double>();
    legacy.route.landingSpeedMps = 0.25;
    legacy.route.returnSpeedMps = 1.52;
    legacy.route.landAtEnd = true;
    legacy.route.returnMode = navigation::ReturnMode::ReverseWaypoints;
    const Vec3 targets[3] = {legacy.first, legacy.second, legacy.third};
    for (std::size_t i = 0; i < 3; ++i) {
        navigation::RouteWaypoint waypoint;
        waypoint.positionEnuM = targets[i];
        waypoint.yawEnuRad = std::nullopt;
        waypoint.speedMps = planPoints[i]["speed"].as<double>();
        waypoint.holdTimeS = planPoints[i]["hold"].as<double>();
        legacy.route.waypoints.push_back(waypoint);
    }
    legacy.route.approachPointEnuM = Vec2{legacy.approach.x(), legacy.approach.y()};
    return legacy;
}

NavigationState playerNavigation(const Vec3& position, double stamp, double yawEnuRad = 0.0) {
    NavigationState navigation;
    navigation.header.valid = true;
    navigation.header.sampleTime = at(stamp);
    navigation.positionEnuM = position;
    navigation.velocityEnuMps = Vec3::Zero();
    navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
    navigation.yawEnuRad = yawEnuRad;
    return navigation;
}

VehicleTelemetry playerTelemetry(double stamp, bool armed, bool landedKnown = false, bool landed = false) {
    VehicleTelemetry telemetry;
    telemetry.header.valid = true;
    telemetry.header.sampleTime = at(stamp);
    telemetry.armed = armed;
    telemetry.offboard = true;
    telemetry.landedKnown = landedKnown;
    telemetry.landed = landed;
    telemetry.linkConnected = true;
    return telemetry;
}

double courseYaw(const NavigationState& navigation, const Vec3& target) {
    return std::atan2(target.y() - navigation.positionEnuM.y(), target.x() - navigation.positionEnuM.x());
}

void expectPlayerReference(const MissionReference& reference, double stamp, std::uint64_t sequence,
                           const Vec3& targetPosition, double expectedYaw, double expectedMaxSpeed,
                           bool expectedDocking) {
    EXPECT_TRUE(reference.header.valid);
    EXPECT_EQ(reference.header.sampleTime.nanoseconds(), at(stamp).nanoseconds());
    EXPECT_EQ(reference.header.receiveTime.nanoseconds(), at(stamp).nanoseconds());
    EXPECT_EQ(reference.header.publishTime.nanoseconds(), at(stamp).nanoseconds());
    EXPECT_EQ(reference.header.sequence, sequence);
    EXPECT_NEAR(reference.targetPositionEnuM.x(), targetPosition.x(), 1e-9);
    EXPECT_NEAR(reference.targetPositionEnuM.y(), targetPosition.y(), 1e-9);
    EXPECT_TRUE(reference.targetVelocityEnuMps.isZero(0.0));
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.isZero(0.0));
    EXPECT_TRUE(reference.yawRequired);
    EXPECT_NEAR(wrapAngleRad(reference.yawEnuRad - expectedYaw), 0.0, 1e-9);
    EXPECT_NEAR(reference.maxCommandSpeedMps, expectedMaxSpeed, 1e-12);
    EXPECT_EQ(reference.docking, expectedDocking);
    EXPECT_NEAR(reference.yawRateRadps, 0.0, 0.0);
}

void expectInvalidPlayerReference(const MissionReference& reference) {
    EXPECT_FALSE(reference.header.valid);
    EXPECT_TRUE(reference.targetPositionEnuM.allFinite());
    EXPECT_TRUE(reference.targetVelocityEnuMps.allFinite());
    EXPECT_TRUE(reference.targetAccelerationEnuMps2.allFinite());
    EXPECT_TRUE(std::isfinite(reference.yawEnuRad));
}

void expectOldGoldenTarget(const YAML::Node& root, const std::string& label, bool useReferenceTarget,
                           const Vec3& actual) {
    const YAML::Node snapshot = findGoldenSnapshot(root, label);
    const YAML::Node target = useReferenceTarget ? snapshot["reference"]["target"] : snapshot["goal"];
    const std::vector<double> xy = target.as<std::vector<double>>();
    EXPECT_NEAR(actual.x(), xy.at(0), 1e-9) << label;
    EXPECT_NEAR(actual.y(), xy.at(1), 1e-9) << label;
}

// 旧 golden 核心航次：起飞(out index0)→wp0→wp1→wp2(hold .5)→逆序返航→进近→home/降落→接地上锁。
TEST(MigrationParityTest, WaypointMissionLifecycleMappedToPlayerGolden) {
    YAML::Node root;
    ASSERT_NO_THROW(root = YAML::LoadFile((parityDir() / "waypoint_mission_golden.json").string()));
    const LegacyWaypointLifecycle legacy = loadLegacyLifecycle();
    ASSERT_EQ(legacy.route.waypoints.size(), 3u);
    navigation::TrajectoryReferencePlayer player(legacy.route);
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Idle);
    player.begin(at(0.0));
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Active);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    EXPECT_EQ(player.reason(), "mission_started");
    EXPECT_EQ(player.referenceSequence(), 0u);

    // 旧 after_tick_3.5: stage=out index0 target p0；旧 cap=0 是 turning/slew 抑制，新 Takeoff cap=首点速度。
    const NavigationState navHome = playerNavigation(legacy.home, 0.0);
    MissionReference reference = player.update(at(0.0), navHome, playerTelemetry(0.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.0, 1, legacy.first, courseYaw(navHome, legacy.first),
                          legacy.route.takeoffSpeedMps, false);
    expectOldGoldenTarget(root, "after_tick_3.5", false, reference.targetPositionEnuM);
    EXPECT_NEAR(findGoldenSnapshot(root, "after_tick_3.5")["reference"]["cap"].as<double>(), 0.0, 1e-12);
    EXPECT_NEAR(findGoldenSnapshot(root, "after_tick_3.5")["reference"]["heading"].as<double>(),
                legacy.homeYaw, 1e-12);  // 旧 slew 尚未转向；新 yaw 为几何指向 p0。

    // 旧 after_waypoint_1_tick_6.0: 到达 p0 后 target p1。
    const NavigationState navP0 = playerNavigation(legacy.first, 6.0);
    reference = player.update(at(6.0), navP0, playerTelemetry(6.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Transit);
    EXPECT_EQ(player.reason(), "transit");
    EXPECT_EQ(player.waypointIndex(), 1u);
    expectPlayerReference(reference, 6.0, 2, legacy.second, courseYaw(navP0, legacy.second),
                          legacy.route.waypoints[1].speedMps, false);
    expectOldGoldenTarget(root, "after_waypoint_1_tick_6.0", false, reference.targetPositionEnuM);

    // 旧 after_waypoint_2_tick_9.0: target p2。
    const NavigationState navP1 = playerNavigation(legacy.second, 9.0);
    reference = player.update(at(9.0), navP1, playerTelemetry(9.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Transit);
    EXPECT_EQ(player.waypointIndex(), 2u);
    expectPlayerReference(reference, 9.0, 3, legacy.third, courseYaw(navP1, legacy.third),
                          legacy.route.waypoints[2].speedMps, false);
    expectOldGoldenTarget(root, "after_waypoint_2_tick_9.0", false, reference.targetPositionEnuM);

    // 旧 after_waypoint_3_tick_10.0: 到达 p2，hold=.5 开始（旧嵌在 out，新显式 Hold）。
    const NavigationState navP2 = playerNavigation(legacy.third, 10.0);
    const double courseSecondToThird = std::atan2(legacy.third.y() - legacy.second.y(),
                                                  legacy.third.x() - legacy.second.x());
    reference = player.update(at(10.0), navP2, playerTelemetry(10.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Hold);
    EXPECT_EQ(player.reason(), "hold");
    expectPlayerReference(reference, 10.0, 4, legacy.third, courseSecondToThird,
                          legacy.route.waypoints[2].speedMps, false);
    expectOldGoldenTarget(root, "after_waypoint_3_tick_10.0", false, reference.targetPositionEnuM);

    // Hold 未满 .5 s 仍在 Hold；旧 golden 在 10.51 才 wp_reached/wp_return。
    reference = player.update(at(10.49), navP2, playerTelemetry(10.49, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Hold);
    expectPlayerReference(reference, 10.49, 5, legacy.third, courseSecondToThird,
                          legacy.route.waypoints[2].speedMps, false);

    // 旧 after_waypoint_3_resume_tick_10.51: 进入返航，target p1，返回段速度=min(1.52,p2.speed=.9)。
    reference = player.update(at(10.51), navP2, playerTelemetry(10.51, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Return);
    EXPECT_TRUE(player.returning());
    EXPECT_EQ(player.reason(), "return");
    expectPlayerReference(reference, 10.51, 6, legacy.second,
                          std::atan2(legacy.second.y() - legacy.third.y(), legacy.second.x() - legacy.third.x()),
                          std::min(1.52, legacy.route.waypoints[2].speedMps), false);
    expectOldGoldenTarget(root, "after_waypoint_3_resume_tick_10.51", false, reference.targetPositionEnuM);

    // 旧 back_entry_1_tick_11.0: 到达 p1 后 target p0，返回速度=min(1.52,p1.speed=1.1)。
    const NavigationState navReturnP1 = playerNavigation(legacy.second, 11.0);
    reference = player.update(at(11.0), navReturnP1, playerTelemetry(11.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Return);
    EXPECT_EQ(player.returnIndex(), 1u);
    expectPlayerReference(reference, 11.0, 7, legacy.first, courseYaw(navReturnP1, legacy.first),
                          std::min(1.52, legacy.route.waypoints[1].speedMps), false);
    expectOldGoldenTarget(root, "back_entry_1_tick_11.0", false, reference.targetPositionEnuM);

    // 旧 back_entry_0_tick_13.0: 到达 p0 后进入 home 段，reference.target=进近点（旧 heading 为 command/course，新给 homeYaw）。
    const NavigationState navReturnP0 = playerNavigation(legacy.first, 13.0);
    reference = player.update(at(13.0), navReturnP0, playerTelemetry(13.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Return);
    EXPECT_FALSE(player.docking());
    expectPlayerReference(reference, 13.0, 8, legacy.approach, legacy.homeYaw,
                          std::min(1.52, 0.46), false);
    expectOldGoldenTarget(root, "back_entry_0_tick_13.0", true, reference.targetPositionEnuM);
    EXPECT_NEAR(findGoldenSnapshot(root, "back_entry_0_tick_13.0")["reference"]["heading"].as<double>(), 2.281314490192345,
                1e-12);  // 旧 heading 为上一段 commandYaw；新进近段显式 homeYaw，差异已记录。

    // 旧 approach_tick_15.0: 到达进近点后 finalLeg=true，reference.target=home。
    const NavigationState navApproach = playerNavigation(legacy.approach, 15.0);
    reference = player.update(at(15.0), navApproach, playerTelemetry(15.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Landing);
    EXPECT_TRUE(player.docking());
    EXPECT_EQ(player.reason(), "landing");
    expectPlayerReference(reference, 15.0, 9, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    expectOldGoldenTarget(root, "approach_tick_15.0", true, reference.targetPositionEnuM);

    // 旧 home_tick_17.0/align/descend/touch 均映射到新 Landing；旧 reference.target 始终 home。
    const NavigationState navHome17 = playerNavigation(legacy.home, 17.0);
    reference = player.update(at(17.0), navHome17, playerTelemetry(17.0, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Landing);
    expectPlayerReference(reference, 17.0, 10, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    expectOldGoldenTarget(root, "home_tick_17.0", true, reference.targetPositionEnuM);
    EXPECT_NEAR(findGoldenSnapshot(root, "home_tick_17.0")["reference"]["cap"].as<double>(), 0.32, 1e-12);  // 旧 align 段 dockSpeed=0.32；新 Landing 统一 .25，差异已记录。
    EXPECT_NEAR(findGoldenSnapshot(root, "touch_tick_20.4")["reference"]["cap"].as<double>(), 1.1, 1e-12);

    // 旧 touch_tick_20.4 后 stage=cut；新在接地上锁回读到达时由 Landing 转 WaitDisarm。
    const NavigationState navHome204 = playerNavigation(legacy.home, 20.4);
    reference = player.update(at(20.4), navHome204, playerTelemetry(20.4, true, true, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::WaitDisarm);
    EXPECT_TRUE(player.docking());
    EXPECT_EQ(player.reason(), "wait_disarm");
    expectPlayerReference(reference, 20.4, 11, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    expectOldGoldenTarget(root, "touch_tick_20.4", true, reference.targetPositionEnuM);

    // 旧 cut_tick_21.0: 仍为 cut/WaitDisarm。
    reference = player.update(at(21.0), navHome204, playerTelemetry(21.0, true, true, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 21.0, 12, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    expectOldGoldenTarget(root, "cut_tick_21.0", true, reference.targetPositionEnuM);

    // 旧 complete_tick_22.0: 已接地上锁 -> COMPLETE；新 Completed，终态返回无效参考。
    EXPECT_EQ(findGoldenSnapshot(root, "complete_tick_22.0")["stage"].as<std::string>(), "complete");
    reference = player.update(at(22.0), navHome204, playerTelemetry(22.0, false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Completed);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Completed);
    EXPECT_EQ(player.reason(), "completed");
    EXPECT_FALSE(player.docking());
    expectInvalidPlayerReference(reference);
    reference = player.update(at(23.0), navHome204, playerTelemetry(23.0, false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    expectInvalidPlayerReference(reference);
}

// guardBlocked：旧 Guard 通过 speedGuard=0/tofBrake 保持目标 p0 并把 cap 压到 0；新契约保持当前 nav 位置、
// 阶段限速不变（A1 README / MISSION 文档）。这是预期设计差异，用旧 golden 显式对照并验证新行为。
TEST(MigrationParityTest, WaypointPlayerGuardBlockedContractVersusOldGolden) {
    YAML::Node semantics;
    ASSERT_NO_THROW(semantics = YAML::LoadFile((parityDir() / "waypoint_semantics_golden.json").string()));
    const LegacyWaypointLifecycle legacy = loadLegacyLifecycle();
    const std::vector<double> oldTargetXY =
        semantics["guardBlocked"]["oldGuarded"]["target"].as<std::vector<double>>();
    const double oldUnblockedCap = semantics["guardBlocked"]["oldUnblocked"]["cap"].as<double>();
    const double oldGuardedCap = semantics["guardBlocked"]["oldGuarded"]["cap"].as<double>();
    EXPECT_NEAR(oldUnblockedCap, legacy.route.takeoffSpeedMps, 1e-12);
    EXPECT_NEAR(oldGuardedCap, 0.0, 1e-12);
    EXPECT_NEAR(oldTargetXY.at(0), legacy.first.x(), 1e-9);
    EXPECT_NEAR(oldTargetXY.at(1), legacy.first.y(), 1e-9);

    navigation::TrajectoryReferencePlayer player(legacy.route);
    player.begin(at(0.0));
    const Vec3 guardPosition{0.2, 2.0, legacy.home.z() + 0.3};
    const NavigationState guardNav = playerNavigation(guardPosition, 4.0);
    MissionReference reference = player.update(at(4.0), guardNav, playerTelemetry(4.0, true), true, true);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    EXPECT_TRUE(reference.header.valid);
    // 新：位置保持当前 nav；maxCommandSpeed 保持阶段定义；yaw 仍指阶段目标；docking=false。
    expectPlayerReference(reference, 4.0, 1, guardPosition, courseYaw(guardNav, legacy.first),
                          legacy.route.takeoffSpeedMps, false);
    const Vec2 oldTarget{oldTargetXY.at(0), oldTargetXY.at(1)};
    EXPECT_GT((reference.targetPositionEnuM.head<2>() - oldTarget).norm(), 0.5);
    EXPECT_NEAR(oldGuardedCap, 0.0, 1e-12);
    EXPECT_NEAR(reference.maxCommandSpeedMps, legacy.route.takeoffSpeedMps, 1e-12);

    // 解除 guard 后参考恢复为阶段目标 p0（不进行阶段推进）。
    reference = player.update(at(4.5), guardNav, playerTelemetry(4.5, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 4.5, 2, legacy.first, courseYaw(guardNav, legacy.first),
                          legacy.route.takeoffSpeedMps, false);

    // Landing/WaitDisarm 忽略 guardBlocked：目标始终 home，docking=true。
    navigation::TrajectoryReferencePlayer landingPlayer(legacy.route);
    landingPlayer.begin(at(0.0));
    landingPlayer.requestLand();
    reference = landingPlayer.update(at(0.0), guardNav, playerTelemetry(0.0, true), true, true);
    EXPECT_EQ(landingPlayer.phase(), navigation::TrajectoryPhase::Landing);
    EXPECT_TRUE(landingPlayer.docking());
    expectPlayerReference(reference, 0.0, 1, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
}

// sessionActive=false：旧 WaypointMission 无此参数（旧 FlightSession 闭锁后不调用 mission.step）；
// 新 player 契约是“冻结阶段/Hold/降落转换，但仍返回当前阶段有效参考”。按新契约验证并记录旧差异。
TEST(MigrationParityTest, WaypointPlayerSessionInactiveContract) {
    YAML::Node root;
    ASSERT_NO_THROW(root = YAML::LoadFile((parityDir() / "waypoint_mission_golden.json").string()));
    const LegacyWaypointLifecycle legacy = loadLegacyLifecycle();
    navigation::TrajectoryReferencePlayer player(legacy.route);
    player.begin(at(0.0));

    MissionReference reference = player.update(at(0.0), playerNavigation(legacy.home, 0.0),
                                              playerTelemetry(0.0, true), false, false);
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Active);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    expectPlayerReference(reference, 0.0, 1, legacy.first, courseYaw(playerNavigation(legacy.home, 0.0), legacy.first),
                          legacy.route.takeoffSpeedMps, false);

    // 旧 golden 在 t=6.0 已到达 wp1 并把 target 推进到 p2；新在 sessionActive=false 下不得推进。
    reference = player.update(at(6.0), playerNavigation(legacy.first, 6.0), playerTelemetry(6.0, true), false, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
    EXPECT_EQ(player.waypointIndex(), 0u);
    expectPlayerReference(reference, 6.0, 2, legacy.first, courseYaw(playerNavigation(legacy.home, 0.0), legacy.first),
                          legacy.route.takeoffSpeedMps, false);
    const std::vector<double> oldNextGoal =
        findGoldenSnapshot(root, "after_waypoint_1_tick_6.0")["goal"].as<std::vector<double>>();
    EXPECT_GT(std::hypot(reference.targetPositionEnuM.x() - oldNextGoal.at(0),
                         reference.targetPositionEnuM.y() - oldNextGoal.at(1)), 1.0);

    // 恢复 sessionActive 后继续推进。
    reference = player.update(at(6.01), playerNavigation(legacy.first, 6.01), playerTelemetry(6.01, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Transit);
    expectPlayerReference(reference, 6.01, 3, legacy.second,
                          courseYaw(playerNavigation(legacy.first, 6.01), legacy.second),
                          legacy.route.waypoints[1].speedMps, false);
}

// Land / 意外上锁 / fail 锁存 / reset：旧 requestLand 对应新 requestLand（旧 returnFile 是 RTL 逆序返航，二者不同）。
// 旧 unexpected_disarm 由 FlightSession 执行段与降落段共同闭锁；新 player 只在 Landing/WaitDisarm 闭锁，
// 执行段由调用方 FlightSession/MissionManager 负责。
TEST(MigrationParityTest, WaypointPlayerLandDisarmFailResetContract) {
    YAML::Node semantics;
    ASSERT_NO_THROW(semantics = YAML::LoadFile((parityDir() / "waypoint_semantics_golden.json").string()));
    const LegacyWaypointLifecycle legacy = loadLegacyLifecycle();
    const std::vector<double> oldEarlyTarget =
        semantics["earlyReturn"]["oldAtBrake"]["target"].as<std::vector<double>>();
    EXPECT_NEAR(oldEarlyTarget.at(0), legacy.third.x(), 1e-9);
    EXPECT_NEAR(oldEarlyTarget.at(1), legacy.third.y(), 1e-9);
    EXPECT_NEAR(semantics["earlyReturn"]["oldAtBrake"]["cap"].as<double>(), 0.0, 1e-12);
    EXPECT_EQ(semantics["unexpectedDisarm"]["oldSession"]["reason"].as<std::string>(), "unexpected_disarm");
    EXPECT_EQ(semantics["cancelBeforeArm"]["oldReason"].as<std::string>(), "rtl_before_arm");
    EXPECT_EQ(semantics["timeouts"]["waypointTimeout"]["oldReason"].as<std::string>(), "waypoint_timeout");
    EXPECT_EQ(semantics["timeouts"]["missionTimeout"]["oldReason"].as<std::string>(), "mission_timeout");

    navigation::TrajectoryReferencePlayer player(legacy.route);
    player.begin(at(0.0));
    player.requestLand();
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Active);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Landing);
    EXPECT_TRUE(player.docking());
    EXPECT_EQ(player.reason(), "land_command");

    // 旧提前返航在制动时 target 仍为 p2、cap=0；新 requestLand 立即 target=home（预期差异）。
    MissionReference reference = player.update(at(1.0), playerNavigation(legacy.home, 1.0),
                                              playerTelemetry(1.0, true), true, false);
    expectPlayerReference(reference, 1.0, 1, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    EXPECT_GT(std::hypot(reference.targetPositionEnuM.x() - oldEarlyTarget.at(0),
                         reference.targetPositionEnuM.y() - oldEarlyTarget.at(1)), 0.5);

    // Landing 中未确认接地即 armed=false -> unexpected_disarm（旧 FlightSession 原因码一致）。
    reference = player.update(at(1.1), playerNavigation(legacy.home, 1.1),
                              playerTelemetry(1.1, false, false, false), true, false);
    EXPECT_TRUE(player.failed());
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Failed);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Failed);
    EXPECT_EQ(player.reason(), "unexpected_disarm");
    EXPECT_FALSE(player.docking());
    expectInvalidPlayerReference(reference);
    player.requestLand();
    player.fail("other");
    EXPECT_EQ(player.reason(), "unexpected_disarm");
    expectInvalidPlayerReference(player.update(at(1.2), playerNavigation(legacy.home, 1.2),
                                              playerTelemetry(1.2, false, true, true), true, false));

    // reset 后可重新开始；Cancel/超时由调用方 fail() 写入旧原因码并保持锁存。
    player.reset();
    EXPECT_EQ(player.state(), navigation::TrajectoryState::Idle);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Idle);
    EXPECT_TRUE(player.reason().empty());
    EXPECT_EQ(player.referenceSequence(), 0u);
    for (const std::string& reason : {std::string("mission_cancelled"), std::string("waypoint_timeout"),
                                       std::string("mission_timeout")}) {
        player.begin(at(2.0));
        EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::Takeoff);
        player.fail(reason);
        EXPECT_TRUE(player.failed());
        EXPECT_EQ(player.reason(), reason);
        player.requestLand();
        EXPECT_TRUE(player.failed());
        EXPECT_EQ(player.reason(), reason);
        expectInvalidPlayerReference(player.update(at(2.1), playerNavigation(legacy.home, 2.1),
                                                    playerTelemetry(2.1, true), true, false));
        player.reset();
    }

    // WaitDisarm 接地上锁 -> Completed；先 Landing 接地上锁（armed=true）转 WaitDisarm。
    player.begin(at(3.0));
    player.requestLand();
    reference = player.update(at(3.0), playerNavigation(legacy.home, 3.0),
                              playerTelemetry(3.0, true, true, true), true, false);
    EXPECT_EQ(player.phase(), navigation::TrajectoryPhase::WaitDisarm);
    expectPlayerReference(reference, 3.0, 1, legacy.home, legacy.homeYaw, legacy.route.landingSpeedMps, true);
    reference = player.update(at(3.1), playerNavigation(legacy.home, 3.1),
                              playerTelemetry(3.1, false, true, true), true, false);
    EXPECT_TRUE(player.completed());
    EXPECT_EQ(player.reason(), "completed");
    expectInvalidPlayerReference(reference);
}

// 旧 mission.json 的 x/y 是 27UC 场地绝对 ENU（旧 golden: home=[0.898,1.025], target=[-1.4,4.0]）；
// lead 已修复 routePlanFromWaypointPlan 为 (x, y, home.z+h)。本测试锁定修复后的绝对坐标契约。
TEST(MigrationParityTest, WaypointPlanAbsoluteCoordinateMappingMatchesOldGolden) {
    YAML::Node semantics;
    ASSERT_NO_THROW(semantics = YAML::LoadFile((parityDir() / "waypoint_semantics_golden.json").string()));
    const YAML::Node coordinate = semantics["coordinateConvention"];
    const std::vector<double> oldHome = coordinate["oldHome"].as<std::vector<double>>();
    const std::vector<double> oldWaypoint0 = coordinate["oldWaypoint0Target"].as<std::vector<double>>();
    const double oldWaypoint0Z = coordinate["oldWaypoint0TargetZ"].as<double>();
    const double oldHomeYaw = coordinate["oldHomeYaw"].as<double>();
    const double oldHomeZ = oldWaypoint0Z - 0.58;

    navigation::WaypointPlan plan = navigation::parseWaypointPlanJson(readTextFile("input_loadPlan_valid.json"));
    ASSERT_EQ(plan.points.size(), 3u);
    navigation::WaypointPlanRouteOptions options;
    options.homePositionEnuM = Vec3{oldHome.at(0), oldHome.at(1), oldHomeZ};
    options.homeYawEnuRad = oldHomeYaw;
    options.returnSpeedMps = 1.52;
    navigation::RoutePlan route = navigation::routePlanFromWaypointPlan(plan, options);
    ASSERT_EQ(route.waypoints.size(), 3u);
    // 旧 golden 的航点 0 目标 = [-1.4, 4.0]、目标高度 = 2.4218814352245666（home.z + .58）。
    EXPECT_NEAR(route.waypoints[0].positionEnuM.x(), oldWaypoint0.at(0), 1e-12);
    EXPECT_NEAR(route.waypoints[0].positionEnuM.y(), oldWaypoint0.at(1), 1e-12);
    EXPECT_NEAR(route.waypoints[0].positionEnuM.z(), oldWaypoint0Z, 1e-12);
    // 不能把 home 叠加到 x/y；home 仅作为 home/landing 与进近基准。
    EXPECT_GT(std::abs(route.waypoints[0].positionEnuM.x() - (oldHome.at(0) + plan.points[0].xM)), 0.5);
    EXPECT_NEAR(route.homePositionEnuM.x(), oldHome.at(0), 1e-12);
    EXPECT_NEAR(route.homePositionEnuM.y(), oldHome.at(1), 1e-12);
    EXPECT_NEAR(route.homePositionEnuM.z(), oldHomeZ, 1e-12);
}

// ---------------------------------------------------------------------------
// D 旧回放转换：旧 frames.jsonl（test_rmuc2027_flight.measurement 生成）经新
// OldReplayConverter 转为 bb.replay.v1；与旧 px4Telemetry 输出的时间/姿态/armed/offboard 对照。
// 旧行的 IMU/flow/gyro/dt/distance/quality 在新 VehicleTelemetry 中没有对应字段：转换器按旧规则校验
// 但不伪造保存（旧 telemetry CSV 的 imu_rows/last_imu_* 只作旧解释留证，新格式不比较）。
// ---------------------------------------------------------------------------
TEST(MigrationParityTest, OldReplayConversionMatchesOldTelemetryGolden) {
    const fs::path dir = parityDir();
    ASSERT_TRUE(fs::exists(dir / "old_replay_frames.jsonl"));
    const CsvTable table = readCsv("old_replay_telemetry.csv");
    ASSERT_EQ(table.rows.size(), 4u);
    OldReplayConversionResult converted;
    ASSERT_NO_THROW(converted = convertOldReplayFile(dir / "old_replay_frames.jsonl"));
    EXPECT_EQ(converted.report.rows, table.rows.size());
    EXPECT_EQ(converted.report.telemetryEvents, table.rows.size());
    EXPECT_EQ(converted.report.tmfEvents, 0u);
    EXPECT_FALSE(converted.report.hasTmf);
    EXPECT_EQ(converted.report.firstEpoch, 1u);
    EXPECT_EQ(converted.report.lastEpoch, 1u);
    ASSERT_EQ(converted.file.events.size(), table.rows.size());
    const std::size_t stampColumn = columnIndex(table, "stamp");
    const std::size_t armedColumn = columnIndex(table, "armed");
    const std::size_t offboardColumn = columnIndex(table, "offboard");
    const std::size_t landedColumn = columnIndex(table, "landed");
    const char* const attitudeColumns[9] = {
        "attitude_r00", "attitude_r01", "attitude_r02",
        "attitude_r10", "attitude_r11", "attitude_r12",
        "attitude_r20", "attitude_r21", "attitude_r22",
    };
    for (std::size_t i = 0; i < table.rows.size(); ++i) {
        SCOPED_TRACE("replay row " + std::to_string(i));
        const ReplayEvent& event = converted.file.events[i];
        ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(event.payload));
        const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(event.payload);
        const double expectedStamp = numberField(table.rows[i], stampColumn);
        EXPECT_NEAR(event.availableTime.seconds(), expectedStamp, 1e-9);
        EXPECT_NEAR(telemetry.header.sampleTime.seconds(), expectedStamp, 1e-9);
        EXPECT_EQ(telemetry.header.epoch, 1u);
        const Matrix3 rotation = telemetry.attitudeBodyFluToWorldEnu.toRotationMatrix();
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                const std::size_t column = columnIndex(table, attitudeColumns[row * 3 + col]);
                EXPECT_NEAR(rotation(row, col), numberField(table.rows[i], column), kGeometryTolerance);
            }
        }
        EXPECT_EQ(telemetry.armed, bitField(table.rows[i], armedColumn));
        EXPECT_EQ(telemetry.offboard, bitField(table.rows[i], offboardColumn));
        // 旧行没有 landed 字段：旧 px4Telemetry 返回 None；新实现必须显式 landedKnown=false，不伪造 landed。
        EXPECT_EQ(field(table.rows[i], landedColumn), "");
        EXPECT_FALSE(telemetry.landedKnown);
        EXPECT_FALSE(telemetry.px4VelocityEstimateValid);
    }
}

}  // namespace
