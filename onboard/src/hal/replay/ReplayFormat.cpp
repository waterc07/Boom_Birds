#include "hal/replay/ReplayFormat.hpp"

#include "hal/replay/ReplayEpochTimeline.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <map>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace boomBirds {
namespace {

using Path = std::filesystem::path;
using NodeMap = std::map<std::string, YAML::Node>;

constexpr std::string_view kReplaySchema = "bb.replay.v1";
constexpr std::string_view kMetadataKind = "metadata";

/// 读取阶段的一行上下文；所有格式错误都带文件与行号。
struct LineContext {
    const Path& file;
    std::size_t line;
};

std::string joinKey(std::string_view prefix, std::string_view key) {
    if (prefix.empty()) {
        return std::string(key);
    }
    return std::string(prefix) + "." + std::string(key);
}

[[noreturn]] void failLine(const LineContext& ctx, std::string_view key, const std::string& detail) {
    std::string message = "replay format error [file=" + ctx.file.string() + "] [line=" + std::to_string(ctx.line) + "]";
    if (!key.empty()) {
        message += " [key=" + std::string(key) + "]";
    }
    message += ": " + detail;
    throw ReplayFormatError(message);
}

[[noreturn]] void failReadFile(const Path& file, const std::string& detail) {
    throw ReplayFormatError("replay format error [file=" + file.string() + "]: " + detail);
}

[[noreturn]] void failWriteFile(const Path& file, const std::string& detail) {
    throw ReplayFormatError("replay write error [file=" + file.string() + "]: " + detail);
}

[[noreturn]] void failWriteEvent(const Path& file, std::size_t eventIndex, const std::string& detail) {
    throw ReplayFormatError("replay write error [file=" + file.string() + "] [event=" + std::to_string(eventIndex) +
                            "]: " + detail);
}

// -----------------------------------------------------------------------------
// JSONL 解析（yaml-cpp 逐行；JSON 是 YAML 1.2 子集，但标量类型按 yaml-cpp tag 严格判定）
// -----------------------------------------------------------------------------

bool isStringNode(const YAML::Node& node) {
    return node && node.IsScalar() && node.Tag() == "!";
}

bool isNumberOrBoolNode(const YAML::Node& node) {
    return node && node.IsScalar() && node.Tag() == "?";
}

std::string readString(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!isStringNode(node)) {
        failLine(ctx, key, "expected a JSON string");
    }
    return node.Scalar();
}

std::int64_t readInt64(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!isNumberOrBoolNode(node)) {
        failLine(ctx, key, "expected an integer");
    }
    const std::string raw = node.Scalar();
    std::int64_t value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end) {
        failLine(ctx, key, "expected an integer, got '" + raw + "'");
    }
    return value;
}

std::uint64_t readUint64(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!isNumberOrBoolNode(node)) {
        failLine(ctx, key, "expected an unsigned integer");
    }
    const std::string raw = node.Scalar();
    std::uint64_t value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end) {
        failLine(ctx, key, "expected an unsigned integer, got '" + raw + "'");
    }
    return value;
}

std::uint32_t readUint32(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    const std::uint64_t value = readUint64(node, ctx, key);
    if (value > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max())) {
        failLine(ctx, key, "integer is out of uint32 range");
    }
    return static_cast<std::uint32_t>(value);
}

double readDouble(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!isNumberOrBoolNode(node)) {
        failLine(ctx, key, "expected a number");
    }
    const std::string raw = node.Scalar();
    double value = 0.0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, std::chars_format::general);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) {
        failLine(ctx, key, "expected a finite number, got '" + raw + "'");
    }
    return value;
}

bool readBool(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!isNumberOrBoolNode(node)) {
        failLine(ctx, key, "expected a boolean");
    }
    const std::string raw = node.Scalar();
    if (raw == "true") {
        return true;
    }
    if (raw == "false") {
        return false;
    }
    failLine(ctx, key, "expected boolean 'true' or 'false', got '" + raw + "'");
}

NodeMap readObject(const YAML::Node& node, const LineContext& ctx, const std::string& what) {
    if (!node || !node.IsMap()) {
        failLine(ctx, what, "expected a JSON object");
    }
    NodeMap fields;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar() || entry.first.Tag() != "!") {
            failLine(ctx, what, "object keys must be JSON strings");
        }
        const std::string key = entry.first.Scalar();
        if (!fields.emplace(key, entry.second).second) {
            failLine(ctx, joinKey(what, key), "duplicate key");
        }
    }
    return fields;
}

void rejectUnknownKeys(const NodeMap& fields, const LineContext& ctx, std::string_view prefix,
                       std::initializer_list<std::string_view> allowed) {
    for (const auto& entry : fields) {
        bool known = false;
        for (const std::string_view candidate : allowed) {
            if (candidate == std::string_view(entry.first)) {
                known = true;
                break;
            }
        }
        if (!known) {
            failLine(ctx, joinKey(prefix, entry.first), "unknown key");
        }
    }
}

const YAML::Node& requireField(const NodeMap& fields, const LineContext& ctx, std::string_view prefix,
                               std::string_view key) {
    const auto iterator = fields.find(std::string(key));
    if (iterator == fields.end()) {
        failLine(ctx, joinKey(prefix, key), "missing required key");
    }
    return iterator->second;
}

Vec3 readVec3(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!node.IsSequence() || node.size() != 3) {
        failLine(ctx, key, "expected an array of 3 finite numbers");
    }
    Vec3 value;
    for (std::size_t index = 0; index < 3; ++index) {
        value[static_cast<Eigen::Index>(index)] =
            readDouble(node[index], ctx, key + "[" + std::to_string(index) + "]");
    }
    return value;
}

Quaternion readQuaternion(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    if (!node.IsSequence() || node.size() != 4) {
        failLine(ctx, key, "expected an array of 4 numbers [w, x, y, z]");
    }
    double components[4] = {0.0, 0.0, 0.0, 0.0};
    for (std::size_t index = 0; index < 4; ++index) {
        components[index] = readDouble(node[index], ctx, key + "[" + std::to_string(index) + "]");
    }
    const Quaternion quaternion(components[0], components[1], components[2], components[3]);
    if (!isFinite(quaternion)) {
        failLine(ctx, key, "quaternion must be finite with unit norm (tolerance 1e-3)");
    }
    return quaternion;
}

DataHeader readHeader(const YAML::Node& node, const LineContext& ctx, const std::string& key) {
    const NodeMap fields = readObject(node, ctx, key);
    rejectUnknownKeys(fields, ctx, key,
                      {"sampleTimeNs", "receiveTimeNs", "publishTimeNs", "sequence", "sourceId", "epoch", "sessionId",
                       "valid"});
    DataHeader header;
    header.sampleTime = RuntimeTime::fromNanoseconds(
        readInt64(requireField(fields, ctx, key, "sampleTimeNs"), ctx, joinKey(key, "sampleTimeNs")));
    header.receiveTime = RuntimeTime::fromNanoseconds(
        readInt64(requireField(fields, ctx, key, "receiveTimeNs"), ctx, joinKey(key, "receiveTimeNs")));
    header.publishTime = RuntimeTime::fromNanoseconds(
        readInt64(requireField(fields, ctx, key, "publishTimeNs"), ctx, joinKey(key, "publishTimeNs")));
    header.sequence = readUint64(requireField(fields, ctx, key, "sequence"), ctx, joinKey(key, "sequence"));
    header.sourceId = readUint32(requireField(fields, ctx, key, "sourceId"), ctx, joinKey(key, "sourceId"));
    header.epoch = readUint64(requireField(fields, ctx, key, "epoch"), ctx, joinKey(key, "epoch"));
    header.sessionId = readUint64(requireField(fields, ctx, key, "sessionId"), ctx, joinKey(key, "sessionId"));
    header.valid = readBool(requireField(fields, ctx, key, "valid"), ctx, joinKey(key, "valid"));
    return header;
}

TmfEncoding readEncoding(const std::string& raw, const LineContext& ctx, const std::string& key) {
    if (raw == "slant_mm") {
        return TmfEncoding::SlantMillimeters;
    }
    if (raw == "axial_mm") {
        return TmfEncoding::AxialMillimeters;
    }
    if (raw == "axial_m") {
        return TmfEncoding::AxialMeters;
    }
    failLine(ctx, key, "unknown TMF encoding '" + raw + "' (expected slant_mm, axial_mm or axial_m)");
}

TmfSourceKind readSourceKind(const std::string& raw, const LineContext& ctx, const std::string& key) {
    if (raw == "unspecified") {
        return TmfSourceKind::Unspecified;
    }
    if (raw == "simulated") {
        return TmfSourceKind::Simulated;
    }
    if (raw == "replay") {
        return TmfSourceKind::Replay;
    }
    if (raw == "ros_topic") {
        return TmfSourceKind::RosTopic;
    }
    if (raw == "device") {
        return TmfSourceKind::Device;
    }
    failLine(ctx, key, "unknown TMF sourceKind '" + raw + "'");
}

ReplayMetadata parseMetadata(const NodeMap& fields, const LineContext& ctx) {
    rejectUnknownKeys(fields, ctx, "",
                      {"kind", "schema", "recordedAtWall", "vehicleId", "platform", "applicationMode", "gitBaseline",
                       "gitDirty", "submoduleStatus", "buildType", "calibrationVersion", "missionName", "scenario",
                       "timeSource", "inputSource"});
    const std::string kind = readString(requireField(fields, ctx, "", "kind"), ctx, "kind");
    if (kind != kMetadataKind) {
        failLine(ctx, "kind", "first non-empty line must be the metadata line (kind 'metadata'), got '" + kind + "'");
    }
    ReplayMetadata metadata;
    const std::string schema = readString(requireField(fields, ctx, "", "schema"), ctx, "schema");
    if (schema != kReplaySchema) {
        failLine(ctx, "schema", "unsupported schema '" + schema + "' (expected '" + std::string(kReplaySchema) + "')");
    }
    metadata.schema = schema;
    metadata.recordedAtWall = readString(requireField(fields, ctx, "", "recordedAtWall"), ctx, "recordedAtWall");
    metadata.vehicleId = readUint32(requireField(fields, ctx, "", "vehicleId"), ctx, "vehicleId");
    metadata.platform = readString(requireField(fields, ctx, "", "platform"), ctx, "platform");
    metadata.applicationMode = readString(requireField(fields, ctx, "", "applicationMode"), ctx, "applicationMode");
    metadata.gitBaseline = readString(requireField(fields, ctx, "", "gitBaseline"), ctx, "gitBaseline");
    metadata.gitDirty = readString(requireField(fields, ctx, "", "gitDirty"), ctx, "gitDirty");
    metadata.submoduleStatus = readString(requireField(fields, ctx, "", "submoduleStatus"), ctx, "submoduleStatus");
    metadata.buildType = readString(requireField(fields, ctx, "", "buildType"), ctx, "buildType");
    metadata.calibrationVersion =
        readString(requireField(fields, ctx, "", "calibrationVersion"), ctx, "calibrationVersion");
    metadata.missionName = readString(requireField(fields, ctx, "", "missionName"), ctx, "missionName");
    metadata.scenario = readString(requireField(fields, ctx, "", "scenario"), ctx, "scenario");
    metadata.timeSource = readString(requireField(fields, ctx, "", "timeSource"), ctx, "timeSource");
    metadata.inputSource = readString(requireField(fields, ctx, "", "inputSource"), ctx, "inputSource");
    return metadata;
}

VehicleTelemetry parseTelemetry(const NodeMap& fields, const LineContext& ctx) {
    VehicleTelemetry telemetry;
    telemetry.header = readHeader(requireField(fields, ctx, "", "header"), ctx, "header");
    telemetry.attitudeBodyFluToWorldEnu =
        readQuaternion(requireField(fields, ctx, "", "attitudeBodyFluToWorldEnu"), ctx, "attitudeBodyFluToWorldEnu");
    telemetry.linkConnected = readBool(requireField(fields, ctx, "", "linkConnected"), ctx, "linkConnected");
    telemetry.armed = readBool(requireField(fields, ctx, "", "armed"), ctx, "armed");
    telemetry.offboard = readBool(requireField(fields, ctx, "", "offboard"), ctx, "offboard");
    telemetry.landedKnown = readBool(requireField(fields, ctx, "", "landedKnown"), ctx, "landedKnown");
    telemetry.landed = readBool(requireField(fields, ctx, "", "landed"), ctx, "landed");
    telemetry.px4VelocityEstimateValid =
        readBool(requireField(fields, ctx, "", "px4VelocityEstimateValid"), ctx, "px4VelocityEstimateValid");
    // px4VelocityNedMps 为 2026-12-29 新增可选键：旧录制缺少该向量时无法复核速度一致性，
    // 读取为 estimateValid=false（不伪造零速度），回放仍可运行但 F-04 门不启用。
    const auto px4VelocityField = fields.find("px4VelocityNedMps");
    if (px4VelocityField != fields.end()) {
        telemetry.px4VelocityNedMps = readVec3(px4VelocityField->second, ctx, "px4VelocityNedMps");
    } else {
        telemetry.px4VelocityNedMps = Vec3::Zero();
        telemetry.px4VelocityEstimateValid = false;
    }
    telemetry.px4RestartEpoch = readUint64(requireField(fields, ctx, "", "px4RestartEpoch"), ctx, "px4RestartEpoch");
    telemetry.frameResetEpoch = readUint64(requireField(fields, ctx, "", "frameResetEpoch"), ctx, "frameResetEpoch");
    return telemetry;
}

NavigationState parseNavigation(const NodeMap& fields, const LineContext& ctx) {
    NavigationState navigation;
    navigation.header = readHeader(requireField(fields, ctx, "", "header"), ctx, "header");
    navigation.positionEnuM = readVec3(requireField(fields, ctx, "", "positionEnuM"), ctx, "positionEnuM");
    navigation.velocityEnuMps = readVec3(requireField(fields, ctx, "", "velocityEnuMps"), ctx, "velocityEnuMps");
    navigation.attitudeBodyFluToWorldEnu =
        readQuaternion(requireField(fields, ctx, "", "attitudeBodyFluToWorldEnu"), ctx, "attitudeBodyFluToWorldEnu");
    navigation.yawEnuRad = readDouble(requireField(fields, ctx, "", "yawEnuRad"), ctx, "yawEnuRad");
    navigation.frameResetEpoch = readUint64(requireField(fields, ctx, "", "frameResetEpoch"), ctx, "frameResetEpoch");
    return navigation;
}

TmfRawFrame parseTmf(const NodeMap& fields, const LineContext& ctx) {
    TmfRawFrame frame;
    frame.header = readHeader(requireField(fields, ctx, "", "header"), ctx, "header");
    const std::uint64_t zones = readUint64(requireField(fields, ctx, "", "zonesPerSide"), ctx, "zonesPerSide");
    if (zones != 16 && zones != 32) {
        failLine(ctx, "zonesPerSide", "zonesPerSide must be 16 or 32, got " + std::to_string(zones));
    }
    frame.zonesPerSide = static_cast<std::uint8_t>(zones);
    frame.encoding = readEncoding(readString(requireField(fields, ctx, "", "encoding"), ctx, "encoding"), ctx, "encoding");
    frame.sourceKind =
        readSourceKind(readString(requireField(fields, ctx, "", "sourceKind"), ctx, "sourceKind"), ctx, "sourceKind");

    const std::size_t zoneCount = static_cast<std::size_t>(zones) * static_cast<std::size_t>(zones);
    const bool millimeterEncoding =
        frame.encoding == TmfEncoding::SlantMillimeters || frame.encoding == TmfEncoding::AxialMillimeters;
    const YAML::Node& valuesNode = requireField(fields, ctx, "", "encodedValues");
    if (!valuesNode.IsSequence()) {
        failLine(ctx, "encodedValues", "expected an array of " + std::to_string(zoneCount) + " raw values");
    }
    if (valuesNode.size() != zoneCount) {
        failLine(ctx, "encodedValues", "expected " + std::to_string(zoneCount) + " raw values, got " +
                                           std::to_string(valuesNode.size()));
    }
    frame.encodedValues.reserve(zoneCount);
    for (std::size_t index = 0; index < zoneCount; ++index) {
        const std::string key = "encodedValues[" + std::to_string(index) + "]";
        const YAML::Node& valueNode = valuesNode[index];
        if (valueNode.IsNull()) {
            if (millimeterEncoding) {
                failLine(ctx, key,
                         "null/NaN is not allowed for millimeter encodings; expected an integer raw code in [0, 65535]");
            }
            frame.encodedValues.push_back(std::numeric_limits<float>::quiet_NaN());
            continue;
        }
        const double value = readDouble(valueNode, ctx, key);
        const float floatValue = static_cast<float>(value);
        if (!std::isfinite(floatValue)) {
            failLine(ctx, key, "value is outside the finite float range");
        }
        if (millimeterEncoding) {
            if (value < 0.0 || value > 65535.0 || std::floor(value) != value) {
                failLine(ctx, key, "expected an integer raw code in [0, 65535]");
            }
        }
        frame.encodedValues.push_back(floatValue);
    }

    const YAML::Node& maskNode = requireField(fields, ctx, "", "zoneValidMask");
    if (!maskNode.IsSequence()) {
        failLine(ctx, "zoneValidMask", "expected an array");
    }
    const std::size_t maskSize = maskNode.size();
    if (maskSize != 0 && maskSize != zoneCount) {
        failLine(ctx, "zoneValidMask", "expected 0 or " + std::to_string(zoneCount) + " entries, got " +
                                          std::to_string(maskSize));
    }
    frame.zoneValidMask.reserve(maskSize);
    for (std::size_t index = 0; index < maskSize; ++index) {
        const std::string key = "zoneValidMask[" + std::to_string(index) + "]";
        const std::uint64_t bit = readUint64(maskNode[index], ctx, key);
        if (bit > 1) {
            failLine(ctx, key, "expected 0 or 1");
        }
        frame.zoneValidMask.push_back(static_cast<std::uint8_t>(bit));
    }
    frame.noReturnConfirmed = readBool(requireField(fields, ctx, "", "noReturnConfirmed"), ctx, "noReturnConfirmed");
    frame.calibrationVersion =
        readString(requireField(fields, ctx, "", "calibrationVersion"), ctx, "calibrationVersion");
    return frame;
}

MissionCommand parseMission(const NodeMap& fields, const LineContext& ctx) {
    MissionCommand command;
    const std::string typeText = readString(requireField(fields, ctx, "", "type"), ctx, "type");
    if (typeText == "start") {
        command.type = MissionCommand::Type::Start;
    } else if (typeText == "cancel") {
        command.type = MissionCommand::Type::Cancel;
    } else if (typeText == "land") {
        command.type = MissionCommand::Type::Land;
    } else {
        failLine(ctx, "type", "unknown mission command type '" + typeText + "' (expected start, cancel or land)");
    }
    command.reason = readString(requireField(fields, ctx, "", "reason"), ctx, "reason");

    const NodeMap definition = readObject(requireField(fields, ctx, "", "definition"), ctx, "definition");
    rejectUnknownKeys(definition, ctx, "definition",
                      {"name", "homePositionEnuM", "homeYawEnuRad", "waypoints", "positionToleranceM",
                       "speedToleranceMps", "takeoffSpeedMps", "transitSpeedMps", "landingSpeedMps", "landAtEnd"});
    command.definition.name =
        readString(requireField(definition, ctx, "definition", "name"), ctx, "definition.name");
    command.definition.homePositionEnuM = readVec3(
        requireField(definition, ctx, "definition", "homePositionEnuM"), ctx, "definition.homePositionEnuM");
    command.definition.homeYawEnuRad =
        readDouble(requireField(definition, ctx, "definition", "homeYawEnuRad"), ctx, "definition.homeYawEnuRad");

    const YAML::Node& waypointsNode = requireField(definition, ctx, "definition", "waypoints");
    if (!waypointsNode.IsSequence()) {
        failLine(ctx, "definition.waypoints", "expected an array");
    }
    command.definition.waypoints.reserve(waypointsNode.size());
    for (std::size_t index = 0; index < waypointsNode.size(); ++index) {
        const std::string prefix = "definition.waypoints[" + std::to_string(index) + "]";
        const NodeMap waypoint = readObject(waypointsNode[index], ctx, prefix);
        rejectUnknownKeys(waypoint, ctx, prefix, {"positionEnuM", "yawEnuRad", "holdTimeS"});
        Waypoint value;
        value.positionEnuM =
            readVec3(requireField(waypoint, ctx, prefix, "positionEnuM"), ctx, joinKey(prefix, "positionEnuM"));
        value.yawEnuRad =
            readDouble(requireField(waypoint, ctx, prefix, "yawEnuRad"), ctx, joinKey(prefix, "yawEnuRad"));
        value.holdTimeS =
            readDouble(requireField(waypoint, ctx, prefix, "holdTimeS"), ctx, joinKey(prefix, "holdTimeS"));
        command.definition.waypoints.push_back(value);
    }
    command.definition.positionToleranceM = readDouble(
        requireField(definition, ctx, "definition", "positionToleranceM"), ctx, "definition.positionToleranceM");
    command.definition.speedToleranceMps = readDouble(
        requireField(definition, ctx, "definition", "speedToleranceMps"), ctx, "definition.speedToleranceMps");
    command.definition.takeoffSpeedMps = readDouble(
        requireField(definition, ctx, "definition", "takeoffSpeedMps"), ctx, "definition.takeoffSpeedMps");
    command.definition.transitSpeedMps = readDouble(
        requireField(definition, ctx, "definition", "transitSpeedMps"), ctx, "definition.transitSpeedMps");
    command.definition.landingSpeedMps = readDouble(
        requireField(definition, ctx, "definition", "landingSpeedMps"), ctx, "definition.landingSpeedMps");
    command.definition.landAtEnd =
        readBool(requireField(definition, ctx, "definition", "landAtEnd"), ctx, "definition.landAtEnd");
    return command;
}

ReplayEvent parseEvent(const std::string& kind, const NodeMap& fields, const LineContext& ctx) {
    const bool isTelemetry = kind == "vehicle_telemetry";
    const bool isNavigation = kind == "navigation_state";
    const bool isTmf = kind == "tmf_raw_frame";
    const bool isMission = kind == "mission_command";
    if (!isTelemetry && !isNavigation && !isTmf && !isMission) {
        failLine(ctx, "kind", "unknown event kind '" + kind + "'");
    }

    ReplayEvent event;
    event.availableTime =
        RuntimeTime::fromNanoseconds(readInt64(requireField(fields, ctx, "", "availableTimeNs"), ctx, "availableTimeNs"));
    if (isTelemetry) {
        rejectUnknownKeys(fields, ctx, "",
                          {"kind", "availableTimeNs", "header", "attitudeBodyFluToWorldEnu", "linkConnected", "armed",
                           "offboard", "landedKnown", "landed", "px4VelocityEstimateValid", "px4VelocityNedMps",
                           "px4RestartEpoch", "frameResetEpoch"});
        event.payload = parseTelemetry(fields, ctx);
    } else if (isNavigation) {
        rejectUnknownKeys(fields, ctx, "",
                          {"kind", "availableTimeNs", "header", "positionEnuM", "velocityEnuMps",
                           "attitudeBodyFluToWorldEnu", "yawEnuRad", "frameResetEpoch"});
        event.payload = parseNavigation(fields, ctx);
    } else if (isTmf) {
        rejectUnknownKeys(fields, ctx, "",
                          {"kind", "availableTimeNs", "header", "zonesPerSide", "encoding", "sourceKind",
                           "encodedValues", "zoneValidMask", "noReturnConfirmed", "calibrationVersion"});
        event.payload = parseTmf(fields, ctx);
    } else {
        rejectUnknownKeys(fields, ctx, "", {"kind", "availableTimeNs", "type", "reason", "definition"});
        event.payload = parseMission(fields, ctx);
    }
    return event;
}

YAML::Node parseJsonLine(const std::string& line, const LineContext& ctx) {
    try {
        const std::vector<YAML::Node> documents = YAML::LoadAll(line);
        if (documents.size() != 1) {
            failLine(ctx, "", "expected exactly one JSON value per line");
        }
        return documents.front();
    } catch (const YAML::Exception& exception) {
        failLine(ctx, "", std::string("invalid JSON: ") + exception.what());
    }
}

}  // namespace

ReplayFile loadReplayFile(const std::filesystem::path& path) {
    const Path file = path;
    std::error_code existenceError;
    if (!std::filesystem::is_regular_file(file, existenceError)) {
        failReadFile(file, "file does not exist or is not a regular file");
    }
    std::ifstream input(file, std::ios::binary);
    if (!input.is_open()) {
        failReadFile(file, "cannot open file for reading");
    }

    ReplayFile replay;
    std::vector<std::size_t> eventLines;
    bool haveMetadata = false;
    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(input, line)) {
        ++lineNumber;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (lineNumber == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
            continue;
        }
        const LineContext ctx{file, lineNumber};
        const YAML::Node root = parseJsonLine(line, ctx);
        const NodeMap fields = readObject(root, ctx, "");
        const std::string kind = readString(requireField(fields, ctx, "", "kind"), ctx, "kind");
        if (!haveMetadata) {
            if (kind != kMetadataKind) {
                failLine(ctx, "kind",
                         "first non-empty line must be the metadata line (kind 'metadata'), got '" + kind + "'");
            }
            replay.metadata = parseMetadata(fields, ctx);
            haveMetadata = true;
            continue;
        }
        if (kind == kMetadataKind) {
            failLine(ctx, "kind", "metadata line is only allowed on the first line");
        }
        ReplayEvent event = parseEvent(kind, fields, ctx);
        replay.events.push_back(std::move(event));
        eventLines.push_back(lineNumber);
    }
    if (input.bad()) {
        failReadFile(file, "failed while reading file");
    }
    if (!haveMetadata) {
        failReadFile(file, "missing metadata line");
    }
    // 跨 epoch 时间线校验：同 epoch availableTime 非递减；epoch 非递减且允许新 epoch 重新计时。
    // 错误带事件所在行号（与逐行解析错误一致）。
    const ReplayEpochAnalysis epochAnalysis = analyzeReplayEpochs(replay);
    if (!epochAnalysis.ok) {
        const std::size_t errorLine =
            epochAnalysis.eventIndex < eventLines.size() ? eventLines[epochAnalysis.eventIndex] : lineNumber;
        failLine(LineContext{file, errorLine}, epochAnalysis.key, epochAnalysis.message);
    }
    return replay;
}

// -----------------------------------------------------------------------------
// JSONL 写出：手写字符串转义 + 最短往返数值格式 + 字段校验
// -----------------------------------------------------------------------------

namespace {

constexpr char kBackslash = static_cast<char>(0x5C);
constexpr char kQuote = static_cast<char>(0x22);
constexpr char kNewline = static_cast<char>(0x0A);

std::string escapeJsonString(std::string_view value) {
    std::string out;
    out.reserve(value.size() + 2);
    out.push_back(kQuote);
    for (const char character : value) {
        const unsigned char byte = static_cast<unsigned char>(character);
        switch (byte) {
            case 0x22:
                out.push_back(kBackslash);
                out.push_back(kQuote);
                break;
            case 0x5C:
                out.push_back(kBackslash);
                out.push_back(kBackslash);
                break;
            case 0x08:
                out.push_back(kBackslash);
                out.push_back('b');
                break;
            case 0x0C:
                out.push_back(kBackslash);
                out.push_back('f');
                break;
            case 0x0A:
                out.push_back(kBackslash);
                out.push_back('n');
                break;
            case 0x0D:
                out.push_back(kBackslash);
                out.push_back('r');
                break;
            case 0x09:
                out.push_back(kBackslash);
                out.push_back('t');
                break;
            default:
                if (byte < 0x20) {
                    constexpr char kHex[] = "0123456789abcdef";
                    out.push_back(kBackslash);
                    out.push_back('u');
                    out.push_back('0');
                    out.push_back('0');
                    out.push_back(kHex[(byte >> 4) & 0x0F]);
                    out.push_back(kHex[byte & 0x0F]);
                } else {
                    out.push_back(character);
                }
                break;
        }
    }
    out.push_back(kQuote);
    return out;
}

std::string formatDouble(double value) {
    if (!std::isfinite(value)) {
        throw ReplayFormatError("replay write error: cannot serialize a non-finite double");
    }
    std::array<char, 64> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    if (result.ec != std::errc{}) {
        throw ReplayFormatError("replay write error: failed to format a double");
    }
    return std::string(buffer.data(), result.ptr);
}

std::string formatFloat(float value) {
    if (!std::isfinite(value)) {
        throw ReplayFormatError("replay write error: cannot serialize a non-finite float");
    }
    std::array<char, 64> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    if (result.ec != std::errc{}) {
        throw ReplayFormatError("replay write error: failed to format a float");
    }
    return std::string(buffer.data(), result.ptr);
}

class JsonWriter {
public:
    JsonWriter& startObject(std::string_view key = {}) {
        prepare(key);
        out_.push_back('{');
        stack_.push_back(true);
        return *this;
    }
    JsonWriter& endObject() {
        out_.push_back('}');
        stack_.pop_back();
        return *this;
    }
    JsonWriter& startArray(std::string_view key = {}) {
        prepare(key);
        out_.push_back('[');
        stack_.push_back(true);
        return *this;
    }
    JsonWriter& endArray() {
        out_.push_back(']');
        stack_.pop_back();
        return *this;
    }
    JsonWriter& stringField(std::string_view key, std::string_view value) {
        prepare(key);
        out_ += escapeJsonString(value);
        return *this;
    }
    JsonWriter& intField(std::string_view key, std::int64_t value) {
        prepare(key);
        out_ += std::to_string(value);
        return *this;
    }
    JsonWriter& uintField(std::string_view key, std::uint64_t value) {
        prepare(key);
        out_ += std::to_string(value);
        return *this;
    }
    JsonWriter& boolField(std::string_view key, bool value) {
        prepare(key);
        out_ += value ? "true" : "false";
        return *this;
    }
    JsonWriter& doubleField(std::string_view key, double value) {
        prepare(key);
        out_ += formatDouble(value);
        return *this;
    }
    JsonWriter& arrayString(std::string_view value) {
        prepare({});
        out_ += escapeJsonString(value);
        return *this;
    }
    JsonWriter& arrayInt(std::int64_t value) {
        prepare({});
        out_ += std::to_string(value);
        return *this;
    }
    JsonWriter& arrayUint(std::uint64_t value) {
        prepare({});
        out_ += std::to_string(value);
        return *this;
    }
    JsonWriter& arrayDouble(double value) {
        prepare({});
        out_ += formatDouble(value);
        return *this;
    }
    JsonWriter& arrayFloat(float value) {
        prepare({});
        out_ += formatFloat(value);
        return *this;
    }
    JsonWriter& arrayNull() {
        prepare({});
        out_ += "null";
        return *this;
    }
    [[nodiscard]] const std::string& text() const { return out_; }

private:
    void prepare(std::string_view key) {
        if (key.empty()) {
            if (!stack_.empty()) {
                if (!stack_.back()) {
                    out_.push_back(',');
                }
                stack_.back() = false;
            }
            return;
        }
        if (!stack_.empty()) {
            if (!stack_.back()) {
                out_.push_back(',');
            }
            stack_.back() = false;
        }
        out_ += escapeJsonString(key);
        out_.push_back(':');
    }

    std::string out_;
    std::vector<bool> stack_;
};

void validateFiniteVec3(const Vec3& value, const Path& file, std::size_t eventIndex, const std::string& field) {
    if (!value.allFinite()) {
        failWriteEvent(file, eventIndex, field + " must contain finite numbers");
    }
}

void validateQuaternion(const Quaternion& value, const Path& file, std::size_t eventIndex, const std::string& field) {
    if (!isFinite(value)) {
        failWriteEvent(file, eventIndex, field + " must be finite with unit norm (tolerance 1e-3)");
    }
}

void validateYaw(double yaw, const Path& file, std::size_t eventIndex, const std::string& field) {
    if (!std::isfinite(yaw)) {
        failWriteEvent(file, eventIndex, field + " must be finite");
    }
}

void writeVec3(JsonWriter& writer, std::string_view key, const Vec3& value) {
    writer.startArray(key);
    writer.arrayDouble(value.x()).arrayDouble(value.y()).arrayDouble(value.z());
    writer.endArray();
}

void writeQuaternion(JsonWriter& writer, std::string_view key, const Quaternion& value) {
    writer.startArray(key);
    writer.arrayDouble(value.w()).arrayDouble(value.x()).arrayDouble(value.y()).arrayDouble(value.z());
    writer.endArray();
}

void writeHeader(JsonWriter& writer, const DataHeader& header) {
    writer.startObject("header");
    writer.intField("sampleTimeNs", header.sampleTime.nanoseconds());
    writer.intField("receiveTimeNs", header.receiveTime.nanoseconds());
    writer.intField("publishTimeNs", header.publishTime.nanoseconds());
    writer.uintField("sequence", header.sequence);
    writer.uintField("sourceId", header.sourceId);
    writer.uintField("epoch", header.epoch);
    writer.uintField("sessionId", header.sessionId);
    writer.boolField("valid", header.valid);
    writer.endObject();
}

const char* sourceKindName(TmfSourceKind sourceKind) {
    switch (sourceKind) {
        case TmfSourceKind::Unspecified: return "unspecified";
        case TmfSourceKind::Simulated: return "simulated";
        case TmfSourceKind::Replay: return "replay";
        case TmfSourceKind::RosTopic: return "ros_topic";
        case TmfSourceKind::Device: return "device";
    }
    return nullptr;
}

const char* missionTypeName(MissionCommand::Type type) {
    switch (type) {
        case MissionCommand::Type::Start: return "start";
        case MissionCommand::Type::Cancel: return "cancel";
        case MissionCommand::Type::Land: return "land";
    }
    return nullptr;
}

void validateTmfForWrite(const TmfRawFrame& frame, const Path& file, std::size_t eventIndex) {
    if (frame.zonesPerSide != 16 && frame.zonesPerSide != 32) {
        failWriteEvent(file, eventIndex, "zonesPerSide must be 16 or 32");
    }
    const char* encodingName = toString(frame.encoding);
    if (std::string_view(encodingName) == "unknown") {
        failWriteEvent(file, eventIndex, "unsupported TMF encoding");
    }
    if (sourceKindName(frame.sourceKind) == nullptr) {
        failWriteEvent(file, eventIndex, "unsupported TMF sourceKind");
    }
    const std::size_t zoneCount = static_cast<std::size_t>(frame.zonesPerSide) * frame.zonesPerSide;
    if (frame.encodedValues.size() != zoneCount) {
        failWriteEvent(file, eventIndex, "encodedValues size " + std::to_string(frame.encodedValues.size()) +
                                              " does not match " + std::to_string(zoneCount) + " zones");
    }
    if (!frame.zoneValidMask.empty() && frame.zoneValidMask.size() != zoneCount) {
        failWriteEvent(file, eventIndex, "zoneValidMask size " + std::to_string(frame.zoneValidMask.size()) +
                                              " does not match " + std::to_string(zoneCount) + " zones");
    }
    const bool millimeterEncoding = frame.encoding == TmfEncoding::SlantMillimeters ||
                                   frame.encoding == TmfEncoding::AxialMillimeters;
    for (std::size_t index = 0; index < zoneCount; ++index) {
        const float value = frame.encodedValues[index];
        if (std::isnan(value)) {
            if (millimeterEncoding) {
                failWriteEvent(file, eventIndex, "encodedValues[" + std::to_string(index) +
                                                      "] NaN is not allowed for millimeter encodings");
            }
            continue;
        }
        if (!std::isfinite(value)) {
            failWriteEvent(file, eventIndex, "encodedValues[" + std::to_string(index) +
                                                  "] must be finite or NaN");
        }
        if (millimeterEncoding) {
            if (value < 0.0f || value > 65535.0f || std::floor(value) != value) {
                failWriteEvent(file, eventIndex, "encodedValues[" + std::to_string(index) +
                                                      "] must be an integer raw code in [0, 65535]");
            }
        }
    }
    for (std::size_t index = 0; index < frame.zoneValidMask.size(); ++index) {
        if (frame.zoneValidMask[index] > 1) {
            failWriteEvent(file, eventIndex, "zoneValidMask[" + std::to_string(index) + "] must be 0 or 1");
        }
    }
}

void validateMissionForWrite(const MissionCommand& command, const Path& file, std::size_t eventIndex) {
    if (missionTypeName(command.type) == nullptr) {
        failWriteEvent(file, eventIndex, "unsupported mission command type");
    }
    validateFiniteVec3(command.definition.homePositionEnuM, file, eventIndex, "definition.homePositionEnuM");
    validateYaw(command.definition.homeYawEnuRad, file, eventIndex, "definition.homeYawEnuRad");
    for (std::size_t index = 0; index < command.definition.waypoints.size(); ++index) {
        const Waypoint& waypoint = command.definition.waypoints[index];
        const std::string prefix = "definition.waypoints[" + std::to_string(index) + "]";
        validateFiniteVec3(waypoint.positionEnuM, file, eventIndex, prefix + ".positionEnuM");
        validateYaw(waypoint.yawEnuRad, file, eventIndex, prefix + ".yawEnuRad");
        validateYaw(waypoint.holdTimeS, file, eventIndex, prefix + ".holdTimeS");
    }
    validateYaw(command.definition.positionToleranceM, file, eventIndex, "definition.positionToleranceM");
    validateYaw(command.definition.speedToleranceMps, file, eventIndex, "definition.speedToleranceMps");
    validateYaw(command.definition.takeoffSpeedMps, file, eventIndex, "definition.takeoffSpeedMps");
    validateYaw(command.definition.transitSpeedMps, file, eventIndex, "definition.transitSpeedMps");
    validateYaw(command.definition.landingSpeedMps, file, eventIndex, "definition.landingSpeedMps");
}

std::string writeEventLine(const ReplayEvent& event, const Path& file, std::size_t eventIndex) {
    JsonWriter writer;
    writer.startObject();
    if (const auto* telemetry = std::get_if<VehicleTelemetry>(&event.payload)) {
        validateQuaternion(telemetry->attitudeBodyFluToWorldEnu, file, eventIndex, "attitudeBodyFluToWorldEnu");
        validateFiniteVec3(telemetry->px4VelocityNedMps, file, eventIndex, "px4VelocityNedMps");
        writer.stringField("kind", "vehicle_telemetry");
        writer.intField("availableTimeNs", event.availableTime.nanoseconds());
        writeHeader(writer, telemetry->header);
        writeQuaternion(writer, "attitudeBodyFluToWorldEnu", telemetry->attitudeBodyFluToWorldEnu);
        writer.boolField("linkConnected", telemetry->linkConnected);
        writer.boolField("armed", telemetry->armed);
        writer.boolField("offboard", telemetry->offboard);
        writer.boolField("landedKnown", telemetry->landedKnown);
        writer.boolField("landed", telemetry->landed);
        writer.boolField("px4VelocityEstimateValid", telemetry->px4VelocityEstimateValid);
        writeVec3(writer, "px4VelocityNedMps", telemetry->px4VelocityNedMps);
        writer.uintField("px4RestartEpoch", telemetry->px4RestartEpoch);
        writer.uintField("frameResetEpoch", telemetry->frameResetEpoch);
    } else if (const auto* navigation = std::get_if<NavigationState>(&event.payload)) {
        validateFiniteVec3(navigation->positionEnuM, file, eventIndex, "positionEnuM");
        validateFiniteVec3(navigation->velocityEnuMps, file, eventIndex, "velocityEnuMps");
        validateQuaternion(navigation->attitudeBodyFluToWorldEnu, file, eventIndex, "attitudeBodyFluToWorldEnu");
        validateYaw(navigation->yawEnuRad, file, eventIndex, "yawEnuRad");
        writer.stringField("kind", "navigation_state");
        writer.intField("availableTimeNs", event.availableTime.nanoseconds());
        writeHeader(writer, navigation->header);
        writeVec3(writer, "positionEnuM", navigation->positionEnuM);
        writeVec3(writer, "velocityEnuMps", navigation->velocityEnuMps);
        writeQuaternion(writer, "attitudeBodyFluToWorldEnu", navigation->attitudeBodyFluToWorldEnu);
        writer.doubleField("yawEnuRad", navigation->yawEnuRad);
        writer.uintField("frameResetEpoch", navigation->frameResetEpoch);
    } else if (const auto* frame = std::get_if<TmfRawFrame>(&event.payload)) {
        validateTmfForWrite(*frame, file, eventIndex);
        const bool millimeterEncoding = frame->encoding == TmfEncoding::SlantMillimeters ||
                                       frame->encoding == TmfEncoding::AxialMillimeters;
        writer.stringField("kind", "tmf_raw_frame");
        writer.intField("availableTimeNs", event.availableTime.nanoseconds());
        writeHeader(writer, frame->header);
        writer.uintField("zonesPerSide", frame->zonesPerSide);
        writer.stringField("encoding", toString(frame->encoding));
        writer.stringField("sourceKind", sourceKindName(frame->sourceKind));
        writer.startArray("encodedValues");
        for (const float value : frame->encodedValues) {
            if (std::isnan(value)) {
                if (millimeterEncoding) {
                    failWriteEvent(file, eventIndex, "NaN is not allowed for millimeter encodings");
                }
                writer.arrayNull();
            } else if (millimeterEncoding) {
                writer.arrayInt(static_cast<std::int64_t>(value));
            } else {
                writer.arrayFloat(value);
            }
        }
        writer.endArray();
        writer.startArray("zoneValidMask");
        for (const std::uint8_t bit : frame->zoneValidMask) {
            writer.arrayInt(static_cast<std::int64_t>(bit));
        }
        writer.endArray();
        writer.boolField("noReturnConfirmed", frame->noReturnConfirmed);
        writer.stringField("calibrationVersion", frame->calibrationVersion);
    } else if (const auto* command = std::get_if<MissionCommand>(&event.payload)) {
        validateMissionForWrite(*command, file, eventIndex);
        writer.stringField("kind", "mission_command");
        writer.intField("availableTimeNs", event.availableTime.nanoseconds());
        writer.stringField("type", missionTypeName(command->type));
        writer.stringField("reason", command->reason);
        writer.startObject("definition");
        writer.stringField("name", command->definition.name);
        writeVec3(writer, "homePositionEnuM", command->definition.homePositionEnuM);
        writer.doubleField("homeYawEnuRad", command->definition.homeYawEnuRad);
        writer.startArray("waypoints");
        for (const Waypoint& waypoint : command->definition.waypoints) {
            writer.startObject();
            writeVec3(writer, "positionEnuM", waypoint.positionEnuM);
            writer.doubleField("yawEnuRad", waypoint.yawEnuRad);
            writer.doubleField("holdTimeS", waypoint.holdTimeS);
            writer.endObject();
        }
        writer.endArray();
        writer.doubleField("positionToleranceM", command->definition.positionToleranceM);
        writer.doubleField("speedToleranceMps", command->definition.speedToleranceMps);
        writer.doubleField("takeoffSpeedMps", command->definition.takeoffSpeedMps);
        writer.doubleField("transitSpeedMps", command->definition.transitSpeedMps);
        writer.doubleField("landingSpeedMps", command->definition.landingSpeedMps);
        writer.boolField("landAtEnd", command->definition.landAtEnd);
        writer.endObject();
    } else {
        failWriteEvent(file, eventIndex, "unsupported replay payload type");
    }
    writer.endObject();
    return writer.text();
}

}  // namespace

void writeReplayFile(const std::filesystem::path& path, const ReplayFile& file) {
    const Path outputPath = path;
    if (file.metadata.schema != kReplaySchema) {
        failWriteFile(outputPath, "unsupported metadata schema '" + file.metadata.schema + "' (expected '" +
                                   std::string(kReplaySchema) + "')");
    }
    const ReplayEpochAnalysis epochAnalysis = analyzeReplayEpochs(file);
    if (!epochAnalysis.ok) {
        failWriteEvent(outputPath, epochAnalysis.eventIndex, epochAnalysis.message);
    }
    std::ofstream output(outputPath, std::ios::binary | std::ios::trunc);
    if (!output.is_open()) {
        failWriteFile(outputPath, "cannot open file for writing");
    }

    JsonWriter metadata;
    metadata.startObject();
    metadata.stringField("kind", "metadata");
    metadata.stringField("schema", file.metadata.schema);
    metadata.stringField("recordedAtWall", file.metadata.recordedAtWall);
    metadata.uintField("vehicleId", file.metadata.vehicleId);
    metadata.stringField("platform", file.metadata.platform);
    metadata.stringField("applicationMode", file.metadata.applicationMode);
    metadata.stringField("gitBaseline", file.metadata.gitBaseline);
    metadata.stringField("gitDirty", file.metadata.gitDirty);
    metadata.stringField("submoduleStatus", file.metadata.submoduleStatus);
    metadata.stringField("buildType", file.metadata.buildType);
    metadata.stringField("calibrationVersion", file.metadata.calibrationVersion);
    metadata.stringField("missionName", file.metadata.missionName);
    metadata.stringField("scenario", file.metadata.scenario);
    metadata.stringField("timeSource", file.metadata.timeSource);
    metadata.stringField("inputSource", file.metadata.inputSource);
    metadata.endObject();
    output << metadata.text() << kNewline;
    if (!output) {
        failWriteFile(outputPath, "failed while writing metadata line");
    }

    for (std::size_t index = 0; index < file.events.size(); ++index) {
        output << writeEventLine(file.events[index], outputPath, index) << kNewline;
        if (!output) {
            failWriteEvent(outputPath, index, "failed while writing event line");
        }
    }
    output.flush();
    if (!output) {
        failWriteFile(outputPath, "failed while flushing file");
    }
    output.close();
    if (output.fail()) {
        failWriteFile(outputPath, "failed while closing file");
    }
}

ReplayRecorder::ReplayRecorder(ReplayMetadata metadata) {
    if (metadata.schema != kReplaySchema) {
        throw ReplayFormatError("replay recorder error: unsupported metadata schema '" + metadata.schema +
                                "' (expected '" + std::string(kReplaySchema) + "')");
    }
    file_.metadata = std::move(metadata);
}

void ReplayRecorder::record(const ReplayEvent& event) {
    file_.events.push_back(event);
    // 与读取/写出共用同一 epoch 时间线规则：同 epoch availableTime 非递减，跨 epoch 允许重锚。
    const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file_);
    if (!analysis.ok) {
        file_.events.pop_back();
        throw ReplayFormatError("replay recorder error [event=" + std::to_string(analysis.eventIndex) + "] [key=" +
                                analysis.key + "]: " + analysis.message);
    }
}

void ReplayRecorder::recordTelemetry(RuntimeTime availableTime, const VehicleTelemetry& telemetry) {
    record(ReplayEvent{availableTime, ReplayPayload{telemetry}});
}

void ReplayRecorder::recordNavigation(RuntimeTime availableTime, const NavigationState& navigation) {
    record(ReplayEvent{availableTime, ReplayPayload{navigation}});
}

void ReplayRecorder::recordTmf(RuntimeTime availableTime, const TmfRawFrame& frame) {
    record(ReplayEvent{availableTime, ReplayPayload{frame}});
}

void ReplayRecorder::recordMission(RuntimeTime availableTime, const MissionCommand& command) {
    record(ReplayEvent{availableTime, ReplayPayload{command}});
}

void ReplayRecorder::write(const std::filesystem::path& path) const { writeReplayFile(path, file_); }

}  // namespace boomBirds
