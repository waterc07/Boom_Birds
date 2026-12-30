#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {
namespace {

constexpr char kNewline = static_cast<char>(0x0A);
constexpr char kBackslash = static_cast<char>(0x5C);
constexpr char kQuote = static_cast<char>(0x22);

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

class TempDir {
public:
    TempDir() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("bb_replay_test_" + std::to_string(static_cast<long long>(stamp)));
        std::filesystem::create_directories(path_);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

void writeTextFile(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(output.is_open()) << path;
    output << content;
    output.flush();
    ASSERT_TRUE(output.good()) << path;
}

std::string readTextFile(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::filesystem::path fixturePath() {
    return onboardRoot() / "tests" / "fixtures" / "replay" / "fixture_replay_v1.jsonl";
}

std::vector<std::string> splitLines(const std::string& text) {
    std::vector<std::string> lines;
    std::size_t start = 0;
    while (start < text.size()) {
        const std::size_t end = text.find(kNewline, start);
        if (end == std::string::npos) {
            if (start < text.size()) {
                lines.push_back(text.substr(start));
            }
            break;
        }
        if (end > start) {
            lines.push_back(text.substr(start, end - start));
        }
        start = end + 1;
    }
    return lines;
}

std::vector<std::string> fixtureLines() {
    const std::vector<std::string> lines = splitLines(readTextFile(fixturePath()));
    EXPECT_GE(lines.size(), 5u) << "fixture must contain metadata + 4 events";
    return lines;
}

std::string replaceFirst(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    EXPECT_NE(position, std::string::npos) << "pattern not found: " << from;
    if (position != std::string::npos) {
        text.replace(position, from.size(), to);
    }
    return text;
}

std::string zeros(std::size_t count) {
    std::string out = "[";
    for (std::size_t index = 0; index < count; ++index) {
        if (index != 0) {
            out.push_back(',');
        }
        out.push_back('0');
    }
    out.push_back(']');
    return out;
}

std::string headerJson() {
    return R"({"sampleTimeNs":0,"receiveTimeNs":1000,"publishTimeNs":1000,"sequence":1,"sourceId":0,"epoch":1,"sessionId":0,"valid":true})";
}

std::string tmfJson(const std::string& values, const std::string& mask, int zones = 16,
                    const std::string& encoding = "slant_mm") {
    return std::string(R"({"kind":"tmf_raw_frame","availableTimeNs":1000,"header":)") + headerJson() +
           R"(,"zonesPerSide":)" + std::to_string(zones) + R"(,"encoding":")" + encoding +
           R"(","sourceKind":"simulated","encodedValues":)" + values +
           R"(,"zoneValidMask":)" + mask +
           R"(,"noReturnConfirmed":false,"calibrationVersion":"c"})";
}

std::string specialReason() {
    std::string value = "start ";
    value.push_back(kQuote);
    value += "mission";
    value.push_back(kQuote);
    value += " ";
    value.push_back(kBackslash);
    value += " path";
    value.push_back(kNewline);
    value += "line";
    value.push_back(static_cast<char>(0x09));
    value += "tab ";
    value += "中文";
    return value;
}

ReplayMetadata makeMetadata() {
    ReplayMetadata metadata;
    metadata.schema = "bb.replay.v1";
    metadata.recordedAtWall = "2026-12-29T01:30:00+08:00";
    metadata.vehicleId = 1;
    metadata.platform = "linux_x86_64";
    metadata.applicationMode = "simulation";
    metadata.gitBaseline = "7c8caf6";
    metadata.gitDirty = "false";
    metadata.submoduleStatus = "clean";
    metadata.buildType = "Debug";
    metadata.calibrationVersion = "cad-175g-v1";
    metadata.missionName = "悬停任务";
    metadata.scenario = "hover";
    metadata.timeSource = "simulation";
    metadata.inputSource = "simulated";
    return metadata;
}

DataHeader makeHeader(std::uint64_t sequence, double sampleSeconds, double receiveSeconds) {
    DataHeader header;
    header.sampleTime = at(sampleSeconds);
    header.receiveTime = at(receiveSeconds);
    header.publishTime = at(receiveSeconds);
    header.sequence = sequence;
    header.sourceId = 0;
    header.epoch = 9;
    header.sessionId = 4;
    header.valid = true;
    return header;
}

VehicleTelemetry makeTelemetry() {
    VehicleTelemetry telemetry;
    telemetry.header = makeHeader(3, 0.0, 0.02);
    telemetry.attitudeBodyFluToWorldEnu = rotationFromYaw(0.37);
    telemetry.linkConnected = true;
    telemetry.armed = true;
    telemetry.offboard = false;
    telemetry.landedKnown = true;
    telemetry.landed = false;
    telemetry.px4VelocityEstimateValid = true;
    telemetry.px4VelocityNedMps = Vec3{0.3, -0.2, 0.1};
    telemetry.px4RestartEpoch = 9;
    telemetry.frameResetEpoch = 4;
    return telemetry;
}

NavigationState makeNavigation() {
    NavigationState navigation;
    navigation.header = makeHeader(3, 0.0, 0.02);
    navigation.positionEnuM = Vec3{1.25, -2.5, 0.75};
    navigation.velocityEnuMps = Vec3{0.3, -0.1, 0.2};
    navigation.attitudeBodyFluToWorldEnu = rotationFromYaw(-0.7);
    navigation.yawEnuRad = -0.7;
    navigation.frameResetEpoch = 4;
    return navigation;
}

TmfRawFrame makeSlantTmf() {
    TmfRawFrame frame;
    frame.header = makeHeader(2, 0.1, 0.16);
    frame.zonesPerSide = 32;
    frame.encoding = TmfEncoding::SlantMillimeters;
    frame.sourceKind = TmfSourceKind::Simulated;
    frame.encodedValues.resize(1024);
    for (std::size_t index = 0; index < 1024; ++index) {
        frame.encodedValues[index] = static_cast<float>((index * 37) % 6000);
    }
    frame.encodedValues[5] = 65535.0f;
    frame.encodedValues[6] = 0.0f;
    frame.zoneValidMask.assign(1024, 1);
    frame.zoneValidMask[5] = 0;
    frame.noReturnConfirmed = false;
    frame.calibrationVersion = "cal";
    frame.calibrationVersion.push_back(kQuote);
    frame.calibrationVersion += "x";
    frame.calibrationVersion.push_back(kBackslash);
    frame.calibrationVersion += "y";
    return frame;
}

TmfRawFrame makeAxialMetersTmf() {
    TmfRawFrame frame;
    frame.header = makeHeader(4, 0.12, 0.2);
    frame.zonesPerSide = 16;
    frame.encoding = TmfEncoding::AxialMeters;
    frame.sourceKind = TmfSourceKind::Replay;
    frame.encodedValues.assign(256, 0.0f);
    frame.encodedValues[0] = 1.25f;
    frame.encodedValues[1] = std::numeric_limits<float>::quiet_NaN();
    frame.encodedValues[2] = 0.5f;
    frame.zoneValidMask.assign(256, 1);
    frame.zoneValidMask[1] = 0;
    frame.noReturnConfirmed = false;
    frame.calibrationVersion = "cal-m";
    return frame;
}

MissionCommand makeMission() {
    MissionCommand command;
    command.type = MissionCommand::Type::Start;
    command.reason = specialReason();
    command.definition.name = "hover-special";
    command.definition.homePositionEnuM = Vec3{0.1, 0.2, 0.0};
    command.definition.homeYawEnuRad = 0.125;
    command.definition.waypoints = {
        Waypoint{Vec3{0.0, 0.0, 0.8}, 0.25, 2.0},
        Waypoint{Vec3{1.0, -1.0, 0.6}, -0.5, 0.0},
    };
    command.definition.positionToleranceM = 0.08;
    command.definition.speedToleranceMps = 0.12;
    command.definition.takeoffSpeedMps = 0.3;
    command.definition.transitSpeedMps = 0.3;
    command.definition.landingSpeedMps = 0.25;
    command.definition.landAtEnd = true;
    return command;
}

void expectHeaderEq(const DataHeader& left, const DataHeader& right) {
    EXPECT_EQ(left.sampleTime.nanoseconds(), right.sampleTime.nanoseconds());
    EXPECT_EQ(left.receiveTime.nanoseconds(), right.receiveTime.nanoseconds());
    EXPECT_EQ(left.publishTime.nanoseconds(), right.publishTime.nanoseconds());
    EXPECT_EQ(left.sequence, right.sequence);
    EXPECT_EQ(left.sourceId, right.sourceId);
    EXPECT_EQ(left.epoch, right.epoch);
    EXPECT_EQ(left.sessionId, right.sessionId);
    EXPECT_EQ(left.valid, right.valid);
}

void expectQuaternionEq(const Quaternion& left, const Quaternion& right) {
    EXPECT_DOUBLE_EQ(left.w(), right.w());
    EXPECT_DOUBLE_EQ(left.x(), right.x());
    EXPECT_DOUBLE_EQ(left.y(), right.y());
    EXPECT_DOUBLE_EQ(left.z(), right.z());
}

void expectVec3Eq(const Vec3& left, const Vec3& right) {
    EXPECT_DOUBLE_EQ(left.x(), right.x());
    EXPECT_DOUBLE_EQ(left.y(), right.y());
    EXPECT_DOUBLE_EQ(left.z(), right.z());
}

void expectTmfEq(const TmfRawFrame& left, const TmfRawFrame& right) {
    expectHeaderEq(left.header, right.header);
    EXPECT_EQ(left.zonesPerSide, right.zonesPerSide);
    EXPECT_EQ(left.encoding, right.encoding);
    EXPECT_EQ(left.sourceKind, right.sourceKind);
    EXPECT_EQ(left.noReturnConfirmed, right.noReturnConfirmed);
    EXPECT_EQ(left.calibrationVersion, right.calibrationVersion);
    ASSERT_EQ(left.encodedValues.size(), right.encodedValues.size());
    for (std::size_t index = 0; index < left.encodedValues.size(); ++index) {
        const float leftValue = left.encodedValues[index];
        const float rightValue = right.encodedValues[index];
        if (std::isnan(leftValue) || std::isnan(rightValue)) {
            EXPECT_TRUE(std::isnan(leftValue) && std::isnan(rightValue)) << "zone " << index;
        } else {
            EXPECT_FLOAT_EQ(leftValue, rightValue) << "zone " << index;
        }
    }
    EXPECT_EQ(left.zoneValidMask, right.zoneValidMask);
}

void expectMissionEq(const MissionCommand& left, const MissionCommand& right) {
    EXPECT_EQ(left.type, right.type);
    EXPECT_EQ(left.reason, right.reason);
    EXPECT_EQ(left.definition.name, right.definition.name);
    expectVec3Eq(left.definition.homePositionEnuM, right.definition.homePositionEnuM);
    EXPECT_DOUBLE_EQ(left.definition.homeYawEnuRad, right.definition.homeYawEnuRad);
    ASSERT_EQ(left.definition.waypoints.size(), right.definition.waypoints.size());
    for (std::size_t index = 0; index < left.definition.waypoints.size(); ++index) {
        expectVec3Eq(left.definition.waypoints[index].positionEnuM, right.definition.waypoints[index].positionEnuM);
        EXPECT_DOUBLE_EQ(left.definition.waypoints[index].yawEnuRad, right.definition.waypoints[index].yawEnuRad);
        EXPECT_DOUBLE_EQ(left.definition.waypoints[index].holdTimeS, right.definition.waypoints[index].holdTimeS);
    }
    EXPECT_DOUBLE_EQ(left.definition.positionToleranceM, right.definition.positionToleranceM);
    EXPECT_DOUBLE_EQ(left.definition.speedToleranceMps, right.definition.speedToleranceMps);
    EXPECT_DOUBLE_EQ(left.definition.takeoffSpeedMps, right.definition.takeoffSpeedMps);
    EXPECT_DOUBLE_EQ(left.definition.transitSpeedMps, right.definition.transitSpeedMps);
    EXPECT_DOUBLE_EQ(left.definition.landingSpeedMps, right.definition.landingSpeedMps);
    EXPECT_EQ(left.definition.landAtEnd, right.definition.landAtEnd);
}

void expectEventEq(const ReplayEvent& left, const ReplayEvent& right) {
    EXPECT_EQ(left.availableTime.nanoseconds(), right.availableTime.nanoseconds());
    ASSERT_EQ(left.payload.index(), right.payload.index());
    if (const auto* telemetry = std::get_if<VehicleTelemetry>(&left.payload)) {
        const auto& other = std::get<VehicleTelemetry>(right.payload);
        expectHeaderEq(telemetry->header, other.header);
        expectQuaternionEq(telemetry->attitudeBodyFluToWorldEnu, other.attitudeBodyFluToWorldEnu);
        EXPECT_EQ(telemetry->linkConnected, other.linkConnected);
        EXPECT_EQ(telemetry->armed, other.armed);
        EXPECT_EQ(telemetry->offboard, other.offboard);
        EXPECT_EQ(telemetry->landedKnown, other.landedKnown);
        EXPECT_EQ(telemetry->landed, other.landed);
        EXPECT_EQ(telemetry->px4VelocityEstimateValid, other.px4VelocityEstimateValid);
        EXPECT_TRUE(telemetry->px4VelocityNedMps.isApprox(other.px4VelocityNedMps));
        EXPECT_EQ(telemetry->px4RestartEpoch, other.px4RestartEpoch);
        EXPECT_EQ(telemetry->frameResetEpoch, other.frameResetEpoch);
    } else if (const auto* navigation = std::get_if<NavigationState>(&left.payload)) {
        const auto& other = std::get<NavigationState>(right.payload);
        expectHeaderEq(navigation->header, other.header);
        expectVec3Eq(navigation->positionEnuM, other.positionEnuM);
        expectVec3Eq(navigation->velocityEnuMps, other.velocityEnuMps);
        expectQuaternionEq(navigation->attitudeBodyFluToWorldEnu, other.attitudeBodyFluToWorldEnu);
        EXPECT_DOUBLE_EQ(navigation->yawEnuRad, other.yawEnuRad);
        EXPECT_EQ(navigation->frameResetEpoch, other.frameResetEpoch);
    } else if (const auto* frame = std::get_if<TmfRawFrame>(&left.payload)) {
        expectTmfEq(*frame, std::get<TmfRawFrame>(right.payload));
    } else {
        expectMissionEq(std::get<MissionCommand>(left.payload), std::get<MissionCommand>(right.payload));
    }
}

void expectMetadataEq(const ReplayMetadata& left, const ReplayMetadata& right) {
    EXPECT_EQ(left.schema, right.schema);
    EXPECT_EQ(left.recordedAtWall, right.recordedAtWall);
    EXPECT_EQ(left.vehicleId, right.vehicleId);
    EXPECT_EQ(left.platform, right.platform);
    EXPECT_EQ(left.applicationMode, right.applicationMode);
    EXPECT_EQ(left.gitBaseline, right.gitBaseline);
    EXPECT_EQ(left.gitDirty, right.gitDirty);
    EXPECT_EQ(left.submoduleStatus, right.submoduleStatus);
    EXPECT_EQ(left.buildType, right.buildType);
    EXPECT_EQ(left.calibrationVersion, right.calibrationVersion);
    EXPECT_EQ(left.missionName, right.missionName);
    EXPECT_EQ(left.scenario, right.scenario);
    EXPECT_EQ(left.timeSource, right.timeSource);
    EXPECT_EQ(left.inputSource, right.inputSource);
}

void expectFileEq(const ReplayFile& left, const ReplayFile& right) {
    expectMetadataEq(left.metadata, right.metadata);
    ASSERT_EQ(left.events.size(), right.events.size());
    for (std::size_t index = 0; index < left.events.size(); ++index) {
        SCOPED_TRACE(index);
        expectEventEq(left.events[index], right.events[index]);
    }
}

void expectReplayLoadError(const std::filesystem::path& directory, const std::string& content,
                           const std::string& expectedLine, const std::string& expectedText) {
    const std::filesystem::path path = directory / "bad_replay.jsonl";
    writeTextFile(path, content);
    try {
        (void)loadReplayFile(path);
        ADD_FAILURE() << "expected ReplayFormatError for [" << expectedLine << "/" << expectedText << "], content: " << content.substr(0, 300);
    } catch (const ReplayFormatError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("bad_replay.jsonl"), std::string::npos) << message;
        if (!expectedLine.empty()) {
            EXPECT_NE(message.find(expectedLine), std::string::npos) << message;
        }
        if (!expectedText.empty()) {
            EXPECT_NE(message.find(expectedText), std::string::npos) << message;
        }
    }
}

}  // namespace

TEST(ReplayFormatTest, LoadsBasicFixtureAndRoundTripsItThroughWriter) {
    ASSERT_TRUE(std::filesystem::exists(fixturePath())) << fixturePath();
    const ReplayFile fixture = loadReplayFile(fixturePath());
    EXPECT_EQ(fixture.metadata.schema, "bb.replay.v1");
    EXPECT_EQ(fixture.metadata.vehicleId, 1u);
    EXPECT_EQ(fixture.metadata.platform, "linux_x86_64");
    EXPECT_EQ(fixture.metadata.applicationMode, "simulation");
    EXPECT_EQ(fixture.metadata.calibrationVersion, "cad-175g-v1");
    EXPECT_EQ(fixture.metadata.missionName, "hover");
    EXPECT_EQ(fixture.metadata.scenario, "hover");
    EXPECT_EQ(fixture.metadata.timeSource, "simulation");
    EXPECT_EQ(fixture.metadata.inputSource, "simulated");
    ASSERT_EQ(fixture.events.size(), 4u);
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(fixture.events[0].payload));
    ASSERT_TRUE(std::holds_alternative<NavigationState>(fixture.events[1].payload));
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(fixture.events[2].payload));
    ASSERT_TRUE(std::holds_alternative<MissionCommand>(fixture.events[3].payload));
    EXPECT_EQ(fixture.events[0].availableTime.nanoseconds(), milliseconds(20).count());
    EXPECT_EQ(fixture.events[2].availableTime.nanoseconds(), milliseconds(160).count());
    const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(fixture.events[0].payload);
    EXPECT_TRUE(telemetry.armed);
    EXPECT_TRUE(telemetry.offboard);
    EXPECT_TRUE(telemetry.linkConnected);
    EXPECT_TRUE(telemetry.px4VelocityEstimateValid);
    const TmfRawFrame& tmf = std::get<TmfRawFrame>(fixture.events[2].payload);
    EXPECT_EQ(tmf.zonesPerSide, 16u);
    EXPECT_EQ(tmf.encoding, TmfEncoding::SlantMillimeters);
    EXPECT_EQ(tmf.sourceKind, TmfSourceKind::Simulated);
    EXPECT_EQ(tmf.encodedValues.size(), 256u);
    EXPECT_EQ(tmf.zoneValidMask.size(), 256u);
    EXPECT_EQ(tmf.encodedValues[42], 65535.0f);
    EXPECT_EQ(tmf.zoneValidMask[42], 0u);
    EXPECT_FALSE(tmf.noReturnConfirmed);
    EXPECT_EQ(tmf.calibrationVersion, "cad-175g-v1");
    const MissionCommand& mission = std::get<MissionCommand>(fixture.events[3].payload);
    EXPECT_EQ(mission.type, MissionCommand::Type::Start);
    EXPECT_EQ(mission.definition.name, "hover");
    ASSERT_EQ(mission.definition.waypoints.size(), 1u);
    EXPECT_DOUBLE_EQ(mission.definition.waypoints[0].positionEnuM.z(), 0.8);
    EXPECT_DOUBLE_EQ(mission.definition.waypoints[0].holdTimeS, 2.0);

    TempDir temp;
    const std::filesystem::path copy = temp.path() / "fixture_copy.jsonl";
    writeReplayFile(copy, fixture);
    const ReplayFile reloaded = loadReplayFile(copy);
    expectFileEq(fixture, reloaded);
    // 时间戳写成整数纳秒。
    const std::string text = readTextFile(copy);
    EXPECT_NE(text.find(R"("availableTimeNs":20000000)"), std::string::npos);
    EXPECT_EQ(text.find(R"("availableTimeNs":20000000.)"), std::string::npos);
    EXPECT_EQ(splitLines(text).size(), 5u);
}

TEST(ReplayFormatTest, RoundTripsAllPayloadsWithNanAndEscaping) {
    ReplayFile original;
    original.metadata = makeMetadata();
    original.events = {
        ReplayEvent{at(0.02), makeTelemetry()},
        ReplayEvent{at(0.02), makeNavigation()},
        ReplayEvent{at(0.16), makeSlantTmf()},
        ReplayEvent{at(0.2), makeAxialMetersTmf()},
        ReplayEvent{at(0.3), makeMission()},
    };
    TempDir temp;
    const std::filesystem::path path = temp.path() / "roundtrip.jsonl";
    writeReplayFile(path, original);
    const std::string text = readTextFile(path);
    EXPECT_EQ(splitLines(text).size(), 6u);
    EXPECT_NE(text.find(R"("kind":"metadata")"), std::string::npos);
    EXPECT_NE(text.find(R"("kind":"vehicle_telemetry")"), std::string::npos);
    EXPECT_NE(text.find(R"("kind":"navigation_state")"), std::string::npos);
    EXPECT_NE(text.find(R"("kind":"tmf_raw_frame")"), std::string::npos);
    EXPECT_NE(text.find(R"("kind":"mission_command")"), std::string::npos);
    // 手动 JSON 转义：引号、反斜杠、换行、制表符均不能在字符串内原样出现。
    const std::string escapedQuote = std::string(1, kBackslash) + std::string(1, kQuote);
    const std::string escapedNewline = std::string(1, kBackslash) + "n";
    const std::string escapedBackslash = std::string(2, kBackslash);
    EXPECT_NE(text.find(escapedQuote), std::string::npos);
    EXPECT_NE(text.find(escapedNewline), std::string::npos);
    EXPECT_NE(text.find(escapedBackslash), std::string::npos);
    EXPECT_NE(text.find("悬停任务"), std::string::npos);
    // NaN encodedValues 写成 null。
    EXPECT_NE(text.find(R"("encodedValues":[1.25,null,0.5,0)"), std::string::npos);
    EXPECT_NE(text.find(R"("zoneValidMask":[1,0,1,1)"), std::string::npos);

    const ReplayFile loaded = loadReplayFile(path);
    expectFileEq(original, loaded);
    ASSERT_TRUE(std::holds_alternative<NavigationState>(loaded.events[1].payload));
    EXPECT_DOUBLE_EQ(std::get<NavigationState>(loaded.events[1].payload).positionEnuM.x(), 1.25);
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(loaded.events[3].payload));
    const TmfRawFrame& axial = std::get<TmfRawFrame>(loaded.events[3].payload);
    EXPECT_EQ(axial.encodedValues.size(), 256u);
    EXPECT_TRUE(std::isnan(axial.encodedValues[1]));
    EXPECT_FLOAT_EQ(axial.encodedValues[0], 1.25f);
    EXPECT_FLOAT_EQ(axial.encodedValues[2], 0.5f);
    EXPECT_EQ(axial.zoneValidMask[1], 0u);
    EXPECT_EQ(std::get<MissionCommand>(loaded.events[4].payload).reason, specialReason());
    const TmfRawFrame& slant = std::get<TmfRawFrame>(loaded.events[2].payload);
    EXPECT_EQ(slant.encodedValues[5], 65535.0f);
    EXPECT_EQ(slant.zoneValidMask[5], 0u);
    EXPECT_EQ(slant.calibrationVersion, makeSlantTmf().calibrationVersion);
}

TEST(ReplayFormatTest, RecorderValidatesNonDecreasingAvailableTimeAndWrites) {
    TempDir temp;
    ReplayRecorder recorder(makeMetadata());
    recorder.recordTelemetry(at(0.02), makeTelemetry());
    recorder.recordNavigation(at(0.02), makeNavigation());
    recorder.recordTmf(at(0.16), makeSlantTmf());
    recorder.recordMission(at(0.3), makeMission());
    EXPECT_EQ(recorder.file().events.size(), 4u);
    EXPECT_THROW(recorder.recordTelemetry(at(0.01), makeTelemetry()), ReplayFormatError);
    EXPECT_EQ(recorder.file().events.size(), 4u);
    // 允许同时间稳定追加。
    recorder.recordMission(at(0.3), makeMission());
    EXPECT_EQ(recorder.file().events.size(), 5u);
    const std::filesystem::path path = temp.path() / "recorder.jsonl";
    recorder.write(path);
    const ReplayFile loaded = loadReplayFile(path);
    expectFileEq(recorder.file(), loaded);

    ReplayRecorder single(makeMetadata());
    single.recordTmf(at(0.2), makeSlantTmf());
    EXPECT_THROW(single.recordTelemetry(at(0.19), makeTelemetry()), ReplayFormatError);
    EXPECT_EQ(single.file().events.size(), 1u);

    ReplayMetadata badSchema;
    badSchema.schema = "bb.replay.v0";
    EXPECT_THROW((void)ReplayRecorder(badSchema), ReplayFormatError);
}

TEST(ReplayFormatTest, ReaderRejectsMalformedMetadataAndEventsWithLineNumbers) {
    TempDir temp;
    const std::filesystem::path& dir = temp.path();
    const std::vector<std::string> lines = fixtureLines();
    ASSERT_GE(lines.size(), 5u);
    const std::string& metadata = lines[0];
    const std::string& telemetry = lines[1];
    const std::string& navigation = lines[2];
    const std::string& tmf = lines[3];
    const std::string& mission = lines[4];

    // 元数据行错误。
    expectReplayLoadError(dir, replaceFirst(metadata, R"("schema":"bb.replay.v1")", R"("schema":"bb.replay.v2")") + kNewline + telemetry + kNewline, "line=1", "schema");
    expectReplayLoadError(dir, replaceFirst(metadata, R"("schema":"bb.replay.v1")", R"("schema":"bb.replay.v1","schema":"bb.replay.v1")") + kNewline + telemetry + kNewline, "line=1", "duplicate key");
    expectReplayLoadError(dir, replaceFirst(metadata, R"("scenario":"hover",)", "") + kNewline + telemetry + kNewline, "line=1", "scenario");
    expectReplayLoadError(dir, telemetry + kNewline, "line=1", "metadata");
    expectReplayLoadError(dir, metadata + kNewline + telemetry + kNewline + metadata + kNewline, "line=3", "only allowed on the first line");
    expectReplayLoadError(dir, "", "", "missing metadata line");
    expectReplayLoadError(dir, metadata + kNewline + R"({"kind":)" + kNewline, "line=2", "invalid JSON");
    expectReplayLoadError(dir, metadata + kNewline + R"({"kind":"unknown_kind","availableTimeNs":100})" + kNewline, "line=2", "unknown event kind");

    // 事件可用时间必须非递减。
    expectReplayLoadError(dir, metadata + kNewline + tmf + kNewline + telemetry + kNewline, "line=3", "non-decreasing");
    expectReplayLoadError(dir, metadata + kNewline + replaceFirst(telemetry, R"("availableTimeNs":20000000)", R"("availableTimeNs":25000000)") + kNewline + navigation + kNewline, "line=3", "non-decreasing");

    // 字段类型/缺失/未知键/重复键。
    const std::string metadataPrefix = metadata + kNewline;
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(telemetry, R"("availableTimeNs":20000000)", R"("availableTimeNs":"20000000")") + kNewline, "line=2", "expected an integer");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(telemetry, R"("availableTimeNs":20000000)", R"("availableTimeNs":20000000.5)") + kNewline, "line=2", "expected an integer");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("yawEnuRad":0)", R"("yawEnuRad":"zero")") + kNewline, "line=2", "expected a number");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("yawEnuRad":0,)", "") + kNewline, "line=2", "missing required key");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("frameResetEpoch":0})", R"("frameResetEpoch":0,"extra":1})") + kNewline, "line=2", "unknown key");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("yawEnuRad":0,)", R"("yawEnuRad":0,"yawEnuRad":0,)") + kNewline, "line=2", "duplicate key");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("attitudeBodyFluToWorldEnu":[1,0,0,0])", R"("attitudeBodyFluToWorldEnu":[0,0,0,0])") + kNewline, "line=2", "quaternion");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(navigation, R"("attitudeBodyFluToWorldEnu":[1,0,0,0])", R"("attitudeBodyFluToWorldEnu":[1,0,0])") + kNewline, "line=2", "array of 4");

    // 未知 mission 类型。
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(mission, R"("type":"start")", R"("type":"explode")") + kNewline, "line=2", "mission command type");

    // TMF 数组尺寸/枚举/非有限值。
    expectReplayLoadError(dir, metadataPrefix + tmfJson("[0,0,0]", "[]") + kNewline, "line=2", "encodedValues");
    expectReplayLoadError(dir, metadataPrefix + tmfJson(zeros(256), "[0]") + kNewline, "line=2", "zoneValidMask");
    expectReplayLoadError(dir, metadataPrefix + tmfJson(zeros(256), zeros(256), 20) + kNewline, "line=2", "zonesPerSide");
    expectReplayLoadError(dir, metadataPrefix + tmfJson(zeros(256), zeros(256), 16, "inches") + kNewline, "line=2", "encoding");
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(tmf, R"("encodedValues":[1000,)", R"("encodedValues":[.nan,)") + kNewline, "line=2", "expected a finite number");
    // 未知 sourceKind。
    expectReplayLoadError(dir, metadataPrefix + replaceFirst(tmfJson(zeros(256), zeros(256)), R"("sourceKind":"simulated")", R"("sourceKind":"magic")") + kNewline, "line=2", "sourceKind");
}

TEST(ReplayFormatTest, WriterRejectsInvalidContentAndIoFailures) {
    TempDir temp;
    const ReplayFile base = loadReplayFile(fixturePath());
    const std::filesystem::path path = temp.path() / "out.jsonl";

    {
        ReplayFile bad = base;
        bad.metadata.schema = "bb.replay.v0";
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<NavigationState>(bad.events[1].payload).positionEnuM.x() = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<VehicleTelemetry>(bad.events[0].payload).attitudeBodyFluToWorldEnu = Quaternion(2.0, 0.0, 0.0, 0.0);
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        bad.events[1].availableTime = at(0.01);  // 早于前一条（0.02）
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<TmfRawFrame>(bad.events[2].payload).encodedValues[0] = std::numeric_limits<float>::quiet_NaN();
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<TmfRawFrame>(bad.events[2].payload).encodedValues.pop_back();
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<TmfRawFrame>(bad.events[2].payload).zoneValidMask[0] = 2;
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<TmfRawFrame>(bad.events[2].payload).zonesPerSide = 20;
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<TmfRawFrame>(bad.events[2].payload).encoding = static_cast<TmfEncoding>(9);
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<MissionCommand>(bad.events[3].payload).type = static_cast<MissionCommand::Type>(9);
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    {
        ReplayFile bad = base;
        std::get<MissionCommand>(bad.events[3].payload).definition.waypoints[0].holdTimeS =
            std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(writeReplayFile(path, bad), ReplayFormatError);
    }
    // IO 失败：目录不存在或目标是目录。
    EXPECT_THROW(writeReplayFile(temp.path() / "missing_dir" / "out.jsonl", base), ReplayFormatError);
    EXPECT_THROW(writeReplayFile(temp.path(), base), ReplayFormatError);
    // 读取不存在文件。
    EXPECT_THROW((void)loadReplayFile(temp.path() / "missing.jsonl"), ReplayFormatError);
}


TEST(ReplayFormatTest, LegacyTelemetryWithoutPx4VelocityVectorDisablesGate) {
    // 旧录制没有 px4VelocityNedMps：读取为 estimateValid=false，不伪造零速度参与一致性门。
    TempDir temp;
    const std::vector<std::string> lines = fixtureLines();
    ASSERT_GE(lines.size(), 2u);
    const std::string legacyTelemetry =
        replaceFirst(lines[1], R"(,"px4VelocityNedMps":[0,0,0])", "");
    ASSERT_EQ(legacyTelemetry.find("px4VelocityNedMps"), std::string::npos) << "test fixture must carry the vector";
    const std::filesystem::path path = temp.path() / "legacy.jsonl";
    writeTextFile(path, lines[0] + kNewline + legacyTelemetry + kNewline);
    const ReplayFile file = loadReplayFile(path);
    ASSERT_EQ(file.events.size(), 1u);
    const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(file.events[0].payload);
    EXPECT_FALSE(telemetry.px4VelocityEstimateValid);
    EXPECT_TRUE(telemetry.px4VelocityNedMps.isZero(0.0));
}

}  // namespace boomBirds
