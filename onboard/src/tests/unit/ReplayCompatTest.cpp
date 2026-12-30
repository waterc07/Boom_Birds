#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/ReplayDriver.hpp"
#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"
#include "hal/replay/OldReplayConverter.hpp"
#include "hal/replay/ReplayEpochTimeline.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "mission/MissionTypes.hpp"
#include "runtime/clock/ReplayClock.hpp"

namespace boomBirds {
namespace {

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

class TempDir {
public:
    TempDir() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("bb_replay_compat_" + std::to_string(static_cast<long long>(stamp)));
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

std::filesystem::path fixturePath(const std::string& name) {
    return onboardRoot() / "tests" / "fixtures" / "replay" / name;
}

std::vector<std::string> splitLines(const std::string& text) {
    std::vector<std::string> lines;
    std::size_t start = 0;
    while (start < text.size()) {
        const std::size_t end = text.find(static_cast<char>(0x0A), start);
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

std::string replaceFirst(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    EXPECT_NE(position, std::string::npos) << "pattern not found: " << from;
    if (position != std::string::npos) {
        text.replace(position, from.size(), to);
    }
    return text;
}

std::string appendRowFields(std::string row, const std::string& extraFields) {
    if (row.empty() || row.back() != '}') {
        ADD_FAILURE() << "legacy row must end with a JSON object";
        return row;
    }
    row.pop_back();
    row += extraFields;
    row += "}";
    return row;
}

ReplayMetadata makeMetadata() {
    ReplayMetadata metadata;
    metadata.schema = "bb.replay.v1";
    metadata.recordedAtWall = "2026-12-29T05:00:00+08:00";
    metadata.vehicleId = 1;
    metadata.platform = "linux_x86_64";
    metadata.applicationMode = "replay";
    metadata.gitBaseline = "7c8caf6";
    metadata.gitDirty = "false";
    metadata.submoduleStatus = "clean";
    metadata.buildType = "Debug";
    metadata.calibrationVersion = "compat-v1";
    metadata.missionName = "compat";
    metadata.scenario = "compat";
    metadata.timeSource = "test";
    metadata.inputSource = "test";
    return metadata;
}

DataHeader makeHeader(std::uint64_t epoch, double sampleSeconds, double receiveSeconds, std::uint64_t sequence) {
    DataHeader header;
    header.sampleTime = at(sampleSeconds);
    header.receiveTime = at(receiveSeconds);
    header.publishTime = at(receiveSeconds);
    header.sequence = sequence;
    header.sourceId = 0;
    header.epoch = epoch;
    header.sessionId = 0;
    header.valid = true;
    return header;
}

VehicleTelemetry makeTelemetry(std::uint64_t epoch, double availableSeconds, std::uint64_t sequence,
                               bool armed = true, bool offboard = true, bool landed = false) {
    VehicleTelemetry telemetry;
    telemetry.header = makeHeader(epoch, availableSeconds, availableSeconds, sequence);
    telemetry.attitudeBodyFluToWorldEnu = Quaternion::Identity();
    telemetry.linkConnected = true;
    telemetry.armed = armed;
    telemetry.offboard = offboard;
    telemetry.landedKnown = true;
    telemetry.landed = landed;
    telemetry.px4VelocityEstimateValid = false;
    telemetry.px4RestartEpoch = 0;
    telemetry.frameResetEpoch = 0;
    return telemetry;
}

NavigationState makeNavigation(std::uint64_t epoch, double availableSeconds, std::uint64_t sequence) {
    NavigationState navigation;
    navigation.header = makeHeader(epoch, availableSeconds, availableSeconds, sequence);
    navigation.positionEnuM = Vec3{0.0, 0.0, 0.0};
    navigation.velocityEnuMps = Vec3::Zero();
    navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
    navigation.yawEnuRad = 0.0;
    navigation.frameResetEpoch = 0;
    return navigation;
}

MissionCommand makeMission() {
    MissionCommand command;
    command.type = MissionCommand::Type::Start;
    command.reason = "compat test";
    command.definition.name = "hover";
    command.definition.waypoints.push_back(Waypoint{Vec3{0.0, 0.0, 0.8}, 0.0, 0.0});
    return command;
}

ReplayEvent telemetryEvent(std::uint64_t epoch, double availableSeconds, std::uint64_t sequence) {
    // 兼容/时间线测试用“未解锁、已落地”遥测：不让 FlightSession 提前进入执行态而触发与 epoch 无关的
    // 对齐/导航超时故障；epoch 重锚与事件交付才是这些测试的观察对象。
    return ReplayEvent{at(availableSeconds),
                       ReplayPayload{makeTelemetry(epoch, availableSeconds, sequence, false, false, true)}};
}

ReplayEvent navigationEvent(std::uint64_t epoch, double availableSeconds, std::uint64_t sequence) {
    return ReplayEvent{at(availableSeconds),
                       ReplayPayload{makeNavigation(epoch, availableSeconds, sequence)}};
}

void expectByteEqual(const std::filesystem::path& leftPath, const std::filesystem::path& rightPath) {
    const std::string left = readTextFile(leftPath);
    const std::string right = readTextFile(rightPath);
    EXPECT_EQ(left, right) << leftPath << " vs " << rightPath;
}

}  // namespace

// ============================================================================
// ReplayClock epoch > 1 / reanchor
// ============================================================================

TEST(ReplayCompatClockTest, StartsAtEpochAboveOneAndReanchorsAcrossEpochs) {
    ReplayClock clock(at(10.0), 5);
    EXPECT_EQ(clock.epoch(), 5u);
    EXPECT_EQ(clock.initialEpoch(), 5u);
    EXPECT_EQ(clock.initialTime().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.reanchorCount(), 0u);

    EXPECT_TRUE(clock.tryAdvanceTo(at(10.5)));
    EXPECT_EQ(clock.epoch(), 5u);
    EXPECT_EQ(clock.now().nanoseconds(), at(10.5).nanoseconds());
    EXPECT_EQ(clock.acceptedAdvanceCount(), 1u);
    clock.setDataAvailable(true);
    // 同一 epoch 内：相等接受且不清 dataAvailable；回退拒绝且状态不变。
    EXPECT_TRUE(clock.tryAdvanceTo(at(10.5)));
    EXPECT_TRUE(clock.dataAvailable());
    EXPECT_FALSE(clock.tryAdvanceTo(at(10.4)));
    EXPECT_EQ(clock.rejectedAdvanceCount(), 1u);
    EXPECT_EQ(clock.now().nanoseconds(), at(10.5).nanoseconds());
    EXPECT_EQ(clock.epoch(), 5u);
    EXPECT_THROW(clock.advanceTo(at(10.4)), std::invalid_argument);
    EXPECT_EQ(clock.rejectedAdvanceCount(), 2u);

    clock.advanceTo(at(10.6));
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.epoch(), 5u);

    // 跨 epoch 重锚：允许时间回退（新 epoch 重新计时），epoch 必须严格增大。
    clock.setDataAvailable(true);
    clock.reanchorTo(at(1.0), 7);
    EXPECT_EQ(clock.now().nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 7u);
    EXPECT_FALSE(clock.dataAvailable());
    EXPECT_EQ(clock.reanchorCount(), 1u);
    EXPECT_EQ(clock.jumpCount(), 0u);
    EXPECT_EQ(clock.resetCount(), 0u);

    // 非法重锚：epoch 必须严格大于当前 epoch；状态保持不变。
    EXPECT_THROW(clock.reanchorTo(at(2.0), 7), std::invalid_argument);
    EXPECT_THROW(clock.reanchorTo(at(2.0), 6), std::invalid_argument);
    EXPECT_THROW(clock.reanchorTo(at(2.0), 0), std::invalid_argument);
    EXPECT_EQ(clock.epoch(), 7u);
    EXPECT_EQ(clock.now().nanoseconds(), at(1.0).nanoseconds());
    EXPECT_EQ(clock.reanchorCount(), 1u);

    // 新 epoch 内再次单调推进。
    EXPECT_TRUE(clock.tryAdvanceTo(at(1.02)));
    EXPECT_EQ(clock.now().nanoseconds(), at(1.02).nanoseconds());
    EXPECT_EQ(clock.epoch(), 7u);

    // reanchor 不改变 jump/reset 计数；jumpTo/reset 仍各自递增 epoch。
    clock.setDataAvailable(true);
    clock.jumpTo(at(3.0));
    EXPECT_EQ(clock.epoch(), 8u);
    EXPECT_EQ(clock.jumpCount(), 1u);
    EXPECT_FALSE(clock.dataAvailable());
    clock.reset();
    EXPECT_EQ(clock.now().nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(clock.epoch(), 9u);
    EXPECT_EQ(clock.resetCount(), 1u);
    EXPECT_EQ(clock.reanchorCount(), 1u);

    const ReplayClock::Snapshot snapshot = clock.snapshot();
    EXPECT_EQ(snapshot.epoch, 9u);
    EXPECT_EQ(snapshot.now.nanoseconds(), at(10.0).nanoseconds());
    EXPECT_EQ(snapshot.reanchorCount, 1u);
    EXPECT_EQ(snapshot.jumpCount, 1u);
    EXPECT_EQ(snapshot.resetCount, 1u);
}

TEST(ReplayCompatClockTest, RejectsMissingOrInvalidInitialEpoch) {
    EXPECT_THROW(ReplayClock(at(0.0), 0), std::invalid_argument);
    ReplayClock defaultClock;
    EXPECT_EQ(defaultClock.epoch(), 1u);
    ReplayClock highClock(at(1.0), 42);
    EXPECT_EQ(highClock.epoch(), 42u);
    highClock.reset();
    // reset 回到初始时间，但 epoch 在自身基础上递增（保持既有语义）。
    EXPECT_EQ(highClock.epoch(), 43u);
    EXPECT_EQ(highClock.initialEpoch(), 42u);
}

// ============================================================================
// Replay epoch timeline (loader/writer/recorder rules)
// ============================================================================

TEST(ReplayEpochTimelineTest, ClassifiesStaleCurrentAndFuture) {
    EXPECT_EQ(replayEpochRelation(2, 2), ReplayEpochRelation::Current);
    EXPECT_EQ(replayEpochRelation(1, 2), ReplayEpochRelation::Stale);
    EXPECT_EQ(replayEpochRelation(3, 2), ReplayEpochRelation::Future);
}

TEST(ReplayEpochTimelineTest, AllowsCrossEpochReanchorAndInheritsMissionEpoch) {
    ReplayFile file;
    file.events = {
        telemetryEvent(1, 2.0, 1),
        navigationEvent(1, 2.1, 1),
        telemetryEvent(3, 0.5, 2),
        telemetryEvent(3, 0.6, 3),
        ReplayEvent{at(0.7), ReplayPayload{makeMission()}},
        telemetryEvent(5, 0.1, 4),
    };
    const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
    ASSERT_TRUE(analysis.ok) << analysis.message;
    EXPECT_EQ(analysis.timeline.eventEpochs, (std::vector<std::uint64_t>{1, 1, 3, 3, 3, 5}));
    EXPECT_EQ(analysis.timeline.firstEpoch, 1u);
    EXPECT_EQ(analysis.timeline.lastEpoch, 5u);
    EXPECT_EQ(analysis.timeline.transitions, 2u);

    // mission 在带 header 事件之前按 epoch 1 处理；随后首个 header epoch 形成一次跨代。
    ReplayFile missionFirst;
    missionFirst.events = {
        ReplayEvent{at(1.0), ReplayPayload{makeMission()}},
        telemetryEvent(5, 0.5, 1),
        ReplayEvent{at(0.6), ReplayPayload{makeMission()}},
    };
    const ReplayEpochAnalysis second = analyzeReplayEpochs(missionFirst);
    ASSERT_TRUE(second.ok) << second.message;
    EXPECT_EQ(second.timeline.eventEpochs, (std::vector<std::uint64_t>{1, 5, 5}));
    EXPECT_EQ(second.timeline.firstEpoch, 1u);
    EXPECT_EQ(second.timeline.lastEpoch, 5u);
    EXPECT_EQ(second.timeline.transitions, 1u);

    // 空文件：ok，默认 epoch 1。
    const ReplayEpochAnalysis empty = analyzeReplayEpochs(ReplayFile{});
    EXPECT_TRUE(empty.ok);
    EXPECT_EQ(empty.timeline.firstEpoch, 1u);
    EXPECT_EQ(empty.timeline.lastEpoch, 1u);
    EXPECT_EQ(empty.timeline.transitions, 0u);
    EXPECT_TRUE(empty.timeline.eventEpochs.empty());
}

TEST(ReplayEpochTimelineTest, RejectsSameEpochRegressionOldEpochAndEpochZero) {
    {
        ReplayFile file;
        file.events = {telemetryEvent(4, 1.0, 1), navigationEvent(4, 0.5, 1)};
        const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
        EXPECT_FALSE(analysis.ok);
        EXPECT_EQ(analysis.eventIndex, 1u);
        EXPECT_EQ(analysis.key, "availableTimeNs");
        EXPECT_NE(analysis.message.find("non-decreasing within epoch 4"), std::string::npos) << analysis.message;
    }
    {
        ReplayFile file;
        file.events = {telemetryEvent(4, 1.0, 1), telemetryEvent(2, 1.1, 2)};
        const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
        EXPECT_FALSE(analysis.ok);
        EXPECT_EQ(analysis.eventIndex, 1u);
        EXPECT_EQ(analysis.key, "epoch");
        EXPECT_NE(analysis.message.find("old-epoch"), std::string::npos) << analysis.message;
    }
    {
        ReplayFile file;
        file.events = {telemetryEvent(0, 0.1, 1)};
        const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
        EXPECT_FALSE(analysis.ok);
        EXPECT_EQ(analysis.eventIndex, 0u);
        EXPECT_EQ(analysis.key, "epoch");
        EXPECT_NE(analysis.message.find(">= 1"), std::string::npos) << analysis.message;
    }
    {
        // 开头 mission(epoch1) 之后出现 header epoch 0：仍拒绝。
        ReplayFile file;
        file.events = {ReplayEvent{at(1.0), ReplayPayload{makeMission()}}, telemetryEvent(0, 1.1, 1)};
        const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
        EXPECT_FALSE(analysis.ok);
        EXPECT_EQ(analysis.eventIndex, 1u);
        EXPECT_EQ(analysis.key, "epoch");
    }
    {
        // mission 与同一 epoch 内前序事件的时间回退同样拒绝。
        ReplayFile file;
        file.events = {telemetryEvent(2, 1.0, 1), ReplayEvent{at(0.9), ReplayPayload{makeMission()}}};
        const ReplayEpochAnalysis analysis = analyzeReplayEpochs(file);
        EXPECT_FALSE(analysis.ok);
        EXPECT_EQ(analysis.eventIndex, 1u);
        EXPECT_EQ(analysis.key, "availableTimeNs");
    }
}

TEST(ReplayFormatEpochTest, WriterLoaderRoundTripCrossEpochAndMissionInheritance) {
    TempDir temp;
    ReplayFile file;
    file.metadata = makeMetadata();
    file.events = {
        telemetryEvent(1, 2.0, 1),
        navigationEvent(1, 2.1, 1),
        telemetryEvent(3, 0.5, 2),
        ReplayEvent{at(0.6), ReplayPayload{makeMission()}},
        telemetryEvent(5, 0.1, 3),
    };
    const std::filesystem::path path = temp.path() / "cross_epoch.jsonl";
    ASSERT_NO_THROW(writeReplayFile(path, file));
    const ReplayFile loaded = loadReplayFile(path);
    ASSERT_EQ(loaded.events.size(), file.events.size());
    EXPECT_EQ(loaded.events[0].availableTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(loaded.events[2].availableTime.nanoseconds(), at(0.5).nanoseconds());
    EXPECT_EQ(loaded.events[4].availableTime.nanoseconds(), at(0.1).nanoseconds());
    const ReplayEpochAnalysis analysis = analyzeReplayEpochs(loaded);
    ASSERT_TRUE(analysis.ok) << analysis.message;
    EXPECT_EQ(analysis.timeline.eventEpochs, (std::vector<std::uint64_t>{1, 1, 3, 3, 5}));
    EXPECT_EQ(analysis.timeline.transitions, 2u);
}

TEST(ReplayFormatEpochTest, LoaderRejectsInvalidEpochOrderWithLineNumbers) {
    TempDir temp;
    const std::vector<std::string> lines = splitLines(readTextFile(fixturePath("fixture_replay_v1.jsonl")));
    ASSERT_GE(lines.size(), 5u);
    const auto expectLoadError = [&temp](const std::string& content, const std::string& expectedLine,
                                         const std::string& expectedText) {
        const std::filesystem::path path = temp.path() / "bad_epoch.jsonl";
        writeTextFile(path, content);
        try {
            (void)loadReplayFile(path);
            ADD_FAILURE() << "expected ReplayFormatError";
        } catch (const ReplayFormatError& error) {
            const std::string message = error.what();
            EXPECT_NE(message.find("bad_epoch.jsonl"), std::string::npos) << message;
            EXPECT_NE(message.find(expectedLine), std::string::npos) << message;
            EXPECT_NE(message.find(expectedText), std::string::npos) << message;
        }
    };

    // 同一 epoch 内 availableTime 回退：metadata(1) + tmf(epoch1, 160ms, line 2) + telemetry(epoch1, 20ms, line 3)。
    expectLoadError(lines[0] + "\n" + lines[3] + "\n" + lines[1] + "\n", "line=3", "non-decreasing");

    // epoch 回退：metadata + telemetry(epoch1) + nav 改为 epoch2 + tmf(epoch1) -> 第 4 行旧 epoch。
    const std::string navEpoch2 = replaceFirst(lines[2], "\"epoch\":1", "\"epoch\":2");
    expectLoadError(lines[0] + "\n" + lines[1] + "\n" + navEpoch2 + "\n" + lines[3] + "\n", "line=4",
                    "old-epoch");

    // epoch 0 非法。
    const std::string telemetryEpoch0 = replaceFirst(lines[1], "\"epoch\":1", "\"epoch\":0");
    expectLoadError(lines[0] + "\n" + telemetryEpoch0 + "\n", "line=2", ">= 1");
}

TEST(ReplayFormatEpochTest, RecorderAndWriterRejectRegressionsAndAllowReanchor) {
    TempDir temp;
    ReplayRecorder recorder(makeMetadata());
    recorder.recordTelemetry(at(2.0), makeTelemetry(1, 2.0, 1));
    recorder.recordNavigation(at(2.1), makeNavigation(1, 2.1, 1));
    recorder.recordTelemetry(at(0.5), makeTelemetry(3, 0.5, 2));
    EXPECT_EQ(recorder.file().events.size(), 3u);

    // 同 epoch 回退拒绝且不改变已记录事件。
    EXPECT_THROW(recorder.recordTelemetry(at(0.4), makeTelemetry(3, 0.4, 3)), ReplayFormatError);
    EXPECT_EQ(recorder.file().events.size(), 3u);
    // 旧 epoch 回归拒绝。
    EXPECT_THROW(recorder.recordTelemetry(at(0.6), makeTelemetry(2, 0.6, 3)), ReplayFormatError);
    EXPECT_EQ(recorder.file().events.size(), 3u);
    // epoch 0 拒绝。
    EXPECT_THROW(recorder.recordTelemetry(at(0.7), makeTelemetry(0, 0.7, 3)), ReplayFormatError);
    EXPECT_EQ(recorder.file().events.size(), 3u);
    // mission 继承当前 epoch 3；同 epoch 时间递增允许。
    ASSERT_NO_THROW(recorder.recordMission(at(0.6), makeMission()));
    ASSERT_EQ(recorder.file().events.size(), 4u);
    const ReplayEpochAnalysis analysis = analyzeReplayEpochs(recorder.file());
    ASSERT_TRUE(analysis.ok) << analysis.message;
    EXPECT_EQ(analysis.timeline.eventEpochs, (std::vector<std::uint64_t>{1, 1, 3, 3}));

    const std::filesystem::path path = temp.path() / "recorder_epoch.jsonl";
    ASSERT_NO_THROW(recorder.write(path));
    EXPECT_EQ(loadReplayFile(path).events.size(), 4u);

    // 写出端同样拒绝同 epoch 回退与旧 epoch 回归。
    ReplayFile bad;
    bad.metadata = makeMetadata();
    bad.events = {telemetryEvent(5, 1.0, 1), telemetryEvent(5, 0.9, 2)};
    EXPECT_THROW(writeReplayFile(temp.path() / "bad_same_epoch.jsonl", bad), ReplayFormatError);
    ReplayFile badEpoch;
    badEpoch.metadata = makeMetadata();
    badEpoch.events = {telemetryEvent(5, 1.0, 1), telemetryEvent(4, 1.1, 2)};
    EXPECT_THROW(writeReplayFile(temp.path() / "bad_epoch_regression.jsonl", badEpoch), ReplayFormatError);
}

}  // namespace boomBirds


namespace boomBirds {
namespace {

// ============================================================================
// Legacy old replay converter helpers
// ============================================================================

std::vector<std::string> legacySampleRows() {
    const std::vector<std::string> rows = splitLines(readTextFile(fixturePath("legacy_frames_20261226.jsonl")));
    EXPECT_GE(rows.size(), 2u);
    return rows;
}

std::string gridJson(const std::vector<std::string>& cells, std::size_t zones) {
    std::string out = "[";
    for (std::size_t row = 0; row < zones; ++row) {
        if (row != 0) {
            out += ",";
        }
        out += "[";
        for (std::size_t column = 0; column < zones; ++column) {
            if (column != 0) {
                out += ",";
            }
            out += cells[row * zones + column];
        }
        out += "]";
    }
    out += "]";
    return out;
}

std::vector<std::string> constantCells(const std::string& value, std::size_t count) {
    return std::vector<std::string>(count, value);
}

std::string booleanGridJson(std::size_t zones, std::size_t falseIndex) {
    std::vector<std::string> cells(zones * zones, "true");
    if (falseIndex < cells.size()) {
        cells[falseIndex] = "false";
    }
    return gridJson(cells, zones);
}

std::string inlineTofFields(const std::string& stamp, const std::string& encoding, const std::string& valuesJson,
                            const std::string& validJson, bool noReturn) {
    std::string fields = ",\"tof\":{\"stamp\":" + stamp + ",\"encoding\":\"" + encoding + "\",\"values\":" +
                         valuesJson;
    if (!validJson.empty()) {
        fields += ",\"valid\":" + validJson;
    }
    fields += ",\"no_return\":";
    fields += noReturn ? "true" : "false";
    fields += "}";
    return fields;
}

void expectLegacyError(const std::filesystem::path& directory, const std::string& content,
                       const std::string& expectedField, const std::string& expectedText,
                       const OldReplayConversionOptions& options = {}, bool expectLine = true) {
    const std::filesystem::path path = directory / "bad_legacy.jsonl";
    writeTextFile(path, content);
    try {
        (void)convertOldReplayFile(path, options);
        ADD_FAILURE() << "expected OldReplayConversionError for content: " << content.substr(0, 200);
    } catch (const OldReplayConversionError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("bad_legacy.jsonl"), std::string::npos) << message;
        if (expectLine) {
            EXPECT_NE(message.find("line="), std::string::npos) << message;
        }
        if (!expectedField.empty()) {
            EXPECT_NE(message.find(expectedField), std::string::npos) << message;
        }
        if (!expectedText.empty()) {
            EXPECT_NE(message.find(expectedText), std::string::npos) << message;
        }
    }
}

OldReplayConversionOptions legacyOptions(const std::string& calibrationVersion = "legacy-cal") {
    OldReplayConversionOptions options;
    options.metadata.calibrationVersion = calibrationVersion;
    return options;
}

int runReplayInProcess(const std::filesystem::path& replayFile, const std::filesystem::path& outputDirectory) {
    app::CommonOptions options;
    options.mode = config::ApplicationMode::Replay;
    options.configPath = (onboardRoot() / "config" / "runtime" / "replay.yaml").string();
    options.replayFile = replayFile.string();
    options.outputDir = outputDirectory.string();
    return app::runReplay(options);
}

struct ProcessResult {
    int exitCode{-1};
    std::string output;
    std::string error;
};

ProcessResult runProcess(const std::string& command, const std::filesystem::path& stdoutPath,
                         const std::filesystem::path& stderrPath) {
    const std::string fullCommand = command + " >\"" + stdoutPath.string() + "\" 2>\"" + stderrPath.string() + "\"";
    const int status = std::system(fullCommand.c_str());
    ProcessResult result;
    if (status == -1) {
        result.exitCode = -1;
    } else if (WIFEXITED(status)) {
        result.exitCode = WEXITSTATUS(status);
    } else {
        result.exitCode = 128 + WTERMSIG(status);
    }
    result.output = readTextFile(stdoutPath);
    result.error = readTextFile(stderrPath);
    return result;
}

std::filesystem::path replayConvertBinary() {
    std::error_code error;
    const std::filesystem::path self = std::filesystem::read_symlink("/proc/self/exe", error);
    if (error) {
        return {};
    }
    return self.parent_path().parent_path() / "bb_replay_convert";
}

// ============================================================================
// Old replay converter: historical synthetic sample
// ============================================================================

TEST(LegacyReplayConverterTest, ConvertsHistoricalSyntheticSampleDeterministically) {
    const std::filesystem::path input = fixturePath("legacy_frames_20261226.jsonl");
    ASSERT_TRUE(std::filesystem::exists(input));
    const std::string rawInput = readTextFile(input);
    EXPECT_NE(rawInput.find("\"attitude_wxyz\""), std::string::npos);
    EXPECT_EQ(rawInput.find("\"kind\":\"metadata\""), std::string::npos);

    const OldReplayConversionResult result = convertOldReplayFile(input);
    const ReplayMetadata& metadata = result.file.metadata;
    EXPECT_EQ(metadata.schema, "bb.replay.v1");
    EXPECT_EQ(metadata.recordedAtWall, "unknown");
    EXPECT_EQ(metadata.vehicleId, 0u);
    EXPECT_EQ(metadata.platform, "unknown");
    EXPECT_EQ(metadata.applicationMode, "replay");
    EXPECT_EQ(metadata.gitBaseline, "unknown");
    EXPECT_EQ(metadata.gitDirty, "unknown");
    EXPECT_EQ(metadata.submoduleStatus, "unknown");
    EXPECT_EQ(metadata.buildType, "unknown");
    EXPECT_EQ(metadata.calibrationVersion, "unknown");
    EXPECT_EQ(metadata.missionName, "unknown");
    EXPECT_EQ(metadata.scenario, "legacy_replay");
    EXPECT_EQ(metadata.timeSource, "legacy_replay_seconds");
    EXPECT_EQ(metadata.inputSource, "legacy_frames_jsonl");

    const OldReplayConversionReport& report = result.report;
    EXPECT_EQ(report.rows, 12u);
    EXPECT_EQ(report.telemetryEvents, 12u);
    EXPECT_EQ(report.tmfEvents, 0u);
    EXPECT_FALSE(report.hasTmf);
    EXPECT_EQ(report.ignoredImageArrays, 0u);
    EXPECT_EQ(report.unknownFieldValues, 0u);
    EXPECT_EQ(report.droppedTruthFieldValues, 0u);
    EXPECT_EQ(report.epochTransitions, 0u);
    EXPECT_EQ(report.firstEpoch, 1u);
    EXPECT_EQ(report.lastEpoch, 1u);

    ASSERT_EQ(result.file.events.size(), 12u);
    for (std::size_t index = 0; index < result.file.events.size(); ++index) {
        const ReplayEvent& event = result.file.events[index];
        ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(event.payload));
        const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(event.payload);
        const double expectedTime = 2.0 + 0.04 * static_cast<double>(index);
        EXPECT_EQ(event.availableTime.nanoseconds(), at(expectedTime).nanoseconds());
        EXPECT_EQ(telemetry.header.sampleTime.nanoseconds(), at(expectedTime).nanoseconds());
        EXPECT_EQ(telemetry.header.receiveTime.nanoseconds(), at(expectedTime).nanoseconds());
        EXPECT_EQ(telemetry.header.publishTime.nanoseconds(), at(expectedTime).nanoseconds());
        EXPECT_EQ(telemetry.header.sequence, static_cast<std::uint64_t>(index + 1));
        EXPECT_EQ(telemetry.header.epoch, 1u);
        EXPECT_EQ(telemetry.header.sourceId, 0u);
        EXPECT_EQ(telemetry.header.sessionId, 0u);
        EXPECT_TRUE(telemetry.header.valid);
        EXPECT_TRUE(telemetry.linkConnected);
        EXPECT_FALSE(telemetry.landedKnown);
        EXPECT_FALSE(telemetry.landed);
        EXPECT_FALSE(telemetry.px4VelocityEstimateValid);
        EXPECT_TRUE(telemetry.px4VelocityNedMps.isZero(0.0));
        EXPECT_EQ(telemetry.px4RestartEpoch, 0u);
        EXPECT_EQ(telemetry.frameResetEpoch, 0u);
        EXPECT_NEAR(std::abs(telemetry.attitudeBodyFluToWorldEnu.w()), 1.0, 1e-12);
        EXPECT_NEAR(telemetry.attitudeBodyFluToWorldEnu.x(), 0.0, 1e-12);
        EXPECT_NEAR(telemetry.attitudeBodyFluToWorldEnu.y(), 0.0, 1e-12);
        EXPECT_NEAR(telemetry.attitudeBodyFluToWorldEnu.z(), 0.0, 1e-12);
    }
    EXPECT_FALSE(std::get<VehicleTelemetry>(result.file.events[0].payload).armed);
    EXPECT_FALSE(std::get<VehicleTelemetry>(result.file.events[0].payload).offboard);
    EXPECT_FALSE(std::get<VehicleTelemetry>(result.file.events[1].payload).armed);
    EXPECT_TRUE(std::get<VehicleTelemetry>(result.file.events[1].payload).offboard);
    EXPECT_TRUE(std::get<VehicleTelemetry>(result.file.events[2].payload).armed);
    EXPECT_TRUE(std::get<VehicleTelemetry>(result.file.events[2].payload).offboard);
    EXPECT_FALSE(std::get<VehicleTelemetry>(result.file.events[11].payload).armed);
    EXPECT_TRUE(std::get<VehicleTelemetry>(result.file.events[11].payload).offboard);

    TempDir temp;
    const std::filesystem::path firstOutput = temp.path() / "first.jsonl";
    const std::filesystem::path secondOutput = temp.path() / "second.jsonl";
    ASSERT_NO_THROW(writeReplayFile(firstOutput, result.file));
    const OldReplayConversionResult again = convertOldReplayFile(input);
    ASSERT_NO_THROW(writeReplayFile(secondOutput, again.file));
    expectByteEqual(firstOutput, secondOutput);
    const ReplayFile loaded = loadReplayFile(firstOutput);
    ASSERT_EQ(loaded.events.size(), 12u);
    EXPECT_EQ(loaded.metadata.schema, "bb.replay.v1");
    EXPECT_EQ(loaded.metadata.inputSource, "legacy_frames_jsonl");
    // 转换输出可被 bb.replay.v1 加载器读取，且不含旧字段名/真值。
    const std::string outputText = readTextFile(firstOutput);
    EXPECT_EQ(outputText.find("\"attitude_wxyz\""), std::string::npos);
    EXPECT_EQ(outputText.find("\"imu_frd\""), std::string::npos);
    EXPECT_EQ(outputText.find("\"tx\""), std::string::npos);
}

TEST(LegacyReplayConverterTest, AppliesLegacyAttitudeInterpretationAndMetadataOverrides) {
    const std::vector<std::string> rows = legacySampleRows();
    ASSERT_GE(rows.size(), 2u);
    TempDir temp;
    // PX4 四元数 yaw=0.5 rad（w=cos.25,z=sin.25）：旧 px4Telemetry 用 _FLIP R _FLIP 得到偏航 -0.5 rad。
    const std::string yawRow = replaceFirst(
        rows[0], "\"attitude_wxyz\":[1.0,0.0,0.0,0.0]",
        "\"attitude_wxyz\":[0.9689124217106447,0.0,0.0,0.24740395925452294]");
    const std::filesystem::path rowPath = temp.path() / "attitude_row.jsonl";
    writeTextFile(rowPath, yawRow + "\n");
    const OldReplayConversionResult result = convertOldReplayFile(rowPath, legacyOptions());
    ASSERT_EQ(result.file.events.size(), 1u);
    const Quaternion actual = std::get<VehicleTelemetry>(result.file.events[0].payload).attitudeBodyFluToWorldEnu;
    const Quaternion expected = rotationFromYaw(-0.5);
    EXPECT_NEAR(std::abs(actual.dot(expected)), 1.0, 1e-9);
    EXPECT_NEAR(actual.norm(), 1.0, 1e-12);

    // 元数据显式覆盖：不读取墙钟，所有字段来自输入/选项。
    OldReplayConversionOptions options;
    options.metadata.recordedAtWall = "2026-12-26T15:55:00Z";
    options.metadata.vehicleId = 7;
    options.metadata.platform = "linux_x86_64";
    options.metadata.calibrationVersion = "cad-175g-v1";
    options.metadata.missionName = "legacy-flat";
    options.metadata.scenario = "flat-replay";
    const std::filesystem::path samplePath = fixturePath("legacy_frames_20261226.jsonl");
    const OldReplayConversionResult overridden = convertOldReplayFile(samplePath, options);
    EXPECT_EQ(overridden.file.metadata.recordedAtWall, "2026-12-26T15:55:00Z");
    EXPECT_EQ(overridden.file.metadata.vehicleId, 7u);
    EXPECT_EQ(overridden.file.metadata.platform, "linux_x86_64");
    EXPECT_EQ(overridden.file.metadata.calibrationVersion, "cad-175g-v1");
    EXPECT_EQ(overridden.file.metadata.missionName, "legacy-flat");
    EXPECT_EQ(overridden.file.metadata.scenario, "flat-replay");
    EXPECT_EQ(overridden.file.metadata.applicationMode, "replay");
    EXPECT_EQ(overridden.file.metadata.timeSource, "legacy_replay_seconds");
    EXPECT_EQ(overridden.file.metadata.inputSource, "legacy_frames_jsonl");
    EXPECT_EQ(overridden.file.metadata.gitBaseline, "unknown");
    EXPECT_EQ(overridden.file.metadata.buildType, "unknown");
}

// ============================================================================
// Inline TofFrame-compatible extension (encoding / mask / no_return)
// ============================================================================

TEST(LegacyReplayConverterTest, ConvertsInlineTofSlantMillimetersAndDropsTruthFields) {
    const std::vector<std::string> rows = legacySampleRows();
    TempDir temp;
    std::vector<std::string> values = constantCells("1000", 256);
    values[3] = "0";
    values[5] = "65535";
    const std::string valid = booleanGridJson(16, 5);
    std::string row = appendRowFields(
        rows[0], inlineTofFields("1.98", "slant_mm", gridJson(values, 16), valid, false) +
                     ",\"landed\":true,\"epoch\":2,\"tx\":12.5,\"truth\":\"forbidden\",\"foo\":1");
    const std::filesystem::path path = temp.path() / "inline_slant.jsonl";
    writeTextFile(path, row + "\n");
    const OldReplayConversionOptions options = legacyOptions("legacy-cal");
    const OldReplayConversionResult result = convertOldReplayFile(path, options);
    const OldReplayConversionReport& report = result.report;
    EXPECT_EQ(report.rows, 1u);
    EXPECT_EQ(report.telemetryEvents, 1u);
    EXPECT_EQ(report.tmfEvents, 1u);
    EXPECT_TRUE(report.hasTmf);
    EXPECT_EQ(report.droppedTruthFieldValues, 2u);
    EXPECT_EQ(report.droppedTruthFields, (std::vector<std::string>{"truth", "tx"}));
    EXPECT_EQ(report.unknownFieldValues, 1u);
    EXPECT_EQ(report.unknownFields, (std::vector<std::string>{"foo"}));
    EXPECT_EQ(report.firstEpoch, 2u);
    EXPECT_EQ(report.lastEpoch, 2u);
    ASSERT_EQ(result.file.events.size(), 2u);
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(result.file.events[0].payload));
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(result.file.events[1].payload));
    const VehicleTelemetry& telemetry = std::get<VehicleTelemetry>(result.file.events[0].payload);
    EXPECT_EQ(telemetry.header.epoch, 2u);
    EXPECT_TRUE(telemetry.landedKnown);
    EXPECT_TRUE(telemetry.landed);
    const TmfRawFrame& frame = std::get<TmfRawFrame>(result.file.events[1].payload);
    EXPECT_EQ(result.file.events[1].availableTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(frame.header.sampleTime.nanoseconds(), at(1.98).nanoseconds());
    EXPECT_EQ(frame.header.receiveTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(frame.header.publishTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(frame.header.epoch, 2u);
    EXPECT_EQ(frame.header.sequence, 1u);
    EXPECT_EQ(frame.zonesPerSide, 16u);
    EXPECT_EQ(frame.encoding, TmfEncoding::SlantMillimeters);
    EXPECT_EQ(frame.sourceKind, TmfSourceKind::Replay);
    EXPECT_FALSE(frame.noReturnConfirmed);
    EXPECT_EQ(frame.calibrationVersion, "legacy-cal");
    ASSERT_EQ(frame.encodedValues.size(), 256u);
    ASSERT_EQ(frame.zoneValidMask.size(), 256u);
    EXPECT_EQ(frame.encodedValues[0], 1000.0f);
    EXPECT_EQ(frame.encodedValues[3], 0.0f);
    EXPECT_EQ(frame.encodedValues[5], 65535.0f);
    EXPECT_EQ(frame.zoneValidMask[5], 0u);
    EXPECT_EQ(frame.zoneValidMask[0], 1u);

    // 写出/读回后真值/未知字段绝不出现在 bb.replay.v1 中。
    const std::filesystem::path output = temp.path() / "inline_slant_out.jsonl";
    ASSERT_NO_THROW(writeReplayFile(output, result.file));
    const std::string text = readTextFile(output);
    EXPECT_EQ(text.find("\"tx\""), std::string::npos);
    EXPECT_EQ(text.find("\"truth\""), std::string::npos);
    EXPECT_EQ(text.find("forbidden"), std::string::npos);
    EXPECT_EQ(text.find("\"foo\""), std::string::npos);
    EXPECT_EQ(text.find("attitude_wxyz"), std::string::npos);
    const ReplayFile loaded = loadReplayFile(output);
    ASSERT_EQ(loaded.events.size(), 2u);
    const TmfRawFrame& loadedFrame = std::get<TmfRawFrame>(loaded.events[1].payload);
    EXPECT_EQ(loadedFrame.encodedValues[5], 65535.0f);
    EXPECT_EQ(loadedFrame.zoneValidMask[5], 0u);
}

TEST(LegacyReplayConverterTest, ConvertsInlineTofAxialEncodingsMaskAndNoReturn) {
    const std::vector<std::string> rows = legacySampleRows();
    TempDir temp;
    // axial_m：有限米值 + null(->NaN) + valid 掩码 + no_return=true。
    {
        std::vector<std::string> values = constantCells("0.0", 256);
        values[0] = "1.25";
        values[1] = "null";
        values[2] = "0.5";
        const std::string valid = booleanGridJson(16, 1);
        const std::string row = appendRowFields(
            rows[0], inlineTofFields("1.99", "axial_m", gridJson(values, 16), valid, true));
        const std::filesystem::path path = temp.path() / "inline_axial_m.jsonl";
        writeTextFile(path, row + "\n");
        const OldReplayConversionResult result = convertOldReplayFile(path, legacyOptions());
        ASSERT_EQ(result.file.events.size(), 2u);
        ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(result.file.events[1].payload));
        const TmfRawFrame& frame = std::get<TmfRawFrame>(result.file.events[1].payload);
        EXPECT_EQ(frame.encoding, TmfEncoding::AxialMeters);
        EXPECT_EQ(frame.zonesPerSide, 16u);
        EXPECT_EQ(frame.encodedValues[0], 1.25f);
        EXPECT_TRUE(std::isnan(frame.encodedValues[1]));
        EXPECT_EQ(frame.encodedValues[2], 0.5f);
        EXPECT_EQ(frame.encodedValues[3], 0.0f);
        ASSERT_EQ(frame.zoneValidMask.size(), 256u);
        EXPECT_EQ(frame.zoneValidMask[0], 1u);
        EXPECT_EQ(frame.zoneValidMask[1], 0u);
        EXPECT_TRUE(frame.noReturnConfirmed);
        const std::filesystem::path output = temp.path() / "inline_axial_m_out.jsonl";
        ASSERT_NO_THROW(writeReplayFile(output, result.file));
        const ReplayFile loaded = loadReplayFile(output);
        const TmfRawFrame& loadedFrame = std::get<TmfRawFrame>(loaded.events[1].payload);
        EXPECT_TRUE(std::isnan(loadedFrame.encodedValues[1]));
        EXPECT_EQ(loadedFrame.zoneValidMask[1], 0u);
        EXPECT_TRUE(loadedFrame.noReturnConfirmed);
    }
    // axial_mm：原始毫米整数码值；无 valid 时 mask 为空（来源未提供有效性位）。
    {
        std::vector<std::string> values = constantCells("1000", 256);
        values[0] = "1234";
        values[1] = "0";
        values[2] = "65535";
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("2.0", "axial_mm", gridJson(values, 16), "", false));
        const std::filesystem::path path = temp.path() / "inline_axial_mm.jsonl";
        writeTextFile(path, row + "\n");
        const OldReplayConversionResult result = convertOldReplayFile(path, legacyOptions());
        ASSERT_EQ(result.file.events.size(), 2u);
        const TmfRawFrame& frame = std::get<TmfRawFrame>(result.file.events[1].payload);
        EXPECT_EQ(frame.encoding, TmfEncoding::AxialMillimeters);
        EXPECT_EQ(frame.encodedValues[0], 1234.0f);
        EXPECT_EQ(frame.encodedValues[1], 0.0f);
        EXPECT_EQ(frame.encodedValues[2], 65535.0f);
        EXPECT_TRUE(frame.zoneValidMask.empty());
        EXPECT_FALSE(frame.noReturnConfirmed);
        EXPECT_EQ(frame.header.sampleTime.nanoseconds(), at(2.0).nanoseconds());
    }
}

TEST(LegacyReplayConverterTest, RejectsMalformedInlineTofAndRowFields) {
    const std::vector<std::string> rows = legacySampleRows();
    TempDir temp;
    const std::filesystem::path& dir = temp.path();
    const std::string goodValues = gridJson(constantCells("1000", 256), 16);

    // 值数组 16 行但仅 15 列（非方阵）。
    {
        // 16 行但仅 15 列。
        std::string values = "[";
        for (std::size_t r = 0; r < 16; ++r) {
            if (r != 0) {
                values += ",";
            }
            values += "[";
            for (std::size_t c = 0; c < 15; ++c) {
                if (c != 0) {
                    values += ",";
                }
                values += "1000";
            }
            values += "]";
        }
        values += "]";
        const std::string row = appendRowFields(rows[0], inlineTofFields("1.99", "slant_mm", values, "", false));
        expectLegacyError(dir, row + "\n", "tof.values", "16x16");
    }
    {
        // valid 尺寸不符。
        std::string valid = "[";
        for (std::size_t r = 0; r < 15; ++r) {
            if (r != 0) {
                valid += ",";
            }
            valid += "[";
            for (std::size_t c = 0; c < 16; ++c) {
                if (c != 0) {
                    valid += ",";
                }
                valid += "true";
            }
            valid += "]";
        }
        valid += "]";
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("1.99", "slant_mm", goodValues, valid, false));
        expectLegacyError(dir, row + "\n", "tof.valid", "boolean mask");
    }
    {
        std::vector<std::string> values = constantCells("1000", 256);
        values[0] = "70000";
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("1.99", "slant_mm", gridJson(values, 16), "", false));
        expectLegacyError(dir, row + "\n", "tof.values[0][0]", "integer raw code");
    }
    {
        std::vector<std::string> values = constantCells("1000", 256);
        values[0] = "null";
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("1.99", "slant_mm", gridJson(values, 16), "", false));
        expectLegacyError(dir, row + "\n", "tof.values[0][0]", "null is not allowed");
    }
    {
        std::vector<std::string> values = constantCells("1000", 256);
        values[0] = "1.5";
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("1.99", "axial_mm", gridJson(values, 16), "", false));
        expectLegacyError(dir, row + "\n", "tof.values[0][0]", "integer raw code");
    }
    {
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("1.99", "furlong", goodValues, "", false));
        expectLegacyError(dir, row + "\n", "tof.encoding", "unknown TMF encoding");
    }
    {
        // TMF 采样时刻晚于行 stamp（旧 TofInput 会判 invalid capture time）。
        const std::string row =
            appendRowFields(rows[0], inlineTofFields("2.5", "slant_mm", goodValues, "", false));
        expectLegacyError(dir, row + "\n", "tof.stamp", "within [row stamp - 0.200 s, row stamp]");
    }
    {
        // 同时给 tof 与 images 视为歧义输入。
        const std::string row = appendRowFields(
            rows[0], inlineTofFields("1.99", "slant_mm", goodValues, "", false) +
                         ",\"images\":\"legacy_tof_images.npz\"");
        expectLegacyError(dir, row + "\n", "tof", "both inline tof and images");
    }
    // row 自身字段错误。
    expectLegacyError(dir, "\n", "", "no legacy replay rows", {}, false);
    expectLegacyError(dir, "{not json\n", "", "invalid JSON");
    expectLegacyError(dir, rows[0] + "\n" + rows[0] + "\n", "stamp", "strictly increasing");
    expectLegacyError(dir, rows[0] + "\n" + replaceFirst(rows[1], "\"stamp\":2.04", "\"stamp\":2.16") + "\n", "stamp",
                      "150 ms");
    expectLegacyError(dir, replaceFirst(rows[0], "\"attitude_wxyz\":[1.0,0.0,0.0,0.0],", "") + "\n",
                      "attitude_wxyz", "missing required");
    expectLegacyError(dir, replaceFirst(rows[0], "\"attitude_wxyz\":[1.0,0.0,0.0,0.0]", "\"attitude_wxyz\":[2.0,0.0,0.0,0.0]") + "\n",
                      "attitude_wxyz", "norm");
    expectLegacyError(dir, replaceFirst(rows[0], "\"imu_frd\":[[1.94,", "\"imu_frd\":[[2.0,") + "\n", "imu_frd",
                      "strictly increasing");
    expectLegacyError(dir, replaceFirst(rows[0], "\"dt\":0.04", "\"dt\":0.001") + "\n", "dt", "[0.005, 0.15]");
    expectLegacyError(dir, replaceFirst(rows[0], "\"distance\":0.03", "\"distance\":6.5") + "\n", "distance",
                      "(0, 6]");
    expectLegacyError(dir, replaceFirst(rows[0], "\"distance\":0.03", "\"distance\":.nan") + "\n", "distance",
                      "finite");
    expectLegacyError(dir, replaceFirst(rows[0], "\"quality\":200", "\"quality\":300") + "\n", "quality",
                      "[0, 255]");
    expectLegacyError(dir, replaceFirst(rows[0], "\"quality\":200", "\"quality\":true") + "\n", "quality",
                      "integer");
    expectLegacyError(dir, replaceFirst(rows[0], "\"armed\":false", "\"armed\":\"false\"") + "\n", "armed",
                      "boolean");
    // 真实 Gazebo 调试 frames.jsonl / 新格式 metadata 行不是旧回放格式：明确拒绝。
    expectLegacyError(dir, "{\"t\":0.0,\"x\":1.0,\"y\":2.0,\"z\":0.0,\"yaw\":0.0,\"imu_flu\":[0,0,0,0,0,9.8]}\n",
                      "stamp", "missing required");
    expectLegacyError(dir, splitLines(readTextFile(fixturePath("fixture_replay_v1.jsonl")))[0] + "\n", "stamp",
                      "missing required");

    // 选项/元数据错误。
    OldReplayConversionOptions badEpoch;
    badEpoch.defaultEpoch = 0;
    EXPECT_THROW(convertOldReplayFile(fixturePath("legacy_frames_20261226.jsonl"), badEpoch), std::invalid_argument);
    OldReplayConversionOptions badSchema;
    badSchema.metadata.schema = "bb.replay.v0";
    EXPECT_THROW(convertOldReplayFile(fixturePath("legacy_frames_20261226.jsonl"), badSchema),
                 OldReplayConversionError);
    EXPECT_THROW(convertOldReplayFile(dir / "missing_legacy.jsonl"), OldReplayConversionError);
}

TEST(LegacyReplayConverterTest, HandlesImagesNpzTofAndSkipsFrontTag) {
    const std::filesystem::path input = fixturePath("legacy_frames_images.jsonl");
    const OldReplayConversionResult result = convertOldReplayFile(input, legacyOptions());
    const OldReplayConversionReport& report = result.report;
    EXPECT_EQ(report.rows, 2u);
    EXPECT_EQ(report.telemetryEvents, 2u);
    EXPECT_EQ(report.tmfEvents, 2u);
    EXPECT_TRUE(report.hasTmf);
    EXPECT_EQ(report.ignoredImageArrays, 4u);  // 每行 npz 含 front + tag 两个图像数组
    ASSERT_EQ(result.file.events.size(), 4u);
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(result.file.events[0].payload));
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(result.file.events[1].payload));
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(result.file.events[2].payload));
    ASSERT_TRUE(std::holds_alternative<TmfRawFrame>(result.file.events[3].payload));
    const TmfRawFrame& first = std::get<TmfRawFrame>(result.file.events[1].payload);
    EXPECT_EQ(result.file.events[1].availableTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(first.header.sampleTime.nanoseconds(), at(1.98).nanoseconds());
    EXPECT_EQ(first.header.receiveTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(first.header.publishTime.nanoseconds(), at(2.0).nanoseconds());
    EXPECT_EQ(first.header.sequence, 1u);
    EXPECT_EQ(first.header.epoch, 1u);
    EXPECT_EQ(first.zonesPerSide, 16u);
    EXPECT_EQ(first.encoding, TmfEncoding::SlantMillimeters);
    EXPECT_EQ(first.sourceKind, TmfSourceKind::Replay);
    EXPECT_EQ(first.calibrationVersion, "legacy-cal");
    EXPECT_FALSE(first.noReturnConfirmed);
    EXPECT_TRUE(first.zoneValidMask.empty());
    ASSERT_EQ(first.encodedValues.size(), 256u);
    EXPECT_EQ(first.encodedValues[0], 1500.0f);
    EXPECT_EQ(first.encodedValues[1], 0.0f);
    EXPECT_EQ(first.encodedValues[2], 65535.0f);
    EXPECT_EQ(first.encodedValues[16], 1234.0f);
    EXPECT_EQ(first.encodedValues[255], 2300.0f);
    const TmfRawFrame& second = std::get<TmfRawFrame>(result.file.events[3].payload);
    EXPECT_EQ(second.header.sequence, 2u);
    EXPECT_EQ(second.header.sampleTime.nanoseconds(), at(2.02).nanoseconds());
    EXPECT_EQ(result.file.events[3].availableTime.nanoseconds(), at(2.04).nanoseconds());

    TempDir temp;
    const std::filesystem::path output = temp.path() / "images_out.jsonl";
    ASSERT_NO_THROW(writeReplayFile(output, result.file));
    const std::string text = readTextFile(output);
    EXPECT_EQ(text.find("\"front\""), std::string::npos);
    EXPECT_EQ(text.find("\"tag\""), std::string::npos);
    EXPECT_EQ(text.find("legacy_tof_images"), std::string::npos);

    // npz 无 tof：不生成 TMF 事件，只统计被忽略的 front 数组。
    const std::vector<std::string> rows = splitLines(readTextFile(fixturePath("legacy_frames_images.jsonl")));
    ASSERT_GE(rows.size(), 1u);
    const std::string frontOnlyRow = replaceFirst(
        rows[0], "\"images\":\"legacy_tof_images.npz\"",
        "\"images\":\"" + fixturePath("legacy_front_only.npz").string() + "\"");
    const std::filesystem::path frontOnlyPath = temp.path() / "front_only.jsonl";
    writeTextFile(frontOnlyPath, frontOnlyRow + "\n");
    const OldReplayConversionResult frontOnly = convertOldReplayFile(frontOnlyPath, legacyOptions());
    EXPECT_EQ(frontOnly.report.rows, 1u);
    EXPECT_EQ(frontOnly.report.tmfEvents, 0u);
    EXPECT_FALSE(frontOnly.report.hasTmf);
    EXPECT_EQ(frontOnly.report.ignoredImageArrays, 1u);
    ASSERT_EQ(frontOnly.file.events.size(), 1u);
    ASSERT_TRUE(std::holds_alternative<VehicleTelemetry>(frontOnly.file.events[0].payload));

    // 缺 tof_stamp、缺 images 文件、坏 npz 均明确报错。
    const std::string missingToFStamp =
        replaceFirst(rows[0], "\"tof_stamp\":1.98,", "");
    const std::filesystem::path missingStampPath = temp.path() / "bad_tof_stamp.jsonl";
    writeTextFile(missingStampPath, missingToFStamp + "\n");
    try {
        (void)convertOldReplayFile(missingStampPath, legacyOptions());
        ADD_FAILURE() << "expected missing tof_stamp error";
    } catch (const OldReplayConversionError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("tof_stamp"), std::string::npos) << message;
    }
    const std::string missingImages = replaceFirst(rows[0], "legacy_tof_images.npz", "missing_legacy_images.npz");
    expectLegacyError(temp.path(), missingImages + "\n", "images", "cannot read images file");
    writeTextFile(temp.path() / "bad.npz", "not a zip/npz");
    const std::string badNpz = replaceFirst(rows[0], "legacy_tof_images.npz", "bad.npz");
    expectLegacyError(temp.path(), badNpz + "\n", "images", "invalid images npz");
}

TEST(LegacyReplayConverterTest, HandlesEpochExtensionAndDropsTruthFields) {
    const std::vector<std::string> rows = legacySampleRows();
    TempDir temp;
    // 旧样本无 epoch 字段：默认 epoch 1；可选行内 epoch 保留跨代（允许新 epoch 重新计时）。
    const std::string epoch3Row0 = appendRowFields(rows[0], ",\"epoch\":3");
    const std::string epoch3Row1 = appendRowFields(rows[1], ",\"epoch\":3");
    const std::filesystem::path path = temp.path() / "epoch_rows.jsonl";
    writeTextFile(path, rows[0] + "\n" + rows[1] + "\n" + epoch3Row0 + "\n" + epoch3Row1 + "\n");
    const OldReplayConversionResult result = convertOldReplayFile(path);
    EXPECT_EQ(result.report.rows, 4u);
    EXPECT_EQ(result.report.telemetryEvents, 4u);
    EXPECT_EQ(result.report.epochTransitions, 1u);
    EXPECT_EQ(result.report.firstEpoch, 1u);
    EXPECT_EQ(result.report.lastEpoch, 3u);
    const ReplayEpochAnalysis analysis = analyzeReplayEpochs(result.file);
    ASSERT_TRUE(analysis.ok) << analysis.message;
    EXPECT_EQ(analysis.timeline.eventEpochs, (std::vector<std::uint64_t>{1, 1, 3, 3}));
    EXPECT_EQ(analysis.timeline.transitions, 1u);
    EXPECT_EQ(result.file.events[2].availableTime.nanoseconds(), at(2.0).nanoseconds());
    const std::filesystem::path output = temp.path() / "epoch_out.jsonl";
    ASSERT_NO_THROW(writeReplayFile(output, result.file));
    const ReplayFile loaded = loadReplayFile(output);
    ASSERT_EQ(loaded.events.size(), 4u);
    EXPECT_EQ(std::get<VehicleTelemetry>(loaded.events[3].payload).header.epoch, 3u);

    // 缺省 epoch 覆盖（--epoch 2 等价）：旧行没有 epoch 字段也可从 epoch 2 起播。
    OldReplayConversionOptions epochTwo;
    epochTwo.defaultEpoch = 2;
    const OldReplayConversionResult fromTwo = convertOldReplayFile(path, epochTwo);  // 行内 epoch 3 仍覆盖默认
    EXPECT_EQ(fromTwo.report.firstEpoch, 2u);
    EXPECT_EQ(fromTwo.report.lastEpoch, 3u);
    EXPECT_EQ(std::get<VehicleTelemetry>(fromTwo.file.events[0].payload).header.epoch, 2u);
    const std::filesystem::path twoRows = temp.path() / "two_rows.jsonl";
    writeTextFile(twoRows, rows[0] + "\n" + rows[1] + "\n");
    const OldReplayConversionResult onlyDefault = convertOldReplayFile(twoRows, epochTwo);
    EXPECT_EQ(onlyDefault.report.firstEpoch, 2u);
    EXPECT_EQ(onlyDefault.report.lastEpoch, 2u);
    EXPECT_EQ(onlyDefault.report.epochTransitions, 0u);
    EXPECT_EQ(std::get<VehicleTelemetry>(onlyDefault.file.events[0].payload).header.epoch, 2u);

    // epoch 回退与 epoch 0 拒绝。
    expectLegacyError(temp.path(), appendRowFields(rows[0], ",\"epoch\":3") + "\n" + rows[1] + "\n", "epoch",
                      "non-decreasing", epochTwo);
    expectLegacyError(temp.path(), rows[0] + "\n" + appendRowFields(rows[1], ",\"epoch\":0") + "\n", "epoch",
                      ">= 1");

    // 真值字段一律丢弃并计入报告；未知字段仅计数；输出不含这些字段/内容。
    const std::string truthRow =
        appendRowFields(rows[0], ",\"tx\":12.5,\"ty\":-3.5,\"truth\":\"secret-truth\",\"foo\":\"bar\"");
    const std::filesystem::path truthPath = temp.path() / "truth_row.jsonl";
    writeTextFile(truthPath, truthRow + "\n");
    const OldReplayConversionResult truthResult = convertOldReplayFile(truthPath);
    EXPECT_EQ(truthResult.report.droppedTruthFieldValues, 3u);
    EXPECT_EQ(truthResult.report.droppedTruthFields, (std::vector<std::string>{"truth", "tx", "ty"}));
    EXPECT_EQ(truthResult.report.unknownFieldValues, 1u);
    EXPECT_EQ(truthResult.report.unknownFields, (std::vector<std::string>{"foo"}));
    ASSERT_EQ(truthResult.file.events.size(), 1u);
    const std::filesystem::path truthOutput = temp.path() / "truth_out.jsonl";
    ASSERT_NO_THROW(writeReplayFile(truthOutput, truthResult.file));
    const std::string truthText = readTextFile(truthOutput);
    EXPECT_EQ(truthText.find("\"tx\""), std::string::npos);
    EXPECT_EQ(truthText.find("\"ty\""), std::string::npos);
    EXPECT_EQ(truthText.find("\"truth\""), std::string::npos);
    EXPECT_EQ(truthText.find("secret-truth"), std::string::npos);
    EXPECT_EQ(truthText.find("\"foo\""), std::string::npos);
    EXPECT_EQ(truthText.find("12.5"), std::string::npos);
}

// ============================================================================
// ReplayDriver epoch > 1 / multi-epoch L2 (in-process)
// ============================================================================

TEST(ReplayDriverCompatTest, ReplaysMultiEpochWithReanchorAndEpochAboveOne) {
    TempDir temp;
    ReplayFile multi;
    multi.metadata = makeMetadata();
    multi.events = {
        telemetryEvent(1, 0.02, 1),
        navigationEvent(1, 0.02, 1),
        telemetryEvent(1, 0.04, 2),
        navigationEvent(1, 0.04, 2),
        telemetryEvent(3, 0.02, 3),
        navigationEvent(3, 0.02, 3),
        telemetryEvent(3, 0.04, 4),
        navigationEvent(3, 0.04, 4),
    };
    const std::filesystem::path multiPath = temp.path() / "multi_epoch.jsonl";
    ASSERT_NO_THROW(writeReplayFile(multiPath, multi));
    const std::filesystem::path multiOut = temp.path() / "out_multi";
    const int multiExit = runReplayInProcess(multiPath, multiOut);
    const std::string multiSummary = readTextFile(multiOut / "replay-summary.json");
    EXPECT_NE(multiSummary.find("\"initial\": 1"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"final\": 3"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"epochTransitions\": 1"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"reanchors\": 1"), std::string::npos) << multiSummary;
    // 新 epoch 录制时间回退（0.02s < 当前 0.04s）：驱动把它平移到 t+period=0.06s 起算，运行时时钟始终单调。
    EXPECT_NE(multiSummary.find("\"rebases\": 1"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"lastRebaseShiftNs\": 40000000"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"staleEventsDropped\": 0"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"rejectedEpochInputs\": 0"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"delivered\": 8"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"telemetry\": 4"), std::string::npos) << multiSummary;
    EXPECT_NE(multiSummary.find("\"navigation\": 4"), std::string::npos) << multiSummary;
    EXPECT_EQ(multiExit, 3) << multiSummary;
    EXPECT_TRUE(std::filesystem::exists(multiOut / "commands.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(multiOut / "session.jsonl"));

    // 从 epoch > 1 起播：时钟初始 epoch 与首个事件 epoch 对齐，运行时不得因 epoch 不符拒收。
    ReplayFile high;
    high.metadata = makeMetadata();
    high.events = {
        telemetryEvent(5, 0.02, 1),
        navigationEvent(5, 0.02, 1),
        telemetryEvent(5, 0.04, 2),
        navigationEvent(5, 0.04, 2),
    };
    const std::filesystem::path highPath = temp.path() / "high_epoch.jsonl";
    ASSERT_NO_THROW(writeReplayFile(highPath, high));
    const std::filesystem::path highOut = temp.path() / "out_high";
    const int highExit = runReplayInProcess(highPath, highOut);
    const std::string highSummary = readTextFile(highOut / "replay-summary.json");
    EXPECT_NE(highSummary.find("\"initial\": 5"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"final\": 5"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"epochTransitions\": 0"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"reanchors\": 0"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"rebases\": 0"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"rejectedEpochInputs\": 0"), std::string::npos) << highSummary;
    EXPECT_NE(highSummary.find("\"delivered\": 4"), std::string::npos) << highSummary;
    EXPECT_EQ(highExit, 3) << highSummary;

    // 违规 epoch 顺序：驱动入口按输入错误退出 2，不产生 summary。
    const std::vector<std::string> lines = splitLines(readTextFile(fixturePath("fixture_replay_v1.jsonl")));
    ASSERT_GE(lines.size(), 5u);
    const std::string navEpoch2 = replaceFirst(lines[2], "\"epoch\":1", "\"epoch\":2");
    const std::filesystem::path badPath = temp.path() / "bad_epoch_order.jsonl";
    writeTextFile(badPath, lines[0] + "\n" + lines[1] + "\n" + navEpoch2 + "\n" + lines[3] + "\n");
    const std::filesystem::path badOut = temp.path() / "out_bad";
    const int badExit = runReplayInProcess(badPath, badOut);
    EXPECT_EQ(badExit, 2);
    EXPECT_FALSE(std::filesystem::exists(badOut / "replay-summary.json"));
}

TEST(ReplayDriverCompatTest, ReplaysConvertedLegacySampleWithEpochAboveOne) {
    TempDir temp;
    OldReplayConversionOptions options;
    options.defaultEpoch = 2;
    options.metadata.calibrationVersion = "legacy-cal";
    options.metadata.scenario = "legacy-flat";
    const OldReplayConversionResult converted =
        convertOldReplayFile(fixturePath("legacy_frames_20261226.jsonl"), options);
    const std::filesystem::path replayPath = temp.path() / "legacy_epoch2.jsonl";
    ASSERT_NO_THROW(writeReplayFile(replayPath, converted.file));
    const std::filesystem::path output = temp.path() / "out_legacy";
    const int exitCode = runReplayInProcess(replayPath, output);
    const std::string summary = readTextFile(output / "replay-summary.json");
    // 旧回放样本只有原始测量行（旧导航估计在旧 Python 内部完成，未迁移到新栈；转换器不伪造
    // NavigationState）：遥测从 epoch 2 正常交付，运行时在 armed+offboard 出现后因缺少新格式导航而
    // 以 navigation_timeout 闭锁（事件仍有剩余 -> exit 1）。这证明 epoch 2/availableTime 门控生效，
    // 同时如实暴露旧原始流无法在新栈闭环的语义差异。
    EXPECT_NE(summary.find("\"delivered\": 3"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"remaining\": 9"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"telemetry\": 3"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"navigation\": 0"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"initial\": 2"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"final\": 2"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"reanchors\": 0"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"rejectedEpochInputs\": 0"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"staleEventsDropped\": 0"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"applicationMode\": \"replay\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"inputSource\": \"legacy_frames_jsonl\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"reason\": \"navigation_timeout\""), std::string::npos) << summary;
    EXPECT_EQ(exitCode, 1) << summary;
}

// ============================================================================
// bb_replay_convert CLI (actual process, module-level L2)
// ============================================================================

TEST(BbReplayConvertCliTest, HelpUsageErrorAndExitCodes) {
    const std::filesystem::path binary = replayConvertBinary();
    if (binary.empty() || !std::filesystem::exists(binary)) {
        GTEST_SKIP() << "bb_replay_convert binary not built next to unit test binary: " << binary;
    }
    TempDir temp;
    const std::filesystem::path out = temp.path() / "stdout.txt";
    const std::filesystem::path err = temp.path() / "stderr.txt";
    const std::string quoted = "\"" + binary.string() + "\"";

    ProcessResult help = runProcess(quoted + " --help", out, err);
    EXPECT_EQ(help.exitCode, 0);
    EXPECT_NE(help.output.find("Usage:"), std::string::npos);
    EXPECT_NE(help.output.find("Exit codes: 0 success; 2 CLI usage/option error; 3 legacy input"), std::string::npos);

    ProcessResult missingInput = runProcess(quoted + " --output " + temp.path().string() + "/x.jsonl", out, err);
    EXPECT_EQ(missingInput.exitCode, 2);
    EXPECT_NE(missingInput.error.find("--input is required"), std::string::npos);

    ProcessResult unknown = runProcess(quoted + " --bogus 1", out, err);
    EXPECT_EQ(unknown.exitCode, 2);
    EXPECT_NE(unknown.error.find("unknown option"), std::string::npos);

    ProcessResult epochZero =
        runProcess(quoted + " --input " + fixturePath("legacy_frames_20261226.jsonl").string() +
                       " --output " + temp.path().string() + "/x.jsonl --epoch 0",
                   out, err);
    EXPECT_EQ(epochZero.exitCode, 2);
    EXPECT_NE(epochZero.error.find("--epoch must be >= 1"), std::string::npos);

    ProcessResult missingOutput =
        runProcess(quoted + " --input " + fixturePath("legacy_frames_20261226.jsonl").string() +
                       " --output " + temp.path().string() + "/no_such_dir/out.jsonl",
                   out, err);
    EXPECT_EQ(missingOutput.exitCode, 1);
    EXPECT_NE(missingOutput.error.find("output error"), std::string::npos);
}

TEST(BbReplayConvertCliTest, ConvertsSampleDeterministicallyAndRejectsCorruptInput) {
    const std::filesystem::path binary = replayConvertBinary();
    if (binary.empty() || !std::filesystem::exists(binary)) {
        GTEST_SKIP() << "bb_replay_convert binary not built next to unit test binary: " << binary;
    }
    TempDir temp;
    const std::filesystem::path out = temp.path() / "stdout.txt";
    const std::filesystem::path err = temp.path() / "stderr.txt";
    const std::string quoted = "\"" + binary.string() + "\"";
    const std::filesystem::path first = temp.path() / "first.jsonl";
    const std::filesystem::path second = temp.path() / "second.jsonl";
    const std::filesystem::path report = temp.path() / "report.json";
    const std::string args = " --input " + fixturePath("legacy_frames_20261226.jsonl").string() +
                             " --epoch 2 --scenario cli-legacy --calibration-version cli-cal --vehicle-id 1";

    ProcessResult run = runProcess(quoted + args + " --output " + first.string() + " --report " + report.string(),
                                   out, err);
    EXPECT_EQ(run.exitCode, 0) << run.error;
    EXPECT_EQ(run.error, "");
    EXPECT_NE(run.output.find("converted legacy replay: rows=12 telemetryEvents=12 tmfEvents=0"), std::string::npos)
        << run.output;
    ASSERT_TRUE(std::filesystem::exists(first));
    ASSERT_TRUE(std::filesystem::exists(report));
    const ReplayFile loaded = loadReplayFile(first);
    ASSERT_EQ(loaded.events.size(), 12u);
    EXPECT_EQ(loaded.metadata.scenario, "cli-legacy");
    EXPECT_EQ(loaded.metadata.calibrationVersion, "cli-cal");
    EXPECT_EQ(loaded.metadata.vehicleId, 1u);
    EXPECT_EQ(std::get<VehicleTelemetry>(loaded.events[0].payload).header.epoch, 2u);
    const std::string reportText = readTextFile(report);
    EXPECT_NE(reportText.find("\"rows\": 12"), std::string::npos) << reportText;
    EXPECT_NE(reportText.find("\"firstEpoch\": 2"), std::string::npos) << reportText;
    EXPECT_NE(reportText.find("\"droppedTruthFields\": []"), std::string::npos) << reportText;

    ProcessResult runAgain = runProcess(quoted + args + " --output " + second.string(), out, err);
    EXPECT_EQ(runAgain.exitCode, 0) << runAgain.error;
    expectByteEqual(first, second);

    // 损坏输入：退出 3、stderr 有 legacy replay error、不产生输出文件。
    const std::filesystem::path corrupt = temp.path() / "corrupt.jsonl";
    writeTextFile(corrupt, "{not json\n");
    const std::filesystem::path corruptOut = temp.path() / "corrupt_out.jsonl";
    ProcessResult bad = runProcess(quoted + " --input " + corrupt.string() + " --output " + corruptOut.string(),
                                   out, err);
    EXPECT_EQ(bad.exitCode, 3);
    EXPECT_NE(bad.error.find("legacy replay error"), std::string::npos) << bad.error;
    EXPECT_NE(bad.error.find("corrupt.jsonl"), std::string::npos) << bad.error;
    EXPECT_FALSE(std::filesystem::exists(corruptOut));

    // 不支持的旧格式（真实 Gazebo 调试 frames 行）：退出 3 并指明缺失字段。
    const std::filesystem::path debugFrames = temp.path() / "debug_frames.jsonl";
    writeTextFile(debugFrames,
                  "{\"t\":0.0,\"x\":1.0,\"y\":2.0,\"z\":0.0,\"yaw\":0.0,\"imu_flu\":[0,0,0,0,0,9.8]}\n");
    ProcessResult unsupported =
        runProcess(quoted + " --input " + debugFrames.string() + " --output " + (temp.path() / "u.jsonl").string(),
                   out, err);
    EXPECT_EQ(unsupported.exitCode, 3);
    EXPECT_NE(unsupported.error.find("stamp"), std::string::npos) << unsupported.error;
    EXPECT_NE(unsupported.error.find("missing required legacy replay field"), std::string::npos) << unsupported.error;
}

}  // namespace
}  // namespace boomBirds
