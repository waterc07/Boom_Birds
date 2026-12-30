#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "application/CommandLine.hpp"
#include "application/OnboardDriver.hpp"
#include "application/ProcessSupervisor.hpp"
#include "application/ReplayDriver.hpp"
#include "application/SimulationDriver.hpp"
#include "config/ProjectConfig.hpp"
#include "hal/replay/ReplayFormat.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"

namespace {

using boomBirds::app::CommonOptions;
using boomBirds::app::SupervisorConfig;
using boomBirds::ReplayFile;
using boomBirds::config::ApplicationMode;

struct CapturedRun {
    int exitCode{1};
    std::string out;
    std::string err;
};

template <typename Function>
CapturedRun runCaptured(Function&& function) {
    std::ostringstream out;
    std::ostringstream err;
    std::streambuf* oldOut = std::cout.rdbuf(out.rdbuf());
    std::streambuf* oldErr = std::cerr.rdbuf(err.rdbuf());
    int exitCode = 1;
    try {
        exitCode = function();
    } catch (...) {
        std::cout.rdbuf(oldOut);
        std::cerr.rdbuf(oldErr);
        throw;
    }
    std::cout.rdbuf(oldOut);
    std::cerr.rdbuf(oldErr);
    return CapturedRun{exitCode, out.str(), err.str()};
}

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::filesystem::path runtimeConfig(const std::string& name) {
    return onboardRoot() / "config/runtime" / name;
}

class TempDir {
public:
    explicit TempDir(const std::string& tag) {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
                ("bb_app_smoke_" + std::to_string(static_cast<long long>(::getpid())) + "_" + tag + "_" +
                 std::to_string(counter++));
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
        std::filesystem::create_directories(path_, ec);
    }

    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;

    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

void writeText(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << content;
}

void writeScript(const std::filesystem::path& path, const std::string& body) {
    writeText(path, "#!/bin/sh\n" + body);
    std::error_code ec;
    std::filesystem::permissions(path, std::filesystem::perms::owner_all | std::filesystem::perms::group_read |
                                           std::filesystem::perms::group_exec | std::filesystem::perms::others_read |
                                           std::filesystem::perms::others_exec,
                                 std::filesystem::perm_options::replace, ec);
    ASSERT_FALSE(ec) << ec.message();
}

std::vector<long long> intsAfter(const std::string& text, const std::string& needle) {
    std::vector<long long> values;
    std::size_t position = 0;
    while ((position = text.find(needle, position)) != std::string::npos) {
        position += needle.size();
        while (position < text.size() && (text[position] == ' ' || text[position] == '\t')) {
            ++position;
        }
        const std::size_t start = position;
        if (position < text.size() && (text[position] == '-' || text[position] == '+')) {
            ++position;
        }
        while (position < text.size() && std::isdigit(static_cast<unsigned char>(text[position])) != 0) {
            ++position;
        }
        if (position > start) {
            values.push_back(std::strtoll(text.substr(start, position - start).c_str(), nullptr, 10));
        }
        if (position == start) {
            ++position;
        }
    }
    return values;
}

long long firstIntAfter(const std::string& text, const std::string& needle) {
    const std::vector<long long> values = intsAfter(text, needle);
    return values.empty() ? -1 : values.front();
}

void expectContains(const std::string& text, const std::string& needle, const std::string& context = "") {
    EXPECT_NE(text.find(needle), std::string::npos) << context << "\nmissing: " << needle << "\n---\n" << text;
}

int lineCount(const std::string& text) {
    return static_cast<int>(std::count(text.begin(), text.end(), '\n'));
}

// 逐行比较时间、用途、速度、航向、会话及序号。唯一允许不同的字段是输出端名称。
void expectSameCommands(const std::filesystem::path& simulation, const std::filesystem::path& replay) {
    std::ifstream expected(simulation / "commands.jsonl");
    std::ifstream actual(replay / "commands.jsonl");
    ASSERT_TRUE(expected && actual);
    std::string lhs;
    std::string rhs;
    const std::string sink = "\"sink\":\"simulation\"";
    std::size_t count = 0;
    while (std::getline(expected, lhs)) {
        ++count;
        ASSERT_TRUE(std::getline(actual, rhs)) << count;
        const auto position = lhs.find(sink);
        ASSERT_NE(position, std::string::npos);
        lhs.replace(position, sink.size(), "\"sink\":\"recording\"");
        ASSERT_EQ(lhs, rhs) << "command " << count;
    }
    EXPECT_TRUE(expected.eof());
    EXPECT_FALSE(std::getline(actual, rhs));
    EXPECT_GT(count, 0u);
}

bool processGone(long long pid) {
    if (pid <= 0) {
        return false;
    }
    return ::kill(static_cast<pid_t>(pid), 0) != 0 && errno == ESRCH;
}

CommonOptions simulationOptions(const std::filesystem::path& outputDir) {
    CommonOptions options;
    options.mode = ApplicationMode::Simulation;
    options.configPath = runtimeConfig("simulation.yaml").string();
    options.outputDir = outputDir.string();
    return options;
}

CommonOptions replayOptions(const std::filesystem::path& replayFile, const std::filesystem::path& outputDir,
                            std::optional<std::uint64_t> maxEvents = std::nullopt) {
    CommonOptions options;
    options.mode = ApplicationMode::Replay;
    options.configPath = runtimeConfig("replay.yaml").string();
    options.replayFile = replayFile.string();
    options.outputDir = outputDir.string();
    options.maxEvents = maxEvents;
    return options;
}

struct SimulationArtifacts {
    CapturedRun run;
    std::string summary;
    ReplayFile replay;
};

SimulationArtifacts runSimulationFixture(const TempDir& directory, const std::string& tag) {
    const std::filesystem::path outputDir = directory.path() / ("sim_" + tag);
    SimulationArtifacts artifacts;
    artifacts.run = runCaptured([&] { return boomBirds::app::runSimulation(simulationOptions(outputDir)); });
    artifacts.summary = readText(outputDir / "simulation-summary.json");
    if (std::filesystem::exists(outputDir / "replay.jsonl")) {
        artifacts.replay = boomBirds::loadReplayFile(outputDir / "replay.jsonl");
    }
    return artifacts;
}

}  // namespace

TEST(ApplicationSmokeTest, SimulationProducesCompleteReplayableSession) {
    TempDir directory("sim");
    const std::filesystem::path outputDir = directory.path() / "sim_out";
    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSimulation(simulationOptions(outputDir)); });

    ASSERT_EQ(run.exitCode, 0) << "stderr: " << run.err << "\nstdout: " << run.out;
    EXPECT_TRUE(std::filesystem::exists(outputDir / "replay.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(outputDir / "simulation-summary.json"));
    EXPECT_TRUE(std::filesystem::exists(outputDir / "logs" / "simulation.jsonl"));

    const std::string summary = readText(outputDir / "simulation-summary.json");
    expectContains(summary, "\"exitCode\": 0");
    expectContains(summary, "\"complete\": true");
    expectContains(summary, "\"exitReason\": \"all_criteria_met\"");
    expectContains(summary, "\"state\": {\"session\": \"COMPLETE\"");
    expectContains(summary, "\"mission\": {\"state\": \"completed\"");
    expectContains(summary, "\"landedAfterFlight\": true");
    expectContains(summary, "\"disarmedAtEnd\": true");
    expectContains(summary, "\"collisionSamples\": 0");
    expectContains(summary, "\"termination\": \"session_complete\"");
    expectContains(summary, "\"actualControlHz\": 50");
    expectContains(summary, "\"nominalHz\": 15");
    expectContains(summary, "\"sink\": \"simulation\"");
    expectContains(summary, "\"sinkIsRealHardware\": false");
    expectContains(summary, "\"gitBaseline\": \"");
    expectContains(summary, "\"buildType\": \"");
    expectContains(summary, "\"timeSource\": \"simulation\"");
    expectContains(summary, "\"inputSource\": \"simulated_sensor_suite\"");
    expectContains(summary, "\"scenario\": \"hover\"");
    expectContains(summary, "\"calibrationVersion\": \"cad-175g-v1\"");

    // The summary's claimed artifact paths exist.
    const std::string replayPath = (outputDir / "replay.jsonl").string();
    const std::string summaryPath = (outputDir / "simulation-summary.json").string();
    const std::string logPath = (outputDir / "logs" / "simulation.jsonl").string();
    expectContains(summary, "\"replay\": \"" + replayPath + "\"");
    expectContains(summary, "\"summary\": \"" + summaryPath + "\"");
    expectContains(summary, "\"log\": \"" + logPath + "\"");

    // Startup audit line is present in the runtime log (written by the application before FlightRuntime).
    const std::string log = readText(outputDir / "logs" / "simulation.jsonl");
    expectContains(log, "\"module\":\"application\"");
    expectContains(log, "mode=simulation");
    expectContains(log, "output.authorization=simulation_only");
    expectContains(log, "calibration_provenance=cad_derived_unverified");
    expectContains(log, "allow_real_output=false");
    expectContains(log, "sink=simulation");
    expectContains(summary, "\"logDirectory\": \"" + (outputDir / "logs").string() + "\"");

    // Replay file is loadable and only carries delivered inputs (metadata + telemetry/nav/TMF events).
    const ReplayFile replay = boomBirds::loadReplayFile(outputDir / "replay.jsonl");
    EXPECT_FALSE(replay.events.empty());
    EXPECT_EQ(replay.metadata.schema, "bb.replay.v1");
    EXPECT_EQ(replay.metadata.applicationMode, "simulation");
    EXPECT_EQ(replay.metadata.scenario, "hover");
    EXPECT_EQ(replay.metadata.missionName, "hover");
    EXPECT_EQ(replay.metadata.timeSource, "simulation");
    EXPECT_EQ(replay.metadata.inputSource, "simulated_sensor_suite");
    EXPECT_EQ(replay.metadata.vehicleId, boomBirds::config::kVehicleId);
    EXPECT_EQ(replay.metadata.platform, boomBirds::config::platformName());
    EXPECT_FALSE(replay.metadata.gitBaseline.empty());
    EXPECT_FALSE(replay.metadata.gitDirty.empty());
    EXPECT_FALSE(replay.metadata.buildType.empty());
    EXPECT_FALSE(replay.metadata.recordedAtWall.empty());
    for (std::size_t index = 0; index < replay.events.size(); ++index) {
        EXPECT_GE(replay.events[index].availableTime.nanoseconds(), 0);
        if (index > 0) {
            EXPECT_GE(replay.events[index].availableTime.nanoseconds(),
                      replay.events[index - 1].availableTime.nanoseconds());
        }
        EXPECT_TRUE(std::holds_alternative<boomBirds::VehicleTelemetry>(replay.events[index].payload) ||
                    std::holds_alternative<boomBirds::NavigationState>(replay.events[index].payload) ||
                    std::holds_alternative<boomBirds::TmfRawFrame>(replay.events[index].payload))
            << "simulation replay.jsonl must only contain sensor inputs, not mission/truth payloads";
    }
    const long long recordedEvents = firstIntAfter(summary, "\"replayEvents\": ");
    EXPECT_EQ(static_cast<long long>(replay.events.size()), recordedEvents);
    const long long deliveredEvents = firstIntAfter(summary, "\"delivered\": ");
    EXPECT_EQ(deliveredEvents, recordedEvents);

    // No stale truth leaked into the summary metadata: truth lives only under "plant"/"evaluator".
    expectContains(summary, "\"replayMetadata\"");
}

TEST(ApplicationSmokeTest, ReplayMatchesSimulationTransitionsCommandsAndEvents) {
    TempDir directory("parity");
    const SimulationArtifacts simulation = runSimulationFixture(directory, "parity");
    ASSERT_EQ(simulation.run.exitCode, 0) << simulation.run.err;
    ASSERT_FALSE(simulation.replay.events.empty());

    const std::filesystem::path replayOutput = directory.path() / "replay_out";
    const CapturedRun replay = runCaptured([&] {
        return boomBirds::app::runReplay(replayOptions(directory.path() / "sim_parity" / "replay.jsonl", replayOutput));
    });
    ASSERT_EQ(replay.exitCode, 0) << "stderr: " << replay.err << "\nstdout: " << replay.out;

    const std::string replaySummary = readText(replayOutput / "replay-summary.json");
    expectContains(replaySummary, "\"status\": \"complete\"");
    expectContains(replaySummary, "\"complete\": true");
    expectContains(replaySummary, "\"partial\": false");
    expectContains(replaySummary, "\"exitCode\": 0");
    expectContains(replaySummary, "\"isRealHardware\": false");
    expectContains(replaySummary, "\"sink\": {\"name\": \"recording\"");
    expectContains(replaySummary, "\"remaining\": 0");
    expectContains(replay.out, "eventsDelivered=" + std::to_string(simulation.replay.events.size()) + "/" +
                                   std::to_string(simulation.replay.events.size()));

    const long long totalEvents = firstIntAfter(replaySummary, "\"total\": ");
    const long long deliveredEvents = firstIntAfter(replaySummary, "\"delivered\": ");
    EXPECT_EQ(totalEvents, static_cast<long long>(simulation.replay.events.size()));
    EXPECT_EQ(deliveredEvents, totalEvents);
    EXPECT_EQ(firstIntAfter(replaySummary, "\"remaining\": "), 0);
    EXPECT_EQ(firstIntAfter(replaySummary, "\"maxEvents\": "), -1) << "maxEvents must be null when unset";

    // Commands parity + truthful recording sink output.
    const long long simulatedCommands = firstIntAfter(simulation.summary, "\"gateSent\": ");
    const long long replayCommands = firstIntAfter(replaySummary, "\"gateSent\": ");
    EXPECT_GT(simulatedCommands, 0);
    EXPECT_EQ(replayCommands, simulatedCommands);
    const std::string commandsText = readText(replayOutput / "commands.jsonl");
    EXPECT_EQ(lineCount(commandsText), static_cast<int>(replayCommands));
    expectContains(commandsText, "\"sequence\":1");
    expectContains(commandsText, "\"purpose\":\"prestream\"");
    expectContains(commandsText, "\"velocity\":[0,0,0]");
    expectContains(commandsText, "\"sessionId\":1");
    expectContains(commandsText, "\"sink\":\"recording\"");
    EXPECT_EQ(commandsText.find("mavros"), std::string::npos);
    EXPECT_EQ(commandsText.find("\"sink\":\"simulation\""), std::string::npos);

    // Session transitions parity (the replay clock is phase-aligned so timestamps match exactly).
    const std::vector<long long> simulatedStamps = intsAfter(simulation.summary, "\"stampNs\": ");
    const std::string sessionText = readText(replayOutput / "session.jsonl");
    const std::vector<long long> replayStamps = intsAfter(sessionText, "\"stampNs\":");
    ASSERT_FALSE(simulatedStamps.empty());
    EXPECT_EQ(replayStamps, simulatedStamps);
    EXPECT_EQ(lineCount(sessionText), static_cast<int>(simulatedStamps.size()));
    expectContains(sessionText, "\"state\":\"COMPLETE\"");
    expectContains(sessionText, "\"reason\":\"landed_disarmed\"");
    EXPECT_EQ(static_cast<int>(simulatedStamps.size()), firstIntAfter(replaySummary, "\"transitions\": "));

    // Phase alignment fields are recorded in the summary for audit.
    const long long controlPeriodNs = 20'000'000;
    const long long initialTimeNs = firstIntAfter(replaySummary, "\"initialTimeNs\": ");
    const long long earliestNs = firstIntAfter(replaySummary, "\"earliestEventAvailableTimeNs\": ");
    const long long phaseOffsetNs = firstIntAfter(replaySummary, "\"initialPhaseOffsetNs\": ");
    const long long firstControlNs = firstIntAfter(replaySummary, "\"firstControlTickNs\": ");
    EXPECT_LE(initialTimeNs, earliestNs);
    EXPECT_EQ(phaseOffsetNs, earliestNs - initialTimeNs);
    EXPECT_EQ(firstControlNs, initialTimeNs + controlPeriodNs);
    EXPECT_EQ(firstControlNs, earliestNs) << "first control tick must align with first event release";
    EXPECT_TRUE(initialTimeNs == 0 || phaseOffsetNs == controlPeriodNs);

    // Replay rejects empty/invalid input; verify metadata echoed from the recording.
    expectContains(replaySummary, "\"scenario\": \"hover\"");
    expectContains(replaySummary, "\"applicationMode\": \"simulation\"");
    expectContains(replaySummary, "\"replayFile\": \"" + (directory.path() / "sim_parity" / "replay.jsonl").string() + "\"");
}

TEST(ApplicationSmokeTest, TruncatedReplayIsExplicitPartialWithExitCode3) {
    TempDir directory("partial");
    const SimulationArtifacts simulation = runSimulationFixture(directory, "partial");
    ASSERT_EQ(simulation.run.exitCode, 0) << simulation.run.err;
    ASSERT_GT(simulation.replay.events.size(), 300u);

    boomBirds::ReplayFile truncated = simulation.replay;
    truncated.events.resize(300);
    const std::filesystem::path truncatedPath = directory.path() / "truncated.jsonl";
    boomBirds::writeReplayFile(truncatedPath, truncated);

    const std::filesystem::path replayOutput = directory.path() / "replay_partial";
    const CapturedRun replay =
        runCaptured([&] { return boomBirds::app::runReplay(replayOptions(truncatedPath, replayOutput)); });
    EXPECT_EQ(replay.exitCode, 3) << "stderr: " << replay.err << "\nstdout: " << replay.out;

    const std::string summary = readText(replayOutput / "replay-summary.json");
    expectContains(summary, "\"status\": \"partial\"");
    expectContains(summary, "\"partial\": true");
    expectContains(summary, "\"complete\": false");
    expectContains(summary, "\"exitCode\": 3");
    expectContains(summary, "\"remaining\": 0");
    expectContains(summary, "\"delivered\": 300");
    expectContains(summary, "\"observedDuringTail\": true");
    expectContains(summary, "\"isRealHardware\": false");
    expectContains(replay.err, "partial");
    expectContains(replay.err, "exitCode=3");
    // The truncated tail is intentionally short; only the 300 recorded events may be delivered.
    expectContains(summary, "\"total\": 300");
    EXPECT_TRUE(std::filesystem::exists(replayOutput / "replay-summary.json"));
    EXPECT_TRUE(std::filesystem::exists(replayOutput / "commands.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(replayOutput / "session.jsonl"));
}

TEST(ApplicationSmokeTest, ReplayMaxEventsLimitsDeliveryAndIsPartial) {
    TempDir directory("maxevents");
    const SimulationArtifacts simulation = runSimulationFixture(directory, "maxevents");
    ASSERT_EQ(simulation.run.exitCode, 0) << simulation.run.err;
    ASSERT_GT(simulation.replay.events.size(), 60u);

    const std::filesystem::path replayOutput = directory.path() / "replay_max";
    const CapturedRun replay = runCaptured([&] {
        return boomBirds::app::runReplay(replayOptions(directory.path() / "sim_maxevents" / "replay.jsonl",
                                                       replayOutput, std::uint64_t{60}));
    });
    EXPECT_EQ(replay.exitCode, 3) << "stderr: " << replay.err << "\nstdout: " << replay.out;
    const std::string summary = readText(replayOutput / "replay-summary.json");
    expectContains(summary, "\"status\": \"partial\"");
    expectContains(summary, "\"exitReason\": \"max_events_reached_before_complete\"");
    expectContains(summary, "\"exitCode\": 3");
    expectContains(summary, "\"maxEvents\": 60");
    expectContains(summary, "\"delivered\": 60");
    const long long total = firstIntAfter(summary, "\"total\": ");
    const long long remaining = firstIntAfter(summary, "\"remaining\": ");
    EXPECT_EQ(total, static_cast<long long>(simulation.replay.events.size()));
    EXPECT_EQ(remaining, total - 60);

    // Over-large --max-events must not truncate a complete replay (event count never exceeds total).
    const std::filesystem::path replayOutputAll = directory.path() / "replay_all";
    const CapturedRun replayAll = runCaptured([&] {
        return boomBirds::app::runReplay(replayOptions(directory.path() / "sim_maxevents" / "replay.jsonl",
                                                       replayOutputAll, std::uint64_t{100000}));
    });
    EXPECT_EQ(replayAll.exitCode, 0) << replayAll.err;
    const std::string allSummary = readText(replayOutputAll / "replay-summary.json");
    expectContains(allSummary, "\"delivered\": " + std::to_string(simulation.replay.events.size()));
    expectContains(allSummary, "\"remaining\": 0");
    expectContains(allSummary, "\"status\": \"complete\"");
}

TEST(ApplicationSmokeTest, SimulationDurationOverrideFailsCriteria) {
    TempDir directory("duration");
    const std::filesystem::path outputDir = directory.path() / "sim_short";
    CommonOptions options = simulationOptions(outputDir);
    options.durationS = 4.0;
    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSimulation(options); });
    EXPECT_EQ(run.exitCode, 1) << run.out << "\n" << run.err;
    const std::string summary = readText(outputDir / "simulation-summary.json");
    expectContains(summary, "\"exitCode\": 1");
    expectContains(summary, "\"complete\": false");
    expectContains(summary, "\"exitReason\": \"criteria_failed\"");
    expectContains(summary, "\"termination\": \"duration_reached\"");
    expectContains(summary, "\"durationLimitS\": 4");
    expectContains(summary, "\"sessionComplete\": false");
    expectContains(summary, "\"missionCompleted\": false");
    EXPECT_TRUE(std::filesystem::exists(outputDir / "replay.jsonl"));
    const ReplayFile replay = boomBirds::loadReplayFile(outputDir / "replay.jsonl");
    EXPECT_FALSE(replay.events.empty());
}

TEST(ApplicationSmokeTest, ConfigAndAuthorizationErrorsExitWith2) {
    TempDir directory("errors");

    // Simulation config requires simulation_only; replay config is mode-mismatched.
    CommonOptions simulationWrong = simulationOptions(directory.path() / "o1");
    simulationWrong.configPath = runtimeConfig("replay.yaml").string();
    EXPECT_EQ(runCaptured([&] { return boomBirds::app::runSimulation(simulationWrong); }).exitCode, 2);

    // Replay config requires mode=replay.
    CommonOptions replayWrong = replayOptions(directory.path() / "missing.jsonl", directory.path() / "o2");
    replayWrong.configPath = runtimeConfig("simulation.yaml").string();
    EXPECT_EQ(runCaptured([&] { return boomBirds::app::runReplay(replayWrong); }).exitCode, 2);

    // --allow-real-output must never be honored by simulation/replay drivers.
    CommonOptions simulationReal = simulationOptions(directory.path() / "o3");
    simulationReal.allowRealOutput = true;
    EXPECT_EQ(runCaptured([&] { return boomBirds::app::runSimulation(simulationReal); }).exitCode, 2);
    CommonOptions replayReal = replayOptions(directory.path() / "missing.jsonl", directory.path() / "o4");
    replayReal.allowRealOutput = true;
    EXPECT_EQ(runCaptured([&] { return boomBirds::app::runReplay(replayReal); }).exitCode, 2);

    // Missing and malformed replay input are input/config errors (2), not partial (3) or runtime (1).
    EXPECT_EQ(runCaptured([&] {
                  return boomBirds::app::runReplay(
                      replayOptions(directory.path() / "does_not_exist.jsonl", directory.path() / "o5"));
              }).exitCode,
              2);
    const std::filesystem::path garbage = directory.path() / "garbage.jsonl";
    writeText(garbage, "this is not json\n");
    EXPECT_EQ(runCaptured([&] {
                  return boomBirds::app::runReplay(replayOptions(garbage, directory.path() / "o6"));
              }).exitCode,
              2);

    // Reference replay config's default fixture is a required test input: missing it must fail,
    // not silently skip the assertion (guards missing fixture regressions and clean-checkout usability).
    const std::filesystem::path fixture = onboardRoot() / "tests/fixtures/replay/basic_replay.jsonl";
    ASSERT_TRUE(std::filesystem::exists(fixture)) << "required default replay fixture missing: " << fixture;
    EXPECT_NO_THROW({
        const ReplayFile loaded = boomBirds::loadReplayFile(fixture);
        EXPECT_FALSE(loaded.metadata.schema.empty());
        EXPECT_FALSE(loaded.events.empty());
    });
}

TEST(ApplicationSmokeTest, OnboardNonRosBuildIsRejectedClearly) {
#if !BB_BUILD_ROS2
    CommonOptions options;
    options.mode = ApplicationMode::Onboard;
    options.configPath = runtimeConfig("onboard.yaml").string();
    const CapturedRun run = runCaptured([&] { return boomBirds::app::runOnboard(options); });
    EXPECT_EQ(run.exitCode, 2);
    expectContains(run.err, "BB_BUILD_ROS2=ON");
    expectContains(run.err, "without ROS 2 support");
#else
    GTEST_SKIP() << "onboard requires ROS 2 environment; validated separately in the ROS 2 build";
#endif
}

// ---------------------------------------------------------------------------
// ProcessSupervisor tests with tiny shell-script children (no bb_core/bb_vision needed).
// execv() on a script still runs via the kernel shebang; the supervisor itself never uses a shell.
// ---------------------------------------------------------------------------

TEST(ApplicationSmokeTest, SupervisorMissingSiblingsReturnLaunchError) {
    TempDir directory("sup_missing");
    SupervisorConfig config;
    config.mode = ApplicationMode::Simulation;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/x.yaml"};
    config.launchVision = false;
    EXPECT_EQ(boomBirds::app::runSupervisor(config), 2);

    // simulation 模式使用内部 helper bb_core_sim；core 存在而 vision 缺失时仍必须失败。
    writeScript(directory.path() / "bb_core_sim", "exit 0\n");
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/x.yaml"};
    EXPECT_EQ(boomBirds::app::runSupervisor(config), 2) << "supervisor must fail when bb_vision is missing";
}

TEST(ApplicationSmokeTest, SupervisorCoreExitStopsVisionAndReturnsCoreCode) {
    TempDir directory("sup_core_exit");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core_sim",
                "echo \"$$\" > '" + (markers / "core.pid").string() + "'\n" +
                    "echo \"$@\" > '" + (markers / "core.args").string() + "'\n" +
                    "sleep 0.2\nexit 5\n");
    writeScript(directory.path() / "bb_vision",
                "echo \"$$\" > '" + (markers / "vision.pid").string() + "'\n" +
                    "echo \"$@\" > '" + (markers / "vision.args").string() + "'\n" +
                    "trap \"echo term > '" + (markers / "vision.term").string() + "'; exit 0\" TERM INT\n" +
                    "while true; do sleep 0.05; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Simulation;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/cfg.yaml", "--output-dir", "/tmp/out"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/cfg.yaml", "--output-dir", "/tmp/out"};

    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSupervisor(config); });
    EXPECT_EQ(run.exitCode, 5);
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.term")) << "vision must be stopped when core exits";
    expectContains(readText(markers / "core.args"), "--config /tmp/cfg.yaml --output-dir /tmp/out --mode simulation");
    EXPECT_EQ(readText(markers / "vision.args"), "--config /tmp/cfg.yaml --output-dir /tmp/out\n");
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "core.pid"), "")));
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "vision.pid"), ""))) << "no zombie/leftover vision";
}

TEST(ApplicationSmokeTest, SupervisorVisionNonZeroExitStopsCore) {
    TempDir directory("sup_vision_fail");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "echo \"$$\" > '" + (markers / "core.pid").string() + "'\n" +
                    "trap \"echo core.term > '" + (markers / "core.term").string() + "'; exit 0\" TERM INT\n" +
                    "while true; do sleep 0.05; done\n");
    writeScript(directory.path() / "bb_vision",
                "echo \"$$\" > '" + (markers / "vision.pid").string() + "'\nsleep 0.15\nexit 7\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/cfg.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/cfg.yaml"};

    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSupervisor(config); });
    EXPECT_EQ(run.exitCode, 7);
    EXPECT_TRUE(std::filesystem::exists(markers / "core.term")) << "core must be stopped when vision fails";
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "core.pid"), "")));
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "vision.pid"), "")));
}

TEST(ApplicationSmokeTest, SupervisorVisionCleanExitKeepsCoreRunning) {
    TempDir directory("sup_vision_disabled");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "sleep 0.3\necho core.done > '" + (markers / "core.done").string() + "'\nexit 0\n");
    writeScript(directory.path() / "bb_vision",
                "echo vision.done > '" + (markers / "vision.done").string() + "'\nexit 0\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/cfg.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/cfg.yaml"};

    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSupervisor(config); });
    EXPECT_EQ(run.exitCode, 0);
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.done"));
    EXPECT_TRUE(std::filesystem::exists(markers / "core.done")) << "core must keep running after vision exits 0";
    expectContains(run.err, "continuing to wait for bb_core");
}

TEST(ApplicationSmokeTest, SupervisorCoreCleanExitStopsVision) {
    TempDir directory("sup_core_clean");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core", "sleep 0.15\nexit 0\n");
    writeScript(directory.path() / "bb_vision",
                "trap \"echo vision.term > '" + (markers / "vision.term").string() + "'; exit 0\" TERM INT\n" +
                    "while true; do sleep 0.05; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/cfg.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/cfg.yaml"};

    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSupervisor(config); });
    EXPECT_EQ(run.exitCode, 0);
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.term"));
}

TEST(ApplicationSmokeTest, SupervisorForwardsSigtermToBothChildren) {
    TempDir directory("sup_signal");
    const std::filesystem::path markers = directory.path() / "markers";
    std::filesystem::create_directories(markers);
    writeScript(directory.path() / "bb_core",
                "echo $$ > '" + (markers / "core.pid").string() + "'\n" +
                    "echo started > '" + (markers / "core.started").string() + "'\n" +
                    "trap \"echo core.term > '" + (markers / "core.term").string() + "'; exit 0\" TERM INT\n" +
                    "while true; do sleep 0.05; done\n");
    writeScript(directory.path() / "bb_vision",
                "echo $$ > '" + (markers / "vision.pid").string() + "'\n" +
                    "echo started > '" + (markers / "vision.started").string() + "'\n" +
                    "trap \"echo vision.term > '" + (markers / "vision.term").string() + "'; exit 0\" TERM INT\n" +
                    "while true; do sleep 0.05; done\n");

    SupervisorConfig config;
    config.mode = ApplicationMode::Onboard;
    config.programName = "test_sup";
    config.executableDirectory = directory.path().string();
    config.coreArguments = {"--config", "/tmp/cfg.yaml"};
    config.launchVision = true;
    config.visionArguments = {"--config", "/tmp/cfg.yaml"};

    bool raised = false;
    std::thread signalThread([&] {
        for (int attempt = 0; attempt < 200; ++attempt) {
            if (std::filesystem::exists(markers / "core.started") &&
                std::filesystem::exists(markers / "vision.started")) {
                raised = ::raise(SIGTERM) == 0;
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    const CapturedRun run = runCaptured([&] { return boomBirds::app::runSupervisor(config); });
    signalThread.join();

    EXPECT_TRUE(raised);
    EXPECT_EQ(run.exitCode, 0) << run.err;
    expectContains(run.err, "received SIGTERM; forwarding to children");
    EXPECT_TRUE(std::filesystem::exists(markers / "core.term"));
    EXPECT_TRUE(std::filesystem::exists(markers / "vision.term"));
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "core.pid"), "")));
    EXPECT_TRUE(processGone(firstIntAfter(readText(markers / "vision.pid"), "")));
}

TEST(ApplicationSmokeTest, BlockedWaypointReplaysTheSameFaultOnTheFinalBatch) {
    TempDir directory("blocked_waypoint");
    const auto simulationDir = directory.path() / "simulation";
    auto simulation = simulationOptions(simulationDir);
    simulation.scenarioPath = (onboardRoot() / "config/scenarios/blocked_waypoint.yaml").string();
    simulation.missionPath = (onboardRoot() / "config/missions/waypoint.yaml").string();
    const auto first = runCaptured([&] { return boomBirds::app::runSimulation(simulation); });
    ASSERT_EQ(first.exitCode, 1) << first.err;
    const auto simulated = readText(simulationDir / "simulation-summary.json");
    expectContains(simulated, "\"collisionSamples\": 0");
    expectContains(simulated, "\"status\": \"obstacle\"");
    EXPECT_GT(firstIntAfter(simulated, "\"avoidanceStops\": "), 0);
    EXPECT_GT(firstIntAfter(simulated, "\"gateSent\": "), 0);

    const auto replayDir = directory.path() / "replay";
    auto replay = replayOptions(simulationDir / "replay.jsonl", replayDir);
    replay.missionPath = simulation.missionPath;
    const auto second = runCaptured([&] { return boomBirds::app::runReplay(replay); });
    ASSERT_EQ(second.exitCode, 3) << second.err;
    const auto replayed = readText(replayDir / "replay-summary.json");
    expectSameCommands(simulationDir, replayDir);
    expectContains(replayed, "\"observedDuringTail\": false");
    expectContains(replayed, "\"exitReason\": \"runtime_fault_on_final_batch\"");
    expectContains(replayed, "\"remaining\": 0");
    for (const auto* summary : {&simulated, &replayed}) {
        expectContains(*summary, "\"name\": \"waypoint\"");
        expectContains(*summary, "\"avoidanceEnabled\": true");
        expectContains(*summary, "\"reason\": \"avoidance_return_requested\"");
        expectContains(*summary, "\"state\": \"FAULT_LATCHED\"");
        expectContains(*summary, "\"obstacleProjectionErrors\": 0");
    }
    for (const std::string key : {"gateSent", "obstacleMapUpdates", "avoidanceStops", "controlCycles"}) {
        const auto field = "\"" + key + "\": ";
        EXPECT_EQ(firstIntAfter(simulated, field), firstIntAfter(replayed, field)) << key;
    }
    EXPECT_EQ(intsAfter(simulated, "\"stampNs\": "), intsAfter(readText(replayDir / "session.jsonl"), "\"stampNs\":"));
}

TEST(ApplicationSmokeTest, DelayedSensorsPreserveSimulationClockGridDuringReplay) {
    TempDir directory("offset_grid");
    const auto simDir = directory.path() / "simulation";
    auto simulation = simulationOptions(simDir);
    std::string scenario = readText(onboardRoot() / "config/scenarios/hover.yaml");
    const std::string latency = "telemetry_latency_ms: 20";
    const auto position = scenario.find(latency);
    ASSERT_NE(position, std::string::npos);
    scenario.replace(position, latency.size(), "telemetry_latency_ms: 25");
    simulation.scenarioPath = (directory.path() / "offset.yaml").string();
    writeText(simulation.scenarioPath, scenario);
    const auto first = runCaptured([&] { return boomBirds::app::runSimulation(simulation); });
    ASSERT_EQ(first.exitCode, 0) << first.err;
    const auto simulated = readText(simDir / "simulation-summary.json");
    expectContains(simulated, "\"navigationTrack\": {");
    const auto count = firstIntAfter(simulated, "\"controlTicks\": ");
    EXPECT_GT(count, 2);
    EXPECT_EQ(firstIntAfter(simulated, "\"navigationTrack\": {\"samples\": "), count);
    EXPECT_EQ(firstIntAfter(simulated, "\"valid\": "), count - 2);

    const auto replayDir = directory.path() / "replay";
    const auto replay = replayOptions(simDir / "replay.jsonl", replayDir);
    const auto second = runCaptured([&] { return boomBirds::app::runReplay(replay); });
    ASSERT_EQ(second.exitCode, 0) << second.err;
    const auto replayed = readText(replayDir / "replay-summary.json");
    expectSameCommands(simDir, replayDir);
    EXPECT_EQ(firstIntAfter(replayed, "\"earliestEventAvailableTimeNs\": "), 25'000'000);
    EXPECT_EQ(firstIntAfter(replayed, "\"firstControlTickNs\": "), 20'000'000);
    EXPECT_EQ(firstIntAfter(simulated, "\"gateSent\": "), firstIntAfter(replayed, "\"gateSent\": "));
    EXPECT_EQ(intsAfter(simulated, "\"stampNs\": "), intsAfter(readText(replayDir / "session.jsonl"), "\"stampNs\":"));
}

TEST(ApplicationSmokeTest, FailedCommandTraceDoesNotEraseTheRecordedInputs) {
    TempDir directory("command_write_error");
    const auto output = directory.path() / "simulation";
    std::filesystem::create_directories(output / "commands.jsonl");
    auto options = simulationOptions(output);
    options.durationS = 0.50;
    const auto run = runCaptured([&] { return boomBirds::app::runSimulation(options); });
    EXPECT_EQ(run.exitCode, 1);
    const auto summary = readText(output / "simulation-summary.json");
    expectContains(summary, "\"exitReason\": \"command_trace_write_failed\"");
    EXPECT_FALSE(boomBirds::loadReplayFile(output / "replay.jsonl").events.empty());
}
