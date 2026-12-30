#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <regex>
#include <string>
#include <utility>
#include <vector>

#include <unistd.h>

#include "application/CommandLine.hpp"
#include "application/ProcessSupervisor.hpp"
#include "config/ApplicationConfig.hpp"
#include "mission/IMissionSource.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionSources.hpp"

namespace {

using boomBirds::app::CommonOptions;
using boomBirds::app::CommandLineParseResult;
using boomBirds::app::parseCoreCommandLine;
using boomBirds::config::ApplicationConfig;
using boomBirds::config::ApplicationMode;

TEST(CommandLineTest, GazeboTimeRequiresDryRun) {
    const auto parse = [](const char* mode, std::vector<std::string> args) {
        args.insert(args.end(), {"--mode", mode, "--config", "runtime.yaml", "--gazebo-clock"});
        return parseCoreCommandLine(args);
    };
    EXPECT_TRUE(parse("onboard", {}).ok);
    EXPECT_FALSE(parse("onboard", {"--allow-real-output"}).ok);
    EXPECT_FALSE(parse("onboard", {"--environment", "sitl"}).ok);
    EXPECT_FALSE(parse("onboard", {"--gazebo-clock"}).ok);
    EXPECT_FALSE(parse("simulation", {}).ok);
    EXPECT_FALSE(parse("replay", {}).ok);
}

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::filesystem::path uniqueTempDirectory(const std::string& tag) {
    static int counter = 0;
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("bb_cmdline_test_" + std::to_string(static_cast<long long>(::getpid())) + "_" + tag + "_" +
         std::to_string(counter++));
    std::error_code ec;
    std::filesystem::remove_all(directory, ec);
    std::filesystem::create_directories(directory, ec);
    return directory;
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

CommandLineParseResult parse(const std::vector<std::string>& arguments) {
    return parseCoreCommandLine(arguments);
}

std::string errorFor(const std::vector<std::string>& arguments) {
    const CommandLineParseResult result = parse(arguments);
    EXPECT_FALSE(result.ok) << "expected failure for arguments";
    return result.error;
}

}  // namespace

TEST(CommandLineTest, HelpIsDetectedEverywhereAndWinsOverOtherErrors) {
    EXPECT_TRUE(boomBirds::app::isHelpRequest("--help"));
    EXPECT_TRUE(boomBirds::app::isHelpRequest("-h"));
    EXPECT_FALSE(boomBirds::app::isHelpRequest("--mode"));
    EXPECT_TRUE(boomBirds::app::isHelpRequest(std::vector<std::string>{"--mode", "simulation", "--help"}));

    const CommandLineParseResult help = parse({"--help"});
    EXPECT_TRUE(help.ok);
    EXPECT_TRUE(help.help);

    const CommandLineParseResult helpWithBogus = parse({"--bogus", "--help"});
    EXPECT_TRUE(helpWithBogus.ok);
    EXPECT_TRUE(helpWithBogus.help);

    const CommandLineParseResult shortHelp = parse({"-h"});
    EXPECT_TRUE(shortHelp.ok);
    EXPECT_TRUE(shortHelp.help);
}

TEST(CommandLineTest, UsageTextsCoverTheContract) {
    const std::string core = boomBirds::app::coreUsageText();
    EXPECT_NE(core.find("--mode"), std::string::npos);
    EXPECT_NE(core.find("--config"), std::string::npos);
    EXPECT_NE(core.find("--allow-real-output"), std::string::npos);
    EXPECT_NE(core.find("--replay-file"), std::string::npos);
    EXPECT_NE(core.find("--scenario"), std::string::npos);
    EXPECT_NE(core.find("--output-dir"), std::string::npos);
    EXPECT_NE(core.find("--duration-s"), std::string::npos);
    EXPECT_NE(core.find("--speed"), std::string::npos);
    EXPECT_NE(core.find("--max-events"), std::string::npos);
    EXPECT_NE(core.find("--exit-after-session"), std::string::npos);
    EXPECT_NE(core.find("Exit codes"), std::string::npos);

    const std::string onboard = boomBirds::app::supervisorUsageText("bb_onboard", ApplicationMode::Onboard);
    EXPECT_NE(onboard.find("bb_onboard"), std::string::npos);
    EXPECT_NE(onboard.find("bb_vision"), std::string::npos);
    EXPECT_NE(onboard.find("--mode onboard"), std::string::npos);
    EXPECT_NE(onboard.find("--help"), std::string::npos);

    const std::string simulation =
        boomBirds::app::supervisorUsageText("bb_simulation", ApplicationMode::Simulation);
    EXPECT_NE(simulation.find("bb_simulation"), std::string::npos);
    EXPECT_NE(simulation.find("--mode simulation"), std::string::npos);
    EXPECT_EQ(simulation.find("bb_vision"), std::string::npos);

    const std::string replay = boomBirds::app::supervisorUsageText("bb_replay", ApplicationMode::Replay);
    EXPECT_NE(replay.find("bb_replay"), std::string::npos);
    EXPECT_NE(replay.find("--mode replay"), std::string::npos);
    EXPECT_EQ(replay.find("bb_vision"), std::string::npos);
}

TEST(CommandLineTest, ParsesSimulationOptionsAndDefaults) {
    const CommandLineParseResult result = parse({"--mode", "simulation", "--config", "/tmp/sim.yaml",
                                                 "--output-dir", "/tmp/sim-out", "--scenario", "/tmp/scene.yaml",
                                                 "--duration-s", "7.5"});
    ASSERT_TRUE(result.ok) << result.error;
    EXPECT_FALSE(result.help);
    EXPECT_EQ(result.options.mode, ApplicationMode::Simulation);
    EXPECT_EQ(result.options.configPath, "/tmp/sim.yaml");
    EXPECT_EQ(result.options.outputDir, "/tmp/sim-out");
    EXPECT_EQ(result.options.scenarioPath, "/tmp/scene.yaml");
    ASSERT_TRUE(result.options.durationS.has_value());
    EXPECT_DOUBLE_EQ(*result.options.durationS, 7.5);
    EXPECT_FALSE(result.options.allowRealOutput);
    EXPECT_FALSE(result.options.exitAfterSession);
    EXPECT_FALSE(result.options.speed.has_value());
    EXPECT_FALSE(result.options.maxEvents.has_value());
    EXPECT_TRUE(result.options.replayFile.empty());
}

TEST(CommandLineTest, ParsesReplayOptionsWithEqualsForm) {
    const CommandLineParseResult result =
        parse({"--mode=replay", "--config=/tmp/replay.yaml", "--replay-file=/tmp/events.jsonl",
               "--speed=2.5", "--max-events=42", "--output-dir=/tmp/replay-out"});
    ASSERT_TRUE(result.ok) << result.error;
    EXPECT_EQ(result.options.mode, ApplicationMode::Replay);
    EXPECT_EQ(result.options.configPath, "/tmp/replay.yaml");
    EXPECT_EQ(result.options.replayFile, "/tmp/events.jsonl");
    EXPECT_EQ(result.options.outputDir, "/tmp/replay-out");
    ASSERT_TRUE(result.options.speed.has_value());
    EXPECT_DOUBLE_EQ(*result.options.speed, 2.5);
    ASSERT_TRUE(result.options.maxEvents.has_value());
    EXPECT_EQ(*result.options.maxEvents, 42u);
    EXPECT_FALSE(result.options.durationS.has_value());
}

TEST(CommandLineTest, ParsesOnboardFlags) {
    const CommandLineParseResult result = parse({"--allow-real-output", "--exit-after-session", "--mode",
                                                 "onboard", "--config", "/tmp/onboard.yaml"});
    ASSERT_TRUE(result.ok) << result.error;
    EXPECT_EQ(result.options.mode, ApplicationMode::Onboard);
    EXPECT_TRUE(result.options.allowRealOutput);
    EXPECT_TRUE(result.options.exitAfterSession);
    EXPECT_EQ(result.options.configPath, "/tmp/onboard.yaml");
}

TEST(CommandLineTest, ResolvesRelativePathsAgainstCurrentDirectory) {
    const CommandLineParseResult result =
        parse({"--mode", "simulation", "--config", "config/runtime/simulation.yaml", "--output-dir",
               "relative-output", "--scenario", "scenarios/hover.yaml"});
    ASSERT_TRUE(result.ok) << result.error;
    const std::filesystem::path cwd = std::filesystem::current_path();
    EXPECT_EQ(result.options.configPath, (cwd / "config/runtime/simulation.yaml").lexically_normal().string());
    EXPECT_EQ(result.options.outputDir, (cwd / "relative-output").lexically_normal().string());
    EXPECT_EQ(result.options.scenarioPath, (cwd / "scenarios/hover.yaml").lexically_normal().string());
    EXPECT_EQ(boomBirds::app::normalizePathText(""), "");
}

TEST(CommandLineTest, RejectsMissingRequiredOptions) {
    EXPECT_NE(errorFor({"--config", "/tmp/x.yaml"}).find("--mode"), std::string::npos);
    EXPECT_NE(errorFor({"--mode", "simulation"}).find("--config"), std::string::npos);
    EXPECT_NE(errorFor({}).find("--mode"), std::string::npos);
    EXPECT_NE(errorFor({"--mode", "simulation", "--config", ""}).find("--config"), std::string::npos);
}

TEST(CommandLineTest, RejectsUnknownOptionsAndPositionals) {
    const std::string unknown =
        errorFor({"--mode", "simulation", "--config", "/tmp/x.yaml", "--bogus"});
    EXPECT_NE(unknown.find("--bogus"), std::string::npos);
    EXPECT_NE(unknown.find("unknown option"), std::string::npos);

    const std::string positional = errorFor({"stray"});
    EXPECT_NE(positional.find("positional"), std::string::npos);
    EXPECT_NE(positional.find("stray"), std::string::npos);

    const std::string shortUnknown = errorFor({"-x"});
    EXPECT_NE(shortUnknown.find("-x"), std::string::npos);

    const std::string valuedFlag =
        errorFor({"--mode", "simulation", "--config", "/tmp/x.yaml", "--allow-real-output=true"});
    EXPECT_NE(valuedFlag.find("does not take a value"), std::string::npos);
}

TEST(CommandLineTest, RejectsMissingValuesAndDuplicates) {
    EXPECT_NE(errorFor({"--mode"}).find("requires a value"), std::string::npos);
    EXPECT_NE(errorFor({"--mode", "simulation", "--config", "--output-dir", "/tmp/o"}).find("requires a value"),
              std::string::npos);
    const std::string duplicate =
        errorFor({"--mode", "simulation", "--mode", "replay", "--config", "/tmp/x.yaml"});
    EXPECT_NE(duplicate.find("more than once"), std::string::npos);
    EXPECT_NE(duplicate.find("--mode"), std::string::npos);
    EXPECT_NE(errorFor({"--mode", "simulation", "--config", "/tmp/x.yaml", "--output-dir", ""}).find(
                  "--output-dir"),
              std::string::npos);
}

TEST(CommandLineTest, RejectsInvalidMode) {
    const std::string error = errorFor({"--mode", "fly", "--config", "/tmp/x.yaml"});
    EXPECT_NE(error.find("--mode"), std::string::npos);
    EXPECT_NE(error.find("fly"), std::string::npos);
    EXPECT_NE(error.find("onboard|simulation|replay"), std::string::npos);
}

TEST(CommandLineTest, ValidatesNumericOptionsStrictly) {
    for (const char* bad : {"abc", "0", "-1", "nan", "inf", "-inf", "1e999", "1.5x", ""}) {
        const std::string error = errorFor(
            {"--mode", "simulation", "--config", "/tmp/x.yaml", "--duration-s", bad});
        EXPECT_NE(error.find("--duration-s"), std::string::npos) << "bad duration '" << bad << "'";
    }
    for (const char* bad : {"abc", "-0.1", "nan", "inf", "-inf", "1e999", "1.5x"}) {
        const std::string error =
            errorFor({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl", "--speed", bad});
        EXPECT_NE(error.find("--speed"), std::string::npos) << "bad speed '" << bad << "'";
    }
    for (const char* bad : {"0", "-1", "1.5", "abc", "1e3", "18446744073709551616", ""}) {
        const std::string error = errorFor({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file",
                                            "/tmp/e.jsonl", "--max-events", bad});
        EXPECT_NE(error.find("--max-events"), std::string::npos) << "bad max-events '" << bad << "'";
    }

    const CommandLineParseResult zeroSpeed =
        parse({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl", "--speed", "0"});
    ASSERT_TRUE(zeroSpeed.ok) << zeroSpeed.error;
    ASSERT_TRUE(zeroSpeed.options.speed.has_value());
    EXPECT_DOUBLE_EQ(*zeroSpeed.options.speed, 0.0);

    const CommandLineParseResult plusDuration = parse(
        {"--mode", "simulation", "--config", "/tmp/x.yaml", "--duration-s", "+2.25", "--output-dir", "/tmp/o"});
    ASSERT_TRUE(plusDuration.ok) << plusDuration.error;
    EXPECT_DOUBLE_EQ(*plusDuration.options.durationS, 2.25);
}

TEST(CommandLineTest, RejectsModeSpecificOptionsInWrongModes) {
    auto expectRejected = [](const std::vector<std::string>& arguments, const std::string& option) {
        const std::string error = errorFor(arguments);
        EXPECT_NE(error.find(option), std::string::npos) << "expected rejection mentioning " << option;
        EXPECT_NE(error.find("only valid with"), std::string::npos) << error;
    };
    expectRejected({"--mode", "simulation", "--config", "/tmp/x.yaml", "--allow-real-output"},
                   "--allow-real-output");
    expectRejected({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl",
                    "--allow-real-output"},
                   "--allow-real-output");
    expectRejected({"--mode", "simulation", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl"},
                   "--replay-file");
    expectRejected({"--mode", "onboard", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl"},
                   "--replay-file");
    expectRejected({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl", "--scenario",
                    "/tmp/s.yaml"},
                   "--scenario");
    expectRejected({"--mode", "simulation", "--config", "/tmp/x.yaml", "--speed", "1"}, "--speed");
    expectRejected({"--mode", "onboard", "--config", "/tmp/x.yaml", "--speed", "1"}, "--speed");
    expectRejected({"--mode", "simulation", "--config", "/tmp/x.yaml", "--max-events", "5"}, "--max-events");
    expectRejected({"--mode", "onboard", "--config", "/tmp/x.yaml", "--max-events", "5"}, "--max-events");
    expectRejected({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl", "--duration-s",
                    "5"},
                   "--duration-s");
    expectRejected({"--mode", "simulation", "--config", "/tmp/x.yaml", "--exit-after-session"},
                   "--exit-after-session");
    expectRejected({"--mode", "replay", "--config", "/tmp/x.yaml", "--replay-file", "/tmp/e.jsonl",
                    "--exit-after-session"},
                   "--exit-after-session");
}

TEST(CommandLineTest, ResolvesOutputAndLogLayout) {
    ApplicationConfig config;
    config.logging.directory = "logs";

    CommonOptions simulation;
    simulation.mode = ApplicationMode::Simulation;
    auto layout = boomBirds::app::resolveOutputLayout(simulation, config);
    EXPECT_EQ(layout.outputDirectory, boomBirds::app::normalizePathText("simulation-output"));
    EXPECT_EQ(layout.logDirectory, "logs");
    EXPECT_EQ(layout.logFileName, "simulation.jsonl");

    CommonOptions replay;
    replay.mode = ApplicationMode::Replay;
    config.replayOutputDirectory = "/tmp/bb-replay-configured";
    layout = boomBirds::app::resolveOutputLayout(replay, config);
    EXPECT_EQ(layout.outputDirectory, std::filesystem::path("/tmp/bb-replay-configured").lexically_normal().string());
    EXPECT_EQ(layout.logDirectory, "logs");
    EXPECT_EQ(layout.logFileName, "replay-runtime.jsonl");

    config.replayOutputDirectory.clear();
    layout = boomBirds::app::resolveOutputLayout(replay, config);
    EXPECT_EQ(layout.outputDirectory, boomBirds::app::normalizePathText("replay-output"));

    CommonOptions onboard;
    onboard.mode = ApplicationMode::Onboard;
    layout = boomBirds::app::resolveOutputLayout(onboard, config);
    EXPECT_TRUE(layout.outputDirectory.empty());
    EXPECT_EQ(layout.logDirectory, "logs");
    EXPECT_EQ(layout.logFileName, "onboard.jsonl");

    // CLI --output-dir overrides artifacts AND logs for every mode.
    for (const ApplicationMode mode : {ApplicationMode::Onboard, ApplicationMode::Simulation, ApplicationMode::Replay}) {
        CommonOptions explicitOut;
        explicitOut.mode = mode;
        explicitOut.outputDir = "/tmp/bb-explicit-out";
        layout = boomBirds::app::resolveOutputLayout(explicitOut, config);
        EXPECT_EQ(layout.outputDirectory, "/tmp/bb-explicit-out");
        EXPECT_EQ(layout.logDirectory, "/tmp/bb-explicit-out/logs");
    }
}

TEST(CommandLineTest, WritesFilesAndStartupLogLines) {
    const std::filesystem::path directory = uniqueTempDirectory("files");
    std::string error;
    ASSERT_TRUE(boomBirds::app::writeTextFile(directory / "nested" / "file.txt", "hello\n", error)) << error;
    EXPECT_EQ(readText(directory / "nested" / "file.txt"), "hello\n");

    const std::string message = "startup: mode=simulation \"quoted\"\nsecond\\line";
    boomBirds::app::appendStartupLogLine(directory.string(), "startup.jsonl", 12345, message);
    boomBirds::app::appendStartupLogLine(directory.string(), "startup.jsonl", 67890, "second");
    const std::string log = readText(directory / "startup.jsonl");
    const std::size_t firstNewline = log.find('\n');
    ASSERT_NE(firstNewline, std::string::npos);
    const std::string line = log.substr(0, firstNewline);
    EXPECT_NE(line.find("\"module\":\"application\""), std::string::npos);
    EXPECT_NE(line.find("\"task\":\"startup\""), std::string::npos);
    EXPECT_NE(line.find("\"runtimeTimestampNs\":12345"), std::string::npos);
    EXPECT_NE(line.find("\"vehicleId\":"), std::string::npos);
    EXPECT_NE(line.find("startup: mode=simulation"), std::string::npos);
    EXPECT_EQ(log.find(message), std::string::npos) << "message must be JSON-escaped, not raw";
    EXPECT_NE(log.find("\\\"quoted\\\""), std::string::npos);
    EXPECT_NE(log.find("\\nsecond\\\\line"), std::string::npos);
    EXPECT_EQ(log.find('\n', firstNewline + 1), log.rfind('\n'));
    EXPECT_NE(log.find("\"runtimeTimestampNs\":67890"), std::string::npos);

    const std::string timestamp = boomBirds::app::wallClockUtcNowIso8601();
    EXPECT_TRUE(std::regex_match(timestamp, std::regex(R"([0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}\.[0-9]{3}Z)")))
        << timestamp;

    std::error_code ec;
    std::filesystem::remove_all(directory, ec);
}

TEST(CommandLineTest, JsonHelpersEscapeAndFormatSafely) {
    EXPECT_EQ(boomBirds::app::jsonEscape("a\"b\\c\n\t\r\b\f"), "a\\\"b\\\\c\\n\\t\\r\\b\\f");
    EXPECT_EQ(boomBirds::app::jsonEscape(std::string("a\x01z")), "a\\u0001z");
    EXPECT_EQ(boomBirds::app::jsonEscape("中文"), "中文");
    EXPECT_EQ(boomBirds::app::formatJsonDouble(0.0), "0");
    EXPECT_EQ(boomBirds::app::formatJsonDouble(0.8), "0.8");
    EXPECT_EQ(boomBirds::app::formatJsonDouble(-1.25), "-1.25");
    EXPECT_EQ(boomBirds::app::formatJsonDouble(std::numeric_limits<double>::quiet_NaN()), "null");
    EXPECT_EQ(boomBirds::app::formatJsonDouble(std::numeric_limits<double>::infinity()), "null");
    EXPECT_EQ(boomBirds::app::formatJsonVector3(boomBirds::Vec3{1.0, -2.5, 0.0}), "[1,-2.5,0]");
}

TEST(CommandLineTest, MissionHelpersUseConfiguredSource) {
    const std::filesystem::path hover = onboardRoot() / "config/missions/hover.yaml";
    ASSERT_TRUE(std::filesystem::exists(hover)) << hover;

    ApplicationConfig config;
    config.missionSource = boomBirds::config::MissionSourceKind::Config;
    config.missionFile = hover.string();
    bool hasDefinition = false;
    const boomBirds::MissionDefinition mission = boomBirds::app::loadConfiguredMission(config, hasDefinition);
    EXPECT_TRUE(hasDefinition);
    EXPECT_EQ(mission.name, "hover");

    std::string error;
    std::unique_ptr<boomBirds::IMissionSource> source =
        boomBirds::app::createMissionSource(config, mission, hasDefinition, error);
    ASSERT_NE(source, nullptr) << error;
    EXPECT_EQ(source->name(), "config");
    const std::optional<boomBirds::MissionCommand> first = source->poll(boomBirds::RuntimeTime{});
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->type, boomBirds::MissionCommand::Type::Start);
    EXPECT_EQ(first->definition.name, "hover");
    EXPECT_FALSE(source->poll(boomBirds::RuntimeTime{}).has_value());

    // Configuration source without a definition is rejected, never silently fabricated.
    error.clear();
    EXPECT_EQ(boomBirds::app::createMissionSource(config, boomBirds::MissionDefinition{}, false, error), nullptr);
    EXPECT_FALSE(error.empty());

    // Simulation source with no mission_file falls back to the documented built-in hover mission and
    // emits Start at t=0.
    ApplicationConfig simulationConfig;
    simulationConfig.missionSource = boomBirds::config::MissionSourceKind::Simulation;
    bool simulationHasDefinition = false;
    const boomBirds::MissionDefinition fallback =
        boomBirds::app::loadConfiguredMission(simulationConfig, simulationHasDefinition);
    EXPECT_TRUE(simulationHasDefinition);
    EXPECT_EQ(fallback.name, "default-hover");
    ASSERT_EQ(fallback.waypoints.size(), 1u);
    EXPECT_DOUBLE_EQ(fallback.waypoints[0].positionEnuM.z(), 0.80);
    EXPECT_DOUBLE_EQ(fallback.waypoints[0].holdTimeS, 2.0);
    std::unique_ptr<boomBirds::IMissionSource> simulationSource =
        boomBirds::app::createMissionSource(simulationConfig, fallback, simulationHasDefinition, error);
    ASSERT_NE(simulationSource, nullptr) << error;
    EXPECT_EQ(simulationSource->name(), "simulation");
    const auto start = simulationSource->poll(boomBirds::RuntimeTime{});
    ASSERT_TRUE(start.has_value());
    EXPECT_EQ(start->type, boomBirds::MissionCommand::Type::Start);
    EXPECT_EQ(start->definition.name, "default-hover");
    EXPECT_FALSE(simulationSource->poll(boomBirds::RuntimeTime::fromSeconds(10.0)).has_value());

    // Dock source is explicitly unavailable, not a fabricated mission.
    ApplicationConfig dockConfig;
    dockConfig.missionSource = boomBirds::config::MissionSourceKind::Dock;
    bool dockHasDefinition = false;
    const boomBirds::MissionDefinition dockMission =
        boomBirds::app::loadConfiguredMission(dockConfig, dockHasDefinition);
    EXPECT_FALSE(dockHasDefinition);
    (void)dockMission;
    std::unique_ptr<boomBirds::IMissionSource> dockSource =
        boomBirds::app::createMissionSource(dockConfig, boomBirds::MissionDefinition{}, false, error);
    ASSERT_NE(dockSource, nullptr) << error;
    EXPECT_EQ(dockSource->name(), "dock");
    EXPECT_EQ(dockSource->status(), boomBirds::MissionSourceState::Unavailable);
    EXPECT_FALSE(dockSource->poll(boomBirds::RuntimeTime{}).has_value());

    // Missing mission file is a MissionConfigError (application maps it to exit 2).
    ApplicationConfig missingConfig;
    missingConfig.missionSource = boomBirds::config::MissionSourceKind::Config;
    missingConfig.missionFile = (onboardRoot() / "config/missions/does_not_exist.yaml").string();
    bool missingHasDefinition = false;
    EXPECT_THROW(boomBirds::app::loadConfiguredMission(missingConfig, missingHasDefinition),
                 boomBirds::MissionConfigError);
}

TEST(CommandLineTest, FindsOptionValuesForVisionArguments) {
    EXPECT_EQ(boomBirds::app::findOptionValue({"--config", "/tmp/a.yaml"}, "--config"), "/tmp/a.yaml");
    EXPECT_EQ(boomBirds::app::findOptionValue({"--config=/tmp/a.yaml", "--output-dir=/tmp/out"}, "--config"),
              "/tmp/a.yaml");
    EXPECT_EQ(boomBirds::app::findOptionValue({"--mode", "onboard", "--output-dir", "/tmp/out"}, "--output-dir"),
              "/tmp/out");
    EXPECT_FALSE(boomBirds::app::findOptionValue({"--mode", "onboard"}, "--config").has_value());
    EXPECT_FALSE(boomBirds::app::findOptionValue({"--config"}, "--config").has_value());
    EXPECT_FALSE(boomBirds::app::findOptionValue({"--config", "--output-dir", "/tmp/out"}, "--config").has_value());
}
