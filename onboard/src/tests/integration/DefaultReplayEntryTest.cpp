#include <gtest/gtest.h>

#include <algorithm>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <unistd.h>

#include "application/CommandLine.hpp"
#include "application/ReplayDriver.hpp"

namespace {

using namespace boomBirds;

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

TEST(DefaultReplayEntryTest, ShippedReplayConfigAndFixtureCompleteWithSameCommandsAsSimulation) {
    const std::filesystem::path root = onboardRoot();
    const std::filesystem::path output = std::filesystem::temp_directory_path() /
                                         ("bb_default_replay_" + std::to_string(static_cast<long long>(::getpid())));
    std::error_code ec;
    std::filesystem::remove_all(output, ec);
    std::filesystem::create_directories(output, ec);

    app::CommonOptions options;
    options.mode = config::ApplicationMode::Replay;
    options.configPath = (root / "config/runtime/replay.yaml").string();
    options.outputDir = output.string();
    // Deliberately do not override --replay-file or output: defaults from shipped replay.yaml must work.
    const int exitCode = app::runReplay(options);
    const std::string summary = readText(output / "replay-summary.json");
    EXPECT_EQ(exitCode, 0) << summary;
    EXPECT_NE(summary.find("\"status\": \"complete\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"gateAccepted\": 603"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"delivered\": 1504"), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"name\": \"recording\""), std::string::npos) << summary;
    EXPECT_NE(summary.find("\"isRealHardware\": false"), std::string::npos) << summary;
    EXPECT_NE(readText(output / "commands.jsonl").find("\"sink\":\"recording\""), std::string::npos);
    const std::string commands = readText(output / "commands.jsonl");
    EXPECT_EQ(std::count(commands.begin(), commands.end(), '\n'), 603);

    std::filesystem::remove_all(output, ec);
}

}  // namespace
