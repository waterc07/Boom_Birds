#include <gtest/gtest.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <vector>

#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "hal/replay/ReplayFormat.hpp"

namespace {

namespace fs = std::filesystem;

fs::path onboardRoot() { return BB_ONBOARD_SOURCE_DIR; }

fs::path buildRoot() {
    char buffer[4096];
    const ssize_t length = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if (length <= 0) {
        return {};
    }
    buffer[length] = '\0';
    return fs::path(buffer).parent_path().parent_path();
}

std::string readText(const fs::path& path) {
    std::ifstream input(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

class TempDir {
public:
    explicit TempDir(const std::string& tag) {
        static int counter = 0;
        path_ = fs::temp_directory_path() /
                ("bb_route_entry_" + std::to_string(static_cast<long long>(::getpid())) + "_" + tag + "_" +
                 std::to_string(counter++));
        std::error_code error;
        fs::remove_all(path_, error);
        fs::create_directories(path_, error);
    }
    ~TempDir() {
        std::error_code error;
        fs::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    const fs::path& path() const { return path_; }

private:
    fs::path path_;
};

struct ProcessResult {
    int exitCode{1};
    std::string out;
    std::string err;
};

ProcessResult runProcess(const fs::path& executable, const std::vector<std::string>& arguments,
                         const fs::path& workingDirectory, const fs::path& logDirectory,
                         const std::string& tag) {
    ProcessResult result;
    const fs::path stdoutPath = logDirectory / (tag + ".stdout");
    const fs::path stderrPath = logDirectory / (tag + ".stderr");
    std::vector<std::string> storage;
    storage.push_back(executable.string());
    for (const auto& argument : arguments) {
        storage.push_back(argument);
    }
    std::vector<char*> argv;
    argv.reserve(storage.size() + 1);
    for (auto& argument : storage) {
        argv.push_back(argument.data());
    }
    argv.push_back(nullptr);
    const pid_t pid = ::fork();
    if (pid < 0) {
        result.err = "fork failed";
        return result;
    }
    if (pid == 0) {
        if (!workingDirectory.empty() && ::chdir(workingDirectory.c_str()) != 0) {
            ::_exit(126);
        }
        const int outFd = ::open(stdoutPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        const int errFd = ::open(stderrPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (outFd >= 0) {
            ::dup2(outFd, STDOUT_FILENO);
            ::close(outFd);
        }
        if (errFd >= 0) {
            ::dup2(errFd, STDERR_FILENO);
            ::close(errFd);
        }
        ::execv(executable.c_str(), argv.data());
        ::_exit(127);
    }
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) {
            result.err = "waitpid failed";
            return result;
        }
    }
    if (WIFEXITED(status)) {
        result.exitCode = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        result.exitCode = 128 + WTERMSIG(status);
    } else {
        result.exitCode = 1;
    }
    result.out = readText(stdoutPath);
    result.err = readText(stderrPath);
    return result;
}

void expectContains(const std::string& text, const std::string& needle) {
    EXPECT_NE(text.find(needle), std::string::npos) << "missing: " << needle << "\n---\n" << text;
}

}  // namespace

// L2 入口验证：bb_simulation 以旧 27UC mission.json 路线任务运行（绝对 ENU 航点 + 逆序返航 +
// 1.25 m 进近 + home 降落）；同时确保未迁移的 fault/obstacle 路线在入口处被显式拒绝。
TEST(RouteMissionEntryTest, SimulationRunsLegacyWaypointRouteJsonEndToEnd) {
    const fs::path simulation = buildRoot() / "bb_simulation";
    if (!fs::exists(simulation)) {
        GTEST_SKIP() << "bb_simulation not built at " << simulation;
    }
    TempDir directory("route_json");
    const fs::path output = directory.path() / "out";
    const fs::path config = onboardRoot() / "config/runtime/simulation.yaml";
    const fs::path scenario = onboardRoot() / "config/scenarios/route_hover.yaml";
    const fs::path mission = onboardRoot() / "tests/fixtures/missions/legacy_route_hover.json";
    ASSERT_TRUE(fs::exists(config));
    ASSERT_TRUE(fs::exists(scenario));
    ASSERT_TRUE(fs::exists(mission));

    const ProcessResult run = runProcess(
        simulation,
        {"--config", config.string(), "--scenario", scenario.string(), "--mission", mission.string(),
         "--output-dir", output.string()},
        directory.path(), directory.path(), "sim_route");
    ASSERT_EQ(run.exitCode, 0) << "stdout:\n" << run.out << "\nstderr:\n" << run.err;

    const std::string summary = readText(output / "simulation-summary.json");
    ASSERT_FALSE(summary.empty());
    expectContains(summary, "\"scenario\": \"route_hover\"");
    expectContains(summary, "\"name\": \"legacy-route-hover\"");
    expectContains(summary, "\"missionDefinition\": {\"name\": \"legacy-route-hover\"");
    expectContains(summary, "\"state\": {\"session\": \"COMPLETE\"");
    expectContains(summary, "\"mission\": {\"state\": \"completed\"");
    expectContains(summary, "\"landedAfterFlight\": true");
    expectContains(summary, "\"disarmedAtEnd\": true");
    expectContains(summary, "\"collisionSamples\": 0");
    expectContains(summary, "\"exitCode\": 0");
    expectContains(summary, "\"complete\": true");
    expectContains(summary, "\"exitReason\": \"all_criteria_met\"");
    // 路线阶段：takeoff -> out(waypoint) -> hold -> out(return) -> land -> cut -> complete。
    expectContains(summary, "\"phase\": \"takeoff\"");
    expectContains(summary, "\"phase\": \"hold\"");
    expectContains(summary, "\"phase\": \"land\"");
    expectContains(summary, "\"phase\": \"cut\"");

    // 回放元数据记录被覆盖的任务名/场景；录制可由 ReplayFormat 正常读取。
    const boomBirds::ReplayFile replay = boomBirds::loadReplayFile(output / "replay.jsonl");
    EXPECT_EQ(replay.metadata.missionName, "legacy-route-hover");
    EXPECT_EQ(replay.metadata.scenario, "route_hover");
    EXPECT_FALSE(replay.events.empty());
}

TEST(RouteMissionEntryTest, UnsupportedLegacyRouteFeaturesAreRejectedAtEntry) {
    const fs::path simulation = buildRoot() / "bb_simulation";
    if (!fs::exists(simulation)) {
        GTEST_SKIP() << "bb_simulation not built at " << simulation;
    }
    TempDir directory("route_reject");
    const fs::path config = onboardRoot() / "config/runtime/simulation.yaml";
    const fs::path fault = directory.path() / "fault_route.json";
    {
        std::ofstream output(fault, std::ios::binary);
        output << R"JSON({"name": "fault_route", "fault": 1, "gap": 2.2, "team": "blue", "points": [{"x": -1.4, "y": 4.0, "h": 0.58, "speed": 1.2, "hold": 0.0}, {"x": 1.6, "y": 4.0, "h": 0.58, "speed": 1.2, "hold": 0.0}]})JSON";
    }
    const ProcessResult run = runProcess(
        simulation,
        {"--config", config.string(), "--mission", fault.string(), "--output-dir",
         (directory.path() / "out").string()},
        directory.path(), directory.path(), "sim_fault_route");
    EXPECT_EQ(run.exitCode, 2) << run.out << "\n" << run.err;
    expectContains(run.err, "simulation-only");
    EXPECT_FALSE(fs::exists(directory.path() / "out" / "simulation-summary.json"));
}