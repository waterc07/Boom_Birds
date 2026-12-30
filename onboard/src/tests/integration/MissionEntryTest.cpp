#include <gtest/gtest.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "config/ProjectConfig.hpp"
#include "hal/replay/ReplayFormat.hpp"

namespace {

namespace fs = std::filesystem;

fs::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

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
                ("bb_mission_entry_" + std::to_string(static_cast<long long>(::getpid())) + "_" + tag + "_" +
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

// 直接 fork/execv 运行入口二进制（不经过 shell），stdout/stderr 落到临时文件，按真实退出码判定。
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
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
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

void expectContains(const std::string& text, const std::string& needle, const std::string& context = "") {
    EXPECT_NE(text.find(needle), std::string::npos) << context << "\nmissing: " << needle << "\n---\n" << text;
}

std::string replaceOnce(std::string text, const std::string& from, const std::string& to) {
    const std::size_t position = text.find(from);
    if (position == std::string::npos) {
        return {};
    }
    text.replace(position, from.size(), to);
    return text;
}

}  // namespace

// L2 入口验证：bb_simulation --config/--mission 端到端跑迁移后的 tag_takeoff_land 任务。
// 仅验证配置迁移与入口透传；不验证旧 Tag 降落（未迁移），也不代表实机/飞行品质证据。
TEST(MissionEntryTest, SimulationWithMissionOverrideRunsMigratedTagTakeoffLand) {
    const fs::path simulation = buildRoot() / "bb_simulation";
    if (!fs::exists(simulation)) {
        GTEST_SKIP() << "bb_simulation not built at " << simulation;
    }
    TempDir directory("mission_override");
    const fs::path output = directory.path() / "out";
    const fs::path config = onboardRoot() / "config/runtime/simulation.yaml";
    const fs::path mission = onboardRoot() / "config/missions/tag_takeoff_land.yaml";
    ASSERT_TRUE(fs::exists(config));
    ASSERT_TRUE(fs::exists(mission));

    const ProcessResult run = runProcess(simulation,
                                         {"--config", config.string(), "--mission", mission.string(), "--output-dir",
                                          output.string()},
                                         directory.path(), directory.path(), "sim_tag_takeoff_land");
    ASSERT_EQ(run.exitCode, 0) << "stdout:\n" << run.out << "\nstderr:\n" << run.err;

    const std::string summary = readText(output / "simulation-summary.json");
    ASSERT_FALSE(summary.empty()) << "simulation-summary.json missing";
    expectContains(summary, "\"name\": \"tag_takeoff_land\"", "missionName from --mission override");
    expectContains(summary, "\"missionDefinition\": {\"name\": \"tag_takeoff_land\"");
    expectContains(summary, "\"mission\": {\"state\": \"completed\"");
    expectContains(summary, "\"state\": {\"session\": \"COMPLETE\"");
    expectContains(summary, "\"exitCode\": 0");
    expectContains(summary, "\"complete\": true");
    expectContains(summary, "\"landedAfterFlight\": true");
    expectContains(summary, "\"disarmedAtEnd\": true");
    expectContains(summary, "\"collisionSamples\": 0");
    expectContains(summary, "\"termination\": \"session_complete\"");
    // 迁移后的起飞/巡航/降落限速进入参考（0.30 / 0.15）；任务包参数不改变现有控制器上限。
    expectContains(summary, "\"exitReason\": \"all_criteria_met\"");

    // 录制元数据记录被覆盖后的任务名；事件可被回放读取。
    const boomBirds::ReplayFile replay = boomBirds::loadReplayFile(output / "replay.jsonl");
    EXPECT_EQ(replay.metadata.missionName, "tag_takeoff_land");
    EXPECT_EQ(replay.metadata.scenario, "hover");
    EXPECT_FALSE(replay.events.empty());
    // 入口进程未写仓库：输出仅位于临时目录。
    EXPECT_TRUE(fs::exists(output / "logs" / "simulation.jsonl"));
}

TEST(MissionEntryTest, MissingMissionFileOverrideFailsAsConfigError) {
    const fs::path simulation = buildRoot() / "bb_simulation";
    if (!fs::exists(simulation)) {
        GTEST_SKIP() << "bb_simulation not built at " << simulation;
    }
    TempDir directory("mission_missing");
    const fs::path output = directory.path() / "out";
    const fs::path missing = directory.path() / "no_such_mission.yaml";
    const fs::path config = onboardRoot() / "config/runtime/simulation.yaml";

    const ProcessResult run = runProcess(
        simulation,
        {"--config", config.string(), "--mission", missing.string(), "--output-dir", output.string()},
        directory.path(), directory.path(), "sim_missing_mission");
    EXPECT_EQ(run.exitCode, 2) << "stderr:\n" << run.err;
    expectContains(run.err, missing.string());
    expectContains(run.err, "mission");
    EXPECT_FALSE(fs::exists(output / "simulation-summary.json"))
        << "config error must fail before writing any summary";
}

TEST(MissionEntryTest, ConfigAndMissionOptionErrorsExitWith2) {
    const fs::path simulation = buildRoot() / "bb_simulation";
    if (!fs::exists(simulation)) {
        GTEST_SKIP() << "bb_simulation not built at " << simulation;
    }
    TempDir directory("option_errors");
    const fs::path config = onboardRoot() / "config/runtime/simulation.yaml";
    const fs::path replayConfig = onboardRoot() / "config/runtime/replay.yaml";
    const fs::path mission = onboardRoot() / "config/missions/tag_takeoff_land.yaml";

    // 1) 缺 --config：bb_core_sim 参数错误 2（bb_simulation 透传）。
    {
        const ProcessResult run = runProcess(
            simulation, {"--mission", mission.string(), "--output-dir", (directory.path() / "o1").string()},
            directory.path(), directory.path(), "missing_config");
        EXPECT_EQ(run.exitCode, 2) << run.out << "\n" << run.err;
        expectContains(run.err, "--config");
    }
    // 2) --config 指向 replay 配置（mode 不匹配）：ConfigLoader 错误 2。
    {
        const ProcessResult run = runProcess(
            simulation,
            {"--config", replayConfig.string(), "--output-dir", (directory.path() / "o2").string()},
            directory.path(), directory.path(), "wrong_mode_config");
        EXPECT_EQ(run.exitCode, 2) << run.out << "\n" << run.err;
        expectContains(run.err, "mode");
    }
    // 3) --mission 指向非法任务 YAML：MissionLoader 错误 2（含文件与键路径）。
    {
        const fs::path badMission = directory.path() / "bad_mission.yaml";
        std::ofstream(badMission) << "schema: 1\nname: broken\nhome_position_enu_m: [0, 0, 0]\n";
        const ProcessResult run = runProcess(
            simulation,
            {"--config", config.string(), "--mission", badMission.string(), "--output-dir",
             (directory.path() / "o3").string()},
            directory.path(), directory.path(), "bad_mission");
        EXPECT_EQ(run.exitCode, 2) << run.out << "\n" << run.err;
        expectContains(run.err, badMission.string());
        expectContains(run.err, "mission");
    }
    // 4) mission_source=dock + --mission：配置错误 2（不静默忽略覆盖）。
    {
        const std::string original = readText(config);
        ASSERT_FALSE(original.empty());
        std::string dockYaml = replaceOnce(
            original, "calibration_file: ../calibration/tof_cad_reference.yaml",
            "calibration_file: " + (onboardRoot() / "config/calibration/tof_cad_reference.yaml").string());
        ASSERT_FALSE(dockYaml.empty());
        dockYaml = replaceOnce(dockYaml, "mission_source: config", "mission_source: dock");
        ASSERT_FALSE(dockYaml.empty());
        const fs::path dockConfig = directory.path() / "dock_config.yaml";
        std::ofstream(dockConfig) << dockYaml;
        const ProcessResult run = runProcess(
            simulation,
            {"--config", dockConfig.string(), "--mission", mission.string(), "--output-dir",
             (directory.path() / "o4").string()},
            directory.path(), directory.path(), "dock_with_mission");
        EXPECT_EQ(run.exitCode, 2) << run.out << "\n" << run.err;
        expectContains(run.err, "mission_source");
        expectContains(run.err, "dock");
    }
    // 5) --help 文本包含 --mission（bb_simulation / bb_core_sim / bb_core）。
    {
        const ProcessResult simHelp =
            runProcess(simulation, {"--help"}, directory.path(), directory.path(), "sim_help");
        EXPECT_EQ(simHelp.exitCode, 0);
        // 薄入口帮助只说明透传与 core 帮助入口；完整选项在 bb_core_sim --help 中列出。
        expectContains(simHelp.out, "bb_core_sim --help");
        const fs::path coreSim = buildRoot() / "bb_core_sim";
        if (fs::exists(coreSim)) {
            const ProcessResult coreSimHelp =
                runProcess(coreSim, {"--mode", "simulation", "--help"}, directory.path(), directory.path(),
                           "core_sim_help");
            EXPECT_EQ(coreSimHelp.exitCode, 0);
            expectContains(coreSimHelp.out, "--mission");
        }
        const fs::path core = buildRoot() / "bb_core";
        if (fs::exists(core)) {
            const ProcessResult coreHelp = runProcess(core, {"--help"}, directory.path(), directory.path(),
                                                      "core_help");
            EXPECT_EQ(coreHelp.exitCode, 0);
            expectContains(coreHelp.out, "--mission");
        }
    }
}

TEST(MissionEntryTest, NonRosOnboardAcceptsMissionOptionThenReportsRosBuildRequirement) {
#if !BB_BUILD_ROS2
    const fs::path core = buildRoot() / "bb_core";
    if (!fs::exists(core)) {
        GTEST_SKIP() << "bb_core not built at " << core;
    }
    TempDir directory("onboard_nonros");
    const ProcessResult run = runProcess(
        core,
        {"--mode", "onboard", "--config", (onboardRoot() / "config/runtime/onboard.yaml").string(), "--mission",
         (onboardRoot() / "config/missions/tag_takeoff_land.yaml").string(), "--output-dir",
         (directory.path() / "out").string()},
        directory.path(), directory.path(), "onboard_mission_nonros");
    EXPECT_EQ(run.exitCode, 2) << "stdout:\n" << run.out << "\nstderr:\n" << run.err;
    expectContains(run.err, "BB_BUILD_ROS2=ON");
#else
    GTEST_SKIP() << "onboard requires ROS 2 environment; validated separately in the ROS 2 build";
#endif
}
