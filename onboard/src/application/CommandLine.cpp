#include "application/CommandLine.hpp"
#include "config/VehicleConfig.hpp"
#include "hal/raspberry_pi/PlatformProfile.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include <system_error>
#include <utility>

#include "mission/MissionLoader.hpp"
#include "mission/MissionSources.hpp"

namespace boomBirds::app {
namespace {

CommandLineParseResult failWith(std::string message) {
    CommandLineParseResult result;
    result.ok = false;
    result.help = false;
    result.error = std::move(message);
    return result;
}

bool parseModeText(const std::string& text, config::ApplicationMode& mode) {
    if (text == "onboard") {
        mode = config::ApplicationMode::Onboard;
        return true;
    }
    if (text == "simulation") {
        mode = config::ApplicationMode::Simulation;
        return true;
    }
    if (text == "replay") {
        mode = config::ApplicationMode::Replay;
        return true;
    }
    return false;
}

bool parseFiniteDouble(const std::string& text, double& value) {
    if (text.empty()) {
        return false;
    }
    std::string_view view(text);
    if (view.front() == '+') {
        view.remove_prefix(1);
    }
    if (view.empty() || std::isspace(static_cast<unsigned char>(view.front())) != 0) {
        return false;
    }
    double parsed = 0.0;
    const char* begin = view.data();
    const char* end = view.data() + view.size();
    const auto result = std::from_chars(begin, end, parsed);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(parsed)) {
        return false;
    }
    value = parsed;
    return true;
}

bool parsePositiveCount(const std::string& text, std::uint64_t& value) {
    if (text.empty()) {
        return false;
    }
    for (const char character : text) {
        if (character < '0' || character > '9') {
            return false;
        }
    }
    std::uint64_t parsed = 0;
    const char* begin = text.data();
    const char* end = text.data() + text.size();
    const auto result = std::from_chars(begin, end, parsed);
    if (result.ec != std::errc{} || result.ptr != end || parsed == 0) {
        return false;
    }
    value = parsed;
    return true;
}

std::string quoteArgument(const std::string& value) {
    return "'" + value + "'";
}

}  // namespace

bool isHelpRequest(const std::string& argument) {
    return argument == "--help" || argument == "-h";
}

bool isHelpRequest(const std::vector<std::string>& arguments) {
    return std::any_of(arguments.begin(), arguments.end(),
                       [](const std::string& argument) { return isHelpRequest(argument); });
}

CommandLineParseResult parseCoreCommandLine(const std::vector<std::string>& arguments) {
    CommonOptions options;
    if (isHelpRequest(arguments)) {
        CommandLineParseResult result;
        result.ok = true;
        result.help = true;
        return result;
    }

    bool modeSet = false;
    bool configSet = false;
    bool missionSet = false;
    bool replayFileSet = false;
    bool scenarioSet = false;
    std::set<std::string> seen;

    auto markSeen = [&seen](const std::string& canonical, std::string& error) -> bool {
        if (!seen.insert(canonical).second) {
            error = "option " + quoteArgument(canonical) + " specified more than once / 参数 " + canonical + " 重复";
            return false;
        }
        return true;
    };

    for (std::size_t index = 0; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        if (argument.empty()) {
            return failWith("empty argument is not allowed / 不接受空参数");
        }
        if (argument.rfind("--", 0) != 0) {
            if (argument.rfind("-", 0) == 0) {
                return failWith("unknown option " + quoteArgument(argument) + " / 未知参数 " + quoteArgument(argument));
            }
            return failWith("unexpected positional argument " + quoteArgument(argument) + " / 不支持的裸参数 " +
                            quoteArgument(argument));
        }

        std::string name = argument;
        std::optional<std::string> inlineValue;
        const std::size_t equals = argument.find('=');
        if (equals != std::string::npos) {
            name = argument.substr(0, equals);
            inlineValue = argument.substr(equals + 1);
        }

        auto rejectInlineValue = [&name, &inlineValue]() -> std::optional<CommandLineParseResult> {
            if (inlineValue.has_value()) {
                return failWith("option " + quoteArgument(name) + " does not take a value / 参数 " + name +
                                " 不接受取值");
            }
            return std::nullopt;
        };

        auto takeValue = [&](std::string& out, std::string& error) -> bool {
            if (inlineValue.has_value()) {
                out = *inlineValue;
                return true;
            }
            if (index + 1 >= arguments.size()) {
                error = "option " + quoteArgument(name) + " requires a value / 参数 " + name + " 缺少取值";
                return false;
            }
            const std::string& next = arguments[index + 1];
            if (next.rfind("--", 0) == 0) {
                error = "option " + quoteArgument(name) + " requires a value / 参数 " + name + " 缺少取值";
                return false;
            }
            out = next;
            ++index;
            return true;
        };

        std::string error;
        std::string rawValue;

        if (name == "--help") {
            if (auto rejected = rejectInlineValue()) {
                return *rejected;
            }
            options.help = true;
            continue;
        }
        if (name == "--allow-real-output") {
            if (auto rejected = rejectInlineValue()) {
                return *rejected;
            }
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            options.allowRealOutput = true;
            continue;
        }
        if (name == "--environment") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            const std::optional<sitl::Environment> environment = sitl::parseEnvironment(rawValue);
            if (!environment.has_value() ||
                (*environment != sitl::Environment::Sitl && *environment != sitl::Environment::Sih)) {
                return failWith("invalid value for --environment: " + quoteArgument(rawValue) +
                                " (expected sitl|sih; only explicit local simulation environments are selectable) / "
                                "--environment 取值无效: " + quoteArgument(rawValue));
            }
            options.environment = *environment;
            continue;
        }
        if (name == "--sih-pid") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            std::uint64_t value = 0;
            if (!parsePositiveCount(rawValue, value) ||
                value > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) {
                return failWith("invalid value for --sih-pid: " + quoteArgument(rawValue) +
                                " (expected a positive PID <= " +
                                std::to_string(std::numeric_limits<int>::max()) + ") / --sih-pid 取值无效");
            }
            options.sihPid = static_cast<int>(value);
            continue;
        }
        if (name == "--sih-pid-file") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            std::string value;
            if (!takeValue(value, error)) {
                return failWith(error);
            }
            options.sihPidFile = value;
            continue;
        }
        if (name == "--exit-after-session" || name == "--gazebo-clock") {
            if (auto rejected = rejectInlineValue()) {
                return *rejected;
            }
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (name == "--gazebo-clock") {
                options.gazeboClock = true;
            } else {
                options.exitAfterSession = true;
            }
            continue;
        }
        if (name == "--mode") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            if (!parseModeText(rawValue, options.mode)) {
                return failWith("invalid value for --mode: " + quoteArgument(rawValue) +
                                " (expected onboard|simulation|replay) / --mode 取值无效: " + quoteArgument(rawValue));
            }
            modeSet = true;
            continue;
        }
        if (name == "--config") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(options.configPath, error)) {
                return failWith(error);
            }
            configSet = true;
            continue;
        }
        if (name == "--tag-frames") {
            if (!markSeen(name, error) || !takeValue(options.tagFrames, error)) {
                return failWith(error);
            }
            if (options.tagFrames.empty()) {
                return failWith("--tag-frames requires a JSONL file");
            }
            continue;
        }
        if (name == "--tag-camera") {
            if (!markSeen(name, error) || !takeValue(options.tagCamera, error)) {
                return failWith(error);
            }
            if (options.tagCamera.empty()) {
                return failWith("--tag-camera requires a simulated camera calibration");
            }
            continue;
        }
        if (name == "--apply-recovery") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            options.applyRecovery = true;
            continue;
        }
        if (name == "--recovery-file") {
            if (!markSeen(name, error) || !takeValue(options.recoveryFile, error)) {
                return failWith(error);
            }
            if (options.recoveryFile.empty()) {
                return failWith("--recovery-file requires a non-empty path");
            }
            continue;
        }
        if (name == "--ego-library") {
            if (!markSeen(name, error) || !takeValue(options.egoLibrary, error)) {
                return failWith(error);
            }
            if (options.egoLibrary.empty()) {
                return failWith("--ego-library requires a trusted local library path");
            }
            continue;
        }
        if (name == "--mission") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(options.missionPath, error)) {
                return failWith(error);
            }
            missionSet = true;
            continue;
        }
        if (name == "--replay-file") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(options.replayFile, error)) {
                return failWith(error);
            }
            replayFileSet = true;
            continue;
        }
        if (name == "--scenario") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(options.scenarioPath, error)) {
                return failWith(error);
            }
            scenarioSet = true;
            continue;
        }
        if (name == "--output-dir") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(options.outputDir, error)) {
                return failWith(error);
            }
            continue;
        }
        if (name == "--duration-s") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            double value = 0.0;
            if (!parseFiniteDouble(rawValue, value) || !(value > 0.0)) {
                return failWith("invalid value for --duration-s: " + quoteArgument(rawValue) +
                                " (expected a finite number > 0) / --duration-s 取值无效，需要大于 0 的有限数");
            }
            options.durationS = value;
            continue;
        }
        if (name == "--speed") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            double value = 0.0;
            if (!parseFiniteDouble(rawValue, value) || value < 0.0) {
                return failWith("invalid value for --speed: " + quoteArgument(rawValue) +
                                " (expected a finite number >= 0; 0 means as fast as possible) / --speed 取值无效");
            }
            options.speed = value;
            continue;
        }
        if (name == "--max-events") {
            if (!markSeen(name, error)) {
                return failWith(error);
            }
            if (!takeValue(rawValue, error)) {
                return failWith(error);
            }
            std::uint64_t value = 0;
            if (!parsePositiveCount(rawValue, value)) {
                return failWith("invalid value for --max-events: " + quoteArgument(rawValue) +
                                " (expected an integer >= 1) / --max-events 取值无效，需要正整数");
            }
            options.maxEvents = value;
            continue;
        }
        return failWith("unknown option " + quoteArgument(name) + " / 未知参数 " + quoteArgument(name));
    }

    if (!modeSet) {
        return failWith("missing required option '--mode' / 缺少必填参数 --mode");
    }
    if (!configSet) {
        return failWith("missing required option '--config' / 缺少必填参数 --config");
    }
    if (options.configPath.empty()) {
        return failWith("option '--config' must not be empty / 参数 --config 不能为空");
    }
    if (!options.tagFrames.empty()) {
        if (options.mode != config::ApplicationMode::Replay || options.tagCamera.empty() || !replayFileSet) {
            return failWith("--tag-frames needs --tag-camera and --replay-file in replay mode");
        }
        options.tagFrames = normalizePathText(options.tagFrames);
    }
    if (!options.tagCamera.empty()) {
        const bool stream = options.mode == config::ApplicationMode::Replay && !replayFileSet;
        if (options.mode == config::ApplicationMode::Onboard || !missionSet ||
            (replayFileSet && options.tagFrames.empty()) || !options.recoveryFile.empty() ||
            !options.egoLibrary.empty() || (stream && (options.maxEvents || options.speed))) {
            return failWith("--tag-camera requires a simulated or replayed --mission, file replay needs --tag-frames");
        }
        options.tagCamera = normalizePathText(options.tagCamera);
    }
    if (options.applyRecovery && options.recoveryFile.empty()) {
        return failWith("--apply-recovery requires --recovery-file");
    }
    if (!options.recoveryFile.empty()) {
        if (options.mode == config::ApplicationMode::Onboard ||
            (options.mode == config::ApplicationMode::Simulation && !options.applyRecovery)) {
            return failWith("--recovery-file requires replay or explicit --apply-recovery in simulation");
        }
        options.recoveryFile = normalizePathText(options.recoveryFile);
    }
    if (!options.egoLibrary.empty()) {
        if (options.mode == config::ApplicationMode::Onboard) {
            return failWith("--ego-library is restricted to simulation and replay");
        }
        options.egoLibrary = normalizePathText(options.egoLibrary);
    }
    if (missionSet && options.missionPath.empty()) {
        return failWith("option '--mission' must not be empty / 参数 --mission 不能为空");
    }
    if (replayFileSet && options.replayFile.empty()) {
        return failWith("option '--replay-file' must not be empty / 参数 --replay-file 不能为空");
    }
    if (scenarioSet && options.scenarioPath.empty()) {
        return failWith("option '--scenario' must not be empty / 参数 --scenario 不能为空");
    }
    if (seen.count("--output-dir") != 0 && options.outputDir.empty()) {
        return failWith("option '--output-dir' must not be empty / 参数 --output-dir 不能为空");
    }

    if (options.allowRealOutput && options.mode != config::ApplicationMode::Onboard) {
        return failWith("--allow-real-output is only valid with --mode onboard / 仅 onboard 模式支持 "
                        "--allow-real-output");
    }
    if (replayFileSet && options.mode != config::ApplicationMode::Replay) {
        return failWith("--replay-file is only valid with --mode replay / 仅 replay 模式支持 --replay-file");
    }
    if (scenarioSet && options.mode != config::ApplicationMode::Simulation) {
        return failWith("--scenario is only valid with --mode simulation / 仅 simulation 模式支持 --scenario");
    }
    if (options.durationS.has_value() && options.mode != config::ApplicationMode::Simulation) {
        return failWith("--duration-s is only valid with --mode simulation / 仅 simulation 模式支持 --duration-s");
    }
    if (options.speed.has_value() && options.mode != config::ApplicationMode::Replay) {
        return failWith("--speed is only valid with --mode replay / 仅 replay 模式支持 --speed");
    }
    if (options.maxEvents.has_value() && options.mode != config::ApplicationMode::Replay) {
        return failWith("--max-events is only valid with --mode replay / 仅 replay 模式支持 --max-events");
    }
    if (options.gazeboClock && (options.mode != config::ApplicationMode::Onboard ||
                                options.allowRealOutput || options.environment)) {
        return failWith("--gazebo-clock requires onboard dry_run without output authorization");
    }
    if (options.exitAfterSession && options.mode != config::ApplicationMode::Onboard) {
        return failWith("--exit-after-session is only valid with --mode onboard / 仅 onboard 模式支持 "
                        "--exit-after-session");
    }
    if (options.environment.has_value() && options.mode != config::ApplicationMode::Onboard) {
        return failWith("--environment is only valid with --mode onboard / 仅 onboard 模式支持 --environment");
    }
    if (options.environment.has_value() && options.allowRealOutput) {
        return failWith("--environment sitl|sih cannot be combined with --allow-real-output; test-only output never "
                        "authorizes real hardware / --environment 与 --allow-real-output 互斥");
    }
    if (options.sihPid.has_value() &&
        (!options.environment.has_value() || *options.environment != sitl::Environment::Sih)) {
        return failWith("--sih-pid is only valid with --environment sih / 仅 --environment sih 支持 --sih-pid");
    }
    if (options.sihPidFile.has_value() &&
        (!options.environment.has_value() || *options.environment != sitl::Environment::Sih)) {
        return failWith("--sih-pid-file is only valid with --environment sih / 仅 --environment sih 支持 "
                        "--sih-pid-file");
    }
    if (options.sihPid.has_value() && options.sihPidFile.has_value()) {
        return failWith("--sih-pid and --sih-pid-file are mutually exclusive / --sih-pid 与 --sih-pid-file 不能同时给出");
    }
    if (options.sihPidFile.has_value() && options.sihPidFile->empty()) {
        return failWith("option '--sih-pid-file' must not be empty / 参数 --sih-pid-file 不能为空");
    }

    if (!options.outputDir.empty()) {
        options.outputDir = normalizePathText(options.outputDir);
    }
    if (!options.missionPath.empty()) {
        options.missionPath = normalizePathText(options.missionPath);
    }
    if (!options.replayFile.empty()) {
        options.replayFile = normalizePathText(options.replayFile);
    }
    if (!options.scenarioPath.empty()) {
        options.scenarioPath = normalizePathText(options.scenarioPath);
    }
    if (options.sihPidFile.has_value()) {
        options.sihPidFile = normalizePathText(*options.sihPidFile);
    }
    options.configPath = normalizePathText(options.configPath);

    CommandLineParseResult result;
    result.ok = true;
    result.help = false;
    result.options = options;
    return result;
}

std::string coreUsageText(const std::string& programName) {
    const bool simulationHelper = programName == "bb_core_sim";
    std::string text;
    if (simulationHelper) {
        text += "bb_core_sim - internal simulation core helper (launched by bb_simulation; --mode simulation only)\n";
        text += "\nUsage:\n  bb_core_sim --mode simulation --config <yaml> [simulation options]\n";
        text += "\nRequired:\n  --mode <mode>            simulation (only)\n";
    } else {
        text += "bb_core - Boom Birds onboard core (onboard | replay; simulation runs in bb_core_sim via bb_simulation)\n";
        text += "\nUsage:\n  bb_core --mode <onboard|replay> --config <yaml> [options]\n";
        text += "  bb_simulation --config <yaml> [simulation options]   (starts sibling bb_core_sim --mode simulation)\n";
        text += "\nRequired:\n  --mode <mode>            onboard | replay (simulation: use bb_simulation / bb_core_sim)\n";
    }
    text +=
        "  --config <yaml>          application config YAML; its mode must match --mode\n"
        "\n"
        "Options:\n"
        "  --allow-real-output      onboard only: explicit CLI authorization for real_hardware output.\n"
        "                           Still requires config output.authorization=real_hardware,\n"
        "                           output.hardware_verified=true, measured calibration and a\n"
        "                           BB_BUILD_ROS2=ON build; never downgrades real_hardware to dry_run.\n"
        "  --gazebo-clock           onboard dry_run only: poll the scheduler on ROS /clock\n"
        "  --environment <sitl|sih> onboard only: explicitly select a local simulation environment for a\n"
        "                           test-only MAVROS sink (default off; never enabled by env vars/YAML).\n"
        "                           Forces hardware_verified=false, rejects real_hardware/measured\n"
        "                           calibration and --allow-real-output, and keeps all safety gates.\n"
        "  --sih-pid <pid>          sih only: PID of the running PX4 SIH process (verified via /proc).\n"
        "  --sih-pid-file <path>    sih only: file with the running PX4 SIH PID (written by launch wrapper);\n"
        "                           mutually exclusive with --sih-pid.\n"
        "  --tag-camera <yaml>      simulated nadir model for --mission, stdin in replay without --replay-file\n"
        "  --tag-frames <jsonl>     match nadir samples to a simulation --replay-file by capture timestamp\n"
        "  --recovery-file <yaml>   observe recovery in replay, or supply samples with --apply-recovery\n"
        "  --apply-recovery         drive simulation or dry replay from recovery decisions\n"
        "  --ego-library <path>     simulation/replay only: load a trusted local EGO astar.so\n"
        "  --mission <yaml>         all modes: override config mission_file with this mission / task-pack\n"        "                           YAML (absolute or CWD-relative); config mission_source must not be\n"        "                           dock; missing/invalid mission file exits 2\n"        "  --replay-file <path>     replay only: override config replay_file\n"
        "  --scenario <yaml>        simulation only: override scenario path\n"
        "                           (default: <config-dir>/../scenarios/hover.yaml)\n"
        "  --output-dir <dir>       output directory. simulation writes replay.jsonl and\n"
        "                           simulation-summary.json here; replay writes commands.jsonl,\n"
        "                           session.jsonl and replay-summary.json here. Logs go to\n"
        "                           <dir>/logs. Without this option logs follow config\n"
        "                           logging.directory; simulation/replay artifacts default to\n"
        "                           <cwd>/simulation-output or <cwd>/replay-output.\n"
        "  --duration-s <double>    simulation only: override scenario duration_s (> 0)\n"
        "  --speed <double>         replay only: wall-clock pacing speed (>= 0; 0 = as fast as possible)\n"
        "  --max-events <n>         replay only: deliver at most n input events (>= 1)\n"
        "  --exit-after-session     onboard only: exit when the flight session reaches a terminal state\n"
        "  --help, -h               show this help and exit 0\n"
        "\n"
        "Exit codes:\n"
        "  0  success / graceful shutdown\n"
        "  1  runtime or output failure\n"
        "  2  CLI, configuration or authorization error\n"
        "  3  replay only: PARTIAL - input events exhausted before the session reached COMPLETE\n";
    return text;
}

std::string supervisorUsageText(const std::string& programName, config::ApplicationMode mode) {
    const std::string modeText = config::toString(mode);
    std::string text;
    text += programName + " - thin process supervisor for '" + modeText + "' mode\n\n";
    const std::string coreName =
        mode == config::ApplicationMode::Simulation ? "bb_core_sim" : "bb_core";
    text += "Usage:\n  " + programName + " --config <yaml> [" + coreName + " options]\n\n";
    text += "Behavior:\n";
    text += "  * locates the sibling " + coreName + " in " + programName + "'s own directory and execs it\n";
    text += "    without a shell, passing all arguments plus --mode " + modeText + ";\n";
    if (mode == config::ApplicationMode::Onboard) {
        text += "  * always starts the sibling bb_vision with --config <yaml> [--output-dir <dir>];\n";
        text += "    a clean exit (0) of bb_vision (for example cameras disabled) does not stop " + coreName + ",\n";
        text += "    a non-zero exit or signal of bb_vision stops " + coreName + " and is returned as failure;\n";
    }
    text += "  * forwards SIGINT/SIGTERM to all children and waits for them;\n";
    text += "  * when " + coreName + " exits, any remaining child is stopped (SIGTERM, then SIGKILL after timeout);\n";
    text += "  * returns " + coreName + "'s exit code (128+signal if signalled); 2 on supervisor launch errors.\n\n";
    text += "Options are passed through to " + coreName + "; run '" + coreName + " --help' for the full option list.\n";
    text += "  --help, -h               show this help and exit 0\n";
    return text;
}

ResolvedOutputLayout resolveOutputLayout(const CommonOptions& options, const config::ApplicationConfig& config) {
    ResolvedOutputLayout layout;
    switch (options.mode) {
        case config::ApplicationMode::Onboard: layout.logFileName = "onboard.jsonl"; break;
        case config::ApplicationMode::Simulation: layout.logFileName = "simulation.jsonl"; break;
        case config::ApplicationMode::Replay: layout.logFileName = "replay-runtime.jsonl"; break;
    }
    if (!options.outputDir.empty()) {
        layout.outputDirectory = normalizePathText(options.outputDir);
        layout.logDirectory =
            (std::filesystem::path(layout.outputDirectory) / "logs").lexically_normal().string();
        return layout;
    }
    if (options.mode == config::ApplicationMode::Simulation) {
        layout.outputDirectory = normalizePathText("simulation-output");
        layout.logDirectory = config.logging.directory;
    } else if (options.mode == config::ApplicationMode::Replay) {
        layout.outputDirectory = config.replayOutputDirectory.empty()
                                     ? normalizePathText("replay-output")
                                     : normalizePathText(config.replayOutputDirectory);
        layout.logDirectory = config.logging.directory;
    } else {
        layout.outputDirectory.clear();
        layout.logDirectory = config.logging.directory;
    }
    return layout;
}

std::string platformFingerprint(const config::ApplicationConfig& config) {
    const auto directory = std::filesystem::path(config.configPath).parent_path().parent_path() / "platform";
    std::string text = std::string(" platform=") + config::platformName() + " vehicle=" + config::kVehicle.name;
    if (!std::filesystem::is_directory(directory)) {
        return text + " platform_profile=not_supplied";
    }
    const auto target = loadPlatformProfile(directory, config::kPlatform);
    const auto airframe = loadCurrentAirframeProfile(directory);
    return text + " target_arch=" + target.targetArch + " airframe=" + airframe.name +
           " declared_camera=" + target.cameraBackend + " declared_inference=" + target.inferenceBackend;
}

std::string normalizePathText(const std::string& path) {
    if (path.empty()) {
        return {};
    }
    std::error_code error;
    const std::filesystem::path input(path);
    const std::filesystem::path absolute = std::filesystem::absolute(input, error);
    if (error) {
        return input.lexically_normal().string();
    }
    return absolute.lexically_normal().string();
}

bool writeTextFile(const std::filesystem::path& path, const std::string& content, std::string& error) {
    std::error_code ec;
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path(), ec);
        if (ec) {
            error = "cannot create output directory '" + path.parent_path().string() + "': " + ec.message();
            return false;
        }
    }
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        error = "cannot open output file '" + path.string() + "' for writing";
        return false;
    }
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    out.flush();
    if (!out.good()) {
        error = "failed to write output file '" + path.string() + "'";
        return false;
    }
    out.close();
    if (out.fail()) {
        error = "failed to close output file '" + path.string() + "'";
        return false;
    }
    return true;
}

void appendStartupLogLine(const std::string& logDirectory, const std::string& logFileName,
                          std::int64_t runtimeTimestampNs, const std::string& message) {
    if (logDirectory.empty() || logFileName.empty()) {
        return;
    }
    std::error_code ec;
    const std::filesystem::path directory(logDirectory);
    std::filesystem::create_directories(directory, ec);
    if (ec) {
        return;
    }
    std::ofstream out(directory / logFileName, std::ios::binary | std::ios::app);
    if (!out) {
        return;
    }
    std::string line;
    line += "{\"wallTimestamp\":\"";
    line += wallClockUtcNowIso8601();
    line += "\",\"runtimeTimestampNs\":";
    line += std::to_string(runtimeTimestampNs);
    line += ",\"level\":\"info\",\"module\":\"application\",\"task\":\"startup\",\"sessionId\":0,\"vehicleId\":";
    line += std::to_string(config::kVehicleId);
    line += ",\"message\":\"";
    line += jsonEscape(message);
    line += "\"}\n";
    out << line;
    out.flush();
}

std::string wallClockUtcNowIso8601() {
    const auto now = std::chrono::system_clock::now();
    const auto millisecondsSinceEpoch =
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    const std::time_t seconds = static_cast<std::time_t>(millisecondsSinceEpoch / 1000);
    std::tm utc{};
    gmtime_r(&seconds, &utc);
    char base[40];
    std::strftime(base, sizeof(base), "%Y-%m-%dT%H:%M:%S", &utc);
    const long long fraction = (static_cast<long long>(millisecondsSinceEpoch % 1000) + 1000) % 1000;
    char buffer[80];
    std::snprintf(buffer, sizeof(buffer), "%s.%03lldZ", base, fraction);
    return std::string(buffer);
}

std::string jsonEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 8);
    static const char* kHex = "0123456789abcdef";
    for (const char character : text) {
        const unsigned char byte = static_cast<unsigned char>(character);
        switch (character) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (byte < 0x20) {
                    out += "\\u00";
                    out += kHex[(byte >> 4) & 0x0F];
                    out += kHex[byte & 0x0F];
                } else {
                    out += character;
                }
                break;
        }
    }
    return out;
}

std::string formatJsonDouble(double value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    if (result.ec != std::errc{}) {
        return "null";
    }
    return std::string(buffer, result.ptr);
}

std::string formatJsonVector3(const Vec3& value) {
    return "[" + formatJsonDouble(value.x()) + "," + formatJsonDouble(value.y()) + "," +
           formatJsonDouble(value.z()) + "]";
}

MissionDefinition defaultHoverMission() {
    MissionDefinition mission;
    mission.name = "default-hover";
    mission.homePositionEnuM = Vec3{0.0, 0.0, 0.0};
    mission.homeYawEnuRad = 0.0;
    Waypoint waypoint;
    waypoint.positionEnuM = Vec3{0.0, 0.0, 0.80};
    waypoint.yawEnuRad = 0.0;
    waypoint.holdTimeS = 2.0;
    mission.waypoints.push_back(waypoint);
    mission.positionToleranceM = 0.08;
    mission.speedToleranceMps = 0.12;
    mission.takeoffSpeedMps = 0.30;
    mission.transitSpeedMps = 0.30;
    mission.landingSpeedMps = 0.25;
    mission.landAtEnd = true;
    return mission;
}

MissionDefinition loadConfiguredMission(const config::ApplicationConfig& config, bool& hasDefinition) {
    hasDefinition = false;
    if (!config.missionFile.empty()) {
        MissionDefinition definition = loadMissionDefinition(config.missionFile);
        hasDefinition = true;
        return definition;
    }
    if (config.missionSource == config::MissionSourceKind::Simulation) {
        hasDefinition = true;
        return defaultHoverMission();
    }
    return MissionDefinition{};
}

std::unique_ptr<IMissionSource> createMissionSource(const config::ApplicationConfig& config,
                                                    const MissionDefinition& definition, bool hasDefinition,
                                                    std::string& error) {
    error.clear();
    switch (config.missionSource) {
        case config::MissionSourceKind::Config:
            if (!hasDefinition) {
                error = "mission_source=config requires a non-empty mission_file / mission_source=config 需要非空 "
                        "mission_file";
                return nullptr;
            }
            return std::make_unique<ConfigMissionSource>(definition);
        case config::MissionSourceKind::Simulation: {
            const MissionDefinition effective = hasDefinition ? definition : defaultHoverMission();
            SimulationMissionSource::TimedCommand timed;
            timed.at = RuntimeTime{};
            timed.command.type = MissionCommand::Type::Start;
            timed.command.definition = effective;
            timed.command.reason = "simulation_source";
            std::vector<SimulationMissionSource::TimedCommand> commands;
            commands.push_back(std::move(timed));
            return std::make_unique<SimulationMissionSource>(std::move(commands));
        }
        case config::MissionSourceKind::Dock:
            // Dock protocol/hardware is undefined; DockMissionSource explicitly reports Unavailable.
            return std::make_unique<DockMissionSource>();
    }
    error = "unknown mission_source value / 未知 mission_source";
    return nullptr;
}

}  // namespace boomBirds::app
