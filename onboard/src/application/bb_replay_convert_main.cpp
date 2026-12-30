#include <charconv>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "application/CommandLine.hpp"
#include "hal/replay/OldReplayConverter.hpp"
#include "hal/replay/ReplayFormat.hpp"

namespace {

struct CliOptions {
    bool help{false};
    std::string input;
    std::string output;
    std::string report;
    std::uint64_t defaultEpoch{1};
    std::uint64_t vehicleId{0};
    std::string platform;
    std::string calibrationVersion;
    std::string missionName;
    std::string scenario;
    std::string recordedAt;
};

const char* kUsage =
    "bb_replay_convert - convert legacy frames.jsonl replay input to bb.replay.v1 JSONL\n"
    "\n"
    "Usage:\n"
    "  bb_replay_convert --input <legacy_frames.jsonl> --output <out.replay.jsonl> [options]\n"
    "\n"
    "Options:\n"
    "  --input <path>                 Legacy replay JSONL (old replayFrames measurement rows). Required.\n"
    "  --output <path>                Output bb.replay.v1 JSONL. Required.\n"
    "  --report <path>                Optional deterministic conversion report JSON.\n"
    "  --epoch <uint>=1               Default clock epoch for rows without optional inline epoch (>=1).\n"
    "  --vehicle-id <uint>=0          Metadata vehicleId (0..4294967295).\n"
    "  --platform <text>              Metadata platform (default unknown).\n"
    "  --calibration-version <text>   Metadata/TMF calibrationVersion (default unknown).\n"
    "  --mission-name <text>          Metadata missionName (default unknown).\n"
    "  --scenario <text>              Metadata scenario (default legacy_replay).\n"
    "  --recorded-at <text>           Metadata recordedAtWall (default unknown; never reads wall clock).\n"
    "  -h, --help                     Show this help and exit 0.\n"
    "\n"
    "Output events: one VehicleTelemetry per legacy row; optional TmfRawFrame when the row carries\n"
    "inline \"tof\" (legacy TofFrame fields) or images npz with tof.npy. Legacy replay input has no\n"
    "navigation estimate and no PX4 velocity estimate; this converter does not fabricate them, so the\n"
    "output never contains NavigationState and px4VelocityEstimateValid=false. Unknown/truth-like\n"
    "legacy fields are dropped and listed in the report; truth never enters the output.\n"
    "\n"
    "Exit codes: 0 success; 2 CLI usage/option error; 3 legacy input format/validation error or\n"
    "unsupported images/npz; 1 output/report write failure.\n";

bool parseUnsigned(const std::string& text, std::uint64_t& value) {
    if (text.empty()) {
        return false;
    }
    std::uint64_t parsed = 0;
    const char* const begin = text.data();
    const char* const end = begin + text.size();
    const auto result = std::from_chars(begin, end, parsed, 10);
    if (result.ec != std::errc{} || result.ptr != end) {
        return false;
    }
    value = parsed;
    return true;
}

bool parseArguments(const std::vector<std::string>& arguments, CliOptions& options, std::string& error) {
    for (std::size_t index = 0; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        if (argument == "-h" || argument == "--help") {
            options.help = true;
            return true;
        }
        if (argument.empty() || argument[0] != '-') {
            error = "unexpected positional argument '" + argument + "'";
            return false;
        }
        std::string name = argument;
        std::string value;
        bool inlineValue = false;
        const std::size_t equals = argument.find('=');
        if (equals != std::string::npos) {
            name = argument.substr(0, equals);
            value = argument.substr(equals + 1);
            inlineValue = true;
        }
        const auto takeValue = [&](std::string& target) -> bool {
            if (inlineValue) {
                target = value;
                return true;
            }
            if (index + 1 >= arguments.size()) {
                error = "option '" + name + "' requires a value";
                return false;
            }
            target = arguments[++index];
            return true;
        };
        if (name == "--input") {
            if (!takeValue(options.input)) {
                return false;
            }
        } else if (name == "--output") {
            if (!takeValue(options.output)) {
                return false;
            }
        } else if (name == "--report") {
            if (!takeValue(options.report)) {
                return false;
            }
        } else if (name == "--platform") {
            if (!takeValue(options.platform)) {
                return false;
            }
        } else if (name == "--calibration-version") {
            if (!takeValue(options.calibrationVersion)) {
                return false;
            }
        } else if (name == "--mission-name") {
            if (!takeValue(options.missionName)) {
                return false;
            }
        } else if (name == "--scenario") {
            if (!takeValue(options.scenario)) {
                return false;
            }
        } else if (name == "--recorded-at") {
            if (!takeValue(options.recordedAt)) {
                return false;
            }
        } else if (name == "--epoch" || name == "--vehicle-id") {
            std::string raw;
            if (!takeValue(raw)) {
                return false;
            }
            std::uint64_t parsed = 0;
            if (!parseUnsigned(raw, parsed)) {
                error = "option '" + name + "' expects an unsigned integer, got '" + raw + "'";
                return false;
            }
            if (name == "--epoch") {
                if (parsed < 1) {
                    error = "--epoch must be >= 1";
                    return false;
                }
                options.defaultEpoch = parsed;
            } else {
                if (parsed > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max())) {
                    error = "--vehicle-id must fit uint32";
                    return false;
                }
                options.vehicleId = parsed;
            }
        } else {
            error = "unknown option '" + name + "'";
            return false;
        }
    }
    if (options.help) {
        return true;
    }
    if (options.input.empty()) {
        error = "--input is required";
        return false;
    }
    if (options.output.empty()) {
        error = "--output is required";
        return false;
    }
    return true;
}

std::string jsonStringArray(const std::vector<std::string>& values) {
    std::string out = "[";
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (index != 0) {
            out += ", ";
        }
        out += "\"" + boomBirds::app::jsonEscape(values[index]) + "\"";
    }
    out += "]";
    return out;
}

std::string reportJson(const CliOptions& cli, const boomBirds::OldReplayConversionReport& report) {
    std::ostringstream out;
    out << "{\n";
    out << "  \"schema\": \"bb.legacy-replay-report.v1\",\n";
    out << "  \"input\": \"" << boomBirds::app::jsonEscape(cli.input) << "\",\n";
    out << "  \"output\": \"" << boomBirds::app::jsonEscape(cli.output) << "\",\n";
    out << "  \"rows\": " << report.rows << ",\n";
    out << "  \"telemetryEvents\": " << report.telemetryEvents << ",\n";
    out << "  \"tmfEvents\": " << report.tmfEvents << ",\n";
    out << "  \"hasTmf\": " << (report.hasTmf ? "true" : "false") << ",\n";
    out << "  \"ignoredImageArrays\": " << report.ignoredImageArrays << ",\n";
    out << "  \"unknownFieldValues\": " << report.unknownFieldValues << ",\n";
    out << "  \"unknownFields\": " << jsonStringArray(report.unknownFields) << ",\n";
    out << "  \"droppedTruthFieldValues\": " << report.droppedTruthFieldValues << ",\n";
    out << "  \"droppedTruthFields\": " << jsonStringArray(report.droppedTruthFields) << ",\n";
    out << "  \"epochTransitions\": " << report.epochTransitions << ",\n";
    out << "  \"firstEpoch\": " << report.firstEpoch << ",\n";
    out << "  \"lastEpoch\": " << report.lastEpoch << "\n";
    out << "}\n";
    return out.str();
}

}  // namespace

int main(int argc, char** argv) {
    CliOptions cli;
    std::string error;
    std::vector<std::string> arguments;
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }
    if (!parseArguments(arguments, cli, error)) {
        std::cerr << "bb_replay_convert: " << error << "\n" << kUsage;
        return 2;
    }
    if (cli.help) {
        std::cout << kUsage;
        return 0;
    }

    boomBirds::OldReplayConversionOptions options;
    options.defaultEpoch = cli.defaultEpoch;
    options.metadata.recordedAtWall = cli.recordedAt;
    options.metadata.vehicleId = static_cast<std::uint32_t>(cli.vehicleId);
    options.metadata.platform = cli.platform;
    options.metadata.calibrationVersion = cli.calibrationVersion;
    options.metadata.missionName = cli.missionName;
    options.metadata.scenario = cli.scenario;

    boomBirds::OldReplayConversionResult result;
    try {
        result = boomBirds::convertOldReplayFile(cli.input, options);
    } catch (const boomBirds::OldReplayConversionError& conversionError) {
        std::cerr << "legacy replay input error: " << conversionError.what() << "\n";
        return 3;
    } catch (const std::invalid_argument& optionError) {
        std::cerr << "bb_replay_convert: option error: " << optionError.what() << "\n";
        return 2;
    }

    try {
        boomBirds::writeReplayFile(cli.output, result.file);
    } catch (const boomBirds::ReplayFormatError& writeError) {
        std::cerr << "output error: " << writeError.what() << "\n";
        return 1;
    } catch (const std::exception& writeError) {
        std::cerr << "output error: " << writeError.what() << "\n";
        return 1;
    }

    if (!cli.report.empty()) {
        std::string writeError;
        if (!boomBirds::app::writeTextFile(cli.report, reportJson(cli, result.report), writeError)) {
            std::cerr << "report error: " << writeError << "\n";
            return 1;
        }
    }

    const boomBirds::OldReplayConversionReport& report = result.report;
    std::cout << "converted legacy replay: rows=" << report.rows
              << " telemetryEvents=" << report.telemetryEvents << " tmfEvents=" << report.tmfEvents
              << " droppedTruthFieldValues=" << report.droppedTruthFieldValues
              << " unknownFieldValues=" << report.unknownFieldValues
              << " ignoredImageArrays=" << report.ignoredImageArrays
              << " epochTransitions=" << report.epochTransitions << " firstEpoch=" << report.firstEpoch
              << " lastEpoch=" << report.lastEpoch << " output=" << cli.output << "\n";
    if (!report.droppedTruthFields.empty()) {
        std::cout << "droppedTruthFields=";
        for (std::size_t index = 0; index < report.droppedTruthFields.size(); ++index) {
            if (index != 0) {
                std::cout << ",";
            }
            std::cout << report.droppedTruthFields[index];
        }
        std::cout << " (dropped; truth never enters replay output)\n";
    }
    return 0;
}
