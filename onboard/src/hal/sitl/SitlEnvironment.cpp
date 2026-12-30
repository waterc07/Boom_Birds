#include "hal/sitl/SitlEnvironment.hpp"

#include <algorithm>
#include <cctype>
#include <string>
#include <utility>

#include "hal/sitl/SihGuard.hpp"

namespace boomBirds::sitl {
namespace {

std::string normalizeArgumentName(std::string_view raw) {
    std::size_t begin = 0;
    while (begin < raw.size() && raw[begin] == '-') {
        ++begin;
    }
    std::size_t end = raw.size();
    for (std::size_t index = begin; index < raw.size(); ++index) {
        if (raw[index] == '=' || (raw[index] == ':' && index + 1 < raw.size() && raw[index + 1] == '=')) {
            end = index;
            break;
        }
    }
    return std::string{raw.substr(begin, end - begin)};
}

EnvironmentPolicyResult failure(EnvironmentPolicyResult result, std::string reason) {
    result.ok = false;
    result.reason = std::move(reason);
    result.truthSourceAllowed = false;
    result.realOutputAllowed = false;
    return result;
}

const std::vector<std::string> kRealHardwareArguments{"config", "output_dir"};
const std::vector<std::string> kReplayArguments{"config", "output_dir", "replay_file"};
const std::vector<std::string> kSimulationArguments{"config", "output_dir", "scenario", "duration_s"};
const std::vector<std::string> kPx4CommonArguments{
    "px4_source", "px4_build", "px4_instance", "px4_speed_factor", "start_px4", "start_mavros",
    "start_onboard", "fcu_url", "ros_domain_id", "config", "output_dir", "bb_onboard_bin"};
const std::vector<std::string> kPx4SitlArguments = []() {
    std::vector<std::string> arguments = kPx4CommonArguments;
    arguments.emplace_back("gazebo_world");
    arguments.emplace_back("headless");
    arguments.emplace_back("start_gazebo");
    return arguments;
}();
const std::vector<std::string> kPx4SihArguments = []() {
    std::vector<std::string> arguments = kPx4CommonArguments;
    arguments.emplace_back("sih_pid");
    arguments.emplace_back("sih_pid_file");
    return arguments;
}();

}  // namespace

const char* toString(Environment environment) {
    switch (environment) {
        case Environment::RealHardware: return "real_hardware";
        case Environment::Replay: return "replay";
        case Environment::Simulation: return "simulation";
        case Environment::Sitl: return "sitl";
        case Environment::Sih: return "sih";
    }
    return "unknown";
}

std::optional<Environment> parseEnvironment(std::string_view text) {
    if (text == "real_hardware") return Environment::RealHardware;
    if (text == "replay") return Environment::Replay;
    if (text == "simulation") return Environment::Simulation;
    if (text == "sitl") return Environment::Sitl;
    if (text == "sih") return Environment::Sih;
    return std::nullopt;
}

const char* toString(LaunchProfile profile) {
    switch (profile) {
        case LaunchProfile::RealHardware: return "real_hardware";
        case LaunchProfile::Replay: return "replay";
        case LaunchProfile::Simulation: return "simulation";
        case LaunchProfile::Px4Sitl: return "px4_sitl";
        case LaunchProfile::Px4Sih: return "px4_sih";
    }
    return "unknown";
}

std::optional<LaunchProfile> parseLaunchProfile(std::string_view text) {
    if (text == "real_hardware") return LaunchProfile::RealHardware;
    if (text == "replay") return LaunchProfile::Replay;
    if (text == "simulation") return LaunchProfile::Simulation;
    if (text == "px4_sitl") return LaunchProfile::Px4Sitl;
    if (text == "px4_sih") return LaunchProfile::Px4Sih;
    return std::nullopt;
}

LaunchProfile defaultProfile(Environment environment) {
    switch (environment) {
        case Environment::RealHardware: return LaunchProfile::RealHardware;
        case Environment::Replay: return LaunchProfile::Replay;
        case Environment::Simulation: return LaunchProfile::Simulation;
        case Environment::Sitl: return LaunchProfile::Px4Sitl;
        case Environment::Sih: return LaunchProfile::Px4Sih;
    }
    return LaunchProfile::RealHardware;
}

bool profileAllowedForEnvironment(Environment environment, LaunchProfile profile) {
    return defaultProfile(environment) == profile;
}

const char* toString(TruthSourceRole role) {
    switch (role) {
        case TruthSourceRole::None: return "none";
        case TruthSourceRole::TestOnly: return "test_only";
    }
    return "unknown";
}

const std::vector<std::string>& allowedLaunchArgumentNames(LaunchProfile profile) {
    switch (profile) {
        case LaunchProfile::RealHardware: return kRealHardwareArguments;
        case LaunchProfile::Replay: return kReplayArguments;
        case LaunchProfile::Simulation: return kSimulationArguments;
        case LaunchProfile::Px4Sitl: return kPx4SitlArguments;
        case LaunchProfile::Px4Sih: return kPx4SihArguments;
    }
    return kRealHardwareArguments;
}

Status validateLaunchArguments(LaunchProfile profile, const std::vector<std::string>& arguments) {
    const std::vector<std::string>& allowed = allowedLaunchArgumentNames(profile);
    for (const std::string& raw : arguments) {
        const std::string name = normalizeArgumentName(raw);
        if (name.empty()) {
            return Status::error(std::string("launch_argument_name_empty:profile=") + toString(profile));
        }
        if (std::find(allowed.begin(), allowed.end(), name) == allowed.end()) {
            return Status::error(std::string("launch_argument_not_allowed:profile=") + toString(profile) +
                                 ":argument=" + name);
        }
    }
    return Status::ok();
}

EnvironmentPolicyResult evaluateEnvironmentPolicy(const EnvironmentSelection& selection) {
    EnvironmentPolicyResult result;
    if (!selection.environment.has_value()) {
        result.profile = selection.profile.value_or(LaunchProfile::RealHardware);
        return failure(std::move(result), "environment_missing");
    }
    const Environment environment = *selection.environment;
    result.profile = selection.profile.value_or(defaultProfile(environment));
    if (!selection.explicitlySelected) {
        return failure(std::move(result), environment == Environment::Simulation
                       ? "simulation_requires_explicit_environment" : "environment_not_explicitly_selected");
    }
    if (!profileAllowedForEnvironment(environment, result.profile)) {
        return failure(std::move(result), std::string("profile_environment_mismatch:environment=") +
                                                toString(environment) +
                                                ":profile=" + toString(result.profile));
    }

    // 真值源只在 SITL/SIH 中允许，且必须是显式 test-only；不得把真值源的启用角色与请求分离。
    if (selection.truthSourceRole == TruthSourceRole::TestOnly && !selection.truthSourceRequested) {
        return failure(std::move(result), "truth_source_role_without_request");
    }
    if (selection.truthSourceRequested) {
        if (environment != Environment::Sitl && environment != Environment::Sih) {
            return failure(std::move(result),
                           std::string("truth_source_forbidden_in_") + toString(environment));
        }
        if (selection.truthSourceRole != TruthSourceRole::TestOnly) {
            return failure(std::move(result), "truth_source_must_be_test_only");
        }
    }

    if (environment == Environment::RealHardware) {
        // 真实硬件下发现 SITL/SIH 进程、请求真值源或使用 SITL/SIH profile 均拒绝（上面的 profile 已先拒绝）。
        if (selection.sitlOrSihProcessDetected) {
            return failure(std::move(result), "sih_or_sitl_process_detected_in_real_hardware");
        }
        if (selection.allowRealOutput && !selection.hardwareVerified) {
            return failure(std::move(result), "real_output_requires_hardware_verified");
        }
    } else {
        // 非真实硬件环境不得携带真实硬件授权/核实标志，避免 dry-run 配置被误升级为真实输出。
        if (selection.hardwareVerified) {
            return failure(std::move(result),
                           std::string("hardware_verified_forbidden_in_") + toString(environment));
        }
        if (selection.allowRealOutput) {
            return failure(std::move(result),
                           std::string("real_output_authorization_forbidden_in_") + toString(environment));
        }
    }

    result.ok = true;
    result.profile = selection.profile.value_or(defaultProfile(environment));
    result.truthSourceAllowed = selection.truthSourceRequested;
    result.realOutputAllowed =
        environment == Environment::RealHardware && selection.hardwareVerified && selection.allowRealOutput;
    result.testOnly = environment == Environment::Sitl || environment == Environment::Sih ||
                      selection.truthSourceRequested;
    return result;
}

Status validateEnvironmentPolicy(const EnvironmentSelection& selection) {
    const EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
    if (!result.ok) {
        return Status::error(result.reason);
    }
    return Status::ok();
}

EnvironmentPolicyResult evaluateLaunchSelection(const EnvironmentSelection& selection,
                                                const std::vector<std::string>& arguments) {
    EnvironmentPolicyResult result = evaluateEnvironmentPolicy(selection);
    if (!result.ok) {
        return result;
    }
    const Status argumentStatus = validateLaunchArguments(result.profile, arguments);
    if (!argumentStatus.isOk()) {
        return failure(std::move(result), argumentStatus.message());
    }
    return result;
}

EnvironmentPolicyResult evaluateStartupEnvironment(const StartupEnvironmentRequest& request) {
    EnvironmentPolicyResult result = evaluateEnvironmentPolicy(request.selection);
    if (!result.ok) {
        return result;
    }
    if (*request.selection.environment == Environment::Sih) {
        if (!request.sihPid.has_value()) {
            return failure(std::move(result), "sih_pid_required");
        }
        const ProcessCheckResult check = checkSihProcess(*request.sihPid, request.procRoot);
        if (!check.ok) {
            return failure(std::move(result), "sih_process_not_verified:" + check.reason);
        }
    }
    return result;
}

}  // namespace boomBirds::sitl
