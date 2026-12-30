#include "hal/sitl/SihParams.hpp"

#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>

namespace boomBirds::sitl {
namespace {

constexpr std::int64_t kLocalBasePort = 14540;
constexpr std::int64_t kRemoteBasePort = 14580;

struct ParsedEndpoint {
    std::string host;
    int port{0};
};

bool loopbackHost(const std::string& host) {
    return host == "127.0.0.1" || host == "localhost" || host == "::1" || host == "[::1]";
}

bool parsePort(const std::string& text, int& port) {
    if (text.empty() || text.size() > 5U) {
        return false;
    }
    int value = 0;
    for (const char character : text) {
        if (!std::isdigit(static_cast<unsigned char>(character))) {
            return false;
        }
        value = value * 10 + (character - '0');
    }
    if (value <= 0 || value > 65535) {
        return false;
    }
    port = value;
    return true;
}

bool parseEndpoint(const std::string& text, ParsedEndpoint& endpoint) {
    const std::size_t colon = text.rfind(':');
    if (colon == std::string::npos || colon == 0U) {
        return false;
    }
    endpoint.host = text.substr(0, colon);
    return parsePort(text.substr(colon + 1), endpoint.port);
}

struct ParsedFcuUrl {
    ParsedEndpoint local;
    ParsedEndpoint remote;
};

/// 解析 `udp://host:port@host:port`；拒绝其它 scheme、额外 @/空白/非回环主机。
bool parseFcuUrl(std::string_view raw, ParsedFcuUrl& parsed) {
    std::string text(raw);
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front()))) {
        text.erase(text.begin());
    }
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) {
        text.pop_back();
    }
    constexpr std::string_view kPrefix = "udp://";
    if (text.size() <= kPrefix.size() || text.compare(0U, kPrefix.size(), kPrefix) != 0) {
        return false;
    }
    const std::string body = text.substr(kPrefix.size());
    const std::size_t at = body.find('@');
    if (at == std::string::npos || body.find('@', at + 1U) != std::string::npos) {
        return false;
    }
    const std::string localText = body.substr(0U, at);
    const std::string remoteText = body.substr(at + 1U);
    if (!parseEndpoint(localText, parsed.local) || !parseEndpoint(remoteText, parsed.remote)) {
        return false;
    }
    return loopbackHost(parsed.local.host) && loopbackHost(parsed.remote.host);
}

}  // namespace

const char* toString(OffboardLossAction action) {
    switch (action) {
        case OffboardLossAction::Land: return "land";
        case OffboardLossAction::Rtl: return "rtl";
    }
    return "unknown";
}

std::string formatSihValue(double value) {
    std::ostringstream out;
    out << std::setprecision(9) << value;
    std::string text = out.str();
    if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
        text.find('E') == std::string::npos) {
        text += ".0";
    }
    return text;
}

Status validateSihParamConfig(const SihParamConfig& config) {
    if (config.takeoffParamName.empty()) {
        return Status::error("sih_params.takeoff_param_name must not be empty");
    }
    for (std::size_t index = 0; index < config.takeoffParamName.size(); ++index) {
        const char character = config.takeoffParamName[index];
        const bool valid = index == 0U ? (character >= 'A' && character <= 'Z')
                                       : ((character >= 'A' && character <= 'Z') ||
                                          (character >= '0' && character <= '9') || character == '_');
        if (!valid) {
            return Status::error("sih_params.takeoff_param_name must match PX4 [A-Z][A-Z0-9_]*");
        }
    }
    if (!std::isfinite(config.takeoffAltitudeAglM) || config.takeoffAltitudeAglM <= 0.0) {
        return Status::error("sih_params.takeoff_altitude_agl_m must be finite and > 0");
    }
    if (config.offboardLossAction != OffboardLossAction::Land &&
        config.offboardLossAction != OffboardLossAction::Rtl) {
        return Status::error("sih_params.offboard_loss_action invalid");
    }
    return Status::ok();
}

Status buildSihParamAssignments(const SihParamConfig& config,
                                std::vector<SihParamAssignment>& assignments) {
    const Status status = validateSihParamConfig(config);
    if (!status.isOk()) {
        return status;
    }
    assignments.clear();
    assignments.push_back(SihParamAssignment{config.takeoffParamName,
                                             formatSihValue(config.takeoffAltitudeAglM)});
    assignments.push_back(SihParamAssignment{
        kSihOffboardLossActionParam,
        config.offboardLossAction == OffboardLossAction::Land ? "4" : "3"});
    // 固定等于 PX4 本地版本缺省，不允许调用方放大。
    assignments.push_back(
        SihParamAssignment{kSihOffboardLossTimeoutParam, formatSihValue(kSihOffboardLossTimeoutS)});
    return Status::ok();
}

Status validateSihInstance(int px4Instance) {
    if (px4Instance == 0) {
        return Status::ok();
    }
    if (px4Instance >= 3 && px4Instance <= 8) {
        return Status::ok();
    }
    return Status::error("sih_instance_out_of_range:allowed=0,3..8");
}

Status validateSitlInstance(int px4Instance) {
    if (px4Instance == 0) {
        return Status::ok();
    }
    return Status::error("sitl_instance_out_of_range:only_instance=0_supported");
}

Status validateSimSpeedFactor(double speedFactor) {
    if (!std::isfinite(speedFactor) || speedFactor < kMinSimSpeedFactor ||
        speedFactor > kMaxSimSpeedFactor) {
        return Status::error("sim_speed_factor_out_of_range:allowed=[0.2,4.0]");
    }
    return Status::ok();
}

SihRuntimeEndpoint mavlinkEndpointForInstance(int px4Instance) {
    return SihRuntimeEndpoint{static_cast<int>(kLocalBasePort + px4Instance),
                              static_cast<int>(kRemoteBasePort + px4Instance)};
}

std::string defaultFcuUrlForInstance(int px4Instance) {
    const SihRuntimeEndpoint endpoint = mavlinkEndpointForInstance(px4Instance);
    return "udp://127.0.0.1:" + std::to_string(endpoint.localPort) + "@127.0.0.1:" +
           std::to_string(endpoint.remotePort);
}

Status validateLoopbackFcuUrl(std::string_view fcuUrl) {
    ParsedFcuUrl parsed;
    if (!parseFcuUrl(fcuUrl, parsed)) {
        return Status::error("fcu_url_must_be_loopback_udp:expected=udp://<loopback>:port@<loopback>:port");
    }
    return Status::ok();
}

Status validateSitlLaunchConstraints(const SitlLaunchConstraints& constraints) {
    if (constraints.environment != Environment::Sitl && constraints.environment != Environment::Sih) {
        return Status::error("sitl_launch_environment_must_be_sitl_or_sih");
    }
    if (constraints.environment == Environment::Sih) {
        const Status instanceStatus = validateSihInstance(constraints.px4Instance);
        if (!instanceStatus.isOk()) {
            return instanceStatus;
        }
    } else {
        const Status instanceStatus = validateSitlInstance(constraints.px4Instance);
        if (!instanceStatus.isOk()) {
            return instanceStatus;
        }
    }
    const Status speedStatus = validateSimSpeedFactor(constraints.speedFactor);
    if (!speedStatus.isOk()) {
        return speedStatus;
    }
    if (constraints.rosDomainId < kMinRosDomainId || constraints.rosDomainId > kMaxRosDomainId) {
        return Status::error("ros_domain_id_out_of_range:allowed=[0,232]");
    }
    const std::string url = constraints.fcuUrl.empty()
                                ? defaultFcuUrlForInstance(constraints.px4Instance)
                                : constraints.fcuUrl;
    ParsedFcuUrl parsed;
    if (!parseFcuUrl(url, parsed)) {
        return Status::error("fcu_url_must_be_loopback_udp:expected=udp://<loopback>:port@<loopback>:port");
    }
    const SihRuntimeEndpoint expected = mavlinkEndpointForInstance(constraints.px4Instance);
    if (parsed.local.port != expected.localPort || parsed.remote.port != expected.remotePort) {
        return Status::error("fcu_url_port_mismatch:expected_local=" +
                             std::to_string(expected.localPort) +
                             ":expected_remote=" + std::to_string(expected.remotePort));
    }
    // truthSourceRequested 的环境/角色合法性由 evaluateEnvironmentPolicy 统一强制。
    return Status::ok();
}

}  // namespace boomBirds::sitl
