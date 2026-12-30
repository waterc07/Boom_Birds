#include "hal/common/linux/LinuxPlatform.hpp"

#include <array>
#include <fstream>
#include <iterator>
#include <string>

namespace boomBirds {
namespace {

/// 只读读取 device-tree model：优先 /proc，其次 /sys；去掉 NUL 与尾部空白；不可用时返回空串。
std::string readDeviceTreeModel() {
    constexpr std::array<const char*, 2> kModelPaths{
        "/proc/device-tree/model",
        "/sys/firmware/devicetree/base/model",
    };
    for (const char* path : kModelPaths) {
        std::ifstream stream(path, std::ios::binary);
        if (!stream) {
            continue;
        }
        const std::string raw((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
        std::string cleaned;
        cleaned.reserve(raw.size());
        for (const char ch : raw) {
            if (ch != '\0') {
                cleaned.push_back(ch);
            }
        }
        while (!cleaned.empty() && (cleaned.back() == '\n' || cleaned.back() == '\r' || cleaned.back() == ' ' ||
                                   cleaned.back() == '\t')) {
            cleaned.pop_back();
        }
        if (!cleaned.empty()) {
            return cleaned;
        }
    }
    return {};
}

}  // namespace

LinuxPlatform::LinuxPlatform() {
    info_.compiledPlatform = config::kPlatform;
    info_.name = config::platformName(config::Platform::LinuxX86_64);
    info_.detectedModel = readDeviceTreeModel();
    info_.cameraBackend = "unavailable";
    info_.inferenceBackend = "none";
    info_.cameraCapabilityAvailable = false;
    info_.inferenceCapabilityAvailable = false;
    info_.rknnSdkAvailable = false;
    info_.rgaAvailable = false;
    info_.notes.emplace_back(
        "Linux x86_64 development/simulation platform: cameraBackend='unavailable', inferenceBackend='none'.");
    info_.notes.emplace_back(
        "Camera and inference capabilities are reported unavailable by design; no device was opened and no library "
        "was loaded.");
    if (config::kPlatform != config::Platform::LinuxX86_64) {
        info_.notes.emplace_back(std::string("This binary was compiled for '") + config::platformName() +
                                 "', not linux_x86_64; runtime validation will fail.");
    }
    if (!info_.detectedModel.empty()) {
        info_.notes.emplace_back("Read-only device-tree model: '" + info_.detectedModel +
                                 "' (informational only; this backend does not use it).");
    }
}

PlatformInfo LinuxPlatform::info() const { return info_; }

Status LinuxPlatform::validateRuntime() const {
    if (config::kPlatform != config::Platform::LinuxX86_64) {
        return Status::error(std::string("LinuxPlatform is the linux_x86_64 development/simulation backend, but "
                                         "this binary was compiled for '") +
                             config::platformName() + "'");
    }
    return Status::ok();
}

}  // namespace boomBirds
