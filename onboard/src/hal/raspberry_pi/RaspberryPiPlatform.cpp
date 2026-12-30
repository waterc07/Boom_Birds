#include "hal/raspberry_pi/RaspberryPiPlatform.hpp"

#include <array>
#include <cctype>
#include <cstddef>
#include <fstream>
#include <glob.h>
#include <iterator>
#include <string>
#include <string_view>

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

bool containsIgnoreCase(std::string_view text, std::string_view needle) {
    if (needle.empty()) {
        return true;
    }
    if (needle.size() > text.size()) {
        return false;
    }
    const auto lower = [](char ch) { return static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); };
    for (std::size_t offset = 0; offset + needle.size() <= text.size(); ++offset) {
        bool matches = true;
        for (std::size_t index = 0; index < needle.size(); ++index) {
            if (lower(text[offset + index]) != lower(needle[index])) {
                matches = false;
                break;
            }
        }
        if (matches) {
            return true;
        }
    }
    return false;
}

/// 只做 /dev/video* glob，不 open 任何节点；返回匹配数量。
std::size_t countVideoDeviceNodes() {
    glob_t matches{};
    const int result = ::glob("/dev/video*", 0, nullptr, &matches);
    std::size_t count = 0;
    if (result == 0) {
        for (std::size_t index = 0; index < matches.gl_pathc; ++index) {
            if (matches.gl_pathv[index] != nullptr && matches.gl_pathv[index][0] != '\0') {
                ++count;
            }
        }
    }
    ::globfree(&matches);
    return count;
}

}  // namespace

RaspberryPiPlatform::RaspberryPiPlatform() {
    info_.compiledPlatform = config::kPlatform;
    info_.name = config::platformName(config::Platform::RaspberryPi5);
    info_.detectedModel = readDeviceTreeModel();
    info_.cameraBackend = "unavailable";
    info_.inferenceBackend = "none";
    info_.cameraCapabilityAvailable = false;
    info_.inferenceCapabilityAvailable = false;
    info_.rknnSdkAvailable = false;
    info_.rgaAvailable = false;

    const bool hostIsRaspberryPi = containsIgnoreCase(info_.detectedModel, "raspberry pi");
    hostIsRaspberryPi5_ = containsIgnoreCase(info_.detectedModel, "raspberry pi 5") ||
                          containsIgnoreCase(info_.detectedModel, "compute module 5");
    const bool compiledForRaspberryPi5 = config::kPlatform == config::Platform::RaspberryPi5;
    const bool backendEnabled = hostIsRaspberryPi5_ && compiledForRaspberryPi5;

    if (backendEnabled) {
        const std::size_t videoNodeCount = countVideoDeviceNodes();
        info_.cameraBackend = "v4l2";
        info_.cameraCapabilityAvailable = videoNodeCount > 0;
        info_.notes.emplace_back("Raspberry Pi 5 host detected via read-only device-tree model: '" +
                                 info_.detectedModel + "'.");
        if (videoNodeCount > 0) {
            info_.notes.emplace_back("V4L2 camera probe: found " + std::to_string(videoNodeCount) +
                                     " /dev/video* node(s) via glob; nodes were not opened and capture is not verified.");
        } else {
            info_.notes.emplace_back("V4L2 camera probe: no /dev/video* node found; camera capability is unavailable. "
                                     "Nodes were not opened.");
        }
        info_.notes.emplace_back("Inference backend is 'none' on raspberry_pi5: no inference engine is integrated or "
                                 "verified; inferenceCapabilityAvailable=false, rknnSdkAvailable=false, "
                                 "rgaAvailable=false.");
        info_.notes.emplace_back("Device-tree identity and V4L2 node presence are environment probes only; camera "
                                 "capture and inference still require hardware verification.");
    } else {
        if (hostIsRaspberryPi5_ && !compiledForRaspberryPi5) {
            info_.notes.emplace_back("Raspberry Pi 5 host detected via read-only device-tree model: '" +
                                     info_.detectedModel + "', but this binary was compiled for '" +
                                     config::platformName() + "', not raspberry_pi5; the Pi camera backend is not "
                                     "enabled.");
        } else if (hostIsRaspberryPi && !hostIsRaspberryPi5_) {
            info_.notes.emplace_back("Compiled backend targets raspberry_pi5, but detected device-tree model '" +
                                     info_.detectedModel + "' is not a Raspberry Pi 5.");
        } else if (!info_.detectedModel.empty()) {
            info_.notes.emplace_back("Compiled backend targets raspberry_pi5, but detected device-tree model '" +
                                     info_.detectedModel + "' is not a Raspberry Pi. This host is not a Raspberry Pi 5.");
        } else {
            info_.notes.emplace_back("Compiled backend targets raspberry_pi5, but no device-tree model was found "
                                     "(/proc/device-tree/model or /sys/firmware/devicetree/base/model); this host is "
                                     "not a Raspberry Pi 5.");
        }
        info_.notes.emplace_back("Camera and inference capabilities are reported unavailable; /dev/video* was not used "
                                 "and no device was opened. No hardware capability is verified.");
    }
    if (!compiledForRaspberryPi5) {
        info_.notes.emplace_back(std::string("This binary was compiled for '") + config::platformName() +
                                 "' (compiledPlatform), not raspberry_pi5; runtime validation will fail.");
    }
}

PlatformInfo RaspberryPiPlatform::info() const { return info_; }

Status RaspberryPiPlatform::validateRuntime() const {
    std::string reasons;
    const auto appendReason = [&reasons](const std::string& reason) {
        if (!reasons.empty()) {
            reasons += "; ";
        }
        reasons += reason;
    };
    if (config::kPlatform != config::Platform::RaspberryPi5) {
        appendReason(std::string("compiled platform is '") + config::platformName() + "', expected 'raspberry_pi5'");
    }
    if (!hostIsRaspberryPi5_) {
        if (info_.detectedModel.empty()) {
            appendReason("no Raspberry Pi 5 device-tree model found (host is not a Raspberry Pi 5)");
        } else {
            appendReason("detected device-tree model '" + info_.detectedModel + "' is not a Raspberry Pi 5");
        }
    }
    if (!reasons.empty()) {
        return Status::error("RaspberryPiPlatform runtime validation failed: " + reasons);
    }
    return Status::ok();
}

}  // namespace boomBirds
