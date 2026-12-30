#include "hal/rk3576/Rk3576Platform.hpp"

#include <array>
#include <cctype>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <system_error>

namespace boomBirds {
namespace {

constexpr std::array<const char*, 2> kModelPaths{
    "/proc/device-tree/model",
    "/sys/firmware/devicetree/base/model",
};
constexpr std::array<const char*, 2> kCompatiblePaths{
    "/proc/device-tree/compatible",
    "/sys/firmware/devicetree/base/compatible",
};
/// 仅检查以下已知安装路径的存在性；不调用 dlopen、不读取 ELF、不运行 ldconfig。
constexpr std::array<const char*, 6> kRknnLibraryPaths{
    "/usr/lib/librknnrt.so",
    "/usr/lib/aarch64-linux-gnu/librknnrt.so",
    "/usr/local/lib/librknnrt.so",
    "/usr/lib/librknn_api.so",
    "/usr/lib/aarch64-linux-gnu/librknn_api.so",
    "/usr/local/lib/librknn_api.so",
};
constexpr std::array<const char*, 3> kRgaLibraryPaths{
    "/usr/lib/librga.so",
    "/usr/lib/aarch64-linux-gnu/librga.so",
    "/usr/local/lib/librga.so",
};
constexpr std::array<const char*, 2> kRknnDevicePaths{"/dev/rknpu", "/dev/rknpu0"};
constexpr const char* kRgaDevicePath = "/dev/rga";

/// 只读读取 device-tree 文本：优先 /proc，其次 /sys；可选把 NUL 分隔符替换为空格；去掉尾部空白；不可用时返回空串。
std::string readDeviceTreeText(const std::array<const char*, 2>& paths, bool replaceNulWithSpace) {
    for (const char* path : paths) {
        std::ifstream stream(path, std::ios::binary);
        if (!stream) {
            continue;
        }
        const std::string raw((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
        std::string cleaned;
        cleaned.reserve(raw.size());
        for (const char ch : raw) {
            if (ch == '\0') {
                if (replaceNulWithSpace) {
                    cleaned.push_back(' ');
                }
            } else {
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

bool pathExists(const char* path) {
    std::error_code error;
    return std::filesystem::exists(path, error);
}

template <std::size_t N>
bool anyPathExists(const std::array<const char*, N>& paths) {
    for (const char* path : paths) {
        if (pathExists(path)) {
            return true;
        }
    }
    return false;
}

}  // namespace

Rk3576Platform::Rk3576Platform() {
    info_.compiledPlatform = config::kPlatform;
    info_.name = config::platformName(config::Platform::Rk3576);
    info_.detectedModel = readDeviceTreeText(kModelPaths, false);
    const std::string compatible = readDeviceTreeText(kCompatiblePaths, true);
    info_.cameraBackend = "unavailable";
    info_.inferenceBackend = "rknn_unavailable";
    info_.cameraCapabilityAvailable = false;
    info_.inferenceCapabilityAvailable = false;
    info_.rknnSdkAvailable = false;
    info_.rgaAvailable = false;

    const bool modelIdentifiesRk3576 = containsIgnoreCase(info_.detectedModel, "rk3576");
    const bool compatibleIdentifiesRk3576 = containsIgnoreCase(compatible, "rk3576");
    hostIsRk3576_ = modelIdentifiesRk3576 || compatibleIdentifiesRk3576;
    const bool compiledForRk3576 = config::kPlatform == config::Platform::Rk3576;
    const bool backendEnabled = hostIsRk3576_ && compiledForRk3576;

    if (backendEnabled) {
        if (modelIdentifiesRk3576) {
            info_.notes.emplace_back("RK3576 host detected via read-only device-tree model: '" + info_.detectedModel +
                                     "'" + (compatibleIdentifiesRk3576 ? " (compatible also matches rk3576)." : "."));
        } else {
            info_.notes.emplace_back("RK3576 host detected via read-only device-tree compatible matching 'rk3576'.");
        }
        const bool rknnLibraryPresent = anyPathExists(kRknnLibraryPaths);
        const bool rknnDevicePresent = anyPathExists(kRknnDevicePaths);
        const bool rgaLibraryPresent = anyPathExists(kRgaLibraryPaths);
        const bool rgaDevicePresent = pathExists(kRgaDevicePath);

        info_.rknnSdkAvailable = rknnLibraryPresent;
        info_.rgaAvailable = rgaDevicePresent && rgaLibraryPresent;

        info_.notes.emplace_back("Read-only probe only: /dev/rknpu*, /dev/rga and library paths were stat-checked; no "
                                 "device node was opened and no library was loaded.");
        if (rknnLibraryPresent || rknnDevicePresent) {
            info_.notes.emplace_back("RKNN probe: librknnrt/librknn_api " +
                                     std::string(rknnLibraryPresent ? "found" : "not found") + ", /dev/rknpu* " +
                                     std::string(rknnDevicePresent ? "found" : "not found") +
                                     "; rknnSdkAvailable=" + (rknnLibraryPresent ? "true" : "false") +
                                     ". No RKNN inference engine is integrated or verified in this build, so "
                                     "inferenceCapabilityAvailable=false and inferenceBackend='rknn_unavailable'.");
        } else {
            info_.notes.emplace_back("RKNN SDK (librknnrt.so/librknn_api.so) not found and /dev/rknpu* not present; "
                                     "RKNN inference is not installed or available, and is unverified in this build. "
                                     "inferenceBackend='rknn_unavailable', inferenceCapabilityAvailable=false.");
        }
        if (info_.rgaAvailable) {
            info_.notes.emplace_back("RGA probe: /dev/rga found and librga.so found; rgaAvailable=true. No "
                                     "RGA-accelerated backend is integrated or verified in this build.");
        } else {
            info_.notes.emplace_back("RGA probe: /dev/rga " + std::string(rgaDevicePresent ? "found" : "not found") +
                                     ", librga.so " + std::string(rgaLibraryPresent ? "found" : "not found") +
                                     "; rgaAvailable=false. RGA is not available or verified for this build.");
        }
        info_.notes.emplace_back("No camera backend is provided for rk3576 in this version; "
                                 "cameraBackend='unavailable', cameraCapabilityAvailable=false.");
    } else {
        if (hostIsRk3576_ && !compiledForRk3576) {
            info_.notes.emplace_back("RK3576 host detected via read-only device-tree probe, but this binary was "
                                     "compiled for '" + std::string(config::platformName()) +
                                     "', not rk3576; the RKNN/RGA probe is not applied and the RK3576 backend is not "
                                     "enabled.");
        } else if (info_.detectedModel.empty()) {
            info_.notes.emplace_back("Compiled backend targets rk3576, but no device-tree model was found "
                                     "(/proc/device-tree/model or /sys/firmware/devicetree/base/model); this host is "
                                     "not an RK3576.");
        } else {
            info_.notes.emplace_back("Compiled backend targets rk3576, but detected device-tree model '" +
                                     info_.detectedModel + "' is not an RK3576.");
        }
        info_.notes.emplace_back("Camera, inference, RKNN and RGA capabilities are reported unavailable. RKNN/RGA "
                                 "artifacts were not detected or verified on this host; no device was opened and no "
                                 "library was loaded.");
    }
    if (!compiledForRk3576) {
        info_.notes.emplace_back(std::string("This binary was compiled for '") + config::platformName() +
                                 "' (compiledPlatform), not rk3576; runtime validation will fail.");
    }
}

PlatformInfo Rk3576Platform::info() const { return info_; }

Status Rk3576Platform::validateRuntime() const {
    std::string reasons;
    const auto appendReason = [&reasons](const std::string& reason) {
        if (!reasons.empty()) {
            reasons += "; ";
        }
        reasons += reason;
    };
    if (config::kPlatform != config::Platform::Rk3576) {
        appendReason(std::string("compiled platform is '") + config::platformName() + "', expected 'rk3576'");
    }
    if (!hostIsRk3576_) {
        if (info_.detectedModel.empty()) {
            appendReason("no RK3576 device-tree model or compatible string found (host is not an RK3576)");
        } else {
            appendReason("detected device-tree model '" + info_.detectedModel + "' is not an RK3576");
        }
    }
    if (!reasons.empty()) {
        return Status::error("Rk3576Platform runtime validation failed: " + reasons);
    }
    return Status::ok();
}

}  // namespace boomBirds
