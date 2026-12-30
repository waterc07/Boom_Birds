#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "config/ProjectConfig.hpp"
#include "hal/common/linux/LinuxPlatform.hpp"
#include "hal/interface/IPlatform.hpp"
#include "hal/interface/PlatformFactory.hpp"
#include "hal/raspberry_pi/RaspberryPiPlatform.hpp"
#include "hal/rk3576/Rk3576Platform.hpp"

namespace boomBirds {
namespace {

bool anyNoteContains(const std::vector<std::string>& notes, std::string_view needle) {
    return std::any_of(notes.begin(), notes.end(), [needle](const std::string& note) {
        return note.find(needle) != std::string::npos;
    });
}

bool deviceTreeModelFileExists() {
    std::error_code error;
    const bool procModel = std::filesystem::exists("/proc/device-tree/model", error);
    error.clear();
    const bool sysModel = std::filesystem::exists("/sys/firmware/devicetree/base/model", error);
    return procModel || sysModel;
}

bool isRaspberryPi5Model(const std::string& model) {
    return model.find("Raspberry Pi 5") != std::string::npos || model.find("Compute Module 5") != std::string::npos;
}

}  // namespace

TEST(PlatformTest, PlatformInfoDefaultsAreUnavailable) {
    const PlatformInfo info{};
    EXPECT_EQ(info.compiledPlatform, config::Platform::LinuxX86_64);
    EXPECT_TRUE(info.name.empty());
    EXPECT_TRUE(info.detectedModel.empty());
    EXPECT_EQ(info.cameraBackend, "unavailable");
    EXPECT_EQ(info.inferenceBackend, "none");
    EXPECT_FALSE(info.cameraCapabilityAvailable);
    EXPECT_FALSE(info.inferenceCapabilityAvailable);
    EXPECT_FALSE(info.rknnSdkAvailable);
    EXPECT_FALSE(info.rgaAvailable);
    EXPECT_TRUE(info.notes.empty());
}

TEST(PlatformTest, FactorySelectsCompiledPlatform) {
    const auto platform = PlatformFactory::createPlatform();
    ASSERT_NE(platform, nullptr);
    const PlatformInfo info = platform->info();
    EXPECT_EQ(info.compiledPlatform, config::kPlatform);
    EXPECT_EQ(info.name, config::platformName());
    EXPECT_EQ(info.name, config::platformName(info.compiledPlatform));
    EXPECT_FALSE(info.cameraBackend.empty());
    EXPECT_FALSE(info.inferenceBackend.empty());
    EXPECT_FALSE(info.notes.empty());
}

TEST(PlatformTest, CurrentPlatformInfoMatchesFactory) {
    const auto platform = PlatformFactory::createPlatform();
    ASSERT_NE(platform, nullptr);
    const PlatformInfo viaFactory = platform->info();
    const PlatformInfo viaStatic = PlatformFactory::currentPlatformInfo();
    const PlatformInfo viaFree = currentPlatformInfo();
    EXPECT_EQ(viaStatic.compiledPlatform, viaFactory.compiledPlatform);
    EXPECT_EQ(viaStatic.name, viaFactory.name);
    EXPECT_EQ(viaStatic.detectedModel, viaFactory.detectedModel);
    EXPECT_EQ(viaStatic.cameraBackend, viaFactory.cameraBackend);
    EXPECT_EQ(viaStatic.inferenceBackend, viaFactory.inferenceBackend);
    EXPECT_EQ(viaStatic.cameraCapabilityAvailable, viaFactory.cameraCapabilityAvailable);
    EXPECT_EQ(viaStatic.inferenceCapabilityAvailable, viaFactory.inferenceCapabilityAvailable);
    EXPECT_EQ(viaStatic.rknnSdkAvailable, viaFactory.rknnSdkAvailable);
    EXPECT_EQ(viaStatic.rgaAvailable, viaFactory.rgaAvailable);
    EXPECT_EQ(viaFree.compiledPlatform, viaFactory.compiledPlatform);
    EXPECT_EQ(viaFree.name, viaFactory.name);
    EXPECT_EQ(viaFree.cameraBackend, viaFactory.cameraBackend);
    EXPECT_EQ(viaFree.inferenceBackend, viaFactory.inferenceBackend);
}

TEST(PlatformTest, LinuxX86BuildSelectsLinuxBackend) {
    if (config::kPlatform != config::Platform::LinuxX86_64) {
        GTEST_SKIP() << "This test describes the linux_x86_64 build; current BB_PLATFORM is "
                     << config::platformName();
    }
    const auto platform = PlatformFactory::createPlatform();
    ASSERT_NE(platform, nullptr);
    EXPECT_NE(dynamic_cast<LinuxPlatform*>(platform.get()), nullptr);
    const PlatformInfo info = platform->info();
    EXPECT_EQ(info.compiledPlatform, config::Platform::LinuxX86_64);
    EXPECT_EQ(info.name, "linux_x86_64");
    EXPECT_EQ(info.cameraBackend, "unavailable");
    EXPECT_EQ(info.inferenceBackend, "none");
    EXPECT_FALSE(info.cameraCapabilityAvailable);
    EXPECT_FALSE(info.inferenceCapabilityAvailable);
    EXPECT_FALSE(info.rknnSdkAvailable);
    EXPECT_FALSE(info.rgaAvailable);
    EXPECT_FALSE(info.notes.empty());
    EXPECT_TRUE(anyNoteContains(info.notes, "development/simulation"));
    if (!deviceTreeModelFileExists()) {
        EXPECT_TRUE(info.detectedModel.empty());
    }
    const Status status = platform->validateRuntime();
    EXPECT_TRUE(status.isOk()) << status.message();
}

TEST(PlatformTest, LinuxBackendValidatesOnlyForLinuxX86Build) {
    LinuxPlatform platform;
    const PlatformInfo info = platform.info();
    EXPECT_EQ(info.compiledPlatform, config::kPlatform);
    EXPECT_EQ(info.name, "linux_x86_64");
    EXPECT_EQ(info.cameraBackend, "unavailable");
    EXPECT_EQ(info.inferenceBackend, "none");
    EXPECT_FALSE(info.cameraCapabilityAvailable);
    EXPECT_FALSE(info.inferenceCapabilityAvailable);
    const Status status = platform.validateRuntime();
    if (config::kPlatform == config::Platform::LinuxX86_64) {
        EXPECT_TRUE(status.isOk()) << status.message();
    } else {
        EXPECT_FALSE(status.isOk());
        EXPECT_NE(status.message().find("linux_x86_64"), std::string::npos);
    }
}

TEST(PlatformTest, RaspberryPiBackendDoesNotClaimUnavailableHardware) {
    RaspberryPiPlatform platform;
    const PlatformInfo info = platform.info();
    EXPECT_EQ(info.compiledPlatform, config::kPlatform);
    EXPECT_EQ(info.name, "raspberry_pi5");
    EXPECT_EQ(info.inferenceBackend, "none");
    EXPECT_FALSE(info.inferenceCapabilityAvailable);
    EXPECT_FALSE(info.rknnSdkAvailable);
    EXPECT_FALSE(info.rgaAvailable);
    EXPECT_FALSE(info.notes.empty());
    if (!deviceTreeModelFileExists()) {
        EXPECT_TRUE(info.detectedModel.empty());
    }

    if (config::kPlatform == config::Platform::LinuxX86_64) {
        // x86 构建中直接构造 Pi 后端：不得启用 v4l2、不得声称相机/推理可用。
        EXPECT_EQ(info.cameraBackend, "unavailable");
        EXPECT_FALSE(info.cameraCapabilityAvailable);
        EXPECT_TRUE(anyNoteContains(info.notes, "compiled for"));
        EXPECT_TRUE(anyNoteContains(info.notes, "unavailable"));
        EXPECT_TRUE(anyNoteContains(info.notes, "No hardware capability is verified"));
        EXPECT_FALSE(anyNoteContains(info.notes, "V4L2 camera probe: found"));
        const Status status = platform.validateRuntime();
        EXPECT_FALSE(status.isOk());
        EXPECT_NE(status.message().find("raspberry_pi5"), std::string::npos);
        if (info.detectedModel.empty()) {
            EXPECT_TRUE(anyNoteContains(info.notes, "not a Raspberry Pi 5"));
            EXPECT_NE(status.message().find("not a Raspberry Pi 5"), std::string::npos);
        }
    } else {
        // 按 raspberry_pi5 编译时：仅 host 识别为 Raspberry Pi 5 才允许 validateRuntime 成功。
        const bool hostIsPi5 = isRaspberryPi5Model(info.detectedModel);
        EXPECT_EQ(platform.validateRuntime().isOk(), hostIsPi5);
        if (hostIsPi5) {
            EXPECT_EQ(info.cameraBackend, "v4l2");
        } else {
            EXPECT_EQ(info.cameraBackend, "unavailable");
            EXPECT_FALSE(info.cameraCapabilityAvailable);
        }
    }
}

TEST(PlatformTest, Rk3576BackendDoesNotClaimUnavailableHardware) {
    Rk3576Platform platform;
    const PlatformInfo info = platform.info();
    EXPECT_EQ(info.compiledPlatform, config::kPlatform);
    EXPECT_EQ(info.name, "rk3576");
    EXPECT_EQ(info.cameraBackend, "unavailable");
    EXPECT_EQ(info.inferenceBackend, "rknn_unavailable");
    EXPECT_FALSE(info.cameraCapabilityAvailable);
    EXPECT_FALSE(info.inferenceCapabilityAvailable);
    EXPECT_FALSE(info.notes.empty());
    if (!deviceTreeModelFileExists()) {
        EXPECT_TRUE(info.detectedModel.empty());
    }

    if (config::kPlatform == config::Platform::LinuxX86_64) {
        // x86 构建中直接构造 RK 后端：RKNN/RGA/相机均不得声称可用。
        EXPECT_FALSE(info.rknnSdkAvailable);
        EXPECT_FALSE(info.rgaAvailable);
        EXPECT_TRUE(anyNoteContains(info.notes, "compiled for"));
        EXPECT_TRUE(anyNoteContains(info.notes, "unavailable"));
        const Status status = platform.validateRuntime();
        EXPECT_FALSE(status.isOk());
        EXPECT_NE(status.message().find("rk3576"), std::string::npos);
        if (info.detectedModel.empty()) {
            EXPECT_TRUE(anyNoteContains(info.notes, "not an RK3576"));
            EXPECT_TRUE(anyNoteContains(info.notes, "RKNN"));
            EXPECT_TRUE(anyNoteContains(info.notes, "RGA"));
            EXPECT_NE(status.message().find("not an RK3576"), std::string::npos);
        }
    } else {
        // 按 rk3576 编译时：能力字段不得伪造推理可用；platform 身份由 device-tree 决定。
        EXPECT_FALSE(info.inferenceCapabilityAvailable);
        const Status status = platform.validateRuntime();
        if (!status.isOk()) {
            EXPECT_FALSE(status.message().empty());
        }
    }
}

}  // namespace boomBirds
