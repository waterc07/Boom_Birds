#include <chrono>
#include <csignal>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include <signal.h>

#include "application/VisionApplication.hpp"
#include "config/ConfigLoader.hpp"

namespace {

volatile std::sig_atomic_t gStopRequested = 0;

void handleStopSignal(int) { gStopRequested = 1; }

void installSignalHandlers() {
    struct sigaction action {};
    action.sa_handler = handleStopSignal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
}

void printUsage(std::ostream& output) {
    output << "Usage: bb_vision [OPTIONS]\n"
              "  --help                 Show this help and exit 0\n"
              "  --config <yaml>        Onboard application YAML (required in normal mode)\n"
              "  --replay-down          Read rectified down-camera ticks from stdin, emit JSONL (no ROS)\n"
              "  --self-test            Generate a 640x480 grayscale tag36h11 ID7 image with OpenCV, run\n"
              "                         AprilTagDetector, print JSON and exit (no ROS; 0=pass, 1=fail)\n"
              "  --mission <path>       Same mission file override as bb_core for configuration validation\n"
              "  --output-dir <dir>     Output directory for detections.jsonl and vision_summary.json\n"
              "                         (default: config.logging.directory resolved against CWD)\n"
              "  --ros-args ...         Remaining ROS 2 arguments passed to rclcpp::init (normal mode)\n"
              "\n"
              "Normal mode loads --config with loadApplicationConfig(..., Onboard). If cameras.enabled=false it\n"
              "prints \"vision disabled by config\" and exits 0 without initializing ROS. Otherwise it requires a\n"
              "build with -DBB_BUILD_ROS2=ON; non-ROS builds exit 2. SIGINT/SIGTERM trigger a clean stop.\n"
              "Exit codes: 0 success/help/disabled; 1 self-test failed; 2 usage, config or startup error.\n";
}

struct Options {
    bool help{false};
    bool selfTest{false};
    std::string configPath;
    std::string missionPath;
    std::string outputDirectory;
};

bool parseOptions(int argc, char** argv, Options& options, std::string& error) {
    for (int index = 1; index < argc; ++index) {
        const char* raw = argv[index] != nullptr ? argv[index] : "";
        const std::string_view argument(raw);
        if (argument == "--help" || argument == "-h") {
            options.help = true;
            continue;
        }
        if (argument == "--self-test") {
            options.selfTest = true;
            continue;
        }
        const auto separator = argument.find('=');
        const auto key = argument.substr(0, separator);
        if (key == "--config" || key == "--mission" || key == "--output-dir") {
            std::string_view value;
            if (separator != std::string_view::npos) {
                value = argument.substr(separator + 1);
            } else if (index + 1 < argc && argv[index + 1] != nullptr) {
                value = argv[++index];
            }
            if (value.empty()) {
                error = std::string(key) + " requires a non-empty value";
                return false;
            }
            if (key == "--config") {
                options.configPath = value;
            } else if (key == "--mission") {
                options.missionPath = value;
            } else {
                options.outputDirectory = value;
            }
            continue;
        }
        if (argument == "--ros-args") {
            // 其余参数原样透传给 rclcpp::init（完整 argv 已传入 VisionApplication/Ros2ImageBridge）。
            break;
        }
        error = "unknown argument '" + std::string(argument) + "'";
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    using namespace boomBirds;

    // --help 优先于其他参数检查；自检与普通模式都不需要 ROS 运行。
    for (int index = 1; index < argc; ++index) {
        if (argv[index] != nullptr && (std::strcmp(argv[index], "--help") == 0 || std::strcmp(argv[index], "-h") == 0)) {
            printUsage(std::cout);
            return 0;
        }
    }

    if (argc == 2 && std::string_view(argv[1]) == "--replay-down") {
        try {
            return replayDownFrames();
        } catch (const std::exception& error) {
            std::cerr << "bb_vision: offline frame error: " << error.what() << '\n';
            return 2;
        }
    }
    Options options;
    std::string parseError;
    if (!parseOptions(argc, argv, options, parseError)) {
        std::cerr << "bb_vision: error: " << parseError << "\n\n";
        printUsage(std::cerr);
        return 2;
    }

    if (options.selfTest) {
        // 无 ROS 路径：不加载配置、不初始化 rclcpp、不写 detections 文件；打印单行 JSON。
        const VisionSelfTestResult result = runVisionSelfTest();
        std::cout << result.json << std::endl;
        return result.ok ? 0 : 1;
    }

    if (options.configPath.empty()) {
        std::cerr << "bb_vision: error: --config <onboard yaml> is required in normal mode (or use --self-test)\n\n";
        printUsage(std::cerr);
        return 2;
    }

    config::ApplicationConfig config;
    try {
        config = config::loadApplicationConfig(options.configPath, config::ApplicationMode::Onboard, options.missionPath);
    } catch (const std::exception& error) {
        std::cerr << "bb_vision: error: " << error.what() << std::endl;
        return 2;
    }

    if (!config.sensor.cameras.enabled) {
        // 明确开关：不初始化 ROS、不创建输出目录/文件。bb_onboard 进程监督据此视为正常退出。
        std::cout << "vision disabled by config" << std::endl;
        return 0;
    }

    const std::filesystem::path outputDirectory = options.outputDirectory.empty()
                                                     ? std::filesystem::path(config.logging.directory)
                                                     : std::filesystem::path(options.outputDirectory);
    installSignalHandlers();
    try {
        VisionApplication application(std::move(config), outputDirectory, argc, argv);
        const Status startStatus = application.start();
        if (!startStatus) {
            std::cerr << "bb_vision: error: " << startStatus.message() << std::endl;
            return 2;
        }
        while (gStopRequested == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        application.stop();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "bb_vision: error: " << error.what() << std::endl;
        return 2;
    } catch (...) {
        std::cerr << "bb_vision: error: unknown fatal error" << std::endl;
        return 2;
    }
}
