#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/OnboardDriver.hpp"
#include "application/ProcessSupervisor.hpp"

int main(int argc, char** argv) {
    std::vector<std::string> arguments;
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }
    if (boomBirds::app::isHelpRequest(arguments)) {
        std::cout << boomBirds::app::supervisorUsageText("bb_onboard", boomBirds::config::ApplicationMode::Onboard);
        return 0;
    }

    const std::optional<std::string> configPath = boomBirds::app::findOptionValue(arguments, "--config");
    if (!configPath.has_value() || configPath->empty()) {
        std::cerr << "argument error / 参数错误: missing required option '--config' / 缺少必填参数 --config\n\n"
                  << boomBirds::app::supervisorUsageText("bb_onboard",
                                                         boomBirds::config::ApplicationMode::Onboard);
        return 2;
    }

    // 启动前预检：解析与 bb_core 相同的参数，并应用环境/授权状态机（显式 --environment sitl|sih、SIH PID、
    // real_hardware 组合、/proc 进程检测）。失败 fail-closed 退出 2，且不启动 bb_vision/bb_core、不创建任何输出；
    // 成功不改写传给子进程的参数（bb_core 的 runOnboard 仍会再次独立校验）。
    std::vector<std::string> parseArguments = arguments;
    parseArguments.push_back("--mode");
    parseArguments.push_back("onboard");
    const boomBirds::app::CommandLineParseResult parsed = boomBirds::app::parseCoreCommandLine(parseArguments);
    if (!parsed.ok || parsed.help) {
        std::cerr << "argument error / 参数错误: "
                  << (parsed.ok ? std::string("unexpected --help") : parsed.error) << "\n\n"
                  << boomBirds::app::coreUsageText() << "\n";
        return 2;
    }
    const int preflight = boomBirds::app::preflightOnboardEntry(parsed.options);
    if (preflight != 0) {
        return preflight;
    }

    std::vector<std::string> visionArguments;
    visionArguments.push_back("--config");
    visionArguments.push_back(*configPath);
    if (!parsed.options.missionPath.empty()) {
        visionArguments.push_back("--mission");
        visionArguments.push_back(parsed.options.missionPath);
    }
    if (const std::optional<std::string> outputDir = boomBirds::app::findOptionValue(arguments, "--output-dir");
        outputDir.has_value() && !outputDir->empty()) {
        visionArguments.push_back("--output-dir");
        visionArguments.push_back(*outputDir);
    }

    if (parsed.options.gazeboClock) {
        visionArguments.insert(visionArguments.end(), {"--ros-args", "-p", "use_sim_time:=true"});
    }

    boomBirds::app::SupervisorConfig config;
    config.mode = boomBirds::config::ApplicationMode::Onboard;
    config.programName = "bb_onboard";
    config.executableDirectory = boomBirds::app::selfExecutableDirectory();
    config.coreArguments = arguments;
    config.launchVision = true;
    config.visionArguments = std::move(visionArguments);
    return boomBirds::app::runSupervisor(config);
}
