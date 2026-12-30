#include <iostream>
#include <string>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/ProcessSupervisor.hpp"

int main(int argc, char** argv) {
    std::vector<std::string> arguments;
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }
    if (boomBirds::app::isHelpRequest(arguments)) {
        std::cout << boomBirds::app::supervisorUsageText("bb_simulation",
                                                         boomBirds::config::ApplicationMode::Simulation);
        return 0;
    }
    boomBirds::app::SupervisorConfig config;
    config.mode = boomBirds::config::ApplicationMode::Simulation;
    config.programName = "bb_simulation";
    config.executableDirectory = boomBirds::app::selfExecutableDirectory();
    config.coreArguments = arguments;
    config.launchVision = false;
    // F-06/F-12：从 --config 读取 shutdown_timeout_ms 作为 SIGTERM→SIGKILL 宽限；读取失败回退 5 s。
    (void)boomBirds::app::applyConfiguredShutdownTimeout(config, arguments);
    return boomBirds::app::runSupervisor(config);
}
