#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/SimulationDriver.hpp"

// 内部仿真核心 helper：只承载 --mode simulation，由 bb_simulation 监督器启动。
// 单独成目标以隔离仿真/真值评价代码（目标级真值隔离）；对外入口仍为 bb_simulation。
int main(int argc, char** argv) {
    std::vector<std::string> arguments;
    arguments.reserve(static_cast<std::size_t>(argc > 0 ? argc - 1 : 0));
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }

    const boomBirds::app::CommandLineParseResult parsed =
        boomBirds::app::parseCoreCommandLine(arguments);
    if (parsed.help) {
        std::cout << boomBirds::app::coreUsageText("bb_core_sim");
        return 0;
    }
    if (!parsed.ok) {
        std::cerr << "argument error / 参数错误: " << parsed.error << "\n\n"
                  << boomBirds::app::coreUsageText("bb_core_sim");
        return 2;
    }
    if (parsed.options.mode != boomBirds::config::ApplicationMode::Simulation) {
        std::cerr << "argument error / 参数错误: bb_core_sim only supports --mode simulation "
                     "(use bb_core for onboard/replay)\n";
        return 2;
    }
    try {
        return boomBirds::app::runSimulation(parsed.options);
    } catch (const std::exception& error) {
        std::cerr << "fatal error / 致命错误: " << error.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "fatal error / 致命错误: unknown non-standard exception\n";
        return 1;
    }
}
