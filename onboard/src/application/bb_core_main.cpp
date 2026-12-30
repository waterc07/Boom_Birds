#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "application/CommandLine.hpp"
#include "application/OnboardDriver.hpp"
#include "application/ReplayDriver.hpp"

int main(int argc, char** argv) {
    std::vector<std::string> arguments;
    arguments.reserve(static_cast<std::size_t>(argc > 0 ? argc - 1 : 0));
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }

    const boomBirds::app::CommandLineParseResult parsed = boomBirds::app::parseCoreCommandLine(arguments);
    if (parsed.help) {
        std::cout << boomBirds::app::coreUsageText();
        return 0;
    }
    if (!parsed.ok) {
        std::cerr << "argument error / 参数错误: " << parsed.error << "\n\n"
                  << boomBirds::app::coreUsageText();
        return 2;
    }

    try {
        switch (parsed.options.mode) {
            case boomBirds::config::ApplicationMode::Onboard:
                return boomBirds::app::runOnboard(parsed.options);
            case boomBirds::config::ApplicationMode::Simulation:
                // 目标级真值隔离：bb_core 不含 SimulationDriver/真值评价；仿真由 bb_simulation 启动
                // 内部 helper bb_core_sim（链接 bb_sim_app）。
                std::cerr << "error / 错误: simulation mode is provided by bb_core_sim; use bb_simulation "
                             "or bb_core_sim --mode simulation\n";
                return 2;
            case boomBirds::config::ApplicationMode::Replay:
                return boomBirds::app::runReplay(parsed.options);
        }
        std::cerr << "error / 错误: unknown application mode\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "fatal error / 致命错误: " << error.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "fatal error / 致命错误: unknown non-standard exception\n";
        return 1;
    }
}
