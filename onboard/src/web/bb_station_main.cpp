#include <csignal>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>
#include <vector>

#include "web/Http.hpp"
#include "web/StationRouter.hpp"

namespace {

volatile std::sig_atomic_t gStopRequested = 0;

void handleStopSignal(int) { gStopRequested = 1; }

struct Options {
    bool help{false};
    std::filesystem::path batch;
    std::filesystem::path webRoot;
    std::filesystem::path assetsRoot;
    std::filesystem::path speedHtml;
    int port{8765};
    std::size_t threads{2};
};

const char* const kUsage = R"USAGE(bb_station — 本机 27UC 台站网页服务（旧 rmuc2027_station 只读核心迁移）

用法:
  bb_station [--batch DIR] [--web-root DIR] [--port N] [--assets-root DIR]
             [--speed-html FILE] [--threads N] [--help]

选项:
  --batch DIR       旧航次批次目录（默认 $BB_STATION_BATCH 或
                    $HOME/workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01）
  --web-root DIR    旧前端 public 目录（默认 $BB_STATION_WEB_ROOT 或自动查找
                    companion/ros2_ws/flight/rmuc2027_station/public）
  --assets-root DIR /assets/ 静态资源目录（默认 <batch>/station-assets）
  --speed-html FILE /speed.html 文件（默认 <batch>/../rmuc2027-heading-20261220-01/replay.html）
  --port N          监听端口，仅绑定 127.0.0.1；0 表示临时端口（默认 8765）
  --threads N       工作线程数 1..8（默认 2）
  --help, -h        显示本帮助

安全边界:
  - 仅绑定 127.0.0.1；校验 Host/Origin；POST 需同源 + 会话令牌（GET /api/runs 返回 token）。
  - 只读记录/静态资源/计划结构校验/航线包导出；不启动任何进程、不调用 Python/shell、不写记录。
  - POST /api/start、/api/return、/api/flat* 依赖旧仿真/复飞运行时，明确返回 501 BLOCKED。
  - 27UC 地形净空/绕行/测距地形提示未迁移：/api/validate 返回 clearance_checked=false、
    blocked=[terrain_clearance,detour_insertion,terrain_warnings] 并在 warnings 中说明；
    /api/offline 在 requirements 末尾附同一说明。不得视为完整净空校验通过。
)USAGE";

bool parseInteger(const std::string& text, int minimum, int maximum, int& value) {
    if (text.empty()) return false;
    try {
        std::size_t consumed = 0;
        const int parsed = std::stoi(text, &consumed);
        if (consumed != text.size() || parsed < minimum || parsed > maximum) return false;
        value = parsed;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

std::string environmentValue(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr ? std::string(value) : std::string();
}

std::filesystem::path defaultBatch() {
    const std::string env = environmentValue("BB_STATION_BATCH");
    if (!env.empty()) {
        return std::filesystem::path(env);
    }
    return std::filesystem::path(environmentValue("HOME")) / "workspace" / "Boom_Birds-local" / "bb_data" /
           "rmuc2027-vision-v1-20261220-01";
}

std::filesystem::path locateWebRoot() {
    const std::string env = environmentValue("BB_STATION_WEB_ROOT");
    if (!env.empty()) {
        return std::filesystem::path(env);
    }
    std::vector<std::filesystem::path> candidates;
    std::error_code error;
    const std::filesystem::path cwd = std::filesystem::current_path(error);
    if (!error) {
        candidates.push_back(cwd / "companion/ros2_ws/flight/rmuc2027_station/public");
        candidates.push_back(cwd / "../companion/ros2_ws/flight/rmuc2027_station/public");
    }
    candidates.emplace_back(BB_STATION_WEB_SOURCE_DIR);
    for (const std::filesystem::path& candidate : candidates) {
        const std::filesystem::path normalized = std::filesystem::absolute(candidate, error).lexically_normal();
        if (!error && std::filesystem::is_directory(normalized, error) && !error) {
            return normalized;
        }
    }
    return {};
}

bool parseOptions(const std::vector<std::string>& arguments, Options& options, std::string& error) {
    options.batch = defaultBatch();
    options.webRoot = locateWebRoot();
    bool speedHtmlExplicit = false;
    for (std::size_t index = 0; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        if (argument == "--help" || argument == "-h") {
            options.help = true;
            return true;
        }
        std::string name = argument;
        std::string value;
        bool hasInlineValue = false;
        const std::size_t equals = argument.find('=');
        if (equals != std::string::npos && argument.rfind("--", 0) == 0) {
            name = argument.substr(0, equals);
            value = argument.substr(equals + 1);
            hasInlineValue = true;
        }
        if (name != "--batch" && name != "--web-root" && name != "--port" && name != "--assets-root" &&
            name != "--speed-html" && name != "--threads") {
            error = "unknown argument / 未知参数: " + argument;
            return false;
        }
        if (!hasInlineValue) {
            if (index + 1 >= arguments.size()) {
                error = "missing value for " + name + " / 缺少参数值";
                return false;
            }
            value = arguments[++index];
        }
        if (name == "--batch") {
            options.batch = std::filesystem::path(value);
        } else if (name == "--web-root") {
            options.webRoot = std::filesystem::path(value);
        } else if (name == "--assets-root") {
            options.assetsRoot = std::filesystem::path(value);
        } else if (name == "--speed-html") {
            options.speedHtml = std::filesystem::path(value);
            speedHtmlExplicit = true;
        } else if (name == "--port") {
            if (!parseInteger(value, 0, 65535, options.port)) {
                error = "--port must be 0..65535 / 端口必须在 0 到 65535 之间";
                return false;
            }
        } else if (name == "--threads") {
            int threads = 0;
            if (!parseInteger(value, 1, 8, threads)) {
                error = "--threads must be 1..8 / 线程数必须在 1 到 8 之间";
                return false;
            }
            options.threads = static_cast<std::size_t>(threads);
        }
    }
    if (!speedHtmlExplicit) {
        std::error_code code;
        const std::filesystem::path absoluteBatch =
            std::filesystem::absolute(options.batch, code).lexically_normal();
        if (!code) {
            options.speedHtml = absoluteBatch.parent_path() / "rmuc2027-heading-20261220-01" / "replay.html";
        }
    }
    if (options.webRoot.empty()) {
        error = "cannot locate web root; pass --web-root pointing at companion/ros2_ws/flight/rmuc2027_station/public"
                " / 未找到前端目录，请用 --web-root 指定旧 public 目录";
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> arguments;
    arguments.reserve(static_cast<std::size_t>(argc > 0 ? argc - 1 : 0));
    for (int index = 1; index < argc; ++index) {
        arguments.emplace_back(argv[index]);
    }
    Options options;
    std::string error;
    if (!parseOptions(arguments, options, error)) {
        std::cerr << "argument error / 参数错误: " << error << "\n\n" << kUsage;
        return 2;
    }
    if (options.help) {
        std::cout << kUsage;
        return 0;
    }
    try {
        boomBirds::web::StationConfig config;
        config.batch = options.batch;
        config.webRoot = options.webRoot;
        config.assetsRoot = options.assetsRoot;
        config.speedHtml = options.speedHtml;
        config.port = options.port;
        config.token = "";
        boomBirds::web::StationRouter router(config);
        boomBirds::web::HttpServer server(
            [&router](const boomBirds::web::HttpRequest& request) { return router.handle(request); },
            config.limits, config.port, options.threads,
            [&router](int boundPort) { router.setPort(boundPort); });
        std::signal(SIGPIPE, SIG_IGN);
        std::signal(SIGINT, handleStopSignal);
        std::signal(SIGTERM, handleStopSignal);
        server.start();
        std::cout << "http://127.0.0.1:" << server.port() << "/" << std::endl;
        std::cerr << "bb_station: read-only station core; batch=" << router.config().batch.string()
                  << " web-root=" << router.config().webRoot.string()
                  << " plan_validation=structural_only terrain_clearance=BLOCKED job_execution=BLOCKED"
                  << std::endl;
        while (gStopRequested == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        server.stop();
        return 0;
    } catch (const std::exception& exception) {
        std::cerr << "fatal error / 致命错误: " << exception.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "fatal error / 致命错误: unknown non-standard exception\n";
        return 1;
    }
}
