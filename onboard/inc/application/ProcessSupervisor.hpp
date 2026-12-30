#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "common/types/Time.hpp"
#include "config/ProjectConfig.hpp"

namespace boomBirds::app {

/// 安全默认超时（保持 F-06 修复前 5 s 宽限 / 2 s SIGKILL 轮询等待语义）：
/// 配置缺失、非法或父进程无法读取 algorithm.timing.shutdown_timeout_ms 时使用。
inline constexpr Duration kDefaultGraceTimeout{std::chrono::seconds{5}};
inline constexpr Duration kDefaultKillTimeout{std::chrono::seconds{2}};

/// 进程监督配置。supervisor 自身不解析 bb_core 参数（除 --help 与 bb_onboard 提取 vision 参数），
/// 其余参数由对应 *_main.cpp 原样放进 coreArguments 透传。
struct SupervisorConfig {
    config::ApplicationMode mode{config::ApplicationMode::Onboard};
    std::string programName;                 ///< 例如 "bb_onboard"
    std::string executableDirectory;         ///< supervisor 可执行文件所在绝对目录
    std::vector<std::string> coreArguments;  ///< 透传给 bb_core 的参数（不含 argv[0] 与 --mode）
    bool launchVision{false};                ///< 仅 bb_onboard 为 true
    std::vector<std::string> visionArguments;  ///< 传给 bb_vision 的参数（不含 argv[0]）
    /// F-06/F-12：收到 SIGINT/SIGTERM 或联动停止后的优雅退出宽限（SIGTERM → SIGKILL）。
    /// 薄入口从 --config 的 algorithm.timing.shutdown_timeout_ms 读取；缺省/读取失败为 5 s。
    /// 非正值由 runSupervisor 归一化为 kDefaultGraceTimeout。
    Duration graceTimeout{kDefaultGraceTimeout};
    /// SIGKILL 之后的兜底轮询等待；YAML 无对应键，仅 SupervisorConfig 调用方/测试可显式设置。
    /// 非正值由 runSupervisor 归一化为 kDefaultKillTimeout。SIGKILL 后仍持续 waitpid 回收，不留僵尸。
    Duration killTimeout{kDefaultKillTimeout};
};

/// 归一化后的有效超时：非正/非法值回退安全默认，保证 supervisor 总有有界终止路径。
struct SupervisorTimeouts {
    Duration graceTimeout{kDefaultGraceTimeout};
    Duration killTimeout{kDefaultKillTimeout};
};
[[nodiscard]] SupervisorTimeouts effectiveSupervisorTimeouts(const SupervisorConfig& config);

/// 从 arguments 的 --config 读取 algorithm.timing.shutdown_timeout_ms，成功后写入 config.graceTimeout。
/// 仅用于 supervisor 的优雅退出宽限：不向子进程追加/修改参数、不改变授权与退出码；子进程仍自行加载配置。
/// 缺失 --config、文件不存在、YAML/ConfigLoader 校验失败（含值非法、模式不匹配）时返回 false，
/// 保持 config.graceTimeout 原值（调用方从 kDefaultGraceTimeout 开始即回退 5 s），并向 stderr 打印回退原因。
/// --help 由入口在调用前处理，不触发本函数。startup_timeout_ms 只供 SIH/SITL 等待订阅，
/// supervisor 不实施启动截止。
bool applyConfiguredShutdownTimeout(SupervisorConfig& config, const std::vector<std::string>& arguments);

/// 启动并监督 bb_core（以及可选 bb_vision）。返回子进程退出码（被信号终止则为 128+signal），
/// 或 supervisor 自身的启动错误码 2。不留下僵尸进程。
/// 停止策略：转发 SIGINT/SIGTERM 后等待 graceTimeout；到期仍有子进程存活则 SIGKILL，并持续 waitpid 回收。
int runSupervisor(const SupervisorConfig& config);

/// 读取 /proc/self/exe 所在目录；失败返回空串。
std::string selfExecutableDirectory();

/// 从参数列表中取 --option value 或 --option=value 的首次出现；缺少取值返回 nullopt。
std::optional<std::string> findOptionValue(const std::vector<std::string>& arguments,
                                           const std::string& option);

}  // namespace boomBirds::app
