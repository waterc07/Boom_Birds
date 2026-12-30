#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "config/ApplicationConfig.hpp"
#include "config/ProjectConfig.hpp"
#include "hal/sitl/SitlEnvironment.hpp"
#include "mission/IMissionSource.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds::app {

/// 所有入口共享的 bb_core 命令行选项。路径字段在解析时解析为绝对路径（相对当前目录）。
struct CommonOptions {
    bool help{false};
    config::ApplicationMode mode{config::ApplicationMode::Onboard};
    std::string configPath;
    std::string egoLibrary;
    std::string recoveryFile;
    bool applyRecovery{false};
    std::string tagCamera;
    std::string tagFrames;
    std::string missionPath;  ///< --mission：覆盖 config.mission_file 的任务/任务包 YAML（绝对路径）
    bool allowRealOutput{false};
    std::string replayFile;
    std::string scenarioPath;
    std::string outputDir;
    std::optional<double> durationS;
    std::optional<double> speed;
    std::optional<std::uint64_t> maxEvents;
    bool exitAfterSession{false};
    bool gazeboClock{false};
    // 仅 onboard 的显式 test-only 环境选择；绝不从 YAML/环境变量读取。缺省表示旧行为（dry_run/real_hardware）。
    std::optional<sitl::Environment> environment;  ///< --environment sitl|sih
    std::optional<int> sihPid;                     ///< --sih-pid：仅 --environment sih；外部已运行的 PX4 SIH PID
    std::optional<std::string> sihPidFile;         ///< --sih-pid-file：仅 --environment sih；launch wrapper 写入的 PID 文件
};

struct CommandLineParseResult {
    bool ok{false};
    bool help{false};
    CommonOptions options;
    std::string error;
};

/// 解析 bb_core 参数。--help/-h 优先：出现即返回 help=true（不校验其它参数）。
/// 所有错误信息为中文/英文双语说明；调用方应以退出码 2 结束。
CommandLineParseResult parseCoreCommandLine(const std::vector<std::string>& arguments);

/// programName 默认 bb_core；bb_core_sim 传入自身名称以获得匹配的帮助文本（R7-02）。
std::string coreUsageText(const std::string& programName = "bb_core");
std::string supervisorUsageText(const std::string& programName, config::ApplicationMode mode);
bool isHelpRequest(const std::string& argument);
bool isHelpRequest(const std::vector<std::string>& arguments);

/// 输出/日志布局。规则（与 README 一致）：
/// - CLI --output-dir 存在时：outputDirectory=<abs dir>，logDirectory=<abs dir>/logs。
/// - 无 --output-dir 时：
///   * onboard: outputDirectory 为空，logDirectory=config.logging.directory；
///   * simulation: outputDirectory=<cwd>/simulation-output，logDirectory=config.logging.directory；
///   * replay: outputDirectory=config.replayOutputDirectory（非空）否则 <cwd>/replay-output，
///             logDirectory=config.logging.directory。
/// logFileName 固定：onboard -> onboard.jsonl；simulation -> simulation.jsonl；
/// replay -> replay-runtime.jsonl。
struct ResolvedOutputLayout {
    std::string outputDirectory;
    std::string logDirectory;
    std::string logFileName;
};
ResolvedOutputLayout resolveOutputLayout(const CommonOptions& options, const config::ApplicationConfig& config);

/// 读取随运行配置交付的平台、机体声明，不探测设备。独立 YAML 没有相邻目录时显式标注。
std::string platformFingerprint(const config::ApplicationConfig& config);

std::string normalizePathText(const std::string& path);
bool writeTextFile(const std::filesystem::path& path, const std::string& content, std::string& error);
/// 在 Runtime 启动前向日志文件追加一条 application 启动记录（字段与 Logger JSONL 一致），
/// 记录授权/标定/来源等审计字段；目录不存在时自动创建。失败静默（Logger 会报告真正启动失败）。
void appendStartupLogLine(const std::string& logDirectory, const std::string& logFileName,
                          std::int64_t runtimeTimestampNs, const std::string& message);

std::string wallClockUtcNowIso8601();
std::string jsonEscape(const std::string& text);
std::string formatJsonDouble(double value);
std::string formatJsonVector3(const Vec3& value);

/// mission_source=simulation 且 mission_file 为空时使用的内置悬停任务（与 config/missions/hover.yaml 数值一致）。
/// 仅在配置显式声明 simulation 来源且未给出任务文件时使用，并在 README 中说明。
MissionDefinition defaultHoverMission();

/// 按应用配置的任务来源加载任务定义：
/// - mission_file 非空：loadMissionDefinition（失败抛 MissionConfigError，调用方按配置错误处理）；
/// - 空且 mission_source=simulation：defaultHoverMission()，hasDefinition=true；
/// - 否则 hasDefinition=false（例如 dock 来源）。
MissionDefinition loadConfiguredMission(const config::ApplicationConfig& config, bool& hasDefinition);

/// 按 mission_source 构造任务来源：config -> ConfigMissionSource；simulation -> SimulationMissionSource
/// 在 t=0 发 Start；dock -> DockMissionSource（显式 Unavailable，不伪造任务）。失败返回 nullptr 并填 error。
std::unique_ptr<IMissionSource> createMissionSource(const config::ApplicationConfig& config,
                                                    const MissionDefinition& definition, bool hasDefinition,
                                                    std::string& error);

}  // namespace boomBirds::app
