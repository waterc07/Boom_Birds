#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Status.hpp"

namespace boomBirds::sitl {

/// 运行时环境。环境必须由入口显式选择，不得从配置/进程现状静默推断：
/// 真实硬件与 SITL/SIH/真值源共用 MAVROS 话题，一旦误连就会把仿真命令写向真机。
enum class Environment : std::uint8_t {
    RealHardware = 0,
    Replay = 1,
    Simulation = 2,
    Sitl = 3,
    Sih = 4,
};

[[nodiscard]] const char* toString(Environment environment);
[[nodiscard]] std::optional<Environment> parseEnvironment(std::string_view text);

/// 启动 profile。与 Environment 一一绑定：real_hardware 不得使用任何 SITL/SIH profile。
enum class LaunchProfile : std::uint8_t {
    RealHardware = 0,
    Replay = 1,
    Simulation = 2,
    Px4Sitl = 3,
    Px4Sih = 4,
};

[[nodiscard]] const char* toString(LaunchProfile profile);
[[nodiscard]] std::optional<LaunchProfile> parseLaunchProfile(std::string_view text);
[[nodiscard]] LaunchProfile defaultProfile(Environment environment);
[[nodiscard]] bool profileAllowedForEnvironment(Environment environment, LaunchProfile profile);

/// 真值源使用角色。SITL/SIH 中只允许显式标记为 test-only 的真值源；
/// real_hardware/replay/simulation 一律拒绝（replay/simulation 分别只用录制或自研仿真输入）。
enum class TruthSourceRole : std::uint8_t {
    None = 0,
    TestOnly = 1,
};

[[nodiscard]] const char* toString(TruthSourceRole role);

/// 环境选择输入。由 supervisor/OnboardDriver/launch 入口从显式参数或环境变量构造。
struct EnvironmentSelection {
    std::optional<Environment> environment;  ///< 缺失/空/无法解析 -> 拒绝启动
    bool explicitlySelected{false};           ///< 必须为 true；simulation 尤其要求显式
    std::optional<LaunchProfile> profile;     ///< 缺省按 environment 推导；显式给出时必须匹配
    bool truthSourceRequested{false};
    TruthSourceRole truthSourceRole{TruthSourceRole::None};
    bool hardwareVerified{false};  ///< 仅 real_hardware 允许为 true
    bool allowRealOutput{false};   ///< 仅 real_hardware 允许为 true
    bool sitlOrSihProcessDetected{false};  ///< real_hardware 下发现本地 SITL/SIH 进程即拒绝
};

struct EnvironmentPolicyResult {
    bool ok{false};
    std::string reason;  ///< 失败原因码（含环境/参数名，便于诊断）；成功为空
    LaunchProfile profile{LaunchProfile::RealHardware};
    bool truthSourceAllowed{false};
    bool realOutputAllowed{false};
    bool testOnly{false};
};

/// 静态环境策略：缺失环境、未显式选择、profile 不匹配、真值源越界、real 授权标志越界均拒绝。
[[nodiscard]] EnvironmentPolicyResult evaluateEnvironmentPolicy(const EnvironmentSelection& selection);
[[nodiscard]] Status validateEnvironmentPolicy(const EnvironmentSelection& selection);

/// 旧环境变量契约常量（仅保留命名/诊断用途，**不参与授权或开启 test-only**）。
/// 当前实际入口只接受显式 CLI `--environment sitl|sih` 与 `--sih-pid`/`--sih-pid-file`；
/// OnboardDriver 不读取这些环境变量，launch 也不再设置 BB_RUNTIME_ENVIRONMENT/BB_TEST_ONLY_TRUTH_SOURCE/BB_SIH_PID。
inline constexpr const char* kEnvironmentEnvVar = "BB_RUNTIME_ENVIRONMENT";
inline constexpr const char* kTruthSourceEnvVar = "BB_TEST_ONLY_TRUTH_SOURCE";
inline constexpr const char* kSihPidEnvVar = "BB_SIH_PID";
inline constexpr const char* kMavrosFcuUrlEnvVar = "BB_MAVROS_FCU_URL";
inline constexpr const char* kPx4InstanceEnvVar = "BB_PX4_INSTANCE";

/// 各 profile 明确允许的启动参数名。未列出的一律拒绝：SITL 拒绝 sih_pid/sih_pid_file，所有 profile 拒绝 allow_real_output/truth_source 等。
[[nodiscard]] const std::vector<std::string>& allowedLaunchArgumentNames(LaunchProfile profile);

/// 校验启动参数名白名单；支持 "name"、"name=value"、"name:=value" 与 "--name" 形式。
[[nodiscard]] Status validateLaunchArguments(LaunchProfile profile,
                                             const std::vector<std::string>& arguments);

/// 合并环境策略与启动参数白名单校验。
[[nodiscard]] EnvironmentPolicyResult evaluateLaunchSelection(
    const EnvironmentSelection& selection, const std::vector<std::string>& arguments);

/// 启动期校验：在静态策略之后，对 SIH 额外要求提供 PID 并通过 /proc 校验（旧 sih_guard 语义）。
/// SITL 进程/二进制存在性由 launch 入口校验；本函数不连接设备、不启动进程。
struct StartupEnvironmentRequest {
    EnvironmentSelection selection;
    std::optional<int> sihPid;
    std::filesystem::path procRoot{"/proc"};
};

[[nodiscard]] EnvironmentPolicyResult evaluateStartupEnvironment(
    const StartupEnvironmentRequest& request);

}  // namespace boomBirds::sitl
