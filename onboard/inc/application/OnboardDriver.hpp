#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "application/CommandLine.hpp"
#include "config/ApplicationConfig.hpp"
#include "hal/sitl/SitlEnvironment.hpp"

namespace boomBirds::app {

/// 通过启动预检后的 onboard 入口上下文（preflightOnboardEntry 与 runOnboard 共享的构造结果）。
struct OnboardEntryContext {
    config::ApplicationConfig config;
    std::string platform;
    bool realHardwareOutput{false};  ///< 旧 real_hardware 授权路径：裸 bridge MAVROS sink（hardware_verified=true + allow-real-output）。
    bool testOnlyOutput{false};      ///< 显式 --environment sitl|sih 的 test-only MAVROS sink（hardware_verified 强制 false）。
    std::optional<sitl::Environment> environment;  ///< 显式环境；默认 dry_run 路径为空（不推断环境）。
    std::optional<int> sihPid;       ///< 仅 sih：由 --sih-pid/--sih-pid-file 提供且通过 /proc 校验的 PX4 SIH PID。
    std::string sihPidSource;        ///< "cli" | "pid_file" | ""（诊断/日志）。
};

/// 构造并校验 onboard 入口上下文（不创建 ROS bridge/sink、不输出控制、不启动任何进程）。
/// 返回 0=通过并填充 context；2=CLI/配置/环境/授权拒绝（原因已打印到 stderr，fail-closed，不产生输出）。
/// 环境/授权状态机：
///  - 未显式 --environment：保持旧行为。dry_run 直接通过；real_hardware 仍要求 hardware_verified=true、
///    --allow-real-output、measured 标定（ConfigLoader 既有门），并调用 evaluateStartupEnvironment 拒绝本地
///    运行中的 PX4 SITL/SIH 进程（sih_or_sitl_process_detected_in_real_hardware）。
///  - 显式 --environment sitl|sih：仅 onboard；要求 config output.authorization=dry_run、hardware_verified=false、
///    标定 provenance != measured、未给 --allow-real-output；调用 evaluateStartupEnvironment（sih 必须有有效
///    --sih-pid/--sih-pid-file 且 /proc 校验通过）；通过后 authorization 设为 TestOnlySitl/TestOnlySih、
///    hardware_verified=false，并调用 validateTestOnlyMavrosConfig 复用 real_hardware 的全部安全门。
///  - --sih-pid/--sih-pid-file 仅 --environment sih 下允许（CLI 与预检双重防御）；不允许任何环境变量隐蔽开启。
/// procRoot 仅用于离线测试注入假 /proc；生产默认 "/proc"。
int prepareOnboardEntry(const CommonOptions& options, const std::filesystem::path& procRoot,
                        OnboardEntryContext& context);

/// 仅执行启动预检（不保留上下文、不创建输出）；返回 0=通过，2=拒绝。供 bb_onboard_main 在 supervisor 启动前
/// 提前 fail-closed 及非 ROS 集成测试使用。
int preflightOnboardEntry(const CommonOptions& options, const std::filesystem::path& procRoot = "/proc");

/// onboard 模式驱动。要求 BB_BUILD_ROS2=ON 构建；非 ROS 构建返回明确错误（退出码 2）。
/// 真实输出仅在 config output.authorization=real_hardware、hardware_verified=true、
/// 标定 measured 且命令行显式 --allow-real-output 时创建 Mavros sink；否则 dry_run 使用
/// RecordingCommandSink。显式 --environment sitl|sih 通过预检后创建 TestOnlyMavrosSink（mavros_test_only）。
/// 配置要求 real_hardware 而命令行未授权时拒绝启动（不降级）。
/// 退出码：0=收到 SIGINT/SIGTERM 优雅停止，或 --exit-after-session 且会话 COMPLETE；
///         1=启动/运行错误，或 --exit-after-session 时会话以 fault 结束；
///         2=CLI/配置/授权/环境/非 ROS 构建错误。不连接或驱动任何真实设备（仅 ROS 输入桥/授权 sink）。
int runOnboard(const CommonOptions& options);

}  // namespace boomBirds::app
