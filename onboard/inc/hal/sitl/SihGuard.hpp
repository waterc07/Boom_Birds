#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"
#include "hal/sitl/SitlEnvironment.hpp"

namespace boomBirds::sitl {

// ---------------------------------------------------------------------------
// 旧 sih_guard.verifySihProcess 语义：只接受仍存活、可执行文件与环境变量都匹配
// 显式本机 SIH 的进程；不枚举设备，也不把普通 PX4 或真机进程当 SIH。
// ---------------------------------------------------------------------------

inline constexpr const char* kSihSimModel = "sihsim_quadx";
inline constexpr const char* kSihSimulator = "sihsim";
inline constexpr const char* kSihSysAutostart = "10040";
inline constexpr const char* kSihExecutableSuffix = "/build/px4_sitl_default/bin/px4";

struct ProcessCheckResult {
    bool ok{false};
    std::string reason;  ///< 失败原因码；成功为空
};

/// 校验指定 PID 是否为本机 PX4 SIH：
/// 1) `/proc/<pid>/exe` 可解析且以 `/build/px4_sitl_default/bin/px4` 结尾；
/// 2) `/proc/<pid>/environ` 同时满足 PX4_SIM_MODEL=sihsim_quadx、PX4_SIMULATOR=sihsim、
///    PX4_SYS_AUTOSTART=10040。
/// procRoot 仅用于离线测试注入假 /proc；生产默认 "/proc"。任何读取失败都返回 false。
[[nodiscard]] ProcessCheckResult checkSihProcess(int pid,
                                                 const std::filesystem::path& procRoot = "/proc");
[[nodiscard]] bool verifySihProcess(int pid, const std::filesystem::path& procRoot = "/proc");

/// 从文件读取 SIH PID（launch wrapper 在 exec 前写入真实 PX4 PID）。只接受单个正整数与空白；
/// 文件缺失/为空/非数字/<=0 均返回错误，不猜测、不回退到其它 PID。
[[nodiscard]] Status readSihPidFile(const std::filesystem::path& path, int& pid);

/// 只读扫描 procRoot 下运行中的 PX4 SITL/SIH 进程（exe 名为 px4 且环境带 sihsim_*/gz_* 模型或
/// sihsim/gz simulator）。real_hardware 输出启动前若 any() 为 true 必须拒绝（防止误连本地仿真）。
struct RunningSimulationProcesses {
    bool sih{false};
    bool sitl{false};
    [[nodiscard]] bool any() const { return sih || sitl; }
};

[[nodiscard]] RunningSimulationProcesses detectRunningSimulationProcesses(
    const std::filesystem::path& procRoot = "/proc");

// ---------------------------------------------------------------------------
// 旧 px4_frames.LocalFrameAlignment 的纯数学子集：ROS 局部系 <-> PX4 局部 NED。
// R = Rz(-yawOffset) * diag(1,-1,-1)；positionRosToNed = R*(p-t)；
// positionNedToRos = R^T*n + t。非有限输入拒绝（抛 std::invalid_argument）。
// ---------------------------------------------------------------------------

struct LocalFrameAlignment {
    double yawOffsetRad{0.0};
    Vec3 translationM{Vec3::Zero()};
    std::string source{"unset"};

    [[nodiscard]] Matrix3 rotation() const;
    [[nodiscard]] Vec3 positionRosToNed(const Vec3& positionRosM) const;
    [[nodiscard]] Vec3 positionNedToRos(const Vec3& positionNedM) const;
};

/// 旧 sih_matrix_row.recordedAlignment 的输入行：来自录制控制状态中的 frame_alignment。
struct RecordedAlignmentRow {
    bool positionAllowed{false};
    bool invalidatedAfterPx4Restart{false};
    std::optional<Vec3> translationM;
    std::optional<double> yawOffsetRad;
};

struct RecordedAlignmentResult {
    bool ok{false};
    std::string reason;
    LocalFrameAlignment alignment;
};

/// 证据对齐必须来自录制控制状态且唯一：拒绝 PX4 重启后的失效声明、缺失、非法或变化的对齐，
/// 不得用默认原点了事。成功时 source 固定为 "recorded control status"。
[[nodiscard]] RecordedAlignmentResult recordedAlignment(const std::vector<RecordedAlignmentRow>& rows);

// ---------------------------------------------------------------------------
// 旧 sitl_truth_source.tick 的真值门控：PX4 局部位置/姿态回读只作为 TEST-ONLY 仿真真值。
// 该真值绝不能冒充 OpenVINS/真实相机/IMU 证据；过期、来源时间未观测/不递增、
// PX4 启动周期变化（重启）都必须拒绝，重启后永久闭锁（由新建实例恢复）。
// ---------------------------------------------------------------------------

inline constexpr const char* kSihTruthSourceLabel = "TEST_ONLY_SIH_truth";
inline constexpr const char* kSihTruthStageLabel = "sih_truth_observation";

struct SihTruthConfig {
    double maxStateAgeS{0.25};  ///< 位置/姿态回读最大年龄（秒），旧 sitl_truth_source 默认 0.25
    Vec3 worldOriginRosM{Vec3::Zero()};
};

struct SihTruthSample {
    bool connected{false};
    std::optional<Vec3> positionNedM;
    std::optional<Vec3> velocityNedMs;
    std::optional<double> yawRad;
    std::optional<double> rollRad;
    std::optional<double> pitchRad;
    std::optional<double> positionAgeS;
    std::optional<double> attitudeAgeS;
    std::optional<double> positionReceivedMonoS;
    std::optional<double> attitudeReceivedMonoS;
    std::uint64_t restartEpoch{0};
};

enum class SihTruthReject : std::uint8_t {
    None = 0,
    Unavailable = 1,
    Stale = 2,
    SourceTimeUnobserved = 3,
    SourceTimeNotIncreasing = 4,
    Px4RestartLatched = 5,
    InvalidConfig = 6,
};

[[nodiscard]] const char* toString(SihTruthReject reject);

struct SihTruthDecision {
    bool accepted{false};
    SihTruthReject reject{SihTruthReject::Unavailable};
    std::string detail;  ///< 诊断说明（哪个字段/年龄不满足）
    const char* sourceLabel{kSihTruthSourceLabel};
};

class SihTruthGuard {
public:
    explicit SihTruthGuard(SihTruthConfig config = {});

    /// 校验一帧真值样本；只有 accepted=true 的样本才允许打上 kSihTruthSourceLabel 发布/留证。
    /// 任何拒绝都不更新 last source time；PX4 重启闭锁后不再恢复。
    [[nodiscard]] SihTruthDecision evaluate(const SihTruthSample& sample);

    [[nodiscard]] bool latched() const { return latched_; }
    [[nodiscard]] std::optional<std::uint64_t> firstEpoch() const { return firstEpoch_; }
    [[nodiscard]] const SihTruthConfig& config() const { return config_; }

private:
    SihTruthConfig config_;
    std::optional<std::uint64_t> firstEpoch_;
    std::optional<std::pair<double, double>> lastSourceTimes_;
    bool latched_{false};
};

/// 旧 sitl_truth_source 在构造时拒绝非有限 world_origin_ros_m；这里提供独立校验。
[[nodiscard]] Status validateSihTruthConfig(const SihTruthConfig& config);

// ---------------------------------------------------------------------------
// 证据 stage/source 标注策略：禁止在真实硬件环境使用 SIH/SITL 真值或 test-only 证据；
// 真值证据必须显式 test-only 且使用对应环境的真值标签，不能标成 OpenVINS/MAVROS/真实硬件。
// ---------------------------------------------------------------------------

enum class EvidenceStage : std::uint8_t {
    Preflight = 0,
    Startup = 1,
    Sensor = 2,
    Control = 3,
    Mission = 4,
    Shutdown = 5,
};

[[nodiscard]] const char* toString(EvidenceStage stage);

struct EvidenceProvenance {
    Environment environment{Environment::RealHardware};
    EvidenceStage stage{EvidenceStage::Preflight};
    std::string source;  ///< e.g. "TEST_ONLY_SIH_truth" / "openvins" / "mavros"
    bool truthDerived{false};
    bool testOnly{false};
};

[[nodiscard]] Status validateEvidenceProvenance(const EvidenceProvenance& provenance);

}  // namespace boomBirds::sitl
