#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "config/ProjectConfig.hpp"
#include "hal/interface/IPlatform.hpp"

namespace boomBirds {

/// 平台/运行时 profile 的加载与校验错误。消息包含出错文件与键路径，绝不静默回退默认值。
class PlatformProfileError : public std::runtime_error {
public:
    explicit PlatformProfileError(const std::string& message) : std::runtime_error(message) {}
};

/// 平台 profile（onboard/config/platform/platforms/<name>.yaml）。
/// 仅声明目标后端类型、所需能力与部署依赖；真实可用性以只读探针 PlatformInfo 为准，不得在此伪造。
struct PlatformProfile {
    config::Platform platform{config::Platform::LinuxX86_64};
    std::string name;
    std::string role;        ///< development_simulation | onboard_target
    std::string targetArch;  ///< x86_64 | aarch64
    std::string description;
    std::string cameraBackend;     ///< 目标声明：v4l2 | unavailable
    std::string inferenceBackend;  ///< 目标声明：none | rknn_unavailable
    std::vector<std::string> requiredForHardware;  ///< 当前仅 camera；探针必须证实，否则 runtimeReady=false
    std::vector<std::string> optionalUnverified;   ///< 当前仅 rknn_sdk / rga；缺失只报告，不宣称可用
    std::string os;
    std::string toolchain;
    std::vector<std::string> buildPackages;
    std::vector<std::string> rosPackages;
    std::vector<std::string> runtimePackages;
    std::filesystem::path sourcePath;
};

/// 静态平台 profile 与运行时只读探针的合并结果；只有这里能说明当前环境是否就绪。
struct PlatformResolution {
    PlatformProfile profile;
    PlatformInfo probe;
    Status runtimeStatus;
    /// 平台身份校验通过且 requiredForHardware 均被探针证实；不代表真实输出已授权。
    bool runtimeReady{false};
    /// 探针与声明差异、缺失的可选能力、运行时校验失败原因；空表示无差异。
    std::vector<std::string> diagnostics;
};

/// 读取 platforms/<platformName>.yaml；非法平台枚举、缺文件、字段错配、未知键均抛 PlatformProfileError。
[[nodiscard]] PlatformProfile loadPlatformProfile(const std::filesystem::path& platformConfigDir,
                                                  config::Platform platform);

/// 合并静态 profile 与调用方提供的探针结果（不访问设备；用于测试/上层复用探针）。
[[nodiscard]] PlatformResolution resolvePlatformProfile(const std::filesystem::path& platformConfigDir,
                                                        config::Platform targetPlatform,
                                                        const PlatformInfo& probe,
                                                        const Status& runtimeStatus);

/// 使用编译期平台 config::kPlatform 与 PlatformFactory 只读探针解析当前平台；不打开设备、不加载库。
[[nodiscard]] PlatformResolution resolveCurrentPlatformProfile(const std::filesystem::path& platformConfigDir);

/// 机体 profile（旧 flight/config/airframes/{175g,340g}.json）。
/// kind=sih_cad 时提供 model+sih_clearance_m；kind=legacy_sih_linear 时提供 mass/thrust/torque_ratio。
struct AirframeProfile {
    std::string name;
    std::string status;  ///< current | legacy_simulation_only
    std::string kind;    ///< sih_cad | legacy_sih_linear
    std::string assets;  ///< 旧运行目录引用；本模块只校验非空，不解析/不打开
    std::optional<std::string> model;
    std::optional<double> sihClearanceM;
    std::optional<double> massKg;
    std::optional<double> thrustN;
    std::optional<double> torqueRatio;
    std::filesystem::path sourcePath;
};

/// 按名称读取 airframes/<name>.yaml（340g 仅仿真复跑可显式加载）。
[[nodiscard]] AirframeProfile loadAirframeProfile(const std::filesystem::path& platformConfigDir, std::string_view name);

/// 通过 airframes/index.yaml 将 BB_VEHICLE_ID 映射到机体；未配置的飞机编号明确拒绝。
[[nodiscard]] AirframeProfile loadAirframeProfileForVehicle(const std::filesystem::path& platformConfigDir,
                                                            std::uint32_t vehicleId);

/// 使用编译期 config::kVehicleId 选择当前机体。
[[nodiscard]] AirframeProfile loadCurrentAirframeProfile(const std::filesystem::path& platformConfigDir);

/// 仿真传感器误差 profile（旧 flight/config/sensors/simulation.json 与 SensorErrors.configured() 语义）。
struct SensorSimulationProfile {
    std::string name;             ///< simulation
    std::string selectedProfile;  ///< baseline | nominal | stress
    std::uint32_t seed{0};
    double factor{0.0};           ///< factors[selectedProfile]；0 表示不施加误差
    std::map<std::string, double> factors;
    double scaleSigma{0.0};
    double flowBiasRadS{0.0};
    double flowSigmaRadS{0.0};
    std::array<double, 2> imuBias{};   ///< 角速度/线加速度偏置（旧两行）
    std::array<double, 2> imuDrift{};  ///< 角速度/线加速度动态漂移
    double correlationS{0.0};
    std::filesystem::path sourcePath;
};

/// 选择优先级：显式参数 > 环境变量 BB_SENSOR_PROFILE / BB_SENSOR_SEED > YAML 默认值；非法值明确拒绝。
[[nodiscard]] SensorSimulationProfile loadSensorSimulationProfile(
    const std::filesystem::path& platformConfigDir,
    std::string_view profileOverride = {},
    std::optional<std::uint32_t> seedOverride = std::nullopt);

/// 闭区间上下界（旧 flat 任务 number(v, lo, hi) 语义）。
struct RangeBounds {
    double minValue{0.0};
    double maxValue{0.0};
};

/// 场地 profile（旧 flight/config/environments/{27uc,flat}.json）。
struct EnvironmentProfile {
    std::string name;
    std::string kind;  ///< arena | flat
    std::optional<std::array<double, 3>> homeEnuM;  ///< 仅 arena：蓝方 P01 静置质心 ENU（米）
    std::optional<double> minAglM;                  ///< 仅 arena：最低离地高度（米）
    std::optional<RangeBounds> xM;                  ///< 以下仅 flat
    std::optional<RangeBounds> yM;
    std::optional<RangeBounds> heightM;
    std::optional<RangeBounds> speedMps;
    std::optional<RangeBounds> holdS;
    std::optional<RangeBounds> yawDeg;
    std::filesystem::path sourcePath;
};

/// 读取 environments/<name>.yaml；场地必须显式选择（旧实现没有默认场地），未知/缺文件明确拒绝。
[[nodiscard]] EnvironmentProfile loadEnvironmentProfile(const std::filesystem::path& platformConfigDir,
                                                        std::string_view name);

/// 算力 profile 分组：vision 对应 attitude_hardware 的 compute_profile，tag 对应 tag_compute_profile。
enum class ComputeProfileGroup : std::uint8_t {
    Vision = 0,
    Tag = 1,
};

enum class ComputeValueKind : std::uint8_t {
    Boolean = 0,
    Integer = 1,
    Number = 2,
};

/// 强类型覆盖值；kind 由加载器按旧 OpenVINS/视觉参数表校验决定。
struct ComputeValue {
    ComputeValueKind kind{ComputeValueKind::Number};
    bool booleanValue{false};
    std::int64_t integerValue{0};
    double numberValue{0.0};
};

/// 算力 profile：旧 compute_profile.py / tagComputeProfile 的参数覆盖表；当前 C++ 栈尚无 OpenVINS 消费者。
struct ComputeProfile {
    std::string name;
    ComputeProfileGroup group{ComputeProfileGroup::Vision};
    bool requireMonoConfig{false};                   ///< 仅 vision：mono_budget 要求单目输入
    double sourceRateLimitedTrackFrequency{0.0};     ///< 源端限频时 track_frequency 覆盖（旧为 0.0）
    std::map<std::string, ComputeValue> vio;
    std::map<std::string, ComputeValue> stereo;
    std::map<std::string, ComputeValue> depth;
    std::map<std::string, ComputeValue> downward;
    std::filesystem::path sourcePath;
};

/// 读取 compute/profiles.yaml 并选择指定分组档位；name 为空时使用该分组默认值，未知档位明确拒绝。
[[nodiscard]] ComputeProfile loadComputeProfile(const std::filesystem::path& platformConfigDir,
                                                ComputeProfileGroup group,
                                                std::string_view name = {});

/// 实机启动准入 profile（旧 boom_birds_bringup/hardware_profile.py 的平台级准入子集）。
struct HardwareAdmissionProfile {
    std::string name;
    bool allowEmptyFcuUrl{false};
    bool rejectLoopbackUdp{true};
    bool requireExistingFiles{true};
    std::vector<std::string> rejectPathMarkers;
    bool requireExtrinsicsOrigin{true};
    std::vector<std::string> rejectExtrinsicsSourceMarkers;
    std::vector<std::string> allowFlightTrialFor;  ///< companion_attitude | px4_velocity
    std::filesystem::path sourcePath;
};

/// 调用方提供的实机准入输入；files 的 label/path 对应旧 calibration/extrinsics/vio/attitude 文件角色。
struct HardwareFileDescriptor {
    std::string label;
    std::filesystem::path path;
};

struct HardwareAdmissionRequest {
    std::string fcuUrl;
    bool live{false};
    std::string controlMode{"companion_attitude"};  ///< companion_attitude | px4_velocity
    bool hardwareVerified{false};
    std::string verificationEvidence;
    bool flightTrialAuthorized{false};
    std::string extrinsicsSource;
    bool hasExtrinsicsOrigin{false};  ///< 旧语义：外参文件包含 T_I_B
    std::vector<HardwareFileDescriptor> files;
};

/// 准入校验通过后的结果；hardwareVerified 仅当 hardware_verified 为 true 且 evidence 非空。
struct HardwareAdmissionResult {
    bool hardwareVerified{false};
    bool flightTrialAuthorized{false};
    std::string extrinsicsSource;
    std::vector<std::filesystem::path> checkedFiles;
};

/// 读取 hardware/admission.yaml。
[[nodiscard]] HardwareAdmissionProfile loadHardwareAdmissionProfile(const std::filesystem::path& platformConfigDir);

/// 按旧 hardware_profile.validateProfile 的平台级规则校验；失败抛 PlatformProfileError。
/// 不访问设备、不写 PX4 参数；只读文件存在性/路径字符串。
[[nodiscard]] HardwareAdmissionResult validateHardwareAdmission(const HardwareAdmissionProfile& profile,
                                                               const HardwareAdmissionRequest& request);

}  // namespace boomBirds
