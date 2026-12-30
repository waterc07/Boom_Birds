#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Status.hpp"
#include "hal/sitl/SitlEnvironment.hpp"

namespace boomBirds::sitl {

// 旧 boom_birds_sim/sih_params.py 的纯逻辑移植：数值由调用方传入，不读配置/不写 PX4。
// 旧实现会通过 px4-param 下发；本迁移仅生成/校验参数列表，真实下发不属于离线 guard，
// 也不得在测试/启动校验中执行（避免未经授权改 PX4 参数）。
inline constexpr const char* kSihOffboardLossActionParam = "COM_OBL_RC_ACT";
inline constexpr const char* kSihOffboardLossTimeoutParam = "COM_OF_LOSS_T";
inline constexpr double kSihOffboardLossTimeoutS = 1.0;
inline constexpr const char* kDefaultSihTakeoffParamName = "MIS_TAKEOFF_ALT";
inline constexpr double kDefaultSihTakeoffAltitudeAglM = 1.5;

/// PX4 COM_OBL_RC_ACT 枚举：4=Land，3=Return。
enum class OffboardLossAction : std::uint8_t {
    Land = 0,
    Rtl = 1,
};

[[nodiscard]] const char* toString(OffboardLossAction action);

struct SihParamAssignment {
    std::string name;
    std::string value;
};

struct SihParamConfig {
    std::string takeoffParamName{kDefaultSihTakeoffParamName};
    double takeoffAltitudeAglM{kDefaultSihTakeoffAltitudeAglM};
    OffboardLossAction offboardLossAction{OffboardLossAction::Land};
};

/// 参数名须为 PX4 风格大写标识符；起飞高度有限且 > 0；offboard 失联动作仅 Land/Rtl。
[[nodiscard]] Status validateSihParamConfig(const SihParamConfig& config);

/// 生成 (MIS_TAKEOFF_ALT, 起飞高度) / (COM_OBL_RC_ACT, 4|3) / (COM_OF_LOSS_T, 1.0)。
/// 失联超时固定为 1.0 s（PX4 本地版本缺省，禁止放大以掩盖控制断流）。
[[nodiscard]] Status buildSihParamAssignments(const SihParamConfig& config,
                                              std::vector<SihParamAssignment>& assignments);

[[nodiscard]] std::string formatSihValue(double value);

// ---------------------------------------------------------------------------
// SIH/SITL 实例与 MAVLink 端口约束（旧 rmuc2027_sih.Vehicle / run_sih_mission 约定）：
// - SIH 允许 instance 0（正式 SIH mission 入口）或 3..8（旧隔离实例；拒绝 1/2 与 >8）；
// - SITL 本轮只验证 instance 0（多实例 Gazebo 未验证，不做静默假设）；
// - PX4_SIM_SPEED_FACTOR 限制在 [0.2, 4.0]；
// - MAVLink 端口固定 local=14540+instance、remote=14580+instance，且只允许本机回环 URL；
//   禁止把 SITL/SIH 连接到非回环地址（防止误连真实设备）。
// ---------------------------------------------------------------------------

inline constexpr double kMinSimSpeedFactor = 0.2;
inline constexpr double kMaxSimSpeedFactor = 4.0;
inline constexpr int kMinRosDomainId = 0;
inline constexpr int kMaxRosDomainId = 232;

struct SihRuntimeEndpoint {
    int localPort{14540};
    int remotePort{14580};
};

[[nodiscard]] Status validateSihInstance(int px4Instance);
[[nodiscard]] Status validateSitlInstance(int px4Instance);
[[nodiscard]] Status validateSimSpeedFactor(double speedFactor);
[[nodiscard]] SihRuntimeEndpoint mavlinkEndpointForInstance(int px4Instance);
[[nodiscard]] std::string defaultFcuUrlForInstance(int px4Instance);

/// 仅接受 `udp://<loopback>:<local>@<loopback>:<remote>`，host ∈ {127.0.0.1, localhost, ::1}；
/// 端口 1..65535。其他协议/主机/格式一律拒绝。
[[nodiscard]] Status validateLoopbackFcuUrl(std::string_view fcuUrl);

struct SitlLaunchConstraints {
    Environment environment{Environment::Sih};  ///< 只允许 Sitl 或 Sih
    int px4Instance{0};
    double speedFactor{1.0};
    int rosDomainId{194};
    std::string fcuUrl;  ///< 空表示按实例推导；非空须为回环且端口与实例一致
    bool truthSourceRequested{false};  ///< 仅 SITL/SIH 可请求；角色由环境策略强制 test-only
};

[[nodiscard]] Status validateSitlLaunchConstraints(const SitlLaunchConstraints& constraints);

}  // namespace boomBirds::sitl
