#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace boomBirds::legacy {

/// 旧 telemetry_budget.py 的纯离线迁移：MAVROS 请求档位与 UART 下行容量核算。
/// 不请求/不配置任何 MAVLink 流，不访问设备；结果永远只是 BUDGET_OK_UNVERIFIED / BUDGET_INSUFFICIENT。
using TelemetryIntervals = std::map<int, double>;  ///< message_id -> 请求周期（微秒）
using TelemetryPayloadSizes = std::map<int, int>;  ///< message_id -> MAVLink v2 载荷字节数（由调用方/方言提供）

struct TelemetryStream {
    int messageId{0};
    double requestedHz{0.0};
    int maxFrameBytes{0};
    double bytesPerSecond{0.0};
};

struct TelemetryUplinkReport {
    double requiredMaxBytesPerSecond{0.0};
    double usableBytesPerSecond{0.0};
    std::vector<TelemetryStream> streams;
};

struct TelemetryBudgetReport {
    std::string status;  ///< BUDGET_OK_UNVERIFIED / BUDGET_INSUFFICIENT
    double baud{0.0};
    double mavRateBytesPerSecond{0.0};  ///< 旧 mav_rate_bytes_s（MAV_X_RATE 额度，bytes/s）
    bool signedFrames{false};
    double reserve{0.0};
    double requiredMaxBytesPerSecond{0.0};
    double usableBytesPerSecond{0.0};
    std::vector<TelemetryStream> streams;
    std::optional<TelemetryUplinkReport> uplink;  ///< 仅 px4_velocity 有上行核算
    std::string limitations;
};

/// 旧 observationIntervals：controlMode 仅识别 companion_attitude / px4_velocity；其他字符串按旧 else 分支。
[[nodiscard]] TelemetryIntervals observationIntervals(const std::string& controlMode = "companion_attitude",
                                                      bool sih = false, bool platform = false,
                                                      bool ekf = false);

/// 旧 budgetReport：按 8N1（10 bit/byte）与 MAV_X_RATE 的较小者计算可用下行；
/// reserve 必须位于 [0,1)；baud/mavRate 必须为正有限数；payloadSizes 缺少所需 message_id 时抛 invalid_argument。
/// 与旧代码一致：该函数不验证实际帧、不验证其他流、不验证源时间戳——OK 也只代表 UNVERIFIED。
[[nodiscard]] TelemetryBudgetReport budgetReport(double baud, double mavRateBytesPerSecond,
                                                 const TelemetryPayloadSizes& payloadSizes,
                                                 bool platform = false, bool signedFrames = false,
                                                 double reserve = 0.2,
                                                 const std::string& controlMode = "companion_attitude");

}  // namespace boomBirds::legacy
