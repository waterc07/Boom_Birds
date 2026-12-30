#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "config/AlgorithmConfig.hpp"

namespace boomBirds {

struct VelocityCommandResult {
    bool valid{false};
    std::string reason;
    VelocityCommand command;
};

/// 位置误差 → 有界速度参考（PX4 速度环的外环）。
/// 本类不计算姿态/推力，不持有发送权；实际发送只能由 OutputGate 完成。
/// 所有方法由控制线程串行调用；输入时间统一使用 RuntimeTime，不用墙钟计算限速。
class VelocityController {
public:
    explicit VelocityController(config::VelocityControllerConfig config = {});

    /// 在收到新 VIO/导航样本时调用，建立并冻结 VIO 世界系与 PX4 ENU 的水平偏航参考。
    /// 输入要求：位置/速度有限；采样时间严格递增；未武装且静止时才能完成对齐。
    Status observe(const NavigationState& navigation, const VehicleTelemetry& telemetry,
                   RuntimeTime now);

    /// 用当前快照计算一条候选速度指令。不发送；失败时返回 valid=false 与稳定原因码。
    VelocityCommandResult compute(const MissionReference& desired, const NavigationState& navigation,
                                  const VehicleTelemetry& telemetry, RuntimeTime now,
                                  std::uint64_t sessionId, std::uint32_t producerId,
                                  Duration validity);

    void invalidate(const std::string& reason);
    void resetOutput();

    [[nodiscard]] bool alignmentReady() const { return offsetRad_.has_value() && latchedReason_.empty(); }
    [[nodiscard]] const std::string& latchedReason() const { return latchedReason_; }
    [[nodiscard]] std::optional<double> alignmentOffsetRad() const { return offsetRad_; }

private:
    config::VelocityControllerConfig config_;
    std::optional<double> offsetRad_;
    std::optional<double> candidateRad_;
    int alignmentCount_{0};
    std::optional<RuntimeTime> lastNavigationTime_;
    std::optional<std::uint64_t> lastEpoch_;
    std::optional<Vec3> lastPosition_;
    std::string latchedReason_;

    Vec3 outputVelocityMps_{Vec3::Zero()};
    std::optional<RuntimeTime> outputAt_;
    std::uint64_t commandSequence_{0};
};

}  // namespace boomBirds
