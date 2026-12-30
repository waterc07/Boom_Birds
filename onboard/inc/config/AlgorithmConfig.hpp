#pragma once

#include <cstdint>

#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"

namespace boomBirds::config {

/// 速度导引参数；字段命名内部 lowerCamelCase，物理含义与旧 velocity_hardware.yaml 一致。
struct VelocityControllerConfig {
    Vec3 kp{Vec3{2.0, 2.0, 2.0}};
    Vec3 kv{Vec3{1.0, 1.0, 1.0}};
    double maxVelocityMps{2.0};
    double maxCommandVelocityMps{0.3};
    double maxAccelerationMps2{0.3};
    double maxPositionErrorM{1.0};
    double maxFeedbackVelocityErrorMps{0.3};
    double maxTiltRad{0.3490658504};
    int alignmentSamples{10};
    double alignmentToleranceRad{0.0872664626};
    double alignmentTiltRad{0.1745329252};
    double resetPositionMarginM{0.2};
    double alignmentStableSpeedMps{0.15};
    bool accelerationFeedforward{false};
    double maxStepGapS{0.5};
    double initialStepS{0.02};
};

/// 前向 TMF8829 走廊安全检查参数。仅描述几何与制动距离，不包含规划器或任务逻辑。
struct ForwardGuardConfig {
    bool enabled{true};
    bool stopOnInvalidTmf{true};
    bool stopOnStaleTmf{true};
    /// ValidMeasurements 帧的有效区占比下限（有效目标 + 确认无目标分区 / 全部分区）。
    /// 低于该值时 ForwardGuard 返回 InvalidData（无效/未知不得隐式当作空闲）。
    double minimumValidZoneRatio{0.25};
    double verticalHalfHeightM{0.165};
    double laneHalfWidthM{0.14};
    double dockingHalfWidthM{0.116};
    double dockingRadiusM{1.35};
    double dockingSpeedThresholdMps{0.8};
    double laneWidthSlope{0.05};
    double laneWidthSpeedSpanMps{1.4};
    double minSpeedForDynamicLaneMps{0.35};
    double reactionTimeS{0.2};
    /// Guard 停机距离假设的制动减速度；必须 <= VelocityController 实际可达的 maxAccelerationMps2
    /// （ConfigLoader 启动期强制），否则高速时停止距离过于乐观（F-17）。
    double brakingDecelerationMps2{0.3};
    double stopMarginM{0.15};
    double minLaneLengthM{0.28};
};

struct FlightTimingConfig {
    Duration controlPeriod{milliseconds(20)};  ///< 初始目标 50 Hz，不代表实测频率。
    Duration backgroundPeriod{seconds(1.0)};
    Duration telemetryTimeout{milliseconds(150)};
    Duration navigationTimeout{milliseconds(150)};
    Duration tmfFreshness{milliseconds(200)};
    Duration telemetryStall{milliseconds(150)};
    /// real_hardware 连续缺失有效 PX4 速度估计的容忍上限；超过后 fail-closed 闭锁（F-04/R5-01）。
    /// 短时缺失仍按未就绪保持（不误杀瞬断）；仅 real_hardware 生效。
    Duration velocityFeedbackTimeout{seconds(3.0)};
    Duration commandValidity{milliseconds(100)};
    Duration minPrestream{seconds(2.0)};
    Duration startupTimeout{seconds(10.0)};
    Duration shutdownTimeout{seconds(3.0)};
};

/// 导航避障监督（旧 rmuc2027_avoid.py 的运行时接入）。
/// 仅当显式 enabled 时 FlightRuntime 才构造 EchoProjector/ObstacleMap/AvoidanceSupervisor；
/// 默认关闭（外部 EGO Detour 规划器与旧 CAD 静态表面尚未接入，real_hardware 不应隐式启用）。
struct AvoidanceRuntimeConfig {
    bool enabled{false};
};

struct AlgorithmConfig {
    VelocityControllerConfig velocity;
    ForwardGuardConfig guard;
    FlightTimingConfig timing;
    AvoidanceRuntimeConfig avoidance;
};

}  // namespace boomBirds::config
