#pragma once

#include <cstdint>
#include <string>

#include "common/types/DataHeader.hpp"
#include "common/types/Geometry.hpp"

namespace boomBirds {

enum class FrameId : std::uint8_t {
    WorldEnu = 0,      ///< 场地/世界系，x 东、y 北、z 上。
    BodyFlu = 1,       ///< 机体系，x 前、y 左、z 上。
    BodyFrd = 2,       ///< PX4 机体系，x 前、y 右、z 下。
    Px4LocalNed = 3,   ///< PX4 局部 NED，x 北、y 东、z 下。
};

/// 飞控回读与 IMU 遥测。attitudeBodyFluToWorldEnu 为机体 FLU 到场地 ENU 的旋转。
/// header.sampleTime 使用飞控采样时间映射后的业务时域；不得用串口收包时刻替代。
struct VehicleTelemetry {
    DataHeader header;
    Quaternion attitudeBodyFluToWorldEnu{Quaternion::Identity()};
    bool linkConnected{false};
    bool armed{false};
    bool offboard{false};
    bool landedKnown{false};
    bool landed{false};
    bool px4VelocityEstimateValid{false};
    /// PX4 局部速度估计（NED，m/s）。仅当 px4VelocityEstimateValid 为真且向量有限时可用于
    /// VIO↔PX4 速度一致性门（旧 _velocityReady）；来源不提供时保持 false/零，不伪造读数。
    Vec3 px4VelocityNedMps{Vec3::Zero()};
    std::uint64_t px4RestartEpoch{0};
    std::uint64_t frameResetEpoch{0};
};

/// 外部/内部估计器输出的导航状态，世界坐标为场地 ENU。速度与位置均不得混入 NED。
struct NavigationState {
    DataHeader header;
    Vec3 positionEnuM{Vec3::Zero()};
    Vec3 velocityEnuMps{Vec3::Zero()};
    Quaternion attitudeBodyFluToWorldEnu{Quaternion::Identity()};
    double yawEnuRad{0.0};
    std::uint64_t frameResetEpoch{0};
};

/// 任务层给出的位置/速度/加速度/航向参考。位置为 ENU 米，速度 m/s，加速度 m/s²。
struct MissionReference {
    DataHeader header;
    Vec3 targetPositionEnuM{Vec3::Zero()};
    Vec3 targetVelocityEnuMps{Vec3::Zero()};
    Vec3 targetAccelerationEnuMps2{Vec3::Zero()};
    double yawEnuRad{0.0};
    double yawRateRadps{0.0};
    bool yawRequired{true};
    double maxCommandSpeedMps{0.0};  ///< 任务级速度上限；0 表示沿用控制器配置上限。
    bool docking{false};  ///< 库位/返航降落阶段（目标=home）；仅此时允许库位窄走廊。
};

enum class CommandPurpose : std::uint8_t {
    Prestream = 0,  ///< 解锁/Offboard 前的零速度预发送。
    Flight = 1,     ///< 会话执行期间的飞行指令。
};

[[nodiscard]] inline const char* toString(CommandPurpose purpose) {
    switch (purpose) {
        case CommandPurpose::Prestream: return "prestream";
        case CommandPurpose::Flight: return "flight";
    }
    return "unknown";
}

/// 速度控制出口的候选指令。唯一发送权由 OutputGate 持有，本类型只表达候选。
struct VelocityCommand {
    DataHeader header;
    Vec3 velocityEnuMps{Vec3::Zero()};
    Vec3 accelerationEnuMps2{Vec3::Zero()};
    double yawEnuRad{0.0};
    double yawRateRadps{0.0};
    RuntimeTime validUntil{};
    std::uint32_t producerId{0};
    bool yawRequired{true};
    CommandPurpose purpose{CommandPurpose::Flight};  ///< 预发送或飞行；OutputGate 据此校验。
    double vioToPx4YawOffsetRad{0.0};  ///< 该指令所用的 VIO世界->PX4 ENU 冻结偏航偏置；prestream 用 0。
};

}  // namespace boomBirds
