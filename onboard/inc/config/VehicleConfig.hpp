#pragma once

#include <cstdint>

#include "config/ProjectConfig.hpp"

namespace boomBirds::config {

/// 单机差异参数统一在本文件按 BB_VEHICLE_ID 选择；公共参数只维护一份。
/// 当前项目只有 1 号机，且没有完成实机称重与传感器标定，因此这里只放已确认的
/// 设计包络，不填任何未经测量的质量、推力或外参。标定由运行时 calibration 文件提供。
struct VehicleParameters {
    std::uint32_t vehicleId;
    const char* name;
    double designEnvelopeM;  ///< 设计包络上限（CURRENT BASELINE 118–120 mm，取 120 mm 保守值）。
};

#if BB_VEHICLE_ID == 1
inline constexpr VehicleParameters kVehicle{1, "BoomBirds-01", 0.120};
#elif BB_VEHICLE_ID == 2
#error "BB_VEHICLE_ID=2 has no measured vehicle parameters; add verified data in VehicleConfig.hpp before use"
#else
#error "Invalid BB_VEHICLE_ID: only vehicle 1 has verified parameters in VehicleConfig.hpp"
#endif

static_assert(kVehicle.vehicleId == kVehicleId);

}  // namespace boomBirds::config
