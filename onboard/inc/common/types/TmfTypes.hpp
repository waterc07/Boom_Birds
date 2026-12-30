#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "common/types/DataHeader.hpp"

namespace boomBirds {

/// TMF8829 原始数值的声明口径。原始数值与编码一起保存，任何派生距离都不得覆盖原始证据。
enum class TmfEncoding : std::uint8_t {
    SlantMillimeters = 0,  ///< 沿射线斜距，毫米；原始编码为 uint16（0 无回波，65535 无效）。
    AxialMillimeters = 1,  ///< 前轴深度，毫米；原始编码为 uint16。
    AxialMeters = 2,       ///< 前轴深度，米；原始编码为 float。
};

enum class TmfSourceKind : std::uint8_t {
    Unspecified = 0,
    Simulated = 1,
    Replay = 2,
    RosTopic = 3,
    Device = 4,
};

/// 未加业务解释的一帧原始分区数据。首行在上、首列在机体左侧。
/// encodedValues 按声明的 TmfEncoding 保存原始码值；长度必须为 zonesPerSide^2。
/// zoneValidMask 为空表示驱动/来源未提供有效性位；非空时每区 0 为无效、非 0 为有效。
/// noReturnConfirmed 由明确确认“本帧所有 0 值分区均为无回波（无目标）”的来源置 true；
/// 可出现在无命中帧或混合命中帧（命中区为 Target，其余 0 区确认无回波）。来源不得把丢区、
/// 无效码或未确认的 0 置 true，也不得仅凭全零数据推断。
struct TmfRawFrame {
    DataHeader header;
    std::uint8_t zonesPerSide{0};
    TmfEncoding encoding{TmfEncoding::SlantMillimeters};
    TmfSourceKind sourceKind{TmfSourceKind::Unspecified};
    std::vector<float> encodedValues;
    std::vector<std::uint8_t> zoneValidMask;
    bool noReturnConfirmed{false};
    std::string calibrationVersion;
};

/// 业务层使用的分区测距结果。raw 保留原始帧，派生数组不做覆盖。
enum class TmfFrameStatus : std::uint8_t {
    ValidMeasurements = 0,  ///< 至少一个分区存在有效回波。
    ConfirmedNoTarget = 1,  ///< 来源明确确认无目标，且不存在无效回波码/无效掩码污染。
    InvalidMeasurement = 2, ///< 无可信测量且未确认无目标；不得解释为空闲空间。
};

enum class TmfZoneState : std::uint8_t {
    Invalid = 0,
    Target = 1,
    ConfirmedNoTarget = 2,
};

struct TmfObservation {
    DataHeader header;
    std::uint8_t zonesPerSide{0};
    TmfFrameStatus status{TmfFrameStatus::InvalidMeasurement};
    TmfEncoding sourceEncoding{TmfEncoding::SlantMillimeters};
    TmfSourceKind sourceKind{TmfSourceKind::Unspecified};
    std::string calibrationVersion;
    TmfRawFrame raw;
    std::vector<float> axialDepthM;       ///< 前轴深度米；无效分区为 NaN。
    std::vector<TmfZoneState> zoneStates;  ///< 每区独立状态。
    std::uint32_t validZoneCount{0};
    std::uint32_t noTargetZoneCount{0};
    std::uint32_t invalidZoneCount{0};
};

/// 消费侧对“有效测量/已确认无目标/无效测量/无新数据/过期数据”的显式分类。
/// 前三种来自帧本身；NoNewData 表示本控制周期没有新帧但最新帧仍在有效期内；
/// Stale 表示最新帧已超过配置的采样年龄上限。
enum class TmfInputState : std::uint8_t {
    ValidMeasurements = 0,
    ConfirmedNoTarget = 1,
    InvalidMeasurement = 2,
    NoNewData = 3,
    Stale = 4,
};

[[nodiscard]] inline const char* toString(TmfEncoding encoding) {
    switch (encoding) {
        case TmfEncoding::SlantMillimeters: return "slant_mm";
        case TmfEncoding::AxialMillimeters: return "axial_mm";
        case TmfEncoding::AxialMeters: return "axial_m";
    }
    return "unknown";
}

[[nodiscard]] inline const char* toString(TmfFrameStatus status) {
    switch (status) {
        case TmfFrameStatus::ValidMeasurements: return "valid_measurements";
        case TmfFrameStatus::ConfirmedNoTarget: return "confirmed_no_target";
        case TmfFrameStatus::InvalidMeasurement: return "invalid_measurement";
    }
    return "unknown";
}

[[nodiscard]] inline const char* toString(TmfInputState state) {
    switch (state) {
        case TmfInputState::ValidMeasurements: return "valid_measurements";
        case TmfInputState::ConfirmedNoTarget: return "confirmed_no_target";
        case TmfInputState::InvalidMeasurement: return "invalid_measurement";
        case TmfInputState::NoNewData: return "no_new_data";
        case TmfInputState::Stale: return "stale";
    }
    return "unknown";
}

}  // namespace boomBirds
