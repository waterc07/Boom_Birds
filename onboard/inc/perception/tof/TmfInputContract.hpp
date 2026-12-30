#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/SensorConfig.hpp"

namespace boomBirds {

/// 真实 TMF ROS 输入的纯逻辑契约层（不依赖 rclcpp，可单测）：
/// - 旧 `16UC1` 图像契约：保持旧 `/boom_birds/tmf_slant_mm` 语义（斜距 mm；无逐区掩码；
///   noReturnConfirmed=false；calibrationVersion 为空；不做量程/掩码推断）；
/// - 增强 `tmf8829_v1` 原子包：三编码、逐区有效位、显式 noReturnConfirmed、量程、序号、标定版本；
/// - 逐源时序门：拒绝重复/回退 sampleTime 与 sequence、旧 epoch、无效 header。
/// 真实驱动/MCU 协议尚未确认；本文件只定义并校验软件契约，不冒充已上机验证。
/// 实现为 header-only inline：既供非 ROS 单测，也供 bb_hal_ros2 独立编译（不新增 bb_hal_ros2→bb_perception
/// 链接依赖，因此无需修改 CMake）。

/// 由 ROS 桥在回调中按业务时钟构造的时间/来源上下文。packet 本身不携带业务 epoch。
struct TmfWireContext {
    RuntimeTime sampleTime{};
    RuntimeTime receiveTime{};
    std::uint64_t epoch{0};      ///< 业务时钟 epoch（IClock::epoch）
    std::uint64_t sessionId{0};
    std::uint32_t sourceId{0};
};

/// 拒绝分类：供桥计数/日志与单测区分“格式不支持”“包损坏/越界/缺区”“时序重复/回退/旧 epoch”。
enum class TmfContractReject : std::uint8_t {
    None = 0,
    UnsupportedFormat = 1,     ///< Image encoding/尺寸/字节序/行跨度不支持
    InvalidPacket = 2,         ///< 包结构/长度/magic/version/编码/量程/非有限/越界/缺区/缺序号
    DuplicateOrRollback = 3,   ///< 同 epoch 内重复或回退的 sequence/sampleTime
    StaleEpoch = 4,            ///< frame.header.epoch 与当前业务 epoch 不一致（旧 epoch）
    InvalidHeader = 5,         ///< header.valid=false
};

struct TmfContractResult {
    bool accepted{false};
    TmfContractReject reject{TmfContractReject::None};
    std::string reason;  ///< 稳定机器标识；accepted 时为空
    TmfRawFrame frame;   ///< 仅 accepted 时有效
};

/// 逐源时序门（每个输入源一个实例；旧 16UC1 与增强包分别使用）。
/// 规则：header.valid 必须为真；header.epoch 必须等于 currentEpoch（旧 epoch 拒收）；
/// sequence 必须 >0 且在同一个 epoch 内严格递增；sampleTime 必须严格递增。
/// currentEpoch 变化后（新 epoch）首帧重置基准；旧 epoch 帧不得重置或推进基准。
class TmfInputGate {
public:
    struct Decision {
        bool accepted{false};
        TmfContractReject reject{TmfContractReject::None};
        std::string reason;
    };

    [[nodiscard]] Decision accept(const TmfRawFrame& frame, std::uint64_t currentEpoch);
    void reset();

private:
    std::optional<std::uint64_t> lastEpoch_;
    std::optional<RuntimeTime> lastSampleTime_;
    std::optional<std::uint64_t> lastSequence_;
};

namespace tmfContractDetail {

inline constexpr std::size_t kV1FixedHeaderBytes = 22;
inline constexpr std::size_t kV1MaxCalibrationVersionBytes = 128;
inline constexpr std::uint32_t kV1MaxRangeMm = 20'000;  // ConfigLoader max_slant_range_m <= 20 m
inline constexpr std::uint8_t kV1Version = 1;
inline constexpr std::uint8_t kV1FlagNoReturnConfirmed = 0x01;
inline constexpr std::array<std::uint8_t, 4> kV1Magic{'T', 'M', 'F', '1'};
/// 量程比较容差：0.001 mm = 1e-6 m，覆盖 float32 轴向米值与轴向因子换算舍入。
inline constexpr double kRangeToleranceMm = 1.0e-3;

inline TmfContractResult rejected(TmfContractReject reject, std::string reason) {
    TmfContractResult result;
    result.accepted = false;
    result.reject = reject;
    result.reason = std::move(reason);
    return result;
}

inline std::uint16_t readLittleEndianU16(const std::uint8_t* data) {
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8U));
}

inline std::uint32_t readLittleEndianU32(const std::uint8_t* data) {
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) | (static_cast<std::uint32_t>(data[3]) << 24U);
}

inline std::uint64_t readLittleEndianU64(const std::uint8_t* data) {
    std::uint64_t value = 0;
    for (std::size_t byte = 0; byte < 8; ++byte) {
        value |= static_cast<std::uint64_t>(data[byte]) << (8U * byte);
    }
    return value;
}

inline float readLittleEndianF32(const std::uint8_t* data) {
    const std::uint32_t bits = readLittleEndianU32(data);
    float value = 0.0F;
    static_assert(sizeof(value) == sizeof(bits), "float32 contract requires 32-bit float");
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

/// 与 Tmf8829Geometry 相同的 FOV/射线公式，只返回斜距→前轴深度的轴向因子。
/// 契约层 header-only 以避免 hal/ros2 反向依赖 bb_perception；TmfContractTest 以几何结果交叉核对。
inline std::vector<double> axialFactors(const config::TmfConfig& config, std::uint8_t zonesPerSide) {
    const double tanHalfDiagonal = std::tan(0.5 * config.fovDiagonalDeg * (kPi / 180.0));
    const double aspect = config.aspectRatio;
    const double scale = tanHalfDiagonal / std::sqrt(1.0 + aspect * aspect);
    const double tanHalfHorizontal = aspect * scale;
    const double tanHalfVertical = scale;
    const std::size_t n = static_cast<std::size_t>(zonesPerSide);
    std::vector<double> factors;
    factors.reserve(n * n);
    for (std::size_t row = 0; row < n; ++row) {
        const double gridRow =
            (static_cast<double>(n - 1) - 2.0 * static_cast<double>(row)) / static_cast<double>(n);
        for (std::size_t col = 0; col < n; ++col) {
            const double gridCol =
                (static_cast<double>(n - 1) - 2.0 * static_cast<double>(col)) / static_cast<double>(n);
            const double y = gridCol * tanHalfHorizontal;
            const double z = gridRow * tanHalfVertical;
            factors.push_back(1.0 / std::sqrt(1.0 + y * y + z * z));
        }
    }
    return factors;
}

}  // namespace tmfContractDetail

/// 旧真实输入契约：sensor_msgs/Image 16UC1 小端，16×16/32×32 方形，行跨度 0 或 >= width*2。
/// 保持原码值（uint16 -> float，不换算单位、不解释 0/65535）；zoneValidMask 为空、
/// noReturnConfirmed=false、calibrationVersion 为空、encoding=SlantMillimeters、sourceKind=RosTopic。
/// sequence 由桥按回调递增计数给出（被丢弃/拒绝的回调也消耗序号）。
/// 不做量程过滤与逐区推断：旧发布端没有这些字段，任何推断都会伪造证据。
inline TmfContractResult decodeTmfLegacyImage16(const std::uint8_t* data, std::size_t size,
                                                std::uint32_t width, std::uint32_t height,
                                                std::uint32_t step, std::uint8_t isBigEndian,
                                                const std::string& imageEncoding,
                                                const TmfWireContext& context, std::uint64_t sequence) {
    using namespace tmfContractDetail;
    if (imageEncoding != "16UC1") {
        return rejected(TmfContractReject::UnsupportedFormat, "unsupported_image_encoding");
    }
    if (width != height || (width != 16U && width != 32U)) {
        return rejected(TmfContractReject::UnsupportedFormat, "invalid_image_dimensions");
    }
    if (isBigEndian != 0U) {
        return rejected(TmfContractReject::UnsupportedFormat, "big_endian_unsupported");
    }
    if (sequence == 0U) {
        return rejected(TmfContractReject::InvalidPacket, "missing_sequence");
    }
    const std::size_t rowBytes = static_cast<std::size_t>(width) * 2U;
    std::size_t stride = rowBytes;
    if (step != 0U) {
        if (static_cast<std::size_t>(step) < rowBytes) {
            return rejected(TmfContractReject::UnsupportedFormat, "invalid_step");
        }
        stride = static_cast<std::size_t>(step);
    }
    const std::size_t requiredBytes =
        (static_cast<std::size_t>(height) - 1U) * stride + rowBytes;
    if (data == nullptr || size < requiredBytes) {
        return rejected(TmfContractReject::InvalidPacket, "truncated_image");
    }

    TmfRawFrame frame;
    frame.header.sampleTime = context.sampleTime;
    frame.header.receiveTime = context.receiveTime;
    frame.header.publishTime = context.receiveTime;
    frame.header.sequence = sequence;
    frame.header.sourceId = context.sourceId;
    frame.header.epoch = context.epoch;
    frame.header.sessionId = context.sessionId;
    frame.header.valid = true;
    frame.zonesPerSide = static_cast<std::uint8_t>(width);
    frame.encoding = TmfEncoding::SlantMillimeters;
    frame.sourceKind = TmfSourceKind::RosTopic;
    frame.zoneValidMask.clear();
    frame.noReturnConfirmed = false;
    frame.calibrationVersion.clear();

    const std::size_t zoneCount = static_cast<std::size_t>(width) * height;
    frame.encodedValues.resize(zoneCount);
    for (std::uint32_t row = 0; row < height; ++row) {
        const std::uint8_t* rowData = data + static_cast<std::size_t>(row) * stride;
        for (std::uint32_t col = 0; col < width; ++col) {
            // 旧契约：Image 为 16UC1 小端；显式按小端拼出 uint16 码值，不换算单位、不解释 0/65535。
            const std::uint16_t raw = readLittleEndianU16(rowData + static_cast<std::size_t>(col) * 2U);
            frame.encodedValues[static_cast<std::size_t>(row) * width + col] = static_cast<float>(raw);
        }
    }

    TmfContractResult result;
    result.accepted = true;
    result.frame = std::move(frame);
    return result;
}

/// 增强真实契约 v1（原子包，sensor_msgs/Image encoding="tmf8829_v1"，width=height=zones）：
/// data 为小端 TMF1 包，布局见 onboard/hal/ros2/TMF_INPUT_CONTRACT.md：
///   magic[4]="TMF1"; version u8=1; encoding u8(0=slant_mm,1=axial_mm,2=axial_m);
///   zonesPerSide u8(16/32); flags u8(bit0=noReturnConfirmed, 其余必须 0);
///   rangeMm u32(最大斜距 mm，1..20000 且不超过 config 对应模式量程); sourceSequence u64(>0);
///   calibrationVersionLength u16(<=128); calibrationVersion bytes;
///   encodedValues（mm 编码 u16×N²；axial_m 为 f32×N²）; zoneValidMask（u8×N²，0 无效/未知，非 0 有效）。
/// 校验：精确长度、magic/version/编码/分区/保留位/量程/序号/标定长度；所有值必须有限且非负；
/// mask 有效区（除 0 无回波与 65535 mm 无效哨兵）按几何轴向因子反算斜距并限制在 rangeMm 内；
/// 缺区、越界、非有限、范围不符一律整帧拒绝。Image.step 不参与解析（data 即完整原子包）。
inline TmfContractResult decodeTmfImageV1(const std::uint8_t* data, std::size_t size,
                                          std::uint32_t width, std::uint32_t height,
                                          std::uint32_t /*step*/, std::uint8_t isBigEndian,
                                          const std::string& imageEncoding,
                                          const TmfWireContext& context,
                                          const config::TmfConfig& config) {
    using namespace tmfContractDetail;
    if (imageEncoding != "tmf8829_v1") {
        return rejected(TmfContractReject::UnsupportedFormat, "unsupported_image_encoding");
    }
    if (width != height || (width != 16U && width != 32U)) {
        return rejected(TmfContractReject::UnsupportedFormat, "invalid_image_dimensions");
    }
    if (isBigEndian != 0U) {
        return rejected(TmfContractReject::UnsupportedFormat, "big_endian_unsupported");
    }
    if (data == nullptr || size < kV1FixedHeaderBytes) {
        return rejected(TmfContractReject::InvalidPacket, "truncated_packet");
    }
    for (std::size_t i = 0; i < kV1Magic.size(); ++i) {
        if (data[i] != kV1Magic[i]) {
            return rejected(TmfContractReject::InvalidPacket, "bad_magic");
        }
    }
    if (data[4] != kV1Version) {
        return rejected(TmfContractReject::InvalidPacket, "unsupported_packet_version");
    }
    const std::uint8_t encodingByte = data[5];
    if (encodingByte > static_cast<std::uint8_t>(TmfEncoding::AxialMeters)) {
        return rejected(TmfContractReject::InvalidPacket, "unsupported_encoding");
    }
    const TmfEncoding encoding = static_cast<TmfEncoding>(encodingByte);
    const bool millimeterEncoding =
        encoding == TmfEncoding::SlantMillimeters || encoding == TmfEncoding::AxialMillimeters;
    const std::uint8_t zonesPerSide = data[6];
    if (zonesPerSide != 16U && zonesPerSide != 32U) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_zones");
    }
    if (zonesPerSide != width) {
        return rejected(TmfContractReject::InvalidPacket, "zones_mismatch");
    }
    const std::uint8_t flags = data[7];
    if ((flags & static_cast<std::uint8_t>(~kV1FlagNoReturnConfirmed)) != 0U) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_flags");
    }
    const bool noReturnConfirmed = (flags & kV1FlagNoReturnConfirmed) != 0U;
    const std::uint32_t rangeMm = readLittleEndianU32(data + 8);
    if (rangeMm == 0U || rangeMm > kV1MaxRangeMm) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_range");
    }
    const std::uint64_t sourceSequence = readLittleEndianU64(data + 12);
    if (sourceSequence == 0U) {
        return rejected(TmfContractReject::InvalidPacket, "missing_sequence");
    }
    const std::size_t calibrationLength = readLittleEndianU16(data + 20);
    if (calibrationLength > kV1MaxCalibrationVersionBytes) {
        return rejected(TmfContractReject::InvalidPacket, "calibration_version_too_long");
    }
    if (size < kV1FixedHeaderBytes + calibrationLength) {
        return rejected(TmfContractReject::InvalidPacket, "truncated_packet");
    }

    const std::size_t zoneCount = static_cast<std::size_t>(zonesPerSide) * zonesPerSide;
    const std::size_t valueBytesPerZone = millimeterEncoding ? 2U : 4U;
    const std::size_t valueOffset = kV1FixedHeaderBytes + calibrationLength;
    const std::size_t valueBytes = zoneCount * valueBytesPerZone;
    const std::size_t maskOffset = valueOffset + valueBytes;
    const std::size_t expectedBytes = maskOffset + zoneCount;
    if (size < expectedBytes) {
        return rejected(TmfContractReject::InvalidPacket, "truncated_packet");
    }
    if (size > expectedBytes) {
        return rejected(TmfContractReject::InvalidPacket, "trailing_bytes");
    }

    const double configuredMaxRangeM =
        zonesPerSide == 16U ? config.maxSlantRange16M : config.maxSlantRangeM;
    if (!std::isfinite(configuredMaxRangeM) || !(configuredMaxRangeM > 0.0)) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_tmf_config");
    }
    if (static_cast<double>(rangeMm) * 0.001 > configuredMaxRangeM + 1.0e-9) {
        return rejected(TmfContractReject::InvalidPacket, "range_exceeds_config");
    }
    if (!std::isfinite(config.fovDiagonalDeg) || !(config.fovDiagonalDeg > 0.0) ||
        !(config.fovDiagonalDeg < 180.0) || !std::isfinite(config.aspectRatio) ||
        !(config.aspectRatio > 0.0)) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_tmf_config");
    }

    // 轴向因子来自与帧分区匹配的几何公式（FOV 来自 config）；轴向编码的量程按斜距校验。
    const std::vector<double> axialFactor = axialFactors(config, zonesPerSide);
    if (axialFactor.size() != zoneCount) {
        return rejected(TmfContractReject::InvalidPacket, "invalid_tmf_config");
    }
    for (const double factor : axialFactor) {
        if (!std::isfinite(factor) || !(factor > 0.0)) {
            return rejected(TmfContractReject::InvalidPacket, "invalid_tmf_config");
        }
    }

    std::vector<float> encodedValues(zoneCount, 0.0F);
    for (std::size_t i = 0; i < zoneCount; ++i) {
        if (millimeterEncoding) {
            encodedValues[i] =
                static_cast<float>(readLittleEndianU16(data + valueOffset + i * 2U));
        } else {
            encodedValues[i] = readLittleEndianF32(data + valueOffset + i * 4U);
        }
    }
    std::vector<std::uint8_t> zoneValidMask(zoneCount, 0U);
    for (std::size_t i = 0; i < zoneCount; ++i) {
        zoneValidMask[i] = data[maskOffset + i];
    }

    for (std::size_t i = 0; i < zoneCount; ++i) {
        const float value = encodedValues[i];
        // 非有限/负值一律视为损坏包（哪怕该区 mask=0）：真实发布端必须显式写 0 或无效码。
        if (!std::isfinite(value)) {
            return rejected(TmfContractReject::InvalidPacket, "non_finite_value");
        }
        if (value < 0.0F) {
            return rejected(TmfContractReject::InvalidPacket, "negative_value");
        }
        if (zoneValidMask[i] == 0U) {
            // 丢区/未知区：值不参与量程判断，保留在 raw 中但不作为目标。
            continue;
        }
        if (millimeterEncoding) {
            // 0=无回波；65535=uint16 无效哨兵（交给 Processor 按污染区处理，不当作距离）。
            if (value == 0.0F || value == 65535.0F) {
                continue;
            }
            const double slantMm = encoding == TmfEncoding::SlantMillimeters
                                       ? static_cast<double>(value)
                                       : static_cast<double>(value) / axialFactor[i];
            if (slantMm > static_cast<double>(rangeMm) + kRangeToleranceMm) {
                return rejected(TmfContractReject::InvalidPacket, "value_out_of_range");
            }
        } else {
            if (value == 0.0F) {
                continue;
            }
            const double slantMm = static_cast<double>(value) * 1000.0 / axialFactor[i];
            if (slantMm > static_cast<double>(rangeMm) + kRangeToleranceMm) {
                return rejected(TmfContractReject::InvalidPacket, "value_out_of_range");
            }
        }
    }

    TmfRawFrame frame;
    frame.header.sampleTime = context.sampleTime;
    frame.header.receiveTime = context.receiveTime;
    frame.header.publishTime = context.receiveTime;
    frame.header.sequence = sourceSequence;
    frame.header.sourceId = context.sourceId;
    frame.header.epoch = context.epoch;
    frame.header.sessionId = context.sessionId;
    frame.header.valid = true;
    frame.zonesPerSide = zonesPerSide;
    frame.encoding = encoding;
    frame.sourceKind = TmfSourceKind::RosTopic;
    frame.encodedValues = std::move(encodedValues);
    frame.zoneValidMask = std::move(zoneValidMask);
    frame.noReturnConfirmed = noReturnConfirmed;
    frame.calibrationVersion.assign(
        reinterpret_cast<const char*>(data + kV1FixedHeaderBytes), calibrationLength);

    TmfContractResult result;
    result.accepted = true;
    result.frame = std::move(frame);
    return result;
}

inline TmfInputGate::Decision TmfInputGate::accept(const TmfRawFrame& frame,
                                                   std::uint64_t currentEpoch) {
    Decision decision;
    if (!frame.header.valid) {
        decision.reject = TmfContractReject::InvalidHeader;
        decision.reason = "invalid_header";
        return decision;
    }
    if (frame.header.epoch != currentEpoch) {
        decision.reject = TmfContractReject::StaleEpoch;
        decision.reason = "stale_epoch";
        return decision;
    }
    if (frame.header.sequence == 0U) {
        decision.reject = TmfContractReject::InvalidPacket;
        decision.reason = "missing_sequence";
        return decision;
    }
    if (lastEpoch_.has_value() && *lastEpoch_ == currentEpoch) {
        if (lastSequence_.has_value()) {
            if (frame.header.sequence == *lastSequence_) {
                decision.reject = TmfContractReject::DuplicateOrRollback;
                decision.reason = "duplicate_sequence";
                return decision;
            }
            if (frame.header.sequence < *lastSequence_) {
                decision.reject = TmfContractReject::DuplicateOrRollback;
                decision.reason = "rollback_sequence";
                return decision;
            }
        }
        if (lastSampleTime_.has_value()) {
            if (frame.header.sampleTime == *lastSampleTime_) {
                decision.reject = TmfContractReject::DuplicateOrRollback;
                decision.reason = "duplicate_sample_time";
                return decision;
            }
            if (frame.header.sampleTime < *lastSampleTime_) {
                decision.reject = TmfContractReject::DuplicateOrRollback;
                decision.reason = "sample_time_rollback";
                return decision;
            }
        }
    }
    // 首次接收或进入新 epoch：重置单调基准后接受本帧。
    lastEpoch_ = currentEpoch;
    lastSequence_ = frame.header.sequence;
    lastSampleTime_ = frame.header.sampleTime;
    decision.accepted = true;
    decision.reject = TmfContractReject::None;
    decision.reason.clear();
    return decision;
}

inline void TmfInputGate::reset() {
    lastEpoch_.reset();
    lastSampleTime_.reset();
    lastSequence_.reset();
}

}  // namespace boomBirds
