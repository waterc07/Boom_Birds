#include "simulation/Tmf8829SensorModel.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

/// 仿真噪声假设（非器件实测）：sigma_mm = 15 + 15 * clip(slant, 0, 2.3) / 2.3。
constexpr double kNoiseBaseSigmaMm = 15.0;
constexpr double kNoiseRangeSigmaMm = 15.0;
constexpr double kNoiseReferenceRangeM = 2.3;
/// 命中时编码距离下限 1 mm，避免与“无回波 0”或 NaN 语义冲突。
constexpr double kMinHitDistanceM = 0.001;
constexpr std::uint16_t kInvalidRawCode = 65535;
constexpr std::uint16_t kMaxValidRawCode = 65534;
constexpr char kDefaultCalibrationVersion[] = "simulated_tmf8829";

double clip(double value, double lower, double upper) {
    return std::min(std::max(value, lower), upper);
}

}  // namespace

Tmf8829SensorModel::Tmf8829SensorModel(const config::TmfConfig& config, Vec3 offsetBodyFluM,
                                       const SimulationWorld& world, const SimulationConfig& simulation)
    : config_(config),
      offsetBodyFluM_(offsetBodyFluM),
      geometry_(config, offsetBodyFluM),
      world_(world),
      simulation_(simulation),
      rng_(simulation.seed) {
    if (config_.encoding != TmfEncoding::SlantMillimeters && config_.encoding != TmfEncoding::AxialMillimeters &&
        config_.encoding != TmfEncoding::AxialMeters) {
        throw std::invalid_argument("Tmf8829SensorModel: unsupported TMF encoding");
    }
    if (!std::isfinite(simulation_.tmfDropoutProbability) || simulation_.tmfDropoutProbability < 0.0 ||
        simulation_.tmfDropoutProbability > 1.0) {
        throw std::invalid_argument("Tmf8829SensorModel: tmfDropoutProbability must be finite and in [0, 1]");
    }
}

TmfRawFrame Tmf8829SensorModel::sample(const TruthState& truth, RuntimeTime sampleTime, std::uint64_t sequence) {
    const std::uint64_t effectiveSequence = sequence != 0 ? sequence : nextSequence_;
    nextSequence_ = effectiveSequence + 1;

    TmfRawFrame frame;
    frame.header.sampleTime = sampleTime;
    frame.header.receiveTime = sampleTime;
    frame.header.publishTime = sampleTime;
    frame.header.sequence = effectiveSequence;
    frame.header.sourceId = 0;
    frame.header.epoch = truth.restartEpoch;
    frame.header.sessionId = 0;
    frame.header.valid = true;
    frame.zonesPerSide = config_.zonesPerSide;
    frame.encoding = config_.encoding;
    frame.sourceKind = TmfSourceKind::Simulated;
    frame.calibrationVersion = kDefaultCalibrationVersion;

    const std::size_t zoneCount = geometry_.zoneCount();
    frame.encodedValues.assign(zoneCount, 0.0f);
    frame.zoneValidMask.assign(zoneCount, 1);
    frame.noReturnConfirmed = false;

    const bool isMillimeter = config_.encoding != TmfEncoding::AxialMeters;
    const auto invalidEncoded = [isMillimeter]() -> float {
        return isMillimeter ? static_cast<float>(kInvalidRawCode)
                            : std::numeric_limits<float>::quiet_NaN();
    };
    // 无回波/超量程统一写 0（契约：0 才是无回波；NaN 仅表示无效污染/丢区）。
    const auto noEchoEncoded = []() -> float { return 0.0f; };

    // 非有限真值无法产生可信几何：全部按丢区哨兵输出，且不确认无目标。
    const Matrix3 rotation = truth.attitudeBodyFluToWorldEnu.toRotationMatrix();
    if (!truth.positionEnuM.allFinite() || !rotation.allFinite()) {
        for (std::size_t index = 0; index < zoneCount; ++index) {
            frame.zoneValidMask[index] = 0;
            frame.encodedValues[index] = invalidEncoded();
        }
        frame.noReturnConfirmed = false;
        return frame;
    }

    const Vec3 eye = truth.positionEnuM + rotation * offsetBodyFluM_;
    const std::vector<Vec3>& unitRays = geometry_.unitRays();
    const std::vector<double>& axialFactors = geometry_.axialFactor();
    const double maxSlantRangeM = geometry_.maxSlantRangeM();
    const double dropoutProbability = simulation_.tmfDropoutProbability;
    std::uniform_real_distribution<double> dropoutDraw(0.0, 1.0);
    bool anyDropout = false;

    for (std::size_t index = 0; index < zoneCount; ++index) {
        bool dropped = false;
        if (dropoutProbability >= 1.0) {
            dropped = true;
        } else if (dropoutProbability > 0.0 && dropoutDraw(rng_) < dropoutProbability) {
            dropped = true;
        }
        if (dropped) {
            anyDropout = true;
            frame.zoneValidMask[index] = 0;
            frame.encodedValues[index] = invalidEncoded();
            continue;
        }

        const Vec3 ray = rotation * unitRays[index];
        const double slant = world_.traceSlantDistanceMBoxesOnly(eye, ray);
        if (!std::isfinite(slant) || slant > maxSlantRangeM) {
            // 无交点或超出当前分区模式量程：所有编码均写 0（无回波）；仍视为有效分区（mask=1）。
            frame.encodedValues[index] = noEchoEncoded();
            continue;
        }

        double measuredSlant = slant;
        if (simulation_.noiseEnabled) {
            const double clippedSlant = clip(slant, 0.0, kNoiseReferenceRangeM);
            const double sigmaMm = kNoiseBaseSigmaMm + kNoiseRangeSigmaMm * clippedSlant / kNoiseReferenceRangeM;
            std::normal_distribution<double> noise(0.0, sigmaMm);
            measuredSlant = std::max(0.0, slant + noise(rng_) * 0.001);
        }

        double encodedDistanceM = measuredSlant;
        if (config_.encoding == TmfEncoding::AxialMillimeters || config_.encoding == TmfEncoding::AxialMeters) {
            encodedDistanceM = measuredSlant * axialFactors[index];
        }
        switch (config_.encoding) {
            case TmfEncoding::SlantMillimeters:
            case TmfEncoding::AxialMillimeters: {
                const long long millimeters = static_cast<long long>(std::llround(encodedDistanceM * 1000.0));
                const long long clamped = std::clamp<long long>(millimeters, 1, kMaxValidRawCode);
                frame.encodedValues[index] = static_cast<float>(clamped);
                break;
            }
            case TmfEncoding::AxialMeters: {
                frame.encodedValues[index] = static_cast<float>(std::max(encodedDistanceM, kMinHitDistanceM));
                break;
            }
        }
    }

    // 无丢区时，未命中分区的 0 均为“确认无回波”（可出现在无命中或混合命中帧；Processor 据此把
    // 零值区记为 ConfirmedNoTarget，Guard 覆盖策略才能区分“有效无回波”与“丢区/未知”）。
    // 存在任何丢区时不得确认：未命中区 0 保持“未确认” -> Invalid，由 Guard 覆盖/走廊策略保守阻塞。
    frame.noReturnConfirmed = !anyDropout;
    return frame;
}

}  // namespace boomBirds
