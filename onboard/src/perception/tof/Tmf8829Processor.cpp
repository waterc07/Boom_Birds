#include "perception/tof/Tmf8829Processor.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace boomBirds {
namespace {

config::TmfConfig withZones(const config::TmfConfig& config, std::uint8_t zonesPerSide) {
    config::TmfConfig copy = config;
    copy.zonesPerSide = zonesPerSide;
    return copy;
}

std::string encodingName(TmfEncoding encoding) {
    return toString(encoding);
}

}  // namespace

Tmf8829Processor::Tmf8829Processor(const config::TmfConfig& config)
    : config_(config),
      geometry16_(withZones(config, 16)),
      geometry32_(withZones(config, 32)) {
    if (config_.zonesPerSide != 16 && config_.zonesPerSide != 32) {
        throw std::invalid_argument("Tmf8829Processor: zonesPerSide must be 16 or 32, got " +
                                    std::to_string(static_cast<int>(config_.zonesPerSide)));
    }
}

Tmf8829Processor::Tmf8829Processor(const Tmf8829Geometry& geometry)
    : Tmf8829Processor(geometry.config()) {}

TmfObservation Tmf8829Processor::process(const TmfRawFrame& frame) const {
    const std::uint8_t zonesPerSide = frame.zonesPerSide;
    if (zonesPerSide != 16 && zonesPerSide != 32) {
        throw std::invalid_argument("Tmf8829Processor::process: zonesPerSide must be 16 or 32, got " +
                                    std::to_string(static_cast<int>(zonesPerSide)));
    }
    const bool millimeterEncoding =
        frame.encoding == TmfEncoding::SlantMillimeters || frame.encoding == TmfEncoding::AxialMillimeters;
    if (!millimeterEncoding && frame.encoding != TmfEncoding::AxialMeters) {
        throw std::invalid_argument("Tmf8829Processor::process: unsupported TMF encoding " +
                                    encodingName(frame.encoding));
    }

    const std::size_t zoneCount = static_cast<std::size_t>(zonesPerSide) * zonesPerSide;
    if (frame.encodedValues.size() != zoneCount) {
        throw std::invalid_argument("Tmf8829Processor::process: encodedValues size " +
                                    std::to_string(frame.encodedValues.size()) + " does not match " +
                                    std::to_string(zoneCount) + " zones");
    }
    if (!frame.zoneValidMask.empty() && frame.zoneValidMask.size() != zoneCount) {
        throw std::invalid_argument("Tmf8829Processor::process: zoneValidMask size " +
                                    std::to_string(frame.zoneValidMask.size()) + " does not match " +
                                    std::to_string(zoneCount) + " zones");
    }

    const Tmf8829Geometry& geometry = zonesPerSide == 16 ? geometry16_ : geometry32_;
    const std::vector<double>& axialFactor = geometry.axialFactor();

    TmfObservation observation;
    observation.header = frame.header;
    observation.zonesPerSide = zonesPerSide;
    observation.sourceEncoding = frame.encoding;
    observation.sourceKind = frame.sourceKind;
    observation.calibrationVersion = frame.calibrationVersion;
    observation.raw = frame;
    observation.axialDepthM.assign(zoneCount, std::numeric_limits<float>::quiet_NaN());
    observation.zoneStates.assign(zoneCount, TmfZoneState::Invalid);

    // header.valid=false 表示上游标记该包不可用：无论原始值形态如何，都不得产生有效测量/无目标结论。
    if (!frame.header.valid) {
        observation.header.valid = false;
        observation.status = TmfFrameStatus::InvalidMeasurement;
        for (std::size_t i = 0; i < zoneCount; ++i) {
            observation.zoneStates[i] = TmfZoneState::Invalid;
            observation.axialDepthM[i] = std::numeric_limits<float>::quiet_NaN();
        }
        observation.validZoneCount = 0;
        observation.noTargetZoneCount = 0;
        observation.invalidZoneCount = static_cast<std::uint32_t>(zoneCount);
        return observation;
    }

    for (std::size_t i = 0; i < zoneCount; ++i) {
        const float rawValue = frame.encodedValues[i];
        const bool maskValid = frame.zoneValidMask.empty() || frame.zoneValidMask[i] != 0;
        const bool finiteValue = std::isfinite(rawValue);
        const bool noEchoZero = finiteValue && rawValue == 0.0f;

        // 旧规则：valid = isfinite && >0；mm 编码还要求 < 65535（65535 为无效哨兵）。
        // 0 表示无回波，只有来源明确 noReturnConfirmed 时才可确认为无目标；
        // 其余（65535、NaN/inf、负值、mask=0、未确认的 0）都是污染/无效，不得当作空。
        bool validEcho = maskValid && finiteValue && rawValue > 0.0f;
        if (validEcho && millimeterEncoding && !(rawValue < 65535.0f)) {
            validEcho = false;
        }

        if (validEcho) {
            observation.zoneStates[i] = TmfZoneState::Target;
            double axialDepthM = 0.0;
            switch (frame.encoding) {
                case TmfEncoding::SlantMillimeters:
                    axialDepthM = static_cast<double>(rawValue) * 0.001 * axialFactor[i];
                    break;
                case TmfEncoding::AxialMillimeters:
                    axialDepthM = static_cast<double>(rawValue) * 0.001;
                    break;
                case TmfEncoding::AxialMeters:
                    axialDepthM = static_cast<double>(rawValue);
                    break;
            }
            observation.axialDepthM[i] = static_cast<float>(axialDepthM);
            ++observation.validZoneCount;
        } else if (maskValid && noEchoZero && frame.noReturnConfirmed) {
            observation.zoneStates[i] = TmfZoneState::ConfirmedNoTarget;
            ++observation.noTargetZoneCount;
        } else {
            observation.zoneStates[i] = TmfZoneState::Invalid;
            ++observation.invalidZoneCount;
        }
    }

    if (observation.validZoneCount > 0) {
        observation.status = TmfFrameStatus::ValidMeasurements;
    } else if (frame.noReturnConfirmed && observation.invalidZoneCount == 0 &&
               observation.noTargetZoneCount == zoneCount) {
        observation.status = TmfFrameStatus::ConfirmedNoTarget;
    } else {
        observation.status = TmfFrameStatus::InvalidMeasurement;
    }
    return observation;
}

TmfInputState classifyTmfInput(const TmfObservation& observation, bool hasNewFrame, RuntimeTime now,
                               Duration freshness) {
    const Duration age = now - observation.header.sampleTime;
    if (age < ZERO_DURATION || age > freshness) {
        return TmfInputState::Stale;
    }
    if (!observation.header.valid) {
        return TmfInputState::InvalidMeasurement;
    }
    if (!hasNewFrame) {
        return TmfInputState::NoNewData;
    }
    switch (observation.status) {
        case TmfFrameStatus::ValidMeasurements:
            return TmfInputState::ValidMeasurements;
        case TmfFrameStatus::ConfirmedNoTarget:
            return TmfInputState::ConfirmedNoTarget;
        case TmfFrameStatus::InvalidMeasurement:
            return TmfInputState::InvalidMeasurement;
    }
    return TmfInputState::InvalidMeasurement;
}

}  // namespace boomBirds
