#include "hal/ros2/TmfRosInputBridge.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

namespace boomBirds {
namespace {

TmfContractResult gateDecodedFrame(TmfInputGate& gate, const TmfWireContext& context,
                                   TmfRawFrame frame) {
    TmfInputGate::Decision decision = gate.accept(frame, context.epoch);
    if (!decision.accepted) {
        TmfContractResult result;
        result.accepted = false;
        result.reject = decision.reject;
        result.reason = std::move(decision.reason);
        return result;
    }
    TmfContractResult result;
    result.accepted = true;
    result.frame = std::move(frame);
    return result;
}

}  // namespace

TmfRosInputBridge::TmfRosInputBridge(const config::TmfConfig& tmfConfig) : config_(tmfConfig) {}

void TmfRosInputBridge::reset() {
    legacyGate_.reset();
    rawGate_.reset();
}

TmfContractResult TmfRosInputBridge::acceptImage(const sensor_msgs::msg::Image& message,
                                                 const TmfWireContext& context,
                                                 std::uint64_t callbackSequence) {
    const std::uint8_t* bytes = message.data.empty() ? nullptr : message.data.data();
    const std::size_t size = message.data.size();
    if (message.encoding == "tmf8829_v1") {
        TmfContractResult decoded =
            decodeTmfImageV1(bytes, size, message.width, message.height, message.step,
                             message.is_bigendian, message.encoding, context, config_);
        if (!decoded.accepted) {
            return decoded;
        }
        return gateDecodedFrame(rawGate_, context, std::move(decoded.frame));
    }
    // 16UC1 旧路径；未知 encoding 由 decodeTmfLegacyImage16 返回 UnsupportedFormat。
    TmfContractResult decoded =
        decodeTmfLegacyImage16(bytes, size, message.width, message.height, message.step,
                               message.is_bigendian, message.encoding, context, callbackSequence);
    if (!decoded.accepted) {
        return decoded;
    }
    return gateDecodedFrame(legacyGate_, context, std::move(decoded.frame));
}

}  // namespace boomBirds
