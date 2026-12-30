#include "perception/camera/CameraFrame.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace boomBirds {
namespace {

bool isBlank(std::string_view text) {
    return text.find_first_not_of(" \t\r\n") == std::string_view::npos;
}

bool isValidCameraId(CameraId cameraId) noexcept {
    switch (cameraId) {
        case CameraId::Front:
        case CameraId::Down:
        case CameraId::Left:
        case CameraId::Right: return true;
    }
    return false;
}

bool hasConsistentImageGeometry(const ImageFrame& source) {
    if (!source.header.valid || source.data == nullptr || source.width == 0 || source.height == 0) {
        return false;
    }
    const std::uint32_t bytesPerPixel = source.bytesPerPixel();
    if (bytesPerPixel == 0) {
        return false;
    }
    const std::uint64_t minimumStride = static_cast<std::uint64_t>(source.width) * bytesPerPixel;
    if (static_cast<std::uint64_t>(source.stride) < minimumStride) {
        return false;
    }
    const std::uint64_t requiredBytes =
        static_cast<std::uint64_t>(source.stride) * static_cast<std::uint64_t>(source.height);
    if (requiredBytes > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        return false;
    }
    return source.data->size() >= static_cast<std::size_t>(requiredBytes);
}

const char* encodingName(PixelEncoding encoding) noexcept {
    switch (encoding) {
        case PixelEncoding::Mono8: return "Mono8";
        case PixelEncoding::Rgb8: return "Rgb8";
        case PixelEncoding::Bgr8: return "Bgr8";
    }
    return "unknown";
}

}  // namespace

const char* toString(CameraId cameraId) noexcept {
    switch (cameraId) {
        case CameraId::Front: return "front";
        case CameraId::Down: return "down";
        case CameraId::Left: return "left";
        case CameraId::Right: return "right";
    }
    return "unknown";
}

Status makeCameraFrame(const ImageFrame& source, CameraId cameraId, std::string frameId, CameraFrame& output,
                       std::optional<std::int64_t> sourceStampNs) {
    if (!isValidCameraId(cameraId)) {
        return Status::error("cannot convert ImageFrame to CameraFrame: invalid cameraId");
    }
    if (isBlank(frameId)) {
        return Status::error("cannot convert ImageFrame to CameraFrame: optical frameId must not be blank");
    }
    if (!hasConsistentImageGeometry(source)) {
        return Status::error("cannot convert ImageFrame to CameraFrame: source frame is invalid "
                             "(header.valid/dimensions/stride/encoding/data)");
    }
    CameraFrame converted;
    converted.header = source.header;
    converted.width = source.width;
    converted.height = source.height;
    converted.stride = source.stride;
    converted.encoding = source.encoding;
    converted.data = source.data;  // 共享不可变像素缓冲，不复制
    converted.cameraId = cameraId;
    converted.frameId = std::move(frameId);
    converted.sourceStampNs = sourceStampNs;
    output = std::move(converted);
    return Status::ok();
}

Status makeImageFrame(const CameraFrame& source, ImageFrame& output) {
    if (!source.isValid()) {
        return Status::error("cannot convert CameraFrame to ImageFrame: source frame is invalid "
                             "(header.valid/dimensions/stride/encoding/data/frameId)");
    }
    ImageFrame converted;
    converted.header = source.header;
    converted.width = source.width;
    converted.height = source.height;
    converted.stride = source.stride;
    converted.encoding = source.encoding;
    converted.data = source.data;  // 共享不可变像素缓冲，不复制
    output = std::move(converted);
    return Status::ok();
}

Status validateOpenVinsImage(const CameraFrame& frame, const OpenVinsImageContract& contract) {
    if (!frame.isValid()) {
        return Status::error("OpenVINS image frame is invalid (header.valid/dimensions/stride/encoding/data/frameId)");
    }
    if (frame.cameraId != contract.cameraId) {
        return Status::error("OpenVINS expected cameraId '" + std::string(toString(contract.cameraId)) + "', got '" +
                             toString(frame.cameraId) + "'");
    }
    if (frame.encoding != PixelEncoding::Mono8) {
        return Status::error("OpenVINS requires Mono8 encoding, got " + std::string(encodingName(frame.encoding)));
    }
    if (frame.width != contract.width || frame.height != contract.height) {
        return Status::error("OpenVINS expected " + std::to_string(contract.width) + "x" +
                             std::to_string(contract.height) + " image, got " + std::to_string(frame.width) + "x" +
                             std::to_string(frame.height));
    }
    if (frame.frameId != contract.frameId) {
        return Status::error("OpenVINS expected optical frame '" + contract.frameId + "', got '" + frame.frameId +
                             "'");
    }
    if (contract.requirePositiveTimestamp && frame.header.sampleTime.nanoseconds() <= 0) {
        return Status::error("OpenVINS requires a positive sampleTime, got " +
                             std::to_string(frame.header.sampleTime.nanoseconds()) + " ns");
    }
    return Status::ok();
}

OpenVinsImageGate::OpenVinsImageGate(OpenVinsImageContract contract) : contract_(std::move(contract)) {
    if (contract_.width == 0 || contract_.height == 0) {
        throw std::invalid_argument("OpenVinsImageContract width/height must be positive");
    }
    if (isBlank(contract_.frameId)) {
        throw std::invalid_argument("OpenVinsImageContract frameId must not be blank");
    }
    if (!isValidCameraId(contract_.cameraId)) {
        throw std::invalid_argument("OpenVinsImageContract cameraId is invalid");
    }
}

Status OpenVinsImageGate::accept(const CameraFrame& frame, std::int64_t* acceptedStampNs) {
    const Status contractStatus = validateOpenVinsImage(frame, contract_);
    if (!contractStatus) {
        return contractStatus;
    }
    const std::int64_t stampNs = frame.header.sampleTime.nanoseconds();
    if (lastAcceptedStampNs_.has_value() && stampNs <= *lastAcceptedStampNs_) {
        return Status::error("non-monotonic camera timestamp: " + std::to_string(stampNs) + " <= " +
                             std::to_string(*lastAcceptedStampNs_));
    }
    lastAcceptedStampNs_ = stampNs;
    if (acceptedStampNs != nullptr) {
        *acceptedStampNs = stampNs;
    }
    return Status::ok();
}

void OpenVinsImageGate::reset() noexcept { lastAcceptedStampNs_.reset(); }

}  // namespace boomBirds
