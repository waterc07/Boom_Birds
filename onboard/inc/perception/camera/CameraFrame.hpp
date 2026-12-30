#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "common/types/DataHeader.hpp"
#include "common/types/Status.hpp"
#include "perception/vision/ImageFrame.hpp"

namespace boomBirds {

/// 相机身份：Front/Down 对应 bb_vision 两路图像；Left/Right 对应旧双目 cam0/cam1（OpenVINS cam0_rect 在 Left）。
enum class CameraId : std::uint8_t { Front = 0, Down = 1, Left = 2, Right = 3 };
[[nodiscard]] const char* toString(CameraId cameraId) noexcept;

/// 不可变相机帧契约：在 ImageFrame 的像素/业务时间之外补充相机身份、光学帧与可选原始时间戳。
/// 所有权/线程：data 为 shared_ptr<const vector>；发布后只读共享，可多线程并发读取，禁止修改像素；
/// 生产者写完后发布，不再持有可写引用。header.sampleTime 是业务时域采样/曝光时刻；sourceStampNs 仅溯源。
struct CameraFrame {
    DataHeader header;  ///< header.valid 必须为 true；sampleTime 必须为采集/曝光时域，不是检测完成时刻
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t stride{0};  ///< 每行字节数，>= bytesPerPixel * width
    PixelEncoding encoding{PixelEncoding::Mono8};
    std::shared_ptr<const std::vector<std::uint8_t>> data;
    CameraId cameraId{CameraId::Front};
    std::string frameId;  ///< 光学帧名，例如 front_rect / down_rect / cam0_rect；非空
    /// 原始采集/ROS 时域时间戳（ns），仅用于回溯/配对排查；业务时间以 header.sampleTime 为准；缺失为 nullopt。
    std::optional<std::int64_t> sourceStampNs;

    [[nodiscard]] std::uint32_t bytesPerPixel() const noexcept {
        switch (encoding) {
            case PixelEncoding::Mono8: return 1;
            case PixelEncoding::Rgb8:
            case PixelEncoding::Bgr8: return 3;
        }
        return 0;
    }
    [[nodiscard]] bool isValid() const noexcept {
        const std::uint32_t bpp = bytesPerPixel();
        if (!header.valid || data == nullptr || width == 0 || height == 0 || bpp == 0 || frameId.empty()) {
            return false;
        }
        const std::uint64_t minimumStride = static_cast<std::uint64_t>(width) * bpp;
        if (static_cast<std::uint64_t>(stride) < minimumStride) {
            return false;
        }
        const std::uint64_t requiredBytes = static_cast<std::uint64_t>(stride) * static_cast<std::uint64_t>(height);
        if (requiredBytes > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
            return false;
        }
        return data->size() >= static_cast<std::size_t>(requiredBytes);
    }
};

/// ImageFrame -> CameraFrame：补充相机身份/光学帧/可选源时间戳；共享不可变像素缓冲，不拷贝像素，不修改输入；
/// 输入无效（header/尺寸/stride/数据/编码）或 frameId 为空白时返回错误且不修改 output。
[[nodiscard]] Status makeCameraFrame(const ImageFrame& source, CameraId cameraId, std::string frameId,
                                     CameraFrame& output, std::optional<std::int64_t> sourceStampNs = std::nullopt);

/// CameraFrame -> ImageFrame：供 bb_vision/Ros2ImageBridge 消费；保留 header/尺寸/stride/编码/共享数据；
/// cameraId/frameId/sourceStampNs 不进入 ImageFrame（由调用方在需要处另行携带）。输入无效返回错误且不改 output。
[[nodiscard]] Status makeImageFrame(const CameraFrame& source, ImageFrame& output);

/// OpenVINS 图像输入契约（旧 rmuc2027_live_vio.encodePacket 约束）：640x480 Mono8、光学帧 cam0_rect、左目、正整数时间戳。
struct OpenVinsImageContract {
    std::uint32_t width{640};
    std::uint32_t height{480};
    std::string frameId{"cam0_rect"};
    CameraId cameraId{CameraId::Left};
    bool requirePositiveTimestamp{true};
};

/// 校验单帧是否满足 OpenVINS 输入契约；失败返回明确原因（不抛异常、不静默 resize/转码）。
[[nodiscard]] Status validateOpenVinsImage(const CameraFrame& frame, const OpenVinsImageContract& contract = {});

/// 有状态门：在契约校验之外强制 sampleTime 严格递增（对应旧 encodePacket 的 t <= lastTime 拒绝）。
/// 单线程使用；失败不推进 lastAccepted；一个输入流一个实例。
class OpenVinsImageGate {
public:
    explicit OpenVinsImageGate(OpenVinsImageContract contract = {});
    [[nodiscard]] Status accept(const CameraFrame& frame, std::int64_t* acceptedStampNs = nullptr);
    void reset() noexcept;
    [[nodiscard]] const OpenVinsImageContract& contract() const noexcept { return contract_; }
    [[nodiscard]] std::optional<std::int64_t> lastAcceptedStampNs() const noexcept { return lastAcceptedStampNs_; }

private:
    OpenVinsImageContract contract_;
    std::optional<std::int64_t> lastAcceptedStampNs_;
};

}  // namespace boomBirds
