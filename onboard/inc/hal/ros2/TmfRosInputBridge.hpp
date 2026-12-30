#pragma once

#include <cstdint>

#include <sensor_msgs/msg/image.hpp>

#include "common/types/TmfTypes.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/TmfInputContract.hpp"

namespace boomBirds {

/// 真实 TMF ROS 输入桥（每 bridge 实例一个，回调线程内使用）：
/// 按 sensor_msgs/Image.encoding 分派到纯逻辑契约层：
/// - "tmf8829_v1"：增强原子包（三编码/逐区 mask/显式 noReturn/量程/序号/标定版本）；
/// - "16UC1"：旧 `/boom_birds/tmf_slant_mm` 兼容路径（斜距 mm，无掩码/noReturn/量程推断）；
/// - 其他 encoding：UnsupportedFormat 拒绝。
/// 两种格式各自维护独立 TmfInputGate（旧路径序号来自回调计数，v1 序号来自包内 sourceSequence），
/// 拒绝同 epoch 内重复/回退的 sampleTime 或 sequence、旧 epoch 与无效 header。
/// 线程模型：仅在 ROS executor 单线程回调中调用；reset() 只能在 bridge start/stop 且无回调并发时调用。
class TmfRosInputBridge {
public:
    explicit TmfRosInputBridge(const config::TmfConfig& tmfConfig = {});

    void reset();

    /// 解析并门控一帧 Image；accepted=false 时 reject/reason 表示被拒原因，frame 不可用。
    [[nodiscard]] TmfContractResult acceptImage(const sensor_msgs::msg::Image& message,
                                               const TmfWireContext& context,
                                               std::uint64_t callbackSequence);

private:
    config::TmfConfig config_;
    TmfInputGate legacyGate_;
    TmfInputGate rawGate_;
};

}  // namespace boomBirds
