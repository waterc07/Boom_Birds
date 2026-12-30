#pragma once

#include <cstdint>

#include "common/types/TmfTypes.hpp"
#include "common/types/Time.hpp"
#include "config/SensorConfig.hpp"
#include "perception/tof/Tmf8829Geometry.hpp"

namespace boomBirds {

/// TMF8829 原始帧解码器：校验结构、按编码换算轴向深度，并给出帧级/分区级状态。
/// 结构错误（zones 非 16/32、未知编码、encodedValues 长度不符、mask 长度不符）抛
/// std::invalid_argument；数据内容问题（0、65535、NaN/inf、负值、mask=0）按分区状态保留，
/// 不抛异常，由 TmfObservation.status 与计数表达。
class Tmf8829Processor {
public:
    /// 以配置的视场/宽高比构造；process 根据每帧 zonesPerSide 选择 16 或 32 的轴向因子。
    explicit Tmf8829Processor(const config::TmfConfig& config);
    /// 从既有几何取视场配置；安装偏移不参与解码。
    explicit Tmf8829Processor(const Tmf8829Geometry& geometry);

    /// 解码一帧原始分区数据。每次调用返回独立观察值，不保留跨帧状态。
    [[nodiscard]] TmfObservation process(const TmfRawFrame& frame) const;

    [[nodiscard]] const config::TmfConfig& config() const { return config_; }

private:
    config::TmfConfig config_;
    Tmf8829Geometry geometry16_;
    Tmf8829Geometry geometry32_;
};

/// 消费侧输入分类（无状态）：
///   1. age = now - sampleTime；age < 0 或 age > freshness -> Stale；
///   2. 否则 hasNewFrame == false -> NoNewData；
///   3. 否则按帧状态映射 ValidMeasurements / ConfirmedNoTarget / InvalidMeasurement。
/// age 判断优先于 NoNewData，避免“长时间无新帧但旧帧仍在”被误当作新鲜。
[[nodiscard]] TmfInputState classifyTmfInput(const TmfObservation& observation, bool hasNewFrame,
                                             RuntimeTime now, Duration freshness);

}  // namespace boomBirds
