#pragma once

#include <cstdint>

#include "common/types/Time.hpp"

namespace boomBirds {

/// 跨模块数据头。valid 只说明本数据包在传输与结构上可用；具体测量是否有效由各业务类型单独表达。
struct DataHeader {
    RuntimeTime sampleTime{};   ///< 观测采样时刻（传感器曝光/采样时域）。
    RuntimeTime receiveTime{};  ///< 本机上收到数据的时刻。
    RuntimeTime publishTime{};  ///< 写入进程内数据总线的时刻。
    std::uint64_t sequence{0};   ///< 由生产者单调递增；回放与重复消息必须保持原值或显式标记重置。
    std::uint32_t sourceId{0};   ///< 数据来源标识，与 sourceId 注册表一致。
    std::uint64_t epoch{0};      ///< 时钟/来源代际；重置、回放或仿真时间回跳时递增。
    std::uint64_t sessionId{0};  ///< 所属任务/飞行会话编号，0 表示不绑定会话。
    bool valid{false};           ///< 结构、来源和必要字段通过检查。

    [[nodiscard]] Duration age(RuntimeTime now) const { return now - sampleTime; }
    [[nodiscard]] Duration receiveAge(RuntimeTime now) const { return now - receiveTime; }

    /// 数据年龄必须非负且不超过 maxAge；未来时间戳、无效包和过期包均拒绝。
    [[nodiscard]] bool isFresh(RuntimeTime now, Duration maxAge) const {
        if (!valid) {
            return false;
        }
        const Duration currentAge = now - sampleTime;
        return currentAge >= ZERO_DURATION && currentAge <= maxAge;
    }
};

}  // namespace boomBirds
