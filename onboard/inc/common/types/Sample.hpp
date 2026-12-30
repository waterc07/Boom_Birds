#pragma once

#include "common/types/DataHeader.hpp"

namespace boomBirds {

/// 数据总线中携带数据头的单个样本。
/// header.sequence 由 LatestValue/RingBuffer/EventQueue 自动分配并覆盖；
/// 其余字段（sampleTime/receiveTime/publishTime/epoch/sourceId/sessionId/valid）由生产者填写，
/// 容器不读取系统时钟、不改写这些字段。
template <typename T>
struct Sample {
    DataHeader header{};
    T value{};
};

}  // namespace boomBirds
