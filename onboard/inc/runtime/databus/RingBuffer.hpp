#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "common/types/Sample.hpp"

namespace boomBirds {

/// 固定容量环形缓冲：保留最近 capacity 个样本，满后丢弃最旧并累计 droppedCount()。
///
/// 契约：
/// - capacity 必须 > 0，否则构造抛 std::invalid_argument。
/// - push() 始终接收新样本并返回 true；sequence 由容器从 1 开始自动分配并覆盖 header.sequence；
///   满时先丢弃最旧样本再追加，droppedCount() +1。header.publishTime 与 header.epoch 由生产者提供，
///   容器不读取系统时钟、不改写它们。
/// - oldest/newest 按“到达顺序”排列，不按 sampleTime 排序。
/// - snapshot() 返回按到达顺序（最旧→最新）的拷贝；latest() 返回最新到达样本；
///   findNearest(query) 按 header.sampleTime 与 query 的绝对差选择最近样本，距离相同取较新到达者；
///   空缓冲返回 std::nullopt。
/// - 线程安全：所有方法由互斥保护，允许跨线程读写；读取方法在锁内复制一次快照。
/// - 读取接口要求 T 可拷贝；push 同时提供拷贝与移动重载。
template <typename T>
class RingBuffer {
public:
    explicit RingBuffer(std::size_t capacity) : capacity_(capacity) {
        if (capacity_ == 0) {
            throw std::invalid_argument("RingBuffer capacity must be > 0");
        }
    }

    RingBuffer(const RingBuffer&) = delete;
    RingBuffer& operator=(const RingBuffer&) = delete;
    RingBuffer(RingBuffer&&) = delete;
    RingBuffer& operator=(RingBuffer&&) = delete;

    /// 追加一份拷贝；返回 true（满时丢弃最旧，新样本总是被接受）。
    bool push(const T& value, DataHeader header) { return pushImpl(value, header); }
    /// 追加一份移动值；其余契约同 push(const T&, DataHeader)。
    bool push(T&& value, DataHeader header) { return pushImpl(std::move(value), header); }

    /// 按到达顺序（最旧→最新）返回当前保留样本的快照拷贝。
    [[nodiscard]] std::vector<Sample<T>> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Sample<T>> result;
        result.reserve(buffer_.size());
        for (const auto& sample : buffer_) {
            result.push_back(sample);
        }
        return result;
    }

    /// 最新到达样本；空缓冲返回 std::nullopt。
    [[nodiscard]] std::optional<Sample<T>> latest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (buffer_.empty()) {
            return std::nullopt;
        }
        return buffer_.back();
    }

    /// 按 header.sampleTime 找与 query 绝对差最小的样本；距离相同取较新到达者；空缓冲返回 nullopt。
    [[nodiscard]] std::optional<Sample<T>> findNearest(RuntimeTime query) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (buffer_.empty()) {
            return std::nullopt;
        }
        std::size_t bestIndex = 0;
        std::uint64_t bestDistance = absoluteDifference(buffer_.front().header.sampleTime, query);
        for (std::size_t i = 1; i < buffer_.size(); ++i) {
            const std::uint64_t distance = absoluteDifference(buffer_[i].header.sampleTime, query);
            if (distance <= bestDistance) {  // 相同距离取较新到达者
                bestDistance = distance;
                bestIndex = i;
            }
        }
        return buffer_[bestIndex];
    }

    [[nodiscard]] std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return buffer_.size();
    }

    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }

    /// 因满而丢弃最旧样本的累计次数。
    [[nodiscard]] std::uint64_t droppedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return droppedCount_;
    }

    /// 最近一次分配给已接受样本的 sequence；尚未 push 为 0。
    [[nodiscard]] std::uint64_t lastSequence() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastSequence_;
    }

private:
    /// 无符号差值避免 INT64 边界相减溢出；结果对 |a-b| 精确（模 2^64 语义下差值不超过 2^64-1）。
    static std::uint64_t absoluteDifference(RuntimeTime a, RuntimeTime b) noexcept {
        const std::int64_t x = a.nanoseconds();
        const std::int64_t y = b.nanoseconds();
        if (x >= y) {
            return static_cast<std::uint64_t>(x) - static_cast<std::uint64_t>(y);
        }
        return static_cast<std::uint64_t>(y) - static_cast<std::uint64_t>(x);
    }

    template <typename U>
    bool pushImpl(U&& value, const DataHeader& header) {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint64_t sequence = lastSequence_ + 1;
        DataHeader assignedHeader = header;
        assignedHeader.sequence = sequence;
        // 先构造候选样本；拷贝/移动若抛异常，不丢旧数据、不推进 sequence。
        Sample<T> candidate{assignedHeader, std::forward<U>(value)};
        if (buffer_.size() >= capacity_) {
            buffer_.pop_front();
            ++droppedCount_;
        }
        buffer_.push_back(std::move(candidate));
        lastSequence_ = sequence;
        return true;
    }

    mutable std::mutex mutex_;
    const std::size_t capacity_;
    std::deque<Sample<T>> buffer_;
    std::uint64_t droppedCount_{0};
    std::uint64_t lastSequence_{0};
};

}  // namespace boomBirds
