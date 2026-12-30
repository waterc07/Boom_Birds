#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "common/types/Sample.hpp"

namespace boomBirds {

/// 单槽“最新值”容器：始终只保留最后一次 publish 的样本，内存有界；并发读安全。
///
/// 写入契约（单写者）：
/// - 第一次 publish 的线程绑定为唯一 writer thread；此后其他线程 publish 抛 std::logic_error。
/// - resetWriter() 显式解除绑定，之后任意线程的第一次 publish 重新绑定；通常在线程重建/重启时
///   由协调方在旧 writer 停止后调用。resetWriter() 不清空最新值，也不回退 sequence。
/// - sequence 由容器从 1 开始自动分配并覆盖 header.sequence，每次成功 publish 严格 +1；
///   resetWriter() 不重置 sequence，避免同一实例内序列倒退。
/// - header.publishTime 完全由生产者提供并原样保留（包括保持默认 0）；容器不读取任何系统时钟，
///   也不会把时钟时间写入 header。调用方应先把 IClock::now() 填进 header.publishTime 再 publish。
/// - header.epoch 同样由生产者填写；容器不管理 epoch。跳变后旧数据是否失效由调用方按 epoch 判断。
///
/// 读取契约：
/// - readLatest()/read() 在互斥保护下复制一份快照后返回，不在锁内做复杂计算；
///   要求 T 可拷贝；发布接口额外支持移动语义（publish(T&&, DataHeader)）。
/// - 无样本时 readLatest() 返回 std::nullopt，read(out) 返回 false 且不修改 out。
/// 线程安全：publish/read/readLatest/resetWriter 可跨线程调用；writer 绑定检查与写入在同一把锁内。
template <typename T>
class LatestValue {
public:
    LatestValue() = default;
    ~LatestValue() = default;

    LatestValue(const LatestValue&) = delete;
    LatestValue& operator=(const LatestValue&) = delete;
    LatestValue(LatestValue&&) = delete;
    LatestValue& operator=(LatestValue&&) = delete;

    /// 发布一份拷贝；header.sequence 由容器分配，header.publishTime 保持调用者提供的值。
    /// 非 writer 线程调用抛 std::logic_error；首次 publish 的线程成为 writer。
    void publish(const T& value, DataHeader header) { publishImpl(value, header); }

    /// 发布一份移动值；其余契约同 publish(const T&, DataHeader)。
    void publish(T&& value, DataHeader header) { publishImpl(std::move(value), header); }

    /// 返回最新样本的拷贝；无样本返回 std::nullopt。
    [[nodiscard]] std::optional<Sample<T>> readLatest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_.has_value()) {
            return std::nullopt;
        }
        return latest_;  // 单次快照拷贝
    }

    /// 读取最新样本到 out；成功返回 true，无样本返回 false（out 保持不变）。
    bool read(Sample<T>& out) const {
        std::optional<Sample<T>> snapshot;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!latest_.has_value()) {
                return false;
            }
            snapshot = latest_;  // 单次快照拷贝（锁内只做拷贝）
        }
        out = std::move(*snapshot);
        return true;
    }

    /// 解除 writer 线程绑定；保留最新值与 sequence 计数。可跨线程调用。
    void resetWriter() {
        std::lock_guard<std::mutex> lock(mutex_);
        writer_ = std::nullopt;
    }

    [[nodiscard]] bool hasWriter() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return writer_.has_value();
    }

    /// 当前绑定的 writer 线程 id；未绑定时返回 std::nullopt。
    [[nodiscard]] std::optional<std::thread::id> writerThread() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return writer_;
    }

    /// 最近一次分配的 sequence；尚未发布过为 0。resetWriter 不回退该值。
    [[nodiscard]] std::uint64_t lastSequence() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastSequence_;
    }

    /// 成功 publish 的次数（跨 resetWriter 累计）。
    [[nodiscard]] std::uint64_t publishedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return publishedCount_;
    }

private:
    template <typename U>
    void publishImpl(U&& value, const DataHeader& header) {
        const std::thread::id caller = std::this_thread::get_id();
        std::lock_guard<std::mutex> lock(mutex_);
        if (writer_.has_value() && *writer_ != caller) {
            throw std::logic_error("LatestValue::publish called from a non-writer thread");
        }
        const std::uint64_t sequence = lastSequence_ + 1;
        DataHeader assignedHeader = header;
        assignedHeader.sequence = sequence;
        // 先在锁内构造候选样本；拷贝/移动若抛异常，不修改 latest_/writer_/sequence。
        Sample<T> candidate{assignedHeader, std::forward<U>(value)};
        latest_.emplace(std::move(candidate));
        if (!writer_.has_value()) {
            writer_ = caller;
        }
        lastSequence_ = sequence;
        ++publishedCount_;
    }

    mutable std::mutex mutex_;
    std::optional<Sample<T>> latest_;
    std::optional<std::thread::id> writer_;
    std::uint64_t lastSequence_{0};
    std::uint64_t publishedCount_{0};
};

}  // namespace boomBirds
