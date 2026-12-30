#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "common/types/Sample.hpp"

namespace boomBirds {

/// 固定容量事件队列的溢出策略。
enum class OverflowPolicy : std::uint8_t {
    DropOldest = 0,   ///< 满时丢弃最旧事件、接受新事件（push 返回 true，droppedCount +1）。
    RejectNewest = 1, ///< 满时拒绝新事件、保留旧事件（push 返回 false，droppedCount +1）。
};

/// 固定容量多线程事件队列，供单消费者消费（互斥正确；不承诺多消费者之间的公平/唤醒顺序）。
///
/// 契约：
/// - capacity 必须 > 0，否则构造抛 std::invalid_argument。
/// - push() 自动分配 sequence（仅被接受的事件消耗序列，从 1 起严格递增）并覆盖 header.sequence；
///   header.publishTime/epoch 由生产者提供，容器不读取系统时钟。关闭后的 push 返回 false 并计入 droppedCount。
/// - 溢出：DropOldest 满时丢最旧、接受新事件并返回 true；RejectNewest 满时拒绝新事件、返回 false；
///   每次丢失（丢弃旧事件 / 拒绝新事件 / 关闭后拒绝）都使 droppedCount +1；被拒绝的事件不消耗 sequence。
/// - FIFO 顺序。pop() 阻塞直到有事件或“已关闭且为空”；tryPop() 非阻塞；
///   popFor(timeout) 最多等待 timeout（timeout <= 0 时立即返回），超时或关闭且为空返回 nullopt；
///   popBatch(maxCount) 非阻塞弹出当前最多 maxCount 个（maxCount == 0 返回空）。
/// - close() 幂等：之后 push 失败，所有等待者被唤醒；已排队事件仍可由 pop/tryPop/popFor/popBatch 排空。
/// - 关闭且队列为空后：pop() 返回 false，pop() optional 版本/popFor() 返回 nullopt，tryPop() 返回 false/空。
/// - 线程安全：所有方法由内部互斥 + 条件变量保护；等待只阻塞在条件变量上，不使用轮询或 sleep。
template <typename T>
class EventQueue {
public:
    using OverflowPolicy = boomBirds::OverflowPolicy;
    using Policy = OverflowPolicy;

    explicit EventQueue(std::size_t capacity, OverflowPolicy policy = OverflowPolicy::DropOldest)
        : capacity_(capacity), policy_(policy) {
        if (capacity_ == 0) {
            throw std::invalid_argument("EventQueue capacity must be > 0");
        }
    }

    EventQueue(const EventQueue&) = delete;
    EventQueue& operator=(const EventQueue&) = delete;
    EventQueue(EventQueue&&) = delete;
    EventQueue& operator=(EventQueue&&) = delete;

    /// 入队一份拷贝；成功返回 true，因 RejectNewest 满或已关闭返回 false。
    bool push(const T& value, DataHeader header = DataHeader{}) { return pushImpl(value, header); }
    /// 入队一份移动值；其余契约同 push(const T&, DataHeader)。
    bool push(T&& value, DataHeader header = DataHeader{}) { return pushImpl(std::move(value), header); }

    /// 阻塞弹出到 out；成功返回 true；已关闭且为空返回 false。
    bool pop(Sample<T>& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        notEmpty_.wait(lock, [this] { return !queue_.empty() || closed_; });
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    /// 阻塞弹出并返回 optional；已关闭且为空返回 nullopt。
    [[nodiscard]] std::optional<Sample<T>> pop() {
        std::unique_lock<std::mutex> lock(mutex_);
        notEmpty_.wait(lock, [this] { return !queue_.empty() || closed_; });
        if (queue_.empty()) {
            return std::nullopt;
        }
        std::optional<Sample<T>> result;
        result.emplace(std::move(queue_.front()));
        queue_.pop_front();
        return result;
    }

    /// 非阻塞弹出到 out；空队列返回 false（无论是否已关闭）。
    bool tryPop(Sample<T>& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    /// 非阻塞弹出并返回 optional；空队列返回 nullopt。
    [[nodiscard]] std::optional<Sample<T>> tryPop() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return std::nullopt;
        }
        std::optional<Sample<T>> result;
        result.emplace(std::move(queue_.front()));
        queue_.pop_front();
        return result;
    }

    /// 最多等待 timeout 后弹出；timeout <= 0 时立即尝试；超时或已关闭且为空返回 nullopt。
    [[nodiscard]] std::optional<Sample<T>> popFor(Duration timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (timeout > ZERO_DURATION) {
            notEmpty_.wait_for(lock, timeout, [this] { return !queue_.empty() || closed_; });
        }
        if (queue_.empty()) {
            return std::nullopt;
        }
        std::optional<Sample<T>> result;
        result.emplace(std::move(queue_.front()));
        queue_.pop_front();
        return result;
    }

    /// 非阻塞弹出当前最多 maxCount 个事件，FIFO 顺序；maxCount 缺省弹出当前全部。
    [[nodiscard]] std::vector<Sample<T>> popBatch(
        std::size_t maxCount = std::numeric_limits<std::size_t>::max()) {
        std::vector<Sample<T>> result;
        if (maxCount == 0) {
            return result;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        const std::size_t count = maxCount < queue_.size() ? maxCount : queue_.size();
        result.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            result.emplace_back(std::move(queue_.front()));
            queue_.pop_front();
        }
        return result;
    }

    /// 关闭队列：幂等；唤醒所有等待者；已排队事件保留可排空。
    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        notEmpty_.notify_all();
    }

    [[nodiscard]] std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }

    /// 事件丢失累计次数：丢最旧 + RejectNewest 拒绝 + 关闭后拒绝。
    [[nodiscard]] std::uint64_t droppedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return droppedCount_;
    }

    [[nodiscard]] bool closed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closed_;
    }

    [[nodiscard]] OverflowPolicy policy() const noexcept { return policy_; }

    /// 已接受入队的累计事件数。
    [[nodiscard]] std::uint64_t acceptedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return acceptedCount_;
    }

    /// 最近一次分配给已接受事件的 sequence；尚未接受事件为 0。
    [[nodiscard]] std::uint64_t lastSequence() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastSequence_;
    }

private:
    template <typename U>
    bool pushImpl(U&& value, const DataHeader& header) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) {
                ++droppedCount_;
                return false;
            }
            const bool full = queue_.size() >= capacity_;
            if (full && policy_ == OverflowPolicy::RejectNewest) {
                ++droppedCount_;
                return false;
            }
            const std::uint64_t sequence = lastSequence_ + 1;
            DataHeader assignedHeader = header;
            assignedHeader.sequence = sequence;
            // 先构造候选样本；拷贝/移动若抛异常，不改队列、不丢旧事件、不推进 sequence。
            Sample<T> candidate{assignedHeader, std::forward<U>(value)};
            if (full) {
                queue_.pop_front();
                ++droppedCount_;
            }
            queue_.push_back(std::move(candidate));
            lastSequence_ = sequence;
            ++acceptedCount_;
        }
        notEmpty_.notify_one();
        return true;
    }

    mutable std::mutex mutex_;
    std::condition_variable notEmpty_;
    std::deque<Sample<T>> queue_;
    const std::size_t capacity_;
    const OverflowPolicy policy_;
    bool closed_{false};
    std::uint64_t droppedCount_{0};
    std::uint64_t acceptedCount_{0};
    std::uint64_t lastSequence_{0};
};

}  // namespace boomBirds
