#pragma once

#include <chrono>
#include <compare>
#include <cstdint>
#include <cmath>
#include <limits>

namespace boomBirds {

using Duration = std::chrono::nanoseconds;

/// 业务数据时域内的时刻。只在同一个 IClock::epoch() 内可比较；
/// 仿真暂停、回跳或重置时必须同时更新 epoch，禁止把不同 epoch 的时间相减解释为年龄。
class RuntimeTime {
public:
    constexpr RuntimeTime() = default;
    explicit constexpr RuntimeTime(std::chrono::nanoseconds value) : value_(value) {}

    static constexpr RuntimeTime fromNanoseconds(std::int64_t nanoseconds) {
        return RuntimeTime{std::chrono::nanoseconds{nanoseconds}};
    }

    static RuntimeTime fromSeconds(double seconds) {
        if (!std::isfinite(seconds)) {
            return RuntimeTime{};
        }
        const double nanoseconds = seconds * 1.0e9;
        if (nanoseconds >= static_cast<double>(std::numeric_limits<std::int64_t>::max()) ||
            nanoseconds <= static_cast<double>(std::numeric_limits<std::int64_t>::min())) {
            return RuntimeTime{};
        }
        return RuntimeTime{std::chrono::nanoseconds{static_cast<std::int64_t>(std::llround(nanoseconds))}};
    }

    constexpr std::chrono::nanoseconds value() const { return value_; }
    constexpr std::int64_t nanoseconds() const { return value_.count(); }
    constexpr double seconds() const { return static_cast<double>(value_.count()) * 1.0e-9; }

    constexpr RuntimeTime operator+(Duration amount) const { return RuntimeTime{value_ + amount}; }
    constexpr RuntimeTime operator-(Duration amount) const { return RuntimeTime{value_ - amount}; }
    constexpr Duration operator-(RuntimeTime other) const { return value_ - other.value_; }

    constexpr RuntimeTime& operator+=(Duration amount) {
        value_ += amount;
        return *this;
    }

    auto operator<=>(const RuntimeTime&) const = default;

private:
    std::chrono::nanoseconds value_{0};
};

inline constexpr RuntimeTime operator+(Duration amount, RuntimeTime time) { return time + amount; }

/// 系统管理与阻塞等待使用的单调时刻。不得与 RuntimeTime 混算。
class SteadyTime {
public:
    constexpr SteadyTime() = default;
    explicit constexpr SteadyTime(std::chrono::steady_clock::time_point value) : value_(value) {}

    static SteadyTime now() { return SteadyTime{std::chrono::steady_clock::now()}; }

    constexpr std::chrono::steady_clock::time_point value() const { return value_; }
    constexpr Duration operator-(SteadyTime other) const {
        return std::chrono::duration_cast<Duration>(value_ - other.value_);
    }
    constexpr SteadyTime operator+(Duration amount) const {
        return SteadyTime{value_ + std::chrono::duration_cast<std::chrono::steady_clock::duration>(amount)};
    }
    constexpr SteadyTime operator-(Duration amount) const {
        return SteadyTime{value_ - std::chrono::duration_cast<std::chrono::steady_clock::duration>(amount)};
    }
    auto operator<=>(const SteadyTime&) const = default;

private:
    std::chrono::steady_clock::time_point value_{};
};

inline constexpr Duration ZERO_DURATION{0};
inline constexpr Duration kSecond{std::chrono::seconds{1}};
inline constexpr Duration kMillisecond{std::chrono::milliseconds{1}};

inline constexpr Duration milliseconds(std::int64_t value) { return std::chrono::milliseconds{value}; }
inline constexpr Duration seconds(double value) {
    return std::chrono::duration_cast<Duration>(std::chrono::duration<double>{value});
}

}  // namespace boomBirds
